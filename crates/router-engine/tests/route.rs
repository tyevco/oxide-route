//! Router behaviour on small purpose-built boards.

use router_core::board::{Footprint, FootprintPin, Keepout, KeepoutKind, Padstack, Placement};
use router_core::connectivity::ratsnest;
use router_core::rules::{LayerRule, NetClass, Rules};
use router_core::units::{MM, UM};
use router_core::{Board, FixedState, LayerId, LayerSet, NetId, Point, Polygon, Rect, Shape, Stackup, drc};
use router_engine::{RouteOptions, route_board};

fn mm(x: f64, y: f64) -> Point {
    Point::new((x * 1e6).round() as i64, (y * 1e6).round() as i64)
}

/// 20 × 20 mm board, `layers` signal layers, default class 150/150 µm, 0.5/0.25 mm via.
fn board(layers: usize, with_via: bool) -> Board {
    let rules = Rules::new(NetClass::new("default", LayerRule::new(150 * UM, 150 * UM)));
    let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, mm(20.0, 20.0)));
    let mut b = Board::new("t", Stackup::kicad_signal(layers), rules, outline);
    if with_via {
        let all = b.stackup().all();
        let via = b.add_padstack(Padstack::through("Via", all, Shape::circle(Point::ORIGIN, 250 * UM), 250 * UM));
        let d = b.rules.default_class();
        b.rules.class_mut(d).via_padstack = Some(via);
    }
    b
}

/// Places a one-pin SMD "test point" of radius `r` on F.Cu and connects it to `net`.
fn tp(b: &mut Board, name: &str, at: Point, r: i64, net: NetId) {
    let ps = match b.padstack_by_name(&format!("tp{r}")) {
        Some(p) => p,
        None => b.add_padstack(Padstack::smd(format!("tp{r}"), LayerId(0), Shape::circle(Point::ORIGIN, r))),
    };
    let fp = b.add_footprint(Footprint {
        name: name.into(),
        pins: vec![FootprintPin { name: "1".into(), padstack: ps, offset: Point::ORIGIN, rotation_mdeg: 0 }],
        courtyard: None,
    });
    let c = b.place_component(name, fp, Placement::front(at, 0)).unwrap();
    let pad = b.component(c).pads[0];
    b.connect_pad(pad, net).unwrap();
}

fn keepout(b: &mut Board, a: Point, c: Point) {
    let layers = b.stackup().all();
    b.add_keepout(Keepout {
        name: None,
        shape: Shape::rect(Rect::new(a, c)),
        layers,
        kind: KeepoutKind::All,
        holes: Vec::new(),
    })
    .unwrap();
}

fn assert_clean_and_connected(b: &Board) {
    let r = drc::check(b);
    assert!(r.is_clean(), "{:#?}", r.violations);
    let rn = ratsnest(b);
    assert_eq!(rn.incomplete_nets, 0, "{:?}", rn.airwires);
}

#[test]
fn detours_around_obstacles() {
    let mut b = board(2, false);
    let a = b.add_net("A", None).unwrap();
    tp(&mut b, "T1", mm(2.0, 10.0), 300 * UM, a);
    tp(&mut b, "T2", mm(18.0, 10.0), 300 * UM, a);
    keepout(&mut b, mm(9.0, 3.0), mm(11.0, 17.0));
    let rep = route_board(&mut b, &RouteOptions::default());
    assert!(rep.converged && rep.failed.is_empty(), "{rep:#?}");
    assert_clean_and_connected(&b);
    assert!(rep.connections[0].length_mm > 16.0 + 2.0, "went around: {}", rep.connections[0].length_mm);
    assert!(b.tracks().all(|(_, t)| t.fixed == FixedState::Unfixed && t.width == 150 * UM));
}

#[test]
fn crossing_nets_change_layers() {
    let mut b = board(4, true);
    let (a, c) = (b.add_net("A", None).unwrap(), b.add_net("B", None).unwrap());
    tp(&mut b, "A1", mm(2.0, 10.0), 300 * UM, a);
    tp(&mut b, "A2", mm(18.0, 10.0), 300 * UM, a);
    tp(&mut b, "B1", mm(10.0, 2.0), 300 * UM, c);
    tp(&mut b, "B2", mm(10.0, 18.0), 300 * UM, c);
    // Walls force both nets through the middle.
    keepout(&mut b, mm(0.0, 12.0), mm(8.0, 20.0));
    keepout(&mut b, mm(12.0, 12.0), mm(20.0, 20.0));
    keepout(&mut b, mm(0.0, 0.0), mm(8.0, 8.0));
    keepout(&mut b, mm(12.0, 0.0), mm(20.0, 8.0));
    let rep = route_board(&mut b, &RouteOptions::default());
    assert!(rep.converged && rep.failed.is_empty(), "{rep:#?}");
    assert_clean_and_connected(&b);
    assert!(rep.vias >= 2, "one net hops to another layer: {rep:#?}");
}

#[test]
fn negotiation_resolves_a_contested_channel() {
    // A one-track channel at y = 10 mm between two keepouts; both nets want it. Only the
    // upper keepout leaves a detour (over the top).
    let mut b = board(2, false);
    let (a, c) = (b.add_net("A", None).unwrap(), b.add_net("B", None).unwrap());
    tp(&mut b, "A1", mm(2.0, 10.0), 300 * UM, a);
    tp(&mut b, "A2", mm(18.0, 10.0), 300 * UM, a);
    tp(&mut b, "B1", mm(2.0, 8.4), 300 * UM, c);
    tp(&mut b, "B2", mm(18.0, 11.6), 300 * UM, c);
    keepout(&mut b, mm(8.0, 0.0), mm(12.0, 9.8));
    keepout(&mut b, mm(8.0, 10.2), mm(12.0, 17.0));
    let rep = route_board(&mut b, &RouteOptions::default());
    assert!(rep.converged && rep.failed.is_empty(), "{rep:#?}");
    assert!(rep.iterations.len() >= 2, "the first pass overlaps: {:#?}", rep.iterations);
    assert!(rep.iterations[0].conflicts == 2);
    assert_clean_and_connected(&b);
}

#[test]
fn coupled_pair_with_phase_matching() {
    let mut b = board(2, false);
    let diff = b.rules.add_class(NetClass::new("DIFF", LayerRule::diff(100 * UM, 120 * UM, 200 * UM)));
    b.rules.class_mut(diff).intra_pair_skew_tolerance_ps = Some(0.5);
    b.rules.class_mut(diff).max_uncoupled_length = Some(MM);
    let (p, n) = (b.add_net("CLK_P", Some(diff)).unwrap(), b.add_net("CLK_N", Some(diff)).unwrap());
    b.add_diff_pair("CLK", p, n, Some(diff)).unwrap();
    // Terminals 0.4 mm apart; the pair runs east, then turns north (both bends to the left,
    // so the P leg on the inside gets shorter).
    tp(&mut b, "P1", mm(2.0, 6.2), 125 * UM, p);
    tp(&mut b, "N1", mm(2.0, 5.8), 125 * UM, n);
    tp(&mut b, "P2", mm(13.8, 18.0), 125 * UM, p);
    tp(&mut b, "N2", mm(14.2, 18.0), 125 * UM, n);
    let rep = route_board(&mut b, &RouteOptions::default());
    assert!(rep.converged && rep.failed.is_empty(), "{rep:#?}");
    assert_clean_and_connected(&b);
    let pr = &rep.pairs[0];
    assert!(pr.coupled, "{pr:#?}");
    assert_eq!(pr.layer.as_deref(), Some("F.Cu"));
    assert!(pr.coupled_mm > 10.0 && pr.uncoupled_mm <= 1.0, "{pr:#?}");
    assert!(pr.skew_ps_before < -0.5, "inner leg (P) is shorter: {pr:#?}");
    assert!(pr.bumps >= 1 && pr.skew_ps.abs() <= 0.5, "{pr:#?}");

    // Coupled legs: every long P segment has an N segment exactly one pitch (w + gap) away.
    let legs = |net: NetId| -> Vec<router_core::Segment> {
        b.tracks().filter(|(_, t)| t.net == net && (t.seg.b - t.seg.a).length() > 2e6).map(|(_, t)| t.seg).collect()
    };
    let (lp, ln) = (legs(p), legs(n));
    assert!(!lp.is_empty());
    for s in &lp {
        let d = ln.iter().map(|o| s.dist_to_segment(o)).fold(f64::INFINITY, f64::min);
        // Never below w + gap; at most one 0.1 µm grid step of cushion per leg plus rounding.
        assert!((220_000.0..=220_300.0).contains(&d), "leg spacing {d}");
    }
    let _ = LayerSet::EMPTY;
}

/// A wall on F.Cu between the terminals, and no vias allowed near them (B.Cu keepouts): the
/// pair stays coupled only by changing layer mid-route, through a pair of vias each way.
#[test]
fn coupled_pair_changes_layer_mid_route() {
    let mut b = board(2, true);
    let diff = b.rules.add_class(NetClass::new("DIFF", LayerRule::diff(100 * UM, 120 * UM, 200 * UM)));
    b.rules.class_mut(diff).intra_pair_skew_tolerance_ps = Some(0.5);
    b.rules.class_mut(diff).max_uncoupled_length = Some(MM);
    let (p, n) = (b.add_net("CLK_P", Some(diff)).unwrap(), b.add_net("CLK_N", Some(diff)).unwrap());
    b.add_diff_pair("CLK", p, n, Some(diff)).unwrap();
    tp(&mut b, "P1", mm(2.0, 10.2), 125 * UM, p);
    tp(&mut b, "N1", mm(2.0, 9.8), 125 * UM, n);
    tp(&mut b, "P2", mm(18.0, 10.2), 125 * UM, p);
    tp(&mut b, "N2", mm(18.0, 9.8), 125 * UM, n);
    let wall = b.add_net("WALL", None).unwrap();
    b.add_track(wall, LayerId(0), mm(10.0, 0.5), mm(10.0, 19.5), 300 * UM, FixedState::UserFixed).unwrap();
    for (x0, x1) in [(0.0, 6.0), (14.0, 20.0)] {
        b.add_keepout(Keepout {
            name: None,
            shape: Shape::rect(Rect::new(mm(x0, 0.0), mm(x1, 20.0))),
            layers: LayerSet::single(LayerId(1)),
            kind: KeepoutKind::All,
            holes: Vec::new(),
        })
        .unwrap();
    }

    // Without pair vias the pair cannot stay coupled.
    let mut single = b.clone();
    let rep = route_board(&mut single, &RouteOptions { pair_vias: false, ..RouteOptions::default() });
    assert!(!rep.pairs[0].coupled, "{:#?}", rep.pairs[0]);

    let rep = route_board(&mut b, &RouteOptions::default());
    assert!(rep.converged && rep.failed.is_empty(), "{rep:#?}");
    assert_clean_and_connected(&b);
    let pr = &rep.pairs[0];
    assert!(pr.coupled && pr.skew_ps.abs() <= 0.5, "{pr:#?}");
    assert_eq!(pr.layer.as_deref(), Some("F.Cu"));
    // Two pair vias: down before the wall, up after it; both legs run on B.Cu in between,
    // at the pair spacing.
    assert_eq!(b.vias().filter(|(_, v)| v.net == p).count(), 2);
    assert_eq!(b.vias().filter(|(_, v)| v.net == n).count(), 2);
    let under = |net: NetId| -> Vec<router_core::Segment> {
        b.tracks()
            .filter(|(_, t)| t.net == net && t.layer == LayerId(1) && (t.seg.b - t.seg.a).length() > 1e6)
            .map(|(_, t)| t.seg)
            .collect()
    };
    let (lp, ln) = (under(p), under(n));
    assert!(!lp.is_empty() && !ln.is_empty());
    for s in &lp {
        let d = ln.iter().map(|o| s.dist_to_segment(o)).fold(f64::INFINITY, f64::min);
        assert!((220_000.0..=220_300.0).contains(&d), "leg spacing {d}");
    }
    // The vias of the two nets keep the pair clearance (pad 0.5 mm, clearance 120 µm).
    for (_, vp) in b.vias().filter(|(_, v)| v.net == p) {
        let d = b
            .vias()
            .filter(|(_, v)| v.net == n)
            .map(|(_, vn)| (vn.position - vp.position).length())
            .fold(f64::INFINITY, f64::min);
        assert!((620_000.0..=700_000.0).contains(&d), "via pitch {d}");
    }
}

/// A pair whose terminals are on F.Cu takes the first clean route there, however long: a
/// wall leaves only a way round its end. With a length window shorter than that detour the
/// length repair bounds the pair's search, and it crosses under the wall on another layer.
#[test]
fn a_pair_over_its_length_window_is_rerouted_under_it() {
    use router_core::board::LengthWindow;
    let build = |window: bool| {
        let mut b = board(4, true);
        let diff = b.rules.add_class(NetClass::new("DIFF", LayerRule::diff(100 * UM, 120 * UM, 200 * UM)));
        let (p, n) = (b.add_net("CLK_P", Some(diff)).unwrap(), b.add_net("CLK_N", Some(diff)).unwrap());
        b.add_diff_pair("CLK", p, n, Some(diff)).unwrap();
        tp(&mut b, "P1", mm(2.0, 10.2), 125 * UM, p);
        tp(&mut b, "N1", mm(2.0, 9.8), 125 * UM, n);
        tp(&mut b, "P2", mm(18.0, 10.2), 125 * UM, p);
        tp(&mut b, "N2", mm(18.0, 9.8), 125 * UM, n);
        let wall = b.add_net("WALL", None).unwrap();
        b.add_track(wall, LayerId(0), mm(10.0, 2.0), mm(10.0, 19.5), 300 * UM, FixedState::UserFixed).unwrap();
        if window {
            b.length_windows.push(LengthWindow {
                name: "lane".into(),
                nets: vec![p, n],
                min: None,
                max: Some(20_000 * UM),
            });
        }
        // No mid-route layer changes: the F.Cu ribbon can only go round the wall.
        let rep = route_board(&mut b, &RouteOptions { pair_vias: false, ..RouteOptions::default() });
        assert!(rep.converged && rep.failed.is_empty() && rep.pairs[0].coupled, "{rep:#?}");
        assert_clean_and_connected(&b);
        let longest = [p, n].iter().map(|&x| router_engine::net_delay(&b, x).routed_mm()).fold(0.0, f64::max);
        (longest, rep.pairs[0].layer.clone(), router_engine::length_windows(&b))
    };
    let (free, layer, _) = build(false);
    assert!(free > 22.0 && layer.as_deref() == Some("F.Cu"), "round the wall on F.Cu: {free} mm on {layer:?}");
    let (bounded, layer, windows) = build(true);
    assert!(bounded <= 20.0 && layer.as_deref() != Some("F.Cu"), "{bounded} mm on {layer:?}");
    assert!(windows[0].nets.iter().all(|x| x.off_mm == 0.0), "{windows:#?}");
}

/// A net with both ends in pockets whose mouths other nets run across. At a high present
/// factor crossing them costs more than exploring the whole board, so its searches run
/// out of budget from either end; without a route it conflicts with nothing and the nets
/// across the mouths never move. The capped-price fallback routes it through them, and
/// the conflict makes them give way.
#[test]
fn a_net_boxed_in_by_other_nets_is_not_given_up() {
    let rules = Rules::new(NetClass::new("default", LayerRule::new(150 * UM, 150 * UM)));
    let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, mm(60.0, 20.0)));
    let mut b = Board::new("t", Stackup::kicad_signal(2), rules, outline);
    let boxed = b.add_net("BOXED", None).unwrap();
    for (k, x) in [(0, 3.0), (1, 54.0)] {
        // A pocket open at the top (y = 8 mm), the boxed net's pad inside it.
        keepout(&mut b, mm(x, 3.0), mm(x + 0.6, 8.0));
        keepout(&mut b, mm(x + 2.4, 3.0), mm(x + 3.0, 8.0));
        keepout(&mut b, mm(x, 3.0), mm(x + 3.0, 3.6));
        tp(&mut b, &format!("B{k}"), mm(x + 1.4, 5.0), 300 * UM, boxed);
        // A short net straight across the mouth; its pads leave no way past.
        let lid = b.add_net(format!("LID{k}"), None).unwrap();
        tp(&mut b, &format!("L{k}a"), mm(x - 0.6, 8.4), 300 * UM, lid);
        tp(&mut b, &format!("L{k}b"), mm(x + 3.6, 8.4), 300 * UM, lid);
    }
    let opts = RouteOptions { present_factor: 1e6, budget: 1500, ..RouteOptions::default() };
    let rep = route_board(&mut b, &opts);
    assert!(rep.converged && rep.failed.is_empty(), "{:#?} {:#?}", rep.failed, rep.iterations);
    assert_clean_and_connected(&b);
    // It fails from both ends first; the fallback route then shows up as conflicts.
    assert!(rep.iterations.len() >= 4 && rep.iterations.iter().any(|i| i.conflicts > 0), "{:#?}", rep.iterations);
}

/// A row of long pads at a pitch the routing lattice does not share (a QFP side: 0.5 mm
/// pitch, 0.3 mm pads, 0.2 mm lattice) leaves no dogleg from a pad's centre to a lattice
/// node that clears the next pad. Each pin is left straight along its pad to just past
/// the row, and joins the lattice from there.
#[test]
fn pins_of_a_fine_pitch_row_off_the_lattice_are_reached_through_their_pad_exits() {
    const PINS: usize = 8;
    let rules = Rules::new(NetClass::new("default", LayerRule::new(250 * UM, 200 * UM)));
    let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, mm(20.0, 14.0)));
    let mut b = Board::new("qfp-side", Stackup::kicad_signal(2), rules, outline);
    let lead =
        b.add_padstack(Padstack::smd("lead", LayerId(0), Shape::rect(Rect::new(mm(-0.15, -0.75), mm(0.15, 0.75)))));
    let pin = |k: usize| FootprintPin {
        name: k.to_string(),
        padstack: lead,
        offset: mm(0.5 * k as f64, 0.0),
        rotation_mdeg: 0,
    };
    let row = b.add_footprint(Footprint { name: "row".into(), pins: (0..PINS).map(pin).collect(), courtyard: None });
    // Pad centres at x = 8.05 + 0.5 k: never within 0.025 mm of a 0.2 mm lattice column,
    // which is all the room a 0.25 mm track has between 0.3 mm pads at 0.2 mm clearance.
    let u = b.place_component("U1", row, Placement::front(mm(8.05, 4.0), 0)).unwrap();
    let leads = b.component(u).pads.clone();
    for (k, &pad) in leads.iter().enumerate() {
        let net = b.add_net(format!("N{k}"), None).unwrap();
        b.connect_pad(pad, net).unwrap();
        tp(&mut b, &format!("T{k}"), mm(3.0 + 2.0 * k as f64, 11.0), 400 * UM, net);
    }
    let rep = route_board(&mut b, &RouteOptions::default());
    assert!(rep.converged && rep.failed.is_empty(), "{:?}", rep.failed);
    assert_eq!(rep.connections.len(), PINS);
    assert_clean_and_connected(&b);
    // Every lead with a neighbour on both sides is left along its own axis, to past the
    // end of the row (the two end leads may also leave sideways).
    for &pad in &leads[1..PINS - 1] {
        let at = b.pad(pad).position;
        let stub = b.tracks().map(|(_, t)| t).find(|t| t.seg.a == at || t.seg.b == at).expect("a track at the lead");
        assert_eq!(stub.seg.a.x, stub.seg.b.x, "lead {} is left sideways", b.pad(pad).pin);
        assert!((stub.seg.a.y - stub.seg.b.y).abs() >= (750 + 200 + 125) * UM);
    }
}
