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
        net: None,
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
            net: None,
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

/// A 1 mm class whose only way through is a 0.6 mm slot (keepouts from wall to wall).
fn slot_board(min_width: Option<i64>, current_a: Option<f64>) -> (Board, router_engine::RouteReport) {
    let mut b = board(1, false);
    let d = b.rules.default_class();
    let class = b.rules.class_mut(d);
    class.default_rule.trace_width = MM;
    class.min_trace_width = min_width;
    class.current_a = current_a;
    b.rules.class_width_is_minimum = false;
    let a = b.add_net("PWR", None).unwrap();
    tp(&mut b, "T1", mm(2.0, 10.0), 600 * UM, a);
    tp(&mut b, "T2", mm(18.0, 10.0), 600 * UM, a);
    keepout(&mut b, mm(9.0, 0.0), mm(11.0, 9.7));
    keepout(&mut b, mm(9.0, 10.3), mm(11.0, 20.0));
    let rep = route_board(&mut b, &RouteOptions::default());
    (b, rep)
}

#[test]
fn a_wide_class_falls_back_to_its_minimum_width_where_it_does_not_fit() {
    let (b, rep) = slot_board(Some(150 * UM), None);
    assert!(rep.converged && rep.failed.is_empty(), "{rep:#?}");
    assert_clean_and_connected(&b);
    assert!(rep.connections[0].narrowed);
    assert!(b.tracks().all(|(_, t)| t.width == 150 * UM), "the whole connection at the minimum");
    // Without a declared minimum there is nothing narrower to fall back to.
    let (_, rep) = slot_board(None, None);
    assert!(!rep.failed.is_empty(), "{rep:#?}");
    // The class's current needs ≈0.78 mm (2 A, 10 °C rise, outer 35 µm): not below that.
    let (_, rep) = slot_board(Some(150 * UM), Some(2.0));
    assert!(!rep.failed.is_empty(), "{rep:#?}");
    // A connection that fits keeps its full width.
    let mut b = board(1, false);
    let d = b.rules.default_class();
    b.rules.class_mut(d).default_rule.trace_width = MM;
    b.rules.class_mut(d).min_trace_width = Some(150 * UM);
    let a = b.add_net("PWR", None).unwrap();
    tp(&mut b, "T1", mm(2.0, 10.0), 600 * UM, a);
    tp(&mut b, "T2", mm(18.0, 10.0), 600 * UM, a);
    let rep = route_board(&mut b, &RouteOptions::default());
    assert!(rep.failed.is_empty() && !rep.connections[0].narrowed, "{rep:#?}");
    assert!(b.tracks().all(|(_, t)| t.width == MM));
}

#[test]
fn a_big_pad_whose_centre_is_blocked_is_reached_from_its_free_side() {
    // T1's centre is under a track keepout that leaves its left edge free (a 2.4 mm shield
    // pad beside a high-voltage pin's clearance ring, in miniature).
    let mut b = board(1, false);
    let a = b.add_net("SH", None).unwrap();
    tp(&mut b, "T1", mm(5.0, 10.0), 1_200 * UM, a);
    tp(&mut b, "T2", mm(1.0, 10.0), 300 * UM, a);
    let layers = b.stackup().all();
    b.add_keepout(Keepout {
        name: None,
        shape: Shape::rect(Rect::new(mm(4.5, 0.0), mm(20.0, 20.0))),
        layers,
        kind: KeepoutKind::Track,
        holes: Vec::new(),
        net: None,
    })
    .unwrap();
    let rep = route_board(&mut b, &RouteOptions::default());
    assert!(rep.converged && rep.failed.is_empty(), "{rep:#?}");
    assert_clean_and_connected(&b);
    assert!(b.tracks().all(|(_, t)| t.seg.a.x < mm(4.5, 0.0).x && t.seg.b.x < mm(4.5, 0.0).x));
}

#[test]
fn a_class_via_limit_is_kept_even_when_vias_would_be_cheaper() {
    // A wall on F.Cu only: under it costs two vias, round it about 14 mm more.
    let run = |max_vias: Option<u32>| {
        let mut b = board(2, true);
        let d = b.rules.default_class();
        b.rules.class_mut(d).max_vias = max_vias;
        let a = b.add_net("A", None).unwrap();
        tp(&mut b, "T1", mm(2.0, 3.0), 300 * UM, a);
        tp(&mut b, "T2", mm(18.0, 3.0), 300 * UM, a);
        b.add_keepout(Keepout {
            name: None,
            shape: Shape::rect(Rect::new(mm(9.0, 0.0), mm(11.0, 17.0))),
            layers: LayerSet::single(LayerId(0)),
            kind: KeepoutKind::All,
            holes: Vec::new(),
            net: None,
        })
        .unwrap();
        let rep = route_board(&mut b, &RouteOptions::default());
        assert!(rep.converged && rep.failed.is_empty(), "{rep:#?}");
        assert_clean_and_connected(&b);
        rep
    };
    let free = run(None);
    assert_eq!(free.connections[0].vias, 2, "{free:#?}");
    // One via cannot come back to F.Cu: a limit of 0 or 1 both go round the wall.
    for limit in [0, 1] {
        let rep = run(Some(limit));
        assert_eq!(rep.connections[0].vias, 0, "{rep:#?}");
        assert!(rep.connections[0].length_mm > free.connections[0].length_mm + 10.0, "{rep:#?}");
    }
    // A limit the route meets changes nothing.
    assert_eq!(run(Some(2)).connections[0].length_mm, free.connections[0].length_mm);
}

#[test]
fn a_signal_keeps_its_net_via_budget_across_connections() {
    // Three pads in three bays of F.Cu walled off from each other up to `wall` mm: each
    // connection can hop its wall by two vias, or go round over the top. A signal may
    // use 2 + 1 vias for 3 pads (`drc::layout::via_budget`), so one connection hops and
    // the other goes round; a supply net has no budget.
    let run = |kind: Option<router_core::board::NetKind>, wall: f64, opts: RouteOptions| {
        let mut b = board(2, true);
        let a = b.add_net("A", None).unwrap();
        if let Some(k) = kind {
            b.set_net_kind(a, k);
        }
        tp(&mut b, "T1", mm(2.0, 3.0), 300 * UM, a);
        tp(&mut b, "T2", mm(10.0, 3.0), 300 * UM, a);
        tp(&mut b, "T3", mm(18.0, 3.0), 300 * UM, a);
        for x in [6.0, 13.0] {
            b.add_keepout(Keepout {
                name: None,
                shape: Shape::rect(Rect::new(mm(x, 0.0), mm(x + 1.0, wall))),
                layers: LayerSet::single(LayerId(0)),
                kind: KeepoutKind::All,
                holes: Vec::new(),
                net: None,
            })
            .unwrap();
        }
        let rep = route_board(&mut b, &opts);
        assert!(rep.converged && rep.failed.is_empty(), "{rep:#?}");
        assert_clean_and_connected(&b);
        let budget = drc::layout::via_budget(&b, a);
        let warned = drc::layout::layout_rules(&b).iter().filter(|v| v.kind == drc::ViolationKind::ViaBudget).count();
        (b.vias().count(), budget, warned)
    };
    let power = Some(router_core::board::NetKind::Power);
    // A short wall: a via is cheaper than the 5 mm round it, until the budget is spent.
    let (free, budget, _) = run(power, 5.0, RouteOptions::default());
    assert_eq!((free, budget), (4, None), "both connections hop their wall");
    // Without budgets the signal hops both walls as the supply does.
    let off = RouteOptions { cleanup_via_budgets: false, ..RouteOptions::default() };
    let (free, budget, warned) = run(None, 5.0, off.clone());
    assert_eq!((free, budget, warned), (4, Some(3), 1), "routing without budgets ignores them");
    // By default the cleanup reroute routes the net again within its budget.
    let (vias, budget, warned) = run(None, 5.0, RouteOptions::default());
    assert_eq!(budget, Some(3));
    assert!(vias <= 3 && warned == 0, "{vias} vias");
    let budgets = RouteOptions { via_budgets: true, ..off };
    let (vias, budget, warned) = run(None, 5.0, budgets.clone());
    assert_eq!(budget, Some(3));
    assert!(vias <= 3 && warned == 0, "{vias} vias");
    // A tall wall: only the hard budget (the cleanup reroute's) sends one connection round.
    let (free, _, _) = run(power, 17.0, RouteOptions::default());
    assert_eq!(free, 4);
    let (vias, _, warned) = run(None, 17.0, RouteOptions { via_budget_cap: true, ..budgets });
    assert!(vias <= 3 && warned == 0, "{vias} vias");
}

#[test]
fn a_net_over_its_via_budget_moves_the_net_walling_it_in() {
    // Two walls on F.Cu cross the board, so A (F.Cu pads either side) crosses both on
    // B.Cu: two vias, its budget. X already runs down the middle on B.Cu (router copper,
    // from pad to pad by two vias), so A alone hops up between the walls and down again:
    // four. Routed alone again, A cannot do better; the rip-up (opt-in) routes A within
    // its budget with X's copper gone and X again round it, on F.Cu between the walls.
    let run = |opts: RouteOptions| {
        let mut b = board(2, true);
        let a = b.add_net("A", None).unwrap();
        let x = b.add_net("X", None).unwrap();
        tp(&mut b, "A1", mm(2.0, 10.0), 300 * UM, a);
        tp(&mut b, "A2", mm(18.0, 10.0), 300 * UM, a);
        tp(&mut b, "X1", mm(10.0, 1.0), 300 * UM, x);
        tp(&mut b, "X2", mm(10.0, 19.0), 300 * UM, x);
        for x0 in [6.0, 13.0] {
            b.add_keepout(Keepout {
                name: None,
                shape: Shape::rect(Rect::new(mm(x0, 0.0), mm(x0 + 1.0, 20.0))),
                layers: LayerSet::single(LayerId(0)),
                kind: KeepoutKind::All,
                holes: Vec::new(),
                net: None,
            })
            .unwrap();
        }
        // B.Cu past X's vias is closed, so X's copper there is a wall too.
        for (y0, y1) in [(0.0, 1.7), (18.3, 20.0)] {
            b.add_keepout(Keepout {
                name: None,
                shape: Shape::rect(Rect::new(mm(9.6, y0), mm(10.4, y1))),
                layers: LayerSet::single(LayerId(1)),
                kind: KeepoutKind::All,
                holes: Vec::new(),
                net: None,
            })
            .unwrap();
        }
        let via = b.rules.class(b.rules.default_class()).via_padstack.unwrap();
        let w = 150 * UM;
        b.add_track(x, LayerId(0), mm(10.0, 1.0), mm(10.0, 2.0), w, FixedState::Unfixed).unwrap();
        b.add_via(x, mm(10.0, 2.0), via, None, FixedState::Unfixed).unwrap();
        b.add_track(x, LayerId(1), mm(10.0, 2.0), mm(10.0, 18.0), w, FixedState::Unfixed).unwrap();
        b.add_via(x, mm(10.0, 18.0), via, None, FixedState::Unfixed).unwrap();
        b.add_track(x, LayerId(0), mm(10.0, 18.0), mm(10.0, 19.0), w, FixedState::Unfixed).unwrap();
        let rep = route_board(&mut b, &opts);
        assert!(rep.failed.is_empty(), "{rep:#?}");
        assert_clean_and_connected(&b);
        let vias = |n| b.vias().filter(|(_, v)| v.net == n).count();
        (vias(a), vias(x))
    };
    // X's copper stays as laid; only A is open.
    let keep = RouteOptions { remove_existing: false, ..RouteOptions::default() };
    let (a, x) = run(keep.clone());
    assert_eq!((a, x), (4, 2), "alone, A hops round X");
    let (a, x) = run(RouteOptions { budget_ripup: true, ..keep });
    assert!(a <= 2 && x <= 2, "A {a} vias, X {x} vias");
}

#[test]
fn a_via_budget_never_costs_a_connection() {
    // The wall reaches the far edge: the only way across hops it. The net's held vias
    // (budget spent) do not stop it being routed.
    let mut b = board(2, true);
    let a = b.add_net("A", None).unwrap();
    tp(&mut b, "T1", mm(2.0, 3.0), 300 * UM, a);
    tp(&mut b, "T2", mm(18.0, 3.0), 300 * UM, a);
    let via = b.rules.class(b.rules.default_class()).via_padstack.unwrap();
    for (y0, y) in [(3.0, 8.0), (8.0, 12.0)] {
        b.add_track(a, LayerId(0), mm(2.0, y0), mm(2.0, y), 150 * UM, FixedState::UserFixed).unwrap();
        b.add_via(a, mm(2.0, y), via, None, FixedState::UserFixed).unwrap();
    }
    b.add_keepout(Keepout {
        name: None,
        shape: Shape::rect(Rect::new(mm(9.0, 0.0), mm(11.0, 20.0))),
        layers: LayerSet::single(LayerId(0)),
        kind: KeepoutKind::All,
        holes: Vec::new(),
        net: None,
    })
    .unwrap();
    let rep = route_board(&mut b, &RouteOptions { via_budgets: true, via_budget_cap: true, ..RouteOptions::default() });
    assert!(rep.converged && rep.failed.is_empty(), "{rep:#?}");
    let rn = ratsnest(&b);
    assert_eq!(rn.incomplete_nets, 0, "{:?}", rn.airwires);
}

#[test]
fn a_via_budget_never_runs_over_a_held_pour() {
    // The bays of `a_signal_keeps_its_net_via_budget_across_connections` (short walls),
    // with a held ground pour on F.Cu over the walls' tops: the way round a wall runs
    // across it. Keeping the budget there would buy a via with a pour crossing, so both
    // connections hop their wall under it, as without the budget; the pour stays whole.
    use router_core::board::Zone;
    let run = |budgets: bool| {
        let mut b = board(2, true);
        let a = b.add_net("A", None).unwrap();
        let gnd = b.add_net("GND", None).unwrap();
        b.set_net_kind(gnd, router_core::board::NetKind::Ground);
        tp(&mut b, "T1", mm(2.0, 3.0), 300 * UM, a);
        tp(&mut b, "T2", mm(10.0, 3.0), 300 * UM, a);
        tp(&mut b, "T3", mm(18.0, 3.0), 300 * UM, a);
        tp(&mut b, "G1", mm(3.0, 10.0), 300 * UM, gnd);
        tp(&mut b, "G2", mm(17.0, 10.0), 300 * UM, gnd);
        for x in [6.0, 13.0] {
            b.add_keepout(Keepout {
                name: None,
                shape: Shape::rect(Rect::new(mm(x, 0.0), mm(x + 1.0, 5.0))),
                layers: LayerSet::single(LayerId(0)),
                kind: KeepoutKind::All,
                holes: Vec::new(),
                net: None,
            })
            .unwrap();
        }
        b.add_zone(Zone {
            name: None,
            net: gnd,
            layer: LayerId(0),
            outline: Polygon::from_rect(&Rect::new(mm(0.5, 4.2), mm(19.5, 12.0))),
            priority: 0,
            holes: Vec::new(),
            thermal: None,
            hatched: false,
            clearance: None,
            min_thickness: None,
            remove_islands: None,
        })
        .unwrap();
        // No pour repairs: the search alone keeps off the pour.
        let opts =
            RouteOptions { nets: Some(vec![a]), pour_repairs: 0, via_budgets: budgets, ..RouteOptions::default() };
        let rep = route_board(&mut b, &opts);
        assert!(rep.converged && rep.failed.is_empty(), "{rep:#?}");
        let over = b.tracks().any(|(_, t)| t.net == a && t.layer == LayerId(0) && t.seg.a.y.max(t.seg.b.y) > 4 * MM);
        (b.vias().count(), over, ratsnest(&b).incomplete_nets)
    };
    assert_eq!(run(false), (4, false, 0), "without the budget both connections hop");
    assert_eq!(run(true), (4, false, 0), "the budget is not kept across the held pour");
}

#[test]
fn a_class_stub_limit_hops_on_a_layer_that_uses_the_whole_barrel() {
    // A wall on F.Cu only; through vias. Hopping on an inner layer leaves the barrel below it
    // as a stub; hopping on B.Cu uses all of it.
    let mut b = board(4, true);
    let d = b.rules.default_class();
    b.rules.class_mut(d).max_via_stub = Some(UM);
    let a = b.add_net("A", None).unwrap();
    tp(&mut b, "T1", mm(2.0, 3.0), 300 * UM, a);
    tp(&mut b, "T2", mm(18.0, 3.0), 300 * UM, a);
    b.add_keepout(Keepout {
        name: None,
        shape: Shape::rect(Rect::new(mm(9.0, 0.0), mm(11.0, 17.0))),
        layers: LayerSet::single(LayerId(0)),
        kind: KeepoutKind::All,
        holes: Vec::new(),
        net: None,
    })
    .unwrap();
    let rep = route_board(&mut b, &RouteOptions::default());
    assert!(rep.converged && rep.failed.is_empty(), "{rep:#?}");
    assert_clean_and_connected(&b); // DRC checks the stubs too
    assert_eq!(rep.connections[0].vias, 2, "{rep:#?}");
    assert!(b.tracks().all(|(_, t)| t.layer == LayerId(0) || t.layer == LayerId(3)));
}

/// F.Cu over a GND plane (In1, drawn as a zone) with a 1 mm slot from the bottom edge up to
/// y = 8 mm at x = 10 mm; one net from (3, 3) to (17, 3) across it.
fn slotted_plane(impedance: Option<f64>) -> (Board, router_engine::RouteReport) {
    use router_core::board::Zone;
    use router_core::layer::Layer;
    let st = Stackup::new(vec![
        Layer::signal("F.Cu").with_thickness_below(100 * UM),
        Layer::plane("In1.Cu", None),
        Layer::signal("B.Cu"),
    ]);
    let rules = Rules::new(NetClass::new("default", LayerRule::new(150 * UM, 150 * UM)));
    let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, mm(20.0, 20.0)));
    let mut b = Board::new("slot", st, rules, outline.clone());
    let d = b.rules.default_class();
    b.rules.class_mut(d).impedance = impedance;
    let gnd = b.add_net("GND", None).unwrap();
    b.add_zone(Zone {
        name: None,
        net: gnd,
        layer: LayerId(1),
        outline,
        priority: 0,
        holes: vec![Polygon::from_rect(&Rect::new(mm(9.5, 0.0), mm(10.5, 8.0)))],
        thermal: None,
        hatched: false,
        clearance: None,
        min_thickness: None,
        remove_islands: None,
    })
    .unwrap();
    let a = b.add_net("A", None).unwrap();
    tp(&mut b, "T1", mm(3.0, 3.0), 300 * UM, a);
    tp(&mut b, "T2", mm(17.0, 3.0), 300 * UM, a);
    let rep = route_board(&mut b, &RouteOptions::default());
    assert!(rep.converged && rep.failed.is_empty(), "{rep:#?}");
    assert_clean_and_connected(&b);
    (b, rep)
}

#[test]
fn impedance_controlled_nets_go_around_a_slot_in_their_reference_plane() {
    let crosses = |b: &Board| {
        b.tracks().any(|(_, t)| {
            let (lo, hi) = (t.seg.a.x.min(t.seg.b.x), t.seg.a.x.max(t.seg.b.x));
            lo < 10 * MM && hi > 10 * MM && t.seg.a.y.min(t.seg.b.y) < 8 * MM
        })
    };
    // A plain net takes the straight line over the slot.
    let (b, rep) = slotted_plane(None);
    assert!(crosses(&b));
    assert!(rep.reference_gaps.is_empty(), "only return-sensitive nets are reported");
    // An impedance-controlled one goes around its end.
    let (b, rep) = slotted_plane(Some(50.0));
    assert!(!crosses(&b), "{:?}", b.tracks().map(|(_, t)| t.seg).collect::<Vec<_>>());
    assert!(rep.reference_gaps.is_empty(), "{:?}", rep.reference_gaps);
}

/// Copper laid back over a locked escape, and a route crossing itself, are tidied: the
/// doubled stretch and the escape's stub past the join go, the loop is broken, and the
/// layout checks find no duplicate, tee, crossing or dangling end.
/// Jogs (layout rule 7): a chain with needless bends is rebuilt by the simplest legal
/// route (here straight), and kept as it is when the simpler routes are blocked.
#[test]
fn the_optimiser_straightens_jogs() {
    let build = |blocked: bool| {
        let mut b = board(2, false);
        let a = b.add_net("A", None).unwrap();
        let (l, w, u) = (LayerId(0), 150 * UM, FixedState::Unfixed);
        tp(&mut b, "A1", mm(2.0, 5.0), 300 * UM, a);
        tp(&mut b, "A2", mm(10.0, 5.0), 300 * UM, a);
        for (p, q) in [
            ((2.0, 5.0), (4.0, 5.0)),
            ((4.0, 5.0), (5.0, 6.0)),
            ((5.0, 6.0), (7.0, 6.0)),
            ((7.0, 6.0), (8.0, 5.0)),
            ((8.0, 5.0), (10.0, 5.0)),
        ] {
            b.add_track(a, l, mm(p.0, p.1), mm(q.0, q.1), w, u).unwrap();
        }
        if blocked {
            let o = b.add_net("O", None).unwrap();
            tp(&mut b, "O1", mm(6.0, 3.0), 300 * UM, o);
            tp(&mut b, "O2", mm(6.0, 5.2), 300 * UM, o);
            b.add_track(o, l, mm(6.0, 3.0), mm(6.0, 5.2), w, u).unwrap();
        }
        b
    };
    let bends = |b: &router_core::Board| {
        drc::check(b).warnings.iter().filter(|w| w.kind == drc::ViolationKind::ExtraBends).count()
    };
    let mut b = build(false);
    assert_eq!(bends(&b), 1);
    let r = router_engine::optimize(&mut b, None, 10 * UM);
    assert_eq!(r.straightened, 1, "{r:?}");
    assert_eq!(bends(&b), 0);
    assert_eq!(b.tracks().count(), 1);
    assert_clean_and_connected(&b);
    // Another net's copper on the straight line: a lower two-bend hump clears it instead
    // of the four-bend bump, and nothing simpler fits, so no warning is left.
    let mut b = build(true);
    let r = router_engine::optimize(&mut b, None, 10 * UM);
    assert_eq!(r.straightened, 1, "{r:?}");
    assert_eq!(b.tracks().filter(|(_, t)| t.net == b.net_by_name("A").unwrap()).count(), 3);
    assert_eq!(bends(&b), 0);
    assert_clean_and_connected(&b);
}

/// The straightening never cuts another net's pour: a jog that goes round a strip of
/// pour joining two pads stays a jog rather than split the strip in two.
#[test]
fn the_optimiser_does_not_straighten_across_a_pour() {
    use router_core::board::Zone;
    let mut b = board(2, false);
    let a = b.add_net("A", None).unwrap();
    let g = b.add_net("G", None).unwrap();
    let (l, w, u) = (LayerId(0), 150 * UM, FixedState::Unfixed);
    tp(&mut b, "A1", mm(2.0, 5.0), 300 * UM, a);
    tp(&mut b, "A2", mm(10.0, 5.0), 300 * UM, a);
    // Two pads of G the strip joins, one on each side of the straight line.
    tp(&mut b, "G1", mm(6.0, 4.3), 100 * UM, g);
    tp(&mut b, "G2", mm(6.0, 5.6), 100 * UM, g);
    for (p, q) in [
        ((2.0, 5.0), (4.0, 5.0)),
        ((4.0, 5.0), (5.0, 6.0)),
        ((5.0, 6.0), (7.0, 6.0)),
        ((7.0, 6.0), (8.0, 5.0)),
        ((8.0, 5.0), (10.0, 5.0)),
    ] {
        b.add_track(a, l, mm(p.0, p.1), mm(q.0, q.1), w, u).unwrap();
    }
    b.add_zone(Zone {
        name: None,
        net: g,
        layer: l,
        outline: Polygon::from_rect(&Rect::new(mm(5.0, 4.0), mm(7.0, 5.8))),
        priority: 0,
        holes: Vec::new(),
        thermal: None,
        hatched: false,
        clearance: None,
        min_thickness: None,
        remove_islands: None,
    })
    .unwrap();
    let r = router_engine::optimize(&mut b, None, 10 * UM);
    assert_eq!(r.straightened, 0, "{r:?}");
    assert!(b.tracks().all(|(_, t)| t.seg.a.y.min(t.seg.b.y) >= 5 * MM), "nothing runs through the strip");
    assert_eq!(ratsnest(&b).incomplete_nets, 0);
}

/// The tidy never splits or merges user-locked copper, even where its own net tees onto it.
#[test]
fn the_tidy_leaves_locked_tracks_whole() {
    let mut b = board(2, false);
    let a = b.add_net("A", None).unwrap();
    tp(&mut b, "A1", mm(2.0, 5.0), 300 * UM, a);
    tp(&mut b, "A2", mm(10.0, 5.0), 300 * UM, a);
    tp(&mut b, "A3", mm(6.0, 8.0), 300 * UM, a);
    let (l, w) = (LayerId(0), 150 * UM);
    b.add_track(a, l, mm(2.0, 5.0), mm(6.0, 5.0), w, FixedState::UserFixed).unwrap();
    b.add_track(a, l, mm(6.0, 5.0), mm(10.0, 5.0), w, FixedState::UserFixed).unwrap();
    // A tee onto the locked line's join, and one onto its middle.
    b.add_track(a, l, mm(6.0, 8.0), mm(6.0, 5.0), w, FixedState::Unfixed).unwrap();
    b.add_track(a, l, mm(4.0, 7.0), mm(4.0, 5.0), w, FixedState::Unfixed).unwrap();
    b.add_track(a, l, mm(4.0, 7.0), mm(6.0, 8.0), w, FixedState::Unfixed).unwrap();
    router_engine::optimize(&mut b, None, 10 * UM);
    let locked: Vec<_> =
        b.tracks().filter(|(_, t)| t.fixed == FixedState::UserFixed).map(|(_, t)| (t.seg.a, t.seg.b)).collect();
    assert_eq!(locked.len(), 2, "{locked:?}");
    assert!(locked.contains(&(mm(2.0, 5.0), mm(6.0, 5.0))) && locked.contains(&(mm(6.0, 5.0), mm(10.0, 5.0))));
}

/// When only some nets are routed, the others' unlocked copper is held: routing, the
/// optimiser and the cleanup leave it exactly as it was, and it is unlocked again after.
#[test]
fn held_nets_keep_their_copper_exactly() {
    let mut b = board(2, true);
    let a = b.add_net("A", None).unwrap();
    let k = b.add_net("K", None).unwrap();
    tp(&mut b, "A1", mm(2.0, 3.0), 300 * UM, a);
    tp(&mut b, "A2", mm(10.0, 3.0), 300 * UM, a);
    tp(&mut b, "K1", mm(2.0, 8.0), 300 * UM, k);
    tp(&mut b, "K2", mm(10.0, 8.0), 300 * UM, k);
    // K's existing route: a jog the straightening would remove, and a square corner.
    let (l, w, u) = (LayerId(0), 150 * UM, FixedState::Unfixed);
    for (p, q) in
        [((2.0, 8.0), (4.0, 8.0)), ((4.0, 8.0), (4.0, 10.0)), ((4.0, 10.0), (10.0, 10.0)), ((10.0, 10.0), (10.0, 8.0))]
    {
        b.add_track(k, l, mm(p.0, p.1), mm(q.0, q.1), w, u).unwrap();
    }
    let snapshot = |b: &Board| {
        let mut v: Vec<_> =
            b.tracks().filter(|(_, t)| t.net == k).map(|(_, t)| (t.seg.a, t.seg.b, t.width, t.fixed)).collect();
        v.sort_by_key(|x| (x.0.x, x.0.y, x.1.x, x.1.y));
        v
    };
    let before = snapshot(&b);
    let held = router_engine::hold_other_nets(&mut b, &[a]);
    assert_eq!(held.len(), 4);
    let rep = route_board(&mut b, &RouteOptions { nets: Some(vec![a]), ..RouteOptions::default() });
    assert!(rep.failed.is_empty(), "{:?}", rep.failed);
    router_engine::optimize(&mut b, None, 10 * UM);
    held.release(&mut b);
    assert_eq!(snapshot(&b), before);
    assert_clean_and_connected(&b);
}

/// A held fan-out escape (pad, stub, via: the design's copper on a loaded board) is
/// continued from its via, so the via joins two layers instead of being left dangling by
/// a route that reaches the pad another way; the escape itself stays exactly as it was.
#[test]
fn a_held_escape_is_continued_from_its_via() {
    let mut b = board(2, true);
    let a = b.add_net("A", None).unwrap();
    tp(&mut b, "A1", mm(2.0, 5.0), 300 * UM, a);
    tp(&mut b, "A2", mm(12.0, 5.0), 300 * UM, a);
    let via = b.rules.class(b.rules.default_class()).via_padstack.unwrap();
    let (l0, w, u) = (LayerId(0), 150 * UM, FixedState::UserFixed);
    b.add_track(a, l0, mm(2.0, 5.0), mm(3.0, 6.0), w, u).unwrap();
    // Written a nanometre off the stub's end, as other tools do.
    b.add_via(a, mm(3.0, 6.0) + Point::new(-1, 0), via, None, u).unwrap();
    let dangling = |b: &Board| drc::check(b).warnings.iter().filter(|w| w.kind == drc::ViolationKind::Dangling).count();
    assert_eq!(dangling(&b), 1);
    let rep = route_board(&mut b, &RouteOptions { nets: Some(vec![a]), ..RouteOptions::default() });
    assert!(rep.failed.is_empty(), "{:?}", rep.failed);
    router_engine::optimize(&mut b, None, 10 * UM);
    assert_eq!(dangling(&b), 0);
    assert_eq!(b.tracks().filter(|(_, t)| t.fixed == u).count(), 1);
    assert_eq!(b.vias().filter(|(_, v)| v.fixed == u).count(), 1);
    assert_clean_and_connected(&b);
}

/// Rules 6 / 11 / 13 after negotiation: a plain net left with a hairpin is routed again
/// alone on the finished board and keeps the cleaner route.
#[test]
fn the_cleanup_reroutes_a_hairpin() {
    let mut b = board(2, true);
    let a = b.add_net("A", None).unwrap();
    tp(&mut b, "A1", mm(2.0, 5.0), 300 * UM, a);
    tp(&mut b, "A2", mm(10.0, 5.0), 300 * UM, a);
    let (l, w, u) = (LayerId(0), 150 * UM, FixedState::Unfixed);
    // Out, down and back: a U-turn within 4 mm, where the straight line is free.
    for (p, q) in [
        ((2.0, 5.0), (5.0, 5.0)),
        ((5.0, 5.0), (5.0, 7.0)),
        ((5.0, 7.0), (4.0, 7.0)),
        ((4.0, 7.0), (4.0, 9.0)),
        ((4.0, 9.0), (10.0, 9.0)),
        ((10.0, 9.0), (10.0, 5.0)),
    ] {
        b.add_track(a, l, mm(p.0, p.1), mm(q.0, q.1), w, u).unwrap();
    }
    let hairpins = |b: &Board| drc::check(b).warnings.iter().filter(|w| w.kind == drc::ViolationKind::Hairpin).count();
    assert!(hairpins(&b) > 0);
    let n = router_engine::cleanup_reroute(&mut b, &RouteOptions::default());
    assert_eq!(n, 1);
    assert_eq!(hairpins(&b), 0);
    assert_clean_and_connected(&b);
}

/// The strict tee rule: a plain signal net is a daisy chain. Four pads round a centre one
/// make a spanning tree with three track ends on the centre pad; the daisy-chain reroute
/// routes the net again pad to pad and keeps it (no pad or via with a third track end).
#[test]
fn a_star_net_is_routed_again_as_a_daisy_chain() {
    let star = |daisy: bool| {
        let mut b = board(2, true);
        let s = b.add_net("S", None).unwrap();
        tp(&mut b, "B", mm(10.0, 10.0), 300 * UM, s);
        tp(&mut b, "A", mm(6.0, 10.0), 300 * UM, s);
        tp(&mut b, "C", mm(14.0, 10.0), 300 * UM, s);
        tp(&mut b, "D", mm(10.0, 14.5), 300 * UM, s);
        let report = route_board(&mut b, &RouteOptions { daisy_chains: daisy, ..RouteOptions::default() });
        assert!(report.failed.is_empty(), "{:?}", report.failed);
        assert_clean_and_connected(&b);
        drc::layout::net_strict_tees(&b, s).len()
    };
    assert!(star(false) > 0, "the tree branches at the centre pad");
    assert_eq!(star(true), 0, "the chain enters and leaves each pad once");
}

/// Dead escape copper goes: a supply ball's drop via with no plane or zone of its net
/// (and its dog-bone), and an escape a route bypassed by a via in the ball's own pad.
#[test]
fn the_optimiser_removes_unused_escapes() {
    let mut b = board(2, true);
    let (l0, l1, w, e) = (LayerId(0), LayerId(1), 150 * UM, FixedState::EscapeLocked);
    let via = b.rules.class(b.rules.default_class()).via_padstack.unwrap();
    // VCC: joined on the surface; its drop via reaches nothing else.
    let vcc = b.add_net("VCC", None).unwrap();
    tp(&mut b, "P1", mm(2.0, 5.0), 300 * UM, vcc);
    tp(&mut b, "P2", mm(10.0, 5.0), 300 * UM, vcc);
    b.add_track(vcc, l0, mm(2.0, 5.0), mm(10.0, 5.0), w, FixedState::Unfixed).unwrap();
    b.add_track(vcc, l0, mm(2.0, 5.0), mm(2.6, 5.6), w, e).unwrap();
    b.add_via(vcc, mm(2.6, 5.6), via, None, e).unwrap();
    // S: routed on the back through vias in both pads; the surface escape is unused.
    let s = b.add_net("S", None).unwrap();
    tp(&mut b, "S1", mm(2.0, 10.0), 300 * UM, s);
    tp(&mut b, "S2", mm(10.0, 10.0), 300 * UM, s);
    b.add_track(s, l0, mm(2.0, 10.0), mm(3.0, 10.0), w, e).unwrap();
    b.add_via(s, mm(2.0, 10.0), via, None, FixedState::Unfixed).unwrap();
    b.add_via(s, mm(10.0, 10.0), via, None, FixedState::Unfixed).unwrap();
    b.add_track(s, l1, mm(2.0, 10.0), mm(10.0, 10.0), w, FixedState::Unfixed).unwrap();
    let dangling = |b: &Board| drc::check(b).warnings.iter().filter(|w| w.kind == drc::ViolationKind::Dangling).count();
    assert_eq!(dangling(&b), 2);
    router_engine::optimize(&mut b, None, 10 * UM);
    assert_eq!(dangling(&b), 0);
    assert!(b.tracks().all(|(_, t)| t.fixed != e), "escape copper left");
    assert_eq!(b.vias().count(), 2);
    assert_clean_and_connected(&b);
}

/// Rule 11: a signal branching at a free point is rejoined pad to pad (a daisy chain).
#[test]
fn the_optimiser_moves_free_point_branches_onto_pads() {
    let mut b = board(2, false);
    let a = b.add_net("A", None).unwrap();
    let (l, w, u) = (LayerId(0), 150 * UM, FixedState::Unfixed);
    tp(&mut b, "A1", mm(2.0, 5.0), 300 * UM, a);
    tp(&mut b, "A2", mm(10.0, 5.0), 300 * UM, a);
    tp(&mut b, "A3", mm(8.0, 7.0), 300 * UM, a);
    for (p, q) in [((2.0, 5.0), (6.0, 5.0)), ((6.0, 5.0), (10.0, 5.0)), ((6.0, 5.0), (8.0, 7.0))] {
        b.add_track(a, l, mm(p.0, p.1), mm(q.0, q.1), w, u).unwrap();
    }
    let branches = |b: &router_core::Board| {
        drc::check(b).warnings.iter().filter(|w| w.kind == drc::ViolationKind::BranchOffPad).count()
    };
    assert_eq!(branches(&b), 1);
    let r = router_engine::optimize(&mut b, None, 10 * UM);
    assert_eq!(r.rejoined, 1, "{r:?}");
    assert_eq!(branches(&b), 0);
    // A chain through the three pads: no point has more than two track ends off a pad.
    assert_clean_and_connected(&b);
}

/// Rule 11 on the lattice: a branch no simple route can move (another net walls every
/// 0–2-bend route in) is joined pad to pad by a search on the routing lattice, given one.
#[test]
fn the_optimiser_reroutes_walled_in_branches_on_the_lattice() {
    let mut b = board(2, false);
    let a = b.add_net("A", None).unwrap();
    let c = b.add_net("B", None).unwrap();
    let (l, w, u) = (LayerId(0), 150 * UM, FixedState::Unfixed);
    tp(&mut b, "A1", mm(2.0, 5.0), 300 * UM, a);
    tp(&mut b, "A2", mm(10.0, 5.0), 300 * UM, a);
    tp(&mut b, "A3", mm(6.0, 10.0), 300 * UM, a);
    for (p, q) in [((2.0, 5.0), (6.0, 5.0)), ((6.0, 5.0), (10.0, 5.0)), ((6.0, 5.0), (6.0, 10.0))] {
        b.add_track(a, l, mm(p.0, p.1), mm(q.0, q.1), w, u).unwrap();
    }
    // Another net's wall across the board, with a gap where the branch passes.
    for (p, q) in [((0.5, 7.5), (5.4, 7.5)), ((6.6, 7.5), (19.5, 7.5))] {
        b.add_track(c, l, mm(p.0, p.1), mm(q.0, q.1), w, FixedState::UserFixed).unwrap();
    }
    let branches = |b: &router_core::Board| {
        drc::check(b).warnings.iter().filter(|w| w.kind == drc::ViolationKind::BranchOffPad).count()
    };
    assert_eq!(branches(&b), 1);
    assert!(drc::check(&b).is_clean());
    // Simple routes alone leave it.
    let mut plain = b.clone();
    let r = router_engine::optimize(&mut plain, None, 10 * UM);
    assert_eq!((r.rejoined, r.branches_rerouted), (0, 0), "{r:?}");
    assert_eq!(branches(&plain), 1);
    // On the lattice it goes.
    let r = router_engine::optimize_on(&mut b, None, 10 * UM, Some((200 * UM, Point::ORIGIN)));
    assert_eq!((r.rejoined, r.branches_rerouted), (0, 1), "{r:?}");
    assert_eq!(branches(&b), 0);
    let hard = [
        drc::ViolationKind::SelfCrossing,
        drc::ViolationKind::MidTrackTee,
        drc::ViolationKind::Dangling,
        drc::ViolationKind::DuplicateSegment,
    ];
    // (The wall's own ends dangle by design.)
    assert!(!drc::check(&b).warnings.iter().any(|w| hard.contains(&w.kind) && b.item_net(w.a) == Some(a)));
    // Every vertex on the snap grid, and the wall untouched.
    assert!(b.tracks().all(|(_, t)| [t.seg.a, t.seg.b].iter().all(|p| p.x % (10 * UM) == 0 && p.y % (10 * UM) == 0)));
    assert_eq!(b.tracks().filter(|(_, t)| t.net == c).count(), 2);
    assert_clean_and_connected(&b);
}

/// The same on B.Cu: the lattice search runs on the branch's own layer, with that
/// layer's preferences (not the first routable layer's).
#[test]
fn the_optimiser_reroutes_walled_in_branches_on_the_back() {
    let mut b = board(2, false);
    let a = b.add_net("A", None).unwrap();
    let c = b.add_net("B", None).unwrap();
    let (l, w, u) = (LayerId(1), 150 * UM, FixedState::Unfixed);
    let ps = b.add_padstack(Padstack::smd("tp300", LayerId(0), Shape::circle(Point::ORIGIN, 300 * UM)));
    let fp = b.add_footprint(Footprint {
        name: "TP".into(),
        pins: vec![FootprintPin { name: "1".into(), padstack: ps, offset: Point::ORIGIN, rotation_mdeg: 0 }],
        courtyard: None,
    });
    for (name, at) in [("A1", mm(2.0, 5.0)), ("A2", mm(10.0, 5.0)), ("A3", mm(6.0, 10.0))] {
        let comp = b.place_component(name, fp, Placement::back(at, 0)).unwrap();
        let pad = b.component(comp).pads[0];
        assert!(b.pad(pad).shape_on(l).is_some() && b.pad(pad).shape_on(LayerId(0)).is_none());
        b.connect_pad(pad, a).unwrap();
    }
    for (p, q) in [((2.0, 5.0), (6.0, 5.0)), ((6.0, 5.0), (10.0, 5.0)), ((6.0, 5.0), (6.0, 10.0))] {
        b.add_track(a, l, mm(p.0, p.1), mm(q.0, q.1), w, u).unwrap();
    }
    for (p, q) in [((0.5, 7.5), (5.4, 7.5)), ((6.6, 7.5), (19.5, 7.5))] {
        b.add_track(c, l, mm(p.0, p.1), mm(q.0, q.1), w, FixedState::UserFixed).unwrap();
    }
    let branches = |b: &router_core::Board| {
        drc::check(b).warnings.iter().filter(|w| w.kind == drc::ViolationKind::BranchOffPad).count()
    };
    assert_eq!(branches(&b), 1);
    assert!(drc::check(&b).is_clean());
    let r = router_engine::optimize_on(&mut b, None, 10 * UM, Some((200 * UM, Point::ORIGIN)));
    assert_eq!((r.rejoined, r.branches_rerouted), (0, 1), "{r:?}");
    assert_eq!(branches(&b), 0);
    // All on B.Cu, on the snap grid, the wall untouched.
    assert!(b.tracks().all(|(_, t)| t.layer == l));
    assert!(b.tracks().all(|(_, t)| [t.seg.a, t.seg.b].iter().all(|p| p.x % (10 * UM) == 0 && p.y % (10 * UM) == 0)));
    assert_eq!(b.tracks().filter(|(_, t)| t.net == c).count(), 2);
    assert_eq!(b.vias().count(), 0);
    assert_clean_and_connected(&b);
}

#[test]
fn the_optimiser_tidies_doubled_and_crossing_copper() {
    let mut b = board(2, false);
    let a = b.add_net("A", None).unwrap();
    let c = b.add_net("B", None).unwrap();
    let (l, w, u) = (LayerId(0), 150 * UM, FixedState::Unfixed);
    tp(&mut b, "A1", mm(2.0, 5.0), 300 * UM, a);
    tp(&mut b, "A2", mm(10.0, 5.0), 300 * UM, a);
    b.add_track(a, l, mm(2.0, 5.0), mm(4.0, 5.0), w, FixedState::EscapeLocked).unwrap();
    for (p, q) in
        [((4.0, 5.0), (3.0, 5.0)), ((3.0, 5.0), (3.0, 8.0)), ((3.0, 8.0), (10.0, 8.0)), ((10.0, 8.0), (10.0, 5.0))]
    {
        b.add_track(a, l, mm(p.0, p.1), mm(q.0, q.1), w, u).unwrap();
    }
    tp(&mut b, "B1", mm(2.0, 12.0), 300 * UM, c);
    tp(&mut b, "B2", mm(10.0, 12.0), 300 * UM, c);
    for (p, q) in [
        ((2.0, 12.0), (8.0, 12.0)),
        ((8.0, 12.0), (8.0, 14.0)),
        ((8.0, 14.0), (6.0, 14.0)),
        ((6.0, 14.0), (6.0, 10.0)),
        ((6.0, 10.0), (10.0, 10.0)),
        ((10.0, 10.0), (10.0, 12.0)),
    ] {
        b.add_track(c, l, mm(p.0, p.1), mm(q.0, q.1), w, u).unwrap();
    }
    let kinds = [
        drc::ViolationKind::DuplicateSegment,
        drc::ViolationKind::MidTrackTee,
        drc::ViolationKind::SelfCrossing,
        drc::ViolationKind::Dangling,
    ];
    let count = |b: &router_core::Board| drc::check(b).warnings.iter().filter(|w| kinds.contains(&w.kind)).count();
    assert!(count(&b) >= 3);
    let r = router_engine::optimize(&mut b, None, 10 * UM);
    assert!(r.doubled_removed >= 2, "{r:?}");
    let left: Vec<String> =
        drc::check(&b).warnings.into_iter().filter(|w| kinds.contains(&w.kind)).map(|w| w.message).collect();
    assert!(left.is_empty(), "{left:#?}");
    // The escape now ends where the route joins it (less the corner's chamfer).
    let esc: Vec<_> = b.tracks().filter(|(_, t)| t.fixed == FixedState::EscapeLocked).map(|(_, t)| t.seg).collect();
    assert_eq!(esc.len(), 1);
    assert!(esc[0].length() > 0.4e6 && esc[0].length() <= 1e6, "{esc:?}");
    assert_clean_and_connected(&b);
}

#[test]
fn the_optimiser_reshapes_acute_junctions() {
    let mut b = board(2, false);
    let a = b.add_net("A", None).unwrap();
    let c = b.add_net("C", None).unwrap();
    let l = LayerId(0);
    let w = 150 * UM;
    // A: a corner doubling back at 45° at (5, 5) between pads at (2, 5) and (2, 8).
    tp(&mut b, "A1", mm(2.0, 5.0), 300 * UM, a);
    tp(&mut b, "A2", mm(2.0, 8.0), 300 * UM, a);
    b.add_track(a, l, mm(2.0, 5.0), mm(5.0, 5.0), w, FixedState::Unfixed).unwrap();
    b.add_track(a, l, mm(5.0, 5.0), mm(2.0, 8.0), w, FixedState::Unfixed).unwrap();
    // C: a track from (14, 16) ending at 45° on the middle of (10, 12)–(18, 12).
    tp(&mut b, "C1", mm(10.0, 12.0), 300 * UM, c);
    tp(&mut b, "C2", mm(18.0, 12.0), 300 * UM, c);
    tp(&mut b, "C3", mm(18.0, 16.0), 300 * UM, c);
    b.add_track(c, l, mm(10.0, 12.0), mm(18.0, 12.0), w, FixedState::Unfixed).unwrap();
    b.add_track(c, l, mm(18.0, 16.0), mm(17.0, 16.0), w, FixedState::Unfixed).unwrap();
    b.add_track(c, l, mm(17.0, 16.0), mm(13.0, 12.0), w, FixedState::Unfixed).unwrap();
    let acute = |b: &router_core::Board| {
        drc::check(b).warnings.into_iter().filter(|w| w.kind == drc::ViolationKind::AcuteAngle).collect::<Vec<_>>()
    };
    assert_eq!(acute(&b).len(), 2);
    let r = router_engine::optimize(&mut b, None, 10 * UM);
    assert_eq!(r.acute_fixed, 2, "{r:?}");
    let left = acute(&b);
    assert!(left.is_empty(), "{left:#?}");
    assert_clean_and_connected(&b);
}

/// A through-hole pin at (4, 10) and an SMD test point at (16, 10), one net, through vias.
fn pin_board(max_stub: Option<i64>) -> (Board, router_engine::RouteReport) {
    let mut b = board(4, true);
    let d = b.rules.default_class();
    b.rules.class_mut(d).max_via_stub = max_stub;
    let a = b.add_net("A", None).unwrap();
    let all = b.stackup().all();
    let ps = b.add_padstack(Padstack::through("pin", all, Shape::circle(Point::ORIGIN, 400 * UM), 500 * UM));
    let fp = b.add_footprint(Footprint {
        name: "J".into(),
        pins: vec![FootprintPin { name: "1".into(), padstack: ps, offset: Point::ORIGIN, rotation_mdeg: 0 }],
        courtyard: None,
    });
    let c = b.place_component("J1", fp, Placement::front(mm(4.0, 10.0), 0)).unwrap();
    let pad = b.component(c).pads[0];
    b.connect_pad(pad, a).unwrap();
    tp(&mut b, "T1", mm(16.0, 10.0), 300 * UM, a);
    let rep = route_board(&mut b, &RouteOptions::default());
    assert!(rep.converged && rep.failed.is_empty(), "{rep:#?}");
    assert_clean_and_connected(&b);
    (b, rep)
}

#[test]
fn a_stub_limited_through_hole_pin_is_left_from_the_far_layer() {
    let at_pin = |b: &Board| -> Vec<LayerId> {
        b.tracks()
            .filter(|(_, t)| {
                (t.seg.a - mm(4.0, 10.0)).norm2() < (400 * UM as i128).pow(2)
                    || (t.seg.b - mm(4.0, 10.0)).norm2() < (400 * UM as i128).pow(2)
            })
            .map(|(_, t)| t.layer)
            .collect()
    };
    // Unlimited: straight across F.Cu, no via.
    let (mut b, _) = pin_board(None);
    assert_eq!(at_pin(&b), [LayerId(0)]);
    // DRC flags that pin once the class limits stubs: all of the barrel below F.Cu is stub.
    let d = b.rules.default_class();
    b.rules.class_mut(d).max_via_stub = Some(UM);
    let r = drc::check(&b);
    assert_eq!(r.violations.len(), 1, "{:#?}", r.violations);
    assert!(r.violations[0].message.starts_with("pin stub"), "{}", r.violations[0].message);
    // Limited: the pin is left on B.Cu, the far side from the component; DRC (which checks
    // pin stubs too) stays clean.
    let (b, _) = pin_board(Some(UM));
    assert_eq!(at_pin(&b), [LayerId(3)], "{:?}", b.tracks().map(|(_, t)| (t.layer, t.seg)).collect::<Vec<_>>());
}

#[test]
fn an_edge_margin_keeps_a_net_off_the_edge_but_lets_it_reach_edge_pads() {
    let run = |margin: Option<i64>| {
        let mut b = board(2, false);
        let d = b.rules.default_class();
        b.rules.class_mut(d).edge_margin = margin;
        let a = b.add_net("A", None).unwrap();
        tp(&mut b, "T1", mm(3.0, 2.0), 300 * UM, a);
        tp(&mut b, "T2", mm(17.0, 2.0), 300 * UM, a);
        let rep = route_board(&mut b, &RouteOptions::default());
        assert!(rep.converged && rep.failed.is_empty(), "{rep:#?}");
        assert_clean_and_connected(&b);
        // Track length with both ends within 3 mm of the bottom edge (mm).
        let near: f64 = b
            .tracks()
            .filter(|(_, t)| t.seg.a.y < 3 * MM && t.seg.b.y < 3 * MM)
            .map(|(_, t)| (t.seg.b - t.seg.a).length())
            .sum::<f64>()
            / 1e6;
        let warned = drc::check(&b).warnings.iter().any(|w| w.kind == drc::ViolationKind::EdgeMargin);
        (near, warned)
    };
    let (near, warned) = run(None);
    assert!(near > 13.0 && !warned, "{near}");
    // With a 3 mm margin the run climbs away from the edge; only the ends near the pads,
    // which sit inside the margin, stay there (and DRC still mentions them).
    let (near, warned) = run(Some(3 * MM));
    assert!(near < 4.0 && warned, "{near}");
}

#[test]
fn phase_bumps_rise_at_most_twice_the_pair_gap() {
    let (w, gap) = (100 * UM, 100 * UM);
    let mut b = board(2, false);
    let diff = b.rules.add_class(NetClass::new("DIFF", LayerRule::diff(w, gap, 120 * UM)));
    b.rules.class_mut(diff).intra_pair_skew_tolerance_ps = Some(0.5);
    b.rules.class_mut(diff).max_uncoupled_length = Some(MM);
    let (p, n) = (b.add_net("CLK_P", Some(diff)).unwrap(), b.add_net("CLK_N", Some(diff)).unwrap());
    b.add_diff_pair("CLK", p, n, Some(diff)).unwrap();
    tp(&mut b, "P1", mm(2.0, 6.2), 125 * UM, p);
    tp(&mut b, "N1", mm(2.0, 5.8), 125 * UM, n);
    tp(&mut b, "P2", mm(13.8, 18.0), 125 * UM, p);
    tp(&mut b, "N2", mm(14.2, 18.0), 125 * UM, n);
    let rep = route_board(&mut b, &RouteOptions::default());
    assert!(rep.converged && rep.failed.is_empty(), "{rep:#?}");
    assert_clean_and_connected(&b);
    let pr = &rep.pairs[0];
    assert!(pr.coupled && pr.bumps >= 1 && pr.skew_ps.abs() <= 0.5, "{pr:#?}");
    // The bumped leg (P, inside the bends) never strays more than 2 gaps beyond the coupled
    // spacing from N, outside the breakouts.
    let n_segs: Vec<router_core::Segment> = b.tracks().filter(|(_, t)| t.net == n).map(|(_, t)| t.seg).collect();
    let to_n = |q: Point| n_segs.iter().map(|s| s.dist_to_point(q)).fold(f64::INFINITY, f64::min);
    // The coupled offset, from the middle of P's longest run (on a diagonal the grid makes
    // it a little more than w + gap).
    let run = b.tracks().filter(|(_, t)| t.net == p).map(|(_, t)| t.seg).max_by_key(|s| (s.b - s.a).norm2()).unwrap();
    let pitch = to_n(Point::new((run.a.x + run.b.x) / 2, (run.a.y + run.b.y) / 2));
    assert!(pitch < (w + gap) as f64 * 1.5, "{pitch}");
    for (_, t) in b.tracks().filter(|(_, t)| t.net == p) {
        for q in [t.seg.a, t.seg.b] {
            if (q - mm(2.0, 6.2)).length() < 1.5e6 || (q - mm(13.8, 18.0)).length() < 1.5e6 {
                continue;
            }
            let d = to_n(q);
            assert!(d <= pitch + 2.0 * gap as f64 + 15_000.0, "P vertex {q:?} is {d} nm from N");
        }
    }
}

/// A one-pin SMD pad of radius `r` on `layer`, connected to `net`.
fn smd_on(b: &mut Board, name: &str, at: Point, r: i64, layer: LayerId, net: NetId) {
    let ps = b.add_padstack(Padstack::smd(format!("{name}_ps"), layer, Shape::circle(Point::ORIGIN, r)));
    let fp = b.add_footprint(Footprint {
        name: name.into(),
        pins: vec![FootprintPin { name: "1".into(), padstack: ps, offset: Point::ORIGIN, rotation_mdeg: 0 }],
        courtyard: None,
    });
    let c = b.place_component(name, fp, Placement::front(at, 0)).unwrap();
    let pad = b.component(c).pads[0];
    b.connect_pad(pad, net).unwrap();
}

#[test]
fn a_pair_changing_reference_plane_gets_one_symmetric_stitching_via() {
    use router_core::layer::Layer;
    // F.Cu over a GND plane, B.Cu over another GND plane: changing between them moves the
    // return current from one plane to the other.
    let st = Stackup::new(vec![
        Layer::signal("F.Cu").with_thickness_below(200 * UM),
        Layer::plane("In1.Cu", Some("GND")).with_thickness_below(1_000 * UM),
        Layer::plane("In2.Cu", Some("GND")).with_thickness_below(200 * UM),
        Layer::signal("B.Cu"),
    ]);
    let rules = Rules::new(NetClass::new("default", LayerRule::new(150 * UM, 150 * UM)));
    let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, mm(20.0, 20.0)));
    let mut b = Board::new("t", st, rules, outline);
    let all = b.stackup().all();
    let via = b.add_padstack(Padstack::through("Via", all, Shape::circle(Point::ORIGIN, 250 * UM), 250 * UM));
    let d = b.rules.default_class();
    b.rules.class_mut(d).via_padstack = Some(via);
    b.add_net("GND", None).unwrap();
    let diff = b.rules.add_class(NetClass::new("DIFF", LayerRule::diff(150 * UM, 200 * UM, 200 * UM)));
    b.rules.class_mut(diff).via_padstack = Some(via);
    b.rules.class_mut(diff).require_stitching_via_radius = Some(1_500 * UM);
    b.rules.class_mut(diff).max_uncoupled_length = Some(2 * MM);
    let (p, n) = (b.add_net("D_P", Some(diff)).unwrap(), b.add_net("D_N", Some(diff)).unwrap());
    b.add_diff_pair("D", p, n, Some(diff)).unwrap();
    smd_on(&mut b, "P1", mm(3.0, 10.25), 150 * UM, LayerId(0), p);
    smd_on(&mut b, "N1", mm(3.0, 9.75), 150 * UM, LayerId(0), n);
    smd_on(&mut b, "P2", mm(17.0, 10.25), 150 * UM, LayerId(3), p);
    smd_on(&mut b, "N2", mm(17.0, 9.75), 150 * UM, LayerId(3), n);
    let rep = route_board(&mut b, &RouteOptions::default());
    assert!(rep.converged && rep.failed.is_empty(), "{rep:#?}");
    assert_clean_and_connected(&b);
    assert!(rep.stitching_vias >= 1 && rep.stitching_missing == 0, "{rep:#?}");
    let gnd = b.net_by_name("GND").unwrap();
    let vias = |net: NetId| -> Vec<Point> { b.vias().filter(|(_, v)| v.net == net).map(|(_, v)| v.position).collect() };
    let (pv, nv, gv) = (vias(p), vias(n), vias(gnd));
    assert!(!pv.is_empty() && !nv.is_empty(), "the pair changes layer");
    // One GND via per P/N via pair, each about as far from the P via as from the N via.
    assert_eq!(gv.len(), pv.len().min(nv.len()), "P {pv:?} N {nv:?} GND {gv:?}");
    for &g in &gv {
        let near = |vs: &[Point]| vs.iter().map(|&v| (v - g).length()).fold(f64::INFINITY, f64::min);
        let (dp, dn) = (near(&pv), near(&nv));
        assert!((dp - dn).abs() <= 120_000.0, "GND via {g:?}: {dp} from P, {dn} from N");
    }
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

#[test]
fn digital_nets_go_around_the_analog_section() {
    let mut b = board(2, true);
    let clk = b.add_net("CLK", None).unwrap();
    tp(&mut b, "TP1", mm(2.0, 10.0), 300 * UM, clk);
    tp(&mut b, "TP2", mm(18.0, 10.0), 300 * UM, clk);
    let analog = b.rules.add_class(NetClass::new("ANALOG", LayerRule::new(150 * UM, 150 * UM)));
    let section = Polygon::from_rect(&Rect::new(mm(6.0, 6.0), mm(14.0, 14.0)));
    b.partitions.push(router_core::board::Partition { name: "ANALOG".into(), outline: section, classes: vec![analog] });
    route_board(&mut b, &RouteOptions::default());
    assert_clean_and_connected(&b);
    let w: Vec<_> = drc::partitions(&b);
    assert!(w.is_empty(), "the clock crosses the analog section: {w:#?}");
}

/// Three nets cross from an analog section to the digital side of a split ground: with a
/// bridge declared at the middle of the boundary every crossing goes over it, where the
/// same nets routed without one cross straight (DRC flags those against the bridge).
#[test]
fn crossings_of_a_split_ground_go_over_its_bridge() {
    let build = || {
        let mut b = board(2, true);
        let analog = b.rules.add_class(NetClass::new("ANALOG", LayerRule::new(150 * UM, 150 * UM)));
        let section = Polygon::from_rect(&Rect::new(mm(0.0, 0.0), mm(10.0, 20.0)));
        b.partitions.push(router_core::board::Partition {
            name: "ANALOG".into(),
            outline: section,
            classes: vec![analog],
        });
        for (k, y) in [4.0, 10.0, 16.0].into_iter().enumerate() {
            let net = b.add_net(format!("D{k}"), None).unwrap();
            tp(&mut b, &format!("TA{k}"), mm(4.0, y), 300 * UM, net);
            tp(&mut b, &format!("TD{k}"), mm(16.0, y), 300 * UM, net);
        }
        b
    };
    let bridge = router_core::board::Bridge {
        name: "ADC".into(),
        outline: Polygon::from_rect(&Rect::new(mm(9.0, 8.0), mm(11.0, 12.0))),
    };
    let mut plain = build();
    route_board(&mut plain, &RouteOptions::default());
    assert_clean_and_connected(&plain);
    plain.bridges.push(bridge.clone());
    assert!(!drc::bridge_crossings(&plain).is_empty(), "straight routes should cross off the bridge");
    let mut b = build();
    b.bridges.push(bridge);
    let rep = route_board(&mut b, &RouteOptions::default());
    assert!(rep.converged && rep.failed.is_empty(), "{:?}", rep.failed);
    assert_clean_and_connected(&b);
    let w = drc::bridge_crossings(&b);
    assert!(w.is_empty(), "{w:#?}");
}

#[test]
fn pins_sit_in_their_section() {
    let mut b = board(2, true);
    let analog = b.rules.add_class(NetClass::new("ANALOG", LayerRule::new(150 * UM, 150 * UM)));
    let section = Polygon::from_rect(&Rect::new(mm(6.0, 6.0), mm(14.0, 14.0)));
    b.partitions.push(router_core::board::Partition { name: "ANALOG".into(), outline: section, classes: vec![analog] });
    let (ain, clk) = (b.add_net("AIN", Some(analog)).unwrap(), b.add_net("CLK", None).unwrap());
    tp(&mut b, "TP1", mm(10.0, 10.0), 300 * UM, ain);
    tp(&mut b, "TP2", mm(2.0, 10.0), 300 * UM, clk);
    assert!(drc::partition_placements(&b).is_empty());
    tp(&mut b, "TP3", mm(12.0, 12.0), 300 * UM, clk);
    tp(&mut b, "TP4", mm(18.0, 18.0), 300 * UM, ain);
    let w = drc::partition_placements(&b);
    assert_eq!(w.len(), 2, "{w:#?}");
    assert!(w[0].message.starts_with("partition placement: TP3 has 1 signal pin(s)"), "{}", w[0].message);
}

#[test]
fn split_grounds_are_flagged() {
    let mut b = board(2, true);
    let (gnd, agnd) = (b.add_net("GND", None).unwrap(), b.add_net("AGND", None).unwrap());
    tp(&mut b, "TP1", mm(5.0, 10.0), 300 * UM, gnd);
    assert!(drc::split_grounds(&b).is_empty());
    tp(&mut b, "TP2", mm(15.0, 10.0), 300 * UM, agnd);
    let w = drc::split_grounds(&b);
    assert_eq!(w.len(), 1);
    assert!(w[0].message.starts_with("split ground: 2 ground nets (AGND, GND)"), "{}", w[0].message);
}

#[test]
fn high_current_layer_changes_get_via_arrays() {
    let mut b = board(2, true);
    let d = b.rules.default_class();
    b.rules.class_mut(d).current_a = Some(3.0);
    let net = b.add_net("VBUS", None).unwrap();
    smd_on(&mut b, "TOP", mm(3.0, 10.0), 400 * UM, LayerId(0), net);
    smd_on(&mut b, "BOT", mm(17.0, 10.0), 400 * UM, LayerId(1), net);
    let report = route_board(&mut b, &RouteOptions::default());
    assert_clean_and_connected(&b);
    assert!(report.current_vias > 0, "{report:#?}");
    let w = drc::via_currents(&b);
    assert!(w.is_empty(), "{w:#?}");
}

#[test]
fn tracks_cross_flex_bends_square() {
    let mut b = board(2, true);
    let net = b.add_net("S", None).unwrap();
    tp(&mut b, "TP1", mm(3.0, 4.0), 300 * UM, net);
    tp(&mut b, "TP2", mm(17.0, 16.0), 300 * UM, net);
    let outline = Polygon::from_rect(&Rect::new(mm(8.0, 0.5), mm(12.0, 19.5)));
    b.bend_areas.push(router_core::board::BendArea { name: "FOLD".into(), outline, axis_mdeg: 90_000 });
    route_board(&mut b, &RouteOptions::default());
    assert_clean_and_connected(&b);
    let w = drc::flex_bends(&b);
    assert!(w.is_empty(), "{w:#?}");
}

#[test]
fn fast_multi_pin_nets_are_daisy_chained() {
    let mut b = board(2, true);
    let d = b.rules.default_class();
    b.rules.class_mut(d).rise_time_ps = Some(100.0);
    let net = b.add_net("CLK", None).unwrap();
    for (k, at) in [mm(2.0, 10.0), mm(10.0, 10.0), mm(18.0, 10.0), mm(10.0, 17.0)].into_iter().enumerate() {
        tp(&mut b, &format!("TP{k}"), at, 300 * UM, net);
    }
    route_board(&mut b, &RouteOptions::default());
    assert_clean_and_connected(&b);
    let w = drc::topology_stubs(&b);
    assert!(w.is_empty(), "{w:#?}");
}

#[test]
fn crosstalk_rule_keeps_neighbours_apart() {
    let mut b = board(2, true);
    let d = b.rules.default_class();
    b.rules.class_mut(d).max_parallel_length = Some(3 * MM);
    b.rules.class_mut(d).parallel_gap = Some(MM);
    let (x, y) = (b.add_net("X", None).unwrap(), b.add_net("Y", None).unwrap());
    tp(&mut b, "TP1", mm(2.0, 10.0), 300 * UM, x);
    tp(&mut b, "TP2", mm(18.0, 10.0), 300 * UM, x);
    tp(&mut b, "TP3", mm(2.0, 11.0), 300 * UM, y);
    tp(&mut b, "TP4", mm(18.0, 11.0), 300 * UM, y);
    route_board(&mut b, &RouteOptions::default());
    assert_clean_and_connected(&b);
    let w = drc::parallel_runs(&b);
    assert!(w.is_empty(), "{w:#?}");
}

#[test]
fn crosstalk_rule_keeps_adjacent_layers_apart() {
    let mut b = board(4, true);
    let d = b.rules.default_class();
    b.rules.class_mut(d).max_parallel_length = Some(3 * MM);
    b.rules.class_mut(d).parallel_gap = Some(MM);
    let (x, y) = (b.add_net("X", None).unwrap(), b.add_net("Y", None).unwrap());
    let st = b.stackup();
    let rise = (st.layer_z(LayerId(1)) - st.layer_z(LayerId(0))).abs();
    assert!(rise < MM, "layers closer than the gap: {rise} nm");
    smd_on(&mut b, "X1", mm(2.0, 10.0), 300 * UM, LayerId(0), x);
    smd_on(&mut b, "X2", mm(18.0, 10.0), 300 * UM, LayerId(0), x);
    smd_on(&mut b, "Y1", mm(2.0, 10.3), 300 * UM, LayerId(1), y);
    smd_on(&mut b, "Y2", mm(18.0, 10.3), 300 * UM, LayerId(1), y);
    route_board(&mut b, &RouteOptions::default());
    assert_clean_and_connected(&b);
    let w = drc::parallel_runs(&b);
    assert!(w.is_empty(), "{w:#?}");
}

#[test]
fn weave_bounded_pairs_zig_zag() {
    let mut b = board(2, false);
    let diff = b.rules.add_class(NetClass::new("DIFF", LayerRule::diff(100 * UM, 120 * UM, 200 * UM)));
    b.rules.class_mut(diff).max_uncoupled_length = Some(MM);
    b.rules.class_mut(diff).max_weave_run = Some(5 * MM);
    let (p, n) = (b.add_net("D_P", Some(diff)).unwrap(), b.add_net("D_N", Some(diff)).unwrap());
    b.add_diff_pair("D", p, n, Some(diff)).unwrap();
    tp(&mut b, "P1", mm(2.0, 10.2), 125 * UM, p);
    tp(&mut b, "N1", mm(2.0, 9.8), 125 * UM, n);
    tp(&mut b, "P2", mm(18.0, 10.2), 125 * UM, p);
    tp(&mut b, "N2", mm(18.0, 9.8), 125 * UM, n);
    let rep = route_board(&mut b, &RouteOptions::default());
    assert!(rep.converged && rep.failed.is_empty(), "{rep:#?}");
    assert_clean_and_connected(&b);
    assert!(rep.pairs[0].coupled, "{:#?}", rep.pairs[0]);
    let w = drc::weave_runs(&b);
    assert!(w.is_empty(), "{w:#?}");
}

#[test]
fn conductors_are_staggered_through_flex_bends() {
    let mut b = board(2, false);
    let (x, y) = (b.add_net("X", None).unwrap(), b.add_net("Y", None).unwrap());
    smd_on(&mut b, "X1", mm(2.0, 10.0), 300 * UM, LayerId(0), x);
    smd_on(&mut b, "X2", mm(18.0, 10.0), 300 * UM, LayerId(0), x);
    smd_on(&mut b, "Y1", mm(2.0, 10.0), 300 * UM, LayerId(1), y);
    smd_on(&mut b, "Y2", mm(18.0, 10.0), 300 * UM, LayerId(1), y);
    let outline = Polygon::from_rect(&Rect::new(mm(8.0, 0.5), mm(12.0, 19.5)));
    b.bend_areas.push(router_core::board::BendArea { name: "FOLD".into(), outline, axis_mdeg: 90_000 });
    route_board(&mut b, &RouteOptions::default());
    assert_clean_and_connected(&b);
    let w = drc::flex_bends(&b);
    assert!(w.is_empty(), "{w:#?}");
}

#[test]
fn crosstalk_rule_keeps_clear_of_fixed_tracks() {
    let mut b = board(2, false);
    let d = b.rules.default_class();
    b.rules.class_mut(d).max_parallel_length = Some(3 * MM);
    b.rules.class_mut(d).parallel_gap = Some(MM);
    let (x, y) = (b.add_net("X", None).unwrap(), b.add_net("Y", None).unwrap());
    tp(&mut b, "TP1", mm(2.0, 10.0), 300 * UM, x);
    tp(&mut b, "TP2", mm(18.0, 10.0), 300 * UM, x);
    b.add_track(x, LayerId(0), mm(2.0, 10.0), mm(18.0, 10.0), 150 * UM, FixedState::UserFixed).unwrap();
    tp(&mut b, "TP3", mm(2.0, 11.0), 300 * UM, y);
    tp(&mut b, "TP4", mm(18.0, 11.0), 300 * UM, y);
    route_board(&mut b, &RouteOptions::default());
    assert_clean_and_connected(&b);
    let w = drc::parallel_runs(&b);
    assert!(w.is_empty(), "{w:#?}");
}

#[test]
fn decoupling_drops_land_beside_the_pads() {
    use router_core::board::Zone;
    use router_core::layer::Layer;
    let st = Stackup::new(vec![
        Layer::signal("F.Cu").with_thickness_below(100 * UM),
        Layer::plane("In1.Cu", None),
        Layer::signal("B.Cu"),
    ]);
    let rules = Rules::new(NetClass::new("default", LayerRule::new(150 * UM, 150 * UM)));
    let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, mm(20.0, 20.0)));
    let mut b = Board::new("decap", st, rules, outline.clone());
    let all = b.stackup().all();
    let via = b.add_padstack(Padstack::through("Via", all, Shape::circle(Point::ORIGIN, 250 * UM), 250 * UM));
    let d = b.rules.default_class();
    b.rules.class_mut(d).via_padstack = Some(via);
    let gnd = b.add_net("GND", None).unwrap();
    let vcc = b.add_net("VCC", None).unwrap();
    b.add_zone(Zone {
        name: None,
        net: gnd,
        layer: LayerId(1),
        outline,
        priority: 0,
        holes: vec![],
        thermal: None,
        hatched: false,
        clearance: None,
        min_thickness: None,
        remove_islands: None,
    })
    .unwrap();
    let ps = b.add_padstack(Padstack::smd(
        "cap",
        LayerId(0),
        Shape::rect(Rect::from_center(Point::ORIGIN, 250 * UM, 300 * UM)),
    ));
    let fp = b.add_footprint(Footprint {
        name: "C0402".into(),
        pins: vec![
            FootprintPin { name: "1".into(), padstack: ps, offset: Point::new(-500 * UM, 0), rotation_mdeg: 0 },
            FootprintPin { name: "2".into(), padstack: ps, offset: Point::new(500 * UM, 0), rotation_mdeg: 0 },
        ],
        courtyard: None,
    });
    let c = b.place_component("C1", fp, Placement::front(mm(10.0, 10.0), 0)).unwrap();
    let (p1, p2) = (b.component(c).pads[0], b.component(c).pads[1]);
    b.connect_pad(p1, vcc).unwrap();
    b.connect_pad(p2, gnd).unwrap();
    tp(&mut b, "TP1", mm(3.0, 3.0), 300 * UM, gnd);
    route_board(&mut b, &RouteOptions::default());
    assert_clean_and_connected(&b);
    assert!(b.vias().any(|(_, v)| v.net == gnd), "the GND pad drops to the plane");
    let w = drc::decoupling_via_ends(&b);
    assert!(w.is_empty(), "{w:#?}");
}

#[test]
fn the_optimiser_breaks_sliver_loops_in_a_net() {
    let mut b = board(2, false);
    let a = b.add_net("A", None).unwrap();
    tp(&mut b, "T1", mm(2.0, 5.0), 300 * UM, a);
    tp(&mut b, "T2", mm(8.0, 5.0), 300 * UM, a);
    let w = 200 * UM;
    // Two routes of one connection, 0.1 mm apart, rejoining at (6, 5): a sliver loop
    // whose junction is an acid trap.
    b.add_track(a, LayerId(0), mm(2.0, 5.0), mm(6.0, 5.0), w, FixedState::Unfixed).unwrap();
    b.add_track(a, LayerId(0), mm(6.0, 5.0), mm(8.0, 5.0), w, FixedState::Unfixed).unwrap();
    b.add_track(a, LayerId(0), mm(2.0, 5.1), mm(5.9, 5.1), w, FixedState::Unfixed).unwrap();
    b.add_track(a, LayerId(0), mm(5.9, 5.1), mm(6.0, 5.0), w, FixedState::Unfixed).unwrap();
    assert!(!drc::acute_angles(&b).is_empty());
    let rep = router_engine::optimize(&mut b, None, 1000);
    // The tidy or the loop pass breaks it (whichever sees it first): the sliver route goes.
    assert!(rep.loop_tracks_removed + rep.doubled_removed >= 1, "{rep:?}");
    assert!(!b.tracks().any(|(_, t)| t.seg.a.y == mm(0.0, 5.1).y || t.seg.b.y == mm(0.0, 5.1).y), "{rep:?}");
    assert!(drc::acute_angles(&b).is_empty());
    assert_eq!(ratsnest(&b).incomplete_nets, 0);
}

#[test]
fn the_optimiser_removes_router_copper_that_joins_nothing() {
    let mut b = board(2, false);
    let a = b.add_net("A", None).unwrap();
    tp(&mut b, "T1", mm(2.0, 5.0), 300 * UM, a);
    tp(&mut b, "T2", mm(8.0, 5.0), 300 * UM, a);
    let w = 200 * UM;
    b.add_track(a, LayerId(0), mm(2.0, 5.0), mm(8.0, 5.0), w, FixedState::Unfixed).unwrap();
    // A stub off the route with a bare end, and a via only that stub reached.
    b.add_track(a, LayerId(0), mm(5.0, 5.0), mm(5.0, 7.0), w, FixedState::Unfixed).unwrap();
    b.add_track(a, LayerId(0), mm(5.0, 7.0), mm(5.3, 7.3), w, FixedState::Unfixed).unwrap();
    let ps = b.add_padstack(router_core::board::Padstack::through(
        "v",
        router_core::LayerSet::all(2),
        router_core::Shape::circle(router_core::Point::ORIGIN, 300 * UM),
        150 * UM,
    ));
    b.add_via(a, mm(5.3, 7.3), ps, None, FixedState::Unfixed).unwrap();
    // A locked stub stays.
    b.add_track(a, LayerId(0), mm(8.0, 5.0), mm(8.0, 9.0), w, FixedState::UserFixed).unwrap();
    let rep = router_engine::optimize(&mut b, None, 1000);
    // The one-layer via and the stub tracks it leaves bare go (in the tidy, or in the via
    // and dangling passes).
    assert_eq!(rep.vias_removed + rep.dangling_removed + rep.doubled_removed, 3, "{rep:?}");
    assert_eq!(b.tracks().count(), 2);
    assert_eq!(b.vias().count(), 0);
    assert_eq!(ratsnest(&b).incomplete_nets, 0);
}

/// A short stub teed onto the middle of a track, whose other end only crosses the net's
/// copper, carries nothing and goes.
#[test]
fn the_optimiser_removes_redundant_tee_stubs() {
    let mut b = board(2, false);
    let a = b.add_net("A", None).unwrap();
    tp(&mut b, "T1", mm(2.0, 2.0), 300 * UM, a);
    tp(&mut b, "T2", mm(2.0, 12.0), 300 * UM, a);
    tp(&mut b, "T3", mm(10.0, 7.0), 300 * UM, a);
    let w = 400 * UM;
    let l = LayerId(0);
    // T1 - T2 straight up; a branch from (2, 7) to T3 crossing it nowhere else.
    b.add_track(a, l, mm(2.0, 2.0), mm(2.0, 12.0), w, FixedState::Unfixed).unwrap();
    b.add_track(a, l, mm(4.0, 5.0), mm(4.0, 9.0), w, FixedState::Unfixed).unwrap();
    b.add_track(a, l, mm(2.0, 9.0), mm(10.0, 7.0), w, FixedState::Unfixed).unwrap();
    // The stub: teed onto the middle of the first track, its other end the start of the
    // short vertical, which already crosses the branch.
    b.add_track(a, l, mm(2.0, 5.0), mm(4.0, 5.0), w, FixedState::Unfixed).unwrap();
    let rep = router_engine::optimize(&mut b, None, 1000);
    assert!(rep.dangling_removed + rep.doubled_removed >= 1, "{rep:?}");
    assert!(!b.tracks().any(|(_, t)| (t.seg.a, t.seg.b) == (mm(2.0, 5.0), mm(4.0, 5.0))), "the stub stays");
    assert_eq!(ratsnest(&b).incomplete_nets, 0);
}

/// A short tee that is the net's only copper link stays, even inside a pour of the net:
/// the pour's fill is only modelled and may not reach there (KiCad's may leave it out).
#[test]
fn the_optimiser_keeps_a_tee_whose_only_other_way_is_a_pour() {
    use router_core::board::Zone;
    use router_core::{Polygon, Rect};
    let mut b = board(2, false);
    let a = b.add_net("A", None).unwrap();
    tp(&mut b, "T1", mm(2.0, 2.0), 300 * UM, a);
    tp(&mut b, "T2", mm(2.0, 12.0), 300 * UM, a);
    tp(&mut b, "T3", mm(8.0, 7.0), 300 * UM, a);
    let w = 400 * UM;
    let l = LayerId(0);
    b.add_track(a, l, mm(2.0, 2.0), mm(2.0, 12.0), w, FixedState::Unfixed).unwrap();
    b.add_track(a, l, mm(8.0, 7.0), mm(2.6, 7.0), w, FixedState::Unfixed).unwrap();
    b.add_track(a, l, mm(2.6, 7.0), mm(2.0, 7.0), w, FixedState::Unfixed).unwrap();
    b.add_zone(Zone {
        name: None,
        net: a,
        layer: l,
        outline: Polygon::from_rect(&Rect::new(mm(1.0, 1.0), mm(9.0, 13.0))),
        priority: 0,
        holes: Vec::new(),
        thermal: None,
        hatched: false,
        clearance: None,
        min_thickness: None,
        remove_islands: None,
    })
    .unwrap();
    router_engine::optimize(&mut b, None, 1000);
    // T3 is still joined by copper, not only through the pour (the tee may have become
    // a pad-to-pad route: rule 11).
    let items: Vec<router_core::ItemRef> = b
        .net(a)
        .pads
        .iter()
        .map(|&p| router_core::ItemRef::Pad(p))
        .chain(b.tracks().map(|(id, _)| router_core::ItemRef::Track(id)))
        .collect();
    assert_eq!(router_core::connectivity::copper_islands(&b, &items).len(), 1, "the tee went");
}

/// A single-ended net over its length window's maximum is re-routed under it by the
/// length repair, as a pair is: the wall leaves a way round its end on F.Cu, the window a
/// crossing under it.
#[test]
fn a_single_net_over_its_length_window_is_rerouted_under_it() {
    use router_core::board::LengthWindow;
    let build = |window: bool| {
        let mut b = board(4, true);
        let a = b.add_net("SIG", None).unwrap();
        tp(&mut b, "A1", mm(2.0, 10.0), 125 * UM, a);
        tp(&mut b, "A2", mm(18.0, 10.0), 125 * UM, a);
        let wall = b.add_net("WALL", None).unwrap();
        b.add_track(wall, LayerId(0), mm(10.0, 2.0), mm(10.0, 19.5), 300 * UM, FixedState::UserFixed).unwrap();
        if window {
            b.length_windows.push(LengthWindow { name: "w".into(), nets: vec![a], min: None, max: Some(20_000 * UM) });
        }
        let rep = route_board(&mut b, &RouteOptions { via_cost_mm: 20.0, ..RouteOptions::default() });
        assert!(rep.converged && rep.failed.is_empty(), "{rep:#?}");
        assert_clean_and_connected(&b);
        router_engine::net_delay(&b, a).routed_mm()
    };
    let free = build(false);
    assert!(free > 22.0, "round the wall: {free} mm");
    let bounded = build(true);
    assert!(bounded <= 20.0, "{bounded} mm");
}
