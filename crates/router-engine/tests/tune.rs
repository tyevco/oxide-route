//! Phase 4 on small boards: delay-matching a coupled pair and several single-ended nets,
//! and the post-route optimiser.

use router_core::board::{Footprint, FootprintPin, LengthWindow, MatchGroup, Padstack, Placement};
use router_core::connectivity::ratsnest;
use router_core::rules::{LayerRule, NetClass, Rules};
use router_core::units::UM;
use router_core::{Board, FixedState, LayerId, NetId, Point, Polygon, Rect, Shape, Stackup, drc};
use router_engine::{
    TuneOptions, length_windows, net_delay, net_delays, optimize, tune_length_windows, tune_match_groups,
};

fn mm(x: f64, y: f64) -> Point {
    Point::new((x * 1e6).round() as i64, (y * 1e6).round() as i64)
}

fn board() -> Board {
    let rules = Rules::new(NetClass::new("default", LayerRule::new(150 * UM, 150 * UM)));
    let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, mm(40.0, 30.0)));
    Board::new("t", Stackup::kicad_signal(4), rules, outline)
}

fn tp(b: &mut Board, name: &str, at: Point, net: NetId) {
    let ps = match b.padstack_by_name("tp") {
        Some(p) => p,
        None => b.add_padstack(Padstack::smd("tp", LayerId(0), Shape::circle(Point::ORIGIN, 200 * UM))),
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

fn poly(b: &mut Board, net: NetId, w: i64, pts: &[Point]) {
    for s in pts.windows(2) {
        b.add_track(net, LayerId(0), s[0], s[1], w, FixedState::Unfixed).unwrap();
    }
}

/// Every track is octilinear with both ends on the 100 nm output grid.
fn octilinear(b: &Board) -> bool {
    b.tracks().all(|(_, t)| {
        let d = t.seg.b - t.seg.a;
        let on_grid = [t.seg.a, t.seg.b].iter().all(|p| p.x % 100 == 0 && p.y % 100 == 0);
        on_grid && (d.x == 0 || d.y == 0 || d.x.abs() == d.y.abs())
    })
}

#[test]
fn coupled_pair_is_tuned_without_skew() {
    let mut b = board();
    let diff = b.rules.add_class(NetClass::new("diff", LayerRule::diff(150 * UM, 150 * UM, 200 * UM)));
    let (p, n) = (b.add_net("CLK_P", Some(diff)).unwrap(), b.add_net("CLK_N", Some(diff)).unwrap());
    b.add_diff_pair("CLK", p, n, None).unwrap();
    let r = b.add_net("REF", None).unwrap();
    // A coupled pair (0.3 mm pitch) with 45° breakouts to its pads.
    tp(&mut b, "P1", mm(2.0, 9.5), p);
    tp(&mut b, "P2", mm(38.0, 9.5), p);
    tp(&mut b, "N1", mm(2.0, 10.8), n);
    tp(&mut b, "N2", mm(38.0, 10.8), n);
    poly(&mut b, p, 150 * UM, &[mm(2.0, 9.5), mm(2.5, 10.0), mm(37.5, 10.0), mm(38.0, 9.5)]);
    poly(&mut b, n, 150 * UM, &[mm(2.0, 10.8), mm(2.5, 10.3), mm(37.5, 10.3), mm(38.0, 10.8)]);
    // The reference: 3 mm of detour longer.
    tp(&mut b, "R1", mm(2.0, 4.0), r);
    tp(&mut b, "R2", mm(38.0, 4.0), r);
    poly(&mut b, r, 150 * UM, &[mm(2.0, 4.0), mm(2.0, 2.5), mm(38.0, 2.5), mm(38.0, 4.0)]);
    let rep = drc::check(&b);
    assert!(rep.is_clean(), "{:#?}", rep.violations);
    b.match_groups.push(MatchGroup {
        name: "CLK".into(),
        reference: Some(r),
        nets: vec![p],
        tolerance_ps: 1.0,
        meander_gap_multiplier: 3.0,
        by_length: false,
    });
    let skew = |b: &Board| {
        let d = net_delays(b, &[p, n]);
        d[&p].total_ps() - d[&n].total_ps()
    };
    let skew_before = skew(&b);

    let report = tune_match_groups(&mut b, &TuneOptions::default());
    let g = &report.groups[0];
    assert!(g.within, "{g:#?}");
    let member = g.nets.iter().find(|t| t.net == "CLK_P").unwrap();
    assert!(member.pair && member.meanders > 0, "{member:?}");
    // Both legs gained the same delay: the pair's own skew is unchanged.
    assert!((skew(&b) - skew_before).abs() < 0.05, "skew {} -> {}", skew_before, skew(&b));
    let rep = drc::check(&b);
    assert!(rep.is_clean(), "{:#?}", rep.violations);
    assert!(octilinear(&b));
    assert_eq!(ratsnest(&b).incomplete_nets, 0);
}

#[test]
fn single_ended_members_reach_the_slowest() {
    let mut b = board();
    // Four parallel nets 1.5 mm apart with growing detours; the longest sets the target.
    let mut nets = Vec::new();
    for k in 0..4 {
        let net = b.add_net(format!("D{k}"), None).unwrap();
        let y = 6.0 + 4.0 * k as f64;
        let dip = 0.4 * k as f64;
        tp(&mut b, &format!("A{k}"), mm(2.0, y), net);
        tp(&mut b, &format!("B{k}"), mm(38.0, y), net);
        poly(&mut b, net, 150 * UM, &[mm(2.0, y), mm(2.0, y - dip), mm(38.0, y - dip), mm(38.0, y)]);
        nets.push(net);
    }
    let rep = drc::check(&b);
    assert!(rep.is_clean(), "{:#?}", rep.violations);
    b.match_groups.push(MatchGroup {
        name: "LANE".into(),
        reference: None,
        nets: nets.clone(),
        tolerance_ps: 0.5,
        meander_gap_multiplier: 3.0,
        by_length: false,
    });
    let target = nets.iter().map(|&n| net_delay(&b, n).total_ps()).fold(f64::MIN, f64::max);

    let report = tune_match_groups(&mut b, &TuneOptions::default());
    let g = &report.groups[0];
    assert!(g.within && g.spread_after_ps <= 0.5, "{g:#?}");
    assert!((g.target_ps - target).abs() < 1e-9);
    for &n in &nets {
        assert!((net_delay(&b, n).total_ps() - target).abs() <= 0.5);
    }
    let rep = drc::check(&b);
    assert!(rep.is_clean(), "{:#?}", rep.violations);
    assert!(octilinear(&b));
    assert_eq!(ratsnest(&b).incomplete_nets, 0);
    // Self-coupling: parallel legs of one net keep ≥ 3 widths of gap (4 widths pitch).
    for &n in &nets {
        let mut xs: Vec<i64> =
            b.tracks().filter(|(_, t)| t.net == n && t.seg.a.x == t.seg.b.x).map(|(_, t)| t.seg.a.x).collect();
        xs.sort();
        xs.dedup();
        for w in xs.windows(2) {
            assert!(w[1] - w[0] >= 4 * 150 * UM, "leg pitch {}", w[1] - w[0]);
        }
    }
    // Every meander corner is a 45° chamfer: the only 90° turns left are the 8 original
    // detour corners.
    assert_eq!(right_angles(&b), 8);
}

/// A length window (KiCad's `length` rule) is an absolute length: a coupled pair and a
/// single net under the minimum are lengthened into it, a net already inside is left alone
/// and one over the maximum is reported.
#[test]
fn nets_are_lengthened_into_their_length_window() {
    let mut b = board();
    let diff = b.rules.add_class(NetClass::new("diff", LayerRule::diff(150 * UM, 150 * UM, 200 * UM)));
    let (p, n) = (b.add_net("CLK_P", Some(diff)).unwrap(), b.add_net("CLK_N", Some(diff)).unwrap());
    b.add_diff_pair("CLK", p, n, None).unwrap();
    tp(&mut b, "P1", mm(2.0, 9.5), p);
    tp(&mut b, "P2", mm(38.0, 9.5), p);
    tp(&mut b, "N1", mm(2.0, 10.8), n);
    tp(&mut b, "N2", mm(38.0, 10.8), n);
    poly(&mut b, p, 150 * UM, &[mm(2.0, 9.5), mm(2.5, 10.0), mm(37.5, 10.0), mm(38.0, 9.5)]);
    poly(&mut b, n, 150 * UM, &[mm(2.0, 10.8), mm(2.5, 10.3), mm(37.5, 10.3), mm(38.0, 10.8)]);
    let mut singles = Vec::new();
    for (k, (y, dip)) in [(15.0, 0.0), (17.0, 2.5), (21.0, 6.0)].into_iter().enumerate() {
        let net = b.add_net(format!("S{k}"), None).unwrap();
        tp(&mut b, &format!("A{k}"), mm(2.0, y), net);
        tp(&mut b, &format!("B{k}"), mm(38.0, y), net);
        poly(&mut b, net, 150 * UM, &[mm(2.0, y), mm(2.0, y + dip), mm(38.0, y + dip), mm(38.0, y)]);
        singles.push(net);
    }
    let rep = drc::check(&b);
    assert!(rep.is_clean(), "{:#?}", rep.violations);
    // 36 to 37 mm as drawn (S1 41 mm, S2 48 mm); the window is 40 to 44 mm.
    let nets = vec![p, n, singles[0], singles[1], singles[2]];
    b.length_windows.push(LengthWindow {
        name: "lanes".into(),
        nets: nets.clone(),
        min: Some(40_000 * UM),
        max: Some(44_000 * UM),
    });
    let before = length_windows(&b);
    assert_eq!(before[0].nets.iter().filter(|x| x.off_mm < 0.0).count(), 3, "{before:#?}");
    let skew = |b: &Board| {
        let d = net_delays(b, &[p, n]);
        d[&p].total_ps() - d[&n].total_ps()
    };
    let skew_before = skew(&b);

    let tuned = tune_length_windows(&mut b, &TuneOptions::default());
    assert_eq!(tuned.len(), 2, "the pair (once) and S0: {tuned:#?}");
    assert!(tuned.iter().any(|t| t.pair && t.net == "CLK_P" && t.meanders > 0));
    let after = &length_windows(&b)[0];
    for (x, was) in after.nets.iter().zip(&before[0].nets) {
        match x.net.as_str() {
            // Brought just inside the minimum, not to the middle of the window.
            "CLK_P" | "CLK_N" | "S0" => assert!(x.off_mm == 0.0 && x.length_mm < 41.0, "{x:?}"),
            // Already inside: untouched.
            "S1" => assert_eq!(x, was),
            // Too long: only re-routing could shorten it.
            _ => assert!(x.off_mm > 3.9 && x == was, "{x:?}"),
        }
    }
    assert!((skew(&b) - skew_before).abs() < 0.05, "skew {} -> {}", skew_before, skew(&b));
    let rep = drc::check(&b);
    assert!(rep.is_clean(), "{:#?}", rep.violations);
    assert!(octilinear(&b));
    assert_eq!(ratsnest(&b).incomplete_nets, 0);
}

/// Count of 90° turns between consecutive tracks of a net.
fn right_angles(b: &Board) -> usize {
    let mut n = 0;
    for (id, t) in b.tracks() {
        for (_, o) in b.tracks().filter(|&(oid, o)| oid > id && o.net == t.net) {
            let shared = [t.seg.a, t.seg.b].into_iter().find(|p| *p == o.seg.a || *p == o.seg.b);
            if let Some(p) = shared {
                let u = if t.seg.a == p { t.seg.b - p } else { t.seg.a - p };
                let v = if o.seg.a == p { o.seg.b - p } else { o.seg.a - p };
                n += usize::from(u.x * v.x + u.y * v.y == 0);
            }
        }
    }
    n
}

#[test]
fn optimizer_mitres_corners_and_drops_redundant_vias() {
    let mut b = board();
    let net = b.add_net("S", None).unwrap();
    tp(&mut b, "A", mm(5.0, 5.0), net);
    tp(&mut b, "B", mm(15.0, 12.0), net);
    poly(&mut b, net, 150 * UM, &[mm(5.0, 5.0), mm(15.0, 5.0), mm(15.0, 12.0)]);
    // A via in the middle of the first track that connects nothing on another layer.
    let ps =
        b.add_padstack(Padstack::through("via", b.stackup().all(), Shape::circle(Point::ORIGIN, 250 * UM), 250 * UM));
    let first = b.tracks().find(|(_, t)| t.seg.a == mm(5.0, 5.0)).map(|(id, _)| id).unwrap();
    b.remove_track(first);
    poly(&mut b, net, 150 * UM, &[mm(5.0, 5.0), mm(9.0, 5.0), mm(15.0, 5.0)]);
    b.add_via(net, mm(9.0, 5.0), ps, None, FixedState::Unfixed).unwrap();
    assert!(drc::check(&b).is_clean());
    let before = net_delay(&b, net);
    assert_eq!(right_angles(&b), 1);

    let r = optimize(&mut b, None, 100);
    assert_eq!(r.vias_removed, 1);
    assert_eq!(r.corners_mitred, 1);
    assert_eq!(b.vias().count(), 0);
    let after = net_delay(&b, net);
    assert!(after.length_mm < before.length_mm && after.vias == 0);
    let rep = drc::check(&b);
    assert!(rep.is_clean(), "{:#?}", rep.violations);
    assert!(octilinear(&b));
    assert_eq!(ratsnest(&b).incomplete_nets, 0);
    assert_eq!(right_angles(&b), 0);
    // The chamfer is a single 45° track between the two legs.
    assert_eq!(b.tracks().filter(|(_, t)| (t.seg.b - t.seg.a).x.abs() == (t.seg.b - t.seg.a).y.abs()).count(), 1);
}

#[test]
fn net_delay_counts_trace_dk_and_only_the_used_via_span() {
    let mut b = board();
    let net = b.add_net("S", None).unwrap();
    let via =
        b.add_padstack(Padstack::through("via", b.stackup().all(), Shape::circle(Point::ORIGIN, 250 * UM), 250 * UM));
    // 10 mm on F.Cu, a through via, 10 mm on In1.Cu: the barrel counts from F.Cu to In1.Cu
    // only (the stub below is not on the signal path).
    b.add_track(net, LayerId(0), mm(5.0, 5.0), mm(15.0, 5.0), 150 * UM, FixedState::Unfixed).unwrap();
    b.add_via(net, mm(15.0, 5.0), via, None, FixedState::Unfixed).unwrap();
    b.add_track(net, LayerId(1), mm(15.0, 5.0), mm(25.0, 5.0), 150 * UM, FixedState::Unfixed).unwrap();
    let st = b.stackup();
    let d = net_delay(&b, net);
    assert_eq!(d.vias, 1);
    assert!((d.length_mm - 20.0).abs() < 1e-9);
    let trace = st.trace_delay_ps(LayerId(0), 10.0 * 1e6) + st.trace_delay_ps(LayerId(1), 10.0 * 1e6);
    assert!((d.trace_ps - trace).abs() < 1e-9);
    assert!((d.via_ps - st.via_delay_ps(LayerId(0), LayerId(1))).abs() < 1e-9);
    assert!(d.via_ps < st.via_delay_ps(LayerId(0), LayerId(3)));
    assert!((d.total_ps() - trace - d.via_ps).abs() < 1e-9);

    // A stack of two microvias from F.Cu to In2.Cu (via-in-pad): together they are one
    // barrel from F.Cu to In2.Cu, each counting its own dielectric, not two such barrels.
    let stacked = b.add_net("T", None).unwrap();
    for (top, bottom) in [(0, 1), (1, 2)] {
        let set: router_core::LayerSet = [LayerId(top), LayerId(bottom)].into_iter().collect();
        let micro = b.add_padstack(Padstack::through(
            format!("micro{top}"),
            set,
            Shape::circle(Point::ORIGIN, 125 * UM),
            100 * UM,
        ));
        b.add_via(stacked, mm(15.0, 15.0), micro, None, FixedState::Unfixed).unwrap();
    }
    b.add_track(stacked, LayerId(0), mm(5.0, 15.0), mm(15.0, 15.0), 150 * UM, FixedState::Unfixed).unwrap();
    b.add_track(stacked, LayerId(2), mm(15.0, 15.0), mm(25.0, 15.0), 150 * UM, FixedState::Unfixed).unwrap();
    let st = b.stackup();
    let d = net_delay(&b, stacked);
    assert_eq!(d.vias, 2);
    assert!((d.via_ps - st.via_delay_ps(LayerId(0), LayerId(2))).abs() < 1e-9, "{}", d.via_ps);
    assert!((d.via_mm * 1e6 - (st.layer_z(LayerId(2)) - st.layer_z(LayerId(0))) as f64).abs() < 1.0);
}
