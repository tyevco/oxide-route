//! Push-and-shove and the tuner on small boards.

use router_core::board::{Footprint, FootprintPin, Padstack, Placement};
use router_core::rules::{LayerRule, NetClass, Rules};
use router_core::units::UM;
use router_core::{Board, FixedState, LayerId, NetId, Point, Polygon, Rect, Shape, Stackup, drc};

fn mm(x: f64, y: f64) -> Point {
    Point::new((x * 1e6).round() as i64, (y * 1e6).round() as i64)
}

fn board() -> Board {
    let rules = Rules::new(NetClass::new("default", LayerRule::new(150 * UM, 150 * UM)));
    let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, mm(30.0, 30.0)));
    Board::new("t", Stackup::kicad_signal(2), rules, outline)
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

fn poly(b: &mut Board, net: NetId, pts: &[Point]) {
    for w in pts.windows(2) {
        b.add_track(net, LayerId(0), w[0], w[1], 150 * UM, FixedState::Unfixed).unwrap();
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
fn shove_slides_corners_and_pushes_neighbours() {
    let mut b = board();
    let (a, c) = (b.add_net("A", None).unwrap(), b.add_net("B", None).unwrap());
    tp(&mut b, "A1", mm(2.0, 5.0), a);
    tp(&mut b, "A2", mm(18.0, 5.0), a);
    poly(&mut b, a, &[mm(2.0, 5.0), mm(2.0, 10.0), mm(18.0, 10.0), mm(18.0, 5.0)]);
    // B: an ∩ above A whose pads sit well clear of where A will go.
    tp(&mut b, "B1", mm(4.0, 14.0), c);
    tp(&mut b, "B2", mm(16.0, 14.0), c);
    poly(&mut b, c, &[mm(4.0, 14.0), mm(4.0, 10.6), mm(16.0, 10.6), mm(16.0, 14.0)]);
    assert!(drc::check(&b).is_clean());
    let mid = b.tracks().find(|(_, t)| t.net == a && t.seg.a.y == t.seg.b.y).map(|(id, _)| id).unwrap();
    assert!(router_engine::shove_track(&mut b, mid, Point::new(0, 1), 1_000_000, 4, 100));
    let r = drc::check(&b);
    assert!(r.is_clean(), "{:#?}", r.violations);
    assert!(octilinear(&b));
    // A's corners slid up to y = 11 mm; B's horizontal run was pushed ahead of it.
    assert!(b.tracks().any(|(_, t)| t.net == a && t.seg.a.y == mm(0.0, 11.0).y && t.seg.b.y == mm(0.0, 11.0).y));
    let b_top = b.tracks().filter(|(_, t)| t.net == c).map(|(_, t)| t.seg.a.y.max(t.seg.b.y)).max().unwrap();
    assert!(b_top >= mm(0.0, 11.0).y + 300 * UM, "B moved clear of A: {b_top}");
    // Connectivity is kept.
    assert_eq!(router_core::connectivity::ratsnest(&b).incomplete_nets, 0);
}

#[test]
fn shove_refuses_to_jump_over_fixed_copper() {
    let mut b = board();
    let (a, c) = (b.add_net("A", None).unwrap(), b.add_net("B", None).unwrap());
    tp(&mut b, "A1", mm(2.0, 5.0), a);
    tp(&mut b, "A2", mm(18.0, 5.0), a);
    poly(&mut b, a, &[mm(2.0, 5.0), mm(2.0, 10.0), mm(18.0, 10.0), mm(18.0, 5.0)]);
    // A pad right above A: pushing A up through it is impossible.
    tp(&mut b, "X", mm(10.0, 10.8), c);
    let before: Vec<_> = b.tracks().map(|(_, t)| t.seg).collect();
    let mid = b.tracks().find(|(_, t)| t.net == a && t.seg.a.y == t.seg.b.y).map(|(id, _)| id).unwrap();
    assert!(!router_engine::shove_track(&mut b, mid, Point::new(0, 1), 1_000_000, 4, 100));
    let after: Vec<_> = b.tracks().map(|(_, t)| t.seg).collect();
    assert_eq!(before, after, "a failed shove leaves the board untouched");
}

#[test]
fn tuner_shoves_neighbours_to_make_room() {
    use router_core::board::{Keepout, KeepoutKind, MatchGroup};
    use router_engine::{TuneOptions, net_delay, tune_match_groups};
    let mut b = board();
    let (t, r, n1, n2) = (
        b.add_net("T", None).unwrap(),
        b.add_net("R", None).unwrap(),
        b.add_net("N1", None).unwrap(),
        b.add_net("N2", None).unwrap(),
    );
    // T: a straight 26 mm run; R: 2 mm longer (the reference).
    tp(&mut b, "T1", mm(2.0, 10.0), t);
    tp(&mut b, "T2", mm(28.0, 10.0), t);
    poly(&mut b, t, &[mm(2.0, 10.0), mm(28.0, 10.0)]);
    tp(&mut b, "R1", mm(2.0, 3.0), r);
    tp(&mut b, "R2", mm(28.0, 3.0), r);
    poly(&mut b, r, &[mm(2.0, 3.0), mm(2.0, 2.0), mm(28.0, 2.0), mm(28.0, 3.0)]);
    // Below T: a keepout too close for even the lowest bump. Above T: two nested U-shaped
    // nets 0.45 mm apart.
    let layers = b.stackup().all();
    b.add_keepout(Keepout {
        name: None,
        shape: Shape::rect(Rect::new(mm(0.5, 8.5), mm(29.5, 9.75))),
        layers,
        kind: KeepoutKind::All,
        holes: Vec::new(),
        net: None,
    })
    .unwrap();
    tp(&mut b, "A1", mm(2.8, 16.0), n1);
    tp(&mut b, "A2", mm(27.2, 16.0), n1);
    poly(&mut b, n1, &[mm(2.8, 16.0), mm(2.8, 10.5), mm(27.2, 10.5), mm(27.2, 16.0)]);
    tp(&mut b, "B1", mm(4.0, 18.0), n2);
    tp(&mut b, "B2", mm(26.0, 18.0), n2);
    poly(&mut b, n2, &[mm(4.0, 18.0), mm(4.0, 10.95), mm(26.0, 10.95), mm(26.0, 18.0)]);
    assert!(drc::check(&b).is_clean(), "{:#?}", drc::check(&b).violations);
    b.match_groups.push(MatchGroup {
        name: "G".into(),
        reference: Some(r),
        nets: vec![t],
        tolerance_ps: 1.0,
        meander_gap_multiplier: 3.0,
        by_length: false,
    });
    let gap = net_delay(&b, r).total_ps() - net_delay(&b, t).total_ps();
    assert!(gap > 10.0, "{gap}");

    // Without shoving there is no room.
    let mut stuck = b.clone();
    let rep = tune_match_groups(&mut stuck, &TuneOptions { shove: false, ..TuneOptions::default() });
    assert!(!rep.groups[0].within);

    let rep = tune_match_groups(&mut b, &TuneOptions::default());
    let g = &rep.groups[0];
    assert!(g.within, "{g:#?}");
    assert!(g.spread_after_ps <= 1.0);
    let r = drc::check(&b);
    assert!(r.is_clean(), "{:#?}", r.violations);
    assert!(octilinear(&b));
    assert_eq!(router_core::connectivity::ratsnest(&b).incomplete_nets, 0);
    // N1 and N2 moved up to make room.
    let top =
        |net| b.tracks().filter(|(_, x)| x.net == net && x.seg.a.y == x.seg.b.y).map(|(_, x)| x.seg.a.y).max().unwrap();
    assert!(top(n1) > mm(0.0, 10.5).y && top(n2) > mm(0.0, 10.95).y);
    // Meander legs: parallel vertical runs of T keep ≥ 3 widths of gap.
    let mut xs: Vec<i64> =
        b.tracks().filter(|(_, x)| x.net == t && x.seg.a.x == x.seg.b.x).map(|(_, x)| x.seg.a.x).collect();
    xs.sort();
    xs.dedup();
    for w in xs.windows(2) {
        assert!(w[1] - w[0] >= 4 * 150 * UM, "leg pitch {}", w[1] - w[0]);
    }
}

#[test]
fn tuner_nests_a_bump_inside_a_neighbours_bump() {
    use router_core::board::{Keepout, KeepoutKind, MatchGroup};
    use router_engine::{TuneOptions, net_delay, tune_match_groups};
    let mut b = board();
    let (t, r, n) = (b.add_net("T", None).unwrap(), b.add_net("R", None).unwrap(), b.add_net("N", None).unwrap());
    // T: a straight 26 mm run; R: 4 mm longer (the reference).
    tp(&mut b, "T1", mm(2.0, 10.0), t);
    tp(&mut b, "T2", mm(28.0, 10.0), t);
    poly(&mut b, t, &[mm(2.0, 10.0), mm(28.0, 10.0)]);
    tp(&mut b, "R1", mm(2.0, 3.0), r);
    tp(&mut b, "R2", mm(28.0, 3.0), r);
    poly(&mut b, r, &[mm(2.0, 3.0), mm(2.0, 1.0), mm(28.0, 1.0), mm(28.0, 3.0)]);
    // No room below T; above it, N runs 0.5 mm away except for one tall bump of its own,
    // whose 2 mm opening faces T, well away from the middle of T's run.
    let layers = b.stackup().all();
    b.add_keepout(Keepout {
        name: None,
        shape: Shape::rect(Rect::new(mm(0.5, 8.5), mm(29.5, 9.75))),
        layers,
        kind: KeepoutKind::All,
        holes: Vec::new(),
        net: None,
    })
    .unwrap();
    tp(&mut b, "N1", mm(3.0, 16.0), n);
    tp(&mut b, "N2", mm(27.0, 16.0), n);
    let n_path = [
        mm(3.0, 16.0),
        mm(3.0, 10.5),
        mm(8.0, 10.5),
        mm(8.0, 14.5),
        mm(10.0, 14.5),
        mm(10.0, 10.5),
        mm(27.0, 10.5),
        mm(27.0, 16.0),
    ];
    poly(&mut b, n, &n_path);
    assert!(drc::check(&b).is_clean(), "{:#?}", drc::check(&b).violations);
    b.match_groups.push(MatchGroup {
        name: "G".into(),
        reference: Some(r),
        nets: vec![t],
        tolerance_ps: 1.0,
        meander_gap_multiplier: 3.0,
        by_length: false,
    });
    assert!(net_delay(&b, r).total_ps() - net_delay(&b, t).total_ps() > 20.0);
    let n_before: Vec<_> = b.tracks().filter(|(_, x)| x.net == n).map(|(_, x)| x.seg).collect();

    // No shoving: the only room is inside N's bump.
    let rep = tune_match_groups(&mut b, &TuneOptions { shove: false, ..TuneOptions::default() });
    let g = &rep.groups[0];
    assert!(g.within, "{g:#?}");
    let check = drc::check(&b);
    assert!(check.is_clean(), "{:#?}", check.violations);
    assert!(octilinear(&b));
    assert_eq!(router_core::connectivity::ratsnest(&b).incomplete_nets, 0);
    let n_after: Vec<_> = b.tracks().filter(|(_, x)| x.net == n).map(|(_, x)| x.seg).collect();
    assert_eq!(n_before, n_after, "N did not move");
    // T rises inside N's bump (between its legs at x = 8 and 10 mm, above N's run).
    let inside = |p: Point| p.x > mm(8.0, 0.0).x && p.x < mm(10.0, 0.0).x && p.y > mm(0.0, 11.5).y;
    assert!(b.tracks().any(|(_, x)| x.net == t && (inside(x.seg.a) || inside(x.seg.b))));
}
