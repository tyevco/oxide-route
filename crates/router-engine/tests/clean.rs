//! `clean_reroute`: strict tees and jogs left on settled signal nets, routed again clean.

use router_core::board::{Footprint, FootprintPin, Keepout, KeepoutKind, Padstack, Placement, Zone};
use router_core::connectivity::ratsnest;
use router_core::layer::{LayerKind, LayerSet};
use router_core::pieces::PourPieces;
use router_core::rules::{LayerRule, NetClass, Rules};
use router_core::units::UM;
use router_core::{Board, FixedState, LayerId, NetId, Point, Polygon, Rect, Shape, Stackup, drc};
use router_engine::{RouteOptions, clean_reroute, keep_via_budgets, leave_pours};

fn mm(x: f64, y: f64) -> Point {
    Point::new((x * 1e6).round() as i64, (y * 1e6).round() as i64)
}

const TOP: LayerId = LayerId(0);
const BOTTOM: LayerId = LayerId(1);
const W: i64 = 150 * UM;

/// 20 × 20 mm, two signal layers, 150/150 µm, 0.6/0.3 mm via.
fn board() -> Board {
    let rules = Rules::new(NetClass::new("default", LayerRule::new(150 * UM, 150 * UM)));
    let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, mm(20.0, 20.0)));
    let mut b = Board::new("t", Stackup::kicad_signal(2), rules, outline);
    let all = b.stackup().all();
    let via = b.add_padstack(Padstack::through("Via", all, Shape::circle(Point::ORIGIN, 300 * UM), 300 * UM));
    let d = b.rules.default_class();
    b.rules.class_mut(d).via_padstack = Some(via);
    b
}

fn pad(b: &mut Board, name: &str, at: Point, net: NetId) {
    let ps = match b.padstack_by_name("tp") {
        Some(p) => p,
        None => b.add_padstack(Padstack::smd("tp", TOP, Shape::circle(Point::ORIGIN, 300 * UM))),
    };
    let fp = b.add_footprint(Footprint {
        name: name.into(),
        pins: vec![FootprintPin { name: "1".into(), padstack: ps, offset: Point::ORIGIN, rotation_mdeg: 0 }],
        courtyard: None,
    });
    let c = b.place_component(name, fp, Placement::front(at, 0)).unwrap();
    let p = b.component(c).pads[0];
    b.connect_pad(p, net).unwrap();
}

fn run(b: &mut Board, net: NetId, l: LayerId, pts: &[(f64, f64)], fixed: FixedState) {
    for w in pts.windows(2) {
        b.add_track(net, l, mm(w[0].0, w[0].1), mm(w[1].0, w[1].1), W, fixed).unwrap();
    }
}

/// Copper as a sorted list, to compare boards by.
fn copper(b: &Board) -> Vec<String> {
    let mut v: Vec<String> =
        b.tracks().map(|(_, t)| format!("{:?} {:?} {:?} {:?}", t.net, t.layer, t.seg, t.fixed)).collect();
    v.extend(b.vias().map(|(_, v)| format!("{:?} {:?} {:?}", v.net, v.position, v.fixed)));
    v.sort();
    v
}

fn count(b: &Board, kind: drc::ViolationKind) -> usize {
    drc::check(b).warnings.iter().filter(|w| w.kind == kind).count()
}

fn assert_sound(b: &Board) {
    let r = drc::check(b);
    assert!(r.is_clean(), "{:#?}", r.violations);
    assert_eq!(ratsnest(b).incomplete_nets, 0);
}

fn clean(b: &mut Board) -> usize {
    let nets: Vec<NetId> = b.nets().map(|(id, _)| id).collect();
    clean_reroute(b, &nets, 10 * UM, 200 * UM, Point::ORIGIN)
}

/// Four 0.28 mm steps between runs at y 5.0 and 5.2.
const JOGGED: [(f64, f64); 10] = [
    (2.0, 5.0),
    (4.0, 5.0),
    (4.2, 5.2),
    (6.0, 5.2),
    (6.2, 5.0),
    (8.0, 5.0),
    (8.2, 5.2),
    (12.0, 5.2),
    (12.2, 5.0),
    (14.0, 5.0),
];

fn jogged(fixed: FixedState) -> (Board, NetId) {
    let mut b = board();
    let a = b.add_net("A", None).unwrap();
    pad(&mut b, "A1", mm(2.0, 5.0), a);
    pad(&mut b, "A2", mm(14.0, 5.0), a);
    run(&mut b, a, TOP, &JOGGED, fixed);
    (b, a)
}

/// Runs offset by one lattice step from both vias that join them: three track ends on
/// each via. Both are routed again without one; other nets' copper stays.
#[test]
fn steps_into_vias_are_routed_again_straight() {
    let mut b = board();
    let (a, c) = (b.add_net("A", None).unwrap(), b.add_net("C", None).unwrap());
    pad(&mut b, "A1", mm(2.0, 5.0), a);
    pad(&mut b, "A2", mm(16.0, 5.0), a);
    let via = b.rules.class(b.rules.default_class()).via_padstack.unwrap();
    // A wall on the top layer keeps the vias needed.
    run(&mut b, c, TOP, &[(9.0, 0.5), (9.0, 19.5)], FixedState::UserFixed);
    run(&mut b, a, TOP, &[(2.0, 5.0), (5.8, 5.0), (6.0, 5.2)], FixedState::Unfixed);
    b.add_via(a, mm(6.0, 5.2), via, None, FixedState::Unfixed).unwrap();
    run(&mut b, a, BOTTOM, &[(6.0, 5.2), (12.0, 5.2)], FixedState::Unfixed);
    b.add_via(a, mm(12.0, 5.2), via, None, FixedState::Unfixed).unwrap();
    run(&mut b, a, TOP, &[(12.0, 5.2), (12.2, 5.0), (16.0, 5.0)], FixedState::Unfixed);
    assert_sound(&b);
    assert_eq!(count(&b, drc::ViolationKind::StrictTee), 2);
    let before = drc::check(&b);
    assert!(clean(&mut b) > 0);
    assert_sound(&b);
    assert_eq!(count(&b, drc::ViolationKind::StrictTee), 0);
    assert_eq!(b.vias().count(), 2);
    assert_eq!(b.tracks().filter(|(_, t)| t.net == c).count(), 1);
    // No kind grew.
    for v in drc::check(&b).warnings {
        let n = |r: &drc::DrcReport| r.warnings.iter().filter(|w| w.kind == v.kind).count();
        assert!(n(&drc::check(&b)) <= n(&before), "{v:?}");
    }
}

#[test]
fn jogged_runs_are_routed_again_straight() {
    let (mut b, a) = jogged(FixedState::Unfixed);
    assert_eq!(count(&b, drc::ViolationKind::Jogs), 1);
    assert!(clean(&mut b) > 0);
    assert_sound(&b);
    assert_eq!(count(&b, drc::ViolationKind::Jogs), 0);
    // Every vertex stays on the lattice.
    assert!(b.tracks().filter(|(_, t)| t.net == a).all(|(_, t)| t.seg.a.x % (200 * UM) == 0));
}

#[test]
fn held_copper_keeps_its_jogs() {
    let (mut b, _) = jogged(FixedState::UserFixed);
    let was = copper(&b);
    assert_eq!(clean(&mut b), 0);
    assert_eq!(copper(&b), was);
}

/// Locked copper following every step leaves the net no other way: nothing changes.
#[test]
fn a_jogged_run_with_no_other_way_stays() {
    let (mut b, _) = jogged(FixedState::Unfixed);
    let c = b.add_net("C", None).unwrap();
    for dy in [-0.45, 0.45] {
        let mut wall: Vec<(f64, f64)> = JOGGED.iter().map(|&(x, y)| (x, y + dy)).collect();
        wall.retain(|p| p.0 > 3.0 && p.0 < 13.0);
        wall.insert(0, (3.0, wall[0].1));
        wall.push((13.0, wall[wall.len() - 1].1));
        // On to the board's edge, so nothing goes round it.
        let edge = if dy < 0.0 { 0.5 } else { 19.5 };
        wall.insert(0, (3.0, edge));
        run(&mut b, c, TOP, &wall, FixedState::UserFixed);
    }
    let d = b.rules.default_class();
    b.rules.class_mut(d).via_padstack = None;
    let was = copper(&b);
    assert_eq!(count(&b, drc::ViolationKind::Jogs), 2, "the net's and the wall's");
    assert_eq!(clean(&mut b), 0);
    assert_eq!(copper(&b), was);
}

/// A net whose length a window sets keeps its bumps.
#[test]
fn tuned_nets_are_left_alone() {
    let (mut b, a) = jogged(FixedState::Unfixed);
    b.length_windows.push(router_core::board::LengthWindow {
        name: "w".into(),
        nets: vec![a],
        min: None,
        max: Some(20_000_000),
    });
    let was = copper(&b);
    assert_eq!(clean(&mut b), 0);
    assert_eq!(copper(&b), was);
}

/// A net narrowed only where a gap needs it (the optimiser widened the rest back) stays
/// wide everywhere else: a clean route laid narrow for more of its way is refused.
#[test]
fn a_tight_gap_does_not_narrow_the_whole_run() {
    let mut b = board();
    let d = b.rules.default_class();
    b.rules.class_mut(d).default_rule.trace_width = 2 * W;
    b.rules.class_mut(d).min_trace_width = Some(W);
    b.rules.class_mut(d).via_padstack = None;
    let (a, c) = (b.add_net("A", None).unwrap(), b.add_net("C", None).unwrap());
    pad(&mut b, "A1", mm(2.0, 5.2), a);
    pad(&mut b, "A2", mm(16.0, 5.2), a);
    // A 0.49 mm gap at x 10.6 .. 11.0, open nowhere else from edge to edge.
    for (y, edge) in [(4.88, 0.5), (5.52, 19.5)] {
        run(&mut b, c, TOP, &[(10.6, edge), (10.6, y), (11.0, y)], FixedState::UserFixed);
    }
    // Four steps just before the gap; 0.3 mm wide but for x 10.2 .. 11.4.
    let pts = [
        (2.0, 5.2),
        (7.8, 5.2),
        (8.0, 5.0),
        (8.4, 5.0),
        (8.6, 5.2),
        (9.0, 5.2),
        (9.2, 5.0),
        (9.6, 5.0),
        (9.8, 5.2),
        (10.2, 5.2),
        (11.4, 5.2),
        (16.0, 5.2),
    ];
    for s in pts.windows(2) {
        let w = if s[0].0 == 10.2 { W } else { 2 * W };
        b.add_track(a, TOP, mm(s[0].0, s[0].1), mm(s[1].0, s[1].1), w, FixedState::Unfixed).unwrap();
    }
    assert_sound(&b);
    assert_eq!(count(&b, drc::ViolationKind::Jogs), 1);
    let narrow = |b: &Board| -> f64 {
        b.tracks().filter(|(_, t)| t.net == a && t.width < 2 * W).map(|(_, t)| t.seg.length()).sum()
    };
    let was = narrow(&b);
    clean(&mut b);
    assert_sound(&b);
    assert!(narrow(&b) <= was + 1.0, "{} mm narrow, was {}", narrow(&b) / 1e6, was / 1e6);
}

/// A pour-less supply on `board`: a wide trunk from S1 to S2 with a wide branch to S3
/// leaving it 2 mm from S1, on no pad or via.
fn rail(b: &mut Board, fixed: FixedState) -> NetId {
    let v = b.add_net("VCC5", None).unwrap();
    for (name, at) in [("S1", mm(4.0, 5.0)), ("S2", mm(14.0, 5.0)), ("S3", mm(8.0, 10.0))] {
        pad(b, name, at, v);
    }
    let runs =
        [((4.0, 5.0), (6.0, 5.0)), ((6.0, 5.0), (14.0, 5.0)), ((6.0, 5.0), (6.0, 8.0)), ((6.0, 8.0), (8.0, 10.0))];
    for (p, q) in runs {
        b.add_track(v, TOP, mm(p.0, p.1), mm(q.0, q.1), 3 * W, fixed).unwrap();
    }
    v
}

/// A supply may branch at a pad, not between pads: the branch moves to one, as wide.
#[test]
fn a_supply_tee_moves_to_a_pad_as_wide() {
    let mut b = board();
    let v = rail(&mut b, FixedState::Unfixed);
    assert_eq!(count(&b, drc::ViolationKind::StrictTee), 1);
    assert_eq!(clean(&mut b), 1);
    assert_sound(&b);
    assert_eq!(count(&b, drc::ViolationKind::StrictTee), 0);
    assert!(b.tracks().filter(|(_, t)| t.net == v).all(|(_, t)| t.width == 3 * W));
    assert_eq!(b.vias().count(), 0);
}

#[test]
fn a_held_supply_tee_stays() {
    let mut b = board();
    rail(&mut b, FixedState::UserFixed);
    let was = copper(&b);
    assert_eq!(clean(&mut b), 0);
    assert_eq!(copper(&b), was);
}

/// A signal whose via joins three runs: one of them ends at another pad instead, at no
/// more than the bound's copper, and the others stay.
#[test]
fn a_third_run_on_a_via_ends_at_another_pad() {
    let mut b = board();
    let a = b.add_net("A", None).unwrap();
    for (name, at) in [("A1", mm(3.0, 10.0)), ("A2", mm(8.0, 14.0)), ("A3", mm(17.0, 10.0))] {
        pad(&mut b, name, at, a);
    }
    let via = b.rules.class(b.rules.default_class()).via_padstack.unwrap();
    for x in [8.0, 14.0] {
        b.add_via(a, mm(x, 10.0), via, None, FixedState::Unfixed).unwrap();
    }
    run(&mut b, a, TOP, &[(3.0, 10.0), (8.0, 10.0)], FixedState::UserFixed);
    run(&mut b, a, TOP, &[(8.0, 10.0), (8.0, 14.0)], FixedState::Unfixed);
    run(&mut b, a, BOTTOM, &[(8.0, 10.0), (14.0, 10.0)], FixedState::Unfixed);
    run(&mut b, a, TOP, &[(14.0, 10.0), (17.0, 10.0)], FixedState::Unfixed);
    let len = |b: &Board| b.tracks().map(|(_, t)| t.seg.length()).sum::<f64>();
    let was = len(&b);
    assert_eq!(count(&b, drc::ViolationKind::StrictTee), 1);
    assert!(clean(&mut b) > 0);
    assert_sound(&b);
    assert_eq!(count(&b, drc::ViolationKind::StrictTee), 0);
    assert!(len(&b) <= was + 2.0e6 + 0.5 * 9.0e6, "{} mm, was {}", len(&b) / 1e6, was / 1e6);
}

/// Pads half a lattice step off the lattice, in a channel too narrow for a way round: from
/// their centres every way onto the lattice is a jog. Entered off the centre a run is straight.
#[test]
fn an_off_lattice_pad_is_entered_off_its_centre() {
    let mut b = board();
    let (a, c) = (b.add_net("A", None).unwrap(), b.add_net("C", None).unwrap());
    for (name, x) in [("A1", 2.0), ("A2", 8.0), ("A3", 14.0)] {
        pad(&mut b, name, mm(x, 5.1), a);
    }
    let wall = [(0.5, 4.57), (19.5, 4.57), (19.5, 5.63), (0.5, 5.63)];
    run(&mut b, c, TOP, &wall, FixedState::UserFixed);
    for x in [2.0, 8.0] {
        let hump = [(0.0, 5.1), (2.0, 5.1), (2.2, 5.3), (2.4, 5.3), (2.6, 5.1), (6.0, 5.1)];
        run(&mut b, a, TOP, &hump.map(|(d, y)| (x + d, y)), FixedState::Unfixed);
    }
    assert_eq!(count(&b, drc::ViolationKind::Jogs), 1);
    assert_eq!(clean(&mut b), 1);
    assert_sound(&b);
    assert_eq!(count(&b, drc::ViolationKind::Jogs), 0);
    assert_eq!(count(&b, drc::ViolationKind::StrictTee), 0);
    // The run laid again ends in its pads beside their centres.
    assert!(b.tracks().any(|(_, t)| t.net == a && t.seg.a.y == t.seg.b.y && t.seg.a.y != mm(0.0, 5.1).y));
}

/// A supply pour over the middle of the board, fed and loaded at its ends, and a net whose
/// trace runs straight through it, cutting it apart.
fn poured(fixed: FixedState) -> (Board, NetId) {
    let mut b = board();
    let r = b.add_net("VCC3V3", None).unwrap();
    let a = b.add_net("A", None).unwrap();
    b.add_zone(Zone {
        name: None,
        net: r,
        layer: TOP,
        outline: Polygon::from_rect(&Rect::new(mm(2.0, 7.0), mm(18.0, 13.0))),
        priority: 0,
        holes: vec![],
        thermal: None,
        hatched: false,
        clearance: None,
        min_thickness: None,
        remove_islands: None,
    })
    .unwrap();
    pad(&mut b, "IN", mm(3.0, 10.0), r);
    pad(&mut b, "OUT", mm(17.0, 10.0), r);
    pad(&mut b, "A1", mm(10.0, 3.0), a);
    pad(&mut b, "A2", mm(10.0, 17.0), a);
    run(&mut b, a, TOP, &[(10.0, 3.0), (10.0, 17.0)], fixed);
    (b, a)
}

fn leave(b: &mut Board, nets: Option<Vec<NetId>>) -> usize {
    let opts = RouteOptions { nets, snap: 10 * UM, pitch: 200 * UM, ..RouteOptions::default() };
    leave_pours(b, &opts)
}

/// The trace changes layer under the pour; nothing else is worse.
#[test]
fn a_trace_across_a_supply_pour_is_routed_round_it() {
    let (mut b, a) = poured(FixedState::Unfixed);
    assert_eq!(count(&b, drc::ViolationKind::TraceInPour), 1);
    let before = drc::check(&b);
    assert_eq!(leave(&mut b, None), 1);
    assert_sound(&b);
    assert_eq!(count(&b, drc::ViolationKind::TraceInPour), 0);
    assert!(b.vias().all(|(_, v)| v.net == a) && b.vias().count() <= 2);
    for v in drc::check(&b).warnings {
        let n = |r: &drc::DrcReport| r.warnings.iter().filter(|w| w.kind == v.kind).count();
        assert!(n(&drc::check(&b)) <= n(&before), "{v:?}");
    }
    // Nothing is left to do.
    let done = copper(&b);
    assert_eq!(leave(&mut b, None), 0);
    assert_eq!(copper(&b), done);
}

/// Locked copper, nets outside the run and nets held to one layer keep their way.
#[test]
fn held_traces_stay_in_the_pour() {
    for fixed in [FixedState::UserFixed, FixedState::EscapeLocked] {
        let (mut b, _) = poured(fixed);
        let was = copper(&b);
        assert_eq!(leave(&mut b, None), 0);
        assert_eq!(copper(&b), was);
    }
    let (mut b, _) = poured(FixedState::Unfixed);
    let was = copper(&b);
    let other = b.add_net("B", None).unwrap();
    assert_eq!(leave(&mut b, Some(vec![other])), 0);
    assert_eq!(copper(&b), was);
}

/// [`poured`] with a ground plane between the two layers, and a ground pour on the bottom from `from` to
/// `to`, tied to it by vias at both its ends.
fn over_ground(from: Point, to: Point) -> (Board, NetId) {
    let (two, _) = poured(FixedState::Unfixed);
    let mut stackup = Stackup::kicad_signal(3);
    stackup.layer_mut(LayerId(1)).kind = LayerKind::Plane;
    let mut b = Board::new("t", stackup, two.rules.clone(), two.outline().clone());
    let all = b.stackup().all();
    let via = b.add_padstack(Padstack::through("Via", all, Shape::circle(Point::ORIGIN, 300 * UM), 300 * UM));
    let d = b.rules.default_class();
    b.rules.class_mut(d).via_padstack = Some(via);
    let r = b.add_net("VCC3V3", None).unwrap();
    let a = b.add_net("A", None).unwrap();
    let g = b.add_net("GND", None).unwrap();
    let supply = two.zones().next().unwrap().1.clone();
    let all = Polygon::from_rect(&Rect::new(mm(0.5, 0.5), mm(19.5, 19.5)));
    let pour = Polygon::from_rect(&Rect::new(from, to));
    for (layer, outline) in [(LayerId(1), all), (LayerId(2), pour)] {
        b.add_zone(Zone { net: g, layer, outline, ..supply.clone() }).unwrap();
    }
    b.add_zone(supply).unwrap();
    pad(&mut b, "IN", mm(3.0, 10.0), r);
    pad(&mut b, "OUT", mm(17.0, 10.0), r);
    pad(&mut b, "A1", mm(10.0, 3.0), a);
    pad(&mut b, "A2", mm(10.0, 17.0), a);
    run(&mut b, a, TOP, &[(10.0, 3.0), (10.0, 17.0)], FixedState::Unfixed);
    for x in [from.x + 1_000_000, to.x - 1_000_000] {
        b.add_via(g, Point::new(x, mm(0.0, 8.2).y), via, None, FixedState::UserFixed).unwrap();
    }
    (b, a)
}

/// Parts of the ground pour on the bottom of `mm²` or more, as the EDA tool fills it.
fn ground_parts(b: &Board, least: f64) -> usize {
    PourPieces::new(b).zones().filter(|z| z.layer == LayerId(2)).map(|z| z.count(least)).sum()
}

/// Every way under the supply pour cuts the ground pour there in two. Its halves stay joined
/// through the plane, so no island shows it, but the reroute is refused.
#[test]
fn a_reroute_that_splits_a_ground_pour_is_refused() {
    let (mut b, a) = over_ground(mm(2.0, 7.5), mm(18.0, 12.5));
    assert!(drc::check(&b).is_clean());
    assert_eq!(count(&b, drc::ViolationKind::TraceInPour), 1);
    assert_eq!(ground_parts(&b, 1.0), 1);
    let was = copper(&b);
    assert_eq!(leave(&mut b, None), 0);
    assert_eq!(copper(&b), was);
    // Without that ground pour it goes there.
    let (id, _) = b.zones().find(|(_, z)| z.layer == LayerId(2)).unwrap();
    b.remove_zone(id);
    assert_eq!(leave(&mut b, None), 1);
    assert!(b.tracks().any(|(_, t)| t.net == a && t.layer == LayerId(2)));
}

/// A ground pour that stays whole round the ends of the new way is no reason to refuse it.
#[test]
fn a_slot_in_a_ground_pour_is_allowed() {
    let (mut b, a) = over_ground(mm(1.0, 1.0), mm(19.0, 19.0));
    assert_eq!(leave(&mut b, None), 1);
    assert_sound(&b);
    assert_eq!(count(&b, drc::ViolationKind::TraceInPour), 0);
    assert!(b.tracks().any(|(_, t)| t.net == a && t.layer == LayerId(2)));
    assert_eq!(ground_parts(&b, 1.0), 1);
}

fn within_budgets(b: &mut Board, nets: Option<Vec<NetId>>, budget_ripup: bool) -> usize {
    let opts = RouteOptions { nets, budget_ripup, snap: 10 * UM, pitch: 200 * UM, ..RouteOptions::default() };
    keep_via_budgets(b, &opts, true)
}

fn vias_of(b: &Board, net: NetId) -> usize {
    b.vias().filter(|(_, v)| v.net == net).count()
}

fn keepout(b: &mut Board, layer: LayerId, from: (f64, f64), to: (f64, f64)) {
    b.add_keepout(Keepout {
        name: None,
        shape: Shape::rect(Rect::new(mm(from.0, from.1), mm(to.0, to.1))),
        layers: LayerSet::single(layer),
        kind: KeepoutKind::All,
        holes: Vec::new(),
        net: None,
    })
    .unwrap();
}

/// Two walls on the top layer from edge to edge between the pads of `A`: two vias are its
/// budget and all it needs, but it comes up between the walls and goes down again. `X` runs
/// between the walls on the bottom from edge to edge (`x`: how it is held), so while it stays
/// that hop is `A`'s only way.
fn hopping(x: Option<FixedState>) -> (Board, NetId, NetId) {
    let mut b = board();
    let via = b.rules.class(b.rules.default_class()).via_padstack.unwrap();
    let (a, n) = (b.add_net("A", None).unwrap(), b.add_net("X", None).unwrap());
    pad(&mut b, "A1", mm(2.0, 10.0), a);
    pad(&mut b, "A2", mm(18.0, 10.0), a);
    for x in [6.0, 13.0] {
        keepout(&mut b, TOP, (x, 0.0), (x + 1.0, 20.0));
    }
    let free = FixedState::Unfixed;
    for (l, x0, x1) in [(TOP, 2.0, 4.0), (BOTTOM, 4.0, 8.0), (TOP, 8.0, 12.0), (BOTTOM, 12.0, 16.0), (TOP, 16.0, 18.0)]
    {
        run(&mut b, a, l, &[(x0, 10.0), (x1, 10.0)], free);
    }
    for x in [4.0, 8.0, 12.0, 16.0] {
        b.add_via(a, mm(x, 10.0), via, None, free).unwrap();
    }
    if let Some(x) = x {
        pad(&mut b, "X1", mm(10.0, 1.0), n);
        pad(&mut b, "X2", mm(10.0, 19.0), n);
        run(&mut b, n, TOP, &[(10.0, 1.0), (10.0, 2.0)], x);
        run(&mut b, n, BOTTOM, &[(10.0, 2.0), (10.0, 18.0)], x);
        run(&mut b, n, TOP, &[(10.0, 18.0), (10.0, 19.0)], x);
        for y in [2.0, 18.0] {
            b.add_via(n, mm(10.0, y), via, None, x).unwrap();
        }
        // The bottom is closed past its vias.
        keepout(&mut b, BOTTOM, (9.6, 0.0), (10.4, 1.6));
        keepout(&mut b, BOTTOM, (9.6, 18.4), (10.4, 20.0));
    }
    (b, a, n)
}

/// A finished net over its via budget is routed again within it; one within it is let be.
#[test]
fn a_finished_net_over_its_via_budget_is_routed_again_within_it() {
    let (mut b, a, _) = hopping(None);
    assert_eq!(count(&b, drc::ViolationKind::ViaBudget), 1);
    let before = drc::check(&b);
    let copper_mm = |b: &Board| b.tracks().map(|(_, t)| t.seg.a.dist(t.seg.b)).sum::<f64>() / 1e6;
    let was = copper_mm(&b);
    assert_eq!(within_budgets(&mut b, None, false), 1);
    assert_sound(&b);
    assert_eq!(vias_of(&b, a), 2);
    assert!(copper_mm(&b) <= was + 0.1);
    let after = drc::check(&b);
    for v in &after.warnings {
        let n = |r: &drc::DrcReport| r.warnings.iter().filter(|w| w.kind == v.kind).count();
        assert!(n(&after) <= n(&before), "{v:?}");
    }
    let done = copper(&b);
    assert_eq!(within_budgets(&mut b, None, false), 0);
    assert_eq!(copper(&b), done);
}

/// Locked copper and nets outside the run keep their vias.
#[test]
fn a_via_budget_never_moves_what_is_held() {
    let (mut b, _, x) = hopping(None);
    let was = copper(&b);
    assert_eq!(within_budgets(&mut b, Some(vec![x]), false), 0);
    assert_eq!(copper(&b), was);
    let vias: Vec<_> = b.vias().map(|(id, _)| id).collect();
    for v in vias {
        b.set_via_fixed(v, FixedState::UserFixed);
    }
    let was = copper(&b);
    assert_eq!(within_budgets(&mut b, None, false), 0);
    assert_eq!(copper(&b), was);
}

/// A way within the budget that cuts a supply pour apart is not taken.
#[test]
fn a_via_budget_never_cuts_a_pour_apart() {
    let (mut b, a, _) = hopping(None);
    let r = b.add_net("VCC3V3", None).unwrap();
    b.add_zone(Zone {
        name: None,
        net: r,
        layer: BOTTOM,
        outline: Polygon::from_rect(&Rect::new(mm(9.0, 0.5), mm(11.0, 19.5))),
        priority: 0,
        holes: vec![],
        thermal: None,
        hatched: false,
        clearance: None,
        min_thickness: None,
        remove_islands: None,
    })
    .unwrap();
    // Its loads at both ends, joined by the pour alone.
    let via = b.rules.class(b.rules.default_class()).via_padstack.unwrap();
    for y in [2.0, 18.0] {
        pad(&mut b, &format!("R{y}"), mm(10.0, y), r);
        b.add_via(r, mm(10.0, y), via, None, FixedState::UserFixed).unwrap();
    }
    assert_eq!(ratsnest(&b).incomplete_nets, 0);
    let was = copper(&b);
    assert_eq!(within_budgets(&mut b, None, false), 0);
    assert_eq!(copper(&b), was);
    assert_eq!(vias_of(&b, a), 4);
}

/// On request a plain net in the way is moved, but only the run's own copper.
#[test]
fn a_net_in_the_way_of_a_via_budget_is_moved() {
    let (mut b, a, x) = hopping(Some(FixedState::Unfixed));
    assert_sound(&b);
    let was = copper(&b);
    assert_eq!(within_budgets(&mut b, None, false), 0);
    assert_eq!(copper(&b), was);
    assert_eq!(within_budgets(&mut b, None, true), 1);
    assert_sound(&b);
    assert!(vias_of(&b, a) <= 2 && vias_of(&b, x) <= 2);
    let (mut b, a, _) = hopping(Some(FixedState::UserFixed));
    let was = copper(&b);
    assert_eq!(within_budgets(&mut b, None, true), 0);
    assert_eq!(copper(&b), was);
    assert_eq!(vias_of(&b, a), 4);
}

/// Two pads of `r` side by side and a trace between them with three bends more than it needs,
/// round copper that leaves only one simpler way: at 45° out of the first pad, turning 0.71 mm
/// from its centre.
fn bent_round(r: i64) -> Board {
    let mut b = board();
    let (a, c) = (b.add_net("A", None).unwrap(), b.add_net("C", None).unwrap());
    let ps = b.add_padstack(Padstack::smd("wide", TOP, Shape::circle(Point::ORIGIN, r)));
    let fp = b.add_footprint(Footprint {
        name: "P".into(),
        pins: vec![FootprintPin { name: "1".into(), padstack: ps, offset: Point::ORIGIN, rotation_mdeg: 0 }],
        courtyard: None,
    });
    for (name, at) in [("A1", mm(5.0, 5.0)), ("A2", mm(8.0, 5.5))] {
        let part = b.place_component(name, fp, Placement::front(at, 0)).unwrap();
        let p = b.component(part).pads[0];
        b.connect_pad(p, a).unwrap();
    }
    run(&mut b, c, TOP, &[(6.4, 5.0), (6.8, 5.0)], FixedState::UserFixed);
    let way = [(5.0, 5.0), (5.0, 6.8), (5.2, 7.0), (7.8, 7.0), (8.0, 6.8), (8.0, 5.5)];
    run(&mut b, a, TOP, &way, FixedState::Unfixed);
    b
}

/// A route that turns inside the pad it ends in would trade a bend for a strict tee: it is no
/// simpler one.
#[test]
fn extra_bends_do_not_ask_for_a_turn_inside_a_pad() {
    assert_eq!(count(&bent_round(300 * UM), drc::ViolationKind::ExtraBends), 1);
    let b = bent_round(900 * UM);
    assert_eq!(count(&b, drc::ViolationKind::ExtraBends), 0);
    let chain = &drc::layout::plain_chains(&b).into_iter().find(|c| c.pts.len() > 3).unwrap();
    assert!(drc::layout::simpler_route(&b, chain, 1, None).is_some());
}
