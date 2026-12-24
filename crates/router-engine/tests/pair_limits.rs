//! `meet_pair_limits`: pairs past KiCad's uncoupled limit, and lanes no tuning can match,
//! routed again on the settled board.

use router_core::board::{Footprint, FootprintPin, MatchGroup, Padstack, Placement, SkewRule};
use router_core::connectivity::ratsnest;
use router_core::layer::Layer;
use router_core::rules::{LayerRule, NetClass, Rules};
use router_core::units::UM;
use router_core::{Board, FixedState, LayerId, NetId, Point, Polygon, Rect, Shape, Stackup, drc};
use router_engine::{PairLimitsReport, RouteOptions, TuneOptions, match_skew_rules, meet_pair_limits};

fn mm(x: f64, y: f64) -> Point {
    Point::new((x * 1e6).round() as i64, (y * 1e6).round() as i64)
}

const TOP: LayerId = LayerId(0);
const BOTTOM: LayerId = LayerId(1);
const W: i64 = 100 * UM;

/// `w` × `h` mm, two signal layers, 0.1 mm legs 0.15 mm apart, 0.45/0.2 mm via.
fn board(w: f64, h: f64) -> Board {
    on(Stackup::kicad_signal(2), w, h)
}

fn on(stackup: Stackup, w: f64, h: f64) -> Board {
    let rules = Rules::new(NetClass::new("default", LayerRule::diff(W, 100 * UM, 150 * UM)));
    let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, mm(w, h)));
    let mut b = Board::new("t", stackup, rules, outline);
    let all = b.stackup().all();
    let via = b.add_padstack(Padstack::through("Via", all, Shape::circle(Point::ORIGIN, 225 * UM), 200 * UM));
    let d = b.rules.default_class();
    b.rules.class_mut(d).via_padstack = Some(via);
    b
}

fn pad(b: &mut Board, name: &str, at: Point, net: NetId) {
    pad_on(b, name, at, TOP, net);
}

fn pad_on(b: &mut Board, name: &str, at: Point, l: LayerId, net: NetId) {
    let kind = format!("p{}", l.0);
    let ps = match b.padstack_by_name(&kind) {
        Some(p) => p,
        None => b.add_padstack(Padstack::smd(kind, l, Shape::circle(Point::ORIGIN, 75 * UM))),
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

/// Pair `name` between pads `±0.125` mm beside `y` at `x0` on the top and `x1` on `far`,
/// `limit` mm uncoupled.
fn pair(b: &mut Board, name: &str, (x0, x1): (f64, f64), far: LayerId, y: f64, limit: f64) -> (NetId, NetId) {
    let (p, n) = (b.add_net(format!("{name}_P"), None).unwrap(), b.add_net(format!("{name}_N"), None).unwrap());
    b.add_diff_pair(name, p, n, None).unwrap();
    let class = b.net(p).class;
    let c = b.rules.class_mut(class);
    c.max_uncoupled_length = Some((limit * 5e5) as i64);
    c.intra_pair_skew_nm = Some(150 * UM);
    for (k, (x, l)) in [(x0, TOP), (x1, far)].into_iter().enumerate() {
        pad_on(b, &format!("{name}P{k}"), mm(x, y + 0.125), l, p);
        pad_on(b, &format!("{name}N{k}"), mm(x, y - 0.125), l, n);
    }
    b.skew_rules.push(SkewRule {
        name: format!("{name} intra"),
        nets: vec![p, n],
        max: 150 * UM,
        within_diff_pairs: true,
    });
    (p, n)
}

/// `pair`'s legs on the bottom between `x0` and `x1`, `off` mm beside `y`, dropped there and
/// back by a via each.
fn under(b: &mut Board, (p, n): (NetId, NetId), (x0, x1): (f64, f64), y: f64, fixed: FixedState) {
    let ps = b.padstack_by_name("Via").unwrap();
    for (net, s) in [(p, 1.0), (n, -1.0)] {
        let (a, c) = (y + s * 0.125, y + s * 0.475);
        run(b, net, TOP, &[(x0, a), (x0 + 1.0, a), (x0 + 1.35, c), (x0 + 3.0, c)], fixed);
        run(b, net, BOTTOM, &[(x0 + 3.0, c), (x1 - 3.0, c)], fixed);
        run(b, net, TOP, &[(x1 - 3.0, c), (x1 - 1.35, c), (x1 - 1.0, a), (x1, a)], fixed);
        b.add_via(net, mm(x0 + 3.0, c), ps, None, fixed).unwrap();
        b.add_via(net, mm(x1 - 3.0, c), ps, None, fixed).unwrap();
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

fn assert_sound(b: &Board) {
    let r = drc::check(b);
    assert!(r.is_clean(), "{:#?}", r.violations);
    assert_eq!(ratsnest(b).incomplete_nets, 0);
}

fn meet(b: &mut Board) -> PairLimitsReport {
    let opts = RouteOptions { pitch: 100 * UM, snap: 1_000, ..RouteOptions::default() };
    meet_pair_limits(b, &opts, &TuneOptions { snap: 1_000, ..TuneOptions::default() }, true)
}

/// A pair hopping splayed under a plain net that crosses its straight way.
fn crossed(pair_fixed: FixedState, plain_fixed: FixedState) -> (Board, (NetId, NetId), NetId) {
    let mut b = board(18.0, 8.0);
    let d = pair(&mut b, "D", (2.0, 16.0), TOP, 4.0, 0.7);
    under(&mut b, d, (2.0, 16.0), 4.0, pair_fixed);
    let s = b.add_net("S", None).unwrap();
    pad(&mut b, "S0", mm(9.0, 1.5), s);
    pad(&mut b, "S1", mm(9.0, 6.5), s);
    run(&mut b, s, TOP, &[(9.0, 1.5), (9.0, 6.5)], plain_fixed);
    assert_sound(&b);
    (b, d, s)
}

#[test]
fn an_over_limit_pair_is_routed_again_and_the_plain_net_in_its_way_moves() {
    let (mut b, (p, n), s) = crossed(FixedState::Unfixed, FixedState::Unfixed);
    let before = drc::uncoupled_length(&b, p, n).0;
    assert!(before > 0.9e6, "{before}");
    let r = meet(&mut b);
    assert_eq!((r.over_before, r.over_after, r.left.len()), (1, 0, 0), "{r:?}");
    assert_eq!(r.rerouted.len(), 1);
    assert_eq!(r.rerouted[0].moved, ["S"]);
    assert!(drc::uncoupled_length(&b, p, n).0 <= 0.7e6);
    // The pair takes the straight way, the plain net the vias.
    assert!(!b.vias().any(|(_, v)| v.net == p || v.net == n));
    assert!(b.vias().any(|(_, v)| v.net == s));
    assert_sound(&b);
    // Within its limits: nothing more to do.
    let was = copper(&b);
    assert_eq!(meet(&mut b), PairLimitsReport::default());
    assert_eq!(copper(&b), was);
}

#[test]
fn held_copper_is_never_moved() {
    // The pair is the design's own.
    let (mut b, ..) = crossed(FixedState::UserFixed, FixedState::Unfixed);
    let was = copper(&b);
    let r = meet(&mut b);
    assert!(r.rerouted.is_empty() && r.over_after == 1, "{r:?}");
    assert_eq!(copper(&b), was);
    // The net in the way is: the pair may only go round or under it.
    let (mut b, _, s) = crossed(FixedState::Unfixed, FixedState::UserFixed);
    let of = |b: &Board| -> Vec<_> { b.tracks().filter(|(_, t)| t.net == s).map(|(_, t)| t.clone()).collect() };
    let was = of(&b);
    let r = meet(&mut b);
    assert!(r.rerouted.iter().all(|x| x.moved.is_empty()), "{r:?}");
    assert_eq!(of(&b), was);
    assert_sound(&b);
}

/// A pair routed again keeps its return path: where its class asks for ground vias beside a
/// change of return plane, the new layer changes have theirs.
#[test]
fn new_layer_changes_get_their_return_vias() {
    let st = Stackup::new(vec![
        Layer::signal("F.Cu").with_thickness_below(200 * UM),
        Layer::plane("In1.Cu", Some("GND")).with_thickness_below(1_000 * UM),
        Layer::plane("In2.Cu", Some("GND")).with_thickness_below(200 * UM),
        Layer::signal("B.Cu"),
    ]);
    let (radius, back) = (1_000 * UM, LayerId(3));
    let mut b = on(st, 18.0, 8.0);
    let gnd = b.add_net("GND", None).unwrap();
    // The far ends are on the other side: any route changes layer.
    let (p, n) = pair(&mut b, "D", (2.0, 16.0), back, 4.0, 1.6);
    // The holes of vias this close merge in the planes whichever way they lie.
    b.drc.skip.insert("antipad_webs".into());
    let class = b.net(p).class;
    b.rules.class_mut(class).require_stitching_via_radius = Some(radius);
    let ps = b.padstack_by_name("Via").unwrap();
    for (net, s) in [(p, 1.0), (n, -1.0)] {
        let (a, c) = (4.0 + s * 0.125, 4.0 + s * 0.475);
        // Turns enough to take it past its limit.
        let mut way = vec![(2.0, a)];
        for x in [3.0, 5.0, 7.0, 9.0] {
            way.extend([(x, a), (x + 0.35, c), (x + 1.0, c), (x + 1.35, a)]);
        }
        way.extend([(11.0, a), (11.35, c), (13.0, c)]);
        run(&mut b, net, TOP, &way, FixedState::Unfixed);
        run(&mut b, net, back, &[(13.0, c), (14.65, c), (15.0, a), (16.0, a)], FixedState::Unfixed);
        b.add_via(net, mm(13.0, c), ps, None, FixedState::Unfixed).unwrap();
    }
    b.add_via(gnd, mm(13.4, 4.0), ps, None, FixedState::Unfixed).unwrap();
    assert_sound(&b);
    let r = meet(&mut b);
    assert_eq!((r.over_before, r.over_after, r.rerouted.len()), (1, 0, 1), "{r:?}");
    assert_sound(&b);
    let of = |k: fn(NetId, NetId) -> bool, x: NetId| -> Vec<Point> {
        b.vias().filter(|(_, v)| k(v.net, x)).map(|(_, v)| v.position).collect()
    };
    let (legs, ground) = (of(|a, g| a != g, gnd), of(|a, g| a == g, gnd));
    assert!(legs.len() >= 2);
    for v in &legs {
        assert!(ground.iter().any(|g| g.dist(*v) <= radius as f64), "{v:?}: {ground:?}");
    }
}

/// A run that routes only some nets leaves every other pair and plain net alone.
#[test]
fn only_the_nets_of_the_run_move() {
    let (mut b, (p, n), _) = crossed(FixedState::Unfixed, FixedState::Unfixed);
    let was = copper(&b);
    let opts = RouteOptions { pitch: 100 * UM, snap: 1_000, nets: Some(vec![p]), ..RouteOptions::default() };
    let r = meet_pair_limits(&mut b, &opts, &TuneOptions::default(), true);
    assert!(r.rerouted.is_empty());
    assert_eq!(copper(&b), was);
    let opts = RouteOptions { nets: Some(vec![p, n]), ..opts };
    let r = meet_pair_limits(&mut b, &opts, &TuneOptions::default(), true);
    assert!(r.rerouted.iter().all(|x| x.moved.is_empty()), "{r:?}");
}

/// A lane whose way under a field of fixed copper leaves no room for the meanders its group
/// needs takes another way, and is tuned there.
#[test]
fn a_lane_without_room_for_meanders_takes_another_way() {
    let mut b = board(40.0, 24.0);
    let short = pair(&mut b, "A", (6.0, 34.0), TOP, 6.0, 12.0);
    let long = pair(&mut b, "B", (3.0, 37.0), TOP, 19.0, 12.0);
    under(&mut b, short, (6.0, 34.0), 6.0, FixedState::Unfixed);
    for (net, s) in [(long.0, 1.0), (long.1, -1.0)] {
        let (a, c) = (19.0 + s * 0.25, 19.0 + s * 0.125);
        run(
            &mut b,
            net,
            TOP,
            &[(3.0, a), (4.0, a), (4.125, c), (35.875, c), (36.0, a), (37.0, a)],
            FixedState::Unfixed,
        );
    }
    // Walls along the short lane, on its layer.
    let wall = b.add_net("W", None).unwrap();
    for y in [5.0, 7.0] {
        run(&mut b, wall, BOTTOM, &[(8.0, y), (32.0, y)], FixedState::UserFixed);
    }
    run(&mut b, wall, BOTTOM, &[(8.0, 5.0), (7.0, 5.0), (7.0, 7.0), (8.0, 7.0)], FixedState::UserFixed);
    // Top copper round the ends, so no meander fits there either.
    for y in [4.9, 7.1] {
        run(&mut b, wall, TOP, &[(6.0, y), (10.0, y)], FixedState::UserFixed);
        run(&mut b, wall, TOP, &[(30.0, y), (34.0, y)], FixedState::UserFixed);
    }
    let nets = vec![short.0, short.1, long.0, long.1];
    let fastest = b.stackup().layer(TOP).ps_per_mm();
    b.match_groups.push(MatchGroup {
        name: "lanes".into(),
        reference: None,
        nets: nets.clone(),
        tolerance_ps: 0.7 * fastest,
        meander_gap_multiplier: 3.0,
        by_length: true,
    });
    b.skew_rules.push(SkewRule { name: "lanes".into(), nets, max: 700 * UM, within_diff_pairs: false });
    let mut tuned = b.clone();
    let t = TuneOptions { snap: 1_000, ..TuneOptions::default() };
    let r = match_skew_rules(&mut tuned, &t, true);
    assert!(r.failing_after > 0, "the tuner alone meets it: {r:?}");
    let r = meet(&mut tuned);
    assert!(r.skew_before_mm > 1.0 && r.skew_after_mm == 0.0, "{r:?}");
    assert_eq!(r.over_after, 0);
    assert!(drc::check(&tuned).is_clean());
}
