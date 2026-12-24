//! `clear_pour_edges` and `cover_slivers`: ground vias off supply pours' edges and thin copper
//! out of the pours, only where nothing needs them.

use router_core::board::{Footprint, FootprintPin, Padstack, Placement, ViaFinish, Zone};
use router_core::drc::{ViolationKind, check, layout::at_pour_edge};
use router_core::ids::PadstackId;
use router_core::pieces::refilled;
use router_core::rules::{LayerRule, NetClass, Rules};
use router_core::units::UM;
use router_core::{Board, FixedState, LayerId, LayerSet, NetId, Point, Polygon, Rect, Shape, Stackup};
use router_engine::{Kept, Role, clear_pour_edges, cover_slivers};

const TOP: LayerId = LayerId(0);
const BOTTOM: LayerId = LayerId(1);

fn mm(x: f64, y: f64) -> Point {
    Point::new((x * 1e6).round() as i64, (y * 1e6).round() as i64)
}

fn zone(b: &mut Board, net: NetId, layer: LayerId, (a, c): (Point, Point), priority: u32) {
    b.add_zone(Zone {
        name: None,
        net,
        layer,
        outline: Polygon::from_rect(&Rect::new(a, c)),
        priority,
        holes: Vec::new(),
        thermal: None,
        hatched: false,
        clearance: None,
        min_thickness: Some(250 * UM),
        remove_islands: None,
    })
    .unwrap();
}

struct Nets {
    gnd: NetId,
    vcc: NetId,
    via: PadstackId,
}

/// 40 × 40 mm with ground poured on top, and below up to x = 16, and a rail over x 15 to 30, y 10 to 30 on top.
fn rail() -> (Board, Nets) {
    let rules = Rules::new(NetClass::new("default", LayerRule::new(150 * UM, 150 * UM)));
    let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, mm(40.0, 40.0)));
    let mut b = Board::new("t", Stackup::kicad_signal(2), rules, outline);
    let gnd = b.add_net("GND", None).unwrap();
    let vcc = b.add_net("VCC", None).unwrap();
    let round = Shape::circle(Point::ORIGIN, 225 * UM);
    let via = b.add_padstack(Padstack::through("v", LayerSet::all(2), round, 200 * UM));
    zone(&mut b, gnd, TOP, (mm(0.5, 0.5), mm(39.5, 39.5)), 0);
    zone(&mut b, gnd, BOTTOM, (mm(0.5, 0.5), mm(16.0, 39.5)), 0);
    zone(&mut b, vcc, TOP, (mm(15.0, 10.0), mm(30.0, 30.0)), 1);
    part(&mut b, "U1", vcc, mm(22.0, 20.0));
    (b, Nets { gnd, vcc, via })
}

fn stitch(b: &mut Board, n: &Nets, at: Point) {
    b.add_via(n.gnd, at, n.via, None, FixedState::Unfixed).unwrap();
}

/// Ground vias in rows 2 mm apart, clear of the rail.
fn grid(b: &mut Board, n: &Nets) {
    for (x, y) in (0..3).flat_map(|i| (0..8).map(move |j| (9 + 2 * i, 13 + 2 * j))) {
        stitch(b, n, mm(f64::from(x), f64::from(y)));
    }
}

/// Two pads, `name`'s first at `at` on `net` and its second 2 mm on.
fn part(b: &mut Board, name: &str, net: NetId, at: Point) {
    let pad = Shape::rect(Rect::from_center(Point::ORIGIN, 500 * UM, 500 * UM));
    let ps = b.add_padstack(Padstack::smd("p", TOP, pad));
    let pin = |k: i64| FootprintPin {
        name: (k + 1).to_string(),
        padstack: ps,
        offset: Point::new(k * 2_000_000, 0),
        rotation_mdeg: 0,
    };
    let fp = b.add_footprint(Footprint { name: name.into(), pins: vec![pin(0), pin(1)], courtyard: None });
    let c = b.place_component(name, fp, Placement::front(at, 0)).unwrap();
    b.connect_pad(b.component(c).pads[0], net).unwrap();
}

const EDGE: (f64, f64) = (14.6, 20.0);

/// A via at the rail's edge with stitches round it goes; the report tells it from one well
/// inside the rail.
#[test]
fn a_redundant_stitch_at_an_edge_goes() {
    let (mut b, n) = rail();
    grid(&mut b, &n);
    stitch(&mut b, &n, mm(EDGE.0, EDGE.1));
    let wraps: Vec<bool> =
        check(&b).warnings.iter().filter(|v| v.kind == ViolationKind::PourEdgeWrap).map(at_pour_edge).collect();
    assert_eq!(wraps, [true]);
    let vias = b.vias().count();
    let out = clear_pour_edges(&mut b, 100);
    assert_eq!((out.before, out.after), ((1, 0), (0, 0)));
    assert_eq!((out.removed, out.slid, out.drops), (1, 0, 0));
    assert_eq!(b.vias().count(), vias - 1);
    assert_eq!(clear_pour_edges(&mut b, 100).changes(), 0, "nothing left");
}

#[test]
fn mid_pour_vias_are_told_apart() {
    let (mut b, n) = rail();
    stitch(&mut b, &n, mm(20.0, 15.0));
    let report = check(&b);
    let wrap = report.warnings.iter().find(|v| v.kind == ViolationKind::PourEdgeWrap).unwrap();
    assert!(!at_pour_edge(wrap) && wrap.message.contains("mid-pour"), "{}", wrap.message);
}

/// With no other stitch near, the via is what ties the pours down there: it only moves.
#[test]
fn a_needed_stitch_slides_clear() {
    let (mut b, n) = rail();
    stitch(&mut b, &n, mm(EDGE.0, EDGE.1));
    let finish = ViaFinish { filled: Some(true), ..ViaFinish::default() };
    let id = b.vias().next().unwrap().0;
    b.set_via_finish(id, finish);
    let out = clear_pour_edges(&mut b, 100);
    assert_eq!((out.removed, out.slid, out.after), (0, 1, (0, 0)));
    let via = b.vias().find(|(_, v)| v.net == n.gnd).unwrap().1;
    assert!(via.position.dist(mm(EDGE.0, EDGE.1)) <= 2.0e6, "{:?}", via.position);
    assert_eq!(via.finish, finish, "its hole is finished as it was");
}

/// Vias something needs keep their place, however many stitches are near.
#[test]
fn vias_with_a_task_stay() {
    type Change = fn(&mut Board, &Nets);
    let cases: [(Role, Change); 4] = [
        (Role::Locked, |b, n| {
            let id = b.vias().find(|(_, v)| v.position == mm(EDGE.0, EDGE.1)).unwrap().0;
            b.remove_via(id);
            b.add_via(n.gnd, mm(EDGE.0, EDGE.1), n.via, None, FixedState::UserFixed).unwrap();
        }),
        (Role::Return, |b, n| {
            let [p, m] = ["D_P", "D_N"].map(|x| b.add_net(x, None).unwrap());
            b.add_diff_pair("D", p, m, None).unwrap();
            for (net, y) in [(p, 21.0), (m, 21.7)] {
                b.add_via(net, mm(14.0, y), n.via, None, FixedState::UserFixed).unwrap();
            }
        }),
        (Role::Capacitor, |b, n| part(b, "C1", n.gnd, mm(13.8, 20.0))),
        (Role::Joint, |b, n| {
            for x in [13.0, 14.0] {
                b.add_track(n.gnd, TOP, mm(EDGE.0, EDGE.1), mm(x, 19.0), 150 * UM, FixedState::Unfixed).unwrap();
            }
        }),
    ];
    for (role, change) in cases {
        let (mut b, n) = rail();
        grid(&mut b, &n);
        stitch(&mut b, &n, mm(EDGE.0, EDGE.1));
        change(&mut b, &n);
        let out = clear_pour_edges(&mut b, 100);
        assert_eq!(out.changes(), 0, "{role:?}");
        assert_eq!(out.left.keys().copied().collect::<Vec<_>>(), [role]);
    }
}

/// The last via that joins a piece of ground pour stays, as does one of the board edge's fence.
#[test]
fn a_last_joint_and_the_fence_stay() {
    let (mut b, n) = rail();
    // A pocket of ground on top, walled off by another net's locked track.
    let s = b.add_net("S", None).unwrap();
    let wall = [(14.95, 18.0), (12.0, 18.0), (12.0, 22.0), (14.95, 22.0)];
    for w in wall.windows(2) {
        b.add_track(s, TOP, mm(w[0].0, w[0].1), mm(w[1].0, w[1].1), 150 * UM, FixedState::UserFixed).unwrap();
    }
    for y in [15.0, 25.0] {
        stitch(&mut b, &n, mm(10.0, y));
    }
    stitch(&mut b, &n, mm(EDGE.0, EDGE.1));
    let out = clear_pour_edges(&mut b, 100);
    assert_eq!(out.removed, 0, "it may move in its pocket only");
    let inside = |p: Point| p.x > mm(12.0, 0.0).x && p.y > mm(0.0, 18.0).y && p.y < mm(0.0, 22.0).y;
    assert!(b.vias().any(|(_, v)| v.net == n.gnd && inside(v.position)));

    let (mut b, n) = rail();
    zone(&mut b, n.vcc, TOP, (mm(1.0, 1.0), mm(8.0, 8.0)), 1);
    b.add_via(n.vcc, mm(5.0, 5.0), n.via, None, FixedState::UserFixed).unwrap();
    stitch(&mut b, &n, mm(8.4, 2.0));
    let out = clear_pour_edges(&mut b, 100);
    assert_eq!((out.changes(), out.left.get(&Role::Fence)), (0, Some(&(1, 0))));
}

/// Ground on both layers of a 20 × 20 mm board, cut on top along x = 10 but for a neck of
/// `neck` µm in the middle; `joints`: ground vias in each half.
fn necked(neck: i64, joints: &[f64]) -> (Board, Nets) {
    let rules = Rules::new(NetClass::new("default", LayerRule::new(150 * UM, 150 * UM)));
    let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, mm(20.0, 20.0)));
    let mut b = Board::new("t", Stackup::kicad_signal(2), rules, outline);
    let gnd = b.add_net("GND", None).unwrap();
    let vcc = b.add_net("VCC", None).unwrap();
    let s = b.add_net("S", None).unwrap();
    let round = Shape::circle(Point::ORIGIN, 225 * UM);
    let via = b.add_padstack(Padstack::through("v", LayerSet::all(2), round, 200 * UM));
    for l in [TOP, BOTTOM] {
        zone(&mut b, gnd, l, (mm(0.5, 0.5), mm(19.5, 19.5)), 0);
    }
    let half = (neck * UM + 450 * UM) / 2;
    for (y, end) in [(0.4, 10_000_000 - half), (19.6, 10_000_000 + half)] {
        let to = Point::new(10_000_000, end);
        b.add_track(s, TOP, mm(10.0, y), to, 150 * UM, FixedState::UserFixed).unwrap();
    }
    for &x in joints {
        b.add_via(gnd, mm(x, 10.0), via, None, FixedState::UserFixed).unwrap();
    }
    (b, Nets { gnd, vcc, via })
}

/// [`necked`] with the right half walled down to a corner of some 6 mm².
fn cornered(neck: i64) -> (Board, Nets) {
    let (mut b, n) = necked(neck, &[5.0, 11.5]);
    let s = b.nets().find(|(_, n)| n.name == "S").unwrap().0;
    for w in [(10.0, 11.5, 12.5, 11.5), (12.5, 11.5, 12.5, 8.5), (12.5, 8.5, 10.0, 8.5)] {
        b.add_track(s, TOP, mm(w.0, w.1), mm(w.2, w.3), 150 * UM, FixedState::UserFixed).unwrap();
    }
    (b, n)
}

fn thin(b: &Board) -> usize {
    refilled(b, 400 * UM, None).iter().map(|z| z.thin.len()).sum()
}

/// A pour is not cut in two large halves for a neck, though each has its own joints.
#[test]
fn a_neck_between_large_halves_stays() {
    let (mut b, _) = necked(300, &[5.0, 15.0]);
    let out = cover_slivers(&mut b, 100);
    assert_eq!((out.before, out.areas, out.left.get(&Kept::Joint)), (1, 0, Some(&1)));
}

/// A neck between a pour and a corner of it, each joined to the other layer, is covered, and
/// only the neck.
#[test]
fn a_neck_is_covered_where_both_parts_have_their_joints() {
    let (mut b, _) = cornered(300);
    assert_eq!(thin(&b), 1);
    let was: f64 = refilled(&b, 400 * UM, None).iter().map(|z| z.total).sum();
    let (tracks, vias) = (b.tracks().count(), b.vias().count());
    let out = cover_slivers(&mut b, 100);
    assert_eq!((out.before, out.after, out.areas, out.shoved), (1, 0, 1, 0));
    assert!(out.left.is_empty());
    assert_eq!(b.pour_keepouts.len(), 1);
    assert_eq!(b.pour_keepouts[0].name.as_deref(), Some("NO_POUR_SLIVER_1"));
    assert_eq!((b.tracks().count(), b.vias().count()), (tracks, vias));
    let now: f64 = refilled(&b, 400 * UM, None).iter().map(|z| z.total).sum();
    assert!(was - now < 1.0, "{was} {now}");
    assert_eq!(cover_slivers(&mut b, 100).areas, 0, "nothing left");
}

/// Wide enough, there is nothing to cover; and a neck that alone joins a half stays.
#[test]
fn wide_necks_and_only_joints_stay() {
    let (mut b, _) = necked(600, &[5.0, 15.0]);
    assert_eq!((cover_slivers(&mut b, 100).before, b.pour_keepouts.len()), (0, 0));
    let (mut b, _) = necked(300, &[5.0]);
    let out = cover_slivers(&mut b, 100);
    assert_eq!((out.areas, out.after), (0, 1));
    assert_eq!(out.left.get(&Kept::Joint), Some(&1));
}

/// No area beside a pair, which needs the copper for its return current.
#[test]
fn a_neck_beside_a_pair_stays() {
    let (mut b, _) = necked(300, &[5.0, 15.0]);
    let [p, m] = ["D_P", "D_N"].map(|x| b.add_net(x, None).unwrap());
    b.add_diff_pair("D", p, m, None).unwrap();
    for (net, x) in [(p, 9.8), (m, 10.2)] {
        b.add_track(net, BOTTOM, mm(x, 5.0), mm(x, 15.0), 150 * UM, FixedState::UserFixed).unwrap();
    }
    let out = cover_slivers(&mut b, 100);
    assert_eq!((out.areas, out.left.get(&Kept::Reference)), (0, Some(&1)));
}

/// A supply's neck may carry its current: it is never covered.
#[test]
fn a_supply_neck_stays() {
    let (mut b, n) = necked(300, &[]);
    let zones: Vec<_> = b.zones().map(|(id, _)| id).collect();
    for id in zones {
        b.remove_zone(id);
    }
    zone(&mut b, n.vcc, TOP, (mm(0.5, 0.5), mm(19.5, 19.5)), 0);
    for x in [5.0, 15.0] {
        b.add_via(n.vcc, mm(x, 10.0), n.via, None, FixedState::UserFixed).unwrap();
    }
    let out = cover_slivers(&mut b, 100);
    assert_eq!((out.areas, out.left.get(&Kept::Supply)), (0, Some(&1)));
}

/// The neck between a wall's end and a plain track is widened by moving the track, no area.
#[test]
fn a_plain_track_beside_a_neck_is_shoved() {
    let (mut b, _) = necked(300, &[5.0, 15.0]);
    let upper = b.tracks().find(|(_, t)| t.seg.a.y > mm(0.0, 15.0).y).unwrap().0;
    b.remove_track(upper);
    let plain = b.add_net("P", None).unwrap();
    b.add_track(plain, TOP, mm(0.4, 10.375), mm(19.6, 10.375), 150 * UM, FixedState::Unfixed).unwrap();
    for x in [5.0, 15.0] {
        let v = b.vias().next().unwrap().1.clone();
        b.add_via(v.net, mm(x, 15.0), v.padstack, None, FixedState::UserFixed).unwrap();
    }
    let out = cover_slivers(&mut b, 100);
    assert_eq!((out.before, out.after, out.shoved, out.areas), (1, 0, 1, 0));
}
