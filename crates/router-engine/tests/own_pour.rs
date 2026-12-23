//! `remove_own_pour_tracks`: the run's tracks inside their own net's pour come off, the
//! design's stay, and the net stays joined.

use router_core::board::{Footprint, FootprintPin, Padstack, Placement, ThermalRelief, Zone, ZoneConnection};
use router_core::connectivity::{items_by_net, net_islands};
use router_core::drc::tracks_in_own_pour;
use router_core::rules::{LayerRule, NetClass, Rules};
use router_core::units::UM;
use router_core::{Board, FixedState, LayerId, LayerSet, NetId, Point, Polygon, Rect, Shape, Stackup};
use router_engine::remove_own_pour_tracks;

fn mm(x: f64, y: f64) -> Point {
    Point::new((x * 1e6).round() as i64, (y * 1e6).round() as i64)
}

const TOP: LayerId = LayerId(0);

/// Two pads of GND at (5, 5) and (15, 5) in one zone of it, joined by thermal spokes.
fn board() -> (Board, NetId, NetId) {
    board_with(None)
}

/// [`board`] with a clearance of the zone's own.
fn board_with(clearance: Option<i64>) -> (Board, NetId, NetId) {
    let rules = Rules::new(NetClass::new("default", LayerRule::new(150 * UM, 150 * UM)));
    let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, mm(20.0, 10.0)));
    let mut b = Board::new("t", Stackup::kicad_signal(2), rules, outline);
    let gnd = b.add_net("GND", None).unwrap();
    let sig = b.add_net("S", None).unwrap();
    let ps = b.add_padstack(Padstack::smd("p", TOP, Shape::rect(Rect::from_center(Point::ORIGIN, 400 * UM, 400 * UM))));
    let fp = b.add_footprint(Footprint {
        name: "p".into(),
        pins: vec![FootprintPin { name: "1".into(), padstack: ps, offset: Point::ORIGIN, rotation_mdeg: 0 }],
        courtyard: None,
    });
    for (name, x) in [("A", 5.0), ("B", 15.0)] {
        let c = b.place_component(name, fp, Placement::front(mm(x, 5.0), 0)).unwrap();
        b.connect_pad(b.component(c).pads[0], gnd).unwrap();
    }
    b.add_zone(Zone {
        name: None,
        net: gnd,
        layer: TOP,
        outline: Polygon::from_rect(&Rect::new(mm(1.0, 1.0), mm(19.0, 9.0))),
        priority: 0,
        holes: Vec::new(),
        thermal: Some(ThermalRelief { connection: ZoneConnection::Thermal, spoke_width: 300 * UM, gap: 250 * UM }),
        hatched: false,
        clearance,
        min_thickness: Some(200 * UM),
        remove_islands: None,
    })
    .unwrap();
    (b, gnd, sig)
}

fn islands(b: &Board, net: NetId) -> usize {
    net_islands(b, &items_by_net(b)[net]).len()
}

/// Lays the two-corner GND route between the pads.
fn route(b: &mut Board, net: NetId, fixed: FixedState) {
    for w in [mm(5.0, 5.0), mm(8.0, 5.0), mm(9.0, 6.0), mm(15.0, 6.0), mm(15.0, 5.0)].windows(2) {
        b.add_track(net, TOP, w[0], w[1], 150 * UM, fixed).unwrap();
    }
}

#[test]
fn covered_router_tracks_go_and_the_net_stays_joined() {
    let (mut b, gnd, _) = board();
    route(&mut b, gnd, FixedState::Unfixed);
    assert_eq!(remove_own_pour_tracks(&mut b), 4);
    assert_eq!(b.tracks().count(), 0);
    assert_eq!(islands(&b, gnd), 1);
    assert_eq!(remove_own_pour_tracks(&mut b), 0, "nothing left");
}

#[test]
fn held_tracks_are_reported_and_stay() {
    for fixed in [FixedState::UserFixed, FixedState::EscapeLocked] {
        let (mut b, gnd, _) = board();
        route(&mut b, gnd, fixed);
        assert_eq!(tracks_in_own_pour(&b, 0).len(), 4);
        assert_eq!(remove_own_pour_tracks(&mut b), 0);
        assert_eq!(b.tracks().count(), 4);
    }
}

/// Another net's track cuts the pour in two: the GND route is what joins the halves where
/// it crosses under the cut's end, so the track there stays.
#[test]
fn a_track_that_joins_a_cut_pour_stays() {
    let (mut b, gnd, sig) = board();
    route(&mut b, gnd, FixedState::Unfixed);
    b.add_track(sig, TOP, mm(12.0, 0.7), mm(12.0, 5.7), 150 * UM, FixedState::UserFixed).unwrap();
    b.add_track(sig, TOP, mm(12.0, 6.3), mm(12.0, 9.3), 150 * UM, FixedState::UserFixed).unwrap();
    assert_eq!(islands(&b, gnd), 1);
    remove_own_pour_tracks(&mut b);
    assert_eq!(islands(&b, gnd), 1);
    let left: Vec<_> = b.tracks().filter(|(_, t)| t.net == gnd).map(|(_, t)| t.seg).collect();
    assert!(left.iter().any(|s| s.a == mm(9.0, 6.0) && s.b == mm(15.0, 6.0)), "{left:?}");
}

/// The ends of `net`'s tracks that are in no pad, on no via's centre and on no other track.
fn free_ends(b: &Board, net: NetId) -> Vec<Point> {
    let mut out = Vec::new();
    for (id, t) in b.tracks().filter(|(_, t)| t.net == net) {
        for p in [t.seg.a, t.seg.b] {
            let pad =
                b.pads().any(|(_, x)| x.net == Some(net) && x.shape_on(t.layer).is_some_and(|s| s.contains_point(p)));
            let via = b.vias().any(|(_, v)| v.net == net && v.position == p);
            let track = b.tracks().any(|(o, x)| o != id && x.net == net && x.seg.contains_point(p));
            if !(pad || via || track) {
                out.push(p);
            }
        }
    }
    out
}

/// A via of `net` at `p`.
fn via(b: &mut Board, net: NetId, p: Point) {
    let ps = b.add_padstack(Padstack::through("v", LayerSet::all(2), Shape::circle(Point::ORIGIN, 225 * UM), 200 * UM));
    b.add_via(net, p, ps, None, FixedState::Unfixed).unwrap();
}

/// The zone keeps further off the other net than the route does, so its void bites into
/// one piece of the route: the covered pieces either side stay with it, not to leave it
/// loose in the pour, while a run of its own goes.
#[test]
fn a_run_with_an_uncovered_piece_stays_whole() {
    let (mut b, gnd, sig) = board_with(Some(300 * UM));
    route(&mut b, gnd, FixedState::Unfixed);
    b.add_track(sig, TOP, mm(12.0, 6.4), mm(13.0, 6.4), 150 * UM, FixedState::UserFixed).unwrap();
    via(&mut b, gnd, mm(7.0, 2.0));
    for w in [mm(5.0, 5.0), mm(5.0, 3.0), mm(6.0, 2.0), mm(7.0, 2.0)].windows(2) {
        b.add_track(gnd, TOP, w[0], w[1], 150 * UM, FixedState::Unfixed).unwrap();
    }
    assert_eq!(tracks_in_own_pour(&b, 0).len(), 6, "all but the bitten piece");
    assert_eq!(remove_own_pour_tracks(&mut b), 3);
    assert_eq!(b.tracks().filter(|(_, t)| t.net == gnd).count(), 4);
    assert_eq!(free_ends(&b, gnd), []);
    assert_eq!(islands(&b, gnd), 1);
}

/// A branch to a via tees into the route: covered, it goes and leaves the route, of which
/// a piece is not covered, whole.
#[test]
fn a_covered_branch_goes_off_a_run_that_stays() {
    let (mut b, gnd, sig) = board_with(Some(300 * UM));
    route(&mut b, gnd, FixedState::Unfixed);
    b.add_track(sig, TOP, mm(12.0, 6.4), mm(13.0, 6.4), 150 * UM, FixedState::UserFixed).unwrap();
    via(&mut b, gnd, mm(11.0, 3.0));
    b.add_track(gnd, TOP, mm(11.0, 6.0), mm(11.0, 3.0), 150 * UM, FixedState::Unfixed).unwrap();
    assert_eq!(remove_own_pour_tracks(&mut b), 1);
    assert_eq!(b.tracks().filter(|(_, t)| t.net == gnd).count(), 4);
    assert_eq!(free_ends(&b, gnd), []);
}

/// The branch is what stays: the route it tees into, in the middle of a piece, holds its
/// end and stays too.
#[test]
fn a_run_holding_a_branch_that_stays_is_kept() {
    for fixed in [FixedState::Unfixed, FixedState::UserFixed] {
        let (mut b, gnd, sig) = board_with(Some(300 * UM));
        route(&mut b, gnd, FixedState::Unfixed);
        via(&mut b, gnd, mm(12.0, 3.0));
        b.add_track(gnd, TOP, mm(12.0, 6.0), mm(12.0, 3.0), 150 * UM, fixed).unwrap();
        if fixed == FixedState::Unfixed {
            b.add_track(sig, TOP, mm(12.4, 4.0), mm(12.4, 5.0), 150 * UM, FixedState::UserFixed).unwrap();
        }
        assert_eq!(remove_own_pour_tracks(&mut b), 0);
        assert_eq!(free_ends(&b, gnd), []);
    }
}
