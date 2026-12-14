//! Delay-aware detours on a small board: a match-group member far shorter than its reference
//! is routed through bumps that land it inside its delay window during routing.

use router_core::board::{Footprint, FootprintPin, MatchGroup, Padstack, Placement};
use router_core::connectivity::ratsnest;
use router_core::rules::{LayerRule, NetClass, Rules};
use router_core::units::UM;
use router_core::{Board, LayerId, NetId, Point, Polygon, Rect, Shape, Stackup, drc};
use router_engine::{RouteOptions, net_delay, route_board};

fn mm(x: f64, y: f64) -> Point {
    Point::new((x * 1e6).round() as i64, (y * 1e6).round() as i64)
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

/// A reference spanning 34 mm and a member spanning 22 mm, with room beside the member.
fn board() -> (Board, NetId, NetId) {
    let rules = Rules::new(NetClass::new("default", LayerRule::new(150 * UM, 150 * UM)));
    let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, mm(40.0, 30.0)));
    let mut b = Board::new("detour", Stackup::kicad_signal(2), rules, outline);
    let (r, a) = (b.add_net("REF", None).unwrap(), b.add_net("SIG", None).unwrap());
    tp(&mut b, "R1", mm(3.0, 5.0), r);
    tp(&mut b, "R2", mm(37.0, 5.0), r);
    tp(&mut b, "A1", mm(3.0, 15.0), a);
    tp(&mut b, "A2", mm(25.0, 15.0), a);
    b.match_groups.push(MatchGroup {
        name: "G".into(),
        reference: Some(r),
        nets: vec![a],
        tolerance_ps: 5.0,
        meander_gap_multiplier: 3.0,
        by_length: false,
    });
    (b, r, a)
}

/// Count of 90° turns between consecutive tracks of `net`.
fn right_angles(b: &Board, net: NetId) -> usize {
    let tracks: Vec<_> = b.tracks().filter(|(_, t)| t.net == net).map(|(_, t)| (t.seg.a, t.seg.b)).collect();
    let mut n = 0;
    for (i, &(a0, a1)) in tracks.iter().enumerate() {
        for &(b0, b1) in &tracks[i + 1..] {
            if let Some(p) = [a0, a1].into_iter().find(|p| *p == b0 || *p == b1) {
                let u = if a0 == p { a1 - p } else { a0 - p };
                let v = if b0 == p { b1 - p } else { b0 - p };
                n += usize::from(u.x * v.x + u.y * v.y == 0);
            }
        }
    }
    n
}

#[test]
fn short_member_detours_into_its_window() {
    let (mut b, r, a) = board();
    let rep = route_board(&mut b, &RouteOptions::default());
    assert!(rep.converged && rep.failed.is_empty(), "{:#?}", rep.failed);
    let target = net_delay(&b, r).total_ps();
    let got = net_delay(&b, a).total_ps();
    // Within tolerance and never past the target (which would move it for the group).
    assert!(got >= target - 5.0 && got <= target - 0.5, "member {got:.1} ps vs target {target:.1} ps");
    let d = rep.detours.iter().find(|d| d.net == "SIG").expect("detour reported");
    assert!(d.short_ps > 50.0 && d.added_ps > d.short_ps - 5.0 && d.added_ps <= d.short_ps, "{d:?}");
    let report = drc::check(&b);
    assert!(report.is_clean(), "{:#?}", report.violations);
    assert_eq!(ratsnest(&b).incomplete_nets, 0);
    // Octilinear, on the output grid, and every bump corner already chamfered.
    assert!(b.tracks().all(|(_, t)| {
        let v = t.seg.b - t.seg.a;
        let grid = [t.seg.a, t.seg.b].iter().all(|p| p.x % 100 == 0 && p.y % 100 == 0);
        grid && (v.x == 0 || v.y == 0 || v.x.abs() == v.y.abs())
    }));
    assert_eq!(right_angles(&b, a), 0);
}

#[test]
fn detours_can_be_switched_off() {
    let (mut b, r, a) = board();
    let rep = route_board(&mut b, &RouteOptions { delay_detours: false, ..RouteOptions::default() });
    assert!(rep.converged && rep.detours.is_empty());
    assert!(net_delay(&b, r).total_ps() - net_delay(&b, a).total_ps() > 50.0);
}
