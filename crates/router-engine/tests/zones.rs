//! Copper zones (pours, plane areas) as connectivity: pads that touch a zone of their net
//! are connected through it, and the router connects the rest by reaching the zone.

use router_core::board::{Footprint, FootprintPin, Padstack, Placement, Zone};
use router_core::connectivity::{islands, net_islands, ratsnest};
use router_core::layer::Layer;
use router_core::rules::{LayerRule, NetClass, Rules};
use router_core::units::UM;
use router_core::{Board, LayerId, LayerSet, NetId, Point, Polygon, Rect, Shape, Stackup, drc};
use router_engine::{RouteOptions, route_board};

fn mm(x: f64, y: f64) -> Point {
    Point::new((x * 1e6).round() as i64, (y * 1e6).round() as i64)
}

/// A 4-layer board: F.Cu, In1.Cu (plane layer, no plane net), In2.Cu, B.Cu.
fn board() -> Board {
    let mut rules = Rules::new(NetClass::new("default", LayerRule::new(150 * UM, 150 * UM)));
    let st = Stackup::new(vec![
        Layer::signal("F.Cu"),
        Layer::plane("In1.Cu", None),
        Layer::signal("In2.Cu"),
        Layer::signal("B.Cu"),
    ]);
    let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, mm(30.0, 20.0)));
    let mut b = Board::new("zones", st, Rules::new(NetClass::new("x", LayerRule::new(1, 1))), outline);
    let via =
        b.add_padstack(Padstack::through("via600", LayerSet::all(4), Shape::circle(Point::ORIGIN, 300 * UM), 300 * UM));
    let d = rules.default_class();
    rules.class_mut(d).via_padstack = Some(via);
    b.rules = rules;
    b
}

fn smd(b: &mut Board, name: &str, at: Point, layer: LayerId, net: NetId) {
    let key = format!("smd{}", layer.0);
    let ps = match b.padstack_by_name(&key) {
        Some(p) => p,
        None => b.add_padstack(Padstack::smd(key.clone(), layer, Shape::circle(Point::ORIGIN, 250 * UM))),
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

/// A zone's cut-out carries no copper: a pad inside it is not connected by the zone, a
/// route into the zone cannot end there, and a keepout drawn as a ring leaves its middle
/// open.
#[test]
fn cut_outs_in_zones_and_rule_areas() {
    use router_core::board::{Keepout, KeepoutKind};
    let mut b = board();
    let gnd = b.add_net("GND", None).unwrap();
    smd(&mut b, "A", mm(5.0, 5.0), LayerId(0), gnd);
    smd(&mut b, "B", mm(15.0, 10.0), LayerId(0), gnd);
    let rect = |a: Point, c: Point| Polygon::from_rect(&Rect::new(a, c));
    // A pour over the whole board with a 6 x 6 mm cut-out around B.
    let hole = rect(mm(12.0, 7.0), mm(18.0, 13.0));
    b.add_zone(Zone {
        name: Some("GND_TOP".into()),
        net: gnd,
        layer: LayerId(0),
        outline: rect(mm(1.0, 1.0), mm(29.0, 19.0)),
        priority: 0,
        holes: vec![hole],
    })
    .unwrap();
    let items: Vec<_> = b.net(gnd).pads.iter().map(|&p| router_core::ItemRef::Pad(p)).collect();
    let isl = net_islands(&b, &items);
    assert_eq!(isl.len(), 2, "B sits in the cut-out: {isl:?}");
    assert_eq!(ratsnest(&b).incomplete_nets, 1);

    // The router joins B to the pour's copper, outside the cut-out.
    let rep = route_board(&mut b, &RouteOptions::default());
    assert!(rep.converged && rep.failed.is_empty(), "{rep:#?}");
    assert_eq!(ratsnest(&b).incomplete_nets, 0);
    assert!(drc::check(&b).is_clean());
    let reach = b.tracks().map(|(_, t)| (t.seg.b - mm(15.0, 10.0)).length().max((t.seg.a - mm(15.0, 10.0)).length()));
    assert!(reach.fold(0.0, f64::max) >= 3e6, "the track leaves the 3 mm cut-out");

    // A ring-shaped rule area: tracks are forbidden on the ring, allowed in its middle.
    let mut b = board();
    b.add_keepout(Keepout {
        name: Some("ring".into()),
        shape: Shape::polygon(rect(mm(5.0, 5.0), mm(25.0, 15.0))),
        layers: LayerSet::single(LayerId(0)),
        kind: KeepoutKind::Track,
        holes: vec![rect(mm(8.0, 8.0), mm(22.0, 12.0))],
    })
    .unwrap();
    let sig = b.add_net("S", None).unwrap();
    let probe = |b: &Board, a: Point, c: Point| {
        let s = Shape::track(a, c, 150 * UM);
        b.clearance_conflicts(&s, LayerId(0), Some(sig), router_core::board::ProbeKind::Track).len()
    };
    assert_eq!(probe(&b, mm(10.0, 10.0), mm(20.0, 10.0)), 0, "inside the cut-out");
    assert_eq!(probe(&b, mm(6.0, 6.0), mm(7.0, 6.0)), 1, "on the ring");
    assert_eq!(probe(&b, mm(7.0, 10.0), mm(10.0, 10.0)), 1, "crossing the rim");
    assert_eq!(probe(&b, mm(1.0, 1.0), mm(3.0, 1.0)), 0, "outside");
}

#[test]
fn pads_touching_a_zone_are_one_island() {
    let mut b = board();
    let gnd = b.add_net("GND", None).unwrap();
    smd(&mut b, "A", mm(5.0, 5.0), LayerId(0), gnd);
    smd(&mut b, "B", mm(25.0, 5.0), LayerId(0), gnd);
    smd(&mut b, "C", mm(15.0, 15.0), LayerId(0), gnd);
    let items: Vec<_> = b.net(gnd).pads.iter().map(|&p| router_core::ItemRef::Pad(p)).collect();
    assert_eq!(islands(&b, &items).len(), 3);
    // A pour on F.Cu covering A and B (not C) joins them.
    let pour = Polygon::from_rect(&Rect::new(mm(2.0, 2.0), mm(28.0, 8.0)));
    b.add_zone(Zone {
        name: Some("GND_TOP".into()),
        net: gnd,
        layer: LayerId(0),
        outline: pour,
        priority: 0,
        holes: Vec::new(),
    })
    .unwrap();
    let isl = net_islands(&b, &items);
    assert_eq!(isl.len(), 2);
    assert_eq!(isl[0].items.len(), 2);
    assert_eq!(isl[0].areas.len(), 1);
    assert_eq!(ratsnest(&b).airwires.len(), 1);
}

#[test]
fn pads_drop_vias_into_a_plane_zone() {
    let mut b = board();
    let gnd = b.add_net("GND", None).unwrap();
    let sig = b.add_net("SIG", None).unwrap();
    // Three GND pads on F.Cu far apart, a GND zone over the whole In1.Cu plane layer, and a
    // signal crossing between them.
    smd(&mut b, "G1", mm(4.0, 4.0), LayerId(0), gnd);
    smd(&mut b, "G2", mm(26.0, 4.0), LayerId(0), gnd);
    smd(&mut b, "G3", mm(15.0, 16.0), LayerId(0), gnd);
    smd(&mut b, "S1", mm(2.0, 10.0), LayerId(0), sig);
    smd(&mut b, "S2", mm(28.0, 10.0), LayerId(0), sig);
    let plane = Polygon::from_rect(&Rect::new(mm(0.5, 0.5), mm(29.5, 19.5)));
    b.add_zone(Zone {
        name: Some("GND_PLANE".into()),
        net: gnd,
        layer: LayerId(1),
        outline: plane,
        priority: 0,
        holes: Vec::new(),
    })
    .unwrap();
    let rep = route_board(&mut b, &RouteOptions::default());
    assert!(rep.converged && rep.failed.is_empty(), "{:#?}", rep.failed);
    let r = drc::check(&b);
    assert!(r.is_clean(), "{:#?}", r.violations);
    assert_eq!(ratsnest(&b).incomplete_nets, 0);
    // Each GND pad reaches the plane with a short stub and one via, instead of tracks
    // running between the pads.
    let gnd_len: f64 = b.tracks().filter(|(_, t)| t.net == gnd).map(|(_, t)| (t.seg.b - t.seg.a).length()).sum();
    assert!(gnd_len < 3.0 * 2.0e6, "GND track length {gnd_len}");
    assert!(b.vias().filter(|(_, v)| v.net == gnd).count() >= 3);
}

#[test]
fn pads_reach_a_pour_on_a_routing_layer() {
    let mut b = board();
    let gnd = b.add_net("GND", None).unwrap();
    // Two GND pads on F.Cu; a GND pour on B.Cu under the right half only.
    smd(&mut b, "G1", mm(4.0, 10.0), LayerId(0), gnd);
    smd(&mut b, "G2", mm(26.0, 10.0), LayerId(0), gnd);
    let pour = Polygon::from_rect(&Rect::new(mm(16.0, 1.0), mm(29.0, 19.0)));
    b.add_zone(Zone { name: None, net: gnd, layer: LayerId(3), outline: pour, priority: 0, holes: Vec::new() })
        .unwrap();
    let rep = route_board(&mut b, &RouteOptions::default());
    assert!(rep.converged && rep.failed.is_empty(), "{:#?}", rep.failed);
    assert!(drc::check(&b).is_clean());
    assert_eq!(ratsnest(&b).incomplete_nets, 0);
    // Some GND copper ends inside the pour on B.Cu.
    let on_b = b.tracks().any(|(_, t)| t.net == gnd && t.layer == LayerId(3));
    let via_in = b.vias().any(|(_, v)| v.net == gnd && v.position.x >= mm(16.0, 0.0).x);
    assert!(on_b || via_in);
}
