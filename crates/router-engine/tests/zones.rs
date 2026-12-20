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
        thermal: None,
        hatched: false,
        clearance: None,
        min_thickness: None,
        remove_islands: None,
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
        net: None,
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

/// A pour joins two ground pads until a signal track is routed across it. The zone is
/// poured again after routing, the cut shows, and the ground pads are joined another way.
#[test]
fn a_pour_cut_by_a_route_is_repaired() {
    let build = || {
        let mut b = board();
        let (gnd, sig) = (b.add_net("GND", None).unwrap(), b.add_net("S", None).unwrap());
        smd(&mut b, "A", mm(5.0, 10.0), LayerId(0), gnd);
        smd(&mut b, "B", mm(25.0, 10.0), LayerId(0), gnd);
        // The signal's pads sit at the zone's rim, so its track severs the pour.
        smd(&mut b, "S1", mm(15.0, 1.3), LayerId(0), sig);
        smd(&mut b, "S2", mm(15.0, 18.7), LayerId(0), sig);
        b.add_zone(Zone {
            name: Some("GND_TOP".into()),
            net: gnd,
            layer: LayerId(0),
            outline: Polygon::from_rect(&Rect::new(mm(1.0, 1.0), mm(29.0, 19.0))),
            priority: 0,
            holes: Vec::new(),
            thermal: None,
            hatched: false,
            clearance: None,
            min_thickness: None,
            remove_islands: None,
        })
        .unwrap();
        (b, gnd)
    };
    // As placed, the pour joins A and B: only the signal needs routing.
    let (b, gnd) = build();
    assert_eq!(ratsnest(&b).incomplete_nets, 1);
    assert!(ratsnest(&b).airwires.iter().all(|a| a.net != gnd));

    // Planned on the pour as it stands and not repaired: the board is reported routed and
    // the ground net is open.
    let trusting = RouteOptions { trust_pours: true, ..RouteOptions::default() };
    let (mut b, gnd) = build();
    let rep = route_board(&mut b, &RouteOptions { pour_repairs: 0, ..trusting.clone() });
    assert!(rep.failed.is_empty(), "{rep:#?}");
    assert!(ratsnest(&b).airwires.iter().any(|a| a.net == gnd), "the signal track cut the pour");

    // With the repair, ground is joined again (under the track on another layer, or round
    // it).
    let (mut b, gnd) = build();
    let rep = route_board(&mut b, &trusting);
    assert!(rep.converged && rep.failed.is_empty(), "{rep:#?}");
    assert_eq!(ratsnest(&b).incomplete_nets, 0);
    assert!(drc::check(&b).is_clean());
    assert!(b.tracks().any(|(_, t)| t.net == gnd) || b.vias().any(|(_, v)| v.net == gnd));

    // By default the pour is not counted on in the first place: ground gets its own
    // connection in the main negotiation, where everything can still move. So it does
    // with rails planned on their pours (`plan_on_supply_pours`): ground is no rail.
    for fed in [false, true] {
        let (mut b, _) = build();
        let opts = RouteOptions { pour_repairs: 0, plan_on_supply_pours: fed, ..RouteOptions::default() };
        let rep = route_board(&mut b, &opts);
        assert!(rep.converged && rep.failed.is_empty(), "{rep:#?}");
        assert_eq!(ratsnest(&b).incomplete_nets, 0, "fed: {fed}");
        assert!(drc::check(&b).is_clean());
    }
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
        thermal: None,
        hatched: false,
        clearance: None,
        min_thickness: None,
        remove_islands: None,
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
        thermal: None,
        hatched: false,
        clearance: None,
        min_thickness: None,
        remove_islands: None,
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
    b.add_zone(Zone {
        name: None,
        net: gnd,
        layer: LayerId(3),
        outline: pour,
        priority: 0,
        holes: Vec::new(),
        thermal: None,
        hatched: false,
        clearance: None,
        min_thickness: None,
        remove_islands: None,
    })
    .unwrap();
    // Planned on the pours as they stand (`trust_pours`): the pads are joined through the
    // pour, and some GND copper ends inside it on B.Cu.
    let mut trusting = b.clone();
    let rep = route_board(&mut trusting, &RouteOptions { trust_pours: true, ..RouteOptions::default() });
    assert!(rep.converged && rep.failed.is_empty(), "{:#?}", rep.failed);
    assert!(drc::check(&trusting).is_clean());
    assert_eq!(ratsnest(&trusting).incomplete_nets, 0);
    let on_b = trusting.tracks().any(|(_, t)| t.net == gnd && t.layer == LayerId(3));
    let via_in = trusting.vias().any(|(_, v)| v.net == gnd && v.position.x >= mm(16.0, 0.0).x);
    assert!(on_b || via_in);
    // By default a pour on a layer the router routes on is not counted on: the pads are
    // joined with copper of their own.
    let rep = route_board(&mut b, &RouteOptions::default());
    assert!(rep.converged && rep.failed.is_empty(), "{:#?}", rep.failed);
    assert!(drc::check(&b).is_clean());
    assert_eq!(ratsnest(&b).incomplete_nets, 0);
    let items: Vec<_> = b.net(gnd).pads.iter().map(|&p| router_core::ItemRef::Pad(p)).collect();
    let copper: Vec<_> = items
        .into_iter()
        .chain(b.tracks().filter(|(_, t)| t.net == gnd).map(|(id, _)| router_core::ItemRef::Track(id)))
        .chain(b.vias().filter(|(_, v)| v.net == gnd).map(|(id, _)| router_core::ItemRef::Via(id)))
        .collect();
    assert_eq!(islands(&b, &copper).len(), 1);
}

/// Two capacitors side by side over a ground pour on the other side of a 2-layer board:
/// each drops its ground pad to the pour by its own via instead of sharing one.
#[test]
fn decoupling_capacitors_over_a_pour_drop_by_their_own_vias() {
    decap_drops(RouteOptions::default(), false);
}

/// The same with the pour a power rail's and rails planned on their pours as poured
/// (`plan_on_supply_pours`): the capacitors still drop to it by vias of their own.
#[test]
fn decoupling_drops_with_pour_fed_planning() {
    decap_drops(RouteOptions { plan_on_supply_pours: true, ..RouteOptions::default() }, true);
    decap_drops(RouteOptions { plan_on_supply_pours: true, ..RouteOptions::default() }, false);
}

/// Two capacitors over a pour on B.Cu: of ground, or of the rail (`power_pour`).
fn decap_drops(opts: RouteOptions, power_pour: bool) {
    let mut rules = Rules::new(NetClass::new("default", LayerRule::new(150 * UM, 150 * UM)));
    let st = Stackup::new(vec![Layer::signal("F.Cu"), Layer::signal("B.Cu")]);
    let rect = |a: Point, c: Point| Polygon::from_rect(&Rect::new(a, c));
    let mut b = Board::new(
        "decap",
        st,
        Rules::new(NetClass::new("x", LayerRule::new(1, 1))),
        rect(Point::ORIGIN, mm(30.0, 20.0)),
    );
    let via =
        b.add_padstack(Padstack::through("via600", LayerSet::all(2), Shape::circle(Point::ORIGIN, 300 * UM), 300 * UM));
    let d = rules.default_class();
    rules.class_mut(d).via_padstack = Some(via);
    b.rules = rules;
    let (gnd, vcc) = (b.add_net("GND", None).unwrap(), b.add_net("VCC", None).unwrap());
    let pad = b.add_padstack(Padstack::smd(
        "c0402",
        LayerId(0),
        Shape::rect(Rect::from_center(Point::ORIGIN, 250 * UM, 300 * UM)),
    ));
    let cap = b.add_footprint(Footprint {
        name: "C0402".into(),
        pins: ["1", "2"]
            .iter()
            .zip([-500 * UM, 500 * UM])
            .map(|(n, x)| FootprintPin { name: (*n).into(), padstack: pad, offset: Point::new(x, 0), rotation_mdeg: 0 })
            .collect(),
        courtyard: None,
    });
    for (name, y) in [("C1", 10.0), ("C2", 12.0)] {
        let c = b.place_component(name, cap, Placement::front(mm(15.0, y), 0)).unwrap();
        let pads = b.component(c).pads.clone();
        b.connect_pad(pads[0], vcc).unwrap();
        b.connect_pad(pads[1], gnd).unwrap();
    }
    smd(&mut b, "U1", mm(5.0, 11.0), LayerId(0), vcc);
    smd(&mut b, "U2", mm(25.0, 5.0), LayerId(0), gnd);
    b.add_zone(Zone {
        name: Some("BOTTOM".into()),
        net: if power_pour { vcc } else { gnd },
        layer: LayerId(1),
        outline: rect(mm(1.0, 1.0), mm(29.0, 19.0)),
        priority: 0,
        holes: Vec::new(),
        thermal: None,
        hatched: false,
        clearance: None,
        min_thickness: None,
        remove_islands: None,
    })
    .unwrap();
    let rep = route_board(&mut b, &opts);
    assert!(rep.failed.is_empty(), "{:?}", rep.failed);
    assert_eq!(ratsnest(&b).incomplete_nets, 0);
    let report = drc::check(&b);
    assert!(report.is_clean(), "{report:?}");
    assert!(drc::shared_decoupling_vias(&b).is_empty(), "{:?}", drc::shared_decoupling_vias(&b));
    // Each capacitor's pad on the pour's net reaches a via of its own.
    let drops: Vec<_> = b
        .components()
        .filter(|(c, _)| drc::is_capacitor(&b, *c))
        .map(|(_, comp)| drc::pad_drop_vias(&b, comp.pads[if power_pour { 0 } else { 1 }]))
        .collect();
    assert!(drops.iter().all(|d| !d.is_empty()), "{drops:?}");
    assert_ne!(drops[0][0].0, drops[1][0].0);
}

/// A run that routes only the signal holds the ground net, whose pour joins its two pads:
/// the signal's straight way across the pour would cut it in two, and nothing may add
/// copper to a held net. The run is routed again with the pour's cut cells priced, and
/// the signal goes under the pour on another layer, so ground stays joined.
#[test]
fn a_partial_route_spares_a_held_pour() {
    let build = || {
        let mut b = board();
        let (gnd, sig) = (b.add_net("GND", None).unwrap(), b.add_net("S", None).unwrap());
        smd(&mut b, "A", mm(5.0, 10.0), LayerId(0), gnd);
        smd(&mut b, "B", mm(25.0, 10.0), LayerId(0), gnd);
        smd(&mut b, "S1", mm(15.0, 1.3), LayerId(0), sig);
        smd(&mut b, "S2", mm(15.0, 18.7), LayerId(0), sig);
        b.add_zone(Zone {
            name: Some("GND_TOP".into()),
            net: gnd,
            layer: LayerId(0),
            outline: Polygon::from_rect(&Rect::new(mm(1.0, 1.0), mm(29.0, 19.0))),
            priority: 0,
            holes: Vec::new(),
            thermal: None,
            hatched: false,
            clearance: None,
            min_thickness: None,
            remove_islands: None,
        })
        .unwrap();
        (b, gnd, sig)
    };
    // Without the check (no pour repairs), the signal cuts the held pour.
    let (mut b, gnd, sig) = build();
    let rep = route_board(&mut b, &RouteOptions { nets: Some(vec![sig]), pour_repairs: 0, ..RouteOptions::default() });
    assert!(rep.failed.is_empty(), "{rep:#?}");
    assert!(ratsnest(&b).airwires.iter().any(|a| a.net == gnd), "the straight track cuts the pour");

    let (mut b, gnd, sig) = build();
    let rep = route_board(&mut b, &RouteOptions { nets: Some(vec![sig]), ..RouteOptions::default() });
    assert!(rep.converged && rep.failed.is_empty(), "{rep:#?}");
    assert_eq!(ratsnest(&b).incomplete_nets, 0, "{:?}", ratsnest(&b).airwires);
    assert!(drc::check(&b).is_clean());
    // Ground is joined by its pour alone, as before: the held net got no copper.
    assert!(!b.tracks().any(|(_, t)| t.net == gnd) && !b.vias().any(|(_, v)| v.net == gnd));
    assert!(b.vias().any(|(_, v)| v.net == sig), "the signal crosses under the pour");
}

/// A thermal pad whose spokes along x end on pads of other nets, so it reaches its pour
/// through two spokes (±y), and a signal net S whose pads sit either side of it 0.9 mm up:
/// the straight route between them runs across the +y spoke's end.
fn starving_board() -> (Board, NetId) {
    thermal_pad_board(true)
}

/// [`starving_board`], with or without the pads of other nets along x.
fn thermal_pad_board(others: bool) -> (Board, NetId) {
    use router_core::board::{ThermalRelief, ZoneConnection};
    let mut b = board();
    let gnd = b.add_net("GND", None).unwrap();
    let sig = b.add_net("S", None).unwrap();
    let square = b.add_padstack(Padstack::smd(
        "sq350",
        LayerId(0),
        Shape::rect(Rect::from_center(Point::ORIGIN, 350 * UM, 350 * UM)),
    ));
    let place = |b: &mut Board, name: &str, at: Point, net: NetId| {
        let fp = b.add_footprint(Footprint {
            name: name.into(),
            pins: vec![FootprintPin { name: "1".into(), padstack: square, offset: Point::ORIGIN, rotation_mdeg: 0 }],
            courtyard: None,
        });
        let c = b.place_component(name, fp, Placement::front(at, 0)).unwrap();
        let pad = b.component(c).pads[0];
        b.connect_pad(pad, net).unwrap();
    };
    place(&mut b, "G", mm(15.0, 10.0), gnd);
    // Pads of two unrouted nets 1 mm either side take the spokes along x.
    for (k, x) in [14.0, 16.0].into_iter().enumerate().filter(|_| others) {
        let n = b.add_net(format!("X{k}"), None).unwrap();
        place(&mut b, &format!("X{k}"), mm(x, 10.0), n);
    }
    smd(&mut b, "S1", mm(5.0, 10.9), LayerId(0), sig);
    smd(&mut b, "S2", mm(25.0, 10.9), LayerId(0), sig);
    b.add_zone(Zone {
        name: Some("GND_TOP".into()),
        net: gnd,
        layer: LayerId(0),
        outline: Polygon::from_rect(&Rect::new(mm(8.0, 6.0), mm(22.0, 14.0))),
        priority: 0,
        holes: Vec::new(),
        thermal: Some(ThermalRelief { connection: ZoneConnection::Thermal, spoke_width: 300 * UM, gap: 300 * UM }),
        hatched: false,
        clearance: None,
        min_thickness: Some(200 * UM),
        remove_islands: None,
    })
    .unwrap();
    (b, sig)
}

fn net_items(b: &Board, net: NetId) -> Vec<router_core::ItemRef> {
    b.net(net)
        .pads
        .iter()
        .map(|&p| router_core::ItemRef::Pad(p))
        .chain(b.tracks().filter(|(_, t)| t.net == net).map(|(id, _)| router_core::ItemRef::Track(id)))
        .chain(b.vias().filter(|(_, v)| v.net == net).map(|(id, _)| router_core::ItemRef::Via(id)))
        .collect()
}

/// With `price_spokes` the search prices a spoke a thermal pad cannot spare: S is routed
/// round the +y spoke's end, so the pad keeps both spokes; unpriced and unrepaired, the
/// straight route starves it.
#[test]
fn routes_keep_off_spokes_a_thermal_pad_needs() {
    let (mut b, sig) = starving_board();
    assert!(drc::starved_thermals(&b).is_empty());
    let plain = RouteOptions { price_spokes: false, thermal_relief: false, ..RouteOptions::default() };
    let mut unpriced = b.clone();
    let r = route_board(&mut unpriced, &plain);
    assert!(r.failed.is_empty());
    assert_eq!(drc::starved_thermals(&unpriced).len(), 1, "{:#?}", drc::thermal_pads(&unpriced));
    let r = route_board(&mut b, &RouteOptions { price_spokes: true, thermal_relief: false, ..RouteOptions::default() });
    assert!(r.failed.is_empty());
    assert!(drc::starved_thermals(&b).is_empty(), "{:#?}", drc::thermal_pads(&b));
    assert_eq!(net_islands(&b, &net_items(&b, sig)).len(), 1, "S stays connected");
}

/// A routed track across the one free spoke of a thermal pad (its other spokes end on
/// pads of other nets) starves it; the relief pass routes that net again clear of the
/// spoke and the pad reaches its pour through two.
#[test]
fn routed_copper_does_not_starve_a_thermal_pad() {
    use router_core::board::FixedState;
    let (mut b, sig) = starving_board();
    // A route dipping to a run 0.9 mm off the pad's centre: across its +y spoke.
    let path = [mm(5.0, 10.9), mm(25.0, 10.9)];
    for w in path.windows(2) {
        b.add_track(sig, LayerId(0), w[0], w[1], 150 * UM, FixedState::Unfixed).unwrap();
    }
    // Only -y is free: one spoke, starved.
    assert_eq!(drc::starved_thermals(&b).len(), 1, "{:#?}", drc::thermal_pads(&b));
    let kept = router_engine::relieve_starved_thermals(
        &mut b,
        &RouteOptions { thermal_relief: true, ..RouteOptions::default() },
    );
    assert_eq!(kept, 1);
    assert!(drc::starved_thermals(&b).is_empty(), "{:#?}", drc::thermal_pads(&b));
    assert_eq!(net_islands(&b, &net_items(&b, sig)).len(), 1, "S stays connected");
    assert!(drc::check(&b).is_clean());
}

/// A ground pad near the edge of a supply zone (on another layer) drops to its plane
/// outside the zone and its wrap margin, where there is room, so the supply pour's edge
/// does not wrap round the via (`PourEdgeWrap`): priced in the search on request
/// (`RouteOptions::wrap_vias`), and slid there by the optimiser otherwise. Without either
/// the via sits by the pad.
#[test]
fn ground_drops_keep_off_supply_pour_edges() {
    let run = |wrap_vias: bool, optimise: bool| {
        let mut b = board();
        let gnd = b.add_net("GND", None).unwrap();
        let vcc = b.add_net("VCC", None).unwrap();
        smd(&mut b, "G1", mm(6.0, 10.0), LayerId(0), gnd);
        smd(&mut b, "G2", mm(25.0, 10.0), LayerId(0), gnd);
        smd(&mut b, "V1", mm(2.0, 10.0), LayerId(0), vcc);
        let zone = |net, layer, r: Rect| Zone {
            name: None,
            net,
            layer: LayerId(layer),
            outline: Polygon::from_rect(&r),
            priority: 0,
            holes: Vec::new(),
            thermal: None,
            hatched: false,
            clearance: None,
            min_thickness: None,
            remove_islands: Some(false),
        };
        b.add_zone(zone(gnd, 1, Rect::new(mm(0.5, 0.5), mm(29.5, 19.5)))).unwrap();
        b.add_zone(zone(vcc, 2, Rect::new(mm(0.5, 0.5), mm(6.8, 19.5)))).unwrap();
        let rep = route_board(&mut b, &RouteOptions { wrap_vias, ..RouteOptions::default() });
        assert!(rep.converged && rep.failed.is_empty(), "{:#?}", rep.failed);
        if optimise {
            let o = router_engine::optimize(&mut b, None, 100);
            assert_eq!(o.drops_slid, 1, "{o:?}");
        }
        assert!(drc::check(&b).is_clean());
        assert_eq!(ratsnest(&b).incomplete_nets, 0);
        // G1's drop: the GND via nearest it.
        let x = b
            .vias()
            .filter(|(_, v)| v.net == gnd)
            .map(|(_, v)| v.position)
            .min_by_key(|p| (*p - mm(6.0, 10.0)).norm2())
            .expect("a GND via")
            .x;
        let wraps = drc::check(&b).warnings.iter().filter(|w| w.kind == drc::ViolationKind::PourEdgeWrap).count();
        (x, wraps)
    };
    for (priced, optimise) in [(true, false), (false, true)] {
        let (x, wraps) = run(priced, optimise);
        assert!(x >= mm(7.55, 0.0).x, "GND via at x = {x}");
        assert_eq!(wraps, 0);
    }
    let (x, wraps) = run(false, false);
    assert!(x < mm(7.55, 0.0).x, "unpriced GND via at x = {x}");
    assert_eq!(wraps, 1);
}

/// A ground via standing in its pad with a track leaving it to another pad is that pad's
/// link to the track too: the optimiser's slide (`PourEdgeWrap`) leaves it alone rather
/// than move it, with the track, beside the other pad and cut the first pad off.
#[test]
fn ground_via_in_a_linked_pad_is_not_slid() {
    use router_core::FixedState;
    use router_core::ids::ItemRef;
    let mut b = board();
    let gnd = b.add_net("GND", None).unwrap();
    let vcc = b.add_net("VCC", None).unwrap();
    smd(&mut b, "A", mm(6.0, 10.0), LayerId(0), gnd);
    smd(&mut b, "B", mm(9.0, 10.0), LayerId(0), gnd);
    smd(&mut b, "V1", mm(2.0, 10.0), LayerId(0), vcc);
    let zone = |net, layer, r: Rect| Zone {
        name: None,
        net,
        layer: LayerId(layer),
        outline: Polygon::from_rect(&r),
        priority: 0,
        holes: Vec::new(),
        thermal: None,
        hatched: false,
        clearance: None,
        min_thickness: None,
        remove_islands: Some(false),
    };
    b.add_zone(zone(gnd, 1, Rect::new(mm(0.5, 0.5), mm(29.5, 19.5)))).unwrap();
    b.add_zone(zone(vcc, 2, Rect::new(mm(0.5, 0.5), mm(6.8, 19.5)))).unwrap();
    let ps = b.padstack_by_name("via600").unwrap();
    b.add_via(gnd, mm(6.0, 10.0), ps, None, FixedState::Unfixed).unwrap();
    b.add_track(gnd, LayerId(0), mm(6.0, 10.0), mm(9.0, 10.0), 150 * UM, FixedState::Unfixed).unwrap();
    let items = |b: &Board| -> Vec<ItemRef> {
        b.net(gnd)
            .pads
            .iter()
            .map(|&p| ItemRef::Pad(p))
            .chain(b.tracks().filter(|(_, t)| t.net == gnd).map(|(id, _)| ItemRef::Track(id)))
            .chain(b.vias().filter(|(_, v)| v.net == gnd).map(|(id, _)| ItemRef::Via(id)))
            .collect()
    };
    assert_eq!(net_islands(&b, &items(&b)).len(), 1);
    let o = router_engine::optimize(&mut b, None, 100);
    assert_eq!(net_islands(&b, &items(&b)).len(), 1, "A stays joined");
    assert_eq!(o.drops_slid, 0, "{o:?}");
    assert!(b.vias().any(|(_, v)| v.net == gnd && v.position == mm(6.0, 10.0)));
}

/// A starved thermal pad gets a stub of its pour's net from its centre across the relief
/// onto the pour (a second path, not along the spoke it keeps): it is no longer starved
/// and the board stays clean. A pad starved by locked copper (the design's) gets none.
#[test]
fn starved_thermal_pads_get_a_stub_onto_the_pour() {
    use router_core::board::FixedState;
    let starve = |fixed: FixedState| {
        let (mut b, sig) = thermal_pad_board(false);
        // Short runs of S across the +x, -x and +y spokes' ends; the diagonals stay open.
        for (a, z) in [((0.85, -0.25), (0.85, 0.25)), ((-0.85, -0.25), (-0.85, 0.25)), ((-0.25, 0.85), (0.25, 0.85))] {
            let p = |(x, y): (f64, f64)| mm(15.0 + x, 10.0 + y);
            b.add_track(sig, LayerId(0), p(a), p(z), 150 * UM, fixed).unwrap();
        }
        assert_eq!(drc::starved_thermals(&b).len(), 1, "{:#?}", drc::thermal_pads(&b));
        b
    };
    let c = mm(15.0, 10.0);
    let mut held = starve(FixedState::UserFixed);
    assert_eq!(router_engine::stub_starved_thermals(&mut held, 10), 0);
    assert_eq!(drc::starved_thermals(&held).len(), 1);
    let mut b = starve(FixedState::Unfixed);
    let gnd = b.net_by_name("GND").unwrap();
    assert_eq!(router_engine::stub_starved_thermals(&mut b, 10), 1);
    assert!(drc::starved_thermals(&b).is_empty(), "{:#?}", drc::thermal_pads(&b));
    let stubs: Vec<_> = b.tracks().filter(|(_, t)| t.net == gnd).map(|(_, t)| t.seg).collect();
    assert_eq!(stubs.len(), 1);
    assert!(stubs[0].a == c || stubs[0].b == c, "{stubs:?}");
    // Not along the kept -y spoke.
    let other = if stubs[0].a == c { stubs[0].b } else { stubs[0].a };
    assert!(other.x != c.x, "{other:?}");
    assert!(drc::check(&b).is_clean());
}

/// A starved thermal pad with a via of its net off its centre gets its stub from the via's
/// centre (a track ending inside a via off its centre is flagged by the EDA tool), judged
/// on the pad itself.
#[test]
fn a_thermal_stub_leaves_from_a_via_in_the_pad() {
    use router_core::board::FixedState;
    let (mut b, sig) = thermal_pad_board(false);
    for (a, z) in [((0.85, -0.25), (0.85, 0.25)), ((-0.85, -0.25), (-0.85, 0.25)), ((-0.25, 0.85), (0.25, 0.85))] {
        let p = |(x, y): (f64, f64)| mm(15.0 + x, 10.0 + y);
        b.add_track(sig, LayerId(0), p(a), p(z), 150 * UM, FixedState::Unfixed).unwrap();
    }
    let gnd = b.net_by_name("GND").unwrap();
    let via = b.rules.class(b.rules.default_class()).via_padstack.unwrap();
    let at = mm(15.05, 10.05);
    b.add_via(gnd, at, via, None, FixedState::UserFixed).unwrap();
    assert_eq!(drc::starved_thermals(&b).len(), 1, "{:#?}", drc::thermal_pads(&b));
    assert_eq!(router_engine::stub_starved_thermals(&mut b, 10), 1);
    assert!(drc::starved_thermals(&b).is_empty(), "{:#?}", drc::thermal_pads(&b));
    let stubs: Vec<_> = b.tracks().filter(|(_, t)| t.net == gnd).map(|(_, t)| t.seg).collect();
    assert_eq!(stubs.len(), 1);
    assert!(stubs[0].a == at || stubs[0].b == at, "{stubs:?}");
}
