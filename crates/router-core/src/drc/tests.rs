use super::*;
use crate::board::{FixedState, Footprint, FootprintPin, Keepout, Padstack, Placement, ProbeKind};
use crate::geom::Polygon;
use crate::layer::{LayerSet, Stackup};
use crate::rules::{LayerRule, NeckDown, NetClass, Rules};
use crate::units::{MM, UM};

fn board() -> Board {
    let mut rules = Rules::new(NetClass::new("DEFAULT", LayerRule::new(100 * UM, 100 * UM)));
    rules.edge_clearance = 200 * UM;
    let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(20 * MM, 20 * MM)));
    Board::new("drc", Stackup::kicad_signal(2), rules, outline)
}

#[test]
fn uncoupled_length_counts_parallel_partners_with_nothing_between() {
    let mut b = board();
    let (p, n) = (b.add_net("D_P", None).unwrap(), b.add_net("D_N", None).unwrap());
    let (l, w, f) = (LayerId(0), 100 * UM, FixedState::Unfixed);
    let pt = |x: f64, y: f64| Point::new((x * MM as f64) as Coord, (y * MM as f64) as Coord);
    // P: 10 mm along y = 5. N: parallel 0.3 mm below over x 2..8 (coupled 6 mm), a
    // second parallel run further away over the same span (the first lies between, so
    // it does not count), and a perpendicular stub (not parallel: no count).
    b.add_track(p, l, pt(1.0, 5.0), pt(11.0, 5.0), w, f).unwrap();
    b.add_track(n, l, pt(2.0, 4.7), pt(8.0, 4.7), w, f).unwrap();
    b.add_track(n, l, pt(2.0, 3.0), pt(8.0, 3.0), w, f).unwrap();
    b.add_track(n, l, pt(9.0, 4.7), pt(9.0, 2.0), w, f).unwrap();
    let (unc, total) = uncoupled_length(&b, p, n);
    assert!((total - 14.7 * MM as f64).abs() < 1.0, "{total}");
    assert!((unc - 8.7 * MM as f64).abs() < 10.0, "{unc}");
    // A long N opposite a P split in two (a bump): both pieces couple, seen from N.
    let mut b = board();
    let (p, n) = (b.add_net("E_P", None).unwrap(), b.add_net("E_N", None).unwrap());
    b.add_track(n, l, pt(1.0, 5.0), pt(11.0, 5.0), w, f).unwrap();
    b.add_track(p, l, pt(1.0, 5.3), pt(5.0, 5.3), w, f).unwrap();
    b.add_track(p, l, pt(6.0, 5.3), pt(11.0, 5.3), w, f).unwrap();
    let (unc, total) = uncoupled_length(&b, p, n);
    assert!((total - 10.0 * MM as f64).abs() < 1.0, "{total}");
    assert!((unc - MM as f64).abs() < 10.0, "{unc}");
    // A distant parallel partner with nothing between couples unless the declared gap
    // limits exclude it.
    let mut b = board();
    let (p, n) = (b.add_net("F_P", None).unwrap(), b.add_net("F_N", None).unwrap());
    b.add_track(p, l, pt(1.0, 5.0), pt(11.0, 5.0), w, f).unwrap();
    b.add_track(n, l, pt(1.0, 7.0), pt(11.0, 7.0), w, f).unwrap();
    assert!(uncoupled_length(&b, p, n).0 < 10.0);
    let d = b.rules.default_class();
    b.rules.class_mut(d).pair_gap_limits.push((None, Some(90 * UM), Some(500 * UM)));
    assert!((uncoupled_length(&b, p, n).0 - 10.0 * MM as f64).abs() < 10.0);
}

#[test]
fn detects_clearance_short_and_respects_same_net() {
    let mut b = board();
    let a = b.add_net("A", None).unwrap();
    let c = b.add_net("C", None).unwrap();
    let l = LayerId(0);
    b.add_track(a, l, Point::new(2 * MM, 5 * MM), Point::new(10 * MM, 5 * MM), 100 * UM, FixedState::Unfixed).unwrap();
    // Same net, overlapping: fine.
    b.add_track(a, l, Point::new(10 * MM, 5 * MM), Point::new(10 * MM, 9 * MM), 100 * UM, FixedState::Unfixed).unwrap();
    assert!(check(&b).is_clean());
    // Other net exactly at clearance (200 µm centerline spacing): fine.
    b.add_track(
        c,
        l,
        Point::new(2 * MM, 5 * MM + 200 * UM),
        Point::new(8 * MM, 5 * MM + 200 * UM),
        100 * UM,
        FixedState::Unfixed,
    )
    .unwrap();
    assert!(check(&b).is_clean());
    // A micrometre closer: violation (shortfalls under `DRC_EPSILON` are rounding).
    b.add_track(
        c,
        l,
        Point::new(2 * MM, 5 * MM - 200 * UM + UM),
        Point::new(8 * MM, 5 * MM - 200 * UM + UM),
        100 * UM,
        FixedState::Unfixed,
    )
    .unwrap();
    let r = check(&b);
    assert_eq!(r.count(ViolationKind::Clearance), 1, "{:#?}", r.violations);
    // Crossing track: short.
    b.add_track(c, l, Point::new(4 * MM, 3 * MM), Point::new(4 * MM, 4 * MM + 950 * UM), 100 * UM, FixedState::Unfixed)
        .unwrap();
    let r = check(&b);
    assert_eq!(r.count(ViolationKind::Short), 1, "{:#?}", r.violations);
    // Different layer: no interaction.
    b.add_track(c, LayerId(1), Point::new(2 * MM, 5 * MM), Point::new(10 * MM, 5 * MM), 100 * UM, FixedState::Unfixed)
        .unwrap();
    assert_eq!(check(&b).violations.len(), 2);
}

#[test]
fn diff_pair_legs_only_need_the_pair_gap() {
    let mut b = board();
    let diff = b.rules.add_class(NetClass::new("DIFF", LayerRule::diff(100 * UM, 120 * UM, 200 * UM)));
    let (p, n, x) = (
        b.add_net("CLK_P", Some(diff)).unwrap(),
        b.add_net("CLK_N", Some(diff)).unwrap(),
        b.add_net("X", Some(diff)).unwrap(),
    );
    b.add_diff_pair("CLK", p, n, Some(diff)).unwrap();
    let l = LayerId(0);
    assert_eq!(b.required_clearance(l, Some(p), Some(n)), 120 * UM);
    assert_eq!(b.required_clearance(l, Some(p), Some(x)), 200 * UM);
    // Legs 220 µm apart centre to centre (100 µm wide): the gap is exactly 120 µm.
    let leg = |b: &mut Board, net, y: i64| {
        b.add_track(net, l, Point::new(2 * MM, y), Point::new(10 * MM, y), 100 * UM, FixedState::Unfixed).unwrap()
    };
    leg(&mut b, p, 5 * MM);
    leg(&mut b, n, 5 * MM + 220 * UM);
    assert!(check(&b).is_clean(), "{:#?}", check(&b).violations);
    // A third net at the same spacing violates the class clearance.
    leg(&mut b, x, 5 * MM + 440 * UM);
    let r = check(&b);
    assert_eq!(r.count(ViolationKind::Clearance), 1);
    assert_eq!(r.violations[0].required, 200 * UM);
}

#[test]
fn microvia_limits_apply_to_single_dielectric_spans_only() {
    let rules = Rules::new(NetClass::new("DEFAULT", LayerRule::new(100 * UM, 100 * UM)));
    let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(20 * MM, 20 * MM)));
    let mut b = Board::new("micro", hdi4(), rules, outline);
    let a = b.add_net("A", None).unwrap();
    let ps =
        Padstack::through("Via[0-3]_200:100_um", LayerSet::all(4), Shape::circle(Point::ORIGIN, 100 * UM), 100 * UM);
    let ps = b.add_padstack(ps);
    // L1→L2 laser microvia: within the 75 µm / 200 µm microvia limits.
    b.add_via(a, Point::new(5 * MM, 5 * MM), ps, Some((LayerId(0), LayerId(1))), FixedState::Unfixed).unwrap();
    assert!(check(&b).is_clean(), "{:#?}", check(&b).violations);
    // The same size as a through via breaks the mechanical 150 µm / 300 µm limits.
    b.add_via(a, Point::new(10 * MM, 5 * MM), ps, None, FixedState::Unfixed).unwrap();
    let r = check(&b);
    assert_eq!(r.count(ViolationKind::ViaSize), 1);
    assert!(r.violations[0].message.starts_with("via "), "{}", r.violations[0].message);
}

/// Four layers with 0.1 mm build-up dielectrics under F.Cu and over B.Cu (1.6 mm board).
fn hdi4() -> Stackup {
    use crate::layer::Layer;
    Stackup::new(vec![
        Layer::signal("F.Cu").with_thickness_below(100 * UM),
        Layer::signal("In1.Cu").with_thickness_below(1_400 * UM),
        Layer::signal("In2.Cu").with_thickness_below(100 * UM),
        Layer::signal("B.Cu"),
    ])
}

fn via_board() -> (Board, crate::ids::NetId) {
    let rules = Rules::new(NetClass::new("DEFAULT", LayerRule::new(100 * UM, 100 * UM)));
    let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(20 * MM, 20 * MM)));
    let mut b = Board::new("vias", hdi4(), rules, outline);
    let a = b.add_net("A", None).unwrap();
    (b, a)
}

#[test]
fn nets_at_different_voltages_keep_the_ipc_spacing_for_their_layer() {
    let (mut b, lv) = via_board();
    let mut hv = NetClass::new("HV", LayerRule::new(100 * UM, 100 * UM));
    hv.voltage = Some(48.0);
    let hv = b.rules.add_class(hv);
    let h = b.add_net("VBUS48", Some(hv)).unwrap();
    // Tracks 0.3 mm apart, edge to edge.
    let (y0, y1) = (5 * MM, 5 * MM + 400 * UM);
    for l in [LayerId(0), LayerId(1)] {
        b.add_track(lv, l, Point::new(2 * MM, y0), Point::new(10 * MM, y0), 100 * UM, FixedState::Unfixed).unwrap();
        b.add_track(h, l, Point::new(2 * MM, y1), Point::new(10 * MM, y1), 100 * UM, FixedState::Unfixed).unwrap();
    }
    // 48 V: 0.6 mm on a bare outer layer, 0.1 mm inside the board.
    let r = check(&b);
    assert_eq!(r.count(ViolationKind::Clearance), 1, "{:#?}", r.violations);
    assert_eq!(r.violations[0].layer, Some(LayerId(0)));
    assert_eq!(r.violations[0].required, 600 * UM);
    // A polymer coating brings the outer requirement to 0.13 mm.
    b.rules.voltage_env.coating = crate::voltage::Coating::Polymer;
    assert!(check(&b).is_clean(), "{:#?}", check(&b).violations);
    b.rules.voltage_env.coating = crate::voltage::Coating::None;
    assert_eq!(b.voltage_clearance(LayerId(0), Some(lv), Some(h)), 600 * UM);
    assert_eq!(b.voltage_clearance(LayerId(0), Some(h), Some(h)), 0);
    assert_eq!(b.rules.max_clearance(), 600 * UM, "probes reach as far as the voltage spacing");
}

#[test]
fn annular_rings_are_measured_on_every_layer_from_the_drill_wall() {
    let (mut b, a) = via_board();
    b.rules.limits.min_annular_ring = 100 * UM;
    // 0.6 mm pad, 0.3 mm drill: a 0.15 mm ring.
    let ps = b.add_padstack(Padstack::through("v", LayerSet::all(4), Shape::circle(Point::ORIGIN, 300 * UM), 300 * UM));
    b.add_via(a, Point::new(5 * MM, 5 * MM), ps, None, FixedState::Unfixed).unwrap();
    assert!(check(&b).is_clean(), "{:#?}", check(&b).violations);
    // A 0.45 mm square pad around a 0.3 mm drill leaves 0.075 mm at the flats.
    let sq = Shape::rect(Rect::new(Point::new(-225 * UM, -225 * UM), Point::new(225 * UM, 225 * UM)));
    let ps2 = b.add_padstack(Padstack::through("sq", LayerSet::all(4), sq, 300 * UM));
    b.add_via(a, Point::new(10 * MM, 5 * MM), ps2, None, FixedState::Unfixed).unwrap();
    let r = check(&b);
    assert_eq!(r.count(ViolationKind::AnnularRing), 1, "{:#?}", r.violations);
    let v = &r.violations[0];
    assert!((v.actual - 75_000.0).abs() < 1.0, "{}", v.actual);
    // Pads have their own limit, unchecked by default.
    assert_eq!(b.rules.limits.min_pad_annular_ring, 0);
}

#[test]
fn aspect_ratios_follow_the_drilled_depth() {
    let (mut b, a) = via_board();
    b.rules.limits.min_via_drill = 100 * UM;
    let ps = b.add_padstack(Padstack::through("v", LayerSet::all(4), Shape::circle(Point::ORIGIN, 200 * UM), 150 * UM));
    // Through: 1.6 mm / 0.15 mm = 10.7, within the 12:1 default.
    b.add_via(a, Point::new(5 * MM, 5 * MM), ps, None, FixedState::Unfixed).unwrap();
    assert!(check(&b).is_clean(), "{:#?}", check(&b).violations);
    b.rules.limits.max_aspect_ratio = 10.0;
    assert_eq!(check(&b).count(ViolationKind::AspectRatio), 1);
    b.rules.limits.max_aspect_ratio = 12.0;
    // A laser microvia through the 1.4 mm core cannot be plated; over 0.1 mm it can.
    let mut m = Padstack::through("m", LayerSet::all(4), Shape::circle(Point::ORIGIN, 100 * UM), 100 * UM);
    m.laser = Some(true);
    let m = b.add_padstack(m);
    b.add_via(a, Point::new(10 * MM, 5 * MM), m, Some((LayerId(0), LayerId(1))), FixedState::Unfixed).unwrap();
    assert!(check(&b).is_clean(), "{:#?}", check(&b).violations);
    b.add_via(a, Point::new(15 * MM, 5 * MM), m, Some((LayerId(1), LayerId(2))), FixedState::Unfixed).unwrap();
    let r = check(&b);
    assert_eq!(r.count(ViolationKind::AspectRatio), 1, "{:#?}", r.violations);
    assert!(r.violations.iter().any(|v| v.message.starts_with("microvia m drills 1.400 mm")));
}

#[test]
fn via_stubs_are_the_barrel_past_the_layers_used() {
    let (mut b, a) = via_board();
    b.rules.limits.min_via_drill = 100 * UM;
    let ps = b.add_padstack(Padstack::through("v", LayerSet::all(4), Shape::circle(Point::ORIGIN, 200 * UM), 150 * UM));
    let at = Point::new(5 * MM, 5 * MM);
    b.add_via(a, at, ps, None, FixedState::Unfixed).unwrap();
    // Joined on the top two layers only: the barrel from layer 1 down is stub.
    b.add_track(a, LayerId(0), Point::new(2 * MM, 5 * MM), at, 100 * UM, FixedState::Unfixed).unwrap();
    b.add_track(a, LayerId(1), at, Point::new(8 * MM, 5 * MM), 100 * UM, FixedState::Unfixed).unwrap();
    assert_eq!(check(&b).count(ViolationKind::ViaStub), 0, "unlimited by default");
    let class = b.net(a).class;
    let stub = b.stackup().via_stub(LayerSet::all(4), b.via_layers_used(b.vias().next().unwrap().1));
    assert!(stub > 0);
    b.rules.class_mut(class).max_via_stub = Some(stub - 1);
    let r = check(&b);
    assert_eq!(r.count(ViolationKind::ViaStub), 1, "{:#?}", r.violations);
    assert!(r.violations.iter().any(|v| v.kind == ViolationKind::ViaStub && v.actual == stub as f64));
    b.rules.class_mut(class).max_via_stub = Some(stub);
    assert_eq!(check(&b).count(ViolationKind::ViaStub), 0);
}

#[test]
fn microvia_stacks_deeper_than_allowed_are_flagged_once() {
    let (mut b, a) = via_board();
    b.rules.limits.max_microvia_aspect_ratio = 0.0;
    let mut m = Padstack::through("m", LayerSet::all(4), Shape::circle(Point::ORIGIN, 100 * UM), 100 * UM);
    m.laser = Some(true);
    let m = b.add_padstack(m);
    let at = Point::new(5 * MM, 5 * MM);
    for l in 0..3 {
        b.add_via(a, at, m, Some((LayerId(l), LayerId(l + 1))), FixedState::Unfixed).unwrap();
    }
    assert!(check(&b).is_clean(), "unlimited by default");
    b.rules.limits.max_stacked_microvias = 2;
    let r = check(&b);
    assert_eq!(r.count(ViolationKind::StackedMicrovias), 1, "{:#?}", r.violations);
    assert_eq!(r.violations[0].actual, 3.0);
    b.rules.limits.max_stacked_microvias = 3;
    assert!(check(&b).is_clean());
}

#[test]
fn via_drills_keep_the_hole_clearance_from_other_copper() {
    use crate::board::NeckRegion;
    let rules = Rules::new(NetClass::new("DEFAULT", LayerRule::new(100 * UM, 150 * UM)));
    let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(20 * MM, 20 * MM)));
    let mut b = Board::new("hc", Stackup::kicad_signal(4), rules, outline);
    b.rules.limits.min_hole_clearance = 250 * UM;
    // A region where the pad clearance drops to 0.09 mm.
    b.neck_regions.push(NeckRegion {
        name: "fanout".into(),
        outline: Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(20 * MM, 20 * MM))),
        width: None,
        clearance: Some(90 * UM),
        layers: None,
    });
    let (gnd, sig) = (b.add_net("GND", None).unwrap(), b.add_net("S", None).unwrap());
    // 0.45 mm pad, 0.2 mm drill: annular 0.125 mm.
    let ps =
        b.add_padstack(Padstack::through("via", LayerSet::all(4), Shape::circle(Point::ORIGIN, 225 * UM), 200 * UM));
    let at = Point::new(5 * MM, 5 * MM);
    b.add_via(gnd, at, ps, None, FixedState::Unfixed).unwrap();
    // A 0.2 mm track whose edge is 0.09 mm from the pad: pad clearance met, but the
    // drill is 0.215 mm from the track.
    let y = 5 * MM + 225 * UM + 90 * UM + 100 * UM;
    let probe = Shape::track(Point::new(4 * MM, y), Point::new(6 * MM, y), 200 * UM);
    assert!(b.has_conflict(&probe, LayerId(0), Some(sig), ProbeKind::Track), "the router may not place it");
    b.add_track(sig, LayerId(0), Point::new(4 * MM, y), Point::new(6 * MM, y), 200 * UM, FixedState::Unfixed).unwrap();
    let r = check(&b);
    assert_eq!(r.count(ViolationKind::Clearance), 0, "{:#?}", r.violations);
    assert_eq!(r.count(ViolationKind::HoleClearance), 1, "{:#?}", r.violations);
    assert!(!b.hole_clear(at, 200 * UM, LayerSet::all(4), Some(gnd)));
    // Without a hole clearance rule there is nothing to keep.
    b.rules.limits.min_hole_clearance = 0;
    assert!(check(&b).is_clean());
}

#[test]
fn a_neck_region_relaxes_pairs_where_either_item_touches_it() {
    use crate::board::NeckRegion;
    let rules = Rules::new(NetClass::new("DEFAULT", LayerRule::new(200 * UM, 250 * UM)));
    let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(30 * MM, 30 * MM)));
    let mut b = Board::new("neck", Stackup::kicad_signal(4), rules, outline);
    b.neck_regions.push(NeckRegion {
        name: "fanout".into(),
        outline: Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(10 * MM, 10 * MM))),
        width: None,
        clearance: Some(90 * UM),
        layers: None,
    });
    let (a, c) = (b.add_net("A", None).unwrap(), b.add_net("C", None).unwrap());
    let (l, f) = (LayerId(1), FixedState::Unfixed);
    // A wide track reaching into the region, and a track beside it entirely outside:
    // KiCad relaxes the pair (one item intersects the area), whole items.
    b.add_track(a, l, Point::new(8 * MM, 15 * MM), Point::new(8 * MM, 9 * MM), MM, f).unwrap();
    let x = 8 * MM + MM / 2 + 150 * UM + 100 * UM;
    b.add_track(c, l, Point::new(x, 25 * MM), Point::new(x, 14 * MM), 200 * UM, f).unwrap();
    assert_eq!(check(&b).count(ViolationKind::Clearance), 0);
    // Router probes stay stricter (both anchors in the region), so routed copper passes.
    let probe = Shape::track(Point::new(x, 13 * MM), Point::new(x, 12 * MM), 200 * UM);
    assert!(b.has_conflict(&probe, l, Some(c), ProbeKind::Track));
    // Neither item touching it: the class clearance.
    let far = Shape::track(Point::new(20 * MM, 20 * MM), Point::new(20 * MM, 25 * MM), MM);
    let near = Shape::track(Point::new(21 * MM, 20 * MM), Point::new(21 * MM, 25 * MM), 200 * UM);
    assert_eq!(b.drc_clearance(l, Some(a), Some(c), &far, &near), 250 * UM);
}

#[test]
fn neck_regions_relax_only_their_own_rule() {
    use crate::board::NeckRegion;
    let rules = Rules::new(NetClass::new("DEFAULT", LayerRule::new(400 * UM, 150 * UM)));
    let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(30 * MM, 30 * MM)));
    let mut b = Board::new("neck", Stackup::kicad_signal(4), rules, outline);
    let square = |x: Coord| Polygon::from_rect(&Rect::new(Point::new(x, 0), Point::new(x + 10 * MM, 10 * MM)));
    let outer = LayerSet::single(LayerId(0)).union(LayerSet::single(LayerId(3)));
    // Width only, outer layers (a sense-track rule); clearance only (a fanout rule).
    b.neck_regions.push(NeckRegion {
        name: "w".into(),
        outline: square(0),
        width: Some(200 * UM),
        clearance: None,
        layers: Some(outer),
    });
    b.neck_regions.push(NeckRegion {
        name: "c".into(),
        outline: square(15 * MM),
        width: None,
        clearance: Some(90 * UM),
        layers: None,
    });
    let (w, c) = (Point::new(5 * MM, 5 * MM), Point::new(20 * MM, 5 * MM));
    assert_eq!(b.neck_width(LayerId(0), w, w), Some(200 * UM));
    assert_eq!(b.neck_width(LayerId(1), w, w), None, "layer-scoped");
    assert_eq!(b.neck_clearance(LayerId(0), w, w), None, "a width rule relaxes no clearance");
    assert_eq!(b.neck_width(LayerId(0), c, c), None, "a clearance rule narrows nothing");
    assert_eq!(b.neck_clearance(LayerId(1), c, c), Some(90 * UM));
    // A declared minimum width wins over the neck-down.
    let net = b.add_net("P", None).unwrap();
    assert_eq!(b.neck_width_for(net, LayerId(0), w, w), Some(200 * UM));
    let class = b.net(net).class;
    b.rules.class_mut(class).min_trace_width = Some(400 * UM);
    assert_eq!(b.neck_width_for(net, LayerId(0), w, w), Some(400 * UM));
}

#[test]
fn hole_to_hole_counts_own_net_vias_but_not_stacked_microvias() {
    let rules = Rules::new(NetClass::new("DEFAULT", LayerRule::new(100 * UM, 100 * UM)));
    let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(20 * MM, 20 * MM)));
    let mut b = Board::new("holes", Stackup::kicad_signal(4), rules, outline);
    b.rules.limits.min_hole_to_hole = 250 * UM;
    let gnd = b.add_net("GND", None).unwrap();
    let ps = b.add_padstack(Padstack::through(
        "Via[0-3]_600:300_um",
        LayerSet::all(4),
        Shape::circle(Point::ORIGIN, 300 * UM),
        300 * UM,
    ));
    let at = Point::new(5 * MM, 5 * MM);
    b.add_via(gnd, at, ps, None, FixedState::Unfixed).unwrap();
    assert!(check(&b).is_clean());
    // A second GND via on the same spot: same net, so no clearance issue, but a
    // co-located hole.
    b.add_via(gnd, at, ps, None, FixedState::Unfixed).unwrap();
    assert_eq!(check(&b).count(ViolationKind::HoleToHole), 1);
    // Walls 0.2 mm apart (< 0.25 mm), one more.
    b.add_via(gnd, Point::new(5 * MM + 500 * UM, 5 * MM), ps, None, FixedState::Unfixed).unwrap();
    assert_eq!(check(&b).count(ViolationKind::HoleToHole), 3, "{:#?}", check(&b).violations);
    assert!(!b.hole_conflicts(Point::new(5 * MM + 300 * UM, 5 * MM), 300 * UM, LayerSet::all(4), None).is_empty());
    // Stacked microvias L1-L2 over L2-L3 drill different dielectrics: fine.
    let micro = b.add_padstack(Padstack::through(
        "Via[0-1]_250:100_um",
        LayerSet::all(4),
        Shape::circle(Point::ORIGIN, 125 * UM),
        100 * UM,
    ));
    let m = Point::new(12 * MM, 12 * MM);
    b.add_via(gnd, m, micro, Some((LayerId(0), LayerId(1))), FixedState::Unfixed).unwrap();
    b.add_via(gnd, m, micro, Some((LayerId(1), LayerId(2))), FixedState::Unfixed).unwrap();
    assert_eq!(check(&b).count(ViolationKind::HoleToHole), 3);
}

#[test]
fn a_rise_time_limits_microstrip_runs_to_the_near_end_saturation_length() {
    let rules = Rules::new(NetClass::new("DEFAULT", LayerRule::new(100 * UM, 100 * UM)));
    let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(40 * MM, 20 * MM)));
    let mut b = Board::new("xt", Stackup::kicad_signal(4), rules, outline);
    let (a, c) = (b.add_net("A", None).unwrap(), b.add_net("C", None).unwrap());
    let run = |b: &mut Board, l: LayerId, y: Coord, gap: Coord| {
        b.add_track(a, l, Point::new(5 * MM, y), Point::new(35 * MM, y), 100 * UM, FixedState::Unfixed).unwrap();
        b.add_track(
            c,
            l,
            Point::new(5 * MM, y + gap + 100 * UM),
            Point::new(35 * MM, y + gap + 100 * UM),
            100 * UM,
            FixedState::Unfixed,
        )
        .unwrap();
    };
    // 30 mm side by side at one width, on F.Cu and on In1.Cu.
    run(&mut b, LayerId(0), 5 * MM, 100 * UM);
    run(&mut b, LayerId(1), 10 * MM, 100 * UM);
    let count = |b: &Board| parallel_runs(b).len();
    // No rise time, no sidecar rule: nothing.
    assert_eq!(count(&b), 0);
    let d = b.rules.default_class();
    b.rules.class_mut(d).rise_time_ps = Some(100.0);
    let (len, gap) = parallel_rule(&b, a, LayerId(0)).unwrap();
    let v = b.stackup().layer(LayerId(0)).ps_per_mm();
    assert!((len as f64 / 1e6 - 100.0 / v / 2.0).abs() < 1e-3, "{len}");
    assert_eq!(gap, 200 * UM);
    assert!(parallel_rule(&b, a, LayerId(1)).is_none(), "stripline: no derived limit");
    // The microstrip pair runs 30 mm, past t_r·v/2 (under 10 mm): one warning.
    let w = parallel_runs(&b);
    assert_eq!(w.len(), 1, "{w:#?}");
    assert_eq!(w[0].layer, Some(LayerId(0)));
    // A slow 2 ns edge saturates past the 30 mm run: nothing.
    b.rules.class_mut(d).rise_time_ps = Some(2_000.0);
    assert_eq!(count(&b), 0);
}

#[test]
fn vias_in_soldered_pads_must_be_filled_and_capped() {
    use crate::board::{PadMask, ViaFinish};
    let mut b = board();
    let gnd = b.add_net("GND", None).unwrap();
    let smd = b.add_padstack(Padstack::smd("EP", LayerId(0), Shape::rect(Rect::from_center(Point::ORIGIN, MM, MM))));
    let fp = b.add_footprint(Footprint {
        name: "EP".into(),
        pins: vec![FootprintPin { name: "1".into(), padstack: smd, offset: Point::ORIGIN, rotation_mdeg: 0 }],
        courtyard: None,
    });
    let at = Point::new(10 * MM, 10 * MM);
    b.place_component("U1", fp, Placement::front(at, 0)).unwrap();
    let pad = b.pad_by_pin("U1", "1").unwrap();
    b.connect_pad(pad, gnd).unwrap();
    let pasted = PadMask { top: true, bottom: false, margin: None, paste_top: true, paste_bottom: false };
    b.set_pad_mask(pad, Some(pasted));
    let all = b.stackup().all();
    let ps = b.add_padstack(Padstack::through("V", all, Shape::circle(Point::ORIGIN, 150 * UM), 150 * UM));
    let v = b.add_via(gnd, at + Point::new(300 * UM, 0), ps, None, FixedState::Unfixed).unwrap();
    assert_eq!(open_vias_in_pads(&b).len(), 1);
    // Filled and capped (the via's own finish, or the board's): fine.
    b.set_via_finish(v, ViaFinish { filled: Some(true), capped: Some(true), ..ViaFinish::default() });
    assert!(open_vias_in_pads(&b).is_empty());
    b.set_via_finish(v, ViaFinish::default());
    b.rules.limits.vias_filled = true;
    b.rules.limits.vias_capped = true;
    assert!(open_vias_in_pads(&b).is_empty());
    b.rules.limits.vias_capped = false;
    assert_eq!(open_vias_in_pads(&b).len(), 1, "filled but not capped");
    // A pad with no paste (a sensing electrode, a covered ring) loses no solder.
    b.set_pad_mask(pad, Some(PadMask { paste_top: false, ..pasted }));
    assert!(open_vias_in_pads(&b).is_empty());
}

#[test]
fn bare_vias_need_a_mask_web_to_soldered_pads() {
    use crate::board::{PadMask, ViaFinish};
    let mut b = board();
    let gnd = b.add_net("GND", None).unwrap();
    let smd = b.add_padstack(Padstack::smd("P", LayerId(0), Shape::rect(Rect::from_center(Point::ORIGIN, MM, MM))));
    let fp = b.add_footprint(Footprint {
        name: "P".into(),
        pins: vec![FootprintPin { name: "1".into(), padstack: smd, offset: Point::ORIGIN, rotation_mdeg: 0 }],
        courtyard: None,
    });
    let at = Point::new(10 * MM, 10 * MM);
    b.place_component("U1", fp, Placement::front(at, 0)).unwrap();
    let pad = b.pad_by_pin("U1", "1").unwrap();
    b.connect_pad(pad, gnd).unwrap();
    let pasted = PadMask { top: true, bottom: false, margin: None, paste_top: true, paste_bottom: false };
    b.set_pad_mask(pad, Some(pasted));
    let all = b.stackup().all();
    let ps = b.add_padstack(Padstack::through("V", all, Shape::circle(Point::ORIGIN, 200 * UM), 200 * UM));
    // A dog-bone via 50 µm from its own pad's edge.
    let v = b.add_via(gnd, at + Point::new(1250 * UM, 0), ps, None, FixedState::Unfixed).unwrap();
    let mask = |b: &Board| solder_mask(b).iter().filter(|w| matches!(w.a, ItemRef::Via(_))).count();
    assert_eq!(mask(&b), 0, "tented by default");
    b.rules.limits.vias_open_top = true;
    assert_eq!(mask(&b), 1);
    // Tented on its own, or sealed (filled and capped), or the pad not soldered: fine.
    b.set_via_finish(v, ViaFinish { tented_top: Some(true), ..ViaFinish::default() });
    assert_eq!(mask(&b), 0);
    b.set_via_finish(v, ViaFinish { filled: Some(true), capped: Some(true), ..ViaFinish::default() });
    assert_eq!(mask(&b), 0);
    b.set_via_finish(v, ViaFinish::default());
    b.set_pad_mask(pad, Some(PadMask { paste_top: false, ..pasted }));
    assert_eq!(mask(&b), 0);
    // Another net's via always needs the web.
    let sig = b.add_net("SIG", None).unwrap();
    b.add_via(sig, at - Point::new(1250 * UM, 0), ps, None, FixedState::Unfixed).unwrap();
    assert_eq!(mask(&b), 1);
}

#[test]
fn decoupling_capacitors_do_not_share_plane_vias() {
    use crate::board::Zone;
    let mut b = Board::new(
        "decap",
        Stackup::kicad_signal(4),
        Rules::new(NetClass::new("DEFAULT", LayerRule::new(200 * UM, 100 * UM))),
        Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(20 * MM, 20 * MM))),
    );
    let gnd = b.add_net("GND", None).unwrap();
    b.add_zone(Zone {
        name: None,
        net: gnd,
        layer: LayerId(1),
        outline: Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(20 * MM, 20 * MM))),
        priority: 0,
        holes: Vec::new(),
        thermal: None,
        hatched: false,
        clearance: None,
        min_thickness: None,
        remove_islands: None,
    })
    .unwrap();
    let smd = b.add_padstack(Padstack::smd(
        "P",
        LayerId(0),
        Shape::rect(Rect::from_center(Point::ORIGIN, 250 * UM, 250 * UM)),
    ));
    let fp = b.add_footprint(Footprint {
        name: "C_0402".into(),
        pins: vec![
            FootprintPin { name: "1".into(), padstack: smd, offset: Point::new(-500 * UM, 0), rotation_mdeg: 0 },
            FootprintPin { name: "2".into(), padstack: smd, offset: Point::new(500 * UM, 0), rotation_mdeg: 0 },
        ],
        courtyard: None,
    });
    let all = b.stackup().all();
    let ps = b.add_padstack(Padstack::through("V", all, Shape::circle(Point::ORIGIN, 200 * UM), 200 * UM));
    // C1 and C2 side by side; their GND pads both run to one via between them.
    for (r, x) in [("C1", 5 * MM), ("C2", 7 * MM)] {
        b.place_component(r, fp, Placement::front(Point::new(x, 10 * MM), 0)).unwrap();
    }
    let (c1, c2) = (b.pad_by_pin("C1", "2").unwrap(), b.pad_by_pin("C2", "1").unwrap());
    b.connect_pad(c1, gnd).unwrap();
    b.connect_pad(c2, gnd).unwrap();
    let mid = Point::new(6 * MM, 11 * MM);
    b.add_via(gnd, mid, ps, None, FixedState::Unfixed).unwrap();
    let t =
        |b: &mut Board, from: Point| b.add_track(gnd, LayerId(0), from, mid, 200 * UM, FixedState::Unfixed).unwrap();
    t(&mut b, Point::new(5_500 * UM, 10 * MM));
    assert!(shared_decoupling_vias(&b).is_empty(), "one capacitor per via");
    let second = t(&mut b, Point::new(6_500 * UM, 10 * MM));
    let w = shared_decoupling_vias(&b);
    assert_eq!(w.len(), 1, "{w:#?}");
    assert!(w[0].message.contains("C1-2") && w[0].message.contains("C2-1"), "{}", w[0].message);
    // Each on its own via: fine again.
    b.remove_track(second);
    b.add_via(gnd, Point::new(7 * MM, 11 * MM), ps, None, FixedState::Unfixed).unwrap();
    b.add_track(
        gnd,
        LayerId(0),
        Point::new(6_500 * UM, 10 * MM),
        Point::new(7 * MM, 11 * MM),
        200 * UM,
        FixedState::Unfixed,
    )
    .unwrap();
    assert!(shared_decoupling_vias(&b).is_empty());
}

#[test]
fn plane_antipads_are_drill_plus_0_4_mm() {
    let mut st = Stackup::kicad_signal(4);
    st.layer_mut(LayerId(1)).kind = crate::layer::LayerKind::Plane;
    st.layer_mut(LayerId(1)).plane_net = Some("GND".into());
    let mut b = Board::new(
        "ap",
        st,
        Rules::new(NetClass::new("DEFAULT", LayerRule::new(100 * UM, 100 * UM))),
        Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(20 * MM, 20 * MM))),
    );
    b.add_net("GND", None).unwrap();
    let sig = b.add_net("SIG", None).unwrap();
    let all = b.stackup().all();
    // 0.4 mm pad, 0.2 mm drill, 0.1 mm clearance: a 0.6 mm hole, exactly enough.
    let ps = b.add_padstack(Padstack::through("V", all, Shape::circle(Point::ORIGIN, 200 * UM), 200 * UM));
    let v = b.add_via(sig, Point::new(10 * MM, 10 * MM), ps, None, FixedState::Unfixed).unwrap();
    assert!(antipad_sizes(&b).is_empty());
    // Its pad on the plane removed (non-functional): the hole is drill + 0.2 mm.
    b.remove_via_pad(v, LayerId(1));
    let w = antipad_sizes(&b);
    assert_eq!(w.len(), 1, "{w:#?}");
    assert!((w[0].actual - 100_000.0).abs() < 1.0, "{}", w[0].actual);
    assert!(w[0].message.contains("0.400 mm for a 0.200 mm drill"), "{}", w[0].message);
}

#[test]
fn long_pairs_along_the_weave_are_reported() {
    let mut b = board();
    let (p, n) = (b.add_net("USB_P", None).unwrap(), b.add_net("USB_N", None).unwrap());
    b.add_diff_pair("USB", p, n, None).unwrap();
    let w = 100 * UM;
    let t =
        |b: &mut Board, net, a: Point, c: Point| b.add_track(net, LayerId(0), a, c, w, FixedState::Unfixed).unwrap();
    // P: 6 mm + 6 mm collinear (one 12 mm run), then a 45° step; N alongside, 12 mm.
    t(&mut b, p, Point::new(2 * MM, 5 * MM), Point::new(8 * MM, 5 * MM));
    t(&mut b, p, Point::new(8 * MM, 5 * MM), Point::new(14 * MM, 5 * MM));
    t(&mut b, p, Point::new(14 * MM, 5 * MM), Point::new(17 * MM, 8 * MM));
    t(&mut b, n, Point::new(2 * MM, 5_200 * UM), Point::new(14 * MM, 5_200 * UM));
    assert_eq!(longest_weave_run(&b, p).unwrap().0, 12 * MM);
    assert!(weave_runs(&b).is_empty(), "no limit set");
    let d = b.rules.default_class();
    b.rules.class_mut(d).max_weave_run = Some(10 * MM);
    let r = weave_runs(&b);
    assert_eq!(r.len(), 1, "{r:#?}");
    assert!(r[0].message.contains("pair USB runs 12.0 mm"), "{}", r[0].message);
    b.rules.class_mut(d).max_weave_run = Some(15 * MM);
    assert!(weave_runs(&b).is_empty());
    b.rules.class_mut(d).max_weave_run = Some(10 * MM);
    b.rules.limits.weave_rotated = true;
    assert!(weave_runs(&b).is_empty(), "the panel is rotated");
}

#[test]
fn flex_bends_take_no_holes_square_crossings_and_hatched_pours() {
    use crate::board::{BendArea, Zone};
    let mut b = board();
    let net = b.add_net("SIG", None).unwrap();
    // A band across the board at y 8–12 mm, folding along x.
    let band = Polygon::from_rect(&Rect::new(Point::new(0, 8 * MM), Point::new(20 * MM, 12 * MM)));
    b.bend_areas.push(BendArea { name: "hinge".into(), outline: band, axis_mdeg: 0 });
    let w = 100 * UM;
    // Straight across: fine. Slanted at 45°: reported.
    b.add_track(net, LayerId(0), Point::new(5 * MM, 2 * MM), Point::new(5 * MM, 18 * MM), w, FixedState::Unfixed)
        .unwrap();
    assert!(flex_bends(&b).is_empty(), "{:#?}", flex_bends(&b));
    b.add_track(net, LayerId(0), Point::new(10 * MM, 7 * MM), Point::new(16 * MM, 13 * MM), w, FixedState::Unfixed)
        .unwrap();
    let all = b.stackup().all();
    let ps = b.add_padstack(Padstack::through("V", all, Shape::circle(Point::ORIGIN, 200 * UM), 200 * UM));
    // A via 0.3 mm outside the band is still too close; one 2 mm away is not.
    b.add_via(net, Point::new(2 * MM, 7_700 * UM), ps, None, FixedState::Unfixed).unwrap();
    b.add_via(net, Point::new(2 * MM, 6 * MM), ps, None, FixedState::Unfixed).unwrap();
    let gnd = b.add_net("GND", None).unwrap();
    let pour = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(20 * MM, 20 * MM)));
    b.add_zone(Zone {
        name: None,
        net: gnd,
        layer: LayerId(1),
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
    let w = flex_bends(&b);
    let msgs: Vec<&str> = w.iter().map(|v| v.message.as_str()).collect();
    assert_eq!(w.len(), 3, "{msgs:#?}");
    assert!(msgs[0].contains("1 plated hole(s)"), "{}", msgs[0]);
    assert!(msgs[1].contains("1 track(s)"), "{}", msgs[1]);
    assert!(msgs[2].contains("solid pour"), "{}", msgs[2]);
}

#[test]
fn mixed_signal_nets_stay_in_their_section() {
    use crate::board::Partition;
    let mut b = board();
    let analog = b.rules.add_class(NetClass::new("ANALOG", LayerRule::new(100 * UM, 100 * UM)));
    let ain = b.add_net("AIN", Some(analog)).unwrap();
    let clk = b.add_net("CLK", None).unwrap();
    let gnd = b.add_net("GND", None).unwrap();
    // The left half is the analog section.
    let left = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(10 * MM, 20 * MM)));
    b.partitions.push(Partition { name: "ANALOG".into(), outline: left, classes: vec![analog] });
    let t = |b: &mut Board, net, a: Point, c: Point| {
        b.add_track(net, LayerId(0), a, c, 100 * UM, FixedState::Unfixed).unwrap();
    };
    t(&mut b, ain, Point::new(2 * MM, 5 * MM), Point::new(8 * MM, 5 * MM));
    t(&mut b, clk, Point::new(12 * MM, 5 * MM), Point::new(18 * MM, 5 * MM));
    // Ground goes anywhere.
    t(&mut b, gnd, Point::new(2 * MM, 15 * MM), Point::new(18 * MM, 15 * MM));
    assert!(partitions(&b).is_empty(), "{:#?}", partitions(&b));
    // The analog input wanders into the digital half; the clock into the analog one.
    t(&mut b, ain, Point::new(8 * MM, 5 * MM), Point::new(14 * MM, 7 * MM));
    t(&mut b, clk, Point::new(12 * MM, 9 * MM), Point::new(6 * MM, 9 * MM));
    let w = partitions(&b);
    let msgs: Vec<&str> = w.iter().map(|v| v.message.as_str()).collect();
    assert_eq!(w.len(), 2, "{msgs:#?}");
    assert!(msgs.iter().any(|m| m.starts_with("partition: AIN (ANALOG) runs 6.3 mm outside ANALOG")), "{msgs:#?}");
    assert!(msgs.iter().any(|m| m.starts_with("partition: CLK (DEFAULT) runs 6.0 mm inside ANALOG")), "{msgs:#?}");
}

#[test]
fn loss_budget_gives_a_length_ceiling() {
    let mut b = board();
    let net = b.add_net("S", None).unwrap();
    assert_eq!(loss_length_ceiling(&b, net), None);
    let d = b.rules.default_class();
    let c = b.rules.class_mut(d);
    c.loss_budget_db = Some(2.0);
    c.loss_frequency_ghz = Some(5.0);
    c.loss_fixed_db = Some(1.0);
    let st = b.stackup();
    let per_mm = st
        .routable()
        .iter()
        .map(|l| crate::loss::db_per_mm(st, l, 100 * UM, crate::loss::DEFAULT_Z0, 5.0))
        .fold(f64::INFINITY, f64::min);
    let max = loss_length_ceiling(&b, net).unwrap() as f64 / 1e6;
    assert!((max * per_mm - 1.0).abs() < 1e-3, "{max} mm at {per_mm} dB/mm");
}

#[test]
fn skew_is_matched_on_each_layer() {
    let mut b = board();
    let (p, n) = (b.add_net("D_P", None).unwrap(), b.add_net("D_N", None).unwrap());
    b.add_diff_pair("D", p, n, None).unwrap();
    let (top, bot) = (b.stackup().all().iter().next().unwrap(), b.stackup().all().iter().last().unwrap());
    let seg = |y, len| (Point::new(2 * MM, y), Point::new(2 * MM + len, y));
    b.add_track(p, top, seg(5 * MM, 10 * MM).0, seg(5 * MM, 10 * MM).1, 100 * UM, FixedState::Unfixed).unwrap();
    b.add_track(n, top, seg(6 * MM, 10 * MM).0, seg(6 * MM, 10 * MM).1, 100 * UM, FixedState::Unfixed).unwrap();
    assert!(layer_skews(&b).is_empty());
    // 2 mm longer on top, made up on the bottom: equal in total, unbalanced per layer.
    b.add_track(p, top, seg(8 * MM, 2 * MM).0, seg(8 * MM, 2 * MM).1, 100 * UM, FixedState::Unfixed).unwrap();
    b.add_track(n, bot, seg(10 * MM, 2 * MM).0, seg(10 * MM, 2 * MM).1, 100 * UM, FixedState::Unfixed).unwrap();
    let w = layer_skews(&b);
    assert_eq!(w.len(), 1);
    assert!(w[0].message.starts_with("layer skew: D legs differ by"), "{}", w[0].message);
}

#[test]
fn pair_legs_take_the_same_number_of_vias() {
    let mut b = board();
    let (p, n) = (b.add_net("D_P", None).unwrap(), b.add_net("D_N", None).unwrap());
    b.add_diff_pair("D", p, n, None).unwrap();
    let all = b.stackup().all();
    let ps = b.add_padstack(Padstack::through("V", all, Shape::circle(Point::ORIGIN, 200 * UM), 200 * UM));
    b.add_via(p, Point::new(5 * MM, 5 * MM), ps, None, FixedState::Unfixed).unwrap();
    b.add_via(n, Point::new(5 * MM, 6 * MM), ps, None, FixedState::Unfixed).unwrap();
    assert!(pair_via_counts(&b).is_empty());
    b.add_via(p, Point::new(10 * MM, 5 * MM), ps, None, FixedState::Unfixed).unwrap();
    let w = pair_via_counts(&b);
    assert_eq!(w.len(), 1);
    assert_eq!(w[0].message, "pair via count: D has 2 via(s) on D_P and 1 on D_N");
    // A multi-drop pair (three pads on a leg) is routed single-ended: not compared.
    let smd = b.add_padstack(Padstack::smd("P", LayerId(0), Shape::circle(Point::ORIGIN, 300 * UM)));
    let fp = b.add_footprint(Footprint {
        name: "TP".into(),
        pins: vec![FootprintPin { name: "1".into(), padstack: smd, offset: Point::ORIGIN, rotation_mdeg: 0 }],
        courtyard: None,
    });
    for k in 0..3 {
        let name = format!("TP{k}");
        b.place_component(&name, fp, Placement::front(Point::new((12 + 2 * k) * MM, 12 * MM), 0)).unwrap();
        let pad = b.pad_by_pin(&name, "1").unwrap();
        b.connect_pad(pad, p).unwrap();
    }
    assert!(pair_via_counts(&b).is_empty());
}

#[test]
fn fab_edge_clearance_warns_and_binds_only_when_required() {
    let mut rules = Rules::new(NetClass::new("DEFAULT", LayerRule::new(100 * UM, 100 * UM)));
    rules.edge_clearance = 250 * UM;
    let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(20 * MM, 20 * MM)));
    let mut b = Board::new("edge", Stackup::kicad_signal(4), rules, outline);
    let a = b.add_net("A", None).unwrap();
    // Edges 300 µm from the outline: inside the design's 250 µm, short of 15 mil on
    // In1, past 10 mil on F.Cu.
    let x = 350 * UM;
    b.add_track(a, LayerId(1), Point::new(x, 2 * MM), Point::new(x, 8 * MM), 100 * UM, FixedState::Unfixed).unwrap();
    b.add_track(a, LayerId(0), Point::new(x, 2 * MM), Point::new(x, 8 * MM), 100 * UM, FixedState::Unfixed).unwrap();
    let r = check(&b);
    assert!(r.is_clean());
    let w: Vec<_> = r.warnings.iter().filter(|w| w.kind == ViolationKind::FabEdgeClearance).collect();
    assert_eq!(w.len(), 1);
    assert_eq!(w[0].layer, Some(LayerId(1)));
    // A fab requirement binds: a violation, no warning.
    b.rules.limits.min_inner_edge_clearance = crate::rules::FAB_INNER_EDGE_CLEARANCE;
    assert_eq!(b.edge_clearance(LayerId(1)), crate::rules::FAB_INNER_EDGE_CLEARANCE);
    assert_eq!(b.edge_clearance(LayerId(0)), 250 * UM);
    let r = check(&b);
    assert_eq!(r.count(ViolationKind::EdgeClearance), 1);
    assert_eq!(r.warnings.iter().filter(|w| w.kind == ViolationKind::FabEdgeClearance).count(), 0);
}

#[test]
fn copper_weight_sets_track_and_space() {
    // 1 oz inner: 4 mil wide, 4.25 mil apart. 1 oz finished outer starts at ½ oz.
    assert_eq!(copper_weight_limits(35 * UM, false), Some((101_600, 107_950)));
    assert_eq!(copper_weight_limits(35 * UM, true), Some((101_600, 88_900)));
    assert_eq!(copper_weight_limits(70 * UM, false), Some((152_400, 158_750)));
    assert_eq!(copper_weight_limits(12 * UM, false), None);
    let rules = Rules::new(NetClass::new("DEFAULT", LayerRule::new(90 * UM, 90 * UM)));
    let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(20 * MM, 20 * MM)));
    let mut st = Stackup::kicad_signal(4);
    st.layer_mut(LayerId(1)).copper_thickness = Some(35 * UM);
    let mut b = Board::new("cw", st, rules, outline);
    let (a, c) = (b.add_net("A", None).unwrap(), b.add_net("C", None).unwrap());
    let l = LayerId(1);
    // 90 µm wide (under 4 mil) and 90 µm apart (under 4.25 mil): one width warning
    // per track and one space warning for the pair.
    b.add_track(a, l, Point::new(2 * MM, 5 * MM), Point::new(8 * MM, 5 * MM), 90 * UM, FixedState::Unfixed).unwrap();
    b.add_track(
        c,
        l,
        Point::new(2 * MM, 5 * MM + 180 * UM),
        Point::new(8 * MM, 5 * MM + 180 * UM),
        90 * UM,
        FixedState::Unfixed,
    )
    .unwrap();
    assert!(check(&b).is_clean());
    let w = copper_weights(&b);
    assert_eq!(w.iter().filter(|v| v.b.is_none()).count(), 2);
    assert_eq!(w.iter().filter(|v| v.b.is_some()).count(), 1);
    // The same copper on F.Cu, whose thickness is not given, is not checked.
    b.add_track(a, LayerId(0), Point::new(2 * MM, 9 * MM), Point::new(8 * MM, 9 * MM), 90 * UM, FixedState::Unfixed)
        .unwrap();
    assert_eq!(copper_weights(&b).len(), 3);
}

#[test]
fn lamination_cycles_follow_hole_depths() {
    let rules = Rules::new(NetClass::new("DEFAULT", LayerRule::new(100 * UM, 100 * UM)));
    let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(40 * MM, 40 * MM)));
    let mut b = Board::new("lam", Stackup::kicad_signal(10), rules, outline);
    let gnd = b.add_net("GND", None).unwrap();
    let ps = b.add_padstack(Padstack::through(
        "Via_400:200_um",
        LayerSet::all(10),
        Shape::circle(Point::ORIGIN, 200 * UM),
        200 * UM,
    ));
    let count = |b: &Board| check(b).warnings.iter().filter(|w| w.kind == ViolationKind::SequentialLaminations).count();
    let mut x = 2 * MM;
    let mut via = |b: &mut Board, span: Option<(u8, u8)>| {
        x += 2 * MM;
        b.add_via(gnd, Point::new(x, 5 * MM), ps, span.map(|(a, c)| (LayerId(a), LayerId(c))), FixedState::Unfixed)
            .unwrap();
    };
    via(&mut b, None);
    assert_eq!(lamination_cycles(&b).0, 1);
    // 1-N-1: microvias L1-L2 and L9-L10 at depth 0, a buried core via L2-L9 at 1.
    via(&mut b, Some((0, 1)));
    via(&mut b, Some((8, 9)));
    via(&mut b, Some((1, 8)));
    assert_eq!(lamination_cycles(&b).0, 2);
    // 2-N-2: the L2-L3 microvia is drilled in the depth-1 composite; the core at 2.
    via(&mut b, Some((1, 2)));
    via(&mut b, Some((2, 7)));
    assert_eq!(lamination_cycles(&b).0, 3);
    assert_eq!(count(&b), 0);
    // 4-N-4: four presses after the first, one over the default three.
    via(&mut b, Some((3, 6)));
    via(&mut b, Some((4, 5)));
    assert_eq!(lamination_cycles(&b).0, 5);
    assert_eq!(count(&b), 1);
    b.rules.limits.max_sequential_laminations = 4;
    assert_eq!(count(&b), 0);
}

#[test]
fn drill_to_copper_by_cores_and_laminations() {
    assert_eq!(core_count(2), 1);
    assert_eq!(core_count(4), 1);
    assert_eq!(core_count(6), 2);
    assert_eq!(core_count(10), 4);
    assert_eq!(drill_to_copper(1, false), 127_000);
    assert_eq!(drill_to_copper(3, false), 139_700);
    assert_eq!(drill_to_copper(4, false), 177_800);
    assert_eq!(drill_to_copper(4, true), 203_200);
    let rules = Rules::new(NetClass::new("DEFAULT", LayerRule::new(100 * UM, 100 * UM)));
    let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(20 * MM, 20 * MM)));
    let mut b = Board::new("d2c", Stackup::kicad_signal(4), rules, outline);
    let (gnd, sig) = (b.add_net("GND", None).unwrap(), b.add_net("SIG", None).unwrap());
    // A 0.3 mm hole with a 50 µm ring: another net's track at the 100 µm clearance
    // on In1 sits 150 µm from the wall, past the 127 µm a 4-layer (1 core) board needs.
    let ps = b.add_padstack(Padstack::through(
        "Via[0-3]_400:300_um",
        LayerSet::all(4),
        Shape::circle(Point::ORIGIN, 200 * UM),
        300 * UM,
    ));
    let at = Point::new(5 * MM, 5 * MM);
    b.add_via(gnd, at, ps, None, FixedState::Unfixed).unwrap();
    let y = 5 * MM + 350 * UM;
    b.add_track(sig, LayerId(1), Point::new(3 * MM, y), Point::new(7 * MM, y), 100 * UM, FixedState::Unfixed).unwrap();
    let count = |b: &Board| check(b).warnings.iter().filter(|w| w.kind == ViolationKind::DrillToCopper).count();
    assert!(check(&b).is_clean());
    assert_eq!(count(&b), 0);
    // The same track on F.Cu is not checked (outer layers are drilled after imaging).
    b.add_track(sig, LayerId(0), Point::new(3 * MM, y), Point::new(7 * MM, y), 100 * UM, FixedState::Unfixed).unwrap();
    // A fab that holds only 8 mil flags the inner one.
    b.rules.limits.min_drill_to_copper = 203_200;
    assert_eq!(count(&b), 1);
    let w = check(&b).warnings.into_iter().find(|w| w.kind == ViolationKind::DrillToCopper).unwrap();
    assert_eq!(w.layer, Some(LayerId(1)));
    assert!((w.actual - 150_000.0).abs() < 1_000.0, "{}", w.actual);
}

#[test]
fn edge_keepout_width_and_via_checks() {
    let mut b = board();
    let a = b.add_net("A", None).unwrap();
    let l = LayerId(0);
    // 100 µm from the left edge (needs 200 µm): edge violation.
    b.add_track(a, l, Point::new(150 * UM, 2 * MM), Point::new(150 * UM, 6 * MM), 100 * UM, FixedState::Unfixed)
        .unwrap();
    // Entirely outside.
    b.add_track(a, l, Point::new(-5 * MM, 2 * MM), Point::new(-3 * MM, 2 * MM), 100 * UM, FixedState::Unfixed).unwrap();
    // Too narrow.
    b.add_track(a, l, Point::new(5 * MM, 15 * MM), Point::new(8 * MM, 15 * MM), 80 * UM, FixedState::Unfixed).unwrap();
    b.add_keepout(Keepout {
        name: Some("MH1".into()),
        shape: Shape::circle(Point::new(15 * MM, 15 * MM), MM),
        layers: LayerSet::all(2),
        kind: crate::board::KeepoutKind::All,
        holes: Vec::new(),
        net: None,
    })
    .unwrap();
    b.add_track(
        a,
        LayerId(1),
        Point::new(12 * MM, 15 * MM),
        Point::new(18 * MM, 15 * MM),
        100 * UM,
        FixedState::Unfixed,
    )
    .unwrap();
    let tiny_via =
        b.add_padstack(Padstack::through("tiny", LayerSet::all(2), Shape::circle(Point::ORIGIN, 100 * UM), 100 * UM));
    b.add_via(a, Point::new(5 * MM, 10 * MM), tiny_via, None, FixedState::Unfixed).unwrap();
    let r = check(&b);
    assert_eq!(r.count(ViolationKind::EdgeClearance), 2, "{:#?}", r.violations);
    assert_eq!(r.count(ViolationKind::TrackWidth), 1);
    assert_eq!(r.count(ViolationKind::Keepout), 1);
    assert_eq!(r.count(ViolationKind::ViaSize), 1);
    assert!(r.violations.iter().any(|v| v.message.contains("outside the board")));
}

#[test]
fn exposed_pads_need_thermal_vias_for_their_power() {
    let mut b = board();
    let slug = b.add_padstack(Padstack::smd("slug", LayerId(0), Shape::rect(Rect::from_center(Point::ORIGIN, MM, MM))));
    let lead = b.add_padstack(Padstack::smd(
        "lead",
        LayerId(0),
        Shape::rect(Rect::from_center(Point::ORIGIN, 125 * UM, 300 * UM)),
    ));
    let mut pins = vec![FootprintPin { name: "EP".into(), padstack: slug, offset: Point::ORIGIN, rotation_mdeg: 0 }];
    for (k, x) in [-1, 0, 1].into_iter().enumerate() {
        for (side, y) in [("N", 1_700 * UM), ("S", -1_700 * UM)] {
            pins.push(FootprintPin {
                name: format!("{side}{k}"),
                padstack: lead,
                offset: Point::new(x * 650 * UM, y),
                rotation_mdeg: 0,
            });
        }
    }
    let fp = b.add_footprint(Footprint { name: "QFN".into(), pins, courtyard: None });
    let at = Point::new(10 * MM, 10 * MM);
    let u = b.place_component("U1", fp, Placement::front(at, 0)).unwrap();
    let gnd = b.add_net("GND", None).unwrap();
    b.connect_pad(b.pad_by_pin("U1", "EP").unwrap(), gnd).unwrap();
    let thermal = |b: &Board| thermal_vias(b);
    let w = thermal(&b);
    assert_eq!(w.len(), 1, "{w:#?}");
    assert!(w[0].message.contains("no via under its exposed pad EP"), "{}", w[0].message);
    // One 0.3 mm via (0.12 W with 25 µm plating) is enough when no power is given, not
    // for 1 W: that takes a 3×3 array.
    let all = b.stackup().all();
    let ps = b.add_padstack(Padstack::through("V", all, Shape::circle(Point::ORIGIN, 250 * UM), 300 * UM));
    b.add_via(gnd, at, ps, None, FixedState::Unfixed).unwrap();
    assert!(thermal(&b).is_empty());
    b.set_component_power(u, Some(1.0));
    let w = thermal(&b);
    assert_eq!(w.len(), 1, "{w:#?}");
    assert!(w[0].message.contains("about 9 needed"), "{}", w[0].message);
    for (x, y) in [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)] {
        b.add_via(gnd, Point::new(at.x + x * 600 * UM, at.y + y * 600 * UM), ps, None, FixedState::Unfixed).unwrap();
    }
    assert!(thermal(&b).is_empty(), "{:#?}", thermal(&b));
    assert!((thermal_via_watts(254_000, 35_000) - 0.15).abs() < 1e-9);
}

#[test]
fn thermal_spokes_must_carry_the_class_current() {
    use crate::board::{PadThermal, ThermalRelief, Zone, ZoneConnection};
    let mut b = board();
    let all = b.stackup().all();
    let pin = b.add_padstack(Padstack::through("TH", all, Shape::circle(Point::ORIGIN, 800 * UM), 1_000 * UM));
    let fp = b.add_footprint(Footprint {
        name: "TERM".into(),
        pins: vec![FootprintPin { name: "1".into(), padstack: pin, offset: Point::ORIGIN, rotation_mdeg: 0 }],
        courtyard: None,
    });
    b.place_component("J1", fp, Placement::front(Point::new(10 * MM, 10 * MM), 0)).unwrap();
    let pwr = b.add_net("VIN", None).unwrap();
    let pad = b.pad_by_pin("J1", "1").unwrap();
    b.connect_pad(pad, pwr).unwrap();
    let relief = ThermalRelief { connection: ZoneConnection::Thermal, spoke_width: 250 * UM, gap: 500 * UM };
    b.add_zone(Zone {
        name: None,
        net: pwr,
        layer: LayerId(0),
        outline: Polygon::from_rect(&Rect::new(Point::new(5 * MM, 5 * MM), Point::new(15 * MM, 15 * MM))),
        priority: 0,
        holes: Vec::new(),
        thermal: Some(relief),
        hatched: false,
        clearance: None,
        min_thickness: None,
        remove_islands: None,
    })
    .unwrap();
    let reliefs = |b: &Board| thermal_reliefs(b);
    // No current: no requirement.
    assert!(reliefs(&b).is_empty());
    let d = b.rules.default_class();
    b.rules.class_mut(d).current_a = Some(5.0);
    let need = b.rules.class(d).current_width(b.stackup(), LayerId(0), &b.rules.limits);
    assert!(need > 4 * 250 * UM, "{need}");
    let w = reliefs(&b);
    assert_eq!(w.len(), 1, "{w:#?}");
    assert!(w[0].message.contains("J1-1 (VIN)"), "{}", w[0].message);
    // The pad's own wider spokes, or a solid connection, carry it.
    b.set_pad_thermal(pad, PadThermal { connection: None, spoke_width: Some(need / 4 + 1_000) });
    assert!(reliefs(&b).is_empty());
    b.set_pad_thermal(pad, PadThermal { connection: Some(ZoneConnection::Solid), spoke_width: None });
    assert!(reliefs(&b).is_empty());
}

/// A thermal pad whose spokes other copper blocks on three sides reaches its pour
/// through one spoke: starved. With the way clear (or a joined track) it is fine.
#[test]
fn thermal_spokes_blocked_by_other_copper_starve_a_pad() {
    use crate::board::{ThermalRelief, Zone, ZoneConnection};
    let build = |sides: &[(i64, i64)], joined: bool| {
        let mut b = board();
        let smd = b.add_padstack(Padstack::smd(
            "P",
            LayerId(0),
            Shape::rect(Rect::from_center(Point::ORIGIN, 700 * UM, 700 * UM)),
        ));
        let fp = b.add_footprint(Footprint {
            name: "C".into(),
            pins: vec![FootprintPin { name: "1".into(), padstack: smd, offset: Point::ORIGIN, rotation_mdeg: 0 }],
            courtyard: None,
        });
        let c = Point::new(10 * MM, 10 * MM);
        b.place_component("C1", fp, Placement::front(c, 0)).unwrap();
        let gnd = b.add_net("GND", None).unwrap();
        let sig = b.add_net("S", None).unwrap();
        let pad = b.pad_by_pin("C1", "1").unwrap();
        b.connect_pad(pad, gnd).unwrap();
        let relief = ThermalRelief { connection: ZoneConnection::Thermal, spoke_width: 300 * UM, gap: 300 * UM };
        b.add_zone(Zone {
            name: None,
            net: gnd,
            layer: LayerId(0),
            outline: Polygon::from_rect(&Rect::new(Point::new(5 * MM, 5 * MM), Point::new(15 * MM, 15 * MM))),
            priority: 0,
            holes: Vec::new(),
            thermal: Some(relief),
            hatched: false,
            clearance: None,
            min_thickness: None,
            remove_islands: None,
        })
        .unwrap();
        // Another net's tracks 0.8 mm off the pad's centre, across the given sides.
        for &(dx, dy) in sides {
            let mid = c + Point::new(dx * 800 * UM, dy * 800 * UM);
            let along = Point::new(dy * 2 * MM, dx * 2 * MM);
            b.add_track(sig, LayerId(0), mid - along, mid + along, 150 * UM, FixedState::Unfixed).unwrap();
        }
        if joined {
            b.add_track(gnd, LayerId(0), c, c + Point::new(0, 3 * MM), 200 * UM, FixedState::Unfixed).unwrap();
        }
        starved_thermals(&b)
    };
    let w = build(&[(1, 0), (-1, 0), (0, 1)], false);
    assert_eq!(w.len(), 1, "{w:#?}");
    assert!(w[0].message.contains("C1-1 (GND)") && w[0].message.contains("through 1 "), "{}", w[0].message);
    assert!(build(&[], false).is_empty(), "four spokes reach the pour");
    assert!(build(&[(1, 0), (-1, 0)], false).is_empty(), "two spokes are enough");
    assert!(build(&[(1, 0), (-1, 0), (0, 1)], true).is_empty(), "a joined track counts as a spoke");
}

/// A 0.7 mm GND pad in a GND pour (0.3 mm relief and spokes, 0.2 mm minimum width): the
/// board, the pad, the GND net and a signal net.
fn thermal_board(zone_clearance: Option<Coord>) -> (Board, crate::ids::PadId, crate::ids::NetId, crate::ids::NetId) {
    use crate::board::{ThermalRelief, Zone, ZoneConnection};
    let mut b = board();
    let smd = b.add_padstack(Padstack::smd(
        "P",
        LayerId(0),
        Shape::rect(Rect::from_center(Point::ORIGIN, 350 * UM, 350 * UM)),
    ));
    let fp = b.add_footprint(Footprint {
        name: "C".into(),
        pins: vec![FootprintPin { name: "1".into(), padstack: smd, offset: Point::ORIGIN, rotation_mdeg: 0 }],
        courtyard: None,
    });
    b.place_component("C1", fp, Placement::front(Point::new(10 * MM, 10 * MM), 0)).unwrap();
    let gnd = b.add_net("GND", None).unwrap();
    let sig = b.add_net("S", None).unwrap();
    let pad = b.pad_by_pin("C1", "1").unwrap();
    b.connect_pad(pad, gnd).unwrap();
    let relief = ThermalRelief { connection: ZoneConnection::Thermal, spoke_width: 300 * UM, gap: 300 * UM };
    b.add_zone(Zone {
        name: None,
        net: gnd,
        layer: LayerId(0),
        outline: Polygon::from_rect(&Rect::new(Point::new(5 * MM, 5 * MM), Point::new(15 * MM, 15 * MM))),
        priority: 0,
        holes: Vec::new(),
        thermal: Some(relief),
        hatched: false,
        clearance: zone_clearance,
        min_thickness: Some(200 * UM),
        remove_islands: None,
    })
    .unwrap();
    (b, pad, gnd, sig)
}

/// Inside `memo::with_memo` thermal pads follow every change of the board as if judged
/// afresh: tracks of other nets that take spokes, added and removed, and the pad's own.
#[test]
fn remembered_thermal_pads_follow_the_board() {
    let (mut b, _, gnd, sig) = thermal_board(None);
    let c = Point::new(10 * MM, 10 * MM);
    let judge = |b: &Board| {
        let pads: Vec<_> = thermal_pads(b).into_iter().map(|t| (t.pad, t.resolved, t.tracks)).collect();
        (pads, starved_thermals(b), SpokeGuard::new(b))
    };
    let mut seen = Vec::new();
    let mut step = |b: &Board| {
        let fresh = std::thread::scope(|s| s.spawn(|| judge(b)).join().unwrap());
        assert_eq!(judge(b), fresh);
        assert_eq!(judge(b), fresh, "remembered");
        seen.push(fresh.0[0].1.iter().filter(|&&r| r).count() + fresh.0[0].2);
    };
    crate::memo::with_memo(|| {
        step(&b);
        let mut walls = Vec::new();
        for (dx, dy) in [(1, 0), (-1, 0), (0, 1)] {
            let mid = c + Point::new(dx * 800 * UM, dy * 800 * UM);
            let along = Point::new(dy * 2 * MM, dx * 2 * MM);
            walls.push(b.add_track(sig, LayerId(0), mid - along, mid + along, 150 * UM, FixedState::Unfixed).unwrap());
            step(&b);
        }
        b.add_track(gnd, LayerId(0), c, c - Point::new(0, 2 * MM), 200 * UM, FixedState::Unfixed).unwrap();
        step(&b);
        for w in walls {
            b.remove_track(w);
            step(&b);
        }
    });
    assert_eq!(seen, [4, 3, 2, 1, 2, 3, 4, 5]);
}

/// Remembered thermal pads also follow tracks on the other layers of a through pad: KiCad
/// counts one that runs from the pad to over the pour.
#[test]
fn remembered_thermal_pads_follow_the_pads_other_layers() {
    let (mut b, _, gnd, _) = thermal_board(None);
    let all: LayerSet = (0..b.stackup().len()).map(|l| LayerId(l as u8)).collect();
    let th = b.add_padstack(Padstack::through("T", all, Shape::circle(Point::ORIGIN, 400 * UM), 400 * UM));
    let fp = b.add_footprint(Footprint {
        name: "T".into(),
        pins: vec![FootprintPin { name: "1".into(), padstack: th, offset: Point::ORIGIN, rotation_mdeg: 0 }],
        courtyard: None,
    });
    let c = Point::new(7 * MM, 7 * MM);
    b.place_component("T1", fp, Placement::front(c, 0)).unwrap();
    let pin = b.pad_by_pin("T1", "1").unwrap();
    b.connect_pad(pin, gnd).unwrap();
    let joined = |b: &Board| thermal_pads(b).iter().find(|t| t.pad == pin).map(|t| t.tracks);
    let below = LayerId((b.stackup().len() - 1) as u8);
    crate::memo::with_memo(|| {
        assert_eq!(joined(&b), Some(0));
        let t = b.add_track(gnd, below, c, c + Point::new(2 * MM, 0), 200 * UM, FixedState::Unfixed).unwrap();
        assert_eq!(joined(&b), Some(1));
        b.remove_track(t);
        assert_eq!(joined(&b), Some(0));
    });
}

/// KiCad counts a via in the pad's centre on a kept spoke, and a track from the pad to
/// the pour, as spokes; a track ending inside the relief gap reaches no pour.
#[test]
fn thermal_spokes_count_vias_and_tracks_as_kicad_does() {
    let c = Point::new(10 * MM, 10 * MM);
    let blocked = |b: &mut Board, sig| {
        for (dx, dy) in [(1, 0), (-1, 0), (0, 1)] {
            let mid = c + Point::new(dx * 800 * UM, dy * 800 * UM);
            let along = Point::new(dy * 2 * MM, dx * 2 * MM);
            b.add_track(sig, LayerId(0), mid - along, mid + along, 150 * UM, FixedState::Unfixed).unwrap();
        }
    };
    let (mut b, _, gnd, sig) = thermal_board(None);
    blocked(&mut b, sig);
    assert_eq!(starved_thermals(&b).len(), 1, "one spoke left");
    // A track that stops inside the relief gap does not reach the pour.
    b.add_track(gnd, LayerId(0), c, c + Point::new(500 * UM, 0), 200 * UM, FixedState::Unfixed).unwrap();
    assert_eq!(starved_thermals(&b).len(), 1, "a track ending in the gap is no spoke");
    // A via in the pad's centre sits on the kept spoke: KiCad counts it.
    let (mut b, _, gnd, sig) = thermal_board(None);
    blocked(&mut b, sig);
    let vs = b.add_padstack(Padstack::through("V", LayerSet::all(2), Shape::circle(Point::ORIGIN, 200 * UM), 200 * UM));
    b.add_via(gnd, c, vs, None, FixedState::Unfixed).unwrap();
    assert!(starved_thermals(&b).is_empty(), "{:#?}", starved_thermals(&b));
}

/// A spoke whose end lands where the pour is narrower than the zone's minimum width (a
/// channel between the relief and another net's void) is not built, and a zone of
/// another net that fills first takes the spoke's end too.
#[test]
fn thermal_spokes_need_room_for_the_minimum_width_and_lose_to_higher_priority_zones() {
    use crate::board::Zone;
    let c = Point::new(10 * MM, 10 * MM);
    // Three sides blocked; the fourth (+y) has a track across it whose void leaves a
    // 0.15 mm channel past the relief (the zone's minimum width is 0.2 mm).
    let (mut b, _, _, sig) = thermal_board(None);
    for (dx, dy) in [(1, 0), (-1, 0), (0, -1)] {
        let mid = c + Point::new(dx * 800 * UM, dy * 800 * UM);
        let along = Point::new(dy * 2 * MM, dx * 2 * MM);
        b.add_track(sig, LayerId(0), mid - along, mid + along, 150 * UM, FixedState::Unfixed).unwrap();
    }
    assert_eq!(thermal_pads(&b)[0].fill_spokes(), 1);
    let far = 350 + 300 + 150 + 100 + 75; // relief edge + channel + void (clearance 100) + half width
    let y = c.y + far as Coord * UM;
    b.add_track(
        sig,
        LayerId(0),
        Point::new(c.x - 2 * MM, y),
        Point::new(c.x + 2 * MM, y),
        150 * UM,
        FixedState::Unfixed,
    )
    .unwrap();
    let tp = thermal_pads(&b);
    assert_eq!(tp[0].fill_spokes(), 0, "{tp:#?}");
    // Higher-priority zone of another net over the +y side.
    let (mut b, _, _, sig) = thermal_board(None);
    for (dx, dy) in [(1, 0), (-1, 0), (0, -1)] {
        let mid = c + Point::new(dx * 800 * UM, dy * 800 * UM);
        let along = Point::new(dy * 2 * MM, dx * 2 * MM);
        b.add_track(sig, LayerId(0), mid - along, mid + along, 150 * UM, FixedState::Unfixed).unwrap();
    }
    let vsys = b.add_net("VSYS", None).unwrap();
    let mut z = b.zone(b.zones().next().unwrap().0).clone();
    z.net = vsys;
    z.priority = 10;
    z.thermal = None;
    z.outline = Polygon::from_rect(&Rect::new(Point::new(8 * MM, c.y + 600 * UM), Point::new(12 * MM, 13 * MM)));
    b.add_zone(z.clone()).unwrap();
    // Copper of its net in it (an unconnected zone is an island the refill removes).
    let feed = |b: &mut Board, net| {
        b.add_track(
            net,
            LayerId(0),
            c + Point::new(-MM, 2 * MM),
            c + Point::new(MM, 2 * MM),
            300 * UM,
            FixedState::Unfixed,
        )
        .unwrap();
    };
    feed(&mut b, vsys);
    assert_eq!(thermal_pads(&b).iter().find(|t| t.net != vsys).unwrap().fill_spokes(), 0);
    // The same zone at a lower priority than the pour does not cut it.
    let (mut b2, _, _, sig) = thermal_board(None);
    for (dx, dy) in [(1, 0), (-1, 0), (0, -1)] {
        let mid = c + Point::new(dx * 800 * UM, dy * 800 * UM);
        let along = Point::new(dy * 2 * MM, dx * 2 * MM);
        b2.add_track(sig, LayerId(0), mid - along, mid + along, 150 * UM, FixedState::Unfixed).unwrap();
    }
    let vsys = b2.add_net("VSYS", None).unwrap();
    let mut z: Zone = z;
    z.net = vsys;
    z.priority = 0;
    b2.add_zone(z).unwrap();
    feed(&mut b2, vsys);
    assert_eq!(thermal_pads(&b2).iter().find(|t| t.net != vsys).unwrap().fill_spokes(), 1);
}

/// Another net's tracks 0.8 mm off `c` across the given sides (`thermal_board`'s pad).
fn block_sides(b: &mut Board, sig: crate::ids::NetId, c: Point, sides: &[(i64, i64)]) {
    for &(dx, dy) in sides {
        let mid = c + Point::new(dx * 800 * UM, dy * 800 * UM);
        let along = Point::new(dy * 2 * MM, dx * 2 * MM);
        b.add_track(sig, LayerId(0), mid - along, mid + along, 150 * UM, FixedState::Unfixed).unwrap();
    }
}

/// A second 0.35 mm GND pad (part `C2`) at `at` on `thermal_board`'s board.
fn second_pad(b: &mut Board, gnd: crate::ids::NetId, at: Point) -> crate::ids::PadId {
    let smd = b.add_padstack(Padstack::smd(
        "P2",
        LayerId(0),
        Shape::rect(Rect::from_center(Point::ORIGIN, 350 * UM, 350 * UM)),
    ));
    let fp = b.add_footprint(Footprint {
        name: "C2".into(),
        pins: vec![FootprintPin { name: "1".into(), padstack: smd, offset: Point::ORIGIN, rotation_mdeg: 0 }],
        courtyard: None,
    });
    b.place_component("C2", fp, Placement::front(at, 0)).unwrap();
    let pad = b.pad_by_pin("C2", "1").unwrap();
    b.connect_pad(pad, gnd).unwrap();
    pad
}

/// KiCad's spoke is a square-ended strip from the pad's centre: a via of the net off the
/// centre counts only on the strip of a kept spoke, not behind the centre.
#[test]
fn a_via_counts_as_a_spoke_only_on_a_kept_spoke() {
    let c = Point::new(10 * MM, 10 * MM);
    let vs = |b: &mut Board| {
        b.add_padstack(Padstack::through("V", LayerSet::all(2), Shape::circle(Point::ORIGIN, 150 * UM), 150 * UM))
    };
    // Three sides blocked: the spoke towards -y is the one kept.
    let (mut b, _, gnd, sig) = thermal_board(None);
    block_sides(&mut b, sig, c, &[(1, 0), (-1, 0), (0, 1)]);
    let v = vs(&mut b);
    b.add_via(gnd, c + Point::new(0, 100 * UM), v, None, FixedState::Unfixed).unwrap();
    assert_eq!(starved_thermals(&b).len(), 1, "a via behind the centre is off the kept spoke");
    let (mut b, _, gnd, sig) = thermal_board(None);
    block_sides(&mut b, sig, c, &[(1, 0), (-1, 0), (0, 1)]);
    let v = vs(&mut b);
    b.add_via(gnd, c - Point::new(0, 100 * UM), v, None, FixedState::Unfixed).unwrap();
    assert!(starved_thermals(&b).is_empty(), "a via on the kept spoke counts");
}

/// A pad of the pour's own net that the zone does not connect (zone connection "none")
/// is knocked out of the pour at the zone's clearance, so it can take a spoke's end; a
/// solidly connected one cannot.
#[test]
fn an_unconnected_pad_of_the_pours_net_voids_the_pour() {
    use crate::board::{PadThermal, ZoneConnection};
    let c = Point::new(10 * MM, 10 * MM);
    let build = |conn| {
        let (mut b, _, gnd, sig) = thermal_board(Some(250 * UM));
        block_sides(&mut b, sig, c, &[(1, 0), (-1, 0)]);
        let p2 = second_pad(&mut b, gnd, c + Point::new(0, MM));
        b.set_pad_thermal(p2, PadThermal { connection: Some(conn), spoke_width: None });
        starved_thermals(&b).len()
    };
    assert_eq!(build(ZoneConnection::Solid), 0, "the pour flows over a solid pad");
    assert_eq!(build(ZoneConnection::None), 1, "an unconnected pad's void takes the +y spoke");
}

/// Two pads' spokes hold each other only when each one's end lies on the other's strip:
/// coincident pads (stacked pins) or pads whose spokes stop at each other's centre do
/// not, and a spoke between two pads under another net's zone is cut by it.
#[test]
fn spokes_between_pads_hold_only_inside_each_other() {
    let c = Point::new(10 * MM, 10 * MM);
    // Coincident pads boxed in by another net on all sides: no spoke reaches the pour.
    let (mut b, _, gnd, sig) = thermal_board(None);
    block_sides(&mut b, sig, c, &[(1, 0), (-1, 0), (0, 1), (0, -1)]);
    second_pad(&mut b, gnd, c);
    let tp = thermal_pads(&b);
    assert!(tp.iter().all(|t| t.fill_spokes() == 0), "{tp:#?}");
    // Two pads 1.2 mm apart along x, boxed in, hold each other across the gap.
    let pair = |under: bool| {
        let (mut b, _, gnd, sig) = thermal_board(None);
        let d = Point::new(1200 * UM, 0);
        for y in [-800 * UM, 800 * UM] {
            b.add_track(
                sig,
                LayerId(0),
                c + Point::new(-2 * MM, y),
                c + Point::new(4 * MM, y),
                150 * UM,
                FixedState::Unfixed,
            )
            .unwrap();
        }
        for x in [-800 * UM, 2000 * UM] {
            b.add_track(
                sig,
                LayerId(0),
                c + Point::new(x, -2 * MM),
                c + Point::new(x, 2 * MM),
                150 * UM,
                FixedState::Unfixed,
            )
            .unwrap();
        }
        second_pad(&mut b, gnd, c + d);
        if under {
            let vsys = b.add_net("VSYS", None).unwrap();
            let mut z = b.zone(b.zones().next().unwrap().0).clone();
            z.net = vsys;
            z.priority = 10;
            z.thermal = None;
            z.outline = Polygon::from_rect(&Rect::new(Point::new(8 * MM, 8 * MM), Point::new(12 * MM, 12 * MM)));
            b.add_zone(z).unwrap();
        }
        thermal_pads(&b).iter().map(|t| t.fill_spokes()).sum::<usize>()
    };
    assert_eq!(pair(false), 2, "each pad's spoke towards the other");
    assert_eq!(pair(true), 0, "another net's zone over them cuts the spokes between");
}

/// KiCad tests spoke ends against higher-priority zones of other nets as they fill,
/// before their islands are removed: a zone with no copper of its net still takes them.
#[test]
fn higher_priority_islands_still_take_spokes() {
    let c = Point::new(10 * MM, 10 * MM);
    let (mut b, _, _, sig) = thermal_board(None);
    block_sides(&mut b, sig, c, &[(1, 0), (-1, 0), (0, -1)]);
    let vsys = b.add_net("VSYS", None).unwrap();
    let mut z = b.zone(b.zones().next().unwrap().0).clone();
    z.net = vsys;
    z.priority = 10;
    z.thermal = None;
    z.outline = Polygon::from_rect(&Rect::new(Point::new(8 * MM, c.y + 600 * UM), Point::new(12 * MM, 13 * MM)));
    b.add_zone(z).unwrap();
    let tp = thermal_pads(&b);
    assert_eq!(tp.iter().find(|t| t.net != vsys).unwrap().fill_spokes(), 0, "{tp:#?}");
}

/// A zone rule (`Rules::pour_clearances`) replaces the zone's own clearance as the void
/// around the items it matches (KiCad: custom rules override a zone's clearance); items
/// it does not match keep the larger of the zone's and the nets' clearance.
#[test]
fn zone_rules_replace_the_zone_clearance_in_pour_voids() {
    use crate::rules::PourClearance;
    let (mut b, _, gnd, sig) = thermal_board(Some(250 * UM));
    b.rules.limits.min_clearance = 50 * UM;
    let t = b
        .add_track(
            sig,
            LayerId(0),
            Point::new(6 * MM, 6 * MM),
            Point::new(8 * MM, 6 * MM),
            150 * UM,
            FixedState::Unfixed,
        )
        .unwrap();
    let area = b.copper_areas().into_iter().find(|a| a.net == gnd).unwrap();
    assert_eq!(b.plane_void(&area, ItemRef::Track(t)), 250 * UM);
    b.rules.pour_clearances.push(PourClearance {
        zone_nets: Some(vec![gnd]),
        components: None,
        layers: None,
        item_classes: None,
        item_conds: None,
        clearance: 90 * UM,
    });
    assert_eq!(b.plane_void(&area, ItemRef::Track(t)), 90 * UM);
}

#[test]
fn solder_mask_webs_and_bare_copper_are_warnings() {
    use crate::board::PadMask;
    let mut b = board();
    let ps = b.add_padstack(Padstack::smd(
        "p",
        LayerId(0),
        Shape::rect(Rect::from_center(Point::ORIGIN, 125 * UM, 400 * UM)),
    ));
    // Three pads at 0.4 mm pitch: 150 µm of copper gap between neighbours.
    let pins = (0..3)
        .map(|k| FootprintPin {
            name: format!("{}", k + 1),
            padstack: ps,
            offset: Point::new(k * 400 * UM, 0),
            rotation_mdeg: 0,
        })
        .collect();
    let fp = b.add_footprint(Footprint { name: "ROW".into(), pins, courtyard: None });
    b.place_component("U1", fp, Placement::front(Point::new(10 * MM, 10 * MM), 0)).unwrap();
    let nets: Vec<_> = (0..3).map(|k| b.add_net(format!("N{k}"), None).unwrap()).collect();
    for (k, &net) in nets.iter().enumerate() {
        let pad = b.pad_by_pin("U1", &format!("{}", k + 1)).unwrap();
        b.connect_pad(pad, net).unwrap();
    }
    let mask = |b: &Board| solder_mask(b);
    // No expansion: 150 µm of mask between openings, over the 4 mil minimum.
    assert!(mask(&b).is_empty(), "{:#?}", mask(&b));
    // 30 µm of expansion each side leaves 90 µm: two thin webs.
    b.rules.limits.mask_expansion = 30 * UM;
    let w = mask(&b);
    assert_eq!(w.len(), 2, "{w:#?}");
    assert!(w[0].message.contains("0.090 mm web"), "{}", w[0].message);
    // A pad that sets its own (negative) margin, or has no opening, frees its webs.
    let mid = b.pad_by_pin("U1", "2").unwrap();
    b.set_pad_mask(
        mid,
        Some(PadMask { top: true, bottom: false, margin: Some(-10 * UM), paste_top: false, paste_bottom: false }),
    );
    assert!(mask(&b).is_empty(), "{:#?}", mask(&b));
    b.set_pad_mask(
        mid,
        Some(PadMask { top: false, bottom: false, margin: None, paste_top: false, paste_bottom: false }),
    );
    assert!(mask(&b).is_empty());
    // A track of another net passing inside an opening is bare copper.
    b.rules.limits.mask_expansion = 60 * UM;
    b.set_pad_mask(mid, None);
    let x = 10 * MM - 125 * UM - 40 * UM - 25 * UM;
    let other = b.add_net("OTHER", None).unwrap();
    b.add_track(other, LayerId(0), Point::new(x, 12 * MM), Point::new(x, 11 * MM), 50 * UM, FixedState::Unfixed)
        .unwrap();
    assert!(!mask(&b).iter().any(|v| v.message.contains("bare")));
    b.add_track(other, LayerId(0), Point::new(x, 11 * MM), Point::new(x, 10 * MM), 50 * UM, FixedState::Unfixed)
        .unwrap();
    assert!(
        mask(&b).iter().any(|v| v.message.contains("OTHER copper lies bare in the opening of U1-1")),
        "{:#?}",
        mask(&b)
    );
}

#[test]
fn ground_planes_are_fenced_along_the_edge_at_a_twentieth_of_a_wavelength() {
    use crate::layer::Layer;
    let st = Stackup::new(vec![
        Layer::signal("F.Cu").with_thickness_below(200 * UM),
        Layer::plane("In1.Cu", Some("GND")).with_thickness_below(200 * UM),
        Layer::plane("In2.Cu", Some("GND")).with_thickness_below(200 * UM),
        Layer::signal("B.Cu"),
    ]);
    let rules = Rules::new(NetClass::new("DEFAULT", LayerRule::new(100 * UM, 100 * UM)));
    let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(40 * MM, 20 * MM)));
    let mut b = Board::new("fence", st, rules, outline);
    let gnd = b.add_net("GND", None).unwrap();
    let all = b.stackup().all();
    let ps = b.add_padstack(Padstack::through("V", all, Shape::circle(Point::ORIGIN, 250 * UM), 300 * UM));
    let fence = |b: &Board| via_fence(b);
    // No frequency of concern: nothing to space for.
    assert!(fence(&b).is_empty());
    b.add_via(gnd, Point::new(20 * MM, 10 * MM), ps, None, FixedState::Unfixed).unwrap();
    // 2 GHz: λ/20 is about 3.6 mm at Dk 4.2 (the board's default Dk is used here).
    b.rules.emc_frequency_ghz = Some(2.0);
    let spacing = crate::layer::C_MM_PER_PS * 500.0 / b.stackup().via_dk().sqrt() / 20.0;
    assert!(spacing > 3.0 && spacing < 4.5, "{spacing}");
    let w = fence(&b);
    assert_eq!(w.len(), 1, "{w:#?}");
    assert!(w[0].message.contains("120.0 mm of the board edge"), "{}", w[0].message);
    // Vias every 2.5 mm, 1 mm inside the edge, all round except one 10 mm gap on the top.
    let mut at = Vec::new();
    for k in 0..=16 {
        at.push(Point::new(k * 2_500 * UM, MM));
        if !(6..=9).contains(&k) {
            at.push(Point::new(k * 2_500 * UM, 19 * MM));
        }
    }
    for k in 1..8 {
        at.push(Point::new(MM, k * 2_500 * UM));
        at.push(Point::new(39 * MM, k * 2_500 * UM));
    }
    for p in at {
        let p = Point::new(p.x.clamp(MM, 39 * MM), p.y);
        b.add_via(gnd, p, ps, None, FixedState::Unfixed).unwrap();
    }
    let w = fence(&b);
    assert_eq!(w.len(), 1, "{w:#?}");
    assert!(w[0].location.y == 20 * MM && (w[0].location.x - 20 * MM).abs() < 2 * MM, "{:?}", w[0].location);
    assert!(w[0].message.contains("12.5 mm"), "{}", w[0].message);
}

#[test]
fn neckdown_relaxes_rules_inside_courtyard() {
    let mut b = board();
    b.rules.neckdown = Some(NeckDown { trace_width: 65 * UM, clearance: 65 * UM });
    b.rules.limits.min_trace_width = 60 * UM;
    b.rules.limits.min_clearance = 60 * UM;
    let ps = b.add_padstack(Padstack::smd("ball", LayerId(0), Shape::circle(Point::ORIGIN, 200 * UM)));
    let fp = b.add_footprint(Footprint {
        name: "BGA".into(),
        pins: vec![FootprintPin { name: "A1".into(), padstack: ps, offset: Point::ORIGIN, rotation_mdeg: 0 }],
        courtyard: Some(Polygon::from_rect(&Rect::from_center(Point::ORIGIN, 2 * MM, 2 * MM))),
    });
    let u1 = b.place_component("U1", fp, Placement::front(Point::new(10 * MM, 10 * MM), 0)).unwrap();
    let gnd = b.add_net("GND", None).unwrap();
    let sig = b.add_net("SIG", None).unwrap();
    b.connect_pad(b.pad_by_pin("U1", "A1").unwrap(), gnd).unwrap();
    // 70 µm wide track, 70 µm from the ball edge: violates DEFAULT, legal under neck-down.
    let y = 10 * MM + 200 * UM + 70 * UM + 35 * UM;
    b.add_track(sig, LayerId(0), Point::new(9 * MM, y), Point::new(11 * MM, y), 70 * UM, FixedState::Unfixed).unwrap();
    let r = check(&b);
    assert_eq!(r.count(ViolationKind::Clearance), 1);
    assert_eq!(r.count(ViolationKind::TrackWidth), 1);
    b.set_component_neckdown(u1, true);
    let r = check(&b);
    assert!(r.is_clean(), "{:#?}", r.violations);
    // A neck-down wider than a class's own width asks nothing more of it.
    b.rules.neckdown = Some(NeckDown { trace_width: 200 * UM, clearance: 65 * UM });
    b.rules.class_width_is_minimum = false;
    let r = check(&b);
    assert_eq!(r.count(ViolationKind::TrackWidth), 0, "{:#?}", r.violations);
}

#[test]
fn acute_junctions_are_warnings_right_and_obtuse_ones_are_not() {
    let mut b = board();
    let l = LayerId(0);
    let pt = |x: i64, y: i64| Point::new(x * MM, y * MM);
    let mut tr = |net: &str, a: Point, c: Point| {
        let n = b.net_by_name(net).unwrap_or_else(|| b.add_net(net, None).unwrap());
        b.add_track(n, l, a, c, 100 * UM, FixedState::Unfixed).unwrap();
    };
    // A: two tracks forking from one point at about 22°.
    tr("A", pt(1, 1), pt(6, 1));
    tr("A", pt(1, 1), pt(6, 3));
    // B: a right-angle T-join.
    tr("B", pt(1, 10), pt(9, 10));
    tr("B", pt(5, 10), pt(5, 15));
    // C: a 45° turn (135° inside).
    tr("C", pt(1, 16), pt(5, 16));
    tr("C", pt(5, 16), pt(8, 19));
    // D: a 45° T-join: acute on one side.
    tr("D", pt(10, 1), pt(18, 1));
    tr("D", pt(14, 1), pt(17, 4));
    let r = check(&b);
    assert!(r.is_clean(), "{:#?}", r.violations);
    let nets: Vec<String> = r
        .warnings
        .iter()
        .filter(|w| w.kind == ViolationKind::AcuteAngle)
        .map(|w| b.net(b.item_net(w.a).unwrap()).name.clone())
        .collect();
    assert_eq!(nets, ["A", "D"], "{:#?}", r.warnings);
    assert!((r.warnings[0].actual - 21.8).abs() < 0.1 && (r.warnings[1].actual - 45.0).abs() < 1e-6);
}

#[test]
fn long_parallel_runs_between_nets_are_warnings() {
    let mut b = board();
    let d = b.rules.default_class();
    b.rules.class_mut(d).max_parallel_length = Some(5 * MM);
    b.rules.class_mut(d).parallel_gap = Some(300 * UM);
    let l = LayerId(0);
    let pt = |x: i64, y: i64| Point::new(x * UM, y * UM);
    let mut tr = |net: &str, a: Point, c: Point| {
        let n = b.net_by_name(net).unwrap_or_else(|| b.add_net(net, None).unwrap());
        b.add_track(n, l, a, c, 100 * UM, FixedState::Unfixed).unwrap();
    };
    // A and B: 0.3 mm apart edge to edge for 8 mm (B in two pieces).
    tr("A", pt(1_000, 1_000), pt(11_000, 1_000));
    tr("B", pt(1_000, 1_400), pt(5_000, 1_400));
    tr("B", pt(5_000, 1_400), pt(9_000, 1_400));
    // C and D: 0.5 mm apart: not coupled enough to count.
    tr("C", pt(1_000, 5_000), pt(11_000, 5_000));
    tr("D", pt(1_000, 5_600), pt(11_000, 5_600));
    let r = check(&b);
    assert!(r.is_clean(), "{:#?}", r.violations);
    let runs: Vec<&Violation> = r.warnings.iter().filter(|w| w.kind == ViolationKind::ParallelRun).collect();
    assert_eq!(runs.len(), 1, "{runs:#?}");
    assert!((runs[0].actual / 1e6 - 8.0).abs() < 1e-6 && runs[0].required == 5 * MM);
    assert!(runs[0].message.contains("A runs 8.00 mm beside B"), "{}", runs[0].message);
    // A tighter gap leaves A and B uncounted.
    b.rules.class_mut(d).parallel_gap = Some(200 * UM);
    assert!(check(&b).warnings.iter().all(|w| w.kind != ViolationKind::ParallelRun));
}

#[test]
fn vias_of_a_current_class_must_carry_its_current_between_them() {
    let mut b = board();
    let d = b.rules.default_class();
    b.rules.class_mut(d).current_a = Some(3.0);
    // 0.3 mm drill, 25 µm plating: about 0.95 A each under IPC-2221's inner model.
    b.rules.limits.via_current_model = crate::current::ViaCurrentModel::Ipc2221Inner;
    let ps = b.add_padstack(crate::board::Padstack::through(
        "V",
        b.stackup().all(),
        Shape::circle(Point::ORIGIN, 300 * UM),
        300 * UM,
    ));
    let p = b.add_net("P", None).unwrap();
    let mut via = |x: i64, y: i64| {
        b.add_via(p, Point::new(x * UM, y * UM), ps, None, FixedState::Unfixed).unwrap();
    };
    via(3_000, 3_000); // alone: 0.95 A
    for (x, y) in [(12_000, 12_000), (12_800, 12_000), (12_000, 12_800), (12_800, 12_800)] {
        via(x, y); // four within 1 mm: 3.8 A
    }
    let r = check(&b);
    let w: Vec<&Violation> = r.warnings.iter().filter(|w| w.kind == ViolationKind::ViaCurrent).collect();
    assert_eq!(w.len(), 1, "{w:#?}");
    assert_eq!(w[0].location, Point::new(3 * MM, 3 * MM));
    assert!(w[0].message.contains("(4 needed"), "{}", w[0].message);
    // IPC-2152's chart (the default) rates each at about 1.68 A: two are needed.
    b.rules.limits.via_current_model = crate::current::ViaCurrentModel::Ipc2152;
    let r = check(&b);
    let w: Vec<&Violation> = r.warnings.iter().filter(|w| w.kind == ViolationKind::ViaCurrent).collect();
    assert_eq!(w.len(), 1, "{w:#?}");
    assert!(w[0].message.contains("(2 needed"), "{}", w[0].message);
    // Thinner plating under IPC-2221: the array of four falls short too.
    b.rules.limits.via_current_model = crate::current::ViaCurrentModel::Ipc2221Inner;
    b.rules.limits.via_plating = 15_000;
    assert_eq!(check(&b).warnings.iter().filter(|w| w.kind == ViolationKind::ViaCurrent).count(), 2);
}

#[test]
fn a_reference_change_between_plane_nets_asks_for_a_stitching_capacitor() {
    use crate::layer::Layer;
    let st = Stackup::new(vec![
        Layer::signal("F.Cu").with_thickness_below(200 * UM),
        Layer::plane("In1.Cu", Some("GND")).with_thickness_below(200 * UM),
        Layer::signal("In2.Cu").with_thickness_below(200 * UM),
        Layer::plane("In3.Cu", Some("VCC")).with_thickness_below(200 * UM),
        Layer::signal("B.Cu"),
    ]);
    let rules = Rules::new(NetClass::new("DEFAULT", LayerRule::new(100 * UM, 100 * UM)));
    let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(20 * MM, 20 * MM)));
    let mut b = Board::new("refs", st, rules, outline);
    b.add_net("GND", None).unwrap();
    b.add_net("VCC", None).unwrap();
    let a = b.add_net("A", None).unwrap();
    let all = b.stackup().all();
    let ps =
        b.add_padstack(crate::board::Padstack::through("V", all, Shape::circle(Point::ORIGIN, 300 * UM), 300 * UM));
    let hop = |b: &mut Board, y: i64, to: LayerId| {
        let (p, q, r) = (Point::new(2 * MM, y * MM), Point::new(5 * MM, y * MM), Point::new(8 * MM, y * MM));
        b.add_track(a, LayerId(0), p, q, 100 * UM, FixedState::Unfixed).unwrap();
        b.add_via(a, q, ps, None, FixedState::Unfixed).unwrap();
        b.add_track(a, to, q, r, 100 * UM, FixedState::Unfixed).unwrap();
    };
    hop(&mut b, 5, LayerId(2)); // F.Cu (GND) to In2.Cu (GND and VCC): GND carries on
    hop(&mut b, 12, LayerId(4)); // F.Cu (GND) to B.Cu (VCC): needs a capacitor
    let caps = |b: &Board| {
        check(b).warnings.into_iter().filter(|w| w.kind == ViolationKind::StitchingCapacitor).collect::<Vec<_>>()
    };
    // A plain net is not return-sensitive.
    assert!(caps(&b).is_empty());
    let d = b.rules.default_class();
    b.rules.class_mut(d).impedance = Some(50.0);
    let w = caps(&b);
    assert_eq!(w.len(), 1, "{w:#?}");
    assert_eq!(w[0].location, Point::new(5 * MM, 12 * MM));
    assert!(w[0].message.contains("GND and VCC"), "{}", w[0].message);
    // A capacitor from GND to VCC: too far (16 mm) does nothing, 3 mm away carries it.
    let smd = b.add_padstack(Padstack::smd(
        "C",
        LayerId(0),
        Shape::rect(Rect::from_center(Point::ORIGIN, 300 * UM, 300 * UM)),
    ));
    let fp = b.add_footprint(Footprint {
        name: "C0402".into(),
        pins: ["1", "2"]
            .iter()
            .enumerate()
            .map(|(i, n)| FootprintPin {
                name: (*n).into(),
                padstack: smd,
                offset: Point::new((i as i64 * 2 - 1) * 500 * UM, 0),
                rotation_mdeg: 0,
            })
            .collect(),
        courtyard: None,
    });
    let (gnd, vcc) = (b.net_by_name("GND").unwrap(), b.net_by_name("VCC").unwrap());
    let cap = |b: &mut Board, refdes: &str, at: Point| {
        b.place_component(refdes, fp, Placement::front(at, 0)).unwrap();
        b.connect_pad(b.pad_by_pin(refdes, "1").unwrap(), gnd).unwrap();
        b.connect_pad(b.pad_by_pin(refdes, "2").unwrap(), vcc).unwrap();
    };
    cap(&mut b, "C1", Point::new(17 * MM, MM));
    assert_eq!(caps(&b).len(), 1);
    cap(&mut b, "C2", Point::new(5 * MM, 15 * MM));
    assert!(caps(&b).is_empty());
}

#[test]
fn a_trace_over_a_split_plane_asks_for_a_bridging_capacitor() {
    use crate::board::Zone;
    use crate::layer::Layer;
    let st = Stackup::new(vec![
        Layer::signal("F.Cu").with_thickness_below(200 * UM),
        Layer::plane("In1.Cu", None).with_thickness_below(200 * UM),
        Layer::signal("B.Cu"),
    ]);
    let rules = Rules::new(NetClass::new("DEFAULT", LayerRule::new(100 * UM, 100 * UM)));
    let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(20 * MM, 20 * MM)));
    let mut b = Board::new("split", st, rules, outline);
    // A power plane split down the middle: 1.8 V on the left, 3.3 V on the right.
    let (v18, v33) = (b.add_net("V1V8", None).unwrap(), b.add_net("V3V3", None).unwrap());
    for (net, x0, x1) in [(v18, 0, 9_500), (v33, 10_500, 20_000)] {
        b.add_zone(Zone {
            name: None,
            net,
            layer: LayerId(1),
            outline: Polygon::from_rect(&Rect::new(Point::new(x0 * UM, 0), Point::new(x1 * UM, 20 * MM))),
            priority: 0,
            holes: vec![],
            thermal: None,
            hatched: false,
            clearance: None,
            min_thickness: None,
            remove_islands: None,
        })
        .unwrap();
    }
    let a = b.add_net("A", None).unwrap();
    b.add_track(
        a,
        LayerId(0),
        Point::new(2 * MM, 10 * MM),
        Point::new(18 * MM, 10 * MM),
        100 * UM,
        FixedState::Unfixed,
    )
    .unwrap();
    // A track staying over one side does not cross.
    b.add_track(a, LayerId(0), Point::new(2 * MM, 4 * MM), Point::new(8 * MM, 4 * MM), 100 * UM, FixedState::Unfixed)
        .unwrap();
    let crossings = |b: &Board| {
        check(b).warnings.into_iter().filter(|w| w.kind == ViolationKind::SplitCrossing).collect::<Vec<_>>()
    };
    // A plain net is not return-sensitive.
    assert!(crossings(&b).is_empty());
    let d = b.rules.default_class();
    b.rules.class_mut(d).impedance = Some(50.0);
    let w = crossings(&b);
    assert_eq!(w.len(), 1, "{w:#?}");
    assert!((w[0].location.x - 10 * MM).abs() <= 100 * UM, "{:?}", w[0].location);
    assert!(w[0].message.contains("from V1V8 to V3V3"), "{}", w[0].message);
    // A capacitor across the split beside the crossing bridges it.
    let smd = b.add_padstack(Padstack::smd(
        "C",
        LayerId(0),
        Shape::rect(Rect::from_center(Point::ORIGIN, 300 * UM, 300 * UM)),
    ));
    let fp = b.add_footprint(Footprint {
        name: "C0402".into(),
        pins: ["1", "2"]
            .iter()
            .enumerate()
            .map(|(i, n)| FootprintPin {
                name: (*n).into(),
                padstack: smd,
                offset: Point::new((i as i64 * 2 - 1) * 500 * UM, 0),
                rotation_mdeg: 0,
            })
            .collect(),
        courtyard: None,
    });
    b.place_component("C1", fp, Placement::front(Point::new(10 * MM, 12 * MM), 0)).unwrap();
    b.connect_pad(b.pad_by_pin("C1", "1").unwrap(), v18).unwrap();
    b.connect_pad(b.pad_by_pin("C1", "2").unwrap(), v33).unwrap();
    assert!(crossings(&b).is_empty());
}

#[test]
fn guard_traces_must_be_shorted_along_the_rise_length() {
    use crate::layer::Layer;
    let st = Stackup::new(vec![
        Layer::signal("F.Cu").with_thickness_below(200 * UM),
        Layer::plane("In1.Cu", Some("GND")).with_thickness_below(200 * UM),
        Layer::signal("B.Cu"),
    ]);
    let rules = Rules::new(NetClass::new("DEFAULT", LayerRule::new(100 * UM, 100 * UM)));
    let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(60 * MM, 20 * MM)));
    let mut b = Board::new("guard", st, rules, outline);
    let gnd = b.add_net("GND", None).unwrap();
    let sig = b.add_net("SIG", None).unwrap();
    let all = b.stackup().all();
    let ps =
        b.add_padstack(crate::board::Padstack::through("V", all, Shape::circle(Point::ORIGIN, 250 * UM), 300 * UM));
    let f = LayerId(0);
    // A 50 mm signal with a ground guard 0.2 mm beside it (centre to centre).
    let (y, g) = (5 * MM, 5 * MM + 200 * UM);
    b.add_track(sig, f, Point::new(5 * MM, y), Point::new(55 * MM, y), 100 * UM, FixedState::Unfixed).unwrap();
    b.add_track(gnd, f, Point::new(5 * MM, g), Point::new(55 * MM, g), 100 * UM, FixedState::Unfixed).unwrap();
    let guards = |b: &Board| guard_traces(b);
    // No rise time: nothing to guard against.
    assert!(guards(&b).is_empty());
    let d = b.rules.default_class();
    b.rules.class_mut(d).rise_time_ps = Some(200.0);
    let w = guards(&b);
    assert_eq!(w.len(), 1, "{w:#?}");
    assert!(w[0].message.contains("floating"), "{}", w[0].message);
    // Shorted at the ends only: the middle is 25 mm from a short. The rise length on
    // the layer is about 30 mm (200 ps over ~6.7 ps/mm), so shorts every 5 mm.
    b.add_via(gnd, Point::new(5 * MM, g + 400 * UM), ps, None, FixedState::Unfixed).unwrap();
    b.add_via(gnd, Point::new(55 * MM, g + 400 * UM), ps, None, FixedState::Unfixed).unwrap();
    let w = guards(&b);
    assert_eq!(w.len(), 1, "{w:#?}");
    assert!(w[0].message.contains("from its nearest short"), "{}", w[0].message);
    assert!((w[0].location.x - 30 * MM).abs() <= MM, "{:?}", w[0].location);
    for x in (10..55).step_by(5) {
        b.add_via(gnd, Point::new(x * MM, g + 400 * UM), ps, None, FixedState::Unfixed).unwrap();
    }
    assert!(guards(&b).is_empty(), "{:#?}", guards(&b));
    assert!(check(&b).warnings.iter().all(|x| x.kind != ViolationKind::GuardTrace));
}

#[test]
fn antipads_that_merge_in_a_plane_are_warnings() {
    use crate::layer::Layer;
    let st = Stackup::new(vec![
        Layer::signal("F.Cu").with_thickness_below(200 * UM),
        Layer::plane("In1.Cu", Some("GND")).with_thickness_below(200 * UM),
        Layer::signal("B.Cu"),
    ]);
    let rules = Rules::new(NetClass::new("DEFAULT", LayerRule::new(100 * UM, 200 * UM)));
    let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(20 * MM, 20 * MM)));
    let mut b = Board::new("cheese", st, rules, outline);
    let gnd = b.add_net("GND", None).unwrap();
    let a = b.add_net("A", None).unwrap();
    let c = b.add_net("C", None).unwrap();
    let all = b.stackup().all();
    let ps =
        b.add_padstack(crate::board::Padstack::through("V", all, Shape::circle(Point::ORIGIN, 250 * UM), 300 * UM));
    // Voids of 0.25 + 0.2 = 0.45 mm radius: 0.8 mm apart they merge, 1.2 mm apart a
    // 0.3 mm web is left, and ground vias get no void at all.
    b.add_via(a, Point::new(5 * MM, 5 * MM), ps, None, FixedState::Unfixed).unwrap();
    b.add_via(c, Point::new(5 * MM + 800 * UM, 5 * MM), ps, None, FixedState::Unfixed).unwrap();
    b.add_via(a, Point::new(5 * MM, 12 * MM), ps, None, FixedState::Unfixed).unwrap();
    b.add_via(c, Point::new(5 * MM + 1200 * UM, 12 * MM), ps, None, FixedState::Unfixed).unwrap();
    b.add_via(gnd, Point::new(12 * MM, 5 * MM), ps, None, FixedState::Unfixed).unwrap();
    b.add_via(gnd, Point::new(12 * MM + 800 * UM, 5 * MM), ps, None, FixedState::Unfixed).unwrap();
    let webs = |b: &Board| antipad_webs(b);
    let w = webs(&b);
    assert_eq!(w.len(), 1, "{w:#?}");
    assert_eq!(w[0].layer, Some(LayerId(1)));
    assert!(w[0].message.contains("merge"), "{}", w[0].message);
    assert!(check(&b).warnings.iter().any(|x| x.kind == ViolationKind::AntipadWeb));
    // A fab that etches no line under 0.35 mm finds the 0.3 mm web too thin as well.
    b.rules.limits.min_trace_width = 350 * UM;
    let w = webs(&b);
    assert_eq!(w.len(), 2, "{w:#?}");
    assert!(w.iter().any(|x| x.message.contains("0.300 mm web")), "{w:#?}");
}

#[test]
fn nets_over_their_loss_budget_are_warnings() {
    let mut b = board();
    let d = b.rules.default_class();
    // 6 dB at 4 GHz. A 100 µm, 50 Ω trace on FR4 (default Dk_eff, Df 0.02) loses about
    // 0.03 dB/mm there, so about 200 mm fit.
    b.rules.class_mut(d).loss_budget_db = Some(6.0);
    b.rules.class_mut(d).loss_frequency_ghz = Some(4.0);
    let per_mm = crate::loss::db_per_mm(b.stackup(), LayerId(0), 100 * UM, 50.0, 4.0);
    assert!((0.025..0.035).contains(&per_mm), "{per_mm}");
    let (short, long) = (b.add_net("SHORT", None).unwrap(), b.add_net("LONG", None).unwrap());
    b.add_track(
        short,
        LayerId(0),
        Point::new(2 * MM, 2 * MM),
        Point::new(18 * MM, 2 * MM),
        100 * UM,
        FixedState::Unfixed,
    )
    .unwrap();
    // 17 runs of 16 mm: 272 mm.
    for k in 0..17 {
        let y = 4 * MM + k * 500 * UM;
        let (x0, x1) = if k % 2 == 0 { (2 * MM, 18 * MM) } else { (18 * MM, 2 * MM) };
        b.add_track(long, LayerId(0), Point::new(x0, y), Point::new(x1, y), 100 * UM, FixedState::Unfixed).unwrap();
    }
    let w: Vec<Violation> = check(&b).warnings.into_iter().filter(|w| w.kind == ViolationKind::LossBudget).collect();
    assert_eq!(w.len(), 1, "{w:#?}");
    assert!(w[0].message.starts_with("loss budget: LONG loses"), "{}", w[0].message);
    assert!((w[0].actual - 272.0 * per_mm).abs() < 0.01, "{}", w[0].actual);
    // A lower-loss laminate (Df 0.002) brings it within budget.
    b.stackup_mut().layer_mut(LayerId(0)).dielectric_df = Some(0.002);
    b.stackup_mut().layer_mut(LayerId(1)).dielectric_df = Some(0.002);
    assert!(check(&b).warnings.iter().all(|w| w.kind != ViolationKind::LossBudget));
    // Connectors and vias count in: 5 dB of fixed loss leaves too little again.
    b.rules.class_mut(d).loss_fixed_db = Some(5.0);
    let all = b.stackup().all();
    let ps = b.add_padstack(Padstack::through("V", all, Shape::circle(Point::ORIGIN, 200 * UM), 200 * UM));
    b.add_via(long, Point::new(2 * MM, 4 * MM), ps, None, FixedState::Unfixed).unwrap();
    b.rules.class_mut(d).loss_per_via_db = Some(0.5);
    let w = loss_budgets(&b);
    assert_eq!(w.len(), 1, "{w:#?}");
    assert!(w[0].message.contains("5.50 dB of it fixed and in 1 vias"), "{}", w[0].message);
    // Rough foil raises the copper loss.
    let smooth = w[0].actual;
    b.stackup_mut().set_copper_roughness_um(Some(2.0));
    assert!(loss_budgets(&b)[0].actual > smooth);
}

#[test]
fn long_branches_off_a_fast_net_are_stub_warnings() {
    let stubs = |branch_mm: i64| {
        let mut b = board();
        let d = b.rules.default_class();
        b.rules.class_mut(d).rise_time_ps = Some(200.0);
        let a = b.add_net("A", None).unwrap();
        let l = LayerId(0);
        let mut track = |p: Point, q: Point| {
            b.add_track(a, l, p, q, 100 * UM, FixedState::Unfixed).unwrap();
        };
        // One straight track; the branch's end lands on its middle.
        track(Point::new(2 * MM, 10 * MM), Point::new(18 * MM, 10 * MM));
        track(Point::new(10 * MM, 10 * MM), Point::new(10 * MM, (10 + branch_mm) * MM));
        let w: Vec<Violation> =
            check(&b).warnings.into_iter().filter(|w| w.kind == ViolationKind::TopologyStub).collect();
        (w, b.stackup().layer(l).ps_per_mm())
    };
    // 8 mm: well over 40 ps (20 % of 200 ps).
    let (w, ps_mm) = stubs(8);
    assert_eq!(w.len(), 1, "{w:#?}");
    assert!((w[0].actual - 8.0 * ps_mm).abs() < 0.01, "{} vs {}", w[0].actual, 8.0 * ps_mm);
    assert!(w[0].message.starts_with("stub: A has a"), "{}", w[0].message);
    // 2 mm: within it.
    assert!(stubs(2).0.is_empty());
}

#[test]
fn broadside_runs_across_a_thin_dielectric_count_as_parallel() {
    let rules = Rules::new(NetClass::new("DEFAULT", LayerRule::new(100 * UM, 100 * UM)));
    let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(20 * MM, 20 * MM)));
    // F.Cu / In1.Cu 100 µm apart, In1.Cu / In2.Cu 1.4 mm, In2.Cu / B.Cu 100 µm.
    let mut b = Board::new("broadside", hdi4(), rules, outline);
    let d = b.rules.default_class();
    b.rules.class_mut(d).max_parallel_length = Some(5 * MM);
    b.rules.class_mut(d).parallel_gap = Some(300 * UM);
    let (x, y, z) = (b.add_net("X", None).unwrap(), b.add_net("Y", None).unwrap(), b.add_net("Z", None).unwrap());
    let run = |b: &mut Board, n, l: u8, y: i64| {
        b.add_track(n, LayerId(l), Point::new(2 * MM, y), Point::new(12 * MM, y), 100 * UM, FixedState::Unfixed)
            .unwrap();
    };
    // X on F.Cu right over Y on In1.Cu for 10 mm.
    run(&mut b, x, 0, 5 * MM);
    run(&mut b, y, 1, 5 * MM);
    // Z on In2.Cu under Y, but 1.4 mm down: too far to count.
    run(&mut b, z, 2, 5 * MM);
    let w: Vec<Violation> = check(&b).warnings.into_iter().filter(|w| w.kind == ViolationKind::ParallelRun).collect();
    assert_eq!(w.len(), 1, "{w:#?}");
    assert!(w[0].message.contains("X runs 10.00 mm over or under (broadside)"), "{}", w[0].message);
    assert!(w[0].message.contains(" Y "), "{}", w[0].message);
}

#[test]
fn other_copper_between_the_legs_of_a_pair_is_a_warning() {
    let mut b = board();
    // 100 µm legs 600 µm apart (edge to edge): room for a 100 µm track with 100 µm
    // clearance on either side, so DRC proper is clean.
    let d = b.rules.default_class();
    b.rules.class_mut(d).default_rule.diff_pair_gap = Some(600 * UM);
    let (p, n, x) =
        (b.add_net("CLK_P", None).unwrap(), b.add_net("CLK_N", None).unwrap(), b.add_net("X", None).unwrap());
    b.add_diff_pair("CLK", p, n, None).unwrap();
    let l = LayerId(0);
    let tr = |b: &mut Board, net, y0: i64, y1: i64| {
        b.add_track(net, l, Point::new(2 * MM, y0), Point::new(12 * MM, y1), 100 * UM, FixedState::Unfixed).unwrap();
    };
    tr(&mut b, p, 10 * MM, 10 * MM);
    tr(&mut b, n, 10 * MM - 700 * UM, 10 * MM - 700 * UM);
    assert!(check(&b).warnings.iter().all(|w| w.kind != ViolationKind::BetweenPairLegs));
    // X threads between them for a while.
    b.add_track(
        x,
        l,
        Point::new(5 * MM, 10 * MM - 350 * UM),
        Point::new(8 * MM, 10 * MM - 350 * UM),
        100 * UM,
        FixedState::Unfixed,
    )
    .unwrap();
    let r = check(&b);
    assert!(r.is_clean(), "{:#?}", r.violations);
    let w: Vec<&Violation> = r.warnings.iter().filter(|w| w.kind == ViolationKind::BetweenPairLegs).collect();
    assert_eq!(w.len(), 1, "{w:#?}");
    assert!(w[0].message.contains("X copper runs between the legs of CLK"), "{}", w[0].message);
    // The other way up (N above P), with the intruder only beside the pair: nothing.
    let (q, m, y) = (b.add_net("D_P", None).unwrap(), b.add_net("D_N", None).unwrap(), b.add_net("Y", None).unwrap());
    b.add_diff_pair("D", q, m, None).unwrap();
    tr(&mut b, q, 15 * MM, 15 * MM);
    tr(&mut b, m, 15 * MM + 700 * UM, 15 * MM + 700 * UM);
    b.add_track(y, l, Point::new(5 * MM, 14 * MM), Point::new(8 * MM, 14 * MM), 100 * UM, FixedState::Unfixed).unwrap();
    let between =
        |b: &Board| check(b).warnings.into_iter().filter(|w| w.kind == ViolationKind::BetweenPairLegs).count();
    assert_eq!(between(&b), 1);
    // Inside: one more.
    b.add_track(
        y,
        l,
        Point::new(5 * MM, 15 * MM + 350 * UM),
        Point::new(8 * MM, 15 * MM + 350 * UM),
        100 * UM,
        FixedState::Unfixed,
    )
    .unwrap();
    assert_eq!(between(&b), 2);
}

/// A board with one acute junction (a warning from `acute_angles`).
fn acute_board() -> Board {
    let mut b = board();
    let n = b.add_net("A", None).unwrap();
    let (a, c1, c2) = (Point::new(MM, MM), Point::new(6 * MM, MM), Point::new(6 * MM, 3 * MM));
    b.add_track(n, LayerId(0), a, c1, 100 * UM, FixedState::Unfixed).unwrap();
    b.add_track(n, LayerId(0), a, c2, 100 * UM, FixedState::Unfixed).unwrap();
    b
}

#[test]
fn options_skip_a_check_or_count_it_as_errors() {
    let b = acute_board();
    let acute = |v: &[Violation]| v.iter().filter(|w| w.kind == ViolationKind::AcuteAngle).count();
    let plain = check(&b);
    assert!(plain.is_clean() && acute(&plain.warnings) == 1, "{plain:#?}");

    let skip = DrcOptions { skip: ["acute_angles".to_owned()].into(), ..Default::default() };
    let r = check_with(&b, &skip);
    assert!(r.is_clean() && acute(&r.warnings) == 0);

    let strict = DrcOptions { as_errors: ["acute_angles".to_owned()].into(), ..Default::default() };
    let r = check_with(&b, &strict);
    assert!(!r.is_clean() && acute(&r.violations) == 1 && acute(&r.warnings) == 0);
    assert_eq!(r.warnings.len() + 1, plain.warnings.len());
}

#[test]
fn check_names_are_unique_and_unknown_names_are_reported() {
    let mut names: Vec<&str> = CHECKS.iter().map(|c| c.name).collect();
    names.sort_unstable();
    names.dedup();
    assert_eq!(names.len(), CHECKS.len());
    let o = DrcOptions { skip: ["acute_angles".into(), "no_such_check".into()].into(), ..Default::default() };
    assert_eq!(o.unknown_checks(), vec!["no_such_check"]);
}

#[test]
fn net_topology_rules_judge_one_nets_copper_as_the_layout_rules_do() {
    let mut b = board();
    let (a, c) = (b.add_net("A", None).unwrap(), b.add_net("C", None).unwrap());
    let (l, w, u) = (LayerId(0), 150 * UM, FixedState::Unfixed);
    let p = |x: f64, y: f64| Point::new((x * MM as f64) as i64, (y * MM as f64) as i64);
    // A: two crossing tracks (four dangling ends); C: one track dangling at both ends.
    b.add_track(a, l, p(1.0, 1.0), p(3.0, 3.0), w, u).unwrap();
    b.add_track(a, l, p(1.0, 3.0), p(3.0, 1.0), w, u).unwrap();
    b.add_track(c, l, p(5.0, 1.0), p(6.0, 1.0), w, u).unwrap();
    let kinds = [
        ViolationKind::SelfCrossing,
        ViolationKind::MidTrackTee,
        ViolationKind::Dangling,
        ViolationKind::DuplicateSegment,
    ];
    for net in [a, c] {
        let mut want: Vec<_> = layout::layout_rules(&b)
            .into_iter()
            .filter(|v| kinds.contains(&v.kind) && b.item_net(v.a) == Some(net))
            .map(|v| (v.kind, v.a, v.location))
            .collect();
        let mut got: Vec<_> =
            layout::net_topology_rules(&b, net).into_iter().map(|v| (v.kind, v.a, v.location)).collect();
        want.sort();
        got.sort();
        assert!(!got.is_empty());
        assert_eq!(got, want);
    }
}

/// One leg's breakout for [`breakout_board`]: P or N, its layer, its points in mm.
type Leg<'a> = (bool, LayerId, &'a [(f64, f64)]);

/// A pair (0.1 mm tracks, 0.1 mm gap: 0.2 mm apart) from U1 (pads 0.8 mm apart at
/// y = 5 mm, x = 5 / 5.8 mm; N's `n_dy` mm off that line) to U2 (pads at the pair spacing,
/// y = 15 mm), with the coupled run (x = 5.3 / 5.5 mm, from y = `y0` mm up, on `run`) and the U1
/// breakouts `legs` laid. Through-hole pads when `through`. Returns the board and the
/// breakout tracks, in order.
fn breakout_board(
    through: bool,
    n_dy: f64,
    run: LayerId,
    y0: f64,
    legs: &[Leg<'_>],
) -> (Board, Vec<crate::ids::TrackId>) {
    let mut b = board();
    let (p, n) = (b.add_net("D_P", None).unwrap(), b.add_net("D_N", None).unwrap());
    b.add_diff_pair("D", p, n, None).unwrap();
    let mm = |v: f64| (v * MM as f64).round() as Coord;
    let pt = |x: f64, y: f64| Point::new(mm(x), mm(y));
    let all = b.stackup().all();
    for (refdes, at, pitch, dy, r) in
        [("U1", pt(5.4, 5.0), 800 * UM, mm(n_dy), 150 * UM), ("U2", pt(5.4, 15.0), 200 * UM, 0, 80 * UM)]
    {
        let ps = if through {
            b.add_padstack(Padstack::through("TH", all, Shape::circle(Point::ORIGIN, r), r))
        } else {
            b.add_padstack(Padstack::smd("SMD", LayerId(0), Shape::circle(Point::ORIGIN, r)))
        };
        let pin = |name: &str, dx, dy| FootprintPin {
            name: name.into(),
            padstack: ps,
            offset: Point::new(dx, dy),
            rotation_mdeg: 0,
        };
        let fp = b.add_footprint(Footprint {
            name: refdes.into(),
            pins: vec![pin("1", -pitch / 2, 0), pin("2", pitch / 2, dy)],
            courtyard: None,
        });
        b.place_component(refdes, fp, Placement::front(at, 0)).unwrap();
        b.connect_pad(b.pad_by_pin(refdes, "1").unwrap(), p).unwrap();
        b.connect_pad(b.pad_by_pin(refdes, "2").unwrap(), n).unwrap();
    }
    let (w, f) = (100 * UM, FixedState::Unfixed);
    b.add_track(p, run, pt(5.3, y0), pt(5.3, 15.0), w, f).unwrap();
    b.add_track(n, run, pt(5.5, y0), pt(5.5, 15.0), w, f).unwrap();
    let mut ids = Vec::new();
    for &(is_p, layer, pts) in legs {
        for s in pts.windows(2) {
            let net = if is_p { p } else { n };
            ids.push(b.add_track(net, layer, pt(s[0].0, s[0].1), pt(s[1].0, s[1].1), w, f).unwrap());
        }
    }
    (b, ids)
}

const TOP: LayerId = LayerId(0);

#[test]
fn symmetric_breakouts_converging_at_45_degrees_are_clean() {
    let legs: [Leg<'_>; 2] = [(true, TOP, &[(5.0, 5.0), (5.3, 5.3)]), (false, TOP, &[(5.8, 5.0), (5.5, 5.3)])];
    let (b, _) = breakout_board(false, 0.0, TOP, 5.3, &legs);
    assert!(pair_breakout_lengths(&b).is_empty(), "{:#?}", pair_breakout_lengths(&b));
    assert!(pair_breakout_asymmetry(&b).is_empty(), "{:#?}", pair_breakout_asymmetry(&b));
    // N's pad 0.4 mm further back: its leg is 0.4 mm longer, which the pads force.
    let legs: [Leg<'_>; 2] =
        [(true, TOP, &[(5.0, 5.0), (5.0, 6.0), (5.3, 6.3)]), (false, TOP, &[(5.8, 4.6), (5.8, 6.0), (5.5, 6.3)])];
    let (b, _) = breakout_board(false, -0.4, TOP, 6.3, &legs);
    assert!(pair_breakout_asymmetry(&b).is_empty(), "{:#?}", pair_breakout_asymmetry(&b));
    assert!(pair_breakout_lengths(&b).is_empty(), "{:#?}", pair_breakout_lengths(&b));
    // A board without pairs has nothing to say.
    assert!(pair_breakout_lengths(&board()).is_empty() && pair_breakout_asymmetry(&board()).is_empty());
}

#[test]
fn a_breakout_detour_is_long_and_asymmetric() {
    // N wanders 1.5 mm sideways before joining; P goes straight in.
    let legs: [Leg<'_>; 2] = [
        (true, TOP, &[(5.0, 5.0), (5.3, 5.3), (5.3, 8.3)]),
        (false, TOP, &[(5.8, 5.0), (6.8, 6.0), (6.8, 7.0), (5.5, 8.3)]),
    ];
    let (b, _) = breakout_board(false, 0.0, TOP, 8.3, &legs);
    let long = pair_breakout_lengths(&b);
    assert_eq!(long.len(), 1, "{long:#?}");
    assert!(long[0].message.starts_with("pair breakout length: D at U1-1 / U1-2"), "{}", long[0].message);
    assert!(long[0].message.contains("D_N 4.25 mm long"), "{}", long[0].message);
    let asym = pair_breakout_asymmetry(&b);
    assert_eq!(asym.len(), 1, "{asym:#?}");
    assert!(asym[0].message.contains("D_P 3.42 mm vs D_N 4.25 mm"), "{}", asym[0].message);
    // Skipping the checks by name leaves them out of the report.
    let opts = DrcOptions {
        skip: ["pair_breakout_lengths".to_owned(), "pair_breakout_asymmetry".to_owned()].into(),
        ..Default::default()
    };
    let kinds = |r: &DrcReport| {
        r.warnings
            .iter()
            .filter(|w| matches!(w.kind, ViolationKind::PairBreakoutLength | ViolationKind::PairBreakoutAsymmetry))
            .count()
    };
    assert_eq!(kinds(&check(&b)), 2);
    assert_eq!(kinds(&check_with(&b, &opts)), 0);
}

/// Puts a through via of each leg's net at each U1 pad centre (a via-in-pad escape).
fn vias_in_u1_pads(b: &mut Board, fixed: FixedState) {
    let all = b.stackup().all();
    let vs = b.add_padstack(Padstack::through("VIP", all, Shape::circle(Point::ORIGIN, 125 * UM), 100 * UM));
    for (name, pin) in [("D_P", "1"), ("D_N", "2")] {
        let net = b.net_by_name(name).unwrap();
        let at = b.pad(b.pad_by_pin("U1", pin).unwrap()).position;
        b.add_via(net, at, vs, None, fixed).unwrap();
    }
}

#[test]
fn breakouts_through_a_via_in_the_pad_are_judged() {
    // The detour above, on B.Cu: the SMD pads reach it only through their vias.
    let bot = LayerId(1);
    let legs: [Leg<'_>; 2] = [
        (true, bot, &[(5.0, 5.0), (5.3, 5.3), (5.3, 8.3)]),
        (false, bot, &[(5.8, 5.0), (6.8, 6.0), (6.8, 7.0), (5.5, 8.3)]),
    ];
    let (mut b, _) = breakout_board(false, 0.0, bot, 8.3, &legs);
    vias_in_u1_pads(&mut b, FixedState::Unfixed);
    let long = pair_breakout_lengths(&b);
    assert_eq!(long.len(), 1, "{long:#?}");
    assert!(long[0].message.contains("D_N 4.25 mm long"), "{}", long[0].message);
    assert!(matches!(long[0].a, ItemRef::Via(_)), "{:?}", long[0].a);
    let asym = pair_breakout_asymmetry(&b);
    assert_eq!(asym.len(), 1, "{asym:#?}");
    assert!(asym[0].message.contains("D_P 3.42 mm vs D_N 4.25 mm"), "{}", asym[0].message);
}

#[test]
fn a_locked_via_in_pad_escape_is_not_judged() {
    // Both legs drop through their pads' vias and run 3 mm straight on B.Cu before
    // converging: too long as routed copper, nothing to judge as the fanout's escape.
    let bot = LayerId(1);
    let legs: [Leg<'_>; 2] =
        [(true, bot, &[(5.0, 5.0), (5.0, 8.0), (5.3, 8.3)]), (false, bot, &[(5.8, 5.0), (5.8, 8.0), (5.5, 8.3)])];
    let (b, ids) = breakout_board(false, 0.0, bot, 8.3, &legs);
    let mut open = b.clone();
    vias_in_u1_pads(&mut open, FixedState::Unfixed);
    assert_eq!(pair_breakout_lengths(&open).len(), 1, "{:#?}", pair_breakout_lengths(&open));
    let mut locked = b;
    vias_in_u1_pads(&mut locked, FixedState::EscapeLocked);
    for i in [0, 2] {
        let t = locked.remove_track(ids[i]).unwrap();
        locked.add_track(t.net, t.layer, t.seg.a, t.seg.b, t.width, FixedState::EscapeLocked).unwrap();
    }
    assert!(pair_breakout_lengths(&locked).is_empty(), "{:#?}", pair_breakout_lengths(&locked));
    assert!(pair_breakout_asymmetry(&locked).is_empty(), "{:#?}", pair_breakout_asymmetry(&locked));
}

#[test]
fn legs_splaying_wider_than_the_pads_before_coupling_warn() {
    let legs: [Leg<'_>; 2] =
        [(true, TOP, &[(5.0, 5.0), (4.7, 5.3), (5.3, 5.9)]), (false, TOP, &[(5.8, 5.0), (6.1, 5.3), (5.5, 5.9)])];
    let (b, _) = breakout_board(false, 0.0, TOP, 5.9, &legs);
    let w = pair_breakout_lengths(&b);
    assert_eq!(w.len(), 1, "{w:#?}");
    assert!(w[0].message.contains("legs 1.00 mm apart before coupling, at most 0.90 mm"), "{}", w[0].message);
    assert!(!w[0].message.contains("long"), "{}", w[0].message);
    assert!(pair_breakout_asymmetry(&b).is_empty());
}

#[test]
fn a_via_in_one_breakout_only_is_asymmetric() {
    // Through-hole pads: N leaves on the bottom, P on top and drops through a via.
    let bot = LayerId(1);
    let legs: [Leg<'_>; 3] = [
        (true, TOP, &[(5.0, 5.0), (5.0, 5.6)]),
        (true, bot, &[(5.0, 5.6), (5.3, 5.9)]),
        (false, bot, &[(5.8, 5.0), (5.8, 5.6), (5.5, 5.9)]),
    ];
    let (mut b, _) = breakout_board(true, 0.0, bot, 5.9, &legs);
    let p = b.net_by_name("D_P").unwrap();
    let mm = |v: f64| (v * MM as f64).round() as Coord;
    let all = b.stackup().all();
    let vs = b.add_padstack(Padstack::through("V", all, Shape::circle(Point::ORIGIN, 150 * UM), 150 * UM));
    b.add_via(p, Point::new(mm(5.0), mm(5.6)), vs, None, FixedState::Unfixed).unwrap();
    let w = pair_breakout_asymmetry(&b);
    assert_eq!(w.len(), 1, "{w:#?}");
    assert!(w[0].message.contains("D_P crosses 1 via(s), D_N 0"), "{}", w[0].message);
    assert!(w[0].message.contains("layers D_P F.Cu>B.Cu vs D_N B.Cu"), "{}", w[0].message);
    assert!(matches!(w[0].a, ItemRef::Track(_)));
}

#[test]
fn tagged_phase_bumps_in_a_breakout_are_not_asymmetry() {
    // Both legs leave straight for 1 mm, then converge; N's straight carries a bump.
    let legs: [Leg<'_>; 2] = [
        (true, TOP, &[(5.0, 5.0), (5.0, 6.0), (5.3, 6.3)]),
        (false, TOP, &[(5.8, 5.0), (5.8, 5.2), (6.1, 5.5), (6.1, 5.6), (5.8, 5.9), (5.8, 6.0), (5.5, 6.3)]),
    ];
    let (mut b, ids) = breakout_board(false, 0.0, TOP, 6.3, &legs);
    let w = pair_breakout_asymmetry(&b);
    assert_eq!(w.len(), 1, "{w:#?}");
    // The bump (and its flat leads, as phase matching tags them) is a meander: only what
    // it adds over its chord is left out.
    for &id in &ids[2..7] {
        b.meander_tracks.insert(id);
    }
    assert!(pair_breakout_asymmetry(&b).is_empty(), "{:#?}", pair_breakout_asymmetry(&b));
}

#[test]
fn breakouts_start_where_the_locked_escape_ends() {
    // Both legs run 3 mm straight out of their pads before converging: too long as
    // routed copper, but nothing to judge once those runs are the fanout's locked escapes.
    let legs: [Leg<'_>; 2] =
        [(true, TOP, &[(5.0, 5.0), (5.0, 8.0), (5.3, 8.3)]), (false, TOP, &[(5.8, 5.0), (5.8, 8.0), (5.5, 8.3)])];
    let (b, ids) = breakout_board(false, 0.0, TOP, 8.3, &legs);
    let long = pair_breakout_lengths(&b);
    assert_eq!(long.len(), 1, "{long:#?}");
    assert!(long[0].message.contains("D_P 3.42 mm / D_N 3.42 mm long"), "{}", long[0].message);
    let mut locked = b.clone();
    for i in [0, 2] {
        let t = locked.remove_track(ids[i]).unwrap();
        locked.add_track(t.net, t.layer, t.seg.a, t.seg.b, t.width, FixedState::EscapeLocked).unwrap();
    }
    assert!(pair_breakout_lengths(&locked).is_empty(), "{:#?}", pair_breakout_lengths(&locked));
    assert!(pair_breakout_asymmetry(&locked).is_empty(), "{:#?}", pair_breakout_asymmetry(&locked));
}

#[test]
fn kicad_skew_counts_tracks_and_used_barrels_and_reports_the_shorter_leg() {
    use crate::board::SkewRule;
    let mut b = board();
    let (p, n) = (b.add_net("D_P", None).unwrap(), b.add_net("D_N", None).unwrap());
    let pt = |x: f64, y: f64| Point::new((x * MM as f64) as Coord, (y * MM as f64) as Coord);
    let smd =
        b.add_padstack(Padstack::smd("P", LayerId(0), Shape::rect(Rect::from_center(Point::ORIGIN, MM / 2, MM / 2))));
    let fp = b.add_footprint(Footprint {
        name: "P".into(),
        pins: vec![FootprintPin { name: "1".into(), padstack: smd, offset: Point::ORIGIN, rotation_mdeg: 0 }],
        courtyard: None,
    });
    for (refdes, at, net) in [("U1", pt(2.0, 5.0), p), ("U2", pt(2.0, 7.0), n)] {
        b.place_component(refdes, fp, Placement::front(at, 0)).unwrap();
        let pad = b.pad_by_pin(refdes, "1").unwrap();
        b.connect_pad(pad, net).unwrap();
    }
    let (w, f) = (100 * UM, FixedState::Unfixed);
    // P leaves its pad's anchor straight, in two steps: all of it counts. N starts on the
    // pad's edge and changes layer through a via whose barrel (F.Cu to B.Cu) counts.
    b.add_track(p, LayerId(0), pt(2.0, 5.0), pt(2.2, 5.0), w, f).unwrap();
    b.add_track(p, LayerId(0), pt(2.2, 5.0), pt(12.0, 5.0), w, f).unwrap();
    b.add_track(n, LayerId(0), pt(2.5, 7.0), pt(6.0, 7.0), w, f).unwrap();
    b.add_track(n, LayerId(1), pt(6.0, 7.0), pt(11.5, 7.0), w, f).unwrap();
    let all = b.stackup().all();
    let ps = b.add_padstack(Padstack::through("V", all, Shape::circle(Point::ORIGIN, 150 * UM), 150 * UM));
    b.add_via(n, pt(6.0, 7.0), ps, None, f).unwrap();
    let barrel = (b.stackup().layer_z(LayerId(1)) - b.stackup().layer_z(LayerId(0))).abs() as f64;
    let l = kicad_lengths(&b, &[p, n]);
    assert!((l[&p] - 10.0 * MM as f64).abs() < 2.0, "{}", l[&p]);
    assert!((l[&n] - (9.0 * MM as f64 + barrel)).abs() < 2.0, "{}", l[&n]);
    // Within pairs: the shorter leg is reported when the difference exceeds the rule.
    b.add_diff_pair("D", p, n, None).unwrap();
    let diff = (l[&p] - l[&n]).abs();
    let rule = |max: f64| SkewRule {
        name: "pairs".into(),
        nets: vec![p, n],
        max: (max * MM as f64) as Coord,
        within_diff_pairs: true,
    };
    b.skew_rules = vec![rule(diff / MM as f64 + 0.01)];
    assert!(skew_out_of_range(&b).is_empty());
    b.skew_rules = vec![rule(diff / MM as f64 - 0.01)];
    let v = skew_out_of_range(&b);
    assert_eq!(v.len(), 1);
    assert_eq!(v[0].kind, ViolationKind::SkewOutOfRange);
    assert!(v[0].message.contains(if l[&p] < l[&n] { "D_P" } else { "D_N" }), "{}", v[0].message);
}

/// KiCad counts what a run does inside the copper it ends on as the straight way out: a
/// breakout winding inside its own via is no longer than one leaving it straight. An end
/// off a pad's centre counts track by track, and an outer copper layer adds its thickness
/// to a barrel. (Lengths measured with `kicad-cli`.)
#[test]
fn kicad_lengths_leave_vias_and_pads_straight() {
    let pt = |x: f64, y: f64| Point::new((x * MM as f64) as Coord, (y * MM as f64) as Coord);
    let (w, f) = (100 * UM, FixedState::Unfixed);
    let build = |leg: &[Point]| {
        let mut b = board();
        let n = b.add_net("A", None).unwrap();
        let all = b.stackup().all();
        let ps = b.add_padstack(Padstack::through("V", all, Shape::circle(Point::ORIGIN, 300 * UM), 200 * UM));
        b.add_via(n, pt(5.0, 5.0), ps, None, f).unwrap();
        b.add_track(n, LayerId(0), pt(2.0, 5.0), pt(5.0, 5.0), w, f).unwrap();
        for s in leg.windows(2) {
            b.add_track(n, LayerId(1), s[0], s[1], w, f).unwrap();
        }
        (kicad_lengths(&b, &[n])[&n], b, n)
    };
    let (straight, mut b, n) = build(&[pt(5.0, 5.0), pt(5.0, 10.0)]);
    // Down, back up and out: the 0.4 mm inside the via do not count.
    let (winding, ..) = build(&[pt(5.0, 5.0), pt(5.0, 4.8), pt(5.0, 10.0)]);
    assert!((winding - straight).abs() < 2.0, "{winding} {straight}");
    // A run that never leaves the via's copper counts as drawn.
    let (inside, ..) = build(&[pt(5.0, 5.0), pt(5.1, 5.0), pt(5.1, 5.1)]);
    assert!((straight - inside - 4.8 * MM as f64).abs() < 2.0, "{inside}");
    // Outer copper layers are passed in full.
    for l in [LayerId(0), LayerId(1)] {
        b.stackup_mut().layer_mut(l).copper_thickness = Some(40 * UM);
    }
    let z = (b.stackup().layer_z(LayerId(1)) - b.stackup().layer_z(LayerId(0))).abs() as f64;
    let thick = kicad_lengths(&b, &[n])[&n];
    assert!((thick - (8.0 * MM as f64 + z + 40.0 * UM as f64)).abs() < 2.0, "{thick}");
    // On a pad: from its centre straight, from beside it as drawn.
    let mut lengths = Vec::new();
    for from in [pt(2.0, 5.0), pt(2.1, 5.0)] {
        let mut b = board();
        let n = b.add_net("A", None).unwrap();
        let sq = Shape::rect(Rect::from_center(Point::ORIGIN, MM / 2, MM / 2));
        let smd = b.add_padstack(Padstack::smd("P", LayerId(0), sq));
        let pins = vec![FootprintPin { name: "1".into(), padstack: smd, offset: Point::ORIGIN, rotation_mdeg: 0 }];
        let fp = b.add_footprint(Footprint { name: "P".into(), pins, courtyard: None });
        b.place_component("U1", fp, Placement::front(pt(2.0, 5.0), 0)).unwrap();
        let pad = b.pad_by_pin("U1", "1").unwrap();
        b.connect_pad(pad, n).unwrap();
        let mid = Point::new(from.x, 5 * MM - 300 * UM);
        b.add_track(n, LayerId(0), from, mid, w, f).unwrap();
        b.add_track(n, LayerId(0), mid, Point::new(8 * MM, mid.y), w, f).unwrap();
        lengths.push(kicad_lengths(&b, &[n])[&n]);
    }
    // Centre (2, 5) to the pad's edge (2.5, 4.7), then on to x = 8.
    let out = (0.5f64.powi(2) + 0.3f64.powi(2)).sqrt() + 5.5;
    assert!((lengths[0] - out * MM as f64).abs() < 5.0, "{lengths:?}");
    assert!((lengths[1] - (0.3 + 5.9) * MM as f64).abs() < 2.0, "{lengths:?}");
}

/// What KiCad takes as coupled: legs off parallel by the output grid's rounding are, legs a
/// milliradian off are not; copper between the legs breaks the coupling only where the P
/// piece starts, and only where it is crossed, not just touched.
#[test]
fn uncoupled_length_follows_kicads_parallel_test_and_probe() {
    let (l, w, f) = (LayerId(0), 100 * UM, FixedState::Unfixed);
    let pt = |x: Coord, y: Coord| Point::new(x, y);
    let unc = |skewed: Coord, other: Option<(Coord, Coord)>| {
        let mut b = board();
        let (p, n) = (b.add_net("D_P", None).unwrap(), b.add_net("D_N", None).unwrap());
        let x = b.add_net("X", None).unwrap();
        b.add_track(p, l, pt(MM, 5 * MM), pt(11 * MM, 5 * MM), w, f).unwrap();
        b.add_track(n, l, pt(MM, 6 * MM), pt(11 * MM, 6 * MM + skewed), w, f).unwrap();
        if let Some((at, width)) = other {
            b.add_track(x, l, pt(at, 5_400_000), pt(at, 5_600_000), width, f).unwrap();
        }
        uncoupled_length(&b, p, n).0
    };
    assert!(unc(0, None) < 10.0);
    assert!(unc(1_100, None) < 10.0, "{}", unc(1_100, None));
    assert!(unc(10_000, None) > 9.9 * MM as f64);
    // Between the legs at their start, halfway along, and just touching the start.
    assert!(unc(0, Some((MM, w))) > 9.9 * MM as f64);
    assert!(unc(0, Some((6 * MM, w))) < 10.0);
    assert!(unc(0, Some((MM + w / 2, w))) < 10.0);
}

/// A pad left on two spokes (two sides blocked) has both guarded: a track of another net
/// across either spoke's end, or a via beside it, hits the guard; one clear of them, or of
/// the pad's own net, does not. A pad with four spokes has none guarded.
#[test]
fn spokes_a_pad_cannot_spare_are_guarded() {
    let c = Point::new(10 * MM, 10 * MM);
    let (b, _, gnd, sig) = thermal_board(None);
    assert!(SpokeGuard::new(&b).is_empty(), "four spokes: any one can go");
    let (mut b, _, gnd2, sig2) = thermal_board(None);
    assert_eq!((gnd, sig), (gnd2, sig2));
    for dx in [1, -1] {
        let mid = c + Point::new(dx * 800 * UM, 0);
        let along = Point::new(0, 2 * MM);
        b.add_track(sig, LayerId(0), mid - along, mid + along, 150 * UM, FixedState::Unfixed).unwrap();
    }
    let g = SpokeGuard::new(&b);
    assert_eq!(g.len(), 2, "the ±y spokes");
    let across = |y: Coord| (Point::new(8 * MM, y), Point::new(12 * MM, y));
    let (a, z) = across(10 * MM + 700 * UM);
    assert!(g.hits(LayerId(0), a, z, 0, &[sig]), "across the +y spoke's end");
    assert!(!g.hits(LayerId(0), a, z, 0, &[gnd]), "the pad's own net may cross");
    let (a, z) = across(10 * MM - 700 * UM);
    assert!(g.hits(LayerId(0), a, z, 0, &[sig]), "across the -y spoke's end");
    let (a, z) = across(10 * MM + 1_500 * UM);
    assert!(!g.hits(LayerId(0), a, z, 0, &[sig]), "well clear");
    let v = Point::new(10 * MM, 10 * MM + 1_100 * UM);
    assert!(!g.hits(LayerId(0), v, v, 0, &[sig]) && g.hits(LayerId(0), v, v, 250 * UM, &[sig]), "a via pad's radius");
    assert!(!g.hits(LayerId(1), a, z, 0, &[sig]), "other layers are free");
}

/// A whole-board DRC inside `memo::with_memo` reports exactly what a fresh one does, over
/// many random edits: tracks and vias of the pours' nets and of others, added, moved and
/// removed, on copies that are kept or dropped, on a board with nested pours of three nets,
/// thermal pads and a through pad.
#[test]
fn remembered_checks_follow_random_edits() {
    use crate::board::{ThermalRelief, Zone, ZoneConnection};
    let mut b = board();
    let pt = |x: f64, y: f64| Point::new((x * MM as f64) as Coord, (y * MM as f64) as Coord);
    let all = LayerSet::all(2);
    let smd = Padstack::smd("P", LayerId(0), Shape::rect(Rect::from_center(Point::ORIGIN, 400 * UM, 300 * UM)));
    let smd = b.add_padstack(smd);
    let th = b.add_padstack(Padstack::through("T", all, Shape::circle(Point::ORIGIN, 500 * UM), 500 * UM));
    let vs = b.add_padstack(Padstack::through("V", all, Shape::circle(Point::ORIGIN, 250 * UM), 250 * UM));
    let pin = |name: &str, padstack, x: Coord| FootprintPin {
        name: name.into(),
        padstack,
        offset: Point::new(x, 0),
        rotation_mdeg: 0,
    };
    let fp = b.add_footprint(Footprint {
        name: "R".into(),
        pins: vec![pin("1", smd, -MM), pin("2", smd, MM), pin("3", th, 3 * MM)],
        courtyard: None,
    });
    let names = ["GND", "VCC", "A", "B", "C"];
    let nets: Vec<_> = names.iter().map(|n| b.add_net(*n, None).unwrap()).collect();
    for k in 0..8usize {
        let at = pt(3.0 + 4.0 * (k % 4) as f64, if k < 4 { 6.0 } else { 14.0 });
        let part = format!("R{k}");
        b.place_component(&part, fp, Placement::front(at, 0)).unwrap();
        for (n, net) in [("1", nets[k % 2]), ("2", nets[2 + k % 3]), ("3", nets[(k + 1) % 2])] {
            let pad = b.pad_by_pin(&part, n).unwrap();
            b.connect_pad(pad, net).unwrap();
        }
    }
    let relief = ThermalRelief { connection: ZoneConnection::Thermal, spoke_width: 250 * UM, gap: 250 * UM };
    for (net, layer, priority, (x0, y0, x1, y1)) in [
        (0, 0, 0, (1.0, 1.0, 19.0, 19.0)),
        (1, 0, 1, (2.0, 10.0, 12.0, 17.0)),
        (0, 1, 0, (0.5, 0.5, 19.5, 12.0)),
        (1, 1, 0, (0.5, 12.5, 19.5, 19.5)),
    ] {
        b.add_zone(Zone {
            name: None,
            net: nets[net],
            layer: LayerId(layer),
            outline: Polygon::from_rect(&Rect::new(pt(x0, y0), pt(x1, y1))),
            priority,
            holes: Vec::new(),
            thermal: Some(relief),
            hatched: false,
            clearance: (net == 1).then_some(200 * UM),
            min_thickness: Some(200 * UM),
            remove_islands: None,
        })
        .unwrap();
    }
    let mut seed: u64 = 0x2545_f491_4f6c_dd1d;
    let mut rnd = |n: usize| {
        seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        (seed >> 33) as usize % n
    };
    let mut kinds = std::collections::BTreeMap::<String, std::collections::BTreeSet<usize>>::new();
    crate::memo::with_memo(|| {
        for step in 0..50 {
            let mut c = b.clone();
            for _ in 0..1 + rnd(3) {
                let tracks: Vec<_> = c.tracks().map(|(id, _)| id).collect();
                let vias: Vec<_> = c.vias().map(|(id, _)| id).collect();
                if tracks.len() > 12 {
                    c.remove_track(tracks[rnd(tracks.len())]);
                }
                if vias.len() > 6 {
                    c.remove_via(vias[rnd(vias.len())]);
                }
                let net = nets[rnd(nets.len())];
                let at = Point::new(rnd(200) as Coord * 100 * UM, rnd(200) as Coord * 100 * UM);
                let (dx, dy) = [(1, 0), (1, 1), (0, 1), (1, -1), (2, 1)][rnd(5)];
                let far = at + Point::new(dx, dy) * ((1 + rnd(60) as Coord) * 100 * UM);
                let width = [100, 150, 400][rnd(3)] * UM;
                let _ = c.add_track(net, LayerId(rnd(2) as u8), at, far, width, FixedState::Unfixed);
                if rnd(2) == 0 {
                    let _ = c.add_via(net, far, vs, None, FixedState::Unfixed);
                }
            }
            let fresh = std::thread::scope(|s| s.spawn(|| check(&c)).join().unwrap());
            for again in [false, true] {
                let r = check(&c);
                assert_eq!(r.violations, fresh.violations, "step {step}, again {again}");
                assert_eq!(r.warnings, fresh.warnings, "step {step}, again {again}");
            }
            let mut n = std::collections::BTreeMap::<String, usize>::new();
            for v in fresh.violations.iter().chain(&fresh.warnings) {
                *n.entry(format!("{:?}", v.kind)).or_default() += 1;
            }
            for (k, n) in n {
                kinds.entry(k).or_default().insert(n);
            }
            if rnd(3) > 0 {
                b = c;
            }
        }
    });
    // The edits move what reads the pours.
    for k in ["PourSliver", "PourEdgeWrap", "StarvedThermal", "Clearance"] {
        assert!(kinds.get(k).is_some_and(|n| n.len() > 1), "{k}: {kinds:?}");
    }
}

/// Temporary keepouts taken off a copy leave it as it was: the same report, and none left.
#[test]
fn restored_keepouts_leave_the_board_as_it_was() {
    use crate::board::{Keepout, KeepoutKind};
    let (mut b, _, _, sig) = thermal_board(None);
    let c = Point::new(10 * MM, 10 * MM);
    let keepout = |at: Point| Keepout {
        name: None,
        shape: Shape::circle(at, 500 * UM),
        layers: LayerSet::single(LayerId(0)),
        kind: KeepoutKind::All,
        holes: Vec::new(),
        net: None,
    };
    let own = b.add_keepout(keepout(c + Point::new(4 * MM, 0))).unwrap();
    crate::memo::with_memo(|| {
        let mut d = b.clone();
        d.add_keepout(keepout(c + Point::new(MM, 0))).unwrap();
        assert_ne!(thermal_pads(&d)[0].resolved, thermal_pads(&b)[0].resolved);
        d.add_track(sig, LayerId(0), c + Point::new(MM, 0), c + Point::new(2 * MM, 0), 150 * UM, FixedState::Unfixed)
            .unwrap();
        d.restore_keepouts(&b);
        assert_eq!(d.keepouts().map(|k| k.0).collect::<Vec<_>>(), [own]);
        let near = Rect::from_center(c, 3 * MM, 3 * MM);
        assert!(!d.query_rect(LayerId(0), near).any(|i| matches!(i, ItemRef::Keepout(_))));
        b.add_track(sig, LayerId(0), c + Point::new(MM, 0), c + Point::new(2 * MM, 0), 150 * UM, FixedState::Unfixed)
            .unwrap();
        assert_eq!(check(&d).warnings, check(&b).warnings);
    });
}

/// `TrackInOwnPour`: a track the net's own fill covers is reported once with its net, layer
/// and length; one that leaves the pour, crosses another net's void or lies where no pour
/// may go is not.
#[test]
fn tracks_wholly_inside_their_own_pour_are_reported() {
    use crate::board::{Keepout, KeepoutKind, Zone};
    let at = |x: i64, y: i64| Point::new(x * 100 * UM, y * 100 * UM);
    let lay = |b: &mut Board, net, p: Point, q: Point| {
        b.add_track(net, LayerId(0), p, q, 150 * UM, FixedState::Unfixed).unwrap()
    };
    let (b0, _, gnd, sig) = thermal_board(None);
    let mut b = b0.clone();
    let covered = lay(&mut b, gnd, at(70, 70), at(70, 90));
    lay(&mut b, gnd, at(140, 70), at(160, 70)); // out of the zone
    lay(&mut b, sig, at(70, 120), at(90, 120)); // another net's
    assert_eq!(tracks_in_own_pour(&b, 0), [covered]);
    let w = own_pour_tracks(&b);
    assert_eq!(w.len(), 1);
    assert_eq!((w[0].kind, w[0].layer, w[0].location), (ViolationKind::TrackInOwnPour, Some(LayerId(0)), at(70, 80)));
    assert!(w[0].message.contains("2.000 mm track of GND on"), "{}", w[0].message);
    // A stage's judge does not count it; the report does.
    let has = |r: DrcReport| r.warnings.iter().any(|v| v.kind == ViolationKind::TrackInOwnPour);
    assert!(has(check(&b)) && !has(judge(&b)));

    // Each of these takes the pour off part of it.
    let other = |x: i64| {
        let mut b = b.clone();
        lay(&mut b, sig, at(x, 75), at(x, 85));
        b
    };
    assert!(tracks_in_own_pour(&other(72), 0).is_empty(), "another net's void");
    assert_eq!(tracks_in_own_pour(&other(80), 0), [covered], "its void ends before the track");
    let mut c = b.clone();
    c.pour_keepouts.push(Keepout {
        name: None,
        shape: Shape::circle(at(70, 80), 200 * UM),
        layers: LayerSet::single(LayerId(0)),
        kind: KeepoutKind::All,
        holes: Vec::new(),
        net: None,
    });
    assert!(tracks_in_own_pour(&c, 0).is_empty(), "an area without pours");
    // Another net's zone that fills first keeps off the track, and would not without it.
    let over = |priority: u32| {
        let mut b = b.clone();
        let z = b.zones().next().unwrap().1.clone();
        let outline = Polygon::from_rect(&Rect::new(at(60, 60), at(80, 100)));
        b.add_zone(Zone { net: sig, priority, outline, ..z }).unwrap();
        b
    };
    assert!(tracks_in_own_pour(&over(1), 0).is_empty());
}

/// A zone whose source gives no fill settings (every Specctra one) covers nothing: how its
/// tool will relieve pads and prune the pour is not known.
#[test]
fn a_pour_without_fill_settings_covers_no_track() {
    use crate::board::Zone;
    let (b0, _, gnd, sig) = thermal_board(None);
    let model = b0.zones().next().unwrap().1.clone();
    let found = |change: &dyn Fn(&mut Zone)| {
        let mut b = b0.clone();
        let mut z = Zone { net: sig, layer: LayerId(1), ..model.clone() };
        change(&mut z);
        b.add_zone(z).unwrap();
        let at = |y: i64| Point::new(7 * MM, y * MM);
        b.add_track(sig, LayerId(1), at(7), at(9), 150 * UM, FixedState::Unfixed).unwrap();
        b.add_track(gnd, LayerId(0), at(7), at(9), 150 * UM, FixedState::Unfixed).unwrap();
        tracks_in_own_pour(&b, 0).len()
    };
    assert_eq!(found(&|_| ()), 2);
    assert_eq!(found(&|z| z.thermal = None), 1);
    assert_eq!(found(&|z| z.min_thickness = None), 1);
}

/// A track 10 µm past its pour's outline: reported within [`EDGE_SLACK`], but only
/// a track covered to its full width has none.
#[test]
fn a_track_at_the_edge_of_its_pour_is_covered_within_the_slack_only() {
    let (mut b, _, gnd, _) = thermal_board(None);
    // The zone starts at x = 5 mm; the track's edge reaches 10 µm past it.
    let x = 5 * MM + 65 * UM;
    let y = |mm: i64| Point::new(x, mm * MM);
    let t = b.add_track(gnd, LayerId(0), y(7), y(9), 150 * UM, FixedState::Unfixed).unwrap();
    assert_eq!(tracks_in_own_pour(&b, EDGE_SLACK), [t]);
    assert!(tracks_in_own_pour(&b, 0).is_empty());
}

/// Over a thermal relief a track is covered only on a spoke of a pad that has spokes enough
/// without it.
#[test]
fn a_track_across_a_relief_counts_only_along_a_spoke_to_spare() {
    let (b0, _, gnd, sig) = thermal_board(None);
    let c = Point::new(10 * MM, 10 * MM);
    let with = |to: Point, sides: &[(i64, i64)]| {
        let mut b = b0.clone();
        b.add_track(gnd, LayerId(0), c, c + to, 150 * UM, FixedState::Unfixed).unwrap();
        for &(dx, dy) in sides {
            let mid = c + Point::new(dx * 600 * UM, dy * 600 * UM);
            let along = Point::new(dy * MM, dx * MM);
            b.add_track(sig, LayerId(0), mid - along, mid + along, 150 * UM, FixedState::Unfixed).unwrap();
        }
        tracks_in_own_pour(&b, 0).len()
    };
    assert_eq!(with(Point::new(2 * MM, 0), &[]), 1, "on a spoke, three others");
    assert_eq!(with(Point::new(2 * MM, 2 * MM), &[]), 0, "between the spokes");
    // The spoke it lies on and only one other are left: with those two it may go.
    assert_eq!(with(Point::new(2 * MM, 0), &[(0, 1), (0, -1)]), 1);
    assert_eq!(with(Point::new(2 * MM, 0), &[(0, 1), (0, -1), (-1, 0)]), 0, "its spoke is the only one");
}

/// A judge that a few checks mostly settle runs those first: the two halves are the whole.
#[test]
fn the_parts_of_a_judge_add_up_to_it() {
    let mut b = crate::fixtures::bga_ddr_board(&Default::default());
    let nets: Vec<_> = b.nets().map(|(id, _)| id).take(6).collect();
    let l = crate::LayerId(0);
    for (k, &n) in nets.iter().enumerate() {
        let c = b.pad(b.net(n).pads[0]).position;
        let at = |x: i64, y: i64| crate::Point::new(c.x + x, c.y + y);
        b.add_track(n, l, c, at(900_000, 300_000 * k as i64), 100_000, crate::FixedState::Unfixed).unwrap();
        b.add_track(n, l, at(300_000, 0), at(300_000, 700_000), 100_000, crate::FixedState::Unfixed).unwrap();
    }
    let names = ["layout_rules", "starved_thermals"];
    let whole = judge(&b);
    let parts = [judge_part(&b, &names), judge_rest(&b, &names)];
    let sorted = |r: &[&DrcReport]| {
        let mut v: Vec<String> =
            r.iter().flat_map(|r| r.violations.iter().chain(&r.warnings)).map(|v| format!("{v:?}")).collect();
        v.sort();
        v
    };
    assert!(!whole.violations.is_empty() && !whole.warnings.is_empty());
    assert!(!parts[0].warnings.is_empty() && parts[0].violations.is_empty());
    assert_eq!(sorted(&[&whole]), sorted(&[&parts[0], &parts[1]]));
    // Junction warnings of some nets are the whole board's of those nets.
    let all = layout::layout_rules(&b);
    let of = &nets[..3];
    let some = layout::branch_rules(&b, of);
    let want: Vec<_> = all
        .iter()
        .filter(|v| matches!(v.kind, ViolationKind::BranchOffPad | ViolationKind::PowerBranch))
        .filter(|v| b.item_net(v.a).is_some_and(|n| of.contains(&n)) && !v.message.contains(" apart "))
        .map(|v| format!("{v:?}"))
        .collect();
    let got: Vec<_> = some
        .iter()
        .filter(|v| matches!(v.kind, ViolationKind::BranchOffPad | ViolationKind::PowerBranch))
        .map(|v| format!("{v:?}"))
        .collect();
    assert_eq!(got, want);
}
