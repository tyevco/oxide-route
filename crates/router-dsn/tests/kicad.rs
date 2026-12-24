//! The KiCad reader on a small hand-written board (`tests/fixtures/kicad/mini.kicad_pcb`,
//! KiCad 10 syntax, and `mini_v9.kicad_pcb`, the same board in KiCad 9 syntax).

use std::path::PathBuf;

use router_core::board::KeepoutKind;
use router_core::connectivity::ratsnest;
use router_core::layer::LayerKind;
use router_core::units::{MM, UM};
use router_core::{FixedState, LayerId, Point, drc};
use router_dsn::{KicadBoard, KicadOptions, read_kicad_file};

fn fixture(name: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../tests/fixtures/kicad").join(name)
}

fn load(name: &str) -> KicadBoard {
    read_kicad_file(fixture(name), &KicadOptions::default()).unwrap()
}

/// KiCad millimetres (y down) to board nanometres (y up).
fn kc(x: f64, y: f64) -> Point {
    Point::new((x * 1e6).round() as i64, -(y * 1e6).round() as i64)
}

#[test]
fn layers_stackup_and_rules() {
    let kb = load("mini.kicad_pcb");
    let b = &kb.board;
    let st = b.stackup();
    let names: Vec<_> = st.ids().map(|l| st.layer(l).name.clone()).collect();
    assert_eq!(names, ["F.Cu", "In1.Cu", "In2.Cu", "B.Cu"], "physical order, not KiCad layer ids");
    assert_eq!(st.layer(LayerId(1)).kind, LayerKind::Plane, "KiCad `power` layers are planes");
    assert_eq!(st.board_thickness(), 1_600_000);
    // Copper centre to copper centre: 35 µm copper, half on each side of the dielectric.
    assert_eq!(st.layer(LayerId(0)).thickness_below, Some(235 * UM));
    assert_eq!(st.layer(LayerId(1)).thickness_below, Some(MM + 35 * UM));
    assert_eq!(st.layer(LayerId(1)).dk_eff, Some(4.5));
    // Field-solved microstrip: 200 µm trace, 35 µm copper over 0.2 mm of εr 4.5, no mask.
    // Hammerstad–Jensen gives 3.23 at zero thickness, ≈3.10 with its thickness correction.
    assert!((st.layer(LayerId(0)).dk_eff.unwrap() - 3.08).abs() < 0.03, "{:?}", st.layer(LayerId(0)).dk_eff);
    assert_eq!(st.layer(LayerId(0)).copper_thickness, Some(35 * UM));
    assert_eq!(
        (st.layer(LayerId(0)).dielectric_thickness, st.layer(LayerId(0)).dielectric_er),
        (Some(200 * UM), Some(4.5))
    );

    let r = &b.rules;
    assert!(!r.class_width_is_minimum, "KiCad class widths are defaults");
    let def = r.class(r.default_class()).rule(LayerId(0));
    assert_eq!((def.trace_width, def.clearance, def.diff_pair_gap), (200 * UM, 150 * UM, Some(200 * UM)));
    assert_eq!((r.limits.min_clearance, r.limits.min_trace_width), (120 * UM, 100 * UM));
    // The edge-hugging ring rule area becomes a 0.5 mm edge clearance (more than the 0.3 mm rule).
    assert_eq!(r.edge_clearance, 500 * UM);
    let class_of = |n: &str| r.class(b.net(b.net_by_name(n).unwrap()).class).name.clone();
    assert_eq!(class_of("GND"), "Ground", "pattern GND*");
    assert_eq!(class_of("USB"), "Ground", "explicit assignment");
    assert_eq!(class_of("SIG"), "Default");
    assert_eq!(b.net(b.net_by_name("GND").unwrap()).kind, router_core::NetKind::Ground);
    // Per-class via padstacks with KiCad-style names.
    let via = r.class(r.class_by_name("Ground").unwrap()).via_padstack.unwrap();
    assert_eq!(b.padstack(via).name, "Via[0-3]_800:400_um");
}

#[test]
fn multi_ply_dielectric_is_summed_and_thickness_weighted() {
    // KiCad writes a three-ply dielectric as one layer with `addsublayer` separators.
    let src = std::fs::read_to_string(fixture("mini.kicad_pcb")).unwrap();
    let old = r#"(layer "dielectric 2" (type "core") (thickness 1.0) (epsilon_r 4.5))"#;
    assert!(src.contains(old));
    let new = r#"(layer "dielectric 2" (type "prepreg") (thickness 0.1) (material "2116") (epsilon_r 4.0) (loss_tangent 0.02) addsublayer (type "core") (thickness 0.7) (epsilon_r 4.6) (loss_tangent 0.01) addsublayer (thickness 0.1) (epsilon_r 4.0))"#;
    let pro = std::fs::read_to_string(fixture("mini.kicad_pro")).unwrap();
    let kb = router_dsn::read_kicad(&src.replace(old, new), Some(&pro), &KicadOptions::default()).unwrap();
    let st = kb.board.stackup();
    assert_eq!(st.layer(LayerId(1)).thickness_below, Some(900 * UM + 35 * UM), "all three plies");
    // The sandwich's εr is thickness-weighted over its plies.
    let sandwich = (0.1 * 4.0 + 0.7 * 4.6 + 0.1 * 4.0) / 0.9;
    assert!((st.layer(LayerId(1)).dielectric_er.unwrap() - sandwich).abs() < 1e-9);
    // Its loss tangent too, over the plies that give one (the third does not).
    let df = (0.1 * 0.02 + 0.7 * 0.01) / 0.8;
    assert!((st.layer(LayerId(1)).dielectric_df.unwrap() - df).abs() < 1e-9);
    // In1 and In2 sit on it; the other dielectrics give none, so that is what they see.
    // F.Cu sees only its own dielectric: the FR4 default.
    assert!((st.loss_tangent(LayerId(1)) - df).abs() < 1e-9);
    assert!((st.loss_tangent(LayerId(2)) - df).abs() < 1e-9);
    assert_eq!(st.loss_tangent(LayerId(0)), router_core::loss::DEFAULT_DF);
    // In2's only plane is In1 (B.Cu is a signal layer): an embedded microstrip under
    // 0.2 mm of εr 4.5 and B.Cu's side, so εeff is below both dielectrics but well above
    // a bare microstrip's.
    let eff = st.layer(LayerId(2)).dk_eff.unwrap();
    assert!(eff > 3.5 && eff < sandwich, "{eff}");
    let all = (0.2 * 4.5 + 0.2 * 4.0 + 0.7 * 4.6 + 0.2 * 4.5) / 1.3;
    assert!((st.via_dk() - all).abs() < 1e-9);
    // In1 → In2 is now a 0.935 mm barrel, not the first ply's 0.1 mm.
    assert_eq!(st.layer_z(LayerId(2)) - st.layer_z(LayerId(1)), 935 * UM);
}

#[test]
fn footprints_pads_and_holes() {
    let kb = load("mini.kicad_pcb");
    let b = &kb.board;
    let pad = |refdes: &str, pin: &str| b.pad(b.pad_by_pin(refdes, pin).unwrap());
    // R1 at (110, 105) rotated 90°: pad 1 (local −0.5, 0) lands below the origin in KiCad's
    // frame, pad 2 above it.
    assert_eq!(pad("R1", "1").position, kc(110.0, 105.5));
    assert_eq!(pad("R1", "2").position, kc(110.0, 104.5));
    // The 0.6 × 0.5 pad, absolute angle 90°, is taller than wide.
    let bb = pad("R1", "1").shapes[0].1.bbox();
    assert_eq!((bb.width(), bb.height()), (500 * UM, 600 * UM));
    // J1 at (120, 110) rotated −30°: pad 2 (local 0, 2.54) swings down and left.
    let p2 = pad("J1", "2").position;
    assert!((p2.x - kc(118.73, 0.0).x).abs() <= 1 && (p2.y - kc(0.0, 112.199_704).y).abs() <= 1, "{p2:?}");
    // Through-hole pads are on every copper layer, with their drill.
    assert_eq!(pad("J1", "1").layers.count(), 4);
    assert_eq!(pad("J1", "1").drill, Some(MM));
    // The NPTH hole, the board cutout and the rule area are keepouts; the edge ring is not.
    let kinds: Vec<_> = b.keepouts().map(|(_, k)| (k.name.clone().unwrap_or_default(), k.kind)).collect();
    assert_eq!(kinds.len(), 3, "{kinds:?}");
    assert!(kinds.contains(&("NO_TRACKS".into(), KeepoutKind::Track)));
    assert!(kinds.iter().any(|(n, _)| n.contains("hole")));
    assert!(kinds.iter().any(|(n, _)| n.contains("cutout")));
    // The custom pad is the convex hull of its anchor and primitives (0.8 mm wide).
    let custom = pad("U1", "2").shapes[0].1.bbox();
    assert_eq!(custom.width(), 800 * UM);
    // Courtyard from F.CrtYd.
    let r1 = b.component(b.component_by_refdes("R1").unwrap());
    assert!(r1.courtyard.is_some());
}

#[test]
fn outline_routing_zones_and_links() {
    let kb = load("mini.kicad_pcb");
    let b = &kb.board;
    // Outline: lines plus a rounded corner (arc), y flipped.
    let bb = b.outline().bbox();
    assert_eq!((bb.min, bb.max), (kc(100.0, 125.0), kc(130.0, 100.0)));
    assert!(b.outline().len() > 6, "the arc is a polyline");
    // Existing routing: the segment, the arc as a polyline (locked), the via.
    assert_eq!((kb.original_tracks, kb.original_vias), (2, 1));
    let sig = b.net_by_name("SIG").unwrap();
    let tracks: Vec<_> = b.tracks().filter(|(_, t)| t.net == sig).map(|(_, t)| t.clone()).collect();
    assert!(tracks.len() > 3);
    assert!(tracks.iter().any(|t| t.fixed == FixedState::UserFixed), "the arc was locked");
    // The arc's chords are known as such, and the angle-grid rules leave them alone.
    assert_eq!(b.arc_tracks.len(), tracks.len() - 1, "every piece but the straight segment");
    let angled = router_core::drc::check(b)
        .warnings
        .iter()
        .filter(|w| {
            matches!(w.kind, router_core::drc::ViolationKind::AngleGrid | router_core::drc::ViolationKind::AngleDrift)
        })
        .count();
    assert_eq!(angled, 0);
    assert_eq!(b.vias().count(), 1);
    // Zones: the In1 plane and the pour on both outer layers.
    let zones: Vec<_> = b.zones().map(|(_, z)| (z.name.clone().unwrap(), z.layer)).collect();
    assert_eq!(zones.len(), 3, "{zones:?}");
    assert!(zones.contains(&("GND_PLANE".into(), LayerId(1))));
    // U1's pads 1 and 6 are linked inside the part: USB is complete without copper.
    let rn = ratsnest(b);
    let open: Vec<_> = rn.airwires.iter().map(|a| b.net(a.net).name.clone()).collect();
    assert!(!open.contains(&"USB".to_owned()), "{open:?}");
    // Nothing the file placed violates the rules.
    let report = drc::check(b);
    assert!(report.is_clean(), "{:#?}", report.violations);
}

#[test]
fn kicad9_syntax_reads_the_same_board() {
    let a = load("mini.kicad_pcb");
    let b = load("mini_v9.kicad_pcb");
    assert_eq!(a.board.stats(), b.board.stats());
    assert_eq!(b.context.net_codes.get("GND"), Some(&2));
    assert!(a.context.net_codes.is_empty(), "KiCad 10 references nets by name");
    let nets = |k: &KicadBoard| {
        let mut v: Vec<_> = k.board.nets().map(|(_, n)| (n.name.clone(), n.pads.len())).collect();
        v.sort();
        v
    };
    assert_eq!(nets(&a), nets(&b));
}

#[test]
fn strip_routing_drops_unlocked_tracks_and_vias_only() {
    let strip = KicadOptions { strip_routing: true, ..KicadOptions::default() };
    let kb = read_kicad_file(fixture("mini.kicad_pcb"), &strip).unwrap();
    assert_eq!((kb.original_tracks, kb.original_vias), (2, 1));
    // The plain segment and via go; the locked arc stays, still locked.
    assert_eq!(kb.board.vias().count(), 0);
    assert!(kb.board.tracks().count() > 0, "the locked arc survives the strip");
    assert!(kb.board.tracks().all(|(_, t)| t.fixed == FixedState::UserFixed));

    // A locked via survives too.
    let src = std::fs::read_to_string(fixture("mini.kicad_pcb")).unwrap();
    let src = src
        .replace("(layers \"F.Cu\" \"B.Cu\") (net \"SIG\"))", "(layers \"F.Cu\" \"B.Cu\") (net \"SIG\") (locked yes))");
    let pro = std::fs::read_to_string(fixture("mini.kicad_pro")).unwrap();
    let kb = router_dsn::read_kicad(&src, Some(&pro), &strip).unwrap();
    assert_eq!(kb.board.vias().count(), 1);
    assert!(kb.board.vias().all(|(_, v)| v.fixed == FixedState::UserFixed));
    // Unless locked copper is stripped too.
    let all = KicadOptions { strip_routing: true, strip_locked: true, ..KicadOptions::default() };
    let kb = router_dsn::read_kicad(&src, Some(&pro), &all).unwrap();
    assert_eq!((kb.board.vias().count(), kb.board.tracks().count()), (0, 0));
}

/// A class via below a board-wide via rule is enlarged for routing, with a warning, and
/// the fab minimums DRC checks are raised to match.
#[test]
fn class_vias_meet_the_custom_via_minimums() {
    let src = std::fs::read_to_string(fixture("mini.kicad_pcb")).unwrap();
    let pro = std::fs::read_to_string(fixture("mini.kicad_pro")).unwrap();
    let dru = "(version 1)\n(rule \"via\" (constraint via_diameter (min 0.9mm)))\n(rule \"hole\" (constraint hole_size (min 0.45mm)))\n";
    let kb = router_dsn::read_kicad_with_rules(&src, Some(&pro), Some(dru), &KicadOptions::default()).unwrap();
    let b = &kb.board;
    assert_eq!((b.rules.limits.min_via_pad, b.rules.limits.min_via_drill), (900 * UM, 450 * UM));
    for (_, class) in b.rules.classes() {
        let ps = b.padstack(class.via_padstack.expect("a class via"));
        let d = ps.shapes.iter().map(|(_, s)| s.bbox().width()).max().unwrap();
        assert!(d >= 900 * UM && ps.drill.unwrap() >= 450 * UM, "{}: {d} / {:?}", class.name, ps.drill);
    }
    assert!(kb.warnings.iter().any(|w| w.message.contains("below the board's via minimums")), "{:?}", kb.warnings);
}

#[test]
fn written_board_reads_back_identically() {
    use router_dsn::write_kicad;
    for name in ["mini.kicad_pcb", "mini_v9.kicad_pcb"] {
        let path = fixture(name);
        let src = std::fs::read_to_string(&path).unwrap();
        let kb = load(name);
        // Nothing changed: every source item is kept as it was (arc and UUIDs included).
        let w = write_kicad(&kb.board, &kb.context, &src).unwrap();
        assert_eq!((w.replaced, w.segments, w.vias), (0, 0, 0), "{name}");
        assert_eq!(w.text.trim_end(), src.trim_end(), "{name}: an unchanged board writes the source back");
        // One track moved: only it is dropped, and the board's copper for it is written new
        // in the file's net syntax; the rest stays byte for byte.
        let mut moved = kb.board.clone();
        let (tid, t) = moved
            .tracks()
            .find(|(_, t)| t.fixed == FixedState::Unfixed)
            .map(|(id, t)| (id, t.clone()))
            .expect("an unlocked segment");
        moved.remove_track(tid);
        moved.add_track(t.net, t.layer, t.seg.a, t.seg.b, t.width + 10_000, t.fixed).unwrap();
        let w = write_kicad(&moved, &kb.context, &src).unwrap();
        assert_eq!((w.replaced, w.segments, w.vias), (1, 1, 0), "{name}");
        assert!(w.text.contains("(footprint \"Resistor_SMD:R_0402\""));
        if name.contains("v9") {
            assert!(w.text.contains("(net 1)") && !w.text.contains("(net \"SIG\")\n\t\t(uuid"));
        } else {
            assert!(w.text.contains("(net \"SIG\")"));
        }
        let kb = router_dsn::KicadBoard { board: moved, ..kb };
        let back = router_dsn::read_kicad(
            &w.text,
            Some(&std::fs::read_to_string(path.with_extension("kicad_pro")).unwrap()),
            &KicadOptions::default(),
        )
        .unwrap();
        assert_eq!(back.board.stats(), kb.board.stats(), "{name}");
        let pos = |b: &router_core::Board| {
            let mut v: Vec<_> = b.tracks().map(|(_, t)| (t.seg.a, t.seg.b, t.width, t.layer, t.fixed)).collect();
            v.sort_by_key(|x| (x.0.x, x.0.y, x.1.x, x.1.y));
            v
        };
        assert_eq!(pos(&back.board), pos(&kb.board), "geometry, widths, layers and locks survive");
        assert!(drc::check(&back.board).is_clean());
    }
}

/// Areas without pours laid on the board are added to the file as rule areas that forbid only
/// pours: the rest stays byte for byte, they read back as they were, a second write adds none
/// again and a later one gets an id of its own.
#[test]
fn areas_without_pours_are_written_as_rule_areas() {
    use router_core::{LayerId, LayerSet, Polygon, Rect};
    use router_dsn::{read_kicad, write_kicad};
    for name in ["mini.kicad_pcb", "mini_v9.kicad_pcb"] {
        let src = std::fs::read_to_string(fixture(name)).unwrap();
        let mut kb = load(name);
        let had = kb.board.pour_keepouts.len();
        let area = |x: f64| Polygon::from_rect(&Rect::new(kc(x, 6.0), kc(x + 1.0, 5.0)));
        kb.board.add_pour_area("NO_POUR_SLIVER_1", area(5.0), LayerSet::single(LayerId(0))).unwrap();
        let once = write_kicad(&kb.board, &kb.context, &src).unwrap().text;
        let body = src.trim_end().strip_suffix(')').unwrap().trim_end();
        let added = once.strip_prefix(body).expect("the source as it was");
        assert_eq!(added.matches("(copperpour not_allowed)").count(), 1);
        assert_eq!(added.matches("(net 0)").count(), usize::from(name.contains("v9")));
        let pro = std::fs::read_to_string(fixture(name).with_extension("kicad_pro")).unwrap();
        let mut back = read_kicad(&once, Some(&pro), &KicadOptions::default()).unwrap();
        assert_eq!(back.board.pour_keepouts.len(), had + 1);
        let (a, b) = (back.board.pour_keepouts.last().unwrap(), kb.board.pour_keepouts.last().unwrap());
        assert_eq!((&a.name, &a.layers, a.shape.bbox()), (&b.name, &b.layers, b.shape.bbox()));
        assert_eq!(write_kicad(&back.board, &back.context, &once).unwrap().text.trim_end(), once.trim_end());
        back.board.add_pour_area("NO_POUR_SLIVER_2", area(7.0), LayerSet::single(LayerId(0))).unwrap();
        let twice = write_kicad(&back.board, &back.context, &once).unwrap().text;
        assert_eq!(twice.matches("0e000001-0000-4000-8000-000000000001").count(), 1);
        assert_eq!(twice.matches("0e000001-0000-4000-8000-000000000002").count(), 1);
    }
}

/// A via that asks for teardrops keeps asking after a re-route (its class carries it to
/// every written via of its nets), and the source's teardrop zones, built for the old
/// tracks, are dropped (KiCad rebuilds them on refill).
#[test]
fn teardrop_intent_survives_a_reroute_and_old_teardrop_zones_go() {
    use router_dsn::write_kicad;
    let src = std::fs::read_to_string(fixture("mini.kicad_pcb")).unwrap().replace(
        "(layers \"F.Cu\" \"B.Cu\") (net \"SIG\"))",
        "(layers \"F.Cu\" \"B.Cu\") (net \"SIG\") (teardrops (best_length_ratio 0.5) (max_length 1) (best_width_ratio 1) (max_width 2) (curved_edges no) (filter_ratio 0.9) (enabled yes) (allow_two_segments yes) (prefer_zone_connections yes)))\n\t(zone (net \"SIG\") (layer \"F.Cu\") (attr (teardrop (type padvia))) (polygon (pts (xy 116 107) (xy 118 107) (xy 118 108) (xy 116 108))))",
    );
    assert!(src.contains("(teardrop (type padvia))"));
    let pro = std::fs::read_to_string(fixture("mini.kicad_pro")).unwrap();
    let kb = router_dsn::read_kicad(&src, Some(&pro), &KicadOptions::default()).unwrap();
    let sig = kb.board.net_by_name("SIG").unwrap();
    assert_eq!(kb.board.rules.class(kb.board.net(sig).class).teardrops, Some(true));
    let w = write_kicad(&kb.board, &kb.context, &src).unwrap();
    assert!(!w.text.contains("(teardrop (type padvia))"), "old teardrop zone kept");
    assert_eq!(w.text.matches("(enabled yes)").count(), kb.board.vias().count());
}

/// A `signal` inner layer under one board-sized zone, with no tracks while other layers
/// have some, is a reference plane the design keeps whole: `infer_planes` takes it as one.
#[test]
fn zone_covered_inner_layers_can_be_taken_as_planes() {
    let text = std::fs::read_to_string(fixture("mini.kicad_pcb"))
        .unwrap()
        .replace("(4 \"In1.Cu\" power)", "(4 \"In1.Cu\" signal)")
        .replace(
            "(name \"GND_PLANE\") (polygon (pts (xy 101 101) (xy 129 101) (xy 129 124) (xy 101 124)))",
            "(name \"GND_PLANE\") (polygon (pts (xy 0 0) (xy 300 0) (xy 300 300) (xy 0 300)))",
        );
    let kinds = |opts: &KicadOptions| {
        let kb = router_dsn::read_kicad(&text, None, opts).unwrap();
        let st = kb.board.stackup();
        let warned = kb.warnings.iter().any(|w| w.message.contains("taken as a GND plane"));
        (st.ids().map(|l| (st.layer(l).kind, st.layer(l).plane_net.clone())).collect::<Vec<_>>(), warned)
    };
    use router_core::layer::LayerKind::{Plane, Signal};
    // Default: every signal layer stays routable.
    let (plain, warned) = kinds(&KicadOptions::default());
    assert_eq!(plain.iter().map(|k| k.0).collect::<Vec<_>>(), [Signal, Signal, Signal, Signal]);
    assert!(!warned);
    // Inferred: In1 (zone, no tracks) becomes a GND plane; In2 (no board-sized zone) stays.
    let (inferred, warned) = kinds(&KicadOptions { infer_planes: true, ..KicadOptions::default() });
    assert_eq!(inferred[1], (Plane, Some("GND".to_owned())));
    assert_eq!(inferred[2].0, Signal);
    assert!(warned);
    // A stripped read infers from the design's tracks all the same.
    let (stripped, _) = kinds(&KicadOptions { infer_planes: true, strip_routing: true, ..KicadOptions::default() });
    assert_eq!(stripped[1].0, Plane);
}

/// KiCad stores a zone's cut-outs as further polygons after the outline. They are read as
/// holes of the zone, and a rule area with a cut-out that is not the board-edge ring
/// becomes a keepout with a hole instead of being skipped.
#[test]
fn zone_and_rule_area_cut_outs_are_read() {
    let text = std::fs::read_to_string(fixture("mini.kicad_pcb"))
        .unwrap()
        .replace(
            "(name \"GND_POUR\") (priority 1) (polygon (pts (xy 101 118) (xy 112 118) (xy 112 124) (xy 101 124)))",
            "(name \"GND_POUR\") (priority 1) (polygon (pts (xy 101 118) (xy 112 118) (xy 112 124) (xy 101 124))) \
             (polygon (pts (xy 104 120) (xy 108 120) (xy 108 122) (xy 104 122)))",
        )
        .replace(
            "(polygon (pts (xy 122 120) (xy 126 120) (xy 126 123) (xy 122 123))))",
            "(polygon (pts (xy 122 120) (xy 126 120) (xy 126 123) (xy 122 123))) \
             (polygon (pts (xy 123 121) (xy 125 121) (xy 125 122) (xy 123 122))))",
        );
    let kb = router_dsn::read_kicad(&text, None, &KicadOptions::default()).unwrap();
    let b = &kb.board;
    // The pour is on two layers: both zones carry the cut-out.
    let pours: Vec<_> = b.zones().filter(|(_, z)| z.name.as_deref() == Some("GND_POUR")).collect();
    assert_eq!(pours.len(), 2);
    for (_, z) in &pours {
        assert_eq!(z.holes.len(), 1);
        assert_eq!(z.holes[0].bbox(), router_core::Rect::new(kc(104.0, 122.0), kc(108.0, 120.0)));
    }
    let area = b.copper_areas().into_iter().find(|a| a.zone == Some(pours[0].0)).unwrap();
    assert!(area.contains(kc(102.0, 119.0)) && !area.contains(kc(106.0, 121.0)));
    // The plane zone has none.
    assert!(b.zones().filter(|(_, z)| z.name.as_deref() == Some("GND_PLANE")).all(|(_, z)| z.holes.is_empty()));
    // The holed rule area is a keepout with a hole, and no longer a "skipped" warning.
    let (_, ko) = b.keepouts().find(|(_, k)| k.name.as_deref() == Some("NO_TRACKS")).expect("keepout");
    assert_eq!(ko.holes.len(), 1);
    let track = |a: Point, c: Point| router_core::Shape::track(a, c, 100 * UM);
    assert!(ko.blocks(&track(kc(122.2, 120.3), kc(122.6, 120.3))));
    assert!(!ko.blocks(&track(kc(123.5, 121.5), kc(124.5, 121.5))));
    assert!(!kb.warnings.iter().any(|w| w.message.contains("with holes skipped")));
    // The edge ring is still an edge clearance, not a keepout.
    assert!(b.keepouts().all(|(_, k)| k.name.as_deref() != Some("EDGE_KEEPOUT")));
}

#[test]
fn pad_scoped_clearance_rule_becomes_a_ring_only_other_nets_must_keep_out_of() {
    use router_core::board::ProbeKind;
    use router_core::{ItemRef, Shape};
    let src = std::fs::read_to_string(fixture("mini.kicad_pcb")).unwrap();
    let pro = std::fs::read_to_string(fixture("mini.kicad_pro")).unwrap();
    let dru = r#"(version 1)
(rule "line side" (layer "F.Cu")
	(condition "A.memberOfFootprint('J1') && A.Type == 'Pad' && (A.Pad_Number == '1' || A.Pad_Number == '7')")
	(constraint clearance (min 2.0mm)))"#;
    let kb = router_dsn::read_kicad_with_rules(&src, Some(&pro), Some(dru), &KicadOptions::default()).unwrap();
    let b = &kb.board;
    let rings: Vec<_> =
        b.keepouts().filter(|(_, k)| k.name.as_deref().is_some_and(|n| n.starts_with("line side"))).collect();
    assert_eq!(rings.len(), 1, "J1-1 on F.Cu only");
    let (kid, ring) = rings[0];
    let pad = b.pad(b.pad_by_pin("J1", "1").unwrap());
    assert_eq!(ring.net, pad.net);
    assert_eq!(ring.layers.iter().collect::<Vec<_>>(), [LayerId(0)]);
    // A GND track 1 mm from the pad edge is blocked; a SIG (own-net) track is not; on B.Cu
    // the rule does not apply.
    let at = pad.position;
    let gnd = b.net_by_name("GND");
    let track =
        Shape::track(Point::new(at.x + 1_850 * UM, at.y - MM), Point::new(at.x + 1_850 * UM, at.y + MM), 100 * UM);
    assert!(b.clearance_conflicts(&track, LayerId(0), gnd, ProbeKind::Track).contains(&ItemRef::Keepout(kid)));
    assert!(!b.clearance_conflicts(&track, LayerId(0), pad.net, ProbeKind::Track).contains(&ItemRef::Keepout(kid)));
    assert!(!b.clearance_conflicts(&track, LayerId(3), gnd, ProbeKind::Track).contains(&ItemRef::Keepout(kid)));
}

#[test]
fn sidecar_neckdown_marks_named_courtyards() {
    let mut kb = load("mini.kicad_pcb");
    let toml = "[board]\nmin_hole_to_hole_nm = 250000\n[neckdown]\ncomponents = [\"R*\", \"J1\", \"Q9\"]\nclearance_nm = 90000\n";
    let applied = router_dsn::Constraints::from_toml(toml).unwrap().apply(&mut kb.board);
    let b = &kb.board;
    let nd = b.rules.neckdown.expect("neck-down rule set");
    assert_eq!(nd.clearance, 90 * UM);
    assert_eq!(b.rules.limits.min_hole_to_hole, 250 * UM);
    let r1 = b.components().find(|(_, c)| c.refdes == "R1").unwrap().1;
    assert!(r1.neckdown, "R1 has a courtyard");
    let msgs: Vec<&str> = applied.warnings.iter().map(|w| w.message.as_str()).collect();
    assert!(msgs.iter().any(|m| m.contains("J1 has no courtyard")), "{msgs:?}");
    assert!(msgs.iter().any(|m| m.contains("`Q9`")), "{msgs:?}");
    // Inside R1's courtyard the clearance between two nets relaxes to the neck-down one.
    let (sig, gnd) = (b.net_by_name("SIG"), b.net_by_name("GND"));
    let at = b.pad(b.pad_by_pin("R1", "1").unwrap()).position;
    assert_eq!(b.effective_clearance(LayerId(0), sig, gnd, at, at), 120 * UM, "never below the fab minimum");
}

#[test]
fn sidecar_impedance_targets_size_widths_and_gaps_per_layer() {
    use router_core::impedance::LayerGeometry;
    let toml = "[net_classes.Default]\nimpedance_ohm = 50\ndiff_impedance_ohm = 90\n\
                [net_classes.Default.layers.\"B.Cu\"]\ntrace_width_nm = 250000\n";
    // As designed, B.Cu's nearest plane is In1, 1.2 mm away through In2 (a signal layer);
    // with In2 a plane too, both outer layers are microstrip over 0.2 mm.
    let mut kb = load("mini.kicad_pcb");
    kb.board.stackup_mut().layer_mut(LayerId(2)).kind = LayerKind::Plane;
    let applied = router_dsn::Constraints::from_toml(toml).unwrap().apply(&mut kb.board);
    let b = &kb.board;
    let class = b.rules.class(b.rules.default_class());
    assert_eq!((class.impedance, class.diff_impedance), (Some(50.0), Some(90.0)));
    let rows: Vec<_> = applied.impedance.iter().map(|r| r.layer.as_str()).collect();
    assert_eq!(rows, ["F.Cu", "B.Cu"], "routable layers only");
    for row in &applied.impedance {
        let l = b.stackup().by_name(&row.layer).unwrap();
        let rule = class.rule(l);
        assert_eq!((rule.trace_width, rule.diff_pair_gap), (row.trace_width, row.diff_pair_gap));
        assert!((row.z_diff.unwrap() - 90.0).abs() < 1.5, "{row:?}");
        // The rule really has that impedance on that layer.
        let g = LayerGeometry::of(b.stackup(), l).unwrap();
        let p = g.pair(rule.trace_width, rule.diff_pair_gap.unwrap()).unwrap();
        assert!((p.z_diff - row.z_diff.unwrap()).abs() < 1e-6);
    }
    let row = |n: &str| applied.impedance.iter().find(|r| r.layer == n).unwrap();
    assert!((row("F.Cu").z0 - 50.0).abs() < 0.75, "{:?}", row("F.Cu"));
    // The width given for B.Cu is kept (narrower than F.Cu's 50 Ω width on the same
    // dielectric, so above 50 Ω); only the gap is solved there.
    assert_eq!(row("B.Cu").trace_width, 250 * UM);
    assert!(row("F.Cu").trace_width > 250 * UM && row("B.Cu").z0 > 52.0, "{:?}", row("B.Cu"));
}

#[test]
fn impedance_targets_without_dielectric_data_warn() {
    let mut kb = load("mini.kicad_pcb");
    let mut st = kb.board.stackup().clone();
    for l in st.ids().collect::<Vec<_>>() {
        st.layer_mut(l).dielectric_er = None;
    }
    *kb.board.stackup_mut() = st;
    let toml = "[net_classes.Default]\nimpedance_ohm = 50\n";
    let applied = router_dsn::Constraints::from_toml(toml).unwrap().apply(&mut kb.board);
    assert!(applied.impedance.is_empty());
    let msgs: Vec<&str> = applied.warnings.iter().map(|w| w.message.as_str()).collect();
    assert!(msgs.iter().any(|m| m.contains("impedance targets not solved on F.Cu, In2.Cu, B.Cu")), "{msgs:?}");
    // Out-of-range targets are rejected when the sidecar is parsed.
    assert!(router_dsn::Constraints::from_toml("[net_classes.X]\nimpedance_ohm = 0\n").is_err());
}

/// A class with a rise time is sized at its knee frequency, where FR4's Dk is lower: the
/// same 50 Ω takes a wider trace than at the 1 GHz the εr is quoted at.
#[test]
fn impedance_is_sized_at_the_knee_frequency() {
    use router_core::impedance::LayerGeometry;
    let mut kb = load("mini.kicad_pcb");
    let quoted = LayerGeometry::of(kb.board.stackup(), LayerId(0)).unwrap().width_for(50.0, 1_000).unwrap();
    let toml = "[net_classes.Default]\nimpedance_ohm = 50\nrise_time_ps = 35\n";
    let applied = router_dsn::Constraints::from_toml(toml).unwrap().apply(&mut kb.board);
    let row = applied.impedance.iter().find(|r| r.class == "Default" && r.layer == "F.Cu").unwrap();
    assert!(row.trace_width > quoted, "{} vs {quoted}", row.trace_width);
    assert!((row.z0 - 50.0).abs() < 1.0, "{}", row.z0);
    assert!(router_dsn::Constraints::from_toml("[stackup]\ndk_frequency_ghz = 0\n").is_err());
}

#[test]
fn sidecar_current_widens_classes_and_sets_their_minimum() {
    let mut kb = load("mini.kicad_pcb");
    let toml = "[net_classes.Ground]\ncurrent_a = 3.0\nmin_trace_width_nm = 200000\n";
    let applied = router_dsn::Constraints::from_toml(toml).unwrap().apply(&mut kb.board);
    let b = &kb.board;
    let g = b.rules.class(b.rules.class_by_name("Ground").unwrap());
    assert_eq!((g.current_a, g.min_trace_width), (Some(3.0), Some(200 * UM)));
    // 3 A at 10 °C on 35 µm: ≈1.37 mm outside, more inside (IPC-2221).
    let (top, in2) = (g.rule(LayerId(0)).trace_width, g.rule(LayerId(2)).trace_width);
    assert!((top - 1_366 * UM).abs() < 15 * UM, "{top}");
    assert!(in2 > 2 * top, "{in2}");
    let msgs: Vec<&str> = applied.warnings.iter().map(|w| w.message.as_str()).collect();
    assert!(msgs.iter().any(|m| m.contains("`Ground` on F.Cu: widened from 400 µm")), "{msgs:?}");
    // The fallback width never drops below what the current needs.
    assert_eq!(g.narrow_width(b.stackup(), LayerId(0), &b.rules.limits), top);
    assert!(router_dsn::Constraints::from_toml("[net_classes.X]\ncurrent_a = -1\n").is_err());
}

#[test]
fn etch_tolerance_sizes_current_widths_for_the_least_material_trace() {
    let width = |toml: &str| {
        let mut kb = read_kicad_file(fixture("mini.kicad_pcb"), &KicadOptions::default()).unwrap();
        router_dsn::Constraints::from_toml(toml).unwrap().apply(&mut kb.board);
        let b = &kb.board;
        let class = b.rules.class(b.rules.class_by_name("Ground").unwrap());
        class.rule(LayerId(0)).trace_width
    };
    let plain = width("[net_classes.Ground]\ncurrent_a = 3.0\n");
    let etched = width("[board]\netch_tolerance = 0.2\n[net_classes.Ground]\ncurrent_a = 3.0\n");
    // Drawn 1 / 0.8 wider, to the micrometre.
    assert!((etched as f64 - plain as f64 / 0.8).abs() <= 2000.0, "{plain} {etched}");
    assert!(router_dsn::Constraints::from_toml("[board]\netch_tolerance = 0.9\n").is_err());
}

#[test]
fn sidecar_loss_budgets_and_loss_tangents() {
    let mut kb = read_kicad_file(fixture("mini.kicad_pcb"), &KicadOptions::default()).unwrap();
    let toml = "[net_classes.Ground]\nloss_budget_db = 8.0\nloss_frequency_ghz = 2.5\nrise_time_ps = 150\n\
                [[stackup.layers]]\nname = \"F.Cu\"\ndielectric_df = 0.004\n";
    router_dsn::Constraints::from_toml(toml).unwrap().apply(&mut kb.board);
    let b = &kb.board;
    let g = b.rules.class(b.rules.class_by_name("Ground").unwrap());
    assert_eq!((g.loss_budget_db, g.loss_frequency_ghz, g.rise_time_ps), (Some(8.0), Some(2.5), Some(150.0)));
    assert!(router_dsn::Constraints::from_toml("[net_classes.X]\nrise_time_ps = 0\n").is_err());
    let toml =
        "[stackup]\ncopper_roughness_um = 1.5\n[net_classes.Ground]\nloss_fixed_db = 2.0\nloss_per_via_db = 0.1\n";
    router_dsn::Constraints::from_toml(toml).unwrap().apply(&mut kb.board);
    let g = kb.board.rules.class(kb.board.rules.class_by_name("Ground").unwrap());
    assert_eq!((g.loss_fixed_db, g.loss_per_via_db), (Some(2.0), Some(0.1)));
    assert_eq!(kb.board.stackup().copper_roughness_um(), Some(1.5));
    assert!(router_dsn::Constraints::from_toml("[net_classes.X]\nloss_per_via_db = -1.0\n").is_err());
    let b = &kb.board;
    assert_eq!(b.stackup().loss_tangent(LayerId(0)), 0.004);
    // A budget needs its frequency, and the other way round.
    assert!(router_dsn::Constraints::from_toml("[net_classes.X]\nloss_budget_db = 8.0\n").is_err());
    assert!(router_dsn::Constraints::from_toml("[net_classes.X]\nloss_frequency_ghz = 2.0\n").is_err());
    assert!(router_dsn::Constraints::from_toml("[[stackup.layers]]\nname = \"F.Cu\"\ndielectric_df = 1.5\n").is_err());
}

/// Zones keep their thermal-relief settings (KiCad defaults when absent), and pads their
/// own `zone_connect` / spoke width.
#[test]
fn zone_and_pad_thermal_settings_are_read() {
    use router_core::board::ZoneConnection;
    let text = std::fs::read_to_string(fixture("mini.kicad_pcb")).unwrap().replace("\r\n", "\n");
    let text = text
        .replace(
            "(name \"GND_POUR\") (priority 1)",
            "(name \"GND_POUR\") (priority 1) (connect_pads thru_hole_only (clearance 0.3)) \
             (fill yes (thermal_gap 0.4) (thermal_bridge_width 0.3))",
        )
        .replace(
            "(drill 1.0) (layers \"*.Cu\" \"*.Mask\") (net \"GND\"))",
            "(drill 1.0) (layers \"*.Cu\" \"*.Mask\") (net \"GND\") (zone_connect 2) (thermal_bridge_width 0.6))",
        );
    let kb = router_dsn::kicad::read_kicad(&text, None, &KicadOptions::default()).unwrap();
    let b = &kb.board;
    let thermal = |name: &str| b.zones().find(|(_, z)| z.name.as_deref() == Some(name)).unwrap().1.thermal.unwrap();
    let pour = thermal("GND_POUR");
    assert_eq!((pour.connection, pour.spoke_width, pour.gap), (ZoneConnection::ThroughHoleThermal, 300 * UM, 400 * UM));
    let plane = thermal("GND_PLANE");
    assert_eq!((plane.connection, plane.spoke_width, plane.gap), (ZoneConnection::Thermal, 500 * UM, 500 * UM));
    let pad = b.pads().find(|(_, p)| p.drill.is_some() && p.net.is_some_and(|n| b.net(n).name == "GND")).unwrap().1;
    assert_eq!(pad.thermal.connection, Some(ZoneConnection::Solid));
    assert_eq!(pad.thermal.spoke_width, Some(600 * UM));
    // The zone's own clearance: the void around another net's item is at least it.
    let zone = |name: &str| b.zones().find(|(_, z)| z.name.as_deref() == Some(name)).unwrap();
    assert_eq!(zone("GND_POUR").1.clearance, Some(300 * UM));
    assert_eq!(zone("GND_PLANE").1.clearance, None);
    let (zid, z) = zone("GND_POUR");
    let area = b.copper_areas().into_iter().find(|a| a.zone == Some(zid)).unwrap();
    let other = b.pads().find(|(_, p)| p.net.is_some_and(|n| n != z.net)).unwrap().0;
    let item = router_core::ItemRef::Pad(other);
    assert_eq!(b.plane_void(&area, item), b.pour_clearance(area.layer, area.net, item).max(300 * UM));
    assert!(b.plane_void(&area, item) >= 300 * UM);
}

#[test]
fn sidecar_component_power() {
    let mut kb = read_kicad_file(fixture("mini.kicad_pcb"), &KicadOptions::default()).unwrap();
    let refs: Vec<String> = kb.board.components().map(|(_, c)| c.refdes.clone()).collect();
    let first = refs[0].clone();
    let toml = format!("[components.{first}]\npower_w = 1.5\n[components.NOPE9]\npower_w = 2\n");
    let applied = router_dsn::Constraints::from_toml(&toml).unwrap().apply(&mut kb.board);
    let b = &kb.board;
    let power = |r: &str| b.components().find(|(_, c)| c.refdes == r).unwrap().1.power_w;
    assert_eq!(power(&first), Some(1.5));
    assert!(refs[1..].iter().all(|r| power(r).is_none()));
    assert!(applied.warnings.iter().any(|w| w.to_string().contains("NOPE9")), "{:?}", applied.warnings);
    assert!(router_dsn::Constraints::from_toml("[components.U1]\npower_w = -1\n").is_err());
    assert!(router_dsn::Constraints::from_toml("[components.U1]\nwatts = 1\n").is_err());
}

/// Text on a copper layer is copper: its box becomes an obstacle, placed by the text's
/// justification and rotation, so nothing is routed through it.
#[test]
fn copper_layer_text_is_kept_clear() {
    let base = std::fs::read_to_string(fixture("mini.kicad_pcb")).unwrap();
    let with = |text: &str| {
        let src = base.replacen("(zone ", &format!("{text}\n\t(zone "), 1);
        router_dsn::read_kicad(&src, None, &KicadOptions::default()).unwrap().board
    };
    let before = load("mini.kicad_pcb").board.keepouts().count();
    // Centred, two lines of up to six characters at 1.5 mm: at least 9 x 4.8 mm around
    // the anchor, on B.Cu only.
    let b = with(
        r#"(gr_text "BOTTOM\nSIDE" (at 115 110) (layer "B.Cu") (effects (font (size 1.5 1.5) (thickness 0.3)) (justify mirror)))"#,
    );
    assert_eq!(b.keepouts().count(), before + 1);
    let (_, ko) = b.keepouts().find(|(_, k)| k.name.as_deref() == Some("text copper")).expect("text obstacle");
    let bottom = b.stackup().bottom();
    assert_eq!(ko.layers, router_core::LayerSet::single(bottom));
    let bb = ko.shape.bbox();
    assert!(bb.contains(kc(111.0, 108.0)) && bb.contains(kc(119.0, 112.0)), "{bb:?}");
    assert!(!bb.contains(kc(122.0, 110.0)) && !bb.contains(kc(115.0, 115.0)), "{bb:?}");
    // Left-justified and turned by 90 degrees: the text runs up the board from its anchor.
    let b = with(
        r#"(gr_text "TOP" (at 115 110 90) (layer "F.Cu") (effects (font (size 1 1) (thickness 0.15)) (justify left)))"#,
    );
    let (_, ko) = b.keepouts().find(|(_, k)| k.name.as_deref() == Some("text copper")).unwrap();
    let bb = ko.shape.bbox();
    assert!(
        bb.contains(kc(115.0, 108.0)) && !bb.contains(kc(115.0, 112.5)) && !bb.contains(kc(118.0, 109.0)),
        "{bb:?}"
    );
    // Silkscreen text is not copper.
    let b = with(r#"(gr_text "REV A" (at 115 110) (layer "F.SilkS") (effects (font (size 1 1) (thickness 0.15))))"#);
    assert_eq!(b.keepouts().count(), before);
}

/// A custom pad drawn as one polygon keeps its shape, concave or not: the two halves of
/// an open solder jumper interlock (an arrow head in a notch), and their convex hulls
/// would overlap and read as a short between the jumper's two nets.
#[test]
fn a_custom_pad_drawn_as_one_polygon_keeps_its_shape() {
    let base = std::fs::read_to_string(fixture("mini.kicad_pcb")).unwrap();
    let pad = |n: u8, x: f64, net: &str, pts: &str| {
        format!(
            r#"(pad "{n}" smd custom (at {x} 0) (size 0.3 0.3) (layers "B.Cu" "B.Mask") (net "{net}")
              (options (clearance outline) (anchor rect))
              (primitives (gr_poly (pts {pts}) (width 0) (fill yes))))"#
        )
    };
    let jumper = format!(
        r#"(footprint "Jumper:SolderJumper-2_Open_TrianglePad" (layer "B.Cu") (at 115 110)
            (property "Reference" "JP9" (at 0 1.8 0) (layer "B.SilkS"))
            {}
            {})"#,
        pad(1, -0.725, "JP_A", "(xy 1 0) (xy 0.5 -0.75) (xy -0.5 -0.75) (xy -0.5 0.75) (xy 0.5 0.75)"),
        pad(2, 0.725, "JP_B", "(xy 0.5 -0.75) (xy -0.65 -0.75) (xy -0.15 0) (xy -0.65 0.75) (xy 0.5 0.75)"),
    );
    let src = base.replacen("(zone ", &format!("{jumper}\n\t(zone "), 1);
    let kb = router_dsn::read_kicad(&src, None, &KicadOptions::default()).unwrap();
    let b = &kb.board;
    let jp = b.components().find(|(_, c)| c.refdes == "JP9").map(|(id, _)| id).expect("the jumper");
    let shape = |pin: &str| {
        let (_, p) = b.pads().find(|(_, p)| p.component == jp && p.pin == pin).unwrap();
        p.shapes[0].1.clone()
    };
    let (one, two) = (shape("1"), shape("2"));
    // The tip of pad 1 sits in pad 2's notch without touching it.
    assert!(!one.intersects(&two), "the halves of an open jumper do not touch");
    assert!(one.contains_point(kc(115.2, 110.0)) && !two.contains_point(kc(115.2, 110.0)));
    assert!(two.contains_point(kc(115.2, 110.6)), "pad 2 reaches around the tip");
    let report = router_core::drc::check(b);
    assert_eq!(report.count(router_core::drc::ViolationKind::Short), 0, "{:#?}", report.violations);
    assert!(!kb.warnings.iter().any(|w| w.message.contains("convex hull")), "{:?}", kb.warnings);
}

#[test]
fn via_fill_and_capping_are_read() {
    let text = std::fs::read_to_string(fixture("mini.kicad_pcb")).unwrap().replace("\r\n", "\n");
    let text = text.replace(
        "(layers \"F.Cu\" \"B.Cu\") (net \"SIG\"))",
        "(layers \"F.Cu\" \"B.Cu\") (net \"SIG\") (capping yes) (filling yes) (tenting (front no) (back yes)))",
    );
    let kb = router_dsn::kicad::read_kicad(&text, None, &KicadOptions::default()).unwrap();
    let b = &kb.board;
    let v = b.vias().map(|(_, v)| v).find(|v| b.net(v.net).name == "SIG").unwrap();
    assert_eq!((v.finish.filled, v.finish.capped), (Some(true), Some(true)));
    assert!(b.via_filled_and_capped(v));
    assert!(!b.rules.limits.vias_filled, "the board default is unfilled");
    assert_eq!((v.finish.tented_top, v.finish.tented_bottom), (Some(false), Some(true)));
    assert!(b.via_mask_open(v, true) && !b.via_mask_open(v, false));
}

#[test]
fn vias_drop_unused_inner_pads_when_asked() {
    let text = std::fs::read_to_string(fixture("mini.kicad_pcb")).unwrap().replace("\r\n", "\n");
    let text = text.replace(
        "(layers \"F.Cu\" \"B.Cu\") (net \"SIG\"))",
        "(layers \"F.Cu\" \"B.Cu\") (net \"SIG\") (remove_unused_layers yes) (keep_end_layers yes))",
    );
    let kb = router_dsn::kicad::read_kicad(&text, None, &KicadOptions::default()).unwrap();
    let b = &kb.board;
    let n = b.stackup().len();
    let (_, v) = b.vias().find(|(_, v)| b.net(v.net).name == "SIG").unwrap();
    // Nothing of SIG on the inner layers: every inner pad goes, the end layers stay.
    assert_eq!(v.pads_removed.iter().count(), n - 2);
    assert!(!v.pads_removed.contains(LayerId(0)) && !v.pads_removed.contains(LayerId(n as u8 - 1)));
    let out = router_dsn::kicad::write_kicad(b, &kb.context, &text).unwrap();
    assert!(out.text.contains("(remove_unused_layers yes)"), "written back");
}

#[test]
fn sidecar_bend_areas_keep_vias_out() {
    let mut kb = read_kicad_file(fixture("mini.kicad_pcb"), &KicadOptions::default()).unwrap();
    let toml = "[[bend_areas]]\nname = \"hinge\"\npoints_mm = [[102, -110], [128, -110], [128, -106], [102, -106]]\naxis_deg = 0\n";
    let applied = router_dsn::Constraints::from_toml(toml).unwrap().apply(&mut kb.board);
    assert!(applied.warnings.is_empty(), "{:?}", applied.warnings);
    let b = &kb.board;
    assert_eq!(b.bend_areas.len(), 1);
    let k = b.keepouts().find(|(_, k)| k.name.as_deref() == Some("hinge")).unwrap().1;
    assert_eq!(k.kind, router_core::board::KeepoutKind::Via);
    assert_eq!(k.shape.inflate, router_core::drc::BEND_HOLE_MARGIN);
    let bad = "[[bend_areas]]\npoints_mm = [[0, 0], [1, 1]]\n";
    let mut kb2 = read_kicad_file(fixture("mini.kicad_pcb"), &KicadOptions::default()).unwrap();
    assert_eq!(router_dsn::Constraints::from_toml(bad).unwrap().apply(&mut kb2.board).warnings.len(), 1);
}

#[test]
fn hatched_zones_are_read() {
    let text = std::fs::read_to_string(fixture("mini.kicad_pcb")).unwrap().replace("\r\n", "\n");
    let text = text.replace(
        "(name \"GND_PLANE\")",
        "(name \"GND_PLANE\") (fill yes (mode hatch) (hatch_thickness 0.3) (hatch_gap 0.6))",
    );
    let kb = router_dsn::kicad::read_kicad(&text, None, &KicadOptions::default()).unwrap();
    let hatched = |name: &str| kb.board.zones().find(|(_, z)| z.name.as_deref() == Some(name)).unwrap().1.hatched;
    assert!(hatched("GND_PLANE"));
    assert!(!hatched("GND_POUR"));
}

#[test]
fn sidecar_partitions_name_their_classes() {
    let mut kb = read_kicad_file(fixture("mini.kicad_pcb"), &KicadOptions::default()).unwrap();
    let toml = "[[partitions]]\nname = \"ANALOG\"\npoints_mm = [[100, -100], [115, -100], [115, -125], [100, -125]]\nclasses = [\"Ground\", \"NOPE\"]\n";
    let applied = router_dsn::Constraints::from_toml(toml).unwrap().apply(&mut kb.board);
    assert_eq!(applied.warnings.len(), 1, "{:?}", applied.warnings);
    let b = &kb.board;
    assert_eq!(b.partitions.len(), 1);
    assert_eq!(b.partitions[0].classes, vec![b.rules.class_by_name("Ground").unwrap()]);
}

#[test]
fn a_pad_clearance_override_becomes_a_ring_only_its_net_may_enter() {
    let src = std::fs::read_to_string(fixture("mini.kicad_pcb")).unwrap();
    let old = r#"(roundrect_rratio 0.25) (net "SIG"))"#;
    assert_eq!(src.matches(old).count(), 1);
    let pro = std::fs::read_to_string(fixture("mini.kicad_pro")).unwrap();
    let plain = router_dsn::read_kicad(&src, Some(&pro), &KicadOptions::default()).unwrap();
    let new = r#"(roundrect_rratio 0.25) (clearance 1) (net "SIG"))"#;
    let kb = router_dsn::read_kicad(&src.replace(old, new), Some(&pro), &KicadOptions::default()).unwrap();
    let rings: Vec<_> = kb
        .board
        .keepouts()
        .filter(|(_, k)| k.name.as_deref().is_some_and(|n| n.starts_with("pad clearance:")))
        .map(|(_, k)| k)
        .collect();
    assert_eq!(rings.len(), 1);
    assert_eq!(rings[0].kind, KeepoutKind::All);
    assert_eq!(rings[0].net, kb.board.net_by_name("SIG"));
    assert_eq!(kb.board.keepouts().count(), plain.board.keepouts().count() + 1);
}

/// A KiCad 9 padstack's per-layer clearance rings the pad on that layer only (`Inner`:
/// every inner layer), over the pad's own clearance.
#[test]
fn padstack_layer_clearances_ring_the_pad_on_their_layers() {
    let src = std::fs::read_to_string(fixture("mini.kicad_pcb")).unwrap();
    let old = r#"(drill 1.0) (layers "*.Cu" "*.Mask") (net "SIG"))"#;
    assert_eq!(src.matches(old).count(), 1);
    let pro = std::fs::read_to_string(fixture("mini.kicad_pro")).unwrap();
    let rings = |padstack: &str| {
        let new = format!(r#"(drill 1.0) (layers "*.Cu" "*.Mask") (net "SIG") {padstack})"#);
        let kb = router_dsn::read_kicad(&src.replace(old, &new), Some(&pro), &KicadOptions::default()).unwrap();
        let st = kb.board.stackup().clone();
        let mut out: Vec<(String, router_core::units::Coord)> = kb
            .board
            .keepouts()
            .filter(|(_, k)| k.name.as_deref().is_some_and(|n| n.starts_with("pad clearance:")))
            .map(|(_, k)| (st.layer(k.layers.iter().next().unwrap()).name.clone(), k.shape.inflate))
            .collect();
        out.sort();
        out
    };
    let custom = rings(r#"(padstack (mode custom) (layer "In2.Cu" (clearance 0.8)))"#);
    assert_eq!(custom.len(), 1, "{custom:?}");
    assert_eq!(custom[0].0, "In2.Cu");
    let inner = rings(r#"(padstack (mode front_inner_back) (layer "Inner" (clearance 0.8)))"#);
    assert_eq!(inner.iter().map(|r| r.0.as_str()).collect::<Vec<_>>(), ["In1.Cu", "In2.Cu"]);
    assert_eq!(inner[0].1, inner[1].1);
}

/// A sidecar antipad (`[padstacks.<name>] plane_clearance_nm`) widens the void planes
/// keep around that padstack's copper; unknown names and values that change nothing warn.
#[test]
fn sidecar_padstack_antipads_widen_plane_voids() {
    let mut kb = read_kicad_file(fixture("mini.kicad_pcb"), &KicadOptions::default()).unwrap();
    let (vid, via) = kb.board.vias().next().map(|(id, v)| (id, v.clone())).unwrap();
    let name = kb.board.padstack(via.padstack).name.clone();
    let plane = kb.board.copper_areas().into_iter().find(|a| a.net != via.net).unwrap();
    let item = router_core::ItemRef::Via(vid);
    let before = kb.board.plane_void(&plane, item);
    assert!(before < 600 * UM);
    let toml =
        format!("[padstacks.\"{name}\"]\nplane_clearance_nm = 600000\n[padstacks.NOPE]\nplane_clearance_nm = 1\n");
    let applied = router_dsn::Constraints::from_toml(&toml).unwrap().apply(&mut kb.board);
    assert_eq!(kb.board.plane_void(&plane, item), 600 * UM);
    assert_eq!(applied.warnings.len(), 1, "{:?}", applied.warnings);
    assert!(applied.warnings[0].to_string().contains("NOPE"));
    let low = format!("[padstacks.\"{name}\"]\nplane_clearance_nm = 1\n");
    let applied = router_dsn::Constraints::from_toml(&low).unwrap().apply(&mut kb.board);
    assert!(applied.warnings.iter().any(|w| w.to_string().contains("not above")), "{:?}", applied.warnings);
    assert_eq!(kb.board.plane_void(&plane, item), before);
    assert!(router_dsn::Constraints::from_toml("[padstacks.X]\nantipad = 1\n").is_err());
}

/// A custom pad's stroked primitives (a ring drawn round a fiducial) are not part of its
/// shape: the pad is its anchor, and the ring is copper only its own net may cross.
#[test]
fn a_custom_pads_stroked_ring_is_an_obstacle_not_its_shape() {
    let src = std::fs::read_to_string(fixture("mini.kicad_pcb")).unwrap();
    let old =
        r#"(primitives (gr_poly (pts (xy -0.2 -0.2) (xy 0.6 -0.2) (xy 0.6 0.2) (xy -0.2 0.2)) (width 0) (fill yes)))"#;
    assert_eq!(src.matches(old).count(), 1);
    let new = r#"(primitives (gr_circle (center 0 0) (end 1 0) (width 0.2) (fill no)))"#;
    let pro = std::fs::read_to_string(fixture("mini.kicad_pro")).unwrap();
    let kb = router_dsn::read_kicad(&src.replace(old, new), Some(&pro), &KicadOptions::default()).unwrap();
    let b = &kb.board;
    let pad = b.pad(b.pad_by_pin("U1", "2").unwrap());
    // The 0.4 mm anchor, not a 2.2 mm hull.
    assert_eq!(pad.shapes[0].1.bbox().width(), 400 * UM);
    let ring: Vec<_> = b.keepouts().filter(|(_, k)| k.name.as_deref() == Some("U1-2 copper")).map(|(_, k)| k).collect();
    assert!(ring.len() >= 16, "{}", ring.len());
    assert!(ring.iter().all(|k| k.net == b.net_by_name("GND") && k.kind == KeepoutKind::All));
    assert!(!kb.warnings.iter().any(|w| w.message.contains("convex hull")));
}

/// A courtyard drawn as lines is the outline they close, concave or not (a C shape keeps
/// its notch), not its bounding box.
#[test]
fn a_courtyard_drawn_as_lines_keeps_its_concave_outline() {
    let src = std::fs::read_to_string(fixture("mini.kicad_pcb")).unwrap();
    let old = r#"(fp_rect (start -0.9 -0.5) (end 0.9 0.5) (layer "F.CrtYd") (stroke (width 0.05) (type solid)))"#;
    assert_eq!(src.matches(old).count(), 1);
    // A C open to the right: 2 × 2 mm with a 1 × 1 mm notch.
    let pts = [(-1.0, -1.0), (1.0, -1.0), (1.0, -0.5), (0.0, -0.5), (0.0, 0.5), (1.0, 0.5), (1.0, 1.0), (-1.0, 1.0)];
    // Drawn out of order and with one segment reversed, as editors save them.
    let mut lines: Vec<String> = (0..pts.len())
        .map(|k| {
            let (a, b) = (pts[k], pts[(k + 1) % pts.len()]);
            let (a, b) = if k == 3 { (b, a) } else { (a, b) };
            format!(
                r#"(fp_line (start {} {}) (end {} {}) (layer "F.CrtYd") (stroke (width 0.05) (type solid)))"#,
                a.0, a.1, b.0, b.1
            )
        })
        .collect();
    lines.swap(0, 5);
    let pro = std::fs::read_to_string(fixture("mini.kicad_pro")).unwrap();
    let kb =
        router_dsn::read_kicad(&src.replace(old, &lines.join("\n")), Some(&pro), &KicadOptions::default()).unwrap();
    let b = &kb.board;
    let r1 = b.components().find(|(_, c)| c.refdes == "R1").map(|(_, c)| c).unwrap();
    let cy = r1.courtyard.as_ref().unwrap();
    let outer = cy.bbox();
    assert_eq!((outer.width(), outer.height()), (2 * MM, 2 * MM));
    assert_eq!(cy.points().len(), 8);
    // Half a millimetre from the centre in each direction: only the notch side is outside
    // (whatever way R1's rotation turned it).
    let c = outer.center();
    let h = 500 * UM;
    let probes =
        [Point::new(c.x + h, c.y), Point::new(c.x - h, c.y), Point::new(c.x, c.y + h), Point::new(c.x, c.y - h)];
    assert_eq!(probes.iter().filter(|&&q| !cy.contains(q)).count(), 1);
}

/// Rule areas that forbid only pours, and the corners a zone's smoothing leaves off, are
/// where a pour does not go; tracks may still pass.
#[test]
fn areas_without_pours_are_read() {
    let text = std::fs::read_to_string(fixture("mini.kicad_pcb"))
        .unwrap()
        .replace("(name \"GND_POUR\")", "(name \"GND_POUR\") (fill yes (smoothing fillet) (radius 0.5))")
        .replace(
            "(zone (net \"GND\") (layer \"In1.Cu\")",
            "(zone (layer \"F.Cu\") (name \"NO_POUR\") (keepout (tracks allowed) (vias allowed) (pads allowed) \
             (copperpour not_allowed) (footprints allowed)) \
             (polygon (pts (xy 104 120) (xy 108 120) (xy 108 122) (xy 104 122)))) \
             (zone (net \"GND\") (layer \"In1.Cu\")",
        );
    let b = router_dsn::read_kicad(&text, None, &KicadOptions::default()).unwrap().board;
    let named: Vec<_> = b.pour_keepouts.iter().filter(|k| k.name.as_deref() == Some("NO_POUR")).collect();
    assert_eq!(named.len(), 1);
    let dot = |x, y| router_core::Shape::circle(kc(x, y), 0);
    assert!(named[0].blocks(&dot(106.0, 121.0)) && !named[0].blocks(&dot(103.0, 121.0)));
    assert!(b.keepouts().all(|(_, k)| k.name.as_deref() != Some("NO_POUR")), "copper may be laid there");
    // Four corners of the pour (one entry each over both layers, or per layer).
    let corner = |x, y| b.pour_keepouts.iter().any(|k| k.name.is_none() && k.blocks(&dot(x, y)));
    assert!(corner(101.3, 118.3) && corner(111.7, 123.7) && !corner(106.0, 121.0));
    let plain = read_kicad_file(fixture("mini.kicad_pcb"), &KicadOptions::default()).unwrap().board;
    assert!(plain.pour_keepouts.is_empty());
}
