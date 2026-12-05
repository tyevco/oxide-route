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
    assert_eq!(st.layer(LayerId(0)).thickness_below, Some(200 * UM));
    assert_eq!(st.layer(LayerId(1)).thickness_below, Some(MM));
    assert_eq!(st.layer(LayerId(1)).dk_eff, Some(4.5));
    assert!((st.layer(LayerId(0)).dk_eff.unwrap() - 3.23).abs() < 0.01);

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
fn strip_routing_drops_tracks_and_vias() {
    let kb =
        read_kicad_file(fixture("mini.kicad_pcb"), &KicadOptions { strip_routing: true, ..KicadOptions::default() })
            .unwrap();
    assert_eq!((kb.board.tracks().count(), kb.board.vias().count()), (0, 0));
    assert_eq!((kb.original_tracks, kb.original_vias), (2, 1));
}

#[test]
fn written_board_reads_back_identically() {
    use router_dsn::write_kicad;
    for name in ["mini.kicad_pcb", "mini_v9.kicad_pcb"] {
        let path = fixture(name);
        let src = std::fs::read_to_string(&path).unwrap();
        let kb = load(name);
        let w = write_kicad(&kb.board, &kb.context, &src).unwrap();
        assert_eq!(w.replaced, kb.original_tracks + kb.original_vias);
        assert_eq!((w.segments, w.vias), (kb.board.tracks().count(), kb.board.vias().count()));
        // Everything but the routing is untouched; the routing is in the file's net syntax.
        assert!(w.text.contains("(footprint \"Resistor_SMD:R_0402\""));
        if name.contains("v9") {
            assert!(w.text.contains("(net 1)") && !w.text.contains("(net \"SIG\")\n\t\t(uuid"));
        } else {
            assert!(w.text.contains("(net \"SIG\")"));
        }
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
    let (stripped, _) = kinds(&KicadOptions { infer_planes: true, strip_routing: true });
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
