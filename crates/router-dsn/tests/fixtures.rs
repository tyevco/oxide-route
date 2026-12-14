//! Integration tests against the checked-in DSN / constraints fixtures.

use std::path::PathBuf;

use router_core::board::NetKind;
use router_core::geom::Point;
use router_core::layer::LayerKind;
use router_core::units::UM;
use router_core::{LayerId, drc};
use router_dsn::{Constraints, DsnError, LoadOptions, read_dsn_file};

fn fixture(name: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../tests/fixtures").join(name)
}

fn um(x: i64, y: i64) -> Point {
    Point::new(x * UM, y * UM)
}

#[test]
fn ddr_fixture_loads_strictly() {
    let lb = read_dsn_file(fixture("bga_ddr_fixture.dsn"), &LoadOptions::default()).unwrap();
    assert!(lb.warnings.is_empty(), "{:?}", lb.warnings);
    let b = &lb.board;
    assert_eq!(b.name, "bga_ddr_fixture");
    assert_eq!(lb.context.resolution.to_string(), "um 10");
    assert_eq!(b.stackup().len(), 6);
    assert_eq!(b.stackup().routable().count(), 4, "In1/In4 are power planes");
    let u1 = b.component(b.component_by_refdes("U1").unwrap());
    let u2 = b.component(b.component_by_refdes("U2").unwrap());
    assert_eq!((u1.pads.len(), u2.pads.len()), (240, 16));
    assert_eq!(u1.part_number.as_deref(), Some("SOC_DDR_CTRL"));
    // Depopulated centre and the corrected R16 position.
    assert!(b.pad_by_pin("U1", "H8").is_none());
    assert_eq!(b.pad(b.pad_by_pin("U1", "R16").unwrap()).position, um(21_000, -30_200));
    assert_eq!(b.pad(b.pad_by_pin("U1", "T16").unwrap()).position, um(21_000, -31_000));
    // Netlist: the U2-D1 short is gone.
    assert_eq!(b.net_count(), 14);
    let dq7 = b.net_by_name("DDR_DQ7").unwrap();
    assert_eq!(b.pad(b.pad_by_pin("U2", "D1").unwrap()).net, Some(dq7));
    assert_eq!(b.net(b.net_by_name("GND").unwrap()).pads.len(), 6);
    // The board is DRC-clean before routing.
    let report = drc::check(b);
    assert!(report.is_clean(), "{:#?}", report.violations);
}

#[test]
fn constraints_sidecar_applies_layer_aware_rules() {
    let mut lb = read_dsn_file(fixture("bga_ddr_fixture.dsn"), &LoadOptions::default()).unwrap();
    let c = Constraints::from_file(fixture("constraints.toml")).unwrap();
    let applied = c.apply(&mut lb.board);
    let b = &mut lb.board;

    // Stackup.
    let (f, in1, in2, in4) = (LayerId(0), LayerId(1), LayerId(2), LayerId(4));
    assert_eq!(b.stackup().layer(f).dk_eff, Some(3.15));
    assert_eq!(b.stackup().layer(f).reference_plane, Some(in1));
    assert_eq!(b.stackup().layer(in2).dk_eff, Some(4.20));
    assert_eq!(b.stackup().layer(in4).plane_net.as_deref(), Some("VDD_DDR"));
    assert_eq!(b.stackup().layer(in1).kind, LayerKind::Plane);
    // Via barrel geometry: 0.1 mm prepreg under F.Cu, the other four gaps share 1.5 mm.
    assert_eq!(b.stackup().board_thickness(), 1_600_000);
    assert_eq!(b.stackup().via_dk(), 4.20);
    assert_eq!(b.stackup().layer_z(in1), 100_000);
    assert_eq!(b.stackup().layer_z(in2), 475_000);
    let through = b.stackup().via_delay_ps(f, LayerId(5));
    assert!((through - 1.6 * 4.2f64.sqrt() / 0.299_792_458).abs() < 1e-6, "{through}");

    // Limits and neck-down.
    assert_eq!(b.rules.limits.min_trace_width, 75 * UM);
    assert_eq!(b.rules.neckdown.map(|n| (n.trace_width, n.clearance)), Some((65 * UM, 65 * UM)));

    // Layer-aware classes: the sidecar's DEFAULT is the DSN's kicad_default.
    let def = b.rules.class(b.rules.default_class());
    assert_eq!(def.name, "kicad_default");
    assert_eq!((def.rule(f).trace_width, def.rule(in2).trace_width), (120 * UM, 100 * UM));
    assert_eq!(def.max_vias, Some(4));
    let dq0 = b.net_by_name("DDR_DQ0").unwrap();
    let se = b.rules.class(b.net(dq0).class);
    assert_eq!(se.name, "DDR_SE_50OHM");
    assert_eq!((se.rule(f).trace_width, se.rule(f).clearance), (135 * UM, 150 * UM));
    assert_eq!((se.rule(in2).trace_width, se.rule(in2).clearance), (95 * UM, 140 * UM));
    assert_eq!(se.require_stitching_via_radius, Some(1_500 * UM));
    let clk = b.net_by_name("DDR_CLK0_P").unwrap();
    let diff = b.rules.class(b.net(clk).class);
    assert_eq!(diff.name, "DDR_DIFF_85OHM");
    assert_eq!(diff.rule(in2).diff_pair_gap, Some(100 * UM));
    assert_eq!(diff.rule(f).diff_pair_gap, Some(115 * UM));
    assert_eq!(diff.intra_pair_skew_tolerance_ps, Some(0.5));
    assert_eq!(applied.class_members.get("DDR_SE_50OHM"), Some(&8));
    assert_eq!(applied.class_members.get("DDR_DIFF_85OHM"), Some(&4));

    // Pairs and match groups; DQS1 and the address/command group are not in this design.
    assert_eq!(b.diff_pairs().count(), 2);
    assert!(b.infer_diff_pairs().is_empty(), "explicit pairs already cover the _P/_N nets");
    assert_eq!(b.match_groups.len(), 1);
    let lane = &b.match_groups[0];
    assert_eq!((lane.name.as_str(), lane.nets.len(), lane.tolerance_ps), ("DDR_BYTE_LANE_0", 8, 5.0));
    assert_eq!(lane.reference, b.net_by_name("DDR_DQS0_P"));

    // BGA settings and power-net classification.
    let bga = &applied.bga["default"];
    assert_eq!(bga.via_padstack, b.padstack_by_name("Via[0-5]_300:150_um"));
    assert_eq!(bga.power_nets.len(), 2);
    assert_eq!(b.net(b.net_by_name("VDD_DDR").unwrap()).kind, NetKind::Power);

    let msgs: Vec<String> = applied.warnings.iter().map(ToString::to_string).collect();
    let expect = [
        "4 unknown net(s) skipped: DDR_CAS_N, DDR_RAS_N, DDR_WE_N, DDR_CS0_N",
        "pattern `DDR_DM?` matches no net",
        "diff pair `DDR_DQS1` skipped",
        "1 unknown net(s) skipped: DDR_DM0",
        "match group `DDR_ADDR_CMD` has no member nets",
        "neck-down trace width 65 µm is below the fabrication minimum 75 µm",
        "neck-down clearance 65 µm is below the fabrication minimum 75 µm",
        "power net `VDD_CORE` is not in the design",
    ];
    for e in expect {
        assert!(msgs.iter().any(|m| m.contains(e)), "missing warning {e:?} in {msgs:#?}");
    }
}

#[test]
fn quirk_netlist_short() {
    let path = fixture("quirks/netlist_short.dsn");
    match read_dsn_file(&path, &LoadOptions::default()) {
        Err(DsnError::NetlistShort { loc, pad, existing, requested }) => {
            assert_eq!((pad.as_str(), existing.as_str(), requested.as_str()), ("U2-D1", "GND", "DDR_DQ7"));
            let src = std::fs::read_to_string(&path).unwrap();
            let line = src.lines().nth(loc.line - 1).unwrap();
            assert!(line.contains("(pins U2-D1)"), "error points at {line:?}");
        }
        other => panic!("expected a netlist short, got {other:?}"),
    }
    let lb = read_dsn_file(&path, &LoadOptions { lenient: true }).unwrap();
    let b = &lb.board;
    assert_eq!(b.pad(b.pad_by_pin("U2", "D1").unwrap()).net, b.net_by_name("GND"));
    assert!(b.net(b.net_by_name("DDR_DQ7").unwrap()).pads.is_empty());
    assert_eq!(lb.warnings.len(), 1, "{:?}", lb.warnings);
}

#[test]
fn quirk_misplaced_and_sparse_balls_load_verbatim() {
    // The loader reports geometry as written; detecting the name/position mismatch and the
    // sparse array is the BGA detector's job (Milestone 3).
    let lb = read_dsn_file(fixture("quirks/misplaced_ball.dsn"), &LoadOptions::default()).unwrap();
    let b = &lb.board;
    assert_eq!(b.pad_count(), 15);
    assert!(b.pad_by_pin("U1", "D4").is_none());
    assert_eq!(b.pad(b.pad_by_pin("U1", "C4").unwrap()).position, um(15_000 + 1_200, -10_000 - 1_200));

    let lb = read_dsn_file(fixture("quirks/sparse_bga.dsn"), &LoadOptions::default()).unwrap();
    let b = &lb.board;
    assert_eq!(b.pad_count(), 36);
    assert_eq!(b.pad(b.pad_by_pin("U1", "R16").unwrap()).position, um(15_000 + 6_000, -10_000 - 6_000));
}

#[test]
fn class_clearances_widen_spacing_between_named_classes_only() {
    let mut lb = read_dsn_file(fixture("bga_ddr_fixture.dsn"), &LoadOptions::default()).unwrap();
    let mut text = std::fs::read_to_string(fixture("constraints.toml")).unwrap();
    text.push_str(
        r#"
[[class_clearance]]
classes = ["DDR_DIFF_85OHM", "*"]
clearance_nm = 400_000
layers = ["F.Cu"]

[[class_clearance]]
classes = ["DDR_SE_50OHM", "kicad_default"]
clearance_nm = 300_000

[[class_clearance]]
classes = ["NO_SUCH_CLASS", "*"]
clearance_nm = 1
"#,
    );
    let c = Constraints::from_toml(&text).unwrap();
    let applied = c.apply(&mut lb.board);
    assert!(applied.warnings.iter().any(|w| w.message.contains("NO_SUCH_CLASS")), "{:?}", applied.warnings);
    let b = &lb.board;
    let mut plain = b.clone();
    plain.rules.class_clearances.clear();
    let net = |n: &str| b.net_by_name(n);
    let (f, in2) = (LayerId(0), LayerId(2));
    let both =
        |l, x: &str, y: &str| (b.required_clearance(l, net(x), net(y)), plain.required_clearance(l, net(x), net(y)));
    // A DQS leg is 0.4 mm from everything on F.Cu, its partner excepted; inner layers keep
    // the class clearances.
    assert_eq!(both(f, "DDR_DQS0_P", "DDR_DQ0").0, 400 * UM);
    let (with, without) = both(in2, "DDR_DQS0_P", "DDR_DQ0");
    assert!(with == without && with < 400 * UM, "{with} {without}");
    assert_eq!(both(f, "DDR_DQS0_P", "DDR_DQS0_N").0, both(f, "DDR_DQS0_P", "DDR_DQS0_N").1);
    // Single-ended DDR to default-class nets: 0.3 mm on every layer; between DQs unchanged.
    assert_eq!(both(in2, "DDR_DQ0", "GND").0, 300 * UM);
    let (with, without) = both(in2, "DDR_DQ0", "DDR_DQ1");
    assert!(with == without && with < 300 * UM, "{with} {without}");
    assert_eq!(b.rules.max_clearance(), 400 * UM);
}

#[test]
fn clearance_widths_sets_spacing_from_each_layers_width() {
    let mut lb = read_dsn_file(fixture("bga_ddr_fixture.dsn"), &LoadOptions::default()).unwrap();
    // Line endings normalised: a Windows checkout may have CRLF.
    let text = std::fs::read_to_string(fixture("constraints.toml"))
        .unwrap()
        .replace("\r\n", "\n")
        .replace("[net_classes.DDR_SE_50OHM]\n", "[net_classes.DDR_SE_50OHM]\nclearance_widths = 3.0\n");
    let c = Constraints::from_toml(&text).unwrap();
    c.apply(&mut lb.board);
    let b = &lb.board;
    let class = b.rules.class(b.net(b.net_by_name("DDR_DQ0").unwrap()).class);
    for l in b.stackup().routable().iter() {
        let r = class.rule(l);
        assert_eq!(r.clearance, 3 * r.trace_width, "{}", b.stackup().layer(l).name);
    }
    let bad = Constraints::from_toml(&text.replace("clearance_widths = 3.0", "clearance_widths = -1.0"));
    assert!(bad.is_err());
}
