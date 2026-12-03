//! End-to-end checks of the SVG renderer and the `oxide-route` binary on the synthetic
//! fixtures: well-formed XML, one element per board primitive, deterministic output.

use std::process::Command;

use router_cli::svg::{self, PadColoring, SvgOptions};
use router_core::drc;
use router_core::fixtures::{self, BgaFixtureSpec};
use router_core::geom::Rect;
use router_core::layer::LayerSet;
use router_core::units::MM;

fn count_class(doc: &roxmltree::Document<'_>, class: &str) -> usize {
    doc.descendants().filter(|n| n.attribute("class") == Some(class)).count()
}

fn find_id<'a>(doc: &'a roxmltree::Document<'a>, id: &str) -> Option<roxmltree::Node<'a, 'a>> {
    doc.descendants().find(|n| n.attribute("id") == Some(id))
}

#[test]
fn bga_fixture_svg_is_well_formed_and_complete() {
    let fx = fixtures::bga_ddr_fixture(&BgaFixtureSpec::default());
    let b = &fx.board;
    let report = drc::check(b);
    let opts = SvgOptions { violations: report.violations.clone(), drc_ran: true, ..SvgOptions::default() };
    let text = svg::render(b, &opts);
    let doc = roxmltree::Document::parse(&text).expect("well-formed SVG");
    assert_eq!(doc.root_element().tag_name().name(), "svg");
    assert_eq!(count_class(&doc, "pad"), b.pad_count());
    assert_eq!(count_class(&doc, "keepout"), 4);
    assert_eq!(count_class(&doc, "violation"), 0);
    assert_eq!(count_class(&doc, "airwire"), router_core::connectivity::ratsnest(b).airwires.len());
    for l in ["F.Cu", "In1.Cu", "In2.Cu", "In3.Cu", "In4.Cu", "B.Cu"] {
        assert!(find_id(&doc, &format!("layer-{l}")).is_some(), "missing layer group {l}");
    }
    assert!(text.contains("DRC: clean"));
    // Full-board view is too wide for pin names.
    assert!(find_id(&doc, "pin-names").is_none());
    // Tooltips identify pads by REFDES-PIN and net.
    assert!(text.contains("U1-A1 · "), "A1 tooltip");
    // Deterministic.
    assert_eq!(text, svg::render(b, &opts));
}

#[test]
fn zoomed_render_shows_pin_names_and_respects_layer_filter() {
    let fx = fixtures::bga_ddr_fixture(&BgaFixtureSpec::default());
    let b = &fx.board;
    let center = b.component(fx.soc).placement.position;
    let opts = SvgOptions {
        window: Some(Rect::from_center(center, 8 * MM, 8 * MM)),
        layers: Some(LayerSet::single(b.stackup().top())),
        pad_coloring: PadColoring::Layer,
        ..SvgOptions::default()
    };
    let text = svg::render(b, &opts);
    let doc = roxmltree::Document::parse(&text).expect("well-formed SVG");
    let names = find_id(&doc, "pin-names").expect("pin names in a 16 mm window");
    let labels: Vec<&str> = names.children().filter_map(|n| n.text()).collect();
    assert!(labels.contains(&"A1") && labels.contains(&"T15"), "{:?}", &labels[..5]);
    assert!(!labels.contains(&"G7"), "depopulated ball must not be labelled");
    // Only F.Cu is drawn, so the back-side caps disappear.
    assert!(find_id(&doc, "layer-B.Cu").is_none());
    let top_pads = b.pads().filter(|(_, p)| p.layers.contains(b.stackup().top())).count();
    assert_eq!(count_class(&doc, "pad"), top_pads);
}

#[test]
fn primitives_svg_marks_the_violation() {
    let b = fixtures::primitives_showcase();
    let report = drc::check(&b);
    let opts = SvgOptions { violations: report.violations.clone(), drc_ran: true, ..SvgOptions::default() };
    let text = svg::render(&b, &opts);
    let doc = roxmltree::Document::parse(&text).expect("well-formed SVG");
    assert_eq!(count_class(&doc, "violation"), 1);
    assert_eq!(count_class(&doc, "track"), b.track_count());
    assert_eq!(count_class(&doc, "via"), b.via_count());
    assert_eq!(count_class(&doc, "pad"), b.pad_count());
    assert!(text.contains("DRC: 1 violation(s)"));
    // Rounded-rect pads are drawn as exact Minkowski sums (round-joined stroked polygons).
    assert!(text.contains(r#"stroke-linejoin="round""#));
}

#[test]
fn cli_writes_svgs_and_json_summary() {
    let dir = std::env::temp_dir().join(format!("oxide-route-cli-test-{}", std::process::id()));
    let out = Command::new(env!("CARGO_BIN_EXE_oxide-route"))
        .args(["--json", "--log-format", "json", "fixture", "bga", "--out-dir"])
        .arg(&dir)
        .output()
        .expect("run oxide-route");
    assert!(out.status.success(), "{}", String::from_utf8_lossy(&out.stderr));
    let summary: serde_json::Value = serde_json::from_slice(&out.stdout).expect("JSON summary on stdout");
    assert_eq!(summary["drc"]["clean"], true);
    assert_eq!(summary["bga"]["balls"], 237);
    assert_eq!(summary["board"]["diff_pairs"], 4);
    let outputs = summary["outputs"].as_array().expect("outputs");
    assert_eq!(outputs.len(), 2);
    for o in outputs {
        let p = std::path::Path::new(o.as_str().unwrap());
        assert!(p.exists(), "{p:?}");
    }
    // Structured logs on stderr are JSON lines.
    let stderr = String::from_utf8_lossy(&out.stderr);
    let first = stderr.lines().next().expect("log output");
    let log: serde_json::Value = serde_json::from_str(first).expect("JSON log line");
    assert!(log["fields"]["phase"].is_string());
    let _ = std::fs::remove_dir_all(&dir);

    // Bad input is rejected with a non-zero exit.
    let bad = Command::new(env!("CARGO_BIN_EXE_oxide-route"))
        .args(["fixture", "bga", "--rows", "4"])
        .output()
        .expect("run oxide-route");
    assert!(!bad.status.success());
}

#[test]
fn cli_accepts_negative_window_coordinates() {
    let dir = std::env::temp_dir().join(format!("oxide-route-window-test-{}", std::process::id()));
    let out = Command::new(env!("CARGO_BIN_EXE_oxide-route"))
        .args(["fixture", "primitives", "--window", "-1,-1,12,8", "--name", "win", "--out-dir"])
        .arg(&dir)
        .output()
        .expect("run oxide-route");
    assert!(out.status.success(), "{}", String::from_utf8_lossy(&out.stderr));
    let svg = std::fs::read_to_string(dir.join("win.svg")).expect("windowed SVG");
    // viewBox is in mm with y flipped: x0 = -1, top = -y1 = -8, height 9 (the width also
    // includes the legend panel).
    let vb = svg.split("viewBox=\"").nth(1).and_then(|s| s.split('"').next()).expect("viewBox");
    let v: Vec<f64> = vb.split(' ').map(|t| t.parse().unwrap()).collect();
    assert_eq!((v[0], v[1], v[3]), (-1.0, -8.0, 9.0), "viewBox {vb}");
    assert!(v[2] >= 13.0, "viewBox {vb}");
    let _ = std::fs::remove_dir_all(&dir);
}
