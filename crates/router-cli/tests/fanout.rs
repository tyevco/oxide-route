//! `--fanout` through the binary: synthetic fixture, DSN fixture + sidecar + SES, quirks.

use std::path::PathBuf;
use std::process::{Command, Output};

fn fixtures() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../tests/fixtures")
}

fn oxide(args: &[&str]) -> serde_json::Value {
    let out: Output = Command::new(env!("CARGO_BIN_EXE_oxide-route")).args(args).output().expect("run oxide-route");
    assert!(out.status.success(), "{}", String::from_utf8_lossy(&out.stderr));
    serde_json::from_slice(&out.stdout).expect("JSON summary")
}

fn tmp(tag: &str) -> PathBuf {
    std::env::temp_dir().join(format!("oxide-route-fanout-{tag}-{}", std::process::id()))
}

#[test]
fn fixture_bga_fanout() {
    let dir = tmp("fixture");
    let d = dir.to_str().unwrap();
    let j = oxide(&["--json", "fixture", "bga", "--fanout", "--out-dir", d]);
    assert_eq!(j["drc"]["clean"], true, "{:#}", j["drc"]);
    let arrays = j["fanout"]["arrays"].as_array().unwrap();
    assert_eq!(arrays.len(), 2);
    let u1 = &arrays[0];
    assert_eq!(u1["refdes"], "U1");
    assert_eq!(u1["grid"], serde_json::json!([16, 16]));
    assert_eq!(u1["rings"], serde_json::json!([57, 52, 44, 36, 28, 20]));
    assert_eq!(
        (u1["surface"].as_u64(), u1["dogbone"].as_u64(), u1["plane_drops"].as_u64()),
        (Some(98), Some(68), Some(67))
    );
    assert_eq!(u1["incomplete"].as_array().unwrap().len(), 0);
    assert_eq!(u1["missing_corners"].as_array().unwrap().len(), 3);
    assert!(arrays[1]["incomplete"].as_array().unwrap().is_empty(), "{:#}", arrays[1]);
    // Terminals are drawn as overlays on the zoomed render.
    let svg = std::fs::read_to_string(dir.join("synthetic_bga256_ddr4_bga_zoom.svg")).unwrap();
    assert!(svg.matches(" terminal (").count() >= 166);
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn dsn_fanout_with_sidecar_writes_a_session() {
    let fx = fixtures();
    let dir = tmp("dsn");
    let ses = dir.join("fanout.ses");
    let s = |p: &PathBuf| p.to_str().unwrap().to_owned();
    let j = oxide(&[
        "--json",
        "load",
        &s(&fx.join("bga_ddr_fixture.dsn")),
        "--constraints",
        &s(&fx.join("constraints.toml")),
        "--fanout",
        "--ses",
        &s(&ses),
        "--zoom",
        "U1",
        "--out-dir",
        &s(&dir),
    ]);
    assert_eq!(j["drc"]["clean"], true, "{:#}", j["drc"]);
    let f = &j["fanout"];
    assert_eq!(f["arrays"].as_array().unwrap().len(), 1);
    let u1 = &f["arrays"][0];
    assert_eq!((u1["balls"].as_u64(), u1["holes"].as_u64(), u1["plane_drops"].as_u64()), (Some(240), Some(1), Some(7)));
    assert_eq!(u1["incomplete"].as_array().unwrap().len(), 0);
    assert!(f["rejected"][0].as_str().unwrap().starts_with("U2: 8 × 2 grid"), "{:#}", f["rejected"]);
    assert_eq!(j["ses"]["declared_padstacks"], serde_json::json!(["Via[0-5]_300:150_um"]));
    assert!(j["ses"]["wires"].as_u64().unwrap() >= 12);
    let text = std::fs::read_to_string(&ses).unwrap();
    assert!(text.contains("(library_out") && text.contains("(via Via[0-5]_300:150_um"));
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn misplaced_ball_is_reported() {
    let dir = tmp("quirk");
    let dsn = fixtures().join("quirks/misplaced_ball.dsn");
    let j = oxide(&["--json", "load", dsn.to_str().unwrap(), "--fanout", "--out-dir", dir.to_str().unwrap()]);
    assert_eq!(j["fanout"]["arrays"][0]["naming_mismatches"], serde_json::json!(["C4→D4"]));
    let j = oxide(&[
        "--json",
        "load",
        fixtures().join("quirks/sparse_bga.dsn").to_str().unwrap(),
        "--fanout",
        "--out-dir",
        dir.to_str().unwrap(),
    ]);
    assert!(j["fanout"]["arrays"].as_array().unwrap().is_empty());
    assert!(j["fanout"]["rejected"][0].as_str().unwrap().contains("too sparse"));
    let _ = std::fs::remove_dir_all(&dir);
}
