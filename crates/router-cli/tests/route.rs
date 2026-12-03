//! `--route` through the binary.

use std::path::PathBuf;
use std::process::Command;

fn oxide(args: &[&str]) -> serde_json::Value {
    let out = Command::new(env!("CARGO_BIN_EXE_oxide-route")).args(args).output().expect("run oxide-route");
    assert!(out.status.success(), "{}", String::from_utf8_lossy(&out.stderr));
    serde_json::from_slice(&out.stdout).expect("JSON summary")
}

#[test]
fn fixture_route_subset_with_a_coupled_pair() {
    let dir = std::env::temp_dir().join(format!("oxide-route-route-{}", std::process::id()));
    let j = oxide(&[
        "--json",
        "fixture",
        "bga",
        "--fanout",
        "--route",
        "--route-nets",
        "DDR_DQ0,DDR_DQ1,DDR_DQS0_P,DDR_DQS0_N",
        "--zoom",
        "false",
        "--out-dir",
        dir.to_str().unwrap(),
    ]);
    assert_eq!(j["drc"]["clean"], true, "{:#}", j["drc"]);
    let r = &j["route"];
    assert_eq!(r["converged"], true);
    assert_eq!(r["routed"], 4);
    assert!(r["failed"].as_array().unwrap().is_empty());
    let pair = &r["pairs"][0];
    assert_eq!((pair["name"].as_str(), pair["coupled"].as_bool()), (Some("DDR_DQS0"), Some(true)));
    assert!(pair["skew_ps"].as_f64().unwrap().abs() <= 0.5, "{pair:#}");
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn dsn_full_flow_writes_a_routed_session() {
    let fx = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../tests/fixtures");
    let dir = std::env::temp_dir().join(format!("oxide-route-route-dsn-{}", std::process::id()));
    let ses = dir.join("routed.ses");
    let s = |p: &PathBuf| p.to_str().unwrap().to_owned();
    let j = oxide(&[
        "--json",
        "load",
        &s(&fx.join("bga_ddr_fixture.dsn")),
        "--constraints",
        &s(&fx.join("constraints.toml")),
        "--fanout",
        "--route",
        "--ses",
        &s(&ses),
        "--out-dir",
        &s(&dir),
    ]);
    assert_eq!(j["drc"]["clean"], true, "{:#}", j["drc"]);
    assert_eq!(j["route"]["converged"], true);
    assert_eq!(j["route"]["routed"], 12);
    assert_eq!(j["ratsnest"]["incomplete_nets"], 2, "plane nets only");
    assert_eq!(j["ses"]["off_grid"], 0, "routes lie on the design's 0.1 µm grid");
    assert!(j["ses"]["segments"].as_u64().unwrap() > 50);
    let text = std::fs::read_to_string(&ses).unwrap();
    assert!(text.contains("(net DDR_DQS0_P") && text.contains("(library_out"));
    let _ = std::fs::remove_dir_all(&dir);
}
