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
fn fixture_byte_lane_is_delay_matched() {
    let dir = std::env::temp_dir().join(format!("oxide-route-tune-{}", std::process::id()));
    let lane = "DDR_DQ0,DDR_DQ1,DDR_DQ2,DDR_DQ3,DDR_DQ4,DDR_DQ5,DDR_DQ6,DDR_DQ7,DDR_DM0,DDR_DQS0_P,DDR_DQS0_N";
    let j = oxide(&[
        "--json",
        "fixture",
        "bga",
        "--fanout",
        "--route",
        "--route-nets",
        lane,
        "--optimize",
        "--tune",
        "--tune-groups",
        "DDR_BYTE_LANE_0",
        "--highlight",
        lane,
        "--zoom",
        "false",
        "--out-dir",
        dir.to_str().unwrap(),
    ]);
    assert_eq!(j["drc"]["clean"], true, "{:#}", j["drc"]);
    let g = &j["tune"]["groups"][0];
    assert_eq!((g["name"].as_str(), g["within"].as_bool()), (Some("DDR_BYTE_LANE_0"), Some(true)), "{g:#}");
    // Routing already lands the lane near its target with delay detours; the tuner trims.
    let detours = j["route"]["detours"].as_array().unwrap();
    assert!(detours.len() >= 6, "{detours:#?}");
    assert!(detours.iter().all(|d| d["added_ps"].as_f64().unwrap() <= d["short_ps"].as_f64().unwrap()));
    // Routing lands the single-ended members near the target (within twice the tolerance)
    // with delay detours, except where the cleanup reroute traded a detour with a hairpin
    // for a plain route (kept only if the tuned board is no further off): there the tuner's
    // tagged meanders make up the delay (rule 14). Delay detours do not lengthen the DQS
    // pair, the tuner does (with coupled accordions), and finishes the lane.
    let (target, tol) = (g["target_ps"].as_f64().unwrap(), g["tolerance_ps"].as_f64().unwrap());
    for n in g["nets"].as_array().unwrap().iter().filter(|n| n["pair"] == false) {
        if n["before_ps"].as_f64().unwrap() < target - 2.0 * tol {
            assert!(n["meanders"].as_u64().unwrap() > 0, "{n:#}");
        }
    }
    // Every member ends within tolerance of the target (the spec; a pair accordion may land
    // a little above it, a member with no room for a meander a little below).
    assert_eq!(g["within"], true, "{g:#}");
    for n in g["nets"].as_array().unwrap() {
        assert!((n["after_ps"].as_f64().unwrap() - target).abs() <= tol, "{n:#}");
    }
    // The pair stays phase-matched pin to pin.
    assert!(j["route"]["pairs"][0]["skew_ps"].as_f64().unwrap().abs() <= 0.5);
    let svg = std::fs::read_to_string(dir.join("synthetic_bga256_ddr4.svg")).unwrap();
    assert!(svg.contains("DDR_DQ2"));
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn unknown_tune_group_is_an_error() {
    let out = Command::new(env!("CARGO_BIN_EXE_oxide-route"))
        .args(["fixture", "bga", "--tune", "--tune-groups", "NOPE", "--out-dir"])
        .arg(std::env::temp_dir().join(format!("oxide-route-tune-err-{}", std::process::id())))
        .output()
        .unwrap();
    assert!(!out.status.success());
    assert!(String::from_utf8_lossy(&out.stderr).contains("no match group \"NOPE\""));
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
        "--optimize",
        "--tune",
        "--ses",
        &s(&ses),
        "--out-dir",
        &s(&dir),
    ]);
    assert_eq!(j["drc"]["clean"], true, "{:#}", j["drc"]);
    assert_eq!(j["route"]["converged"], true);
    // 12 signal connections plus the GND / VDD_DDR pads that do not reach their plane
    // through the fanout (each drops a via into the plane).
    assert_eq!(j["route"]["routed"], 16);
    assert_eq!(j["ratsnest"]["incomplete_nets"], 0, "every net connected, planes included");
    assert_eq!(j["ses"]["off_grid"], 0, "routes, mitres, meanders and shoves lie on the design's 0.1 µm grid");
    // Phase 4: byte lane 0 is delay-matched within its 5 ps tolerance.
    let t = &j["tune"];
    assert_eq!(t["all_within"], true, "{t:#}");
    let lane = &t["groups"][0];
    assert_eq!(lane["name"], "DDR_BYTE_LANE_0");
    // Routing may already leave the lane inside its tolerance; tuning must end there.
    assert!(lane["spread_after_ps"].as_f64().unwrap() <= lane["tolerance_ps"].as_f64().unwrap(), "{lane:#}");
    assert!(j["optimize"]["corners_mitred"].as_u64().is_some());
    assert!(j["ses"]["segments"].as_u64().unwrap() > 50);
    let text = std::fs::read_to_string(&ses).unwrap();
    assert!(text.contains("(net DDR_DQS0_P") && text.contains("(library_out"));
    let _ = std::fs::remove_dir_all(&dir);
}
