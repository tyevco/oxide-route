//! `oxide-route load`: DSN + constraints + SES import/export through the binary.

use std::path::PathBuf;
use std::process::{Command, Output};

fn fixtures() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../tests/fixtures")
}

fn oxide(args: &[&str]) -> Output {
    Command::new(env!("CARGO_BIN_EXE_oxide-route")).args(args).output().expect("run oxide-route")
}

fn summary(out: &Output) -> serde_json::Value {
    assert!(out.status.success(), "{}", String::from_utf8_lossy(&out.stderr));
    serde_json::from_slice(&out.stdout).expect("JSON summary on stdout")
}

#[test]
fn load_dsn_with_constraints_and_session_round_trip() {
    let fx = fixtures();
    let dir = std::env::temp_dir().join(format!("oxide-route-load-test-{}", std::process::id()));
    let (dsn, toml, sample) =
        (fx.join("bga_ddr_fixture.dsn"), fx.join("constraints.toml"), fx.join("bga_ddr_fixture_sample.ses"));
    let (routed, again) = (dir.join("routed.ses"), dir.join("again.ses"));
    let s = |p: &PathBuf| p.to_str().unwrap().to_owned();

    let out = oxide(&[
        "--json",
        "--log-format",
        "json",
        "load",
        &s(&dsn),
        "--constraints",
        &s(&toml),
        "--import-ses",
        &s(&sample),
        "--ses",
        &s(&routed),
        "--zoom",
        "U1",
        "--out-dir",
        &s(&dir),
    ]);
    let j = summary(&out);
    assert_eq!(j["command"], "load");
    assert_eq!(j["drc"]["clean"], true, "{:#}", j["drc"]);
    assert_eq!(
        (j["board"]["pads"].as_u64(), j["board"]["tracks"].as_u64(), j["board"]["vias"].as_u64()),
        (Some(256), Some(10), Some(4))
    );
    assert_eq!(j["ratsnest"]["incomplete_nets"], 12, "DQ0 and DQ1 are routed by the sample session");
    assert_eq!(j["input"]["resolution"], "um 10");
    assert_eq!(j["input"]["warnings"].as_array().unwrap().len(), 0);
    assert!(!j["input"]["constraint_warnings"].as_array().unwrap().is_empty());
    assert_eq!(j["input"]["class_members"]["DDR_SE_50OHM"], 8);
    assert_eq!(j["board"]["diff_pairs"], 2);
    assert_eq!(
        (j["ses"]["wires"].as_u64(), j["ses"]["segments"].as_u64(), j["ses"]["vias"].as_u64()),
        (Some(6), Some(10), Some(4))
    );
    let outputs: Vec<&str> = j["outputs"].as_array().unwrap().iter().map(|o| o.as_str().unwrap()).collect();
    assert_eq!(outputs.len(), 3, "{outputs:?}");
    assert!(outputs.iter().all(|o| std::path::Path::new(o).exists()));
    assert!(outputs[1].ends_with("bga_ddr_fixture_U1.svg"));

    // Importing our own session and writing it again is byte-identical.
    let j2 = summary(&oxide(&[
        "--json",
        "load",
        &s(&dsn),
        "--constraints",
        &s(&toml),
        "--import-ses",
        &s(&routed),
        "--ses",
        &s(&again),
        "--out-dir",
        &s(&dir),
        "--name",
        "again",
    ]));
    assert_eq!(j2["drc"]["clean"], true);
    assert_eq!(std::fs::read_to_string(&routed).unwrap(), std::fs::read_to_string(&again).unwrap());
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn netlist_short_fails_unless_lenient() {
    let dsn = fixtures().join("quirks/netlist_short.dsn");
    let dir = std::env::temp_dir().join(format!("oxide-route-short-test-{}", std::process::id()));
    let (dsn, dir) = (dsn.to_str().unwrap(), dir.to_str().unwrap());

    let out = oxide(&["load", dsn, "--out-dir", dir]);
    assert_eq!(out.status.code(), Some(1));
    let stderr = String::from_utf8_lossy(&out.stderr);
    assert!(stderr.contains("netlist short: pad U2-D1") && stderr.contains("DDR_DQ7"), "{stderr}");
    assert!(!stderr.contains("stack backtrace"), "{stderr}");

    let j = summary(&oxide(&["--json", "load", dsn, "--lenient", "--out-dir", dir]));
    let warnings = j["input"]["warnings"].as_array().unwrap();
    assert_eq!(warnings.len(), 1);
    assert!(warnings[0].as_str().unwrap().contains("stays in net `GND`"));
    let _ = std::fs::remove_dir_all(dir);
}
