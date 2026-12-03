//! Fanout + routing on the synthetic BGA/DDR board and the DSN fixture.

use std::path::PathBuf;

use router_bga::{DetectOptions, FanoutOptions, detect_bgas, fanout};
use router_core::connectivity::ratsnest;
use router_core::drc;
use router_core::fixtures::{self, BgaFixtureSpec};
use router_engine::{RouteOptions, route_board};

/// The whole synthetic board (179 jobs). Slow in debug builds; run with
/// `cargo test --release -p router-engine --test fixture -- --ignored`.
#[test]
#[ignore]
fn full_synthetic_board() {
    let mut fx = fixtures::bga_ddr_fixture(&BgaFixtureSpec::default());
    let det = detect_bgas(&fx.board, &DetectOptions::default());
    fanout(&mut fx.board, &det.arrays, &FanoutOptions::default());
    let t = std::time::Instant::now();
    let rep = route_board(&mut fx.board, &RouteOptions::default());
    eprintln!("routed in {:?}, {} passes, {} tracks, {} vias", t.elapsed(), rep.iterations.len(), rep.tracks, rep.vias);
    assert!(rep.converged && rep.failed.is_empty(), "{:#?}", rep.failed);
    let r = drc::check(&fx.board);
    assert!(r.is_clean(), "{:#?}", &r.violations[..r.violations.len().min(8)]);
    assert_eq!(ratsnest(&fx.board).incomplete_nets, 2, "only the plane nets (GND, VDD_DDR) stay open");
    let ddr: Vec<_> = rep.pairs.iter().filter(|p| p.name.starts_with("DDR")).collect();
    assert!(ddr.len() == 3 && ddr.iter().all(|p| p.coupled && p.skew_ps.abs() <= 0.5), "{ddr:#?}");
}

/// Byte lane 0 of the synthetic board: DQ0–7, DM0 and the DQS0 pair, from the fanned-out
/// SoC to the fanned-out DRAM.
#[test]
fn synthetic_byte_lane_routes_coupled_and_clean() {
    let mut fx = fixtures::bga_ddr_fixture(&BgaFixtureSpec::default());
    let det = detect_bgas(&fx.board, &DetectOptions::default());
    fanout(&mut fx.board, &det.arrays, &FanoutOptions::default());
    let names = [
        "DDR_DQ0",
        "DDR_DQ1",
        "DDR_DQ2",
        "DDR_DQ3",
        "DDR_DQ4",
        "DDR_DQ5",
        "DDR_DQ6",
        "DDR_DQ7",
        "DDR_DM0",
        "DDR_DQS0_P",
        "DDR_DQS0_N",
    ];
    let nets: Vec<_> = names.iter().map(|n| fx.board.net_by_name(n).unwrap()).collect();
    let rep = route_board(&mut fx.board, &RouteOptions { nets: Some(nets.clone()), ..RouteOptions::default() });
    assert!(rep.converged && rep.failed.is_empty(), "{:#?}", rep.failed);
    let r = drc::check(&fx.board);
    assert!(r.is_clean(), "{:#?}", &r.violations[..r.violations.len().min(8)]);
    let rn = ratsnest(&fx.board);
    assert!(rn.airwires.iter().all(|a| !nets.contains(&a.net)), "every lane net is connected");
    // The DQS pair is coupled and phase-matched within its 0.5 ps tolerance.
    let pr = rep.pairs.iter().find(|p| p.name == "DDR_DQS0").expect("pair");
    assert!(pr.coupled, "{pr:#?}");
    assert!(pr.skew_ps.abs() <= 0.5, "{pr:#?}");
    // Layer-aware widths: every routed segment uses its class width on its layer (or the
    // neck-down width inside a BGA courtyard).
    let neck = fx.board.rules.neckdown.unwrap().trace_width.max(fx.board.rules.limits.min_trace_width);
    for (_, t) in fx.board.tracks().filter(|(_, t)| t.fixed == router_core::FixedState::Unfixed) {
        let class = fx.board.rules.class(fx.board.net(t.net).class);
        let w = class.rule(t.layer).trace_width;
        assert!(
            t.width == w || t.width == neck,
            "{} on layer {}: {} vs {w}",
            fx.board.net(t.net).name,
            t.layer.0,
            t.width
        );
    }
}

/// The DSN fixture end to end: sidecar, fanout, routing, `.ses` export and re-import.
#[test]
fn dsn_fixture_full_flow_round_trips() {
    use router_dsn::{
        ApplyOptions, Constraints, LoadOptions, SesOptions, apply_session, parse_ses, read_dsn_file, write_ses,
    };
    let dir = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../tests/fixtures");
    let load = || {
        let mut lb = read_dsn_file(dir.join("bga_ddr_fixture.dsn"), &LoadOptions::default()).unwrap();
        let applied = Constraints::from_file(dir.join("constraints.toml")).unwrap().apply(&mut lb.board);
        let cfg = applied.bga["default"].clone();
        let det =
            detect_bgas(&lb.board, &DetectOptions { power_nets: cfg.power_nets.clone(), ..DetectOptions::default() });
        fanout(
            &mut lb.board,
            &det.arrays,
            &FanoutOptions { via_padstack: cfg.via_padstack, ..FanoutOptions::default() },
        );
        lb
    };
    let mut lb = load();
    let rep = route_board(&mut lb.board, &RouteOptions::default());
    assert!(rep.converged && rep.failed.is_empty(), "{:#?}", rep.failed);
    assert_eq!(rep.connections.len(), 12, "8 DQ + 2 pairs; GND / VDD_DDR are planes");
    assert_eq!(rep.pairs.len(), 2);
    assert!(rep.pairs.iter().all(|p| p.coupled && p.skew_ps.abs() <= 0.5), "{:#?}", rep.pairs);
    let r = drc::check(&lb.board);
    assert!(r.is_clean(), "{:#?}", r.violations);
    assert_eq!(ratsnest(&lb.board).incomplete_nets, 2, "only the plane nets stay open in the ratsnest");

    // Export and re-import: identical copper.
    let out = write_ses(&lb.board, &lb.context, &SesOptions::default());
    assert_eq!(out.off_grid, 0);
    let mut fresh = load();
    apply_session(&mut fresh.board, &parse_ses(&out.text).unwrap(), &ApplyOptions::default()).unwrap();
    assert_eq!(fresh.board.track_count(), lb.board.track_count());
    assert_eq!(fresh.board.via_count(), lb.board.via_count());
    assert!(drc::check(&fresh.board).is_clean());
}
