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
    assert_eq!(ratsnest(&fx.board).incomplete_nets, 0, "every net connected, plane nets included");
    let ddr: Vec<_> = rep.pairs.iter().filter(|p| p.name.starts_with("DDR")).collect();
    assert!(ddr.len() == 3 && ddr.iter().all(|p| p.coupled && p.skew_ps.abs() <= 0.5), "{ddr:#?}");
    // USB has no pair gap, so it routes coupled at its class clearance (`NetClass::pair_gap`);
    // its escapes leave skew, which phase matching takes out pin to pin (within 1 ps).
    let usb = rep.pairs.iter().find(|p| p.name == "USB_D").expect("USB pair");
    assert!(usb.coupled && usb.skew_ps_before.abs() > 1.0 && usb.skew_ps.abs() <= 1.0, "{usb:#?}");
    let d = router_engine::net_delays(
        &fx.board,
        &[fx.board.net_by_name("USB_D+").unwrap(), fx.board.net_by_name("USB_D-").unwrap()],
    );
    let v: Vec<f64> = d.values().map(|x| x.total_ps()).collect();
    assert!((v[0] - v[1]).abs() <= 1.0, "{v:?}");

    // Phase 4 on the dense board: tuning only shrinks spreads (the U1–U2 corridor leaves
    // little room for meanders) and never breaks DRC or connectivity.
    let o = router_engine::optimize(&mut fx.board, None, 100);
    let t = std::time::Instant::now();
    let tune = router_engine::tune_match_groups(&mut fx.board, &router_engine::TuneOptions::default());
    eprintln!("optimize {o:?}; tuned in {:?}", t.elapsed());
    // Delay detours during routing more than halve how far members end up outside their
    // tolerance after tuning (756 ps summed over all members without them, 339 ps with).
    let mut outside = 0.0;
    for g in &tune.groups {
        eprintln!("{}: spread {:.1} -> {:.1} ps (within {})", g.name, g.spread_before_ps, g.spread_after_ps, g.within);
        assert!(g.spread_after_ps <= g.spread_before_ps + g.tolerance_ps, "{g:#?}");
        outside += g.nets.iter().map(|n| (g.target_ps - n.after_ps - g.tolerance_ps).max(0.0)).sum::<f64>();
    }
    eprintln!("{} detours; {outside:.0} ps outside tolerance in total", rep.detours.len());
    assert!(!rep.detours.is_empty() && outside < 600.0, "{outside}");
    let r = drc::check(&fx.board);
    assert!(r.is_clean(), "{:#?}", &r.violations[..r.violations.len().min(8)]);
    assert_eq!(ratsnest(&fx.board).incomplete_nets, 0);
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

    // Phase 4: mitre, then match the lane on delay. With the rest of the board empty there
    // is room for every member: the whole lane lands within its tolerance, DRC-clean.
    router_engine::optimize(&mut fx.board, Some(&nets), 100);
    let before: std::collections::HashSet<_> = fx.board.tracks().map(|(_, t)| (t.seg.a, t.seg.b)).collect();
    let tune = router_engine::tune_match_groups(
        &mut fx.board,
        &router_engine::TuneOptions { groups: Some(vec!["DDR_BYTE_LANE_0".into()]), ..Default::default() },
    );
    // Delay detours already bring the single-ended members near the target during routing
    // (never past it; within twice the tolerance), except where the cleanup reroute traded
    // a detour with a hairpin for a plain route: the tuner's meanders make that up. They do
    // not lengthen the DQS pair: the tuner does, with coupled accordions, and lands the
    // whole lane within tolerance.
    assert!(rep.detours.len() >= 6, "{:#?}", rep.detours);
    assert!(rep.detours.iter().all(|d| d.added_ps <= d.short_ps), "{:#?}", rep.detours);
    let g = &tune.groups[0];
    assert!(g.within, "{g:#?}");
    assert!(
        g.nets.iter().filter(|n| !n.pair).all(|n| n.before_ps >= g.target_ps - 2.0 * g.tolerance_ps || n.meanders > 0),
        "{g:#?}"
    );
    let r = drc::check(&fx.board);
    assert!(r.is_clean(), "{:#?}", &r.violations[..r.violations.len().min(8)]);
    let rn = ratsnest(&fx.board);
    assert!(rn.airwires.iter().all(|a| !nets.contains(&a.net)), "tuning keeps every lane net connected");
    // Every segment the tuner drew on a single-ended member, bends included, is at least
    // 1.5 widths long.
    for (_, t) in fx.board.tracks().filter(|(_, t)| nets[..9].contains(&t.net) && !before.contains(&(t.seg.a, t.seg.b)))
    {
        let len = (t.seg.b - t.seg.a).length();
        assert!(
            len >= 1.5 * t.width as f64 - 1.0,
            "{}: {:?} is {:.2} widths",
            fx.board.net(t.net).name,
            t.seg,
            len / t.width as f64
        );
    }
    // Per member (the DQS pair counts as its slower leg; its own skew is phase matching's
    // business and stays within 0.5 ps).
    let delays = router_engine::net_delays(&fx.board, &nets);
    let d = |name: &str| delays[&fx.board.net_by_name(name).unwrap()].total_ps();
    for name in &names[..9] {
        assert!((d(name) - g.target_ps).abs() <= g.tolerance_ps, "{name}");
    }
    let (p, n) = (d("DDR_DQS0_P"), d("DDR_DQS0_N"));
    assert!((p.max(n) - g.target_ps).abs() <= g.tolerance_ps && (p - n).abs() <= 0.5, "{p} {n}");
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
    // 8 DQ + 2 pairs, plus 4 GND / VDD_DDR pads not reached by the fanout: each drops a via
    // into its plane (the plane layer is a copper area of the net).
    assert_eq!(rep.connections.len(), 16);
    let plane_conns: Vec<_> = rep.connections.iter().filter(|c| c.net == "GND" || c.net == "VDD_DDR").collect();
    assert_eq!(plane_conns.len(), 4, "{plane_conns:#?}");
    assert!(plane_conns.iter().all(|c| c.routed && c.vias >= 1), "{plane_conns:#?}");
    assert_eq!(rep.pairs.len(), 2);
    assert!(rep.pairs.iter().all(|p| p.coupled && p.skew_ps.abs() <= 0.5), "{:#?}", rep.pairs);
    let r = drc::check(&lb.board);
    assert!(r.is_clean(), "{:#?}", r.violations);
    assert_eq!(ratsnest(&lb.board).incomplete_nets, 0, "every net connected, plane nets included");

    // Export and re-import: identical copper.
    let out = write_ses(&lb.board, &lb.context, &SesOptions::default());
    assert_eq!(out.off_grid, 0);
    let mut fresh = load();
    apply_session(&mut fresh.board, &parse_ses(&out.text).unwrap(), &ApplyOptions::default()).unwrap();
    assert_eq!(fresh.board.track_count(), lb.board.track_count());
    assert_eq!(fresh.board.via_count(), lb.board.via_count());
    assert!(drc::check(&fresh.board).is_clean());
}

/// Negotiation cut short (one pass on the full synthetic board, which needs about 30) never
/// commits overlapping copper: connections still in conflict are dropped and reported, and
/// the board stays DRC-clean.
#[test]
fn unconverged_routing_leaves_no_violations() {
    let mut fx = fixtures::bga_ddr_fixture(&BgaFixtureSpec::default());
    let det = detect_bgas(&fx.board, &DetectOptions::default());
    fanout(&mut fx.board, &det.arrays, &FanoutOptions::default());
    let rep = route_board(
        &mut fx.board,
        &RouteOptions { max_iterations: 1, delay_detours: false, ..RouteOptions::default() },
    );
    assert!(!rep.converged);
    let dropped = rep.failed.iter().filter(|f| f.contains("dropped")).count();
    assert!(dropped > 0, "{:#?}", rep.failed);
    let r = drc::check(&fx.board);
    assert!(r.is_clean(), "{:#?}", &r.violations[..r.violations.len().min(8)]);
    // Every dropped connection is an open net, never a short.
    assert!(ratsnest(&fx.board).incomplete_nets > 0);
}
