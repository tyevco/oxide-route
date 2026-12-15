//! `oxide-route bench`: routes a fixed set of boards and reports per-board quality metrics,
//! optionally against a saved baseline, so a change is judged on every board at once.
//!
//! The cases are the repository fixtures (the synthetic 16×16 BGA board, its byte lane 0 on
//! its own, the DSN fixture with its sidecar, the KiCad mini board) plus every `.kicad_pcb`
//! found under the given paths (e.g. `$OXIDE_KICAD_BOARDS`). Each case runs the pipeline the
//! CLI runs with the same defaults: fanout where the case has BGAs, routing from scratch,
//! optimisation, and delay tuning where the case has match groups.
//!
//! Quality metrics are deterministic; times depend on the machine and its load.

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::time::Instant;

use serde::{Deserialize, Serialize};

use router_bga::{DetectOptions, FanoutOptions, FanoutStyle};
use router_core::connectivity::ratsnest;
use router_core::fixtures::{self, BgaFixtureSpec};
use router_core::ids::ItemRef;
use router_core::units::UM;
use router_core::{Board, FixedState, drc};
use router_dsn::constraints::{BgaConfig, FanoutStyle as SidecarStyle};

/// Where a case's board comes from.
#[derive(Clone, Debug, PartialEq)]
pub enum Source {
    /// The synthetic BGA/DDR board (fanned out), optionally routing / tuning a subset.
    Synthetic {
        /// SoC ball pitch in µm (balls half the pitch, vias in pads allowed); default: the
        /// standard 0.8 mm part.
        pitch_um: Option<i64>,
        /// Nets to route (default: all).
        nets: Option<Vec<String>>,
        /// Match groups to tune (default: all).
        groups: Option<Vec<String>>,
    },
    /// A Specctra design with an optional `constraints.toml` (fanned out).
    Dsn {
        /// The `.dsn`.
        dsn: PathBuf,
        /// The sidecar.
        constraints: Option<PathBuf>,
    },
    /// A KiCad board, routed from scratch (its own routing stripped).
    Kicad {
        /// The `.kicad_pcb` (rules from the `.kicad_pro` beside it).
        path: PathBuf,
        /// Take zone-covered inner layers as planes (`KicadOptions::infer_planes`).
        infer_planes: bool,
        /// Strip locked copper too (`KicadOptions::strip_locked`): real boards are routed
        /// whole; the mini fixture keeps its locked arc, which it exercises.
        strip_locked: bool,
    },
}

/// One benchmark case.
#[derive(Clone, Debug, PartialEq)]
pub struct Case {
    /// Name in the table and the key for baseline comparison.
    pub name: String,
    /// Board source.
    pub source: Source,
}

/// One match group after tuning.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct GroupMetric {
    /// Group name.
    pub name: String,
    /// Spread of member delays after tuning (ps).
    pub spread_ps: f64,
    /// All members within tolerance of the target.
    pub within: bool,
}

/// Metrics of one case.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Metrics {
    /// Case name.
    pub name: String,
    /// Connections routed.
    pub routed: usize,
    /// Connections attempted.
    pub connections: usize,
    /// Nets left incomplete.
    pub open_nets: usize,
    /// Nets with something to connect.
    pub routable_nets: usize,
    /// DRC violations involving router-made copper (the design's own are not counted).
    pub router_drc: usize,
    /// Differential pairs routed coupled.
    pub pairs_coupled: usize,
    /// Differential pairs.
    pub pairs: usize,
    /// Largest pin-to-pin pair skew after phase matching (ps).
    pub worst_skew_ps: f64,
    /// Match groups after tuning.
    pub groups: Vec<GroupMetric>,
    /// How far members end up outside their group's tolerance, summed (ps).
    pub outside_ps: f64,
    /// Nets with a length window (KiCad `length` rule).
    #[serde(default)]
    pub window_nets: usize,
    /// Of those, nets routed outside their window.
    #[serde(default)]
    pub window_misses: usize,
    /// DRC warnings on the finished board, by kind (layout advice from the references:
    /// shared decoupling vias, antipad webs, acute angles, …). `None` in baselines recorded
    /// before warnings were counted; such a baseline is not compared on them.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub warnings: Option<BTreeMap<String, usize>>,
    /// Router vias on the finished board.
    pub vias: usize,
    /// Router track length on the finished board (mm).
    pub length_mm: f64,
    /// Routing converged (no conflicts left).
    pub converged: bool,
    /// Routing time (s).
    pub route_s: f64,
    /// Whole case, loading to tuning (s).
    pub total_s: f64,
    /// Why the case could not run, if it could not.
    pub error: Option<String>,
}

/// The repository fixture directory (`tests/fixtures` in the workspace this binary was
/// built from).
pub fn repo_fixtures() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../tests/fixtures")
}

/// `.kicad_pcb` files under `paths` (directories are searched recursively), sorted.
pub fn find_boards(paths: &[PathBuf]) -> Vec<PathBuf> {
    fn walk(p: &Path, out: &mut Vec<PathBuf>) {
        if p.is_dir() {
            let mut entries: Vec<PathBuf> =
                std::fs::read_dir(p).into_iter().flatten().flatten().map(|e| e.path()).collect();
            entries.sort();
            for e in entries {
                walk(&e, out);
            }
        } else if p.extension().is_some_and(|e| e == "kicad_pcb") {
            out.push(p.to_path_buf());
        }
    }
    let mut out = Vec::new();
    for p in paths {
        walk(p, &mut out);
    }
    out.sort();
    out.dedup();
    out
}

/// Byte lane 0 of the synthetic board.
pub const LANE0: [&str; 11] = [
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

/// The standard cases: the repository fixtures under `fixtures` (those present), then the
/// external `boards` (named by file stem).
pub fn default_cases(fixtures: &Path, boards: &[PathBuf]) -> Vec<Case> {
    let mut cases = vec![
        Case { name: "synthetic-bga".into(), source: Source::Synthetic { pitch_um: None, nets: None, groups: None } },
        Case {
            name: "synthetic-byte-lane".into(),
            source: Source::Synthetic {
                pitch_um: None,
                nets: Some(LANE0.iter().map(|s| s.to_string()).collect()),
                groups: Some(vec!["DDR_BYTE_LANE_0".into()]),
            },
        },
    ];
    // Fine-pitch versions of the SoC (dog-bones at 0.65 mm, via-in-pad below), byte lane
    // only: the whole board at fine pitch takes minutes.
    for pitch_um in [650, 500, 400] {
        cases.push(Case {
            name: format!("synthetic-byte-lane-{}mm", pitch_um as f64 / 1000.0),
            source: Source::Synthetic {
                pitch_um: Some(pitch_um),
                nets: Some(LANE0.iter().map(|s| s.to_string()).collect()),
                groups: Some(vec!["DDR_BYTE_LANE_0".into()]),
            },
        });
    }
    let dsn = fixtures.join("bga_ddr_fixture.dsn");
    if dsn.exists() {
        let constraints = Some(fixtures.join("constraints.toml")).filter(|c| c.exists());
        cases.push(Case { name: "dsn-fixture".into(), source: Source::Dsn { dsn, constraints } });
    }
    let mini = fixtures.join("kicad/mini.kicad_pcb");
    if mini.exists() {
        cases.push(Case {
            name: "kicad-mini".into(),
            source: Source::Kicad { path: mini, infer_planes: false, strip_locked: false },
        });
    }
    for b in boards {
        let name = b.file_stem().map_or_else(|| b.display().to_string(), |s| s.to_string_lossy().into_owned());
        // A board whose zone-covered inner layers would be taken as planes is also routed
        // that way (fewer routing layers: the harder, more faithful problem).
        let planes = |infer_planes| {
            let opts = router_dsn::KicadOptions {
                strip_routing: true,
                strip_locked: true,
                infer_planes,
                ..Default::default()
            };
            router_dsn::read_kicad_file(b, &opts).ok().map(|kb| {
                let st = kb.board.stackup();
                st.ids().filter(|&l| st.layer(l).kind == router_core::layer::LayerKind::Plane).count()
            })
        };
        let inferred = planes(true) != planes(false);
        cases.push(Case {
            name: name.clone(),
            source: Source::Kicad { path: b.clone(), infer_planes: false, strip_locked: true },
        });
        if inferred {
            cases.push(Case {
                name: format!("{name}+planes"),
                source: Source::Kicad { path: b.clone(), infer_planes: true, strip_locked: true },
            });
        }
    }
    cases
}

/// Fans out every detected area array the way `--fanout` does by default, using the
/// sidecar's BGA sections (power nets, via padstack, style) when there are any.
fn fanout_board(
    board: &mut Board,
    cfg: &std::collections::BTreeMap<String, BgaConfig>,
    snap: router_core::units::Coord,
) {
    let default = cfg.get("default");
    // The lattice `measure` routes on, so escapes end where it can pick them up.
    let pitch = router_engine::RouteOptions::default().pitch;
    let lattice = router_bga::board_lattice(board, pitch, snap)
        .unwrap_or((pitch, router_engine::RouteOptions::default().grid_origin));
    let det = router_bga::detect_bgas(
        board,
        &DetectOptions {
            max_pitch: default.map_or(DetectOptions::default().max_pitch, |d| d.max_pitch),
            power_nets: cfg.values().flat_map(|c| c.power_nets.iter().copied()).collect(),
            ..DetectOptions::default()
        },
    );
    for a in &det.arrays {
        let c = cfg.get(&a.refdes).or(default);
        let style = match c.map(|c| c.fanout_style) {
            Some(SidecarStyle::VippoMicrovia) => FanoutStyle::ViaInPad,
            Some(SidecarStyle::Dogbone) => FanoutStyle::DogBone,
            _ => FanoutStyle::Auto,
        };
        let opts = FanoutOptions {
            style,
            via_padstack: c.and_then(|c| c.via_padstack),
            routing_lattice: Some(lattice),
            ..FanoutOptions::default()
        };
        router_bga::fanout(board, std::slice::from_ref(a), &opts);
    }
}

/// Runs one case; failures to load are reported in [`Metrics::error`].
pub fn run_case(case: &Case) -> Metrics {
    let t = Instant::now();
    let mut m = match prepare(&case.source) {
        Ok((mut board, snap, nets, groups)) => measure(&mut board, snap, nets, groups),
        Err(e) => Metrics { error: Some(format!("{e:#}")), ..Metrics::default() },
    };
    m.name = case.name.clone();
    m.total_s = t.elapsed().as_secs_f64();
    m
}

type Prepared = (Board, router_core::units::Coord, Option<Vec<String>>, Option<Vec<String>>);

/// Builds the board of a case, fanned out and ready to route.
fn prepare(source: &Source) -> anyhow::Result<Prepared> {
    use anyhow::Context;
    Ok(match source {
        Source::Synthetic { pitch_um, nets, groups } => {
            let spec = match pitch_um {
                Some(p) => BgaFixtureSpec { pitch: p * UM, ball_diameter: p * UM / 2, ..BgaFixtureSpec::default() },
                None => BgaFixtureSpec::default(),
            };
            let mut fx = fixtures::bga_ddr_fixture(&spec);
            // A fine-pitch design is an HDI board: vias in pads are allowed.
            fx.board.rules.allow_via_in_pad |= pitch_um.is_some();
            fanout_board(&mut fx.board, &Default::default(), 100);
            (fx.board, 100, nets.clone(), groups.clone())
        }
        Source::Dsn { dsn, constraints } => {
            let mut lb = router_dsn::read_dsn_file(dsn, &router_dsn::LoadOptions::default())
                .with_context(|| format!("loading {}", dsn.display()))?;
            let mut cfg = Default::default();
            if let Some(c) = constraints {
                cfg = router_dsn::Constraints::from_file(c)?.apply(&mut lb.board).bga;
            }
            lb.board.infer_diff_pairs();
            let snap = lb.context.resolution.nm_per_count().unwrap_or(1);
            fanout_board(&mut lb.board, &cfg, snap);
            (lb.board, snap, None, None)
        }
        Source::Kicad { path, infer_planes, strip_locked } => {
            let mut kb = router_dsn::read_kicad_file(
                path,
                &router_dsn::KicadOptions {
                    strip_routing: true,
                    strip_locked: *strip_locked,
                    infer_planes: *infer_planes,
                    ..Default::default()
                },
            )
            .with_context(|| format!("loading {}", path.display()))?;
            kb.board.infer_diff_pairs();
            let snap = router_dsn::Resolution::KICAD.nm_per_count().unwrap_or(1);
            (kb.board, snap, None, None)
        }
    })
}

/// Routes, optimises and tunes a prepared board, then measures it.
fn measure(
    board: &mut Board,
    snap: router_core::units::Coord,
    nets: Option<Vec<String>>,
    groups: Option<Vec<String>>,
) -> Metrics {
    let net_ids = nets.map(|ns| ns.iter().filter_map(|n| board.net_by_name(n)).collect::<Vec<_>>());
    let t = Instant::now();
    let default = router_engine::RouteOptions::default();
    let (pitch, grid_origin) =
        router_bga::board_lattice(board, default.pitch, snap).unwrap_or((default.pitch, default.grid_origin));
    let rep = router_engine::route_board(
        board,
        &router_engine::RouteOptions { nets: net_ids.clone(), snap, pitch, grid_origin, ..default },
    );
    let route_s = t.elapsed().as_secs_f64();
    router_engine::optimize(board, None, snap);
    let tune = (!board.match_groups.is_empty()).then(|| {
        router_engine::tune_match_groups(
            board,
            &router_engine::TuneOptions { snap, groups, ..router_engine::TuneOptions::default() },
        )
    });
    // Length windows: nets under their minimum are lengthened.
    if !board.length_windows.is_empty() {
        router_engine::tune_length_windows(
            board,
            &router_engine::TuneOptions { snap, ..router_engine::TuneOptions::default() },
        );
    }
    let windows = router_engine::length_windows(board);
    // Open nets: of the routed subset when the case routes one, else of the whole board.
    let rn = ratsnest(board);
    let (open_nets, routable_nets) = match &net_ids {
        Some(ids) => {
            let open: std::collections::HashSet<_> =
                rn.airwires.iter().map(|a| a.net).filter(|n| ids.contains(n)).collect();
            (open.len(), ids.len())
        }
        None => (rn.incomplete_nets, rn.routable_nets),
    };
    let ours =
        |it: ItemRef| matches!(it, ItemRef::Track(_) | ItemRef::Via(_)) && board.item_fixed(it) == FixedState::Unfixed;
    let report = drc::check(board);
    let router_drc = report.violations.iter().filter(|v| ours(v.a) || v.b.is_some_and(ours)).count();
    let warnings = report.warnings.iter().fold(BTreeMap::new(), |mut m, w| {
        *m.entry(format!("{:?}", w.kind)).or_insert(0) += 1;
        m
    });
    let (mut groups_out, mut outside) = (Vec::new(), 0.0);
    for g in tune.iter().flat_map(|t| &t.groups) {
        groups_out.push(GroupMetric { name: g.name.clone(), spread_ps: g.spread_after_ps, within: g.within });
        outside += g.nets.iter().map(|n| ((g.target_ps - n.after_ps).abs() - g.tolerance_ps).max(0.0)).sum::<f64>();
    }
    Metrics {
        routed: rep.connections.iter().filter(|c| c.routed).count(),
        connections: rep.connections.len(),
        open_nets,
        routable_nets,
        router_drc,
        pairs_coupled: rep.pairs.iter().filter(|p| p.coupled).count(),
        pairs: rep.pairs.len(),
        worst_skew_ps: rep.pairs.iter().map(|p| p.skew_ps.abs()).fold(0.0, f64::max),
        groups: groups_out,
        outside_ps: outside,
        window_nets: windows.iter().map(|w| w.nets.len()).sum(),
        window_misses: windows.iter().flat_map(|w| &w.nets).filter(|n| n.off_mm != 0.0).count(),
        warnings: Some(warnings),
        vias: board.vias().filter(|(_, v)| v.fixed == FixedState::Unfixed).count(),
        length_mm: board
            .tracks()
            .filter(|(_, t)| t.fixed == FixedState::Unfixed)
            .map(|(_, t)| (t.seg.b - t.seg.a).length())
            .sum::<f64>()
            / 1e6
            + 0.0, // no tracks: the empty sum is −0.0
        converged: rep.converged,
        route_s,
        ..Metrics::default()
    }
}

/// Quality changes of `new` against `old` (same case), as readable reasons:
/// (regressions, improvements). Times are not compared: they depend on the machine.
pub fn compare(new: &Metrics, old: &Metrics) -> (Vec<String>, Vec<String>) {
    let (mut worse, mut better) = (Vec::new(), Vec::new());
    match (&new.error, &old.error) {
        (Some(e), None) => return (vec![format!("fails: {e}")], better),
        (None, Some(_)) => return (worse, vec!["runs again".into()]),
        (Some(_), Some(_)) => return (worse, better),
        (None, None) => {}
    }
    // Lower is better for each (name, old, new, slack, format); counts use slack 0.
    let checks: [(&str, f64, f64, f64, usize); 7] = [
        ("routed", -(old.routed as f64), -(new.routed as f64), 0.0, 0),
        ("open nets", old.open_nets as f64, new.open_nets as f64, 0.0, 0),
        ("router DRC", old.router_drc as f64, new.router_drc as f64, 0.0, 0),
        ("pairs coupled", -(old.pairs_coupled as f64), -(new.pairs_coupled as f64), 0.0, 0),
        ("worst skew", old.worst_skew_ps, new.worst_skew_ps, SKEW_SLACK_PS, 2),
        ("outside tolerance", old.outside_ps, new.outside_ps, OUTSIDE_SLACK_PS, 0),
        ("outside length windows", old.window_misses as f64, new.window_misses as f64, 0.0, 0),
    ];
    for (name, o, n, slack, digits) in checks {
        // Counts stored negated (higher is better) print as their real values.
        let show = |v: f64| if o < 0.0 || n < 0.0 { format!("{:.0}", v.abs()) } else { format!("{v:.digits$}") };
        let unit = if name == "worst skew" || name == "outside tolerance" { " ps" } else { "" };
        // Skew is judged against at least the slack (tiny skews are all fine).
        let (o_eff, n_eff) = if name == "worst skew" { (o.max(slack), n.max(slack)) } else { (o, n) };
        if n_eff > o_eff + slack {
            worse.push(format!("{name} {} → {}{unit}", show(o), show(n)));
        } else if n_eff + slack < o_eff {
            better.push(format!("{name} {} → {}{unit}", show(o), show(n)));
        }
    }
    // Warnings: any kind that grows is a regression (they are counts of the same board).
    if let (Some(o), Some(n)) = (&old.warnings, &new.warnings) {
        let kinds: std::collections::BTreeSet<&String> = o.keys().chain(n.keys()).collect();
        for k in kinds {
            let (a, b) = (o.get(k).copied().unwrap_or(0), n.get(k).copied().unwrap_or(0));
            if b > a {
                worse.push(format!("{k} warnings {a} → {b}"));
            } else if b < a {
                better.push(format!("{k} warnings {a} → {b}"));
            }
        }
    }
    match (old.converged, new.converged) {
        (true, false) => worse.push("no longer converges".into()),
        (false, true) => better.push("converges".into()),
        _ => {}
    }
    (worse, better)
}

/// Quality regressions of `new` against `old` (see [`compare`]).
pub fn regressions(new: &Metrics, old: &Metrics) -> Vec<String> {
    compare(new, old).0
}

/// Times vary from run to run: a change shows only past 25 % and half a second.
fn time_changed(old: f64, new: f64) -> bool {
    (new - old).abs() > 0.5 && (new > 1.25 * old || new < 0.8 * old)
}

/// Worst pair skew may grow this much (ps) before it counts as a regression.
const SKEW_SLACK_PS: f64 = 0.5;
/// Summed match-group miss may grow this much (ps) before it counts as a regression.
const OUTSIDE_SLACK_PS: f64 = 5.0;

/// A markdown table of `results`; with a baseline, changed cells read `old → new` and a
/// last column flags regressions (✗) and improvements (✓).
pub fn table(results: &[Metrics], baseline: Option<&[Metrics]>) -> String {
    let find = |name: &str| baseline.and_then(|b| b.iter().find(|m| m.name == name));
    let mut s = String::from(
        "| Board | Connections | Open nets | Router DRC | Pairs coupled | Worst skew (ps) | Outside tol (ps) | Warnings | Vias | Length (mm) | Route (s) |",
    );
    if baseline.is_some() {
        s.push_str(" Verdict |");
    }
    s.push('\n');
    s.push_str("|---|---|---|---|---|---|---|---|---|---|---|");
    if baseline.is_some() {
        s.push_str("---|");
    }
    s.push('\n');
    for m in results {
        let old = find(&m.name);
        if let Some(e) = &m.error {
            s.push_str(&format!("| {} | error: {e} ||||||||||{}\n", m.name, if baseline.is_some() { "|" } else { "" }));
            continue;
        }
        // One metric's cell: a value that changed since the baseline shows the old one first.
        let cell = |f: &dyn Fn(&Metrics) -> String| -> String {
            let now = f(m);
            match old.filter(|o| o.error.is_none()).map(f) {
                Some(was) if was != now => format!("{was} → {now}"),
                _ => now,
            }
        };
        let pairs = |x: &Metrics| if x.pairs == 0 { "–".into() } else { format!("{}/{}", x.pairs_coupled, x.pairs) };
        let skew = |x: &Metrics| if x.pairs == 0 { "–".into() } else { format!("{:.2}", x.worst_skew_ps) };
        let outside = |x: &Metrics| if x.groups.is_empty() { "–".into() } else { format!("{:.0}", x.outside_ps) };
        s.push_str(&format!(
            "| {} | {} | {} | {} | {} | {} | {} | {} | {} | {} | {} |",
            m.name,
            cell(&|x| format!("{}/{}", x.routed, x.connections)),
            cell(&|x| format!("{}/{}", x.open_nets, x.routable_nets)),
            cell(&|x| x.router_drc.to_string()),
            cell(&pairs),
            cell(&skew),
            cell(&outside),
            cell(&|x| x.warnings.as_ref().map_or("–".into(), |w| w.values().sum::<usize>().to_string())),
            cell(&|x| x.vias.to_string()),
            cell(&|x| format!("{:.0}", x.length_mm)),
            match old.filter(|o| o.error.is_none() && time_changed(o.route_s, m.route_s)) {
                Some(o) => format!("{:.1} → {:.1}", o.route_s, m.route_s),
                None => format!("{:.1}", m.route_s),
            },
        ));
        if baseline.is_some() {
            let verdict = match old {
                None => "new".to_string(),
                Some(o) => {
                    let (worse, better) = compare(m, o);
                    match (worse.is_empty(), better.is_empty()) {
                        (true, true) => "=".into(),
                        (true, false) => format!("✓ {}", better.join("; ")),
                        (false, _) => format!("✗ {}", worse.join("; ")),
                    }
                }
            };
            s.push_str(&format!(" {verdict} |"));
        }
        s.push('\n');
    }
    s
}

#[cfg(test)]
mod tests {
    use super::*;

    fn metrics(name: &str, routed: usize, outside: f64) -> Metrics {
        Metrics {
            name: name.into(),
            routed,
            connections: 10,
            routable_nets: 5,
            converged: true,
            groups: vec![GroupMetric { name: "G".into(), spread_ps: 1.0, within: true }],
            outside_ps: outside,
            ..Metrics::default()
        }
    }

    #[test]
    fn regressions_and_table() {
        let old = metrics("a", 10, 10.0);
        let worse = metrics("a", 9, 30.0);
        let r = regressions(&worse, &old);
        assert_eq!(r.len(), 2, "{r:?}");
        assert!(regressions(&old, &worse).is_empty());
        // Within the slack: not a regression.
        assert!(regressions(&metrics("a", 10, 14.0), &old).is_empty());
        let t = table(std::slice::from_ref(&worse), Some(std::slice::from_ref(&old)));
        assert!(t.contains("10/10 → 9/10") && t.contains("✗ routed 10 → 9"), "{t}");
        let t = table(std::slice::from_ref(&old), Some(&[worse]));
        assert!(t.contains("✓ routed 9 → 10; outside tolerance 30 → 10 ps"), "{t}");
        assert!(table(&[old], None).lines().count() == 3);
    }

    #[test]
    fn warning_counts_are_compared_per_kind() {
        let kinds = |a: usize, b: usize| Some(BTreeMap::from([("AcuteAngle".to_string(), a), ("ViaStub".into(), b)]));
        let old = Metrics { warnings: kinds(2, 3), ..metrics("a", 10, 0.0) };
        let new = Metrics { warnings: kinds(1, 4), ..metrics("a", 10, 0.0) };
        let (worse, better) = compare(&new, &old);
        assert_eq!(worse, ["ViaStub warnings 3 → 4"]);
        assert_eq!(better, ["AcuteAngle warnings 2 → 1"]);
        // A baseline without warning counts is not compared on them.
        assert!(regressions(&new, &Metrics { warnings: None, ..old }).is_empty());
        let t = table(std::slice::from_ref(&new), None);
        assert!(t.contains("| 5 |"), "{t}");
    }

    #[test]
    fn cases_cover_the_fixtures() {
        let cases = default_cases(&repo_fixtures(), &[PathBuf::from("x/board.kicad_pcb")]);
        let names: Vec<&str> = cases.iter().map(|c| c.name.as_str()).collect();
        assert_eq!(
            names,
            [
                "synthetic-bga",
                "synthetic-byte-lane",
                "synthetic-byte-lane-0.65mm",
                "synthetic-byte-lane-0.5mm",
                "synthetic-byte-lane-0.4mm",
                "dsn-fixture",
                "kicad-mini",
                "board"
            ]
        );
    }

    #[test]
    fn kicad_mini_case_runs() {
        let case = Case {
            name: "kicad-mini".into(),
            source: Source::Kicad {
                path: repo_fixtures().join("kicad/mini.kicad_pcb"),
                infer_planes: false,
                strip_locked: false,
            },
        };
        let m = run_case(&case);
        assert!(m.error.is_none(), "{m:?}");
        assert_eq!((m.open_nets, m.router_drc), (0, 0), "{m:?}");
        assert!(m.routed == m.connections && m.connections > 0, "{m:?}");
    }
}
