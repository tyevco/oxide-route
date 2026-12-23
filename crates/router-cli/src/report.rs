//! Machine-readable run summaries (JSON telemetry).

use std::collections::BTreeMap;

use serde::Serialize;

use router_bga::{ArrayFanout, BgaArray, EscapeKind};
use router_core::Board;
use router_core::board::BoardStats;
use router_core::connectivity::Ratsnest;
use router_core::drc::DrcReport;
use router_core::fixtures::{BallRole, BgaFixture};

/// Warning messages kept per kind in a summary.
const WARNING_SAMPLES_PER_KIND: usize = 3;

/// DRC section of a summary.
#[derive(Clone, Debug, Serialize)]
pub struct DrcSummary {
    /// `true` when there are no violations.
    pub clean: bool,
    /// Total violations.
    pub violations: usize,
    /// Violations per kind.
    pub by_kind: BTreeMap<String, usize>,
    /// First few violation messages.
    pub samples: Vec<String>,
    /// Warnings (acute angles, parallel runs), which do not make the board unclean.
    pub warnings: usize,
    /// Warnings per kind.
    #[serde(skip_serializing_if = "BTreeMap::is_empty")]
    pub warnings_by_kind: BTreeMap<String, usize>,
    /// The first few warning messages of each kind.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub warning_samples: Vec<String>,
    /// (item, layer) occurrences visited.
    pub items_checked: usize,
    /// Exact pair tests.
    pub pairs_checked: usize,
    /// Wall time (ms).
    pub elapsed_ms: f64,
}

impl DrcSummary {
    /// Builds the summary from a report.
    pub fn new(r: &DrcReport, elapsed_ms: f64) -> Self {
        let mut by_kind = BTreeMap::new();
        for v in &r.violations {
            *by_kind.entry(format!("{:?}", v.kind)).or_insert(0) += 1;
        }
        DrcSummary {
            clean: r.is_clean(),
            violations: r.violations.len(),
            by_kind,
            samples: r.violations.iter().take(10).map(|v| v.message.clone()).collect(),
            warnings: r.warnings.len(),
            warnings_by_kind: r.warnings.iter().fold(BTreeMap::new(), |mut m, w| {
                *m.entry(format!("{:?}", w.kind)).or_insert(0) += 1;
                m
            }),
            warning_samples: {
                let mut per: BTreeMap<String, usize> = BTreeMap::new();
                r.warnings
                    .iter()
                    .filter(|w| {
                        let n = per.entry(format!("{:?}", w.kind)).or_insert(0);
                        *n += 1;
                        *n <= WARNING_SAMPLES_PER_KIND
                    })
                    .map(|v| v.message.clone())
                    .collect()
            },
            items_checked: r.items_checked,
            pairs_checked: r.pairs_checked,
            elapsed_ms,
        }
    }
}

/// Ratsnest section of a summary.
#[derive(Clone, Debug, Serialize)]
pub struct RatsnestSummary {
    /// Air-wires.
    pub airwires: usize,
    /// Nets with >= 2 pads.
    pub routable_nets: usize,
    /// Nets not yet fully connected.
    pub incomplete_nets: usize,
}

impl From<&Ratsnest> for RatsnestSummary {
    fn from(r: &Ratsnest) -> Self {
        RatsnestSummary {
            airwires: r.airwires.len(),
            routable_nets: r.routable_nets,
            incomplete_nets: r.incomplete_nets,
        }
    }
}

/// Ground-truth statistics of a synthetic BGA fixture.
#[derive(Clone, Debug, Serialize)]
pub struct BgaSummary {
    /// Grid rows × cols.
    pub grid: (usize, usize),
    /// Pitch (mm).
    pub pitch_mm: f64,
    /// Populated balls.
    pub balls: usize,
    /// Balls per ring.
    pub rings: BTreeMap<usize, usize>,
    /// Balls per quadrant.
    pub quadrants: BTreeMap<String, usize>,
    /// Balls per role.
    pub roles: BTreeMap<String, usize>,
}

impl From<&BgaFixture> for BgaSummary {
    fn from(fx: &BgaFixture) -> Self {
        let mut rings = BTreeMap::new();
        let mut quadrants = BTreeMap::new();
        let mut roles = BTreeMap::new();
        for b in &fx.balls {
            *rings.entry(b.ring).or_insert(0) += 1;
            *quadrants.entry(format!("{:?}", b.quadrant)).or_insert(0) += 1;
            let role = match b.role {
                BallRole::Ground => "ground".to_owned(),
                BallRole::Power(n) => format!("power:{n}"),
                BallRole::NoConnect => "nc".to_owned(),
                BallRole::Signal => "signal".to_owned(),
            };
            *roles.entry(role).or_insert(0) += 1;
        }
        BgaSummary {
            grid: (fx.spec.rows, fx.spec.cols),
            pitch_mm: router_core::units::to_mm(fx.spec.pitch),
            balls: fx.balls.len(),
            rings,
            quadrants,
            roles,
        }
    }
}

/// Top-level summary printed with `--json`.
#[derive(Clone, Debug, Serialize)]
pub struct RunSummary {
    /// Sub-command that ran.
    pub command: String,
    /// Board name.
    pub board_name: String,
    /// Board statistics.
    pub board: BoardStats,
    /// DRC result.
    pub drc: DrcSummary,
    /// Connectivity.
    pub ratsnest: RatsnestSummary,
    /// BGA ground truth, for BGA fixtures.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub bga: Option<BgaSummary>,
    /// Input files, for `load`.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub input: Option<InputSummary>,
    /// Written session, when `--ses` was given.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub ses: Option<SesSummary>,
    /// BGA detection and fanout, when `--fanout` was given.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub fanout: Option<FanoutSummary>,
    /// Routing, when `--route` was given.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub route: Option<RouteSummary>,
    /// Post-route optimisation, when `--optimize` was given.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub optimize: Option<OptimizeSummary>,
    /// Length matching, when `--tune` was given.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub tune: Option<TuneSummary>,
    /// Routed KiCad board, when `--kicad-out` was given.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub kicad: Option<KicadSummary>,
    /// Length windows (KiCad `length` rules) against the copper on the board.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub length_windows: Vec<LengthWindowSummary>,
    /// Files written.
    pub outputs: Vec<String>,
    /// Total wall time (ms).
    pub elapsed_ms: f64,
}

impl RunSummary {
    /// Starts a summary for a board.
    pub fn new(command: &str, board: &Board, drc: DrcSummary, ratsnest: RatsnestSummary) -> Self {
        RunSummary {
            command: command.to_owned(),
            board_name: board.name.clone(),
            board: board.stats(),
            drc,
            ratsnest,
            bga: None,
            input: None,
            ses: None,
            fanout: None,
            route: None,
            optimize: None,
            tune: None,
            kicad: None,
            length_windows: router_engine::length_windows(board).iter().map(LengthWindowSummary::new).collect(),
            outputs: Vec::new(),
            elapsed_ms: 0.0,
        }
    }
}

/// A length window and how its nets came out.
#[derive(Clone, Debug, Serialize)]
pub struct LengthWindowSummary {
    /// Rule name.
    pub name: String,
    /// Shortest allowed length (mm).
    pub min_mm: Option<f64>,
    /// Longest allowed length (mm).
    pub max_mm: Option<f64>,
    /// Nets outside the window.
    pub outside: usize,
    /// Per net: (name, routed length in mm, mm outside the window: negative = short).
    pub nets: Vec<(String, f64, f64)>,
}

impl LengthWindowSummary {
    /// Builds the summary from an engine report.
    pub fn new(w: &router_engine::WindowReport) -> Self {
        LengthWindowSummary {
            name: w.name.clone(),
            min_mm: w.min_mm,
            max_mm: w.max_mm,
            outside: w.nets.iter().filter(|n| n.off_mm != 0.0).count(),
            nets: w.nets.iter().map(|n| (n.net.clone(), n.length_mm, n.off_mm)).collect(),
        }
    }
}

/// What was read by `load`.
#[derive(Clone, Debug, Default, Serialize)]
pub struct InputSummary {
    /// Design file.
    pub dsn: String,
    /// `(resolution …)` of the design (reused for `.ses` output).
    pub resolution: String,
    /// `(unit …)` of the design.
    pub unit: String,
    /// DSN parse / load warnings.
    pub warnings: Vec<String>,
    /// Constraints sidecar, when given.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub constraints: Option<String>,
    /// Warnings from applying the sidecar.
    pub constraint_warnings: Vec<String>,
    /// Net count per class after applying the sidecar.
    pub class_members: BTreeMap<String, usize>,
    /// Differential pairs inferred from net names.
    pub inferred_pairs: usize,
    /// Session imported with `--import-ses`.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub imported_ses: Option<String>,
    /// What the stackup misses of the usual SI / EMC objectives (`Stackup::advice`).
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub stackup_advice: Vec<String>,
    /// Per class and layer impedance (`--impedance`).
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub impedance: Vec<router_core::impedance::ReportRow>,
}

/// The `--impedance` rows as a text table (misses of a class target marked `!`).
pub fn impedance_table(rows: &[router_core::impedance::ReportRow]) -> String {
    use std::fmt::Write;
    let mut out = String::new();
    let _ = writeln!(
        out,
        "{:<24} {:<8} {:>5} {:>5} {:>8} {:>7} {:>6} {:>7} {:>8} {:>8}  targets",
        "class", "layer", "nets", "pairs", "w µm", "Z0 Ω", "εeff", "ps/mm", "gap µm", "Zdiff Ω"
    );
    for r in rows {
        let opt = |v: Option<f64>, p: usize| v.map_or_else(|| "-".to_owned(), |v| format!("{v:.p$}"));
        let targets = match (r.target_z0, r.target_z_diff) {
            (None, None) => String::new(),
            (a, b) => format!("{} / {} Ω", opt(a, 0), opt(b, 0)),
        };
        let _ = writeln!(
            out,
            "{:<24} {:<8} {:>5} {:>5} {:>8.1} {:>7.1} {:>6.2} {:>7.2} {:>8} {:>8}  {}{}",
            r.class,
            r.layer,
            r.nets,
            r.pairs,
            r.trace_width_um,
            r.z0,
            r.er_eff,
            r.ps_per_mm,
            opt(r.diff_pair_gap_um, 1),
            opt(r.z_diff, 1),
            targets,
            if r.off_target { "  ! off target" } else { "" }
        );
    }
    out
}

/// A written `.ses` file.
#[derive(Clone, Debug, Serialize)]
pub struct SesSummary {
    /// Path.
    pub path: String,
    /// Wire polylines.
    pub wires: usize,
    /// Track segments in them.
    pub segments: usize,
    /// Vias.
    pub vias: usize,
    /// Padstacks declared in `library_out`.
    pub declared_padstacks: Vec<String>,
    /// Coordinates rounded onto the resolution grid.
    pub off_grid: usize,
}

/// BGA detection and fanout results.
#[derive(Clone, Debug, Default, Serialize)]
pub struct FanoutSummary {
    /// Fanned-out arrays.
    pub arrays: Vec<ArrayFanoutSummary>,
    /// Components considered but not accepted as area arrays (`REFDES: reason`).
    pub rejected: Vec<String>,
    /// Wall time of detection + fanout (ms).
    pub elapsed_ms: f64,
}

/// One array's detection and fanout.
#[derive(Clone, Debug, Serialize)]
pub struct ArrayFanoutSummary {
    /// Reference designator.
    pub refdes: String,
    /// Rows × columns.
    pub grid: (usize, usize),
    /// Column × row pitch (mm).
    pub pitch_mm: (f64, f64),
    /// Populated balls.
    pub balls: usize,
    /// Balls per ring (ring 0 first).
    pub rings: Vec<usize>,
    /// Interior holes (depopulated regions).
    pub holes: usize,
    /// Missing corner balls.
    pub missing_corners: Vec<String>,
    /// Balls whose JEDEC name disagrees with their position (`NAME→EXPECTED`).
    pub naming_mismatches: Vec<String>,
    /// Surface escapes.
    pub surface: usize,
    /// Dog-bone escapes.
    pub dogbone: usize,
    /// Via-in-pad escapes.
    pub via_in_pad: usize,
    /// Power / ground plane drops.
    pub plane_drops: usize,
    /// Vias without an escape trace.
    pub via_only: usize,
    /// Not escaped.
    pub failed: usize,
    /// No-connect balls.
    pub no_connect: usize,
    /// Escapes ending on each layer.
    pub per_layer: BTreeMap<String, usize>,
    /// Tracks placed.
    pub tracks: usize,
    /// Vias placed.
    pub vias: usize,
    /// Balls without a complete escape (`NAME (ring R, SIDE): reason`).
    pub incomplete: Vec<String>,
    /// Findings.
    pub diagnostics: Vec<String>,
}

impl ArrayFanoutSummary {
    /// Builds the summary of one array.
    pub fn new(board: &Board, a: &BgaArray, f: &ArrayFanout) -> Self {
        let st = f.stats(board);
        ArrayFanoutSummary {
            refdes: a.refdes.clone(),
            grid: (a.rows, a.cols),
            pitch_mm: (router_core::units::to_mm(a.pitch_x), router_core::units::to_mm(a.pitch_y)),
            balls: a.balls.len(),
            rings: a.ring_histogram(),
            holes: a.holes.len(),
            missing_corners: a.missing_corners.iter().map(|c| format!("{c:?}")).collect(),
            naming_mismatches: a
                .naming
                .iter()
                .flat_map(|n| n.mismatches.iter().map(|m| format!("{}→{}", m.name, m.expected)))
                .collect(),
            surface: st.surface,
            dogbone: st.dogbone,
            via_in_pad: st.via_in_pad,
            plane_drops: st.plane_drops,
            via_only: st.via_only,
            failed: st.failed,
            no_connect: st.no_connect,
            per_layer: st.per_layer,
            tracks: st.tracks,
            vias: st.vias,
            incomplete: f
                .escapes
                .iter()
                .filter_map(|e| {
                    let why = match &e.kind {
                        EscapeKind::Failed(r) => r.clone(),
                        EscapeKind::ViaOnly { .. } => "via placed, escape trace blocked".to_owned(),
                        _ => return None,
                    };
                    Some(format!("{} (ring {}, {}): {why}", e.name, e.ring, e.side.letter()))
                })
                .collect(),
            diagnostics: f.diagnostics.clone(),
        }
    }
}

/// Routing results (`--route`).
#[derive(Clone, Debug, Serialize)]
pub struct RouteSummary {
    /// No conflicts remain.
    pub converged: bool,
    /// Negotiation passes: (pass, re-routed jobs, jobs in conflict, ms).
    pub iterations: Vec<(usize, usize, usize, f64)>,
    /// Connections routed.
    pub routed: usize,
    /// Connections that could not be routed (`NET: reason`).
    pub failed: Vec<String>,
    /// Differential pairs.
    pub pairs: Vec<PairSummary>,
    /// GND stitching vias added.
    pub stitching_vias: usize,
    /// Signal vias still without a GND via in reach.
    pub stitching_missing: usize,
    /// Vias added beside router vias of high-current nets.
    pub current_vias: usize,
    /// Via groups of high-current nets still short of the current.
    pub current_vias_short: usize,
    /// Return-sensitive nets with track over reference-plane gaps: (net, mm).
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub reference_gaps: Vec<(String, f64)>,
    /// Residual conflicts resolved by push-and-shove instead of rip-up.
    pub shoves: usize,
    /// Connections routed at their class's narrow width (the class width did not fit).
    pub narrowed: Vec<String>,
    /// Match-group members re-routed through delay detours.
    pub detours: Vec<DetourSummary>,
    /// Tracks committed.
    pub tracks: usize,
    /// Vias committed.
    pub vias: usize,
    /// Total routed length (mm).
    pub length_mm: f64,
    /// Wall time (ms).
    pub elapsed_ms: f64,
}

/// One delay detour.
#[derive(Clone, Debug, Serialize)]
pub struct DetourSummary {
    /// Net.
    pub net: String,
    /// Match group.
    pub group: String,
    /// Delay short of the group's target before the detour (ps).
    pub short_ps: f64,
    /// Delay the detour added (ps).
    pub added_ps: f64,
}

/// One differential pair.
#[derive(Clone, Debug, Serialize)]
pub struct PairSummary {
    /// Pair name.
    pub name: String,
    /// Routed as a coupled ribbon.
    pub coupled: bool,
    /// Ribbon layer.
    pub layer: Option<String>,
    /// Coupled length (mm).
    pub coupled_mm: f64,
    /// Longest uncoupled breakout (mm).
    pub uncoupled_mm: f64,
    /// Uncoupled length of the whole pair, KiCad's measure (mm).
    pub uncoupled_total_mm: f64,
    /// Skew before phase matching (ps).
    pub skew_ps_before: f64,
    /// Skew after phase matching (ps).
    pub skew_ps: f64,
    /// Skew in KiCad's length model (mm, P − N) on the finished board, where the pair's
    /// skew limit is a length (KiCad `skew (within_diff_pairs)`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub skew_mm: Option<f64>,
    /// Phase-matching bumps.
    pub bumps: usize,
    /// Router vias on the P and N legs.
    pub leg_vias: [usize; 2],
    /// Notes (uncoupled reason, breakout over limit).
    pub note: Option<String>,
}

impl RouteSummary {
    /// Measures every pair's uncoupled length (KiCad's model) on the finished board, after
    /// the optimiser and tuner, so branch rows of one pair agree.
    pub fn remeasure_pairs(&mut self, board: &router_core::Board) {
        for p in &mut self.pairs {
            if let Some((_, d)) = board.diff_pairs().find(|(_, d)| d.name == p.name) {
                p.uncoupled_total_mm = router_core::drc::uncoupled_length(board, d.p, d.n).0 / 1e6;
                if p.skew_mm.is_some() {
                    let l = router_core::drc::kicad_lengths(board, &[d.p, d.n]);
                    p.skew_mm = Some((l[&d.p] - l[&d.n]) / 1e6);
                }
            }
        }
    }

    /// Builds the summary from a router report.
    pub fn new(r: &router_engine::RouteReport, elapsed_ms: f64) -> Self {
        RouteSummary {
            converged: r.converged,
            iterations: r.iterations.iter().map(|i| (i.iteration, i.rerouted, i.conflicts, i.ms)).collect(),
            routed: r.connections.iter().filter(|c| c.routed).count(),
            failed: r.failed.clone(),
            pairs: r
                .pairs
                .iter()
                .map(|p| PairSummary {
                    name: p.name.clone(),
                    coupled: p.coupled,
                    layer: p.layer.clone(),
                    coupled_mm: p.coupled_mm,
                    uncoupled_mm: p.uncoupled_mm,
                    uncoupled_total_mm: p.uncoupled_total_mm,
                    skew_ps_before: p.skew_ps_before,
                    skew_ps: p.skew_ps,
                    skew_mm: p.skew_mm,
                    bumps: p.bumps,
                    leg_vias: p.leg_vias,
                    note: p.note.clone(),
                })
                .collect(),
            stitching_vias: r.stitching_vias,
            stitching_missing: r.stitching_missing,
            current_vias: r.current_vias,
            current_vias_short: r.current_vias_short,
            reference_gaps: r.reference_gaps.clone(),
            shoves: r.shoves,
            narrowed: r.connections.iter().filter(|c| c.narrowed).map(|c| c.net.clone()).collect(),
            detours: r
                .detours
                .iter()
                .map(|d| DetourSummary {
                    net: d.net.clone(),
                    group: d.group.clone(),
                    short_ps: d.short_ps,
                    added_ps: d.added_ps,
                })
                .collect(),
            tracks: r.tracks,
            vias: r.vias,
            length_mm: r.connections.iter().map(|c| c.length_mm).sum(),
            elapsed_ms,
        }
    }
}

/// Post-route optimisation (`--optimize`).
#[derive(Clone, Debug, Serialize)]
pub struct OptimizeSummary {
    /// 90° corners replaced by 45° chamfers.
    pub corners_mitred: usize,
    /// 90° corners left square for lack of room.
    pub corners_kept: usize,
    /// Redundant vias removed.
    pub vias_removed: usize,
    /// Acute junctions (acid traps) reshaped.
    pub acute_fixed: usize,
    /// Tracks closing a loop removed (with the stubs that left).
    pub loop_tracks_removed: usize,
    /// Dangling router tracks and vias removed.
    pub dangling_removed: usize,
    /// Narrowed tracks widened again towards their class width.
    pub widened: usize,
    /// Wall time (ms).
    pub elapsed_ms: f64,
}

impl OptimizeSummary {
    /// Builds the summary from an optimiser report.
    pub fn new(r: &router_engine::OptimizeReport, elapsed_ms: f64) -> Self {
        OptimizeSummary {
            corners_mitred: r.corners_mitred,
            corners_kept: r.corners_kept,
            vias_removed: r.vias_removed,
            acute_fixed: r.acute_fixed,
            loop_tracks_removed: r.loop_tracks_removed,
            dangling_removed: r.dangling_removed,
            widened: r.widened,
            elapsed_ms,
        }
    }
}

/// Propagation-delay length matching (`--tune`).
#[derive(Clone, Debug, Serialize)]
pub struct TuneSummary {
    /// Every tuned group ended within tolerance.
    pub all_within: bool,
    /// Per match group.
    pub groups: Vec<TuneGroupSummary>,
    /// Nets lengthened to their length window's minimum: (net, mm before, mm after,
    /// meander cycles). The outcome per window is in the run's `length_windows`.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub windows: Vec<(String, f64, f64, usize)>,
    /// Wall time (ms).
    pub elapsed_ms: f64,
}

/// One match group.
#[derive(Clone, Debug, Serialize)]
pub struct TuneGroupSummary {
    /// Group name.
    pub name: String,
    /// Target delay: the slowest member (ps).
    pub target_ps: f64,
    /// Allowed deviation from the target (ps).
    pub tolerance_ps: f64,
    /// Max − min member delay before tuning (ps).
    pub spread_before_ps: f64,
    /// Max − min member delay after tuning (ps).
    pub spread_after_ps: f64,
    /// Every member within tolerance.
    pub within: bool,
    /// Members (pairs listed once, under the P net).
    pub nets: Vec<TuneNetSummary>,
}

/// One tuned member.
#[derive(Clone, Debug, Serialize)]
pub struct TuneNetSummary {
    /// Net name (the P net for a pair).
    pub net: String,
    /// Tuned as a coupled pair.
    pub pair: bool,
    /// Delay before (ps).
    pub before_ps: f64,
    /// Delay after (ps).
    pub after_ps: f64,
    /// Meander cycles inserted.
    pub meanders: usize,
}

impl TuneSummary {
    /// Builds the summary from a tuner report.
    pub fn new(r: &router_engine::TuneReport, elapsed_ms: f64) -> Self {
        TuneSummary {
            all_within: r.groups.iter().all(|g| g.within),
            groups: r
                .groups
                .iter()
                .map(|g| TuneGroupSummary {
                    name: g.name.clone(),
                    target_ps: g.target_ps,
                    tolerance_ps: g.tolerance_ps,
                    spread_before_ps: g.spread_before_ps,
                    spread_after_ps: g.spread_after_ps,
                    within: g.within,
                    nets: g
                        .nets
                        .iter()
                        .map(|n| TuneNetSummary {
                            net: n.net.clone(),
                            pair: n.pair,
                            before_ps: n.before_ps,
                            after_ps: n.after_ps,
                            meanders: n.meanders,
                        })
                        .collect(),
                })
                .collect(),
            windows: Vec::new(),
            elapsed_ms,
        }
    }
}

/// A routed KiCad board written with `--kicad-out`.
#[derive(Clone, Debug, Serialize)]
pub struct KicadSummary {
    /// Output path.
    pub path: String,
    /// Track segments written.
    pub segments: usize,
    /// Vias written.
    pub vias: usize,
    /// Routing items of the input that were replaced.
    pub replaced: usize,
}
