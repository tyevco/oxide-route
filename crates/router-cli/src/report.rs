//! Machine-readable run summaries (JSON telemetry).

use std::collections::BTreeMap;

use serde::Serialize;

use router_bga::{ArrayFanout, BgaArray, EscapeKind};
use router_core::Board;
use router_core::board::BoardStats;
use router_core::connectivity::Ratsnest;
use router_core::drc::DrcReport;
use router_core::fixtures::{BallRole, BgaFixture};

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
            outputs: Vec::new(),
            elapsed_ms: 0.0,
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
