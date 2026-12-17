//! Design-rule checking.
//!
//! The DRC visits every (item, layer) occurrence in parallel (`rayon`), gathers neighbours
//! from the R*-tree within the largest clearance any class requires, and evaluates the exact
//! shape predicates against the layer-aware clearance of the two nets' classes. Results are
//! sorted, so reports are deterministic regardless of thread scheduling.

use std::cmp::Ordering;

use rayon::prelude::*;
use serde::{Deserialize, Serialize};

use crate::board::{Board, KeepoutKind, Via};
use crate::geom::{Point, Rect, Shape};
use crate::ids::{ItemRef, ViaId};
use crate::layer::{LayerId, LayerSet};
use crate::units::{Coord, to_mm};

pub mod layout;

mod clearance;
mod fab;
mod flex;
mod planes;
mod power;
mod signal;
#[cfg(test)]
mod tests;

use clearance::*;
pub use fab::*;
pub use flex::*;
pub use planes::*;
pub use power::*;
pub use signal::*;

/// Category of a rule violation.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub enum ViolationKind {
    /// Copper of two different nets overlaps or touches.
    Short,
    /// Copper of two different nets is closer than the required clearance.
    Clearance,
    /// Copper is closer to the board edge than allowed (or outside the board).
    EdgeClearance,
    /// A track or via intrudes into a keepout.
    Keepout,
    /// A track is narrower than its class (or the fab minimum) allows.
    TrackWidth,
    /// A via drill or pad is below the fabrication minimum.
    ViaSize,
    /// A via's hole is closer to another hole (any net) than `min_hole_to_hole`, or
    /// overlaps it (co-located vias).
    HoleToHole,
    /// Other copper is closer to a plated hole (a via's or a pad's drill) than
    /// `min_hole_clearance` (KiCad `hole_clearance`), whatever its pad clearance allows.
    HoleClearance,
    /// A plated hole's pad leaves less copper around the drill than `min_annular_ring`
    /// on some layer.
    AnnularRing,
    /// A via drills deeper than its drill diameter allows (`max_aspect_ratio`, or
    /// `max_microvia_aspect_ratio` for a laser microvia): it cannot be plated reliably.
    AspectRatio,
    /// More microvias stacked on one another than `max_stacked_microvias`.
    StackedMicrovias,
    /// A via leaves a longer unused barrel (stub) than its net's class allows
    /// (`NetClass::max_via_stub`): it needs another span, or backdrilling.
    ViaStub,
    /// Two tracks of one net meet at an acute angle (under 90°): the narrow wedge between
    /// them can trap etchant (an acid trap). A warning (`DrcReport::warnings`), not a
    /// violation: fabs disagree on whether it still matters.
    AcuteAngle,
    /// Two nets run side by side (within the class's `parallel_gap`) for longer in total
    /// than its `max_parallel_length`: crosstalk. A warning (`DrcReport::warnings`).
    ParallelRun,
    /// The vias at one place of a net whose class carries `current_a` cannot carry it
    /// (IPC-2221 on the plated barrel): it needs more vias there. A warning.
    ViaCurrent,
    /// Copper of a net whose class keeps an `edge_margin` runs inside it. A warning.
    EdgeMargin,
    /// A return-sensitive signal changes layer between references of different nets (say
    /// GND and a supply plane): a stitching via cannot carry the return across; it needs a
    /// stitching capacitor between the two planes nearby. A warning.
    StitchingCapacitor,
    /// A return-sensitive track crosses a split in its reference plane (two nets' copper)
    /// with no capacitor bridging the split near the crossing.
    SplitCrossing,
    /// A signal track crosses between partitions of a split ground off every declared
    /// bridge (sidecar `[[bridges]]`). A warning.
    BridgeCrossing,
    /// A net loses more than its class's `loss_budget_db` at the budget frequency. A
    /// warning.
    LossBudget,
    /// A branch off a net's path (a T to a pin, or a dangling track) whose delay exceeds
    /// 20 % of the class's rise time. A warning.
    TopologyStub,
    /// The clearance voids a plane leaves around two drilled items of other nets merge, or
    /// leave a web narrower than the fab's minimum line between them (a "Swiss cheese"
    /// plane: the return current detours round the merged slot). A warning.
    AntipadWeb,
    /// A guard trace (return-net copper alongside a net whose class gives a rise time) runs
    /// too far from a short to its plane, or has none (floating). A warning.
    GuardTrace,
    /// A component's exposed (thermal) pad has no vias under it, or too few for the power
    /// the part dissipates (`Component::power_w`). A warning.
    ThermalVias,
    /// A pad joins its pour through thermal spokes narrower in all than the width its
    /// class's current needs. A warning.
    ThermalRelief,
    /// A pad that joins its pour through thermal spokes has fewer than two spokes that
    /// reach the pour (KiCad `starved_thermal`): other copper blocks the rest. A warning.
    StarvedThermal,
    /// Solder-mask openings of pads of different nets leave a web narrower than the fab's
    /// minimum (or merge), or another net's track lies bare inside an opening. A warning.
    SolderMask,
    /// The ground planes are not stitched around the board perimeter at λ/20 of the
    /// highest frequency of concern. A warning.
    ViaFence,
    /// Another net's copper between the coupled legs of a differential pair. A warning.
    BetweenPairLegs,
    /// Copper of another net on an inner layer closer to a drilled hole's wall than the fab
    /// can register it (`drill_to_copper`).
    DrillToCopper,
    /// The holes need more sequential laminations than `max_sequential_laminations`.
    SequentialLaminations,
    /// A track narrower, or nearer another net's copper, than its layer's copper weight
    /// etches reliably (`copper_weight_limits`).
    CopperWeight,
    /// A track or via keeps the design's edge clearance but not the fab's minimum for its
    /// layer (`Board::edge_clearance`).
    FabEdgeClearance,
    /// A via drilled into an SMD pad that is not filled and capped.
    OpenViaInPad,
    /// A via shared between decoupling capacitors.
    SharedDecouplingVia,
    /// A plane's clearance hole around another net's drill smaller than drill + 16 mil.
    AntipadSize,
    /// A differential pair running straight along a glass-weave axis for too long.
    WeaveRun,
    /// A hole, an angled conductor or a solid pour in a flex bend area.
    FlexBend,
    /// Signal copper in another mixed-signal section than its class's.
    Partition,
    /// The two legs of a differential pair pass through different numbers of vias.
    PairViaCount,
    /// A differential pair's uncoupled length (KiCad's measure) is over its limit.
    PairUncoupled,
    /// A decoupling capacitor's plane via sits off the end of its pad instead of beside it.
    DecouplingViaAtEnd,
    /// A mixed-signal design splits its ground into separate nets.
    SplitGround,
    /// A part's signal pins sit in another mixed-signal section than their nets' classes
    /// (a converter not straddling the boundary).
    PartitionPlacement,
    /// A pair's legs differ in delay on one layer by more than its skew allowance (the
    /// difference is made up, if at all, somewhere else).
    LayerSkew,
    /// A track not at 0 / 45 / 90 / 135° (`drc::layout`).
    AngleGrid,
    /// A track within 10° of an axis or diagonal but not on it (left tilted).
    AngleDrift,
    /// Two tracks of one net cross on a layer without sharing an end (`drc::layout`).
    SelfCrossing,
    /// A chain of tracks turns by 150° or more within 4 mm.
    Hairpin,
    /// A low-speed chain bends more than needed or runs long.
    ExtraBends,
    /// Two tracks meet at a right angle away from pads and vias.
    Corner90,
    /// A track ends on the inside of another track of its net.
    MidTrackTee,
    /// A signal net branches at a free point or a via.
    BranchOffPad,
    /// A supply net branches at a free point, or leaves a pad or via at under 45°.
    PowerBranch,
    /// A zero-length track, or overlapping collinear tracks of one net.
    DuplicateSegment,
    /// A low-speed connection uses more than two vias per pad-to-pad connection.
    ViaBudget,
    /// A track end or via connects to nothing more.
    Dangling,
    /// A supply pour's outer edge wraps around another net's via.
    PourEdgeWrap,
    /// A pour piece narrower than 0.4 mm, a neck under it, or an island.
    PourSliver,
}

/// One rule violation.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Violation {
    /// Category.
    pub kind: ViolationKind,
    /// Layer the violation occurs on (if layer-specific).
    pub layer: Option<LayerId>,
    /// First offending item.
    pub a: ItemRef,
    /// Second offending item, for pairwise violations.
    pub b: Option<ItemRef>,
    /// Approximate location (for markers).
    pub location: Point,
    /// Required value (clearance, width, …) in nm.
    pub required: Coord,
    /// Actual value in nm (approximate).
    pub actual: f64,
    /// Human-readable description.
    pub message: String,
}

/// Result of a DRC run.
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct DrcReport {
    /// All violations, sorted by kind, layer and items.
    pub violations: Vec<Violation>,
    /// Number of (item, layer) occurrences visited.
    pub items_checked: usize,
    /// Number of exact pairwise shape tests performed.
    pub pairs_checked: usize,
    /// Manufacturability warnings that do not make the board unclean (acute angles).
    #[serde(default)]
    pub warnings: Vec<Violation>,
    /// Violations and warnings a `Board::waivers` entry accepts, with its reason.
    #[serde(default)]
    pub waived: Vec<(Violation, String)>,
}

impl DrcReport {
    /// `true` when no violations were found.
    pub fn is_clean(&self) -> bool {
        self.violations.is_empty()
    }

    /// Number of violations of one kind.
    pub fn count(&self, kind: ViolationKind) -> usize {
        self.violations.iter().filter(|v| v.kind == kind).count()
    }
}

/// Runs a full DRC over the board.
pub fn check(board: &Board) -> DrcReport {
    let occurrences: Vec<(ItemRef, LayerId)> = board
        .pads()
        .flat_map(|(id, p)| p.layers.iter().map(move |l| (ItemRef::Pad(id), l)))
        .chain(board.tracks().map(|(id, t)| (ItemRef::Track(id), t.layer)))
        .chain(board.vias().flat_map(|(id, v)| v.layers.iter().map(move |l| (ItemRef::Via(id), l))))
        .collect();

    let reach = board.rules.max_clearance();
    let results: Vec<(Vec<Violation>, usize)> =
        occurrences.par_iter().map(|&(item, layer)| check_occurrence(board, item, layer, reach)).collect();

    let mut violations: Vec<Violation> = Vec::new();
    let mut pairs_checked = 0;
    for (v, n) in results {
        violations.extend(v);
        pairs_checked += n;
    }
    violations.extend(check_items(board));
    violations.extend(check_holes(board));
    violations.sort_by(|x, y| {
        (x.kind, x.a, x.b, x.layer).cmp(&(y.kind, y.a, y.b, y.layer)).then(x.location.cmp(&y.location))
    });
    // Multi-layer items (through-hole pads, vias) violate on every layer they span; report
    // each (kind, a, b) once.
    violations.dedup_by(|x, y| x.kind == y.kind && x.a == y.a && x.b == y.b);
    let mut warnings = acute_angles(board);
    warnings.extend(parallel_runs(board));
    warnings.extend(via_currents(board));
    warnings.extend(edge_margins(board));
    warnings.extend(stitching_capacitors(board));
    warnings.extend(split_crossings(board));
    warnings.extend(bridge_crossings(board));
    warnings.extend(loss_budgets(board));
    warnings.extend(topology_stubs(board));
    warnings.extend(between_pair_legs(board));
    warnings.extend(antipad_webs(board));
    warnings.extend(guard_traces(board));
    warnings.extend(thermal_vias(board));
    warnings.extend(thermal_reliefs(board));
    warnings.extend(starved_thermals(board));
    warnings.extend(solder_mask(board));
    warnings.extend(via_fence(board));
    warnings.extend(drill_to_copper_checks(board));
    warnings.extend(sequential_laminations(board));
    warnings.extend(copper_weights(board));
    warnings.extend(fab_edge_clearances(board));
    warnings.extend(open_vias_in_pads(board));
    warnings.extend(shared_decoupling_vias(board));
    warnings.extend(antipad_sizes(board));
    warnings.extend(weave_runs(board));
    warnings.extend(flex_bends(board));
    warnings.extend(partitions(board));
    warnings.extend(partition_placements(board));
    warnings.extend(split_grounds(board));
    warnings.extend(decoupling_via_ends(board));
    warnings.extend(pair_via_counts(board));
    warnings.extend(pair_uncoupled(board));
    warnings.extend(layer_skews(board));
    warnings.extend(layout::layout_rules(board));
    let mut report =
        DrcReport { violations, items_checked: occurrences.len(), pairs_checked, warnings, waived: Vec::new() };
    apply_waivers(board, &mut report);
    report
}

/// Moves the items a waiver accepts (its kind, an item of its net, within its radius of
/// its point) from the violations and warnings into `waived`.
fn apply_waivers(board: &Board, report: &mut DrcReport) {
    if board.waivers.is_empty() {
        return;
    }
    let reason = |v: &Violation| {
        board
            .waivers
            .iter()
            .find(|w| {
                w.kind == v.kind
                    && v.location.dist(w.at) <= w.radius as f64
                    && [Some(v.a), v.b]
                        .into_iter()
                        .flatten()
                        .any(|it| board.item_net(it).is_some_and(|n| board.net(n).name == w.net))
            })
            .map(|w| w.reason.clone())
    };
    for list in [&mut report.violations, &mut report.warnings] {
        let mut kept = Vec::with_capacity(list.len());
        for v in list.drain(..) {
            match reason(&v) {
                Some(r) => report.waived.push((v, r)),
                None => kept.push(v),
            }
        }
        *list = kept;
    }
}

fn layer_names(board: &Board, layers: crate::layer::LayerSet) -> String {
    let names: Vec<&str> = layers.iter().map(|l| board.stackup().layer(l).name.as_str()).collect();
    if names.is_empty() { "no layer".into() } else { names.join("+") }
}

fn describe(board: &Board, item: ItemRef) -> String {
    let net = board.item_net(item).map_or_else(|| "<no net>".to_owned(), |n| board.net(n).name.clone());
    match item {
        ItemRef::Pad(id) => format!("pad {} ({net})", board.pad_label(id)),
        _ => format!("{} ({net})", item.kind_name()),
    }
}

fn marker(a: &Rect, b: &Rect, pad: Coord) -> Point {
    let (a, b) = (a.inflate(pad), b.inflate(pad));
    a.intersection(&b).map_or_else(|| a.center().midpoint(b.center()), |r| r.center())
}
