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

/// Heat one thermal via carries at a 10–20 °C rise: 150 mW for a 10 mil drill plated with
/// 1 oz copper (Sierra Circuits, *PCB Via Design Guide* p 25: 100–200 mW), scaled by the
/// barrel's copper cross-section for other drills and platings.
const THERMAL_VIA_W: f64 = 0.15;
const THERMAL_REF_DRILL: f64 = 254_000.0;
const THERMAL_REF_PLATING: f64 = 35_000.0;
/// Smallest pad taken for an exposed thermal pad (1 mm²).
const EXPOSED_PAD_MIN_AREA: f64 = 1e12;

/// Heat (W) a plated via of drill `drill` carries (see [`THERMAL_VIA_W`]).
pub fn thermal_via_watts(drill: Coord, plating: Coord) -> f64 {
    let ring = |d: f64, t: f64| (d / 2.0 + t).powi(2) - (d / 2.0).powi(2);
    THERMAL_VIA_W * ring(drill as f64, plating as f64) / ring(THERMAL_REF_DRILL, THERMAL_REF_PLATING)
}

/// Exposed pads without enough thermal vias. A component's exposed pad is its largest
/// surface pad (at least 1 mm² and twice any other pad of the part) covering the centre
/// of its other pads (a QFN or power package's slug; the part needs four other pads).
/// Its thermal vias are the vias of its net inside it and drilled pads of the same part
/// and net inside it (footprints that carry their own). A part with a `power_w` needs
/// their capacity to reach it (per via [`thermal_via_watts`]; Sierra Circuits, *PCB Via
/// Design Guide* pp 24–26, with 3×3 to 4×4 arrays at 1–2 W); without one, an exposed pad
/// with no via at all is reported (Bogatin, *PCB Design Guide* p 48).
pub fn thermal_vias(board: &Board) -> Vec<Violation> {
    let area = |s: &Shape| {
        let b = s.bbox();
        b.width() as f64 * b.height() as f64
    };
    let plating = board.rules.limits.via_plating;
    let mut out = Vec::new();
    for (_, comp) in board.components() {
        if comp.pads.len() < 5 {
            continue;
        }
        let smd: Vec<(crate::ids::PadId, &Shape, f64)> = comp
            .pads
            .iter()
            .filter_map(|&id| {
                let p = board.pad(id);
                if p.drill.is_some() {
                    return None;
                }
                let s = p.shape_on(p.layers.first()?)?;
                Some((id, s, area(s)))
            })
            .collect();
        let Some(&(eid, eshape, earea)) = smd.iter().max_by(|a, b| a.2.total_cmp(&b.2)) else { continue };
        let e = board.pad(eid);
        let Some(net) = e.net else { continue };
        if earea < EXPOSED_PAD_MIN_AREA || smd.iter().any(|&(id, _, a)| id != eid && 2.0 * a > earea) {
            continue;
        }
        let others: Vec<Point> = comp.pads.iter().filter(|&&id| id != eid).map(|&id| board.pad(id).position).collect();
        let n = others.len() as i64;
        let centre =
            Point::new(others.iter().map(|p| p.x).sum::<i64>() / n, others.iter().map(|p| p.y).sum::<i64>() / n);
        if !eshape.contains_point(centre) {
            continue;
        }
        let drills: Vec<Coord> = board
            .vias()
            .filter(|(_, v)| v.net == net && eshape.contains_point(v.position))
            .map(|(_, v)| v.drill.unwrap_or(0))
            .chain(comp.pads.iter().filter_map(|&id| {
                let p = board.pad(id);
                (p.net == Some(net) && eshape.contains_point(p.position)).then_some(p.drill).flatten()
            }))
            .filter(|&d| d > 0)
            .collect();
        let watts: f64 = drills.iter().map(|&d| thermal_via_watts(d, plating)).sum();
        let message = match comp.power_w {
            Some(power) if watts < power => {
                let per = drills.iter().map(|&d| thermal_via_watts(d, plating)).fold(0.0, f64::max);
                let per = if per > 0.0 {
                    per
                } else {
                    thermal_via_watts(board.rules.limits.min_via_drill.max(200_000), plating)
                };
                format!(
                    "thermal vias: {} ({:.1} W) has {} via(s) under its exposed pad {} carrying {:.2} W; about {} \
                     needed",
                    comp.refdes,
                    power,
                    drills.len(),
                    e.pin,
                    watts,
                    ((power - watts) / per).ceil() as usize + drills.len()
                )
            }
            None if drills.is_empty() => format!(
                "thermal vias: {} has no via under its exposed pad {}; heat leaves only through the surface",
                comp.refdes, e.pin
            ),
            _ => continue,
        };
        out.push(Violation {
            kind: ViolationKind::ThermalVias,
            layer: e.layers.first(),
            a: ItemRef::Pad(eid),
            b: None,
            location: e.position,
            required: 0,
            actual: watts,
            message,
        });
    }
    out
}

/// Spokes a thermal relief needs to reach its pour (KiCad's `min_resolved_spokes` default).
pub const MIN_RESOLVED_SPOKES: usize = 2;

/// Pads joined to a pour of their net through thermal spokes (the zone's connection, or the
/// pad's own) of which fewer than [`MIN_RESOLVED_SPOKES`] reach the pour (KiCad
/// `starved_thermal`). Four spokes are cast from the pad's centre, along its own axes
/// (diagonals for a round pad, as KiCad draws them), across the relief gap and 0.1 mm
/// into the pour; a spoke counts
/// when its copper keeps clear of other nets (`Board::clearance_conflicts`) and its end
/// lands in the pour's fill (`router_core::fill`, which voids around other copper). As in
/// KiCad, copper of the net joined to the pad on that layer (tracks, and vias on the pad or
/// its tracks) that the pour reaches counts as a spoke each, and a pad no spoke reaches is
/// left to the connectivity check. One warning per pad and layer.
pub fn starved_thermals(board: &Board) -> Vec<Violation> {
    use crate::board::{ProbeKind, ZoneConnection};
    use crate::geom::Core;
    let st = board.stackup();
    let mut out = Vec::new();
    for area in board.copper_areas() {
        let Some(t) = area.zone.and_then(|z| board.zone(z).thermal) else { continue };
        let pads: Vec<_> = board
            .net(area.net)
            .pads
            .iter()
            .copied()
            .filter(|&p| {
                let pad = board.pad(p);
                pad.layers.contains(area.layer)
                    && area.contains(pad.position)
                    && match pad.thermal.connection.unwrap_or(t.connection) {
                        ZoneConnection::Thermal => true,
                        ZoneConnection::ThroughHoleThermal => pad.drill.is_some(),
                        ZoneConnection::Solid | ZoneConnection::None => false,
                    }
            })
            .collect();
        if pads.is_empty() {
            continue;
        }
        let fill = crate::fill::Fill::of(board, &area);
        for pid in pads {
            let pad = board.pad(pid);
            let Some(shape) = pad.shape_on(area.layer) else { continue };
            let c = pad.position;
            // The pad's axes: a polygon's first edge, an oval's length; a circle: diagonals.
            let axis: (f64, f64) = match &shape.core {
                Core::Polygon(p) => {
                    let v = p.points();
                    let d = v[1] - v[0];
                    (d.x as f64, d.y as f64)
                }
                Core::Segment(s) if s.a != s.b => ((s.b.x - s.a.x) as f64, (s.b.y - s.a.y) as f64),
                _ => (1.0, 1.0),
            };
            let n = axis.0.hypot(axis.1).max(1.0);
            let u = (axis.0 / n, axis.1 / n);
            let dirs = [u, (-u.1, u.0), (-u.0, -u.1), (u.1, -u.0)];
            // How far the pad reaches along a direction from its centre.
            let reach = |d: (f64, f64)| -> f64 {
                let pts: Vec<Point> = match &shape.core {
                    Core::Point(p) => vec![*p],
                    Core::Segment(s) => vec![s.a, s.b],
                    Core::Polygon(p) => p.points().to_vec(),
                };
                pts.iter().map(|q| (q.x - c.x) as f64 * d.0 + (q.y - c.y) as f64 * d.1).fold(f64::MIN, f64::max)
                    + shape.inflate as f64
            };
            let spoke = pad.thermal.spoke_width.unwrap_or(t.spoke_width).max(1);
            let gap = t.gap.max(0);
            let at =
                |d: (f64, f64), r: f64| Point::new(c.x + (d.0 * r).round() as Coord, c.y + (d.1 * r).round() as Coord);
            let reached = dirs
                .iter()
                .filter(|&&d| {
                    let r = reach(d);
                    // Across the relief gap and one fill cell into the pour.
                    let end = at(d, r + (gap + 100 * crate::units::UM) as f64);
                    let track = Shape::track(at(d, r), end, spoke);
                    fill.piece_at(end).is_some()
                        && !board
                            .clearance_conflicts(&track, area.layer, Some(area.net), ProbeKind::Track)
                            .into_iter()
                            .any(|it| board.item_net(it) != Some(area.net))
                })
                .count();
            // KiCad leaves a pad no spoke reaches to the connectivity check (unconnected).
            if reached == 0 {
                continue;
            }
            // Copper of the net joined to the pad on this layer (tracks touching it, and vias
            // on it or on those tracks) that the pour reaches counts as a spoke each.
            let tracks: Vec<Shape> = board
                .tracks()
                .filter(|(_, tr)| tr.net == area.net && tr.layer == area.layer && shape.intersects(&tr.shape()))
                .map(|(_, tr)| tr.shape())
                .collect();
            let vias: Vec<Shape> = board
                .vias()
                .filter(|(_, v)| v.net == area.net)
                .filter_map(|(_, v)| v.shape_on(area.layer).cloned())
                .filter(|vs| vs.intersects(shape) || tracks.iter().any(|t| t.intersects(vs)))
                .collect();
            let joined = tracks.iter().chain(&vias).filter(|s| !fill.pieces_touching(s).is_empty()).count();
            let reached = reached + joined;
            if reached >= MIN_RESOLVED_SPOKES {
                continue;
            }
            let comp = board.component(pad.component);
            out.push(Violation {
                kind: ViolationKind::StarvedThermal,
                layer: Some(area.layer),
                a: ItemRef::Pad(pid),
                b: None,
                location: c,
                required: MIN_RESOLVED_SPOKES as Coord,
                actual: reached as f64,
                message: format!(
                    "starved thermal: {}-{} ({}) reaches its pour on {} through {reached} spoke(s) or track(s) ({} needed)",
                    comp.refdes,
                    pad.pin,
                    board.net(area.net).name,
                    st.layer(area.layer).name,
                    MIN_RESOLVED_SPOKES
                ),
            });
        }
    }
    out
}

/// Thermal reliefs too thin for the current. A pad of a net whose class carries
/// `current_a`, inside a pour of its net that joins it through spokes (the pour's
/// connection, or the pad's own), needs the spokes together as wide as the class's
/// current width on that layer (`NetClass::current_width`): Sierra Circuits, *DFA
/// Handbook* p 35 (a 40 mil requirement is four 10 mil spokes). Spokes are counted as
/// [`THERMAL_SPOKES`](crate::board::THERMAL_SPOKES). Vias always join a pour solid, so
/// they never have reliefs.
pub fn thermal_reliefs(board: &Board) -> Vec<Violation> {
    use crate::board::{THERMAL_SPOKES, ZoneConnection};
    let st = board.stackup();
    let mut out = Vec::new();
    let areas = board.copper_areas();
    for (pid, pad) in board.pads() {
        let Some(net) = pad.net else { continue };
        let class = board.rules.class(board.net(net).class);
        if class.current_a.is_none() {
            continue;
        }
        for area in areas.iter().filter(|a| a.net == net && pad.layers.contains(a.layer)) {
            let Some(t) = area.zone.and_then(|z| board.zone(z).thermal) else { continue };
            if !area.contains(pad.position) {
                continue;
            }
            let spokes = match pad.thermal.connection.unwrap_or(t.connection) {
                ZoneConnection::Thermal => true,
                ZoneConnection::ThroughHoleThermal => pad.drill.is_some(),
                ZoneConnection::Solid | ZoneConnection::None => false,
            };
            if !spokes {
                continue;
            }
            let spoke = pad.thermal.spoke_width.unwrap_or(t.spoke_width);
            let need = class.current_width(st, area.layer, &board.rules.limits);
            if THERMAL_SPOKES * spoke >= need {
                continue;
            }
            let comp = board.component(pad.component);
            out.push(Violation {
                kind: ViolationKind::ThermalRelief,
                layer: Some(area.layer),
                a: ItemRef::Pad(pid),
                b: None,
                location: pad.position,
                required: need,
                actual: (THERMAL_SPOKES * spoke) as f64,
                message: format!(
                    "thermal relief: {}-{} ({}) joins its pour on {} through {} spokes of {:.3} mm ({:.3} mm in \
                     all); its {:.1} A needs {:.3} mm: widen the spokes or connect it solid",
                    comp.refdes,
                    pad.pin,
                    board.net(net).name,
                    st.layer(area.layer).name,
                    THERMAL_SPOKES,
                    to_mm(spoke),
                    to_mm(THERMAL_SPOKES * spoke),
                    class.current_a.unwrap_or(0.0),
                    to_mm(need)
                ),
            });
        }
    }
    out
}

/// Solder-mask openings on the outer layers. A pad's opening is its copper grown by its
/// margin (`PadMask::margin`, else `limits.mask_expansion`); pads without mask data are
/// open wherever they have outer copper. Two openings of pads of different nets must leave
/// `limits.min_mask_web` of mask between them (Sierra Circuits, *DFM Handbook* pp 61–68:
/// about 4 mil for green, 5 mil for other colours), else solder can bridge them; and no
/// other net's track may lie bare inside an opening. Vias left bare through the mask
/// (`Board::via_mask_open`; tented by default, as tenting keeps solder off them, Sierra
/// Circuits, *PCB Via Design Guide* p 56) open like pads at the board's expansion and need
/// the same web to other nets' openings and to soldered pads of their own net. One warning
/// per pair.
pub fn solder_mask(board: &Board) -> Vec<Violation> {
    let st = board.stackup();
    let lim = &board.rules.limits;
    let web = lim.min_mask_web;
    let mut out = Vec::new();
    let sides = [(st.top(), true), (st.bottom(), false)];
    for (layer, top) in sides {
        if top && layer == st.bottom() && st.len() > 1 {
            continue;
        }
        let opening = |id: crate::ids::PadId| -> Option<(&Shape, Coord)> {
            let p = board.pad(id);
            let shape = p.shape_on(layer)?;
            let open = p.mask.is_none_or(|m| if top { m.top } else { m.bottom });
            open.then(|| (shape, p.mask.and_then(|m| m.margin).unwrap_or(lim.mask_expansion)))
        };
        let side = st.layer(layer).name.clone();
        for (a, pa) in board.pads() {
            let Some((sa, ma)) = opening(a) else { continue };
            let reach = sa.bbox().inflate(ma.max(0) + web + lim.mask_expansion.max(0) + 500_000);
            for item in board.query_rect(layer, reach) {
                match item {
                    ItemRef::Pad(b) if b > a => {
                        let pb = board.pad(b);
                        if pa.net.is_some() && pa.net == pb.net {
                            continue;
                        }
                        let Some((sb, mb)) = opening(b) else { continue };
                        let left = sa.gap(sb) - (ma + mb) as f64;
                        if left >= web as f64 {
                            continue;
                        }
                        let (ca, cb) = (board.component(pa.component), board.component(pb.component));
                        let what = if left <= 0.0 {
                            "merge".to_string()
                        } else {
                            format!("leave a {:.3} mm web (minimum {:.3} mm)", left / 1e6, to_mm(web))
                        };
                        out.push(Violation {
                            kind: ViolationKind::SolderMask,
                            layer: Some(layer),
                            a: ItemRef::Pad(a),
                            b: Some(ItemRef::Pad(b)),
                            location: Point::new(
                                (pa.position.x + pb.position.x) / 2,
                                (pa.position.y + pb.position.y) / 2,
                            ),
                            required: web,
                            actual: left,
                            message: format!(
                                "solder mask: the openings of {}-{} and {}-{} on {side} {what}",
                                ca.refdes, pa.pin, cb.refdes, pb.pin
                            ),
                        });
                    }
                    ItemRef::Track(t) if ma > 0 => {
                        let tr = board.track(t);
                        if Some(tr.net) == pa.net {
                            continue;
                        }
                        if tr.shape().gap(sa) < ma as f64 {
                            let c = board.component(pa.component);
                            out.push(Violation {
                                kind: ViolationKind::SolderMask,
                                layer: Some(layer),
                                a: ItemRef::Pad(a),
                                b: Some(item),
                                location: pa.position,
                                required: ma,
                                actual: tr.shape().gap(sa),
                                message: format!(
                                    "solder mask: {} copper lies bare in the opening of {}-{} on {side}",
                                    board.net(tr.net).name,
                                    c.refdes,
                                    pa.pin
                                ),
                            });
                        }
                    }
                    _ => {}
                }
            }
        }
        // Bare (untented) vias: their opening needs the web to every pad opening of
        // another net (bridging) and to soldered pads of their own net (solder runs down
        // the hole: a dog-bone needs a mask dam).
        for (vid, v) in board.vias() {
            if !board.via_mask_open(v, top) {
                continue;
            }
            let Some(sv) = v.shape_on(layer) else { continue };
            let mv = lim.mask_expansion;
            let sealed = board.via_filled_and_capped(v);
            let reach = sv.bbox().inflate(mv.max(0) + web + lim.mask_expansion.max(0) + 500_000);
            for item in board.query_rect(layer, reach) {
                let ItemRef::Pad(b) = item else { continue };
                let pb = board.pad(b);
                let Some((sb, mb)) = opening(b) else { continue };
                if pb.net == Some(v.net) {
                    let soldered = pb.mask.is_none_or(|m| if top { m.paste_top } else { m.paste_bottom });
                    // A via drilled into the pad is `OpenViaInPad`'s.
                    let inside =
                        v.drill.is_some_and(|d| sb.dist_cmp(&Shape::circle(v.position, d / 2), 0) == Ordering::Less);
                    if sealed || !soldered || inside || pb.drill.is_some() {
                        continue;
                    }
                }
                let left = sv.gap(sb) - (mv + mb) as f64;
                if left >= web as f64 {
                    continue;
                }
                let cb = board.component(pb.component);
                let what = if left <= 0.0 {
                    "merges with".to_string()
                } else {
                    format!("leaves a {:.3} mm web (minimum {:.3} mm) to", left / 1e6, to_mm(web))
                };
                out.push(Violation {
                    kind: ViolationKind::SolderMask,
                    layer: Some(layer),
                    a: ItemRef::Via(vid),
                    b: Some(item),
                    location: v.position,
                    required: web,
                    actual: left,
                    message: format!(
                        "solder mask: the bare {} via at ({:.3}, {:.3}) mm {what} the opening of {}-{} on {side}",
                        board.net(v.net).name,
                        to_mm(v.position.x),
                        board.report_y(v.position.y),
                        cb.refdes,
                        pb.pin
                    ),
                });
            }
        }
    }
    out
}

/// Widest band along the edge in which a via counts as part of the perimeter fence.
const FENCE_BAND: Coord = 5_000_000;

/// Perimeter stitching. The net poured on the most layers (at least two: the ground) must
/// be tied together along the board edge by vias at most λ/20 apart at the highest
/// frequency of concern (`Rules::emc_frequency_ghz`, else the knee of the fastest class
/// rise time), so the planes' edges form a cage (Sierra Circuits, *EMI and EMC Design
/// Guidelines* pp 52–53 and *RF & Microwave Design Guide*: under 9 mm at 1 GHz in FR4).
/// λ is taken in the board's dielectric (`Stackup::via_dk`). Fence vias are the net's vias
/// and drilled pads within λ/20 (at most 5 mm) of the outline, placed along it; each run
/// of the perimeter longer than λ/20 between them is reported. Without a frequency there
/// is nothing to space for.
pub fn via_fence(board: &Board) -> Vec<Violation> {
    use std::collections::BTreeMap;
    let rules = &board.rules;
    let f = rules
        .emc_frequency_ghz
        .or_else(|| rules.classes().filter_map(|(_, c)| c.rise_time_ps).map(crate::loss::knee_ghz).reduce(f64::max));
    let Some(f) = f.filter(|&f| f > 0.0) else { return Vec::new() };
    let st = board.stackup();
    let mut layers: BTreeMap<crate::ids::NetId, crate::layer::LayerSet> = BTreeMap::new();
    for a in board.copper_areas() {
        let e = layers.entry(a.net).or_default();
        *e = e.union(crate::layer::LayerSet::single(a.layer));
    }
    let Some((&net, _)) =
        layers.iter().filter(|(_, l)| l.count() >= 2).max_by_key(|(n, l)| (l.count(), std::cmp::Reverse(**n)))
    else {
        return Vec::new();
    };
    let lambda = crate::layer::C_MM_PER_PS * 1e6 * (1000.0 / f) / st.via_dk().sqrt();
    let spacing = lambda / 20.0;
    let band = (spacing as Coord).min(FENCE_BAND);
    let outline = board.outline();
    let edges: Vec<crate::geom::Segment> = outline.edges().collect();
    let mut start = Vec::with_capacity(edges.len());
    let mut perimeter = 0.0;
    for e in &edges {
        start.push(perimeter);
        perimeter += e.a.dist(e.b);
    }
    // Arc length along the outline of each fence via.
    let holes = board
        .vias()
        .filter(|(_, v)| v.net == net && v.drill.is_some())
        .map(|(_, v)| v.position)
        .chain(board.pads().filter(|(_, p)| p.net == Some(net) && p.drill.is_some()).map(|(_, p)| p.position));
    let mut at: Vec<f64> = Vec::new();
    for p in holes {
        let Some((i, d)) =
            edges.iter().enumerate().map(|(i, e)| (i, e.dist_to_point(p))).min_by(|a, b| a.1.total_cmp(&b.1))
        else {
            continue;
        };
        if d > band as f64 || !outline.contains(p) {
            continue;
        }
        let (cx, cy) = edges[i].closest_point_f64(p);
        at.push(start[i] + (cx - edges[i].a.x as f64).hypot(cy - edges[i].a.y as f64));
    }
    at.sort_by(f64::total_cmp);
    let point_at = |s: f64| -> Point {
        let s = s.rem_euclid(perimeter);
        let i = start.partition_point(|&x| x <= s).saturating_sub(1);
        let e = &edges[i];
        let len = e.a.dist(e.b).max(1.0);
        let t = (s - start[i]) / len;
        Point::new(
            e.a.x + ((e.b.x - e.a.x) as f64 * t).round() as Coord,
            e.a.y + ((e.b.y - e.a.y) as f64 * t).round() as Coord,
        )
    };
    let name = &board.net(net).name;
    // Warnings hang on an item of the fence net (a net with no copper item has no fence).
    let Some(anchor) = board
        .vias()
        .find(|(_, v)| v.net == net)
        .map(|(id, _)| ItemRef::Via(id))
        .or_else(|| board.pads().find(|(_, p)| p.net == Some(net)).map(|(id, _)| ItemRef::Pad(id)))
    else {
        return Vec::new();
    };
    let mut out = Vec::new();
    let mut report = |from: f64, len: f64| {
        let mid = point_at(from + len / 2.0);
        out.push(Violation {
            kind: ViolationKind::ViaFence,
            layer: None,
            a: anchor,
            b: None,
            location: mid,
            required: spacing.round() as Coord,
            actual: len,
            message: format!(
                "via fence: {name} is not stitched along {:.1} mm of the board edge around ({:.3}, {:.3}) mm; \
                 at {f:.2} GHz its fence vias should be at most {:.1} mm (λ/20) apart",
                len / 1e6,
                to_mm(mid.x),
                board.report_y(mid.y),
                spacing / 1e6
            ),
        });
    };
    if at.is_empty() {
        report(0.0, perimeter);
        return out;
    }
    for k in 0..at.len() {
        let (a, b) = (at[k], if k + 1 < at.len() { at[k + 1] } else { at[0] + perimeter });
        if b - a > spacing {
            report(a, b - a);
        }
    }
    out
}

/// Step along guard copper at which it is checked.
const GUARD_STEP: Coord = 250_000;

/// Guard traces that are not shorted often enough. A guard is a track of a return net (a
/// net with a copper area on a `Plane` or `Mixed` layer) with copper of a net whose class
/// gives `rise_time_ps` on the same layer within twice their clearance (room for nothing
/// else between them). Left open, a guard picks up noise and passes it on: it makes
/// crosstalk worse. Shorted at its ends and along its length, with at least three shorts
/// within the rise time's spatial extent, it suppresses it (Bogatin, *SI/PI Simplified*
/// pp 545–550; Montrose, *PCB Design Techniques for EMC* pp 152–154). So every guarding
/// point must lie within a sixth of that extent (rise time over the layer's ps/mm) of a
/// short: a via or drilled pin of its net, or its own pour on the layer. One warning per
/// guard net, layer and guarded net, at its worst point.
pub fn guard_traces(board: &Board) -> Vec<Violation> {
    use std::collections::BTreeMap;
    let st = board.stackup();
    let areas = board.copper_areas();
    let returns: std::collections::BTreeSet<crate::ids::NetId> =
        areas.iter().filter(|a| st.layer(a.layer).kind != crate::layer::LayerKind::Signal).map(|a| a.net).collect();
    let sensitive = |n: crate::ids::NetId| board.rules.class(board.net(n).class).rise_time_ps;
    if !board.tracks().any(|(_, t)| sensitive(t.net).is_some()) {
        return Vec::new();
    }
    // Worst point per (guard net, layer, guarded net): (distance to a short, its limit, point).
    let mut worst: BTreeMap<(crate::ids::NetId, LayerId, crate::ids::NetId), (f64, f64, Point)> = BTreeMap::new();
    for (_, t) in board.tracks() {
        if !returns.contains(&t.net) {
            continue;
        }
        let shorts: Vec<Point> = board
            .vias()
            .filter(|(_, v)| v.net == t.net && v.layers.contains(t.layer))
            .map(|(_, v)| v.position)
            .chain(
                board
                    .pads()
                    .filter(|(_, p)| p.net == Some(t.net) && p.drill.is_some() && p.layers.contains(t.layer))
                    .map(|(_, p)| p.position),
            )
            .collect();
        let poured = |q: Point| areas.iter().any(|a| a.net == t.net && a.layer == t.layer && a.contains(q));
        let len = t.seg.a.dist(t.seg.b);
        let n = ((len / GUARD_STEP as f64).ceil() as i64).max(1);
        for k in 0..=n {
            let q =
                Point::new(t.seg.a.x + (t.seg.b.x - t.seg.a.x) * k / n, t.seg.a.y + (t.seg.b.y - t.seg.a.y) * k / n);
            let reach = t.width + 4 * board.rules.max_clearance();
            for item in board.query_rect(t.layer, Rect::from_center(q, reach, reach)) {
                let ItemRef::Track(v) = item else { continue };
                let v = board.track(v);
                let Some(rise) = sensitive(v.net) else { continue };
                if v.net == t.net {
                    continue;
                }
                let gap = 2 * board.required_clearance(t.layer, Some(t.net), Some(v.net)) + (t.width + v.width) / 2;
                if !v.shape().clearance_ok(&Shape::circle(q, 0), gap - v.width / 2) {
                    let limit = rise / st.layer(t.layer).ps_per_mm() * 1e6 / 6.0;
                    let d =
                        if poured(q) { 0.0 } else { shorts.iter().map(|&s| s.dist(q)).fold(f64::INFINITY, f64::min) };
                    let e = worst.entry((t.net, t.layer, v.net)).or_insert((-1.0, limit, q));
                    if d / limit > e.0 / e.1 {
                        *e = (d, limit, q);
                    }
                }
            }
        }
    }
    let mut out = Vec::new();
    for ((g, l, v), (d, limit, q)) in worst {
        if d <= limit {
            continue;
        }
        let what = if d.is_infinite() {
            "is floating (no via, pin or pour shorts it)".to_string()
        } else {
            format!("runs {:.2} mm from its nearest short (at most {:.2} mm)", d / 1e6, limit / 1e6)
        };
        out.push(Violation {
            kind: ViolationKind::GuardTrace,
            layer: Some(l),
            a: ItemRef::Track(
                board
                    .tracks()
                    .find(|(_, t)| t.net == g && t.layer == l && t.seg.dist_to_point(q) < 1.0)
                    .map(|x| x.0)
                    .unwrap(),
            ),
            b: None,
            location: q,
            required: limit.round() as Coord,
            actual: if d.is_finite() { d } else { -1.0 },
            message: format!(
                "guard trace: {} next to {} on {} at ({:.3}, {:.3}) mm {what}; short it to its plane at both \
                 ends and at least three times per rise-time length",
                board.net(g).name,
                board.net(v).name,
                st.layer(l).name,
                to_mm(q.x),
                board.report_y(q.y),
            ),
        });
    }
    out
}

/// Differential pairs whose legs pass through different numbers of vias: each via is a
/// discontinuity and a delay, so the legs should take the same number (TI, *High-Speed
/// Interface Layout Guidelines* p 12; Sierra Circuits, *High-Speed PCB Design Guide*
/// p 92). Every via of each leg's net counts, escapes included. One warning per pair.
/// `true` if both legs of a pair are point to point (at most two pads each): the pair
/// rules that compare legs (via counts, per-layer skew) assume it, and the router couples
/// only such pairs. A multi-drop net named `_P` / `_N` is routed single-ended.
fn point_to_point(board: &Board, pair: &crate::board::DiffPair) -> bool {
    board.net(pair.p).pads.len() <= 2 && board.net(pair.n).pads.len() <= 2
}

/// Uncoupled length of a pair as KiCad measures it (`diff_pair_uncoupled`), in nm:
/// `max(P length, N length)` minus the coupled length. From P's side, every N track on
/// the same layer that is parallel to a P track (N's ends within 1 nm of one offset from
/// P's line), does not cross it and whose projection overlaps it adds the length of its
/// clipped part, when the edge-to-edge gap there is within the pair's declared
/// `diff_pair_gap` min / max (`NetClass::pair_gap_range`) and no other copper lies between
/// them (the two tracks, tracks and vias touching the clipped ends, and pads either track
/// leaves are exempt). Returns (uncoupled, total).
pub fn uncoupled_length(board: &Board, p: crate::ids::NetId, n: crate::ids::NetId) -> (f64, f64) {
    type Seg = (LayerId, (f64, f64), (f64, f64), f64, crate::ids::TrackId);
    let segs = |net| -> Vec<Seg> {
        board
            .tracks()
            .filter(|(_, t)| t.net == net)
            .map(|(id, t)| {
                let f = |q: crate::Point| (q.x as f64, q.y as f64);
                (t.layer, f(t.seg.a), f(t.seg.b), t.width as f64, id)
            })
            .collect()
    };
    let (ps, ns) = (segs(p), segs(n));
    let len = |s: &Seg| ((s.2.0 - s.1.0).powi(2) + (s.2.1 - s.1.1).powi(2)).sqrt();
    let total = ps.iter().map(len).sum::<f64>().max(ns.iter().map(len).sum::<f64>());
    // The pair's declared gap limits per layer (KiCad's diff_pair_gap min / max).
    let class = board
        .diff_pair_of(p)
        .and_then(|id| board.diff_pair(id).class)
        .map_or_else(|| board.rules.class(board.net(p).class), |c| board.rules.class(c));
    let eps = DRC_EPSILON as f64;
    // KiCad's measure: from P's side, every N segment on the layer whose projection
    // overlaps a P segment (and does not cross it) adds the length of its clipped part,
    // if the gap between the clipped parts is within the declared limits and nothing
    // else lies between them.
    let mut coupled = 0.0;
    for sp in &ps {
        let (a, b) = (sp.1, sp.2);
        let d = (b.0 - a.0, b.1 - a.1);
        let l2 = d.0 * d.0 + d.1 * d.1;
        if l2 <= 2.0 {
            continue;
        }
        let (gmin, gmax) = class.pair_gap_range(sp.0);
        let t = |q: (f64, f64)| ((q.0 - a.0) * d.0 + (q.1 - a.1) * d.1) / l2;
        let off = |q: (f64, f64)| ((q.0 - a.0) * d.1 - (q.1 - a.1) * d.0) / l2.sqrt();
        for sn in ns.iter().filter(|sn| sn.0 == sp.0) {
            let (c, e) = (sn.1, sn.2);
            if len(sn).powi(2) <= 2.0 || crosses(a, b, c, e) {
                continue;
            }
            // Parallel partners only (counting every angle matches KiCad's figures far worse).
            if (off(c) - off(e)).abs() > 1.0 {
                continue;
            }
            let (tc, te) = (t(c), t(e));
            if (te - tc).abs() < 1e-12 {
                continue;
            }
            let (lo, hi) = (tc.min(te).max(0.0), tc.max(te).min(1.0));
            if hi <= lo {
                continue;
            }
            let at = |u: f64, q0: (f64, f64), q1: (f64, f64)| (q0.0 + (q1.0 - q0.0) * u, q0.1 + (q1.1 - q0.1) * u);
            let (p0, p1) = (at(lo, a, b), at(hi, a, b));
            let s_of = |tt: f64| (tt - tc) / (te - tc);
            let (n0, n1) = (at(s_of(lo), c, e), at(s_of(hi), c, e));
            let (np, nn, dist) = nearest(p0, p1, n0, n1);
            let gap = dist - (sp.3 + sn.3) / 2.0;
            if gmin.is_some_and(|m| gap < m as f64 - eps) || gmax.is_some_and(|m| gap > m as f64 + eps) {
                continue;
            }
            // Nothing else between the legs (only the two tracks themselves, tracks and vias
            // touching the clipped ends, and pads either track leaves are exempt).
            let pt = |q: (f64, f64)| crate::Point::new(q.0.round() as Coord, q.1.round() as Coord);
            let probe = crate::Shape::track(pt(np), pt(nn), 0);
            let ends = [pt(p0), pt(p1), pt(n0), pt(n1)];
            let parents = [ItemRef::Track(sp.4), ItemRef::Track(sn.4)];
            let blocked = board.query_rect(sp.0, probe.bbox()).any(|it| {
                if !it.is_copper() || parents.contains(&it) {
                    return false;
                }
                let Some(shape) = board.item_shape(it, sp.0) else { return false };
                let touches = |q: crate::Point| shape.intersects(&crate::Shape::circle(q, 0));
                let exempt = match it {
                    ItemRef::Track(_) | ItemRef::Via(_) => ends.iter().any(|&q| touches(q)),
                    ItemRef::Pad(_) => {
                        let exits = |q0: (f64, f64), q1: (f64, f64)| touches(pt(q0)) != touches(pt(q1));
                        exits(sp.1, sp.2) || exits(c, e)
                    }
                    ItemRef::Keepout(_) => true,
                };
                !exempt && shape.intersects(&probe)
            });
            if !blocked {
                coupled += ((n1.0 - n0.0).powi(2) + (n1.1 - n0.1).powi(2)).sqrt();
            }
        }
    }
    ((total - coupled).max(0.0), total)
}

/// `true` if segments a→b and c→e cross or touch.
fn crosses(a: (f64, f64), b: (f64, f64), c: (f64, f64), e: (f64, f64)) -> bool {
    let cross = |o: (f64, f64), p: (f64, f64), q: (f64, f64)| (p.0 - o.0) * (q.1 - o.1) - (p.1 - o.1) * (q.0 - o.0);
    let (d1, d2, d3, d4) = (cross(c, e, a), cross(c, e, b), cross(a, b, c), cross(a, b, e));
    if ((d1 > 0.0 && d2 < 0.0) || (d1 < 0.0 && d2 > 0.0)) && ((d3 > 0.0 && d4 < 0.0) || (d3 < 0.0 && d4 > 0.0)) {
        return true;
    }
    let on = |p: (f64, f64), q: (f64, f64), r: (f64, f64)| {
        r.0 >= p.0.min(q.0) && r.0 <= p.0.max(q.0) && r.1 >= p.1.min(q.1) && r.1 <= p.1.max(q.1)
    };
    (d1 == 0.0 && on(c, e, a)) || (d2 == 0.0 && on(c, e, b)) || (d3 == 0.0 && on(a, b, c)) || (d4 == 0.0 && on(a, b, e))
}

/// Nearest points of segments p0→p1 and n0→n1, and their distance.
fn nearest(p0: (f64, f64), p1: (f64, f64), n0: (f64, f64), n1: (f64, f64)) -> ((f64, f64), (f64, f64), f64) {
    let onto = |q: (f64, f64), a: (f64, f64), b: (f64, f64)| {
        let d = (b.0 - a.0, b.1 - a.1);
        let l2 = d.0 * d.0 + d.1 * d.1;
        let u = if l2 > 0.0 { (((q.0 - a.0) * d.0 + (q.1 - a.1) * d.1) / l2).clamp(0.0, 1.0) } else { 0.0 };
        (a.0 + d.0 * u, a.1 + d.1 * u)
    };
    let dist = |x: (f64, f64), y: (f64, f64)| ((x.0 - y.0).powi(2) + (x.1 - y.1).powi(2)).sqrt();
    let cands = [(p0, onto(p0, n0, n1)), (p1, onto(p1, n0, n1)), (onto(n0, p0, p1), n0), (onto(n1, p0, p1), n1)];
    let (x, y) = cands.into_iter().min_by(|u, v| dist(u.0, u.1).total_cmp(&dist(v.0, v.1))).expect("four");
    (x, y, dist(x, y))
}

/// Pairs whose uncoupled length (KiCad's measure, [`uncoupled_length`]) exceeds their
/// whole-pair limit (twice the class's per-end `max_uncoupled_length`).
pub fn pair_uncoupled(board: &Board) -> Vec<Violation> {
    let mut out = Vec::new();
    for (_, pair) in board.diff_pairs() {
        let class = board.rules.class(pair.class.unwrap_or(board.net(pair.p).class));
        let Some(per_end) = class.max_uncoupled_length else { continue };
        let Some((tid, t)) = board.tracks().find(|(_, t)| t.net == pair.p) else { continue };
        let (unc, _) = uncoupled_length(board, pair.p, pair.n);
        let limit = 2 * per_end;
        if unc <= limit as f64 + DRC_EPSILON as f64 {
            continue;
        }
        out.push(Violation {
            kind: ViolationKind::PairUncoupled,
            layer: Some(t.layer),
            a: ItemRef::Track(tid),
            b: None,
            location: t.seg.a,
            required: limit,
            actual: unc / 1e6,
            message: format!("uncoupled length: {} {:.2} mm > {:.2} mm", pair.name, unc / 1e6, limit as f64 / 1e6),
        });
    }
    out
}

pub fn pair_via_counts(board: &Board) -> Vec<Violation> {
    let mut count: std::collections::HashMap<crate::ids::NetId, (usize, Option<crate::ids::ViaId>)> =
        Default::default();
    for (id, v) in board.vias() {
        let e = count.entry(v.net).or_default();
        e.0 += 1;
        e.1.get_or_insert(id);
    }
    let mut out = Vec::new();
    for (_, pair) in board.diff_pairs().filter(|(_, d)| point_to_point(board, d)) {
        let (p, n) = (count.get(&pair.p).copied().unwrap_or_default(), count.get(&pair.n).copied().unwrap_or_default());
        if p.0 == n.0 {
            continue;
        }
        let Some(via) = (if p.0 > n.0 { p.1 } else { n.1 }) else { continue };
        out.push(Violation {
            kind: ViolationKind::PairViaCount,
            layer: None,
            a: ItemRef::Via(via),
            b: None,
            location: board.via(via).position,
            required: 0,
            actual: p.0.abs_diff(n.0) as f64,
            message: format!(
                "pair via count: {} has {} via(s) on {} and {} on {}",
                pair.name,
                p.0,
                board.net(pair.p).name,
                n.0,
                board.net(pair.n).name
            ),
        });
    }
    out
}

/// Floor of the per-layer skew allowance (ps) when a pair's class gives a tighter one or
/// none: what a phase bump next to the mismatch corrects without trouble.
pub const LAYER_SKEW_FLOOR_PS: f64 = 1.0;

/// Pairs whose legs differ in delay on one layer: skew should be corrected near where it
/// arises and each layer segment matched separately, since a mismatch made up on another
/// layer leaves the signal unbalanced in between (Sierra Circuits, *High-Speed PCB Design
/// Guide* pp 36–37, 93; TI, *High-Speed Interface Layout Guidelines* p 6). The allowance
/// is the class's `intra_pair_skew_tolerance_ps`, at least `LAYER_SKEW_FLOOR_PS`. One
/// warning per pair, at its worst layer.
pub fn layer_skews(board: &Board) -> Vec<Violation> {
    use std::collections::HashMap;
    let st = board.stackup();
    let mut len: HashMap<(crate::ids::NetId, LayerId), (f64, Option<crate::ids::TrackId>)> = HashMap::new();
    for (id, t) in board.tracks() {
        let e = len.entry((t.net, t.layer)).or_default();
        e.0 += (t.seg.b - t.seg.a).length();
        e.1.get_or_insert(id);
    }
    let mut out = Vec::new();
    for (_, pair) in board.diff_pairs().filter(|(_, d)| point_to_point(board, d)) {
        let class = board.rules.class(pair.class.unwrap_or(board.net(pair.p).class));
        let limit = class.intra_pair_skew_tolerance_ps.unwrap_or(0.0).max(LAYER_SKEW_FLOOR_PS);
        let mut worst: Option<(f64, LayerId, crate::ids::TrackId)> = None;
        for l in st.all().iter() {
            let (p, n) = (
                len.get(&(pair.p, l)).copied().unwrap_or_default(),
                len.get(&(pair.n, l)).copied().unwrap_or_default(),
            );
            let Some(t) = (if p.0 >= n.0 { p.1 } else { n.1 }) else { continue };
            let skew = (p.0 - n.0) / crate::units::MM as f64 * st.layer(l).ps_per_mm();
            if skew.abs() > limit && worst.is_none_or(|w| skew.abs() > w.0.abs()) {
                worst = Some((skew, l, t));
            }
        }
        let Some((skew, l, t)) = worst else { continue };
        out.push(Violation {
            kind: ViolationKind::LayerSkew,
            layer: Some(l),
            a: ItemRef::Track(t),
            b: None,
            location: board.track(t).seg.a,
            required: 0,
            actual: skew.abs(),
            message: format!(
                "layer skew: {} legs differ by {:.1} ps on {} (allowed {:.1} ps per layer)",
                pair.name,
                skew.abs(),
                st.layer(l).name,
                limit
            ),
        });
    }
    out
}

/// Mixed-signal sections (`Board::partitions`): with one ground plane, the board is
/// divided into analog and digital sections and each class's signals are routed only in
/// its own section, on every layer, so return currents stay under their traces and out of
/// the other section's ground (Ott, *EMC Engineering* pp 684–686; Montrose, *PCB Design
/// Techniques for EMC* pp 166–171). A net of a partition's class with track length outside
/// it, or a net of no partition's class with track length inside one, is reported once
/// with that length. Power and ground nets, and nets with copper areas, are not judged.
pub fn partitions(board: &Board) -> Vec<Violation> {
    let mut out = Vec::new();
    if board.partitions.is_empty() {
        return out;
    }
    let with_area: std::collections::HashSet<_> = board.copper_areas().iter().map(|a| a.net).collect();
    let mut stray: std::collections::BTreeMap<crate::ids::NetId, (f64, crate::ids::TrackId, Point, String)> =
        Default::default();
    for (id, t) in board.tracks() {
        let net = board.net(t.net);
        if net.kind != crate::board::NetKind::Signal || with_area.contains(&t.net) {
            continue;
        }
        let home: Vec<_> = board.partitions.iter().filter(|p| p.classes.contains(&net.class)).collect();
        let mid = t.seg.a.midpoint(t.seg.b);
        let why = if home.is_empty() {
            board.partitions.iter().find(|p| p.outline.contains(mid)).map(|p| format!("inside {}", p.name))
        } else if home.iter().any(|p| p.outline.contains(mid)) {
            None
        } else {
            Some(format!("outside {}", home.iter().map(|p| p.name.as_str()).collect::<Vec<_>>().join(" / ")))
        };
        let Some(why) = why else { continue };
        let e = stray.entry(t.net).or_insert((0.0, id, mid, why));
        e.0 += (t.seg.b - t.seg.a).length();
    }
    for (net, (len, track, at, why)) in stray {
        out.push(Violation {
            kind: ViolationKind::Partition,
            layer: Some(board.track(track).layer),
            a: ItemRef::Track(track),
            b: None,
            location: at,
            required: 0,
            actual: len,
            message: format!(
                "partition: {} ({}) runs {:.1} mm {why}, from ({:.3}, {:.3}) mm",
                board.net(net).name,
                board.rules.class(board.net(net).class).name,
                len / 1e6,
                to_mm(at.x),
                board.report_y(at.y)
            ),
        });
    }
    out
}

/// Split grounds: a mixed-signal board does better with one ground and sections than with
/// analog and digital grounds as separate nets, whose returns are forced through the one
/// point that joins them (Ott, *EMC Engineering* pp 684–688). Judged where the design is
/// mixed-signal: sections declared (`Board::partitions`), or a ground net named for one
/// side (`AGND`, `DGND`, `GNDA`, `GNDD`). One warning naming the ground nets with pads.
pub fn split_grounds(board: &Board) -> Vec<Violation> {
    let mut grounds: Vec<(crate::ids::NetId, crate::ids::PadId)> = Vec::new();
    for (id, pad) in board.pads() {
        let Some(n) = pad.net else { continue };
        if board.net(n).kind == crate::board::NetKind::Ground && !grounds.iter().any(|g| g.0 == n) {
            grounds.push((n, id));
        }
    }
    let sided = |name: &str| {
        let base = name.rsplit('/').next().unwrap_or(name).to_ascii_uppercase();
        ["AGND", "DGND", "GNDA", "GNDD"].iter().any(|k| base.starts_with(k))
    };
    if grounds.len() < 2 || (board.partitions.is_empty() && !grounds.iter().any(|g| sided(&board.net(g.0).name))) {
        return Vec::new();
    }
    grounds.sort_by(|a, b| board.net(a.0).name.cmp(&board.net(b.0).name));
    let names: Vec<&str> = grounds.iter().map(|g| board.net(g.0).name.as_str()).collect();
    let at = board.pad(grounds[1].1).position;
    vec![Violation {
        kind: ViolationKind::SplitGround,
        layer: None,
        a: ItemRef::Pad(grounds[1].1),
        b: None,
        location: at,
        required: 0,
        actual: grounds.len() as f64,
        message: format!(
            "split ground: {} ground nets ({}); one ground with sections keeps returns local",
            names.len(),
            names.join(", ")
        ),
    }]
}

/// Parts in mixed-signal sections (`Board::partitions`): a part's signal pins sit where
/// their nets belong, so a converter joining an analog and a digital class straddles the
/// boundary, its analog pins in the analog section and its digital pins outside (Ott,
/// *EMC Engineering* pp 686–688). One warning per part, counting the pins on the wrong
/// side, at the first. Power, ground and area nets are not judged.
pub fn partition_placements(board: &Board) -> Vec<Violation> {
    let mut out = Vec::new();
    if board.partitions.is_empty() {
        return out;
    }
    let with_area: std::collections::HashSet<_> = board.copper_areas().iter().map(|a| a.net).collect();
    let mut wrong: std::collections::BTreeMap<crate::ids::ComponentId, (usize, crate::ids::PadId, Vec<String>)> =
        Default::default();
    for (id, pad) in board.pads() {
        let Some(n) = pad.net.filter(|n| !with_area.contains(n)) else { continue };
        let net = board.net(n);
        if net.kind != crate::board::NetKind::Signal {
            continue;
        }
        let home: Vec<_> = board.partitions.iter().filter(|p| p.classes.contains(&net.class)).collect();
        let ok = if home.is_empty() {
            !board.partitions.iter().any(|p| p.outline.contains(pad.position))
        } else {
            home.iter().any(|p| p.outline.contains(pad.position))
        };
        if !ok {
            let e = wrong.entry(pad.component).or_insert((0, id, Vec::new()));
            e.0 += 1;
            let class = board.rules.class(net.class).name.clone();
            if !e.2.contains(&class) {
                e.2.push(class);
            }
        }
    }
    for (c, (count, pad, classes)) in wrong {
        let at = board.pad(pad).position;
        out.push(Violation {
            kind: ViolationKind::PartitionPlacement,
            layer: None,
            a: ItemRef::Pad(pad),
            b: None,
            location: at,
            required: 0,
            actual: count as f64,
            message: format!(
                "partition placement: {} has {count} signal pin(s) ({}) in the wrong section, first at ({:.3}, {:.3}) mm",
                board.component(c).refdes,
                classes.join(", "),
                to_mm(at.x),
                board.report_y(at.y)
            ),
        });
    }
    out
}

/// How far plated holes keep from a flex bend (Sierra Circuits, *Flex Design Guide* p 12).
pub const BEND_HOLE_MARGIN: Coord = 500_000;

/// Flex bend areas (`Board::bend_areas`): no plated hole within [`BEND_HOLE_MARGIN`] of
/// one, conductors crossing at right angles to the bend axis, and planes across it
/// cross-hatched, since a solid flood does not bend (Sierra Circuits, *Flex Design Guide*
/// pp 12, 14–15). One warning per bend and kind, counted, at the first offender.
pub fn flex_bends(board: &Board) -> Vec<Violation> {
    let mut out = Vec::new();
    for bend in &board.bend_areas {
        let region = Shape::polygon(bend.outline.clone());
        let near = Shape { core: region.core.clone(), inflate: BEND_HOLE_MARGIN };
        let (ax, ay) = {
            let a = (bend.axis_mdeg as f64 / 1000.0).to_radians();
            (a.cos(), a.sin())
        };
        let mut holes: Vec<(ItemRef, Point)> = Vec::new();
        let mut angled: Vec<(ItemRef, Point)> = Vec::new();
        // Zones are not indexed items: a solid pour is reported against the bend's own via
        // keepout (the sidecar adds one), else the first track or hole found.
        let anchor = board
            .keepouts()
            .find(|(_, k)| k.name.as_deref() == Some(bend.name.as_str()))
            .map(|(id, _)| ItemRef::Keepout(id));
        let mut solid: Vec<(ItemRef, Point, LayerId)> = Vec::new();
        for (id, v) in board.vias() {
            if v.drill.is_some() && near.contains_point(v.position) {
                holes.push((ItemRef::Via(id), v.position));
            }
        }
        for (id, p) in board.pads() {
            if p.drill.is_some() && near.contains_point(p.position) {
                holes.push((ItemRef::Pad(id), p.position));
            }
        }
        let mut inside: Vec<(crate::ids::TrackId, Shape, LayerId, Point)> = Vec::new();
        for (id, t) in board.tracks() {
            if t.shape().dist_cmp(&region, 0) == Ordering::Greater {
                continue;
            }
            inside.push((id, t.shape(), t.layer, t.seg.a));
            // Along the fold line the copper bends with it; any slant puts it under
            // shear. Perpendicular within 1°.
            let d = t.seg.b - t.seg.a;
            let len = (d.x as f64).hypot(d.y as f64);
            if len > 0.0 && ((d.x as f64 * ax + d.y as f64 * ay) / len).abs() > 1f64.to_radians().sin() {
                angled.push((ItemRef::Track(id), t.seg.a));
            }
        }
        for (_, z) in board.zones() {
            if !z.hatched && Shape::polygon(z.outline.clone()).dist_cmp(&region, 0) != Ordering::Greater {
                let Some(a) = anchor.or(holes.first().map(|h| h.0)).or(angled.first().map(|h| h.0)) else { continue };
                solid.push((a, bend.outline.bbox().center(), z.layer));
            }
        }
        let mut push = |what: &str, items: &[(ItemRef, Point)], layer: Option<LayerId>| {
            let Some(&(a, at)) = items.first() else { return };
            out.push(Violation {
                kind: ViolationKind::FlexBend,
                layer,
                a,
                b: None,
                location: at,
                required: 0,
                actual: items.len() as f64,
                message: format!(
                    "flex bend {}: {} {what}, the first at ({:.3}, {:.3}) mm",
                    bend.name,
                    items.len(),
                    to_mm(at.x),
                    board.report_y(at.y)
                ),
            });
        };
        push("plated hole(s) within 0.5 mm of the bend", &holes, None);
        push("track(s) cross the bend not at right angles to its axis", &angled, None);
        // Traces on different layers stacked over one another stiffen the bend and thin
        // at its radius: they are staggered (SC 07 pp 15, 22).
        let stacked: Vec<(ItemRef, Point)> = inside
            .iter()
            .enumerate()
            .filter(|(i, (_, s, l, _))| {
                inside[..*i]
                    .iter()
                    .chain(&inside[i + 1..])
                    .any(|(_, o, ol, _)| ol != l && s.dist_cmp(o, 0) != Ordering::Greater)
            })
            .map(|(_, &(id, _, _, at))| (ItemRef::Track(id), at))
            .collect();
        push("track(s) stacked over a track on another layer; stagger them", &stacked, None);
        let solid_items: Vec<(ItemRef, Point)> = solid.iter().map(|&(i, p, _)| (i, p)).collect();
        push("solid pour(s) across the bend; cross-hatch them", &solid_items, solid.first().map(|s| s.2));
    }
    out
}

/// Longest straight run of a net's tracks along a glass-weave axis (horizontal or
/// vertical) on one layer: collinear axis-aligned tracks that touch or overlap are one
/// run. Returns (length, layer, start).
pub fn longest_weave_run(board: &Board, net: crate::ids::NetId) -> Option<(Coord, LayerId, Point)> {
    // (layer, vertical, line coordinate) → intervals along the line.
    let mut lines: std::collections::BTreeMap<(u8, bool, Coord), Vec<(Coord, Coord)>> = Default::default();
    for (_, t) in board.tracks().filter(|(_, t)| t.net == net) {
        let (a, b) = (t.seg.a, t.seg.b);
        if a.y == b.y && a.x != b.x {
            lines.entry((t.layer.0, false, a.y)).or_default().push((a.x.min(b.x), a.x.max(b.x)));
        } else if a.x == b.x && a.y != b.y {
            lines.entry((t.layer.0, true, a.x)).or_default().push((a.y.min(b.y), a.y.max(b.y)));
        }
    }
    let mut best: Option<(Coord, LayerId, Point)> = None;
    for ((layer, vertical, c), mut iv) in lines {
        iv.sort_unstable();
        let mut run = iv[0];
        let mut close = |r: (Coord, Coord)| {
            if best.is_none_or(|b| r.1 - r.0 > b.0) {
                let at = if vertical { Point::new(c, r.0) } else { Point::new(r.0, c) };
                best = Some((r.1 - r.0, LayerId(layer), at));
            }
        };
        for &(lo, hi) in &iv[1..] {
            if lo <= run.1 {
                run.1 = run.1.max(hi);
            } else {
                close(run);
                run = (lo, hi);
            }
        }
        close(run);
    }
    best
}

/// Differential pairs whose class sets `max_weave_run` and that run straight along a
/// glass-weave axis (0° or 90°) for longer: one leg may then lie over glass bundles and
/// the other over resin (εr about 6 against 3), so the legs' velocities and the pair's
/// skew differ from board to board. Long pairs should run at 10–35° to the weave, zig-zag,
/// or the artwork be rotated on the panel (TI, *High-Speed Interface Layout Guidelines*
/// pp 3–5; Sierra Circuits, *High-Speed Material Design Guide* pp 6–7). Off with
/// `limits.weave_rotated`; 45° runs cross warp and fill alike and do not count. One warning
/// per pair, at its longest run.
pub fn weave_runs(board: &Board) -> Vec<Violation> {
    let mut out = Vec::new();
    if board.rules.limits.weave_rotated {
        return out;
    }
    for (_, pair) in board.diff_pairs() {
        let class = board.rules.class(pair.class.unwrap_or(board.net(pair.p).class));
        let Some(max) = class.max_weave_run else { continue };
        let worst = [pair.p, pair.n].into_iter().filter_map(|n| longest_weave_run(board, n)).max_by_key(|r| r.0);
        let Some((len, layer, at)) = worst.filter(|r| r.0 > max) else { continue };
        // A run is made of tracks, so the pair has one on that layer.
        let Some((track, _)) = board.tracks().find(|(_, t)| (t.net == pair.p || t.net == pair.n) && t.layer == layer)
        else {
            continue;
        };
        let a = ItemRef::Track(track);
        out.push(Violation {
            kind: ViolationKind::WeaveRun,
            layer: Some(layer),
            a,
            b: None,
            location: at,
            required: max,
            actual: len as f64,
            message: format!(
                "fibre weave: pair {} runs {:.1} mm straight along the weave on {} from ({:.3}, {:.3}) mm (limit {:.1} mm); angle it, zig-zag it, or have the panel rotated",
                pair.name,
                to_mm(len),
                board.stackup().layer(layer).name,
                to_mm(at.x),
                board.report_y(at.y),
                to_mm(max),
            ),
        });
    }
    out
}

/// Plane copper kept back from another net's drill wall: the antipad is to be the drill
/// plus 16 mil (IPC-4761; Sierra Circuits, *PCB Via Design Guide* p 43 and *DFM Handbook*
/// p 38; Ritchey, *Right the First Time* vol. 1 p 592), so drill wander and plating
/// cannot reach the plane. Taken as its metric round figure, 0.2 mm a side (a 0.2 mm
/// drill in a 0.6 mm hole passes; 8 mil exactly would fail it by 3 µm).
pub const ANTIPAD_RING: Coord = 200_000;

/// Drilled items (vias, plated pins) of other nets whose clearance hole in a plane (their
/// copper on the layer, or their drill where it has none, grown by the pour's clearance)
/// leaves less than [`ANTIPAD_RING`] between the drill wall and the plane. One warning
/// per plane with the count and the tightest item.
pub fn antipad_sizes(board: &Board) -> Vec<Violation> {
    let st = board.stackup();
    let mut out = Vec::new();
    for area in board.copper_areas() {
        if st.layer(area.layer).kind == crate::layer::LayerKind::Signal {
            continue;
        }
        let mut count = 0;
        let mut worst: Option<(ItemRef, Point, f64, Coord)> = None;
        for it in board.query_rect(area.layer, area.outline.bbox()) {
            let net = board.item_net(it);
            if net == Some(area.net) {
                continue;
            }
            let (shape, drill, at) = match it {
                ItemRef::Via(v) => {
                    let v = board.via(v);
                    (v.shape_on(area.layer).cloned(), v.drill, v.position)
                }
                ItemRef::Pad(p) => {
                    let p = board.pad(p);
                    (p.shape_on(area.layer).cloned(), p.drill, p.position)
                }
                _ => continue,
            };
            let Some(drill) = drill.filter(|&d| d > 0) else { continue };
            if !area.contains(at) {
                continue;
            }
            let reach = shape.map_or(drill as f64 / 2.0, |s| s.depth_of(at).max(drill as f64 / 2.0));
            let ring = reach + board.plane_void(&area, it) as f64 - drill as f64 / 2.0;
            if ring >= ANTIPAD_RING as f64 {
                continue;
            }
            count += 1;
            if worst.is_none_or(|w| ring < w.2) {
                worst = Some((it, at, ring, drill));
            }
        }
        let Some((it, at, ring, drill)) = worst else { continue };
        out.push(Violation {
            kind: ViolationKind::AntipadSize,
            layer: Some(area.layer),
            a: it,
            b: None,
            location: at,
            required: ANTIPAD_RING,
            actual: ring,
            message: format!(
                "antipad size: {count} clearance hole(s) in {} on {} are under drill + 0.4 mm; the tightest, {} at ({:.3}, {:.3}) mm, is {:.3} mm for a {:.3} mm drill",
                board.net(area.net).name,
                st.layer(area.layer).name,
                describe(board, it),
                to_mm(at.x),
                board.report_y(at.y),
                to_mm(drill) + 2.0 * ring / 1e6,
                to_mm(drill),
            ),
        });
    }
    out
}

/// Drilled items (vias, plated pins) of other nets whose clearance voids in a plane merge
/// or leave less than `limits.min_trace_width` of copper between them. A plane is a
/// copper area on a `Plane` or `Mixed` layer; an item's void is its copper on that layer
/// (its drill where it has none) grown by the clearance the pour keeps from it, as
/// `router_core::fill` cuts it. Antipads in via fields must not overlap and must leave a
/// defined web (Bogatin, *SI/PI Simplified* pp 247–248 and checklist item 54; Montrose,
/// *PCB Design Techniques for EMC* pp 152–154). One warning per pair of items and plane.
pub fn antipad_webs(board: &Board) -> Vec<Violation> {
    let st = board.stackup();
    let web = board.rules.limits.min_trace_width;
    let max_reach = board.rules.max_clearance();
    let mut out = Vec::new();
    for area in board.copper_areas() {
        if st.layer(area.layer).kind == crate::layer::LayerKind::Signal {
            continue;
        }
        let void = |item: ItemRef| -> Option<(Shape, Coord)> {
            let net = board.item_net(item);
            if net == Some(area.net) {
                return None;
            }
            let (shape, drill, at) = match item {
                ItemRef::Via(v) => {
                    let v = board.via(v);
                    (v.shape_on(area.layer).cloned(), v.drill, v.position)
                }
                ItemRef::Pad(p) => {
                    let p = board.pad(p);
                    (p.shape_on(area.layer).cloned(), p.drill, p.position)
                }
                _ => return None,
            };
            let drill = drill.filter(|&d| d > 0)?;
            if !area.contains(at) {
                return None;
            }
            let shape = shape.unwrap_or_else(|| Shape::circle(at, drill / 2));
            Some((shape, board.plane_void(&area, item)))
        };
        let mut seen: std::collections::BTreeSet<(ItemRef, ItemRef)> = Default::default();
        for a in board.query_rect(area.layer, area.outline.bbox()) {
            let Some((sa, ca)) = void(a) else { continue };
            let reach = sa.bbox().inflate(
                ca + web + max_reach.max(board.area_clearance(&area)) + sa.bbox().width().max(sa.bbox().height()),
            );
            for b in board.query_rect(area.layer, reach) {
                if b <= a || seen.contains(&(a, b)) {
                    continue;
                }
                let Some((sb, cb)) = void(b) else { continue };
                let left = sa.gap(&sb) - (ca + cb) as f64;
                if left >= web as f64 {
                    continue;
                }
                seen.insert((a, b));
                let at = Point::new(
                    (sa.core.anchor().x + sb.core.anchor().x) / 2,
                    (sa.core.anchor().y + sb.core.anchor().y) / 2,
                );
                let what = if left <= 0.0 {
                    "merge".to_string()
                } else {
                    format!("leave a {:.3} mm web (minimum {:.3} mm)", left / 1e6, to_mm(web))
                };
                out.push(Violation {
                    kind: ViolationKind::AntipadWeb,
                    layer: Some(area.layer),
                    a,
                    b: Some(b),
                    location: at,
                    required: web,
                    actual: left,
                    message: format!(
                        "antipad web: the clearance holes in {} on {} at ({:.3}, {:.3}) mm {what}",
                        board.net(area.net).name,
                        st.layer(area.layer).name,
                        to_mm(at.x),
                        board.report_y(at.y),
                    ),
                });
            }
        }
    }
    out
}

/// Inner-layer drill-to-copper a fab holds (nm): from the drilled hole's wall to the
/// nearest copper of another net. It grows with the cores pressed together, whose
/// registration errors add up, and with sequential laminations (blind or buried holes are
/// drilled before the final press and registered again). Sierra Circuits, *DFM Handbook*
/// pp 20–21, 12 × 18 in panel: single lamination 5 / 5.5 / 5.5 / 7 mil for 1 / 2 / 3 / ≥ 4
/// cores; sequential 6 / 6.5 / 7 / 8 mil.
pub fn drill_to_copper(cores: usize, sequential: bool) -> Coord {
    const MIL: Coord = 25_400;
    let tenths = match (sequential, cores) {
        (false, 0..=1) => 50,
        (false, 2..=3) => 55,
        (false, _) => 70,
        (true, 0..=1) => 60,
        (true, 2) => 65,
        (true, 3) => 70,
        (true, _) => 80,
    };
    tenths * MIL / 10
}

/// Cores in a foil-built stackup of `copper` layers: one per pair of inner layers, at
/// least one.
pub fn core_count(copper: usize) -> usize {
    (copper.saturating_sub(2) / 2).max(1)
}

/// Copper of other nets on inner layers within the fab's drill-to-copper of a drilled
/// hole's wall (`limits.min_drill_to_copper`, else [`drill_to_copper`] for the stackup's
/// cores, sequential when the board has blind, buried or micro vias). Pours are not checked
/// (they keep their clearance from the hole's pad, see `antipad_webs`). One warning per
/// hole and item.
pub fn drill_to_copper_checks(board: &Board) -> Vec<Violation> {
    let st = board.stackup();
    let n = st.len();
    let mut out = Vec::new();
    if n < 3 {
        return out;
    }
    let all = st.all();
    let holes: Vec<(ItemRef, Point, Coord, LayerSet, Option<crate::ids::NetId>)> = board
        .vias()
        .filter_map(|(id, v)| {
            v.drill.filter(|&d| d > 0).map(|d| (ItemRef::Via(id), v.position, d, v.layers, Some(v.net)))
        })
        .chain(board.pads().filter_map(|(id, p)| {
            p.drill.filter(|&d| d > 0).map(|d| (ItemRef::Pad(id), p.position, d, p.layers, p.net))
        }))
        .collect();
    let limit = match board.rules.limits.min_drill_to_copper {
        0 => drill_to_copper(core_count(n), holes.iter().any(|h| h.3 != all)),
        v => v,
    };
    let (top, bottom) = (st.top(), st.bottom());
    for &(hole, at, drill, span, net) in &holes {
        let r = drill / 2;
        let mut seen: Vec<ItemRef> = Vec::new();
        for l in span.iter().filter(|&l| l != top && l != bottom) {
            for it in board.query_rect(l, Rect::from_center(at, r + limit, r + limit)) {
                if it == hole || seen.contains(&it) || matches!(it, ItemRef::Keepout(_)) {
                    continue;
                }
                let other = board.item_net(it);
                if other.is_some() && other == net {
                    continue;
                }
                let Some(shape) = board.item_shape(it, l) else { continue };
                let wall = shape.gap(&Shape::circle(at, 0)) - r as f64;
                if wall >= limit as f64 {
                    continue;
                }
                seen.push(it);
                out.push(Violation {
                    kind: ViolationKind::DrillToCopper,
                    layer: Some(l),
                    a: hole,
                    b: Some(it),
                    location: at,
                    required: limit,
                    actual: wall,
                    message: format!(
                        "drill to copper: copper of another net {:.3} mm from the hole wall at ({:.3}, {:.3}) mm on {} (the fab holds {:.3} mm)",
                        wall.max(0.0) / 1e6,
                        to_mm(at.x),
                        board.report_y(at.y),
                        st.layer(l).name,
                        to_mm(limit),
                    ),
                });
            }
        }
    }
    out
}

/// Tracks and vias that keep the board's edge clearance (`Board::edge_clearance`) but
/// come nearer the edge than fabs recommend on their layer
/// ([`crate::rules::FAB_INNER_EDGE_CLEARANCE`], 15 mil, and
/// [`crate::rules::FAB_OUTER_EDGE_CLEARANCE`], 10 mil). It is advice: a narrow card tab
/// may need the room, so only a fab requirement given in `limits` binds the router.
/// Parts' pads are placed by the designer (edge fingers) and are not checked. One
/// warning per item.
pub fn fab_edge_clearances(board: &Board) -> Vec<Violation> {
    let st = board.stackup();
    let outline = board.outline();
    let mut out = Vec::new();
    let items = board
        .tracks()
        .map(|(id, t)| (ItemRef::Track(id), LayerSet::single(t.layer)))
        .chain(board.vias().map(|(id, v)| (ItemRef::Via(id), v.layers)));
    for (item, layers) in items {
        for l in layers.iter() {
            let design = board.edge_clearance(l);
            let fab = if l == st.top() || l == st.bottom() {
                crate::rules::FAB_OUTER_EDGE_CLEARANCE
            } else {
                crate::rules::FAB_INNER_EDGE_CLEARANCE
            };
            let need = design.max(fab);
            if need <= design {
                continue;
            }
            let Some(shape) = board.item_shape(item, l) else { continue };
            if !board.edge_ok(shape.core.anchor(), 0) {
                continue; // outside or on the edge: the hard check reports it
            }
            let gap = outline.edges().map(|e| shape.gap(&Shape::track(e.a, e.b, 0))).fold(f64::INFINITY, f64::min);
            if gap < design as f64 || gap >= need as f64 {
                continue;
            }
            out.push(Violation {
                kind: ViolationKind::FabEdgeClearance,
                layer: Some(l),
                a: item,
                b: None,
                location: shape.core.anchor(),
                required: need,
                actual: gap,
                message: format!(
                    "fab edge clearance: {} is {:.3} mm from the board edge on {} (the fab holds {:.3} mm there)",
                    describe(board, item),
                    gap / 1e6,
                    st.layer(l).name,
                    to_mm(need),
                ),
            });
            break;
        }
    }
    out
}

/// Vias whose hole opens into a soldered surface-mount pad (paste on that side; the drill
/// overlaps the pad's copper on an outer layer) and that are not filled and plated over (`Board::via_filled_and_capped`):
/// the open hole wicks solder away from the joint and traps flux. Via-in-pad must be filled
/// and capped (Sierra Circuits, *DFM Handbook* pp 61–68; *PCB Via Design Guide* pp 15–18).
/// One warning per via.
pub fn open_vias_in_pads(board: &Board) -> Vec<Violation> {
    let st = board.stackup();
    let mut out = Vec::new();
    for (id, v) in board.vias() {
        if board.via_filled_and_capped(v) {
            continue;
        }
        let Some((pad, layer)) = soldered_pad_drilled(board, v) else { continue };
        out.push(Violation {
            kind: ViolationKind::OpenViaInPad,
            layer: Some(layer),
            a: ItemRef::Via(id),
            b: Some(ItemRef::Pad(pad)),
            location: v.position,
            required: 0,
            actual: 0.0,
            message: format!(
                "open via in pad: {} via at ({:.3}, {:.3}) mm is drilled into pad {} on {} and is not filled and capped",
                board.net(v.net).name,
                to_mm(v.position.x),
                board.report_y(v.position.y),
                describe(board, ItemRef::Pad(pad)),
                st.layer(layer).name,
            ),
        });
    }
    out
}

/// The soldered surface-mount pad (paste on that side; pads without mask data count) whose
/// copper the via's drill overlaps on an outer layer, with that layer.
pub fn soldered_pad_drilled(board: &Board, v: &crate::board::Via) -> Option<(crate::ids::PadId, LayerId)> {
    let st = board.stackup();
    let drill = v.drill.filter(|&d| d > 0)?;
    let hole = Shape::circle(v.position, drill / 2);
    [st.top(), st.bottom()].into_iter().filter(|&l| v.layers.contains(l)).find_map(|l| {
        board.query_rect(l, hole.bbox()).find_map(|it| match it {
            ItemRef::Pad(p) => {
                let pad = board.pad(p);
                // Only a soldered pad loses solder down the hole: one with paste on that
                // side (not one under mask, nor a bare sensing electrode).
                let soldered = pad.mask.is_none_or(|m| if l == st.top() { m.paste_top } else { m.paste_bottom });
                let overlaps = pad.drill.is_none()
                    && soldered
                    && pad.shape_on(l).is_some_and(|s| s.dist_cmp(&hole, 0) == Ordering::Less);
                overlaps.then_some((p, l))
            }
            _ => None,
        })
    })
}

/// Specifies as filled and capped (IPC-4761 type VII) every via `pick` selects that is
/// drilled into a soldered pad and is not already: a stage that places via-in-pad says so,
/// as via-in-pad must be (Sierra Circuits, *PCB Via Design Guide* p 56). Returns how many.
pub fn seal_vias_in_pads(board: &mut Board, pick: impl Fn(crate::ids::ViaId, &crate::board::Via) -> bool) -> usize {
    let seal: Vec<_> = board
        .vias()
        .filter(|&(id, v)| pick(id, v) && !board.via_filled_and_capped(v))
        .filter(|(_, v)| soldered_pad_drilled(board, v).is_some())
        .map(|(id, _)| id)
        .collect();
    for &id in &seal {
        let finish = board.via(id).finish;
        board.set_via_finish(id, crate::board::ViaFinish { filled: Some(true), capped: Some(true), ..finish });
    }
    seal.len()
}

/// How far along its tracks a capacitor pad's via may be and still count as its drop.
pub const DECAP_REACH: Coord = 3_000_000;

/// `true` for a two-terminal capacitor (`C…` reference designator, two pads).
pub fn is_capacitor(board: &Board, c: crate::ids::ComponentId) -> bool {
    let comp = board.component(c);
    let mut chars = comp.refdes.chars();
    comp.pads.len() == 2 && chars.next() == Some('C') && chars.next().is_some_and(|ch| ch.is_ascii_digit())
}

/// The vias of a pad's net reached from the pad over its own tracks within
/// [`DECAP_REACH`] of track length (a via touching the pad at 0), with that length.
pub fn pad_drop_vias(board: &Board, pad: crate::ids::PadId) -> Vec<(crate::ids::ViaId, f64)> {
    let p = board.pad(pad);
    let Some(net) = p.net else { return Vec::new() };
    let mut out: Vec<(crate::ids::ViaId, f64)> = Vec::new();
    let mut seen = std::collections::HashSet::new();
    let mut stack: Vec<(LayerId, Shape, f64)> = p.shapes.iter().map(|(l, s)| (*l, s.clone(), 0.0)).collect();
    while let Some((layer, shape, at)) = stack.pop() {
        for it in board.query_rect(layer, shape.bbox()) {
            match it {
                ItemRef::Track(t) if !seen.contains(&it) => {
                    let tr = board.track(t);
                    let len = at + (tr.seg.b - tr.seg.a).length();
                    if tr.net == net && len <= DECAP_REACH as f64 && tr.shape().dist_cmp(&shape, 0) != Ordering::Greater
                    {
                        seen.insert(it);
                        stack.push((layer, tr.shape(), len));
                    }
                }
                ItemRef::Via(v) => {
                    let via = board.via(v);
                    let touches = via.shape_on(layer).is_some_and(|s| s.dist_cmp(&shape, 0) != Ordering::Greater);
                    if via.net == net && touches {
                        match out.iter_mut().find(|(id, _)| *id == v) {
                            Some(e) => e.1 = e.1.min(at),
                            None => out.push((v, at)),
                        }
                    }
                }
                _ => {}
            }
        }
    }
    out
}

/// Decoupling capacitors whose plane drop sits off the end of a pad: vias beside the pads
/// (on the long sides of the part) enclose a smaller current loop than vias beyond its
/// ends (Ott, *EMC Engineering* pp 480–481). A pad's drop is its nearest via
/// ([`pad_drop_vias`]); it is off the end when it lies within 45° of the capacitor's axis,
/// outward from the pad. One warning per capacitor.
pub fn decoupling_via_ends(board: &Board) -> Vec<Violation> {
    let with_area: std::collections::HashSet<_> = board.copper_areas().iter().map(|a| a.net).collect();
    let mut out = Vec::new();
    for (c, comp) in board.components() {
        if !is_capacitor(board, c) {
            continue;
        }
        let (pa, pb) = (board.pad(comp.pads[0]).position, board.pad(comp.pads[1]).position);
        let mut ends = Vec::new();
        for (&pad, other) in comp.pads.iter().zip([pb, pa]) {
            if !board.pad(pad).net.is_some_and(|n| with_area.contains(&n)) {
                continue;
            }
            let at = board.pad(pad).position;
            let out_dir = at - other;
            let vias = pad_drop_vias(board, pad);
            // The pad's drop: its nearest via. Off the end when it lies within 45° of the
            // capacitor's axis, outward from the pad.
            let Some(&(v, _)) = vias.iter().min_by(|a, b| a.1.total_cmp(&b.1)) else { continue };
            let d = board.via(v).position - at;
            let (dot, cross) = (out_dir.dot(d) as f64, out_dir.cross(d) as f64);
            if dot > 0.0 && cross.abs() < dot {
                ends.push((pad, v));
            }
        }
        if let Some(&(pad, v)) = ends.first() {
            let at = board.via(v).position;
            out.push(Violation {
                kind: ViolationKind::DecouplingViaAtEnd,
                layer: None,
                a: ItemRef::Pad(pad),
                b: Some(ItemRef::Via(v)),
                location: at,
                required: 0,
                actual: ends.len() as f64,
                message: format!(
                    "decoupling via: {} drops {} pad(s) off the end; vias beside the pads make a smaller loop, at ({:.3}, {:.3}) mm",
                    comp.refdes,
                    ends.len(),
                    to_mm(at.x),
                    board.report_y(at.y)
                ),
            });
        }
    }
    out
}

/// Vias shared between decoupling capacitors: each capacitor pad on a net with a copper
/// area (plane or pour) should drop to it by its own via, since a shared via carries both
/// capacitors' current through one inductance (Ott, *EMC Engineering* pp 457–458; Bogatin,
/// *SI/PI Simplified* pp 766–768). A pad's drops are the vias of its net its tracks reach
/// within [`DECAP_REACH`]; one warning per via serving pads of two or more capacitors.
pub fn shared_decoupling_vias(board: &Board) -> Vec<Violation> {
    let with_area: std::collections::HashSet<_> = board.copper_areas().iter().map(|a| a.net).collect();
    let mut served: std::collections::BTreeMap<crate::ids::ViaId, Vec<crate::ids::PadId>> = Default::default();
    for (c, comp) in board.components() {
        if !is_capacitor(board, c) {
            continue;
        }
        for &pad in &comp.pads {
            if !board.pad(pad).net.is_some_and(|n| with_area.contains(&n)) {
                continue;
            }
            for (v, _) in pad_drop_vias(board, pad) {
                served.entry(v).or_default().push(pad);
            }
        }
    }
    let mut out = Vec::new();
    for (v, pads) in served {
        let mut comps: Vec<_> = pads.iter().map(|&p| board.pad(p).component).collect();
        comps.sort();
        comps.dedup();
        if comps.len() < 2 {
            continue;
        }
        let via = board.via(v);
        let names: Vec<String> = pads
            .iter()
            .map(|&p| format!("{}-{}", board.component(board.pad(p).component).refdes, board.pad(p).pin))
            .collect();
        out.push(Violation {
            kind: ViolationKind::SharedDecouplingVia,
            layer: None,
            a: ItemRef::Via(v),
            b: Some(ItemRef::Pad(pads[1])),
            location: via.position,
            required: 0,
            actual: comps.len() as f64,
            message: format!(
                "shared decoupling via: the {} via at ({:.3}, {:.3}) mm serves {}; give each capacitor its own",
                board.net(via.net).name,
                to_mm(via.position.x),
                board.report_y(via.position.y),
                names.join(", ")
            ),
        });
    }
    out
}

/// Thickness of 1 oz/ft² copper (nm).
pub const OZ_COPPER: Coord = 34_800;
/// Copper plated onto outer layers with the holes (oz/ft²): finished outer copper is the
/// starting foil plus about this.
pub const OUTER_PLATING_OZ: f64 = 0.5;

/// Narrowest track and space (nm) copper of `thickness` etches reliably on an outer
/// (`outer`) or inner layer: thicker copper etches longer, undercutting the sides
/// (Sierra Circuits, *PCB Trace and Space Handbook* pp 6–7, by starting copper weight,
/// ½ to 4 oz; heavier copper takes the 4 oz row). Outer: 4 / 5 / 7 / 11 / 14 mil wide
/// and 3.5 / 5 / 7 / 11 / 14 mil apart; inner: 3 / 4 / 6 / 7 / 8 mil wide and
/// 3.25 / 4.25 / 6.25 / 8 / 10 mil apart. `thickness` is the finished copper (what
/// stackups declare): an outer layer starts about ½ oz thinner, plated up with the holes,
/// so ½ oz is taken off there (at least ½ oz left). Under ½ oz (thin foils) nothing is
/// asked.
pub fn copper_weight_limits(thickness: Coord, outer: bool) -> Option<(Coord, Coord)> {
    const MIL: f64 = 25_400.0;
    let finished = thickness as f64 / OZ_COPPER as f64;
    if finished < 0.45 {
        return None;
    }
    let oz = if outer { (finished - OUTER_PLATING_OZ).max(0.5) } else { finished };
    // A weight up to 10 % over a row still takes it (foils are quoted nominal).
    let row = [0.5, 1.0, 2.0, 3.0].iter().position(|&w| oz <= w * 1.1).unwrap_or(4);
    let (w, s) = if outer {
        ([4.0, 5.0, 7.0, 11.0, 14.0][row], [3.5, 5.0, 7.0, 11.0, 14.0][row])
    } else {
        ([3.0, 4.0, 6.0, 7.0, 8.0][row], [3.25, 4.25, 6.25, 8.0, 10.0][row])
    };
    Some(((w * MIL).round() as Coord, (s * MIL).round() as Coord))
}

/// Tracks narrower than their layer's copper weight etches, and tracks nearer another
/// net's copper than it can space ([`copper_weight_limits`]), on layers whose copper
/// thickness the stackup gives. One warning per track for width and per pair of items for
/// space. Pours are left out (the fill keeps its own clearance).
pub fn copper_weights(board: &Board) -> Vec<Violation> {
    let st = board.stackup();
    let mut out = Vec::new();
    let mut seen: std::collections::BTreeSet<(ItemRef, ItemRef)> = Default::default();
    for (id, t) in board.tracks() {
        let layer = st.layer(t.layer);
        let Some(th) = layer.copper_thickness else { continue };
        let outer = t.layer == st.top() || t.layer == st.bottom();
        let Some((min_w, min_s)) = copper_weight_limits(th, outer) else { continue };
        let me = ItemRef::Track(id);
        let mid = Point::new((t.seg.a.x + t.seg.b.x) / 2, (t.seg.a.y + t.seg.b.y) / 2);
        let oz = th as f64 / OZ_COPPER as f64;
        if t.width < min_w {
            out.push(Violation {
                kind: ViolationKind::CopperWeight,
                layer: Some(t.layer),
                a: me,
                b: None,
                location: mid,
                required: min_w,
                actual: t.width as f64,
                message: format!(
                    "copper weight: {} track {:.3} mm wide on {} ({oz:.1} oz) at ({:.3}, {:.3}) mm; that copper etches {:.3} mm at the least",
                    board.net(t.net).name,
                    to_mm(t.width),
                    layer.name,
                    to_mm(mid.x),
                    board.report_y(mid.y),
                    to_mm(min_w),
                ),
            });
        }
        let shape = t.shape();
        for it in board.query_rect(t.layer, shape.bbox().inflate(min_s)) {
            if it == me || matches!(it, ItemRef::Keepout(_)) || board.item_net(it) == Some(t.net) {
                continue;
            }
            let key = if me < it { (me, it) } else { (it, me) };
            if seen.contains(&key) {
                continue;
            }
            let Some(other) = board.item_shape(it, t.layer) else { continue };
            let gap = shape.gap(&other);
            if gap >= min_s as f64 {
                continue;
            }
            seen.insert(key);
            out.push(Violation {
                kind: ViolationKind::CopperWeight,
                layer: Some(t.layer),
                a: me,
                b: Some(it),
                location: mid,
                required: min_s,
                actual: gap,
                message: format!(
                    "copper weight: {} track {:.3} mm from other copper on {} ({oz:.1} oz) at ({:.3}, {:.3}) mm; that copper etches {:.3} mm gaps at the least",
                    board.net(t.net).name,
                    gap.max(0.0) / 1e6,
                    layer.name,
                    to_mm(mid.x),
                    board.report_y(mid.y),
                    to_mm(min_s),
                ),
            });
        }
    }
    out
}

/// Sequential laminations the board's holes default to when no limit is given: more
/// than three is a last resort (Sierra Circuits, *HDI Design Guide* p 14; p 23: a 3-N-3
/// build takes four lamination cycles and costs the most).
pub const DEFAULT_MAX_SEQUENTIAL_LAMINATIONS: u32 = 3;

/// Lamination cycles the board's holes need, and for each cycle after the first one hole
/// that needs it. A hole is drilled in the sub-composite whose faces are its own depth
/// from the nearer surface (`min(top, n − 1 − bottom)` in copper layers): through holes
/// and blind holes from the outside at depth 0, the final press; a 1-N-1 microvia L2–L3
/// or a buried core via at their depth. Each distinct depth is one press, the final one
/// always counted (a 2-N-2 build: three).
pub fn lamination_cycles(board: &Board) -> (usize, Vec<(usize, ItemRef, Point)>) {
    let st = board.stackup();
    let n = st.len();
    let mut depths: std::collections::BTreeMap<usize, (ItemRef, Point)> = Default::default();
    let holes = board
        .vias()
        .filter(|(_, v)| v.drill.is_some_and(|d| d > 0))
        .map(|(id, v)| (ItemRef::Via(id), v.position, v.layers))
        .chain(
            board
                .pads()
                .filter(|(_, p)| p.drill.is_some_and(|d| d > 0))
                .map(|(id, p)| (ItemRef::Pad(id), p.position, p.layers)),
        );
    for (item, at, span) in holes {
        let ids: Vec<usize> = span.iter().map(|l| l.idx()).collect();
        let (Some(&top), Some(&bottom)) = (ids.iter().min(), ids.iter().max()) else { continue };
        let depth = top.min(n.saturating_sub(1).saturating_sub(bottom));
        depths.entry(depth).or_insert((item, at));
    }
    let cycles = depths.len() + usize::from(!depths.contains_key(&0));
    (cycles, depths.into_iter().filter(|(d, _)| *d > 0).map(|(d, (i, p))| (d, i, p)).collect())
}

/// One warning when the board's holes need more sequential laminations than
/// `limits.max_sequential_laminations` (default [`DEFAULT_MAX_SEQUENTIAL_LAMINATIONS`]),
/// anchored at a hole of the deepest press.
pub fn sequential_laminations(board: &Board) -> Vec<Violation> {
    let max = match board.rules.limits.max_sequential_laminations {
        0 => DEFAULT_MAX_SEQUENTIAL_LAMINATIONS,
        m => m,
    } as usize;
    let (cycles, inner) = lamination_cycles(board);
    let sequential = cycles - 1;
    if sequential <= max {
        return Vec::new();
    }
    let Some(&(depth, item, at)) = inner.last() else { return Vec::new() };
    vec![Violation {
        kind: ViolationKind::SequentialLaminations,
        layer: None,
        a: item,
        b: None,
        location: at,
        required: max as Coord,
        actual: sequential as f64,
        message: format!(
            "sequential laminations: the holes need {sequential} presses after the first (at most {max}); the deepest is {depth} layers in, at ({:.3}, {:.3}) mm",
            to_mm(at.x),
            board.report_y(at.y),
        ),
    }]
}

/// How near a reference change a capacitor between the two plane nets must sit to carry
/// the return: half an inch. Return currents of vias within about 0.6 inch of each other
/// share one return impedance between the planes (Bogatin, *SI/PI Simplified* p 287);
/// Ott asks for the capacitor adjacent to the via (*EMC Engineering* pp 654–655).
pub const STITCH_CAP_REACH: Coord = 12_700_000;

/// Two-terminal parts across two different nets (capacitors, in practice): their centre
/// and nets.
fn bridging_parts(board: &Board) -> Vec<(Point, crate::ids::NetId, crate::ids::NetId)> {
    let mut parts: std::collections::BTreeMap<crate::ids::ComponentId, Vec<(Point, Option<crate::ids::NetId>)>> =
        Default::default();
    for (_, p) in board.pads() {
        parts.entry(p.component).or_default().push((p.position, p.net));
    }
    parts
        .values()
        .filter_map(|pads| match pads.as_slice() {
            [(pa, Some(a)), (pb, Some(b))] if a != b => {
                Some((Point::new((pa.x + pb.x) / 2, (pa.y + pb.y) / 2), *a, *b))
            }
            _ => None,
        })
        .collect()
}

/// Step along a track when looking for the plane nets under it.
const SPLIT_STEP: Coord = 100_000;

/// Signal tracks crossing between partitions (sidecar `[[partitions]]`) off every declared
/// bridge (`[[bridges]]`): the return current of such a crossing has no way over the split
/// (Ott, *EMC Engineering* pp 684–688). Only when bridges are declared; one warning per
/// track.
pub fn bridge_crossings(board: &Board) -> Vec<Violation> {
    let mut out = Vec::new();
    if board.bridges.is_empty() || board.partitions.is_empty() {
        return out;
    }
    for (id, t) in board.tracks() {
        if board.net(t.net).kind != crate::board::NetKind::Signal {
            continue;
        }
        let len = (t.seg.b - t.seg.a).length();
        let n = ((len / SPLIT_STEP as f64).ceil() as i64).max(1);
        let d = t.seg.b - t.seg.a;
        let at = |k: i64| t.seg.a + Point::new(d.x * k / n, d.y * k / n);
        let hit = (1..=n).map(|k| (at(k - 1), at(k))).find(|&(p, q)| {
            board.partition_set(p) != board.partition_set(q) && !board.on_bridge(p) && !board.on_bridge(q)
        });
        let Some((p, q)) = hit else { continue };
        let mid = Point::new((p.x + q.x) / 2, (p.y + q.y) / 2);
        out.push(Violation {
            kind: ViolationKind::BridgeCrossing,
            layer: Some(t.layer),
            a: ItemRef::Track(id),
            b: None,
            location: mid,
            required: 0,
            actual: 0.0,
            message: format!(
                "bridge crossing: {} crosses between partitions off every bridge at ({:.3}, {:.3}) mm",
                board.net(t.net).name,
                to_mm(mid.x),
                board.report_y(mid.y)
            ),
        });
    }
    out
}

/// Tracks of return-sensitive nets that cross a split in their reference plane: along the
/// track, the copper of the nearest return plane changes from one net to another (a split
/// power plane, with or without a gap between the pieces). Such a crossing needs small
/// stitching capacitors across the split close to it, so the return current has a way
/// over (Ott, *EMC Engineering* pp 652, 663). Quiet when a two-terminal part joins the two
/// nets within [`STITCH_CAP_REACH`] of the crossing. One warning per crossing.
pub fn split_crossings(board: &Board) -> Vec<Violation> {
    let st = board.stackup();
    let areas = board.copper_areas();
    let caps = bridging_parts(board);
    let nets_at = |layer: LayerId, p: Point| -> Vec<crate::ids::NetId> {
        let mut v: Vec<_> = areas.iter().filter(|a| a.layer == layer && a.contains(p)).map(|a| a.net).collect();
        v.sort();
        v.dedup();
        v
    };
    let mut out = Vec::new();
    for (id, t) in board.tracks() {
        if !board.return_sensitive(t.net) {
            continue;
        }
        let z = st.layer_z(t.layer);
        let planes = st.return_planes(t.layer);
        let Some(h) = planes.iter().map(|&r| (st.layer_z(r) - z).abs()).min() else { continue };
        let near: Vec<LayerId> = planes.into_iter().filter(|&r| (st.layer_z(r) - z).abs() == h).collect();
        let len = (t.seg.b - t.seg.a).length();
        let n = ((len / SPLIT_STEP as f64).ceil() as i64).max(1);
        // The last plane nets seen under the track, and where.
        let mut last: Option<(Vec<crate::ids::NetId>, Point)> = None;
        for k in 0..=n {
            let d = t.seg.b - t.seg.a;
            let p = t.seg.a + Point::new(d.x * k / n, d.y * k / n);
            let here: Vec<_> = near.iter().flat_map(|&r| nets_at(r, p)).collect();
            if here.is_empty() {
                continue; // in the gap of the split, or off the plane
            }
            if let Some((was, at)) = &last {
                if !here.iter().any(|x| was.contains(x)) {
                    let mid = Point::new((at.x + p.x) / 2, (at.y + p.y) / 2);
                    let reach = STITCH_CAP_REACH as i128;
                    let bridged = caps.iter().any(|&(c, a, b)| {
                        (c - mid).norm2() <= reach * reach
                            && (was.contains(&a) && here.contains(&b) || was.contains(&b) && here.contains(&a))
                    });
                    if !bridged {
                        let names = |ns: &[crate::ids::NetId]| {
                            ns.iter().map(|&x| board.net(x).name.as_str()).collect::<Vec<_>>().join("/")
                        };
                        out.push(Violation {
                            kind: ViolationKind::SplitCrossing,
                            layer: Some(t.layer),
                            a: ItemRef::Track(id),
                            b: None,
                            location: mid,
                            required: 0,
                            actual: 0.0,
                            message: format!(
                                "split crossing: {} crosses from {} to {} in its reference plane at ({:.3}, {:.3}) mm \
                                 with no capacitor between them within {:.1} mm",
                                board.net(t.net).name,
                                names(was),
                                names(&here),
                                to_mm(mid.x),
                                board.report_y(mid.y),
                                to_mm(STITCH_CAP_REACH)
                            ),
                        });
                    }
                }
            }
            last = Some((here, p));
        }
    }
    out
}

/// Vias of return-sensitive nets (`Board::return_sensitive`) whose layers' nearest return
/// planes carry no common net at the via: the return current has to cross from one plane
/// net to another, which only a capacitor between them can carry at speed (Ott, *EMC
/// Engineering* pp 654–655; Bogatin, *SI/PI Simplified* p 321). Plane nets are read where
/// the via is: a plane layer's net, or the nets of the copper areas covering the point. A
/// two-terminal part across two of those nets within [`STITCH_CAP_REACH`] is that
/// capacitor, and the via is fine.
pub fn stitching_capacitors(board: &Board) -> Vec<Violation> {
    let st = board.stackup();
    let areas = board.copper_areas();
    let caps = bridging_parts(board);
    let nets_at = |layer: LayerId, p: Point| -> Vec<crate::ids::NetId> {
        let mut v: Vec<_> = areas.iter().filter(|a| a.layer == layer && a.contains(p)).map(|a| a.net).collect();
        v.sort();
        v.dedup();
        v
    };
    let mut out = Vec::new();
    for (id, v) in board.vias() {
        if !board.return_sensitive(v.net) {
            continue;
        }
        let used = board.via_layers_used(v);
        if used.count() < 2 {
            continue;
        }
        // Per used layer, the nets of its nearest return planes at the via.
        let mut refs: Vec<(LayerId, Vec<crate::ids::NetId>)> = Vec::new();
        for l in used.iter() {
            let z = st.layer_z(l);
            let planes = st.return_planes(l);
            let Some(h) = planes.iter().map(|&r| (st.layer_z(r) - z).abs()).min() else { continue };
            let nets: Vec<_> = planes
                .iter()
                .filter(|&&r| (st.layer_z(r) - z).abs() == h)
                .flat_map(|&r| nets_at(r, v.position))
                .collect();
            if !nets.is_empty() {
                refs.push((l, nets));
            }
        }
        if refs.len() < 2 {
            continue;
        }
        let common = refs[0].1.iter().any(|n| refs[1..].iter().all(|(_, ns)| ns.contains(n)));
        if common {
            continue;
        }
        // A capacitor across two of the reference nets, close enough to share the via's
        // return impedance, carries the return.
        let reach = STITCH_CAP_REACH as i128;
        let bridged = caps.iter().any(|&(c, a, b)| {
            (c - v.position).norm2() <= reach * reach
                && refs.iter().any(|(_, x)| x.contains(&a))
                && refs.iter().any(|(_, y)| y.contains(&b))
                && !refs.iter().any(|(_, ns)| ns.contains(&a) && ns.contains(&b))
        });
        if bridged {
            continue;
        }
        let mut names: Vec<&str> =
            refs.iter().flat_map(|(_, ns)| ns.iter().map(|&n| board.net(n).name.as_str())).collect();
        names.sort();
        names.dedup();
        out.push(Violation {
            kind: ViolationKind::StitchingCapacitor,
            layer: None,
            a: ItemRef::Via(id),
            b: None,
            location: v.position,
            required: 0,
            actual: 0.0,
            message: format!(
                "stitching capacitor: {} changes reference at ({:.3}, {:.3}) mm between {} with no capacitor \
                 between them within {:.1} mm",
                board.net(v.net).name,
                to_mm(v.position.x),
                board.report_y(v.position.y),
                names.join(" and "),
                to_mm(STITCH_CAP_REACH)
            ),
        });
    }
    out
}

/// Copper of other nets inside a differential pair (Sierra Circuits, *High-Speed PCB
/// Design Guide* pp 34, 90): wherever a P track and an N track run parallel at most two pair
/// pitches apart on one layer, the strip between their inner edges must hold no other
/// net's copper. One warning per pair and intruding net.
pub fn between_pair_legs(board: &Board) -> Vec<Violation> {
    let mut out = Vec::new();
    for (_, pair) in board.diff_pairs() {
        let class = board.rules.class(pair.class.unwrap_or(board.net(pair.p).class));
        let mut seen: Vec<crate::ids::NetId> = Vec::new();
        for (pid, pt) in board.tracks().filter(|(_, t)| t.net == pair.p) {
            let d = pt.seg.b - pt.seg.a;
            let len = (d.dot(d) as f64).sqrt();
            if len == 0.0 {
                continue;
            }
            let rule = class.rule(pt.layer);
            let pitch = (rule.trace_width + rule.diff_pair_gap.unwrap_or(rule.clearance)) as f64;
            let reach = (2.0 * pitch) as Coord;
            let bbox = Rect::new(pt.seg.a, pt.seg.b);
            let area = Rect::new(
                Point::new(bbox.min.x - reach, bbox.min.y - reach),
                Point::new(bbox.max.x + reach, bbox.max.y + reach),
            );
            for it in board.query_rect(pt.layer, area) {
                let ItemRef::Track(nid) = it else { continue };
                let nt = board.track(nid);
                let e = nt.seg.b - nt.seg.a;
                if nt.net != pair.n || nt.layer != pt.layer || e.dot(e) == 0 || d.cross(e) != 0 {
                    continue;
                }
                let centre = (d.cross(nt.seg.a - pt.seg.a) as f64) / len; // signed, left of P
                let inner = centre.abs() - (pt.width + nt.width) as f64 / 2.0;
                if centre.abs() > 2.0 * pitch || inner <= 0.0 {
                    continue;
                }
                let along = |p: Point| d.dot(p - pt.seg.a) as f64 / len;
                let (s0, s1) =
                    (along(nt.seg.a).min(along(nt.seg.b)).max(0.0), along(nt.seg.a).max(along(nt.seg.b)).min(len));
                // The strip's centre-line, pulled in by its half-width at both ends so its
                // round caps stay between the legs.
                let half = inner / 2.0;
                let (s0, s1) = (s0 + half, s1 - half);
                if s1 <= s0 {
                    continue;
                }
                // Midway between the legs' inner edges, on N's side of P (left normal of d).
                let mid_off = (pt.width as f64 / 2.0 + half) * centre.signum();
                let (ux, uy) = (d.x as f64 / len, d.y as f64 / len);
                let at = |s: f64| {
                    Point::new(
                        (pt.seg.a.x as f64 + ux * s - uy * mid_off).round() as Coord,
                        (pt.seg.a.y as f64 + uy * s + ux * mid_off).round() as Coord,
                    )
                };
                let strip = Shape::track(at(s0), at(s1), ((2.0 * half) as Coord - 2).max(0));
                for other in board.query_rect(pt.layer, strip.bbox()) {
                    let Some(net) = board.item_net(other) else { continue };
                    if net == pair.p || net == pair.n || seen.contains(&net) {
                        continue;
                    }
                    let Some(shape) = board.item_shape(other, pt.layer) else { continue };
                    if !strip.intersects(&shape) {
                        continue;
                    }
                    seen.push(net);
                    out.push(Violation {
                        kind: ViolationKind::BetweenPairLegs,
                        layer: Some(pt.layer),
                        a: ItemRef::Track(pid),
                        b: Some(other),
                        location: at((s0 + s1) / 2.0),
                        required: 0,
                        actual: 0.0,
                        message: format!(
                            "between pair legs: {} copper runs between the legs of {} on {}",
                            board.net(net).name,
                            pair.name,
                            board.stackup().layer(pt.layer).name
                        ),
                    });
                }
            }
        }
    }
    out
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

/// Fraction of the rise time a stub's delay may reach (Bogatin, *SI/PI Simplified* p 352:
/// about 1 inch per ns of rise time).
pub const STUB_RISE_FRACTION: f64 = 0.2;

/// Stubs of nets whose class gives a `rise_time_ps`: branches that leave the net's path at a
/// junction and end (at a pin, or nowhere) with a delay over `STUB_RISE_FRACTION` of the
/// rise time. The net's copper is a graph: track ends by point and layer, joined by vias and
/// pads, with tracks split where another track's end lands on them. At a junction the
/// branches that lead on to other junctions are the path; the two longest branches are the
/// path when fewer lead on; the rest are stubs. A daisy chain (pins on the path) has none.
/// Nets with copper areas are skipped.
pub fn topology_stubs(board: &Board) -> Vec<Violation> {
    use std::collections::HashMap;
    let st = board.stackup();
    let mut out = Vec::new();
    for (net_id, net) in board.nets() {
        let Some(rise) = board.rules.class(net.class).rise_time_ps else { continue };
        if !board.areas_of(net_id).is_empty() {
            continue;
        }
        let tracks: Vec<(crate::ids::TrackId, &crate::board::Track)> =
            board.tracks().filter(|(_, t)| t.net == net_id).collect();
        if tracks.len() < 2 {
            continue;
        }
        // Nodes: (point, layer) keys merged by vias and pads (union-find).
        let mut key: HashMap<(Point, LayerId), usize> = HashMap::new();
        let mut parent: Vec<usize> = Vec::new();
        let mut node = |p: Point, l: LayerId, parent: &mut Vec<usize>| -> usize {
            *key.entry((p, l)).or_insert_with(|| {
                parent.push(parent.len());
                parent.len() - 1
            })
        };
        fn root(parent: &mut [usize], mut i: usize) -> usize {
            while parent[i] != i {
                parent[i] = parent[parent[i]];
                i = parent[i];
            }
            i
        }
        // Track pieces, split at other track ends lying on their interior.
        let mut edges: Vec<(usize, usize, f64, crate::ids::TrackId, Point)> = Vec::new();
        for &(id, t) in &tracks {
            let mut cuts: Vec<Point> = vec![t.seg.a, t.seg.b];
            for &(oid, o) in &tracks {
                if oid == id || o.layer != t.layer {
                    continue;
                }
                for q in [o.seg.a, o.seg.b] {
                    if q != t.seg.a && q != t.seg.b && t.seg.contains_point(q) {
                        cuts.push(q);
                    }
                }
            }
            cuts.sort_by_key(|&q| (q - t.seg.a).norm2());
            cuts.dedup();
            for w in cuts.windows(2) {
                let (i, j) = (node(w[0], t.layer, &mut parent), node(w[1], t.layer, &mut parent));
                edges.push((i, j, st.segment_delay_ps(t.layer, w[0], w[1]), id, w[0]));
            }
        }
        let keys: Vec<((Point, LayerId), usize)> = key.iter().map(|(k, v)| (*k, *v)).collect();
        for (_, v) in board.vias().filter(|(_, v)| v.net == net_id) {
            let at: Vec<usize> =
                keys.iter().filter(|((p, l), _)| *p == v.position && v.layers.contains(*l)).map(|x| x.1).collect();
            for w in at.windows(2) {
                let (a, b) = (root(&mut parent, w[0]), root(&mut parent, w[1]));
                parent[a] = b;
            }
        }
        for (_, pad) in board.pads().filter(|(_, p)| p.net == Some(net_id)) {
            let at: Vec<usize> = keys
                .iter()
                .filter(|((p, l), _)| pad.shape_on(*l).is_some_and(|s| s.contains_point(*p)))
                .map(|x| x.1)
                .collect();
            for w in at.windows(2) {
                let (a, b) = (root(&mut parent, w[0]), root(&mut parent, w[1]));
                parent[a] = b;
            }
        }
        let n = parent.len();
        // Adjacency on merged nodes.
        let mut adj: Vec<Vec<(usize, f64, usize)>> = vec![Vec::new(); n];
        for (k, &(a, b, d, _, _)) in edges.iter().enumerate() {
            let (a, b) = (root(&mut parent, a), root(&mut parent, b));
            if a != b {
                adj[a].push((b, d, k));
                adj[b].push((a, d, k));
            }
        }
        let limit = STUB_RISE_FRACTION * rise;
        let mut worst: Option<(f64, usize)> = None;
        for j in 0..n {
            if adj[j].len() < 3 {
                continue;
            }
            // Walk each branch through degree-2 nodes; (delay, leaf, first edge).
            let mut branches: Vec<(f64, bool, usize)> = Vec::new();
            for &(next, d, k) in &adj[j] {
                let (mut at, mut delay, mut edge) = (next, d, k);
                let mut steps = 0;
                while adj[at].len() == 2 && at != j && steps < edges.len() {
                    let &(nx, nd, nk) = adj[at].iter().find(|e| e.2 != edge).unwrap_or(&adj[at][0]);
                    at = nx;
                    delay += nd;
                    edge = nk;
                    steps += 1;
                }
                branches.push((delay, adj[at].len() == 1, k));
            }
            let through = branches.iter().filter(|b| !b.1).count();
            let mut leaves: Vec<(f64, usize)> = branches.iter().filter(|b| b.1).map(|b| (b.0, b.2)).collect();
            leaves.sort_by(|a, b| b.0.total_cmp(&a.0));
            // The longest leaves carry the path where fewer than two branches lead on.
            for &(delay, k) in leaves.iter().skip(2usize.saturating_sub(through)) {
                if delay > limit && worst.is_none_or(|w| delay > w.0) {
                    worst = Some((delay, k));
                }
            }
        }
        let Some((delay, k)) = worst else { continue };
        let (_, _, _, id, at) = edges[k];
        out.push(Violation {
            kind: ViolationKind::TopologyStub,
            layer: Some(board.track(id).layer),
            a: ItemRef::Track(id),
            b: None,
            location: at,
            required: 0,
            actual: delay,
            message: format!(
                "stub: {} has a {:.0} ps branch off its path (limit {:.0} ps, 20 % of the {:.0} ps rise time); \
                 daisy-chain the pins instead",
                net.name, delay, limit, rise
            ),
        });
    }
    out
}

/// The longest track (nm) a net's class loss budget allows: what the budget leaves after
/// its fixed loss and the net's present vias, on the routable layer that loses least per
/// mm at the class's width there (so a route the budget can carry is never called too
/// long; `loss_budgets` judges the real layers). `None` without a budget.
pub fn loss_length_ceiling(board: &Board, net: crate::ids::NetId) -> Option<Coord> {
    let class = board.rules.class(board.net(net).class);
    let (budget, f) = (class.loss_budget_db?, class.loss_frequency_ghz?);
    let z0 = class.impedance.or(class.diff_impedance.map(|z| z / 2.0)).unwrap_or(crate::loss::DEFAULT_Z0);
    let st = board.stackup();
    let best = st
        .routable()
        .iter()
        .map(|l| crate::loss::db_per_mm(st, l, class.rule(l).trace_width, z0, f))
        .fold(f64::INFINITY, f64::min);
    if !best.is_finite() || best <= 0.0 {
        return None;
    }
    let vias = board.vias().filter(|(_, v)| v.net == net).count();
    let fixed = class.loss_fixed_db.unwrap_or(0.0) + vias as f64 * class.loss_per_via_db.unwrap_or(0.0);
    Some(((budget - fixed).max(0.0) / best * 1e6) as Coord)
}

/// Nets over their class's loss budget: the insertion loss of the net's tracks at the
/// class's `loss_frequency_ghz` (`crate::loss`: conductor and dielectric estimates per
/// layer, at each track's width and the class's impedance target, else 50 Ω; half the
/// differential target for pairs; copper roughness where the stackup gives it), plus the
/// class's `loss_fixed_db` (connectors, packages) and `loss_per_via_db` for each of the
/// net's vias (escape vias included). The length that would fit is what the budget leaves
/// after the fixed and via losses, at the net's own loss per mm.
pub fn loss_budgets(board: &Board) -> Vec<Violation> {
    let st = board.stackup();
    let mut out = Vec::new();
    for (net_id, net) in board.nets() {
        let class = board.rules.class(net.class);
        let (Some(budget), Some(f)) = (class.loss_budget_db, class.loss_frequency_ghz) else { continue };
        let z0 = class.impedance.or(class.diff_impedance.map(|z| z / 2.0)).unwrap_or(crate::loss::DEFAULT_Z0);
        let (mut db, mut mm) = (0.0, 0.0);
        let mut first = None;
        for (id, t) in board.tracks().filter(|(_, t)| t.net == net_id) {
            let len = (t.seg.b - t.seg.a).length() / 1e6;
            db += len * crate::loss::db_per_mm(st, t.layer, t.width, z0, f);
            mm += len;
            first.get_or_insert((id, t.seg.a));
        }
        let vias = board.vias().filter(|(_, v)| v.net == net_id).count();
        let fixed = class.loss_fixed_db.unwrap_or(0.0) + vias as f64 * class.loss_per_via_db.unwrap_or(0.0);
        let copper = db;
        db += fixed;
        let Some((id, at)) = first.filter(|_| db > budget) else { continue };
        let fits = if copper > 0.0 { mm * (budget - fixed).max(0.0) / copper } else { 0.0 };
        out.push(Violation {
            kind: ViolationKind::LossBudget,
            layer: None,
            a: ItemRef::Track(id),
            b: None,
            location: at,
            required: 0,
            actual: db,
            message: format!(
                "loss budget: {} loses {:.2} dB at {} GHz over {:.1} mm of track{} (budget {:.2} dB, about {:.0} mm)",
                net.name,
                db,
                f,
                mm,
                if fixed > 0.0 { format!(", {fixed:.2} dB of it fixed and in {vias} vias") } else { String::new() },
                budget,
                fits
            ),
        });
    }
    out
}

/// Nets whose class keeps an `edge_margin` with tracks inside it: one warning per net, with
/// the length of its tracks that come closer to the board edge than the margin (Ott, *EMC
/// Engineering* p 679; Russ, *Signal Integrity* p 167).
pub fn edge_margins(board: &Board) -> Vec<Violation> {
    let outline = board.outline();
    let mut out = Vec::new();
    for (net_id, net) in board.nets() {
        let Some(margin) = board.rules.class(net.class).edge_margin else { continue };
        let mut total = 0.0;
        let mut first: Option<(crate::ids::TrackId, Point, LayerId, f64)> = None;
        for (id, t) in board.tracks().filter(|(_, t)| t.net == net_id) {
            let shape = t.shape();
            let gap = outline.edges().map(|e| shape.gap(&Shape::track(e.a, e.b, 0))).fold(f64::INFINITY, f64::min);
            if gap < margin as f64 {
                total += (t.seg.b - t.seg.a).length();
                if first.is_none_or(|f| gap < f.3) {
                    first = Some((id, t.seg.a, t.layer, gap));
                }
            }
        }
        let Some((id, at, layer, gap)) = first else { continue };
        out.push(Violation {
            kind: ViolationKind::EdgeMargin,
            layer: Some(layer),
            a: ItemRef::Track(id),
            b: None,
            location: at,
            required: margin,
            actual: gap,
            message: format!(
                "edge margin: {} runs {:.2} mm within {:.2} mm of the board edge (closest {:.2} mm)",
                net.name,
                total / 1e6,
                to_mm(margin),
                gap / 1e6
            ),
        });
    }
    out
}

/// Vias of nets whose class carries `current_a` that cannot carry it between them: vias of
/// the net within [`VIA_GROUP`] of one another share the current (an array at one layer
/// change). Only nets without copper areas are checked: on a plane or pour the current
/// spreads and each drop carries a share no one knows, while on tracks the vias are in
/// series with the whole current.
pub fn via_currents(board: &Board) -> Vec<Violation> {
    let plating = board.rules.limits.via_plating;
    let areas = board.copper_areas();
    let mut out = Vec::new();
    for (net_id, net) in board.nets() {
        let class = board.rules.class(net.class);
        let Some(amps) = class.current_a else { continue };
        if areas.iter().any(|a| a.net == net_id) {
            continue;
        }
        let rise = class.temperature_rise_c.unwrap_or(crate::current::DEFAULT_RISE_C);
        let vias: Vec<(ViaId, Point, f64)> = board
            .vias()
            .filter(|(_, v)| v.net == net_id)
            .map(|(id, v)| {
                let drill = v.drill.or(board.padstack(v.padstack).drill).unwrap_or(0);
                (
                    id,
                    v.position,
                    crate::current::via_current_by(board.rules.limits.via_current_model, drill, plating, rise),
                )
            })
            .collect();
        // Groups: vias within VIA_GROUP of one another, transitively.
        let mut group: Vec<usize> = (0..vias.len()).collect();
        fn root(g: &mut [usize], mut i: usize) -> usize {
            while g[i] != i {
                g[i] = g[g[i]];
                i = g[i];
            }
            i
        }
        for i in 0..vias.len() {
            for j in i + 1..vias.len() {
                if (vias[i].1 - vias[j].1).norm2() <= (VIA_GROUP as i128) * (VIA_GROUP as i128) {
                    let (a, b) = (root(&mut group, i), root(&mut group, j));
                    group[a] = b;
                }
            }
        }
        let mut cap: std::collections::BTreeMap<usize, (f64, usize)> = std::collections::BTreeMap::new();
        for (i, v) in vias.iter().enumerate() {
            let r = root(&mut group, i);
            let e = cap.entry(r).or_insert((0.0, 0));
            e.0 += v.2;
            e.1 += 1;
        }
        for (r, (carry, n)) in cap {
            if carry >= amps {
                continue;
            }
            let need = (amps / (carry / n as f64)).ceil() as usize;
            out.push(Violation {
                kind: ViolationKind::ViaCurrent,
                layer: None,
                a: ItemRef::Via(vias[r].0),
                b: None,
                location: vias[r].1,
                required: (amps * 1000.0) as Coord,
                actual: carry * 1000.0,
                message: format!(
                    "via current: {} carries {amps:.2} A but its {n} via(s) at ({:.3}, {:.3}) mm carry {carry:.2} A \
                     ({need} needed, {} µm plating)",
                    net.name,
                    to_mm(vias[r].1.x),
                    board.report_y(vias[r].1.y),
                    plating / 1000
                ),
            });
        }
    }
    out
}

/// Vias of one net closer than this share its current (nm).
pub const VIA_GROUP: Coord = 1_000_000;

/// The parallel-run rule for `net`'s tracks on `layer`: (longest total run, widest
/// edge-to-edge gap that counts), both nm. A class's `max_parallel_length` and
/// `parallel_gap` when it sets them. Otherwise, for a class with a rise time, on an
/// outer (microstrip) layer only: runs within 2 widths edge to edge (Bogatin, *SI/PI
/// Simplified* pp 527–528) may total the length at which near-end crosstalk saturates,
/// t_r·v/2 (pp 516–518), past which only far-end crosstalk grows, and it grows on
/// microstrip alone (pp 534–535; Russ p 139). `None`: no rule.
pub fn parallel_rule(board: &Board, net: crate::ids::NetId, layer: LayerId) -> Option<(Coord, Coord)> {
    let class = board.rules.class(board.net(net).class);
    let st = board.stackup();
    if let (Some(len), Some(gap)) = (class.max_parallel_length, class.parallel_gap) {
        return Some((len, gap));
    }
    let rise = class.rise_time_ps?;
    if layer != st.top() && layer != st.bottom() {
        return None;
    }
    let w = class.rule(layer).trace_width.max(board.rules.limits.min_trace_width);
    let saturation_mm = rise / st.layer(layer).ps_per_mm() / 2.0;
    let len = class.max_parallel_length.unwrap_or((saturation_mm * 1e6).round() as Coord);
    Some((len, class.parallel_gap.unwrap_or(2 * w)))
}

/// Nets that share more than their [`parallel_rule`] length side by side with another
/// net: the sum, over the net's tracks, of the stretches where a parallel
/// track of the other net on the same layer lies within the rule's gap edge to edge.
/// Crosstalk between two traces grows with their coupled length (far-end on microstrip;
/// near-end until half a rise time of travel: Bogatin, *SI/PI Simplified* pp 516–518,
/// 534–535). A diff pair's partner is meant to couple and is not counted.
pub fn parallel_runs(board: &Board) -> Vec<Violation> {
    use std::collections::HashMap;
    let partner: HashMap<crate::ids::NetId, crate::ids::NetId> =
        board.diff_pairs().flat_map(|(_, p)| [(p.p, p.n), (p.n, p.p)]).collect();
    // (net, other) -> (total nm, longest single run nm, its tracks and place, broadside)
    type Run = (f64, f64, ItemRef, ItemRef, Point, LayerId, bool);
    let st = board.stackup();
    let routable = st.routable();
    // A track couples to the tracks beside it and, across one dielectric with no plane
    // between, to those above and below it (broadside): the layers' separation counts like
    // the lateral gap, so a thick core keeps the two sides of a board apart.
    let near_layers = |l: LayerId| -> Vec<LayerId> {
        let mut v = vec![l];
        for k in [l.0.checked_sub(1), l.0.checked_add(1)].into_iter().flatten() {
            if (k as usize) < st.len() && routable.contains(LayerId(k)) && routable.contains(l) {
                v.push(LayerId(k));
            }
        }
        v
    };
    let mut runs: HashMap<(crate::ids::NetId, crate::ids::NetId), Run> = HashMap::new();
    for (id, t) in board.tracks() {
        let Some((_, gap)) = parallel_rule(board, t.net, t.layer) else { continue };
        let d = t.seg.b - t.seg.a;
        let len = (d.dot(d) as f64).sqrt();
        if len == 0.0 {
            continue;
        }
        let bbox = Rect::new(t.seg.a, t.seg.b);
        let reach = gap + t.width / 2;
        let area = Rect::new(
            Point::new(bbox.min.x - reach, bbox.min.y - reach),
            Point::new(bbox.max.x + reach, bbox.max.y + reach),
        );
        for (l, it) in near_layers(t.layer).into_iter().flat_map(|l| board.query_rect(l, area).map(move |it| (l, it))) {
            let ItemRef::Track(o) = it else { continue };
            let ot = board.track(o);
            if ot.net == t.net || ot.layer != l || partner.get(&t.net) == Some(&ot.net) {
                continue;
            }
            let e = ot.seg.b - ot.seg.a;
            if e.dot(e) == 0 || d.cross(e) != 0 {
                continue; // not parallel
            }
            let centre = (d.cross(ot.seg.a - t.seg.a) as f64).abs() / len;
            let edge = (centre - (t.width + ot.width) as f64 / 2.0).max(0.0);
            let rise = (st.layer_z(l) - st.layer_z(t.layer)).abs() as f64;
            if edge.hypot(rise) > gap as f64 {
                continue;
            }
            let along = |p: Point| d.dot(p - t.seg.a) as f64 / len;
            let (s0, s1) = (along(ot.seg.a), along(ot.seg.b));
            let overlap = (s0.max(s1).min(len) - s0.min(s1).max(0.0)).max(0.0);
            if overlap <= 0.0 {
                continue;
            }
            let at = t.seg.a
                + Point::new(
                    (d.x as f64 * s0.min(s1).max(0.0) / len) as Coord,
                    (d.y as f64 * s0.min(s1).max(0.0) / len) as Coord,
                );
            let broadside = l != t.layer;
            let r = runs.entry((t.net, ot.net)).or_insert((0.0, 0.0, ItemRef::Track(id), it, at, t.layer, broadside));
            r.0 += overlap;
            if overlap > r.1 {
                *r = (r.0, overlap, ItemRef::Track(id), it, at, t.layer, broadside);
            }
        }
    }
    let mut keys: Vec<_> = runs.keys().copied().collect();
    keys.sort();
    let mut out = Vec::new();
    for (n, m) in keys {
        let (total, _, a, b, at, layer, broadside) = runs[&(n, m)];
        let limit = parallel_rule(board, n, layer).map_or(Coord::MAX, |r| r.0);
        // Both nets limited: one warning for the pair, from the stricter side.
        if let Some(&(back, _, _, _, _, back_layer, _)) = runs.get(&(m, n)) {
            let other = parallel_rule(board, m, back_layer).map_or(Coord::MAX, |r| r.0);
            if (other, m) < (limit, n) && back > other as f64 {
                continue;
            }
        }
        if total <= limit as f64 {
            continue;
        }
        out.push(Violation {
            kind: ViolationKind::ParallelRun,
            layer: Some(layer),
            a,
            b: Some(b),
            location: at,
            required: limit,
            actual: total,
            message: format!(
                "parallel run: {} runs {:.2} mm {} {} (limit {:.2} mm)",
                board.net(n).name,
                total / 1e6,
                if broadside { "over or under (broadside)" } else { "beside" },
                board.net(m).name,
                to_mm(limit)
            ),
        });
    }
    out
}

/// Tracks of one net meeting at an acute angle: at a shared end point, or where one ends on
/// the other (a T-join). The wedge between them can trap etchant (EMA DFM guide p 5; Sierra
/// Circuits DFM handbook p 87); right angles are not traps (Ritchey, *Right the First
/// Time* v1 p 224). Exact integer test: the two directions away from the junction have a
/// positive dot product and are not parallel.
pub fn acute_angles(board: &Board) -> Vec<Violation> {
    let mut out = Vec::new();
    let mut seen: std::collections::HashSet<(ItemRef, ItemRef)> = std::collections::HashSet::new();
    for (_, t) in board.tracks() {
        for p in [t.seg.a, t.seg.b] {
            // Under a pad or via of the net the copper fills the wedge.
            let covered = board.query_rect(t.layer, Rect::from_center(p, 1, 1)).any(|it| {
                matches!(it, ItemRef::Pad(_) | ItemRef::Via(_))
                    && board.item_net(it) == Some(t.net)
                    && board.item_shape(it, t.layer).is_some_and(|sh| sh.intersects(&Shape::circle(p, 0)))
            });
            if covered {
                continue;
            }
            // Directions away from `p` along each track of the net touching it.
            let mut rays: Vec<(ItemRef, Point)> = Vec::new();
            let mut tee = false;
            for it in board.query_rect(t.layer, Rect::from_center(p, 1, 1)) {
                let ItemRef::Track(o) = it else { continue };
                let ot = board.track(o);
                if ot.net != t.net || ot.layer != t.layer {
                    continue;
                }
                let s = ot.seg;
                if s.a == s.b {
                    continue;
                }
                if p == s.a {
                    rays.push((it, s.b - s.a));
                } else if p == s.b {
                    rays.push((it, s.a - s.b));
                } else if s.contains_point(p) {
                    tee = true;
                    rays.push((it, s.b - s.a));
                    rays.push((it, s.a - s.b));
                }
            }
            for (i, &(ia, ra)) in rays.iter().enumerate() {
                for &(ib, rb) in &rays[i + 1..] {
                    if ia == ib || ra.dot(rb) <= 0 || ra.cross(rb) == 0 {
                        continue;
                    }
                    let key = if ia < ib { (ia, ib) } else { (ib, ia) };
                    if !seen.insert(key) {
                        continue;
                    }
                    let deg = (ra.cross(rb) as f64).atan2(ra.dot(rb) as f64).abs().to_degrees();
                    out.push(Violation {
                        kind: ViolationKind::AcuteAngle,
                        layer: Some(t.layer),
                        a: key.0,
                        b: Some(key.1),
                        location: p,
                        required: 90,
                        actual: deg,
                        message: format!(
                            "acute angle: tracks of {} meet at {deg:.0}° ({}) on {} at ({:.3}, {:.3}) mm (acid trap)",
                            board.net(t.net).name,
                            if tee { "T-join" } else { "corner" },
                            board.stackup().layer(t.layer).name,
                            to_mm(p.x),
                            board.report_y(p.y)
                        ),
                    });
                }
            }
        }
    }
    out.sort_by_key(|x| (x.a, x.b));
    out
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

fn check_occurrence(board: &Board, item: ItemRef, layer: LayerId, reach: Coord) -> (Vec<Violation>, usize) {
    let mut out = Vec::new();
    let mut pairs = 0;
    let Some(shape) = board.item_shape(item, layer) else {
        return (out, 0);
    };
    let net = board.item_net(item);
    let bbox = shape.bbox();
    let lname = &board.stackup().layer(layer).name;

    for other in board.query_rect(layer, bbox.inflate(reach)) {
        if other == item {
            continue;
        }
        let Some(oshape) = board.item_shape(other, layer) else { continue };
        if let ItemRef::Keepout(k) = other {
            let ko = board.keepout(k);
            let applies = match (ko.kind, item) {
                (_, ItemRef::Pad(_)) => false,
                (KeepoutKind::All, _) => true,
                (KeepoutKind::Track, ItemRef::Track(_)) => true,
                (KeepoutKind::Via, ItemRef::Via(_)) => true,
                _ => false,
            };
            pairs += 1;
            if applies && !ko.exempts(net) && ko.blocks(&shape) {
                out.push(Violation {
                    kind: ViolationKind::Keepout,
                    layer: Some(layer),
                    a: item,
                    b: Some(other),
                    location: marker(&bbox, &oshape.bbox(), 0),
                    required: 0,
                    actual: shape.gap(&oshape),
                    message: format!(
                        "{} intrudes into keepout {} on {lname}",
                        describe(board, item),
                        ko.name.as_deref().unwrap_or("")
                    ),
                });
            }
            continue;
        }
        // Visit each unordered pair once.
        if other < item {
            continue;
        }
        let onet = board.item_net(other);
        if net.is_some() && net == onet {
            continue;
        }
        // Pads of one part that share a pin name are one pin drawn as several pads (a
        // mounting hole with its ring of via pads, a split thermal pad): overlapping is
        // what they are for, with or without a net.
        if let (ItemRef::Pad(a), ItemRef::Pad(b)) = (item, other) {
            let (pa, pb) = (board.pad(a), board.pad(b));
            if pa.component == pb.component && pa.pin == pb.pin {
                continue;
            }
        }
        pairs += 1;
        let mut required = board.drc_clearance(layer, net, onet, &shape, &oshape);
        // A two-item custom rule replaces it (the last that matches, as in KiCad).
        if !board.rules.pair_rules.is_empty() {
            if let (Some(x), Some(y)) = (board.item_view(item, &shape), board.item_view(other, &oshape)) {
                if let Some(c) = board.pair_rule_clearance(layer, &x, &y) {
                    required = c.max(board.rules.limits.min_clearance).max(board.voltage_clearance(layer, net, onet));
                }
            }
        }
        // Pads of one part keep the land pattern's spacing when a rule gives one.
        if let (ItemRef::Pad(a), ItemRef::Pad(b), Some(c)) = (item, other, board.rules.same_part_pad_clearance) {
            if board.pad(a).component == board.pad(b).component {
                required = c;
            }
        }
        // Copper within `DRC_EPSILON` of the limit passes, as in KiCad's DRC (exported
        // designs carry nm rounding); router probes stay exact.
        match shape.dist_cmp(&oshape, (required - DRC_EPSILON).max(0)) {
            Ordering::Less => {
                let short = shape.intersects(&oshape);
                let gap = shape.gap(&oshape).max(0.0);
                let location = marker(&bbox, &oshape.bbox(), required / 2);
                let at = format!("({:.3}, {:.3}) mm", to_mm(location.x), board.report_y(location.y));
                out.push(Violation {
                    kind: if short { ViolationKind::Short } else { ViolationKind::Clearance },
                    layer: Some(layer),
                    a: item,
                    b: Some(other),
                    location,
                    required,
                    actual: gap,
                    message: if short {
                        format!(
                            "short between {} and {} on {lname} near {at}",
                            describe(board, item),
                            describe(board, other)
                        )
                    } else {
                        // Enough digits that the two figures differ (a gap just under the
                        // limit must not read "0.1500 < 0.1500").
                        let digits = (4..=6)
                            .find(|&d| format!("{:.d$}", gap / 1e6) != format!("{:.d$}", to_mm(required)))
                            .unwrap_or(6);
                        format!(
                            "clearance {:.digits$} mm < {:.digits$} mm between {} and {} on {lname} near {at}",
                            gap / 1e6,
                            to_mm(required),
                            describe(board, item),
                            describe(board, other)
                        )
                    },
                });
            }
            Ordering::Equal | Ordering::Greater => {}
        }
    }

    // Board edge: the shape must lie inside the outline and keep `edge_clearance` from it.
    let outline = board.outline();
    let edge = board.edge_clearance(layer);
    let inside = outline.contains(shape.core.anchor());
    let too_close = outline.edges().any(|e| shape.dist_cmp(&Shape::track(e.a, e.b, 0), edge) == Ordering::Less);
    if !inside || too_close {
        let actual = outline.edges().map(|e| shape.gap(&Shape::track(e.a, e.b, 0))).fold(f64::INFINITY, f64::min);
        out.push(Violation {
            kind: ViolationKind::EdgeClearance,
            layer: Some(layer),
            a: item,
            b: None,
            location: shape.core.anchor(),
            required: edge,
            actual: if inside { actual } else { -actual },
            message: if inside {
                format!(
                    "{} is {:.4} mm from the board edge (min {:.4} mm) on {lname}",
                    describe(board, item),
                    actual / 1e6,
                    to_mm(edge)
                )
            } else {
                format!("{} is outside the board outline on {lname}", describe(board, item))
            },
        });
    }
    (out, pairs)
}

/// Clearance shortfalls up to this much are not reported (KiCad's `DRCEpsilon`, 0.5 µm):
/// designs drawn in another tool carry nm rounding at the limit.
pub const DRC_EPSILON: Coord = 500;

/// Plated holes (vias, drilled pads) closer than `min_hole_clearance` to other nets'
/// copper, on every copper layer the hole passes. One violation per hole and item.
fn hole_clearances(board: &Board) -> Vec<Violation> {
    let hc = board.rules.limits.min_hole_clearance;
    let mut out = Vec::new();
    if hc <= 0 {
        return out;
    }
    let holes = board
        .vias()
        .filter_map(|(id, v)| v.drill.map(|d| (ItemRef::Via(id), v.position, d, v.layers, Some(v.net))))
        .chain(board.pads().filter_map(|(id, p)| {
            // Plated: a drilled pad with copper.
            p.drill
                .filter(|&d| d > 0 && !p.shapes.is_empty())
                .map(|d| (ItemRef::Pad(id), p.position, d, p.layers, p.net))
        }))
        .collect::<Vec<_>>();
    for (hole, at, drill, layers, net) in holes {
        let mut seen = std::collections::BTreeSet::new();
        for l in layers.iter() {
            for other in board.hole_copper_conflicts(at, drill, l, net) {
                // Pads of one part sit as the land pattern places them.
                if let (ItemRef::Pad(a), ItemRef::Pad(b)) = (hole, other) {
                    if board.pad(a).component == board.pad(b).component {
                        continue;
                    }
                }
                if !seen.insert(other) {
                    continue;
                }
                let gap = board.item_shape(other, l).map_or(0.0, |s| Shape::circle(at, drill / 2).gap(&s));
                out.push(Violation {
                    kind: ViolationKind::HoleClearance,
                    layer: Some(l),
                    a: hole,
                    b: Some(other),
                    location: at,
                    required: hc,
                    actual: gap,
                    message: format!(
                        "hole clearance {:.4} mm < {:.4} mm between the hole of {} and {} on {}",
                        gap / 1e6,
                        to_mm(hc),
                        describe(board, hole),
                        describe(board, other),
                        board.stackup().layer(l).name
                    ),
                });
            }
        }
    }
    out
}

/// Per-item (non-pairwise) checks: track widths and via sizes.
fn check_items(board: &Board) -> Vec<Violation> {
    let mut out = hole_clearances(board);
    let limits = board.rules.limits;
    for (id, v) in board.vias() {
        let Some(drill) = v.drill else { continue };
        for other in board.hole_conflicts(v.position, drill, v.layers, Some(ItemRef::Via(id))) {
            // Each via pair once (from the lower id); via-to-pad from the via.
            if matches!(other, ItemRef::Via(o) if o < id) {
                continue;
            }
            let (q, d) = match other {
                ItemRef::Via(o) => (board.via(o).position, board.via(o).drill.unwrap_or(0)),
                ItemRef::Pad(p) => (board.pad(p).position, board.pad(p).drill.unwrap_or(0)),
                _ => continue,
            };
            let wall = v.position.dist(q) - (drill + d) as f64 / 2.0;
            out.push(Violation {
                kind: ViolationKind::HoleToHole,
                layer: None,
                a: ItemRef::Via(id),
                b: Some(other),
                location: v.position,
                required: limits.min_hole_to_hole,
                actual: wall,
                message: format!(
                    "{} hole is {:.4} mm from the hole of {} (minimum {:.4} mm)",
                    describe(board, ItemRef::Via(id)),
                    wall / 1e6,
                    describe(board, other),
                    to_mm(limits.min_hole_to_hole)
                ),
            });
        }
    }
    for (id, t) in board.tracks() {
        let class = board.rules.class(board.net(t.net).class);
        // Neck-down relaxes the class's width inside its regions; it never asks more.
        let class_req = class.required_width(t.layer, board.rules.class_width_is_minimum, &limits);
        let required = match board.drc_neck_width_for(t.layer, t.seg, t.width) {
            Some(w) => w.min(class_req),
            None => class_req,
        };
        if t.width < required {
            out.push(Violation {
                kind: ViolationKind::TrackWidth,
                layer: Some(t.layer),
                a: ItemRef::Track(id),
                b: None,
                location: t.seg.a.midpoint(t.seg.b),
                required,
                actual: t.width as f64,
                message: format!(
                    "track width {:.4} mm < {:.4} mm ({} on {})",
                    to_mm(t.width),
                    to_mm(required),
                    class.name,
                    board.stackup().layer(t.layer).name
                ),
            });
        }
    }
    for (id, v) in board.vias() {
        let pad = v.pad_shapes().map(|(_, s)| s.bbox().width().min(s.bbox().height())).min().unwrap_or(0);
        // A via spanning exactly one dielectric (two adjacent layers) that is not a through
        // via (as it would be on a 2-layer board) is a laser microvia.
        let micro = board.is_microvia(v);
        let (min_drill, min_pad) = if micro {
            (limits.min_microvia_drill, limits.min_microvia_pad)
        } else {
            (limits.min_via_drill, limits.min_via_pad)
        };
        // The via's own drill, else its padstack's (router vias carry it there).
        let drill = v.drill.or(board.padstack(v.padstack).drill);
        let drill_bad = drill.is_some_and(|d| d < min_drill);
        if drill_bad || pad < min_pad {
            out.push(Violation {
                kind: ViolationKind::ViaSize,
                layer: None,
                a: ItemRef::Via(id),
                b: None,
                location: v.position,
                required: if drill_bad { min_drill } else { min_pad },
                actual: if drill_bad { drill.unwrap_or(0) as f64 } else { pad as f64 },
                message: format!(
                    "{} {} below fab minimum (drill {:.3} mm / pad {:.3} mm)",
                    if micro { "microvia" } else { "via" },
                    board.padstack(v.padstack).name,
                    to_mm(drill.unwrap_or(0)),
                    to_mm(pad)
                ),
            });
        }
    }
    out
}

/// Manufacturability of plated holes: annular rings (vias and through-hole pads, every
/// layer with copper), drill aspect ratios (vias), and microvia stack depth.
fn check_holes(board: &Board) -> Vec<Violation> {
    let lim = board.rules.limits;
    let st = board.stackup();
    let mut out = Vec::new();
    let ring_of = |shapes: &[(LayerId, Shape)], at: Point, drill: Coord| {
        shapes.iter().map(|(l, s)| (*l, s.depth_of(at) - drill as f64 / 2.0)).min_by(|a, b| a.1.total_cmp(&b.1))
    };
    let mut ring = |item: ItemRef, shapes: &[(LayerId, Shape)], at: Point, drill: Option<Coord>, min: Coord| {
        let Some(d) = drill.filter(|&d| d > 0 && min > 0) else { return };
        let what = if matches!(item, ItemRef::Pad(_)) { "pad" } else { "via" };
        if let Some((l, r)) = ring_of(shapes, at, d).filter(|&(_, r)| r < min as f64) {
            out.push(Violation {
                kind: ViolationKind::AnnularRing,
                layer: Some(l),
                a: item,
                b: None,
                location: at,
                required: min,
                actual: r,
                message: format!(
                    "{what} annular ring {:.3} mm < {:.3} mm on {} (drill {:.3} mm)",
                    r / 1e6,
                    to_mm(min),
                    st.layer(l).name,
                    to_mm(d)
                ),
            });
        }
    };
    for (id, p) in board.pads() {
        ring(ItemRef::Pad(id), &p.shapes, p.position, p.drill, lim.min_pad_annular_ring);
    }
    for (id, v) in board.vias() {
        let pads: Vec<(LayerId, Shape)> = v.pad_shapes().cloned().collect();
        ring(ItemRef::Via(id), &pads, v.position, v.drill, lim.min_annular_ring);
    }
    for (id, v) in board.vias() {
        let (Some(d), Some(a), Some(b)) = (v.drill.filter(|&d| d > 0), v.layers.first(), v.layers.last()) else {
            continue;
        };
        let micro = board.is_microvia(v);
        let max = if micro { lim.max_microvia_aspect_ratio } else { lim.max_aspect_ratio };
        let depth = (st.layer_z(b) - st.layer_z(a)).abs();
        let ratio = depth as f64 / d as f64;
        if max > 0.0 && ratio > max * (1.0 + 1e-9) {
            out.push(Violation {
                kind: ViolationKind::AspectRatio,
                layer: None,
                a: ItemRef::Via(id),
                b: None,
                location: v.position,
                required: (d as f64 * max).round() as Coord,
                actual: depth as f64,
                message: format!(
                    "{} {} drills {:.3} mm with a {:.3} mm drill: aspect ratio {ratio:.2} > {max:.2}",
                    if micro { "microvia" } else { "via" },
                    board.padstack(v.padstack).name,
                    to_mm(depth),
                    to_mm(d)
                ),
            });
        }
    }
    for (id, v) in board.vias() {
        let Some(max) = board.rules.class(board.net(v.net).class).max_via_stub else { continue };
        let used = board.via_layers_used(v);
        let stub = st.via_stub(v.layers, used);
        if stub > max {
            out.push(Violation {
                kind: ViolationKind::ViaStub,
                layer: None,
                a: ItemRef::Via(id),
                b: None,
                location: v.position,
                required: max,
                actual: stub as f64,
                message: format!(
                    "via stub {:.3} mm > {:.3} mm ({} uses {} of {})",
                    to_mm(stub),
                    to_mm(max),
                    board.net(v.net).name,
                    layer_names(board, used),
                    layer_names(board, v.layers)
                ),
            });
        }
    }
    // Through-hole pins: the barrel beyond the layers the net leaves on, counted from the
    // component's side (a connector pin entered from the near layer is all stub).
    for (id, pad) in board.pads() {
        let Some(net) = pad.net else { continue };
        let Some(max) = board.rules.class(board.net(net).class).max_via_stub else { continue };
        let used = board.pad_layers_used(id);
        if used.is_empty() {
            continue;
        }
        let stub = board.pin_stub(id, used);
        if stub > max {
            let c = board.component(pad.component);
            out.push(Violation {
                kind: ViolationKind::ViaStub,
                layer: None,
                a: ItemRef::Pad(id),
                b: None,
                location: pad.position,
                required: max,
                actual: stub as f64,
                message: format!(
                    "pin stub {:.3} mm > {:.3} mm ({}-{}: {} leaves on {})",
                    to_mm(stub),
                    to_mm(max),
                    c.refdes,
                    pad.pin,
                    board.net(net).name,
                    layer_names(board, used)
                ),
            });
        }
    }
    if lim.max_stacked_microvias > 0 {
        // Microvias of one net whose drills overlap in plan, chained through consecutive
        // dielectrics, form a stack.
        let micro: Vec<(ViaId, &Via)> =
            board.vias().filter(|(_, v)| board.is_microvia(v) && v.drill.is_some()).collect();
        let stacked = |a: &Via, b: &Via| {
            let r = (a.drill.unwrap_or(0) + b.drill.unwrap_or(0)) / 2;
            a.net == b.net && a.position.dist2(b.position) < (r as i128) * (r as i128)
        };
        let max = lim.max_stacked_microvias as usize;
        for &(id, v) in &micro {
            // Count the stack downward from its topmost via only.
            let top = v.layers.first();
            if micro.iter().any(|(_, w)| w.layers.last() == top && stacked(v, w)) {
                continue;
            }
            let (mut depth, mut cur) = (1usize, v);
            while let Some((_, next)) =
                micro.iter().find(|(_, w)| w.layers.first() == cur.layers.last() && stacked(cur, w))
            {
                depth += 1;
                cur = next;
            }
            if depth > max {
                out.push(Violation {
                    kind: ViolationKind::StackedMicrovias,
                    layer: None,
                    a: ItemRef::Via(id),
                    b: None,
                    location: v.position,
                    required: max as Coord,
                    actual: depth as f64,
                    message: format!("{depth} microvias stacked at this point, at most {max} allowed"),
                });
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::board::{FixedState, Footprint, FootprintPin, Keepout, Padstack, Placement, ProbeKind};
    use crate::geom::Polygon;
    use crate::layer::{LayerSet, Stackup};
    use crate::rules::{LayerRule, NeckDown, NetClass, Rules};
    use crate::units::{MM, UM};

    fn board() -> Board {
        let mut rules = Rules::new(NetClass::new("DEFAULT", LayerRule::new(100 * UM, 100 * UM)));
        rules.edge_clearance = 200 * UM;
        let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(20 * MM, 20 * MM)));
        Board::new("drc", Stackup::kicad_signal(2), rules, outline)
    }

    #[test]
    fn uncoupled_length_counts_parallel_partners_with_nothing_between() {
        let mut b = board();
        let (p, n) = (b.add_net("D_P", None).unwrap(), b.add_net("D_N", None).unwrap());
        let (l, w, f) = (LayerId(0), 100 * UM, FixedState::Unfixed);
        let pt = |x: f64, y: f64| Point::new((x * MM as f64) as Coord, (y * MM as f64) as Coord);
        // P: 10 mm along y = 5. N: parallel 0.3 mm below over x 2..8 (coupled 6 mm), a
        // second parallel run further away over the same span (the first lies between, so
        // it does not count), and a perpendicular stub (not parallel: no count).
        b.add_track(p, l, pt(1.0, 5.0), pt(11.0, 5.0), w, f).unwrap();
        b.add_track(n, l, pt(2.0, 4.7), pt(8.0, 4.7), w, f).unwrap();
        b.add_track(n, l, pt(2.0, 3.0), pt(8.0, 3.0), w, f).unwrap();
        b.add_track(n, l, pt(9.0, 4.7), pt(9.0, 2.0), w, f).unwrap();
        let (unc, total) = uncoupled_length(&b, p, n);
        assert!((total - 14.7 * MM as f64).abs() < 1.0, "{total}");
        assert!((unc - 8.7 * MM as f64).abs() < 10.0, "{unc}");
        // A long N opposite a P split in two (a bump): both pieces couple, seen from N.
        let mut b = board();
        let (p, n) = (b.add_net("E_P", None).unwrap(), b.add_net("E_N", None).unwrap());
        b.add_track(n, l, pt(1.0, 5.0), pt(11.0, 5.0), w, f).unwrap();
        b.add_track(p, l, pt(1.0, 5.3), pt(5.0, 5.3), w, f).unwrap();
        b.add_track(p, l, pt(6.0, 5.3), pt(11.0, 5.3), w, f).unwrap();
        let (unc, total) = uncoupled_length(&b, p, n);
        assert!((total - 10.0 * MM as f64).abs() < 1.0, "{total}");
        assert!((unc - MM as f64).abs() < 10.0, "{unc}");
        // A distant parallel partner with nothing between couples unless the declared gap
        // limits exclude it.
        let mut b = board();
        let (p, n) = (b.add_net("F_P", None).unwrap(), b.add_net("F_N", None).unwrap());
        b.add_track(p, l, pt(1.0, 5.0), pt(11.0, 5.0), w, f).unwrap();
        b.add_track(n, l, pt(1.0, 7.0), pt(11.0, 7.0), w, f).unwrap();
        assert!(uncoupled_length(&b, p, n).0 < 10.0);
        let d = b.rules.default_class();
        b.rules.class_mut(d).pair_gap_limits.push((None, Some(90 * UM), Some(500 * UM)));
        assert!((uncoupled_length(&b, p, n).0 - 10.0 * MM as f64).abs() < 10.0);
    }

    #[test]
    fn detects_clearance_short_and_respects_same_net() {
        let mut b = board();
        let a = b.add_net("A", None).unwrap();
        let c = b.add_net("C", None).unwrap();
        let l = LayerId(0);
        b.add_track(a, l, Point::new(2 * MM, 5 * MM), Point::new(10 * MM, 5 * MM), 100 * UM, FixedState::Unfixed)
            .unwrap();
        // Same net, overlapping: fine.
        b.add_track(a, l, Point::new(10 * MM, 5 * MM), Point::new(10 * MM, 9 * MM), 100 * UM, FixedState::Unfixed)
            .unwrap();
        assert!(check(&b).is_clean());
        // Other net exactly at clearance (200 µm centerline spacing): fine.
        b.add_track(
            c,
            l,
            Point::new(2 * MM, 5 * MM + 200 * UM),
            Point::new(8 * MM, 5 * MM + 200 * UM),
            100 * UM,
            FixedState::Unfixed,
        )
        .unwrap();
        assert!(check(&b).is_clean());
        // A micrometre closer: violation (shortfalls under `DRC_EPSILON` are rounding).
        b.add_track(
            c,
            l,
            Point::new(2 * MM, 5 * MM - 200 * UM + UM),
            Point::new(8 * MM, 5 * MM - 200 * UM + UM),
            100 * UM,
            FixedState::Unfixed,
        )
        .unwrap();
        let r = check(&b);
        assert_eq!(r.count(ViolationKind::Clearance), 1, "{:#?}", r.violations);
        // Crossing track: short.
        b.add_track(
            c,
            l,
            Point::new(4 * MM, 3 * MM),
            Point::new(4 * MM, 4 * MM + 950 * UM),
            100 * UM,
            FixedState::Unfixed,
        )
        .unwrap();
        let r = check(&b);
        assert_eq!(r.count(ViolationKind::Short), 1, "{:#?}", r.violations);
        // Different layer: no interaction.
        b.add_track(
            c,
            LayerId(1),
            Point::new(2 * MM, 5 * MM),
            Point::new(10 * MM, 5 * MM),
            100 * UM,
            FixedState::Unfixed,
        )
        .unwrap();
        assert_eq!(check(&b).violations.len(), 2);
    }

    #[test]
    fn diff_pair_legs_only_need_the_pair_gap() {
        let mut b = board();
        let diff = b.rules.add_class(NetClass::new("DIFF", LayerRule::diff(100 * UM, 120 * UM, 200 * UM)));
        let (p, n, x) = (
            b.add_net("CLK_P", Some(diff)).unwrap(),
            b.add_net("CLK_N", Some(diff)).unwrap(),
            b.add_net("X", Some(diff)).unwrap(),
        );
        b.add_diff_pair("CLK", p, n, Some(diff)).unwrap();
        let l = LayerId(0);
        assert_eq!(b.required_clearance(l, Some(p), Some(n)), 120 * UM);
        assert_eq!(b.required_clearance(l, Some(p), Some(x)), 200 * UM);
        // Legs 220 µm apart centre to centre (100 µm wide): the gap is exactly 120 µm.
        let leg = |b: &mut Board, net, y: i64| {
            b.add_track(net, l, Point::new(2 * MM, y), Point::new(10 * MM, y), 100 * UM, FixedState::Unfixed).unwrap()
        };
        leg(&mut b, p, 5 * MM);
        leg(&mut b, n, 5 * MM + 220 * UM);
        assert!(check(&b).is_clean(), "{:#?}", check(&b).violations);
        // A third net at the same spacing violates the class clearance.
        leg(&mut b, x, 5 * MM + 440 * UM);
        let r = check(&b);
        assert_eq!(r.count(ViolationKind::Clearance), 1);
        assert_eq!(r.violations[0].required, 200 * UM);
    }

    #[test]
    fn microvia_limits_apply_to_single_dielectric_spans_only() {
        let rules = Rules::new(NetClass::new("DEFAULT", LayerRule::new(100 * UM, 100 * UM)));
        let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(20 * MM, 20 * MM)));
        let mut b = Board::new("micro", hdi4(), rules, outline);
        let a = b.add_net("A", None).unwrap();
        let ps = Padstack::through(
            "Via[0-3]_200:100_um",
            LayerSet::all(4),
            Shape::circle(Point::ORIGIN, 100 * UM),
            100 * UM,
        );
        let ps = b.add_padstack(ps);
        // L1→L2 laser microvia: within the 75 µm / 200 µm microvia limits.
        b.add_via(a, Point::new(5 * MM, 5 * MM), ps, Some((LayerId(0), LayerId(1))), FixedState::Unfixed).unwrap();
        assert!(check(&b).is_clean(), "{:#?}", check(&b).violations);
        // The same size as a through via breaks the mechanical 150 µm / 300 µm limits.
        b.add_via(a, Point::new(10 * MM, 5 * MM), ps, None, FixedState::Unfixed).unwrap();
        let r = check(&b);
        assert_eq!(r.count(ViolationKind::ViaSize), 1);
        assert!(r.violations[0].message.starts_with("via "), "{}", r.violations[0].message);
    }

    /// Four layers with 0.1 mm build-up dielectrics under F.Cu and over B.Cu (1.6 mm board).
    fn hdi4() -> Stackup {
        use crate::layer::Layer;
        Stackup::new(vec![
            Layer::signal("F.Cu").with_thickness_below(100 * UM),
            Layer::signal("In1.Cu").with_thickness_below(1_400 * UM),
            Layer::signal("In2.Cu").with_thickness_below(100 * UM),
            Layer::signal("B.Cu"),
        ])
    }

    fn via_board() -> (Board, crate::ids::NetId) {
        let rules = Rules::new(NetClass::new("DEFAULT", LayerRule::new(100 * UM, 100 * UM)));
        let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(20 * MM, 20 * MM)));
        let mut b = Board::new("vias", hdi4(), rules, outline);
        let a = b.add_net("A", None).unwrap();
        (b, a)
    }

    #[test]
    fn nets_at_different_voltages_keep_the_ipc_spacing_for_their_layer() {
        let (mut b, lv) = via_board();
        let mut hv = NetClass::new("HV", LayerRule::new(100 * UM, 100 * UM));
        hv.voltage = Some(48.0);
        let hv = b.rules.add_class(hv);
        let h = b.add_net("VBUS48", Some(hv)).unwrap();
        // Tracks 0.3 mm apart, edge to edge.
        let (y0, y1) = (5 * MM, 5 * MM + 400 * UM);
        for l in [LayerId(0), LayerId(1)] {
            b.add_track(lv, l, Point::new(2 * MM, y0), Point::new(10 * MM, y0), 100 * UM, FixedState::Unfixed).unwrap();
            b.add_track(h, l, Point::new(2 * MM, y1), Point::new(10 * MM, y1), 100 * UM, FixedState::Unfixed).unwrap();
        }
        // 48 V: 0.6 mm on a bare outer layer, 0.1 mm inside the board.
        let r = check(&b);
        assert_eq!(r.count(ViolationKind::Clearance), 1, "{:#?}", r.violations);
        assert_eq!(r.violations[0].layer, Some(LayerId(0)));
        assert_eq!(r.violations[0].required, 600 * UM);
        // A polymer coating brings the outer requirement to 0.13 mm.
        b.rules.voltage_env.coating = crate::voltage::Coating::Polymer;
        assert!(check(&b).is_clean(), "{:#?}", check(&b).violations);
        b.rules.voltage_env.coating = crate::voltage::Coating::None;
        assert_eq!(b.voltage_clearance(LayerId(0), Some(lv), Some(h)), 600 * UM);
        assert_eq!(b.voltage_clearance(LayerId(0), Some(h), Some(h)), 0);
        assert_eq!(b.rules.max_clearance(), 600 * UM, "probes reach as far as the voltage spacing");
    }

    #[test]
    fn annular_rings_are_measured_on_every_layer_from_the_drill_wall() {
        let (mut b, a) = via_board();
        b.rules.limits.min_annular_ring = 100 * UM;
        // 0.6 mm pad, 0.3 mm drill: a 0.15 mm ring.
        let ps =
            b.add_padstack(Padstack::through("v", LayerSet::all(4), Shape::circle(Point::ORIGIN, 300 * UM), 300 * UM));
        b.add_via(a, Point::new(5 * MM, 5 * MM), ps, None, FixedState::Unfixed).unwrap();
        assert!(check(&b).is_clean(), "{:#?}", check(&b).violations);
        // A 0.45 mm square pad around a 0.3 mm drill leaves 0.075 mm at the flats.
        let sq = Shape::rect(Rect::new(Point::new(-225 * UM, -225 * UM), Point::new(225 * UM, 225 * UM)));
        let ps2 = b.add_padstack(Padstack::through("sq", LayerSet::all(4), sq, 300 * UM));
        b.add_via(a, Point::new(10 * MM, 5 * MM), ps2, None, FixedState::Unfixed).unwrap();
        let r = check(&b);
        assert_eq!(r.count(ViolationKind::AnnularRing), 1, "{:#?}", r.violations);
        let v = &r.violations[0];
        assert!((v.actual - 75_000.0).abs() < 1.0, "{}", v.actual);
        // Pads have their own limit, unchecked by default.
        assert_eq!(b.rules.limits.min_pad_annular_ring, 0);
    }

    #[test]
    fn aspect_ratios_follow_the_drilled_depth() {
        let (mut b, a) = via_board();
        b.rules.limits.min_via_drill = 100 * UM;
        let ps =
            b.add_padstack(Padstack::through("v", LayerSet::all(4), Shape::circle(Point::ORIGIN, 200 * UM), 150 * UM));
        // Through: 1.6 mm / 0.15 mm = 10.7, within the 12:1 default.
        b.add_via(a, Point::new(5 * MM, 5 * MM), ps, None, FixedState::Unfixed).unwrap();
        assert!(check(&b).is_clean(), "{:#?}", check(&b).violations);
        b.rules.limits.max_aspect_ratio = 10.0;
        assert_eq!(check(&b).count(ViolationKind::AspectRatio), 1);
        b.rules.limits.max_aspect_ratio = 12.0;
        // A laser microvia through the 1.4 mm core cannot be plated; over 0.1 mm it can.
        let mut m = Padstack::through("m", LayerSet::all(4), Shape::circle(Point::ORIGIN, 100 * UM), 100 * UM);
        m.laser = Some(true);
        let m = b.add_padstack(m);
        b.add_via(a, Point::new(10 * MM, 5 * MM), m, Some((LayerId(0), LayerId(1))), FixedState::Unfixed).unwrap();
        assert!(check(&b).is_clean(), "{:#?}", check(&b).violations);
        b.add_via(a, Point::new(15 * MM, 5 * MM), m, Some((LayerId(1), LayerId(2))), FixedState::Unfixed).unwrap();
        let r = check(&b);
        assert_eq!(r.count(ViolationKind::AspectRatio), 1, "{:#?}", r.violations);
        assert!(r.violations.iter().any(|v| v.message.starts_with("microvia m drills 1.400 mm")));
    }

    #[test]
    fn microvia_stacks_deeper_than_allowed_are_flagged_once() {
        let (mut b, a) = via_board();
        b.rules.limits.max_microvia_aspect_ratio = 0.0;
        let mut m = Padstack::through("m", LayerSet::all(4), Shape::circle(Point::ORIGIN, 100 * UM), 100 * UM);
        m.laser = Some(true);
        let m = b.add_padstack(m);
        let at = Point::new(5 * MM, 5 * MM);
        for l in 0..3 {
            b.add_via(a, at, m, Some((LayerId(l), LayerId(l + 1))), FixedState::Unfixed).unwrap();
        }
        assert!(check(&b).is_clean(), "unlimited by default");
        b.rules.limits.max_stacked_microvias = 2;
        let r = check(&b);
        assert_eq!(r.count(ViolationKind::StackedMicrovias), 1, "{:#?}", r.violations);
        assert_eq!(r.violations[0].actual, 3.0);
        b.rules.limits.max_stacked_microvias = 3;
        assert!(check(&b).is_clean());
    }

    #[test]
    fn via_drills_keep_the_hole_clearance_from_other_copper() {
        use crate::board::NeckRegion;
        let rules = Rules::new(NetClass::new("DEFAULT", LayerRule::new(100 * UM, 150 * UM)));
        let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(20 * MM, 20 * MM)));
        let mut b = Board::new("hc", Stackup::kicad_signal(4), rules, outline);
        b.rules.limits.min_hole_clearance = 250 * UM;
        // A region where the pad clearance drops to 0.09 mm.
        b.neck_regions.push(NeckRegion {
            name: "fanout".into(),
            outline: Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(20 * MM, 20 * MM))),
            width: None,
            clearance: Some(90 * UM),
            layers: None,
        });
        let (gnd, sig) = (b.add_net("GND", None).unwrap(), b.add_net("S", None).unwrap());
        // 0.45 mm pad, 0.2 mm drill: annular 0.125 mm.
        let ps = b.add_padstack(Padstack::through(
            "via",
            LayerSet::all(4),
            Shape::circle(Point::ORIGIN, 225 * UM),
            200 * UM,
        ));
        let at = Point::new(5 * MM, 5 * MM);
        b.add_via(gnd, at, ps, None, FixedState::Unfixed).unwrap();
        // A 0.2 mm track whose edge is 0.09 mm from the pad: pad clearance met, but the
        // drill is 0.215 mm from the track.
        let y = 5 * MM + 225 * UM + 90 * UM + 100 * UM;
        let probe = Shape::track(Point::new(4 * MM, y), Point::new(6 * MM, y), 200 * UM);
        assert!(b.has_conflict(&probe, LayerId(0), Some(sig), ProbeKind::Track), "the router may not place it");
        b.add_track(sig, LayerId(0), Point::new(4 * MM, y), Point::new(6 * MM, y), 200 * UM, FixedState::Unfixed)
            .unwrap();
        let r = check(&b);
        assert_eq!(r.count(ViolationKind::Clearance), 0, "{:#?}", r.violations);
        assert_eq!(r.count(ViolationKind::HoleClearance), 1, "{:#?}", r.violations);
        assert!(!b.hole_clear(at, 200 * UM, LayerSet::all(4), Some(gnd)));
        // Without a hole clearance rule there is nothing to keep.
        b.rules.limits.min_hole_clearance = 0;
        assert!(check(&b).is_clean());
    }

    #[test]
    fn a_neck_region_relaxes_pairs_where_either_item_touches_it() {
        use crate::board::NeckRegion;
        let rules = Rules::new(NetClass::new("DEFAULT", LayerRule::new(200 * UM, 250 * UM)));
        let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(30 * MM, 30 * MM)));
        let mut b = Board::new("neck", Stackup::kicad_signal(4), rules, outline);
        b.neck_regions.push(NeckRegion {
            name: "fanout".into(),
            outline: Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(10 * MM, 10 * MM))),
            width: None,
            clearance: Some(90 * UM),
            layers: None,
        });
        let (a, c) = (b.add_net("A", None).unwrap(), b.add_net("C", None).unwrap());
        let (l, f) = (LayerId(1), FixedState::Unfixed);
        // A wide track reaching into the region, and a track beside it entirely outside:
        // KiCad relaxes the pair (one item intersects the area), whole items.
        b.add_track(a, l, Point::new(8 * MM, 15 * MM), Point::new(8 * MM, 9 * MM), MM, f).unwrap();
        let x = 8 * MM + MM / 2 + 150 * UM + 100 * UM;
        b.add_track(c, l, Point::new(x, 25 * MM), Point::new(x, 14 * MM), 200 * UM, f).unwrap();
        assert_eq!(check(&b).count(ViolationKind::Clearance), 0);
        // Router probes stay stricter (both anchors in the region), so routed copper passes.
        let probe = Shape::track(Point::new(x, 13 * MM), Point::new(x, 12 * MM), 200 * UM);
        assert!(b.has_conflict(&probe, l, Some(c), ProbeKind::Track));
        // Neither item touching it: the class clearance.
        let far = Shape::track(Point::new(20 * MM, 20 * MM), Point::new(20 * MM, 25 * MM), MM);
        let near = Shape::track(Point::new(21 * MM, 20 * MM), Point::new(21 * MM, 25 * MM), 200 * UM);
        assert_eq!(b.drc_clearance(l, Some(a), Some(c), &far, &near), 250 * UM);
    }

    #[test]
    fn neck_regions_relax_only_their_own_rule() {
        use crate::board::NeckRegion;
        let rules = Rules::new(NetClass::new("DEFAULT", LayerRule::new(400 * UM, 150 * UM)));
        let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(30 * MM, 30 * MM)));
        let mut b = Board::new("neck", Stackup::kicad_signal(4), rules, outline);
        let square = |x: Coord| Polygon::from_rect(&Rect::new(Point::new(x, 0), Point::new(x + 10 * MM, 10 * MM)));
        let outer = LayerSet::single(LayerId(0)).union(LayerSet::single(LayerId(3)));
        // Width only, outer layers (a sense-track rule); clearance only (a fanout rule).
        b.neck_regions.push(NeckRegion {
            name: "w".into(),
            outline: square(0),
            width: Some(200 * UM),
            clearance: None,
            layers: Some(outer),
        });
        b.neck_regions.push(NeckRegion {
            name: "c".into(),
            outline: square(15 * MM),
            width: None,
            clearance: Some(90 * UM),
            layers: None,
        });
        let (w, c) = (Point::new(5 * MM, 5 * MM), Point::new(20 * MM, 5 * MM));
        assert_eq!(b.neck_width(LayerId(0), w, w), Some(200 * UM));
        assert_eq!(b.neck_width(LayerId(1), w, w), None, "layer-scoped");
        assert_eq!(b.neck_clearance(LayerId(0), w, w), None, "a width rule relaxes no clearance");
        assert_eq!(b.neck_width(LayerId(0), c, c), None, "a clearance rule narrows nothing");
        assert_eq!(b.neck_clearance(LayerId(1), c, c), Some(90 * UM));
        // A declared minimum width wins over the neck-down.
        let net = b.add_net("P", None).unwrap();
        assert_eq!(b.neck_width_for(net, LayerId(0), w, w), Some(200 * UM));
        let class = b.net(net).class;
        b.rules.class_mut(class).min_trace_width = Some(400 * UM);
        assert_eq!(b.neck_width_for(net, LayerId(0), w, w), Some(400 * UM));
    }

    #[test]
    fn hole_to_hole_counts_own_net_vias_but_not_stacked_microvias() {
        let rules = Rules::new(NetClass::new("DEFAULT", LayerRule::new(100 * UM, 100 * UM)));
        let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(20 * MM, 20 * MM)));
        let mut b = Board::new("holes", Stackup::kicad_signal(4), rules, outline);
        b.rules.limits.min_hole_to_hole = 250 * UM;
        let gnd = b.add_net("GND", None).unwrap();
        let ps = b.add_padstack(Padstack::through(
            "Via[0-3]_600:300_um",
            LayerSet::all(4),
            Shape::circle(Point::ORIGIN, 300 * UM),
            300 * UM,
        ));
        let at = Point::new(5 * MM, 5 * MM);
        b.add_via(gnd, at, ps, None, FixedState::Unfixed).unwrap();
        assert!(check(&b).is_clean());
        // A second GND via on the same spot: same net, so no clearance issue, but a
        // co-located hole.
        b.add_via(gnd, at, ps, None, FixedState::Unfixed).unwrap();
        assert_eq!(check(&b).count(ViolationKind::HoleToHole), 1);
        // Walls 0.2 mm apart (< 0.25 mm), one more.
        b.add_via(gnd, Point::new(5 * MM + 500 * UM, 5 * MM), ps, None, FixedState::Unfixed).unwrap();
        assert_eq!(check(&b).count(ViolationKind::HoleToHole), 3, "{:#?}", check(&b).violations);
        assert!(!b.hole_conflicts(Point::new(5 * MM + 300 * UM, 5 * MM), 300 * UM, LayerSet::all(4), None).is_empty());
        // Stacked microvias L1-L2 over L2-L3 drill different dielectrics: fine.
        let micro = b.add_padstack(Padstack::through(
            "Via[0-1]_250:100_um",
            LayerSet::all(4),
            Shape::circle(Point::ORIGIN, 125 * UM),
            100 * UM,
        ));
        let m = Point::new(12 * MM, 12 * MM);
        b.add_via(gnd, m, micro, Some((LayerId(0), LayerId(1))), FixedState::Unfixed).unwrap();
        b.add_via(gnd, m, micro, Some((LayerId(1), LayerId(2))), FixedState::Unfixed).unwrap();
        assert_eq!(check(&b).count(ViolationKind::HoleToHole), 3);
    }

    #[test]
    fn a_rise_time_limits_microstrip_runs_to_the_near_end_saturation_length() {
        let rules = Rules::new(NetClass::new("DEFAULT", LayerRule::new(100 * UM, 100 * UM)));
        let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(40 * MM, 20 * MM)));
        let mut b = Board::new("xt", Stackup::kicad_signal(4), rules, outline);
        let (a, c) = (b.add_net("A", None).unwrap(), b.add_net("C", None).unwrap());
        let run = |b: &mut Board, l: LayerId, y: Coord, gap: Coord| {
            b.add_track(a, l, Point::new(5 * MM, y), Point::new(35 * MM, y), 100 * UM, FixedState::Unfixed).unwrap();
            b.add_track(
                c,
                l,
                Point::new(5 * MM, y + gap + 100 * UM),
                Point::new(35 * MM, y + gap + 100 * UM),
                100 * UM,
                FixedState::Unfixed,
            )
            .unwrap();
        };
        // 30 mm side by side at one width, on F.Cu and on In1.Cu.
        run(&mut b, LayerId(0), 5 * MM, 100 * UM);
        run(&mut b, LayerId(1), 10 * MM, 100 * UM);
        let count = |b: &Board| parallel_runs(b).len();
        // No rise time, no sidecar rule: nothing.
        assert_eq!(count(&b), 0);
        let d = b.rules.default_class();
        b.rules.class_mut(d).rise_time_ps = Some(100.0);
        let (len, gap) = parallel_rule(&b, a, LayerId(0)).unwrap();
        let v = b.stackup().layer(LayerId(0)).ps_per_mm();
        assert!((len as f64 / 1e6 - 100.0 / v / 2.0).abs() < 1e-3, "{len}");
        assert_eq!(gap, 200 * UM);
        assert!(parallel_rule(&b, a, LayerId(1)).is_none(), "stripline: no derived limit");
        // The microstrip pair runs 30 mm, past t_r·v/2 (under 10 mm): one warning.
        let w = parallel_runs(&b);
        assert_eq!(w.len(), 1, "{w:#?}");
        assert_eq!(w[0].layer, Some(LayerId(0)));
        // A slow 2 ns edge saturates past the 30 mm run: nothing.
        b.rules.class_mut(d).rise_time_ps = Some(2_000.0);
        assert_eq!(count(&b), 0);
    }

    #[test]
    fn vias_in_soldered_pads_must_be_filled_and_capped() {
        use crate::board::{PadMask, ViaFinish};
        let mut b = board();
        let gnd = b.add_net("GND", None).unwrap();
        let smd =
            b.add_padstack(Padstack::smd("EP", LayerId(0), Shape::rect(Rect::from_center(Point::ORIGIN, MM, MM))));
        let fp = b.add_footprint(Footprint {
            name: "EP".into(),
            pins: vec![FootprintPin { name: "1".into(), padstack: smd, offset: Point::ORIGIN, rotation_mdeg: 0 }],
            courtyard: None,
        });
        let at = Point::new(10 * MM, 10 * MM);
        b.place_component("U1", fp, Placement::front(at, 0)).unwrap();
        let pad = b.pad_by_pin("U1", "1").unwrap();
        b.connect_pad(pad, gnd).unwrap();
        let pasted = PadMask { top: true, bottom: false, margin: None, paste_top: true, paste_bottom: false };
        b.set_pad_mask(pad, Some(pasted));
        let all = b.stackup().all();
        let ps = b.add_padstack(Padstack::through("V", all, Shape::circle(Point::ORIGIN, 150 * UM), 150 * UM));
        let v = b.add_via(gnd, at + Point::new(300 * UM, 0), ps, None, FixedState::Unfixed).unwrap();
        assert_eq!(open_vias_in_pads(&b).len(), 1);
        // Filled and capped (the via's own finish, or the board's): fine.
        b.set_via_finish(v, ViaFinish { filled: Some(true), capped: Some(true), ..ViaFinish::default() });
        assert!(open_vias_in_pads(&b).is_empty());
        b.set_via_finish(v, ViaFinish::default());
        b.rules.limits.vias_filled = true;
        b.rules.limits.vias_capped = true;
        assert!(open_vias_in_pads(&b).is_empty());
        b.rules.limits.vias_capped = false;
        assert_eq!(open_vias_in_pads(&b).len(), 1, "filled but not capped");
        // A pad with no paste (a sensing electrode, a covered ring) loses no solder.
        b.set_pad_mask(pad, Some(PadMask { paste_top: false, ..pasted }));
        assert!(open_vias_in_pads(&b).is_empty());
    }

    #[test]
    fn bare_vias_need_a_mask_web_to_soldered_pads() {
        use crate::board::{PadMask, ViaFinish};
        let mut b = board();
        let gnd = b.add_net("GND", None).unwrap();
        let smd = b.add_padstack(Padstack::smd("P", LayerId(0), Shape::rect(Rect::from_center(Point::ORIGIN, MM, MM))));
        let fp = b.add_footprint(Footprint {
            name: "P".into(),
            pins: vec![FootprintPin { name: "1".into(), padstack: smd, offset: Point::ORIGIN, rotation_mdeg: 0 }],
            courtyard: None,
        });
        let at = Point::new(10 * MM, 10 * MM);
        b.place_component("U1", fp, Placement::front(at, 0)).unwrap();
        let pad = b.pad_by_pin("U1", "1").unwrap();
        b.connect_pad(pad, gnd).unwrap();
        let pasted = PadMask { top: true, bottom: false, margin: None, paste_top: true, paste_bottom: false };
        b.set_pad_mask(pad, Some(pasted));
        let all = b.stackup().all();
        let ps = b.add_padstack(Padstack::through("V", all, Shape::circle(Point::ORIGIN, 200 * UM), 200 * UM));
        // A dog-bone via 50 µm from its own pad's edge.
        let v = b.add_via(gnd, at + Point::new(1250 * UM, 0), ps, None, FixedState::Unfixed).unwrap();
        let mask = |b: &Board| solder_mask(b).iter().filter(|w| matches!(w.a, ItemRef::Via(_))).count();
        assert_eq!(mask(&b), 0, "tented by default");
        b.rules.limits.vias_open_top = true;
        assert_eq!(mask(&b), 1);
        // Tented on its own, or sealed (filled and capped), or the pad not soldered: fine.
        b.set_via_finish(v, ViaFinish { tented_top: Some(true), ..ViaFinish::default() });
        assert_eq!(mask(&b), 0);
        b.set_via_finish(v, ViaFinish { filled: Some(true), capped: Some(true), ..ViaFinish::default() });
        assert_eq!(mask(&b), 0);
        b.set_via_finish(v, ViaFinish::default());
        b.set_pad_mask(pad, Some(PadMask { paste_top: false, ..pasted }));
        assert_eq!(mask(&b), 0);
        // Another net's via always needs the web.
        let sig = b.add_net("SIG", None).unwrap();
        b.add_via(sig, at - Point::new(1250 * UM, 0), ps, None, FixedState::Unfixed).unwrap();
        assert_eq!(mask(&b), 1);
    }

    #[test]
    fn decoupling_capacitors_do_not_share_plane_vias() {
        use crate::board::Zone;
        let mut b = Board::new(
            "decap",
            Stackup::kicad_signal(4),
            Rules::new(NetClass::new("DEFAULT", LayerRule::new(200 * UM, 100 * UM))),
            Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(20 * MM, 20 * MM))),
        );
        let gnd = b.add_net("GND", None).unwrap();
        b.add_zone(Zone {
            name: None,
            net: gnd,
            layer: LayerId(1),
            outline: Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(20 * MM, 20 * MM))),
            priority: 0,
            holes: Vec::new(),
            thermal: None,
            hatched: false,
            clearance: None,
            min_thickness: None,
            remove_islands: None,
        })
        .unwrap();
        let smd = b.add_padstack(Padstack::smd(
            "P",
            LayerId(0),
            Shape::rect(Rect::from_center(Point::ORIGIN, 250 * UM, 250 * UM)),
        ));
        let fp = b.add_footprint(Footprint {
            name: "C_0402".into(),
            pins: vec![
                FootprintPin { name: "1".into(), padstack: smd, offset: Point::new(-500 * UM, 0), rotation_mdeg: 0 },
                FootprintPin { name: "2".into(), padstack: smd, offset: Point::new(500 * UM, 0), rotation_mdeg: 0 },
            ],
            courtyard: None,
        });
        let all = b.stackup().all();
        let ps = b.add_padstack(Padstack::through("V", all, Shape::circle(Point::ORIGIN, 200 * UM), 200 * UM));
        // C1 and C2 side by side; their GND pads both run to one via between them.
        for (r, x) in [("C1", 5 * MM), ("C2", 7 * MM)] {
            b.place_component(r, fp, Placement::front(Point::new(x, 10 * MM), 0)).unwrap();
        }
        let (c1, c2) = (b.pad_by_pin("C1", "2").unwrap(), b.pad_by_pin("C2", "1").unwrap());
        b.connect_pad(c1, gnd).unwrap();
        b.connect_pad(c2, gnd).unwrap();
        let mid = Point::new(6 * MM, 11 * MM);
        b.add_via(gnd, mid, ps, None, FixedState::Unfixed).unwrap();
        let t = |b: &mut Board, from: Point| {
            b.add_track(gnd, LayerId(0), from, mid, 200 * UM, FixedState::Unfixed).unwrap()
        };
        t(&mut b, Point::new(5_500 * UM, 10 * MM));
        assert!(shared_decoupling_vias(&b).is_empty(), "one capacitor per via");
        let second = t(&mut b, Point::new(6_500 * UM, 10 * MM));
        let w = shared_decoupling_vias(&b);
        assert_eq!(w.len(), 1, "{w:#?}");
        assert!(w[0].message.contains("C1-2") && w[0].message.contains("C2-1"), "{}", w[0].message);
        // Each on its own via: fine again.
        b.remove_track(second);
        b.add_via(gnd, Point::new(7 * MM, 11 * MM), ps, None, FixedState::Unfixed).unwrap();
        b.add_track(
            gnd,
            LayerId(0),
            Point::new(6_500 * UM, 10 * MM),
            Point::new(7 * MM, 11 * MM),
            200 * UM,
            FixedState::Unfixed,
        )
        .unwrap();
        assert!(shared_decoupling_vias(&b).is_empty());
    }

    #[test]
    fn plane_antipads_are_drill_plus_0_4_mm() {
        let mut st = Stackup::kicad_signal(4);
        st.layer_mut(LayerId(1)).kind = crate::layer::LayerKind::Plane;
        st.layer_mut(LayerId(1)).plane_net = Some("GND".into());
        let mut b = Board::new(
            "ap",
            st,
            Rules::new(NetClass::new("DEFAULT", LayerRule::new(100 * UM, 100 * UM))),
            Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(20 * MM, 20 * MM))),
        );
        b.add_net("GND", None).unwrap();
        let sig = b.add_net("SIG", None).unwrap();
        let all = b.stackup().all();
        // 0.4 mm pad, 0.2 mm drill, 0.1 mm clearance: a 0.6 mm hole, exactly enough.
        let ps = b.add_padstack(Padstack::through("V", all, Shape::circle(Point::ORIGIN, 200 * UM), 200 * UM));
        let v = b.add_via(sig, Point::new(10 * MM, 10 * MM), ps, None, FixedState::Unfixed).unwrap();
        assert!(antipad_sizes(&b).is_empty());
        // Its pad on the plane removed (non-functional): the hole is drill + 0.2 mm.
        b.remove_via_pad(v, LayerId(1));
        let w = antipad_sizes(&b);
        assert_eq!(w.len(), 1, "{w:#?}");
        assert!((w[0].actual - 100_000.0).abs() < 1.0, "{}", w[0].actual);
        assert!(w[0].message.contains("0.400 mm for a 0.200 mm drill"), "{}", w[0].message);
    }

    #[test]
    fn long_pairs_along_the_weave_are_reported() {
        let mut b = board();
        let (p, n) = (b.add_net("USB_P", None).unwrap(), b.add_net("USB_N", None).unwrap());
        b.add_diff_pair("USB", p, n, None).unwrap();
        let w = 100 * UM;
        let t = |b: &mut Board, net, a: Point, c: Point| {
            b.add_track(net, LayerId(0), a, c, w, FixedState::Unfixed).unwrap()
        };
        // P: 6 mm + 6 mm collinear (one 12 mm run), then a 45° step; N alongside, 12 mm.
        t(&mut b, p, Point::new(2 * MM, 5 * MM), Point::new(8 * MM, 5 * MM));
        t(&mut b, p, Point::new(8 * MM, 5 * MM), Point::new(14 * MM, 5 * MM));
        t(&mut b, p, Point::new(14 * MM, 5 * MM), Point::new(17 * MM, 8 * MM));
        t(&mut b, n, Point::new(2 * MM, 5_200 * UM), Point::new(14 * MM, 5_200 * UM));
        assert_eq!(longest_weave_run(&b, p).unwrap().0, 12 * MM);
        assert!(weave_runs(&b).is_empty(), "no limit set");
        let d = b.rules.default_class();
        b.rules.class_mut(d).max_weave_run = Some(10 * MM);
        let r = weave_runs(&b);
        assert_eq!(r.len(), 1, "{r:#?}");
        assert!(r[0].message.contains("pair USB runs 12.0 mm"), "{}", r[0].message);
        b.rules.class_mut(d).max_weave_run = Some(15 * MM);
        assert!(weave_runs(&b).is_empty());
        b.rules.class_mut(d).max_weave_run = Some(10 * MM);
        b.rules.limits.weave_rotated = true;
        assert!(weave_runs(&b).is_empty(), "the panel is rotated");
    }

    #[test]
    fn flex_bends_take_no_holes_square_crossings_and_hatched_pours() {
        use crate::board::{BendArea, Zone};
        let mut b = board();
        let net = b.add_net("SIG", None).unwrap();
        // A band across the board at y 8–12 mm, folding along x.
        let band = Polygon::from_rect(&Rect::new(Point::new(0, 8 * MM), Point::new(20 * MM, 12 * MM)));
        b.bend_areas.push(BendArea { name: "hinge".into(), outline: band, axis_mdeg: 0 });
        let w = 100 * UM;
        // Straight across: fine. Slanted at 45°: reported.
        b.add_track(net, LayerId(0), Point::new(5 * MM, 2 * MM), Point::new(5 * MM, 18 * MM), w, FixedState::Unfixed)
            .unwrap();
        assert!(flex_bends(&b).is_empty(), "{:#?}", flex_bends(&b));
        b.add_track(net, LayerId(0), Point::new(10 * MM, 7 * MM), Point::new(16 * MM, 13 * MM), w, FixedState::Unfixed)
            .unwrap();
        let all = b.stackup().all();
        let ps = b.add_padstack(Padstack::through("V", all, Shape::circle(Point::ORIGIN, 200 * UM), 200 * UM));
        // A via 0.3 mm outside the band is still too close; one 2 mm away is not.
        b.add_via(net, Point::new(2 * MM, 7_700 * UM), ps, None, FixedState::Unfixed).unwrap();
        b.add_via(net, Point::new(2 * MM, 6 * MM), ps, None, FixedState::Unfixed).unwrap();
        let gnd = b.add_net("GND", None).unwrap();
        let pour = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(20 * MM, 20 * MM)));
        b.add_zone(Zone {
            name: None,
            net: gnd,
            layer: LayerId(1),
            outline: pour,
            priority: 0,
            holes: Vec::new(),
            thermal: None,
            hatched: false,
            clearance: None,
            min_thickness: None,
            remove_islands: None,
        })
        .unwrap();
        let w = flex_bends(&b);
        let msgs: Vec<&str> = w.iter().map(|v| v.message.as_str()).collect();
        assert_eq!(w.len(), 3, "{msgs:#?}");
        assert!(msgs[0].contains("1 plated hole(s)"), "{}", msgs[0]);
        assert!(msgs[1].contains("1 track(s)"), "{}", msgs[1]);
        assert!(msgs[2].contains("solid pour"), "{}", msgs[2]);
    }

    #[test]
    fn mixed_signal_nets_stay_in_their_section() {
        use crate::board::Partition;
        let mut b = board();
        let analog = b.rules.add_class(NetClass::new("ANALOG", LayerRule::new(100 * UM, 100 * UM)));
        let ain = b.add_net("AIN", Some(analog)).unwrap();
        let clk = b.add_net("CLK", None).unwrap();
        let gnd = b.add_net("GND", None).unwrap();
        // The left half is the analog section.
        let left = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(10 * MM, 20 * MM)));
        b.partitions.push(Partition { name: "ANALOG".into(), outline: left, classes: vec![analog] });
        let t = |b: &mut Board, net, a: Point, c: Point| {
            b.add_track(net, LayerId(0), a, c, 100 * UM, FixedState::Unfixed).unwrap();
        };
        t(&mut b, ain, Point::new(2 * MM, 5 * MM), Point::new(8 * MM, 5 * MM));
        t(&mut b, clk, Point::new(12 * MM, 5 * MM), Point::new(18 * MM, 5 * MM));
        // Ground goes anywhere.
        t(&mut b, gnd, Point::new(2 * MM, 15 * MM), Point::new(18 * MM, 15 * MM));
        assert!(partitions(&b).is_empty(), "{:#?}", partitions(&b));
        // The analog input wanders into the digital half; the clock into the analog one.
        t(&mut b, ain, Point::new(8 * MM, 5 * MM), Point::new(14 * MM, 7 * MM));
        t(&mut b, clk, Point::new(12 * MM, 9 * MM), Point::new(6 * MM, 9 * MM));
        let w = partitions(&b);
        let msgs: Vec<&str> = w.iter().map(|v| v.message.as_str()).collect();
        assert_eq!(w.len(), 2, "{msgs:#?}");
        assert!(msgs.iter().any(|m| m.starts_with("partition: AIN (ANALOG) runs 6.3 mm outside ANALOG")), "{msgs:#?}");
        assert!(msgs.iter().any(|m| m.starts_with("partition: CLK (DEFAULT) runs 6.0 mm inside ANALOG")), "{msgs:#?}");
    }

    #[test]
    fn loss_budget_gives_a_length_ceiling() {
        let mut b = board();
        let net = b.add_net("S", None).unwrap();
        assert_eq!(loss_length_ceiling(&b, net), None);
        let d = b.rules.default_class();
        let c = b.rules.class_mut(d);
        c.loss_budget_db = Some(2.0);
        c.loss_frequency_ghz = Some(5.0);
        c.loss_fixed_db = Some(1.0);
        let st = b.stackup();
        let per_mm = st
            .routable()
            .iter()
            .map(|l| crate::loss::db_per_mm(st, l, 100 * UM, crate::loss::DEFAULT_Z0, 5.0))
            .fold(f64::INFINITY, f64::min);
        let max = loss_length_ceiling(&b, net).unwrap() as f64 / 1e6;
        assert!((max * per_mm - 1.0).abs() < 1e-3, "{max} mm at {per_mm} dB/mm");
    }

    #[test]
    fn skew_is_matched_on_each_layer() {
        let mut b = board();
        let (p, n) = (b.add_net("D_P", None).unwrap(), b.add_net("D_N", None).unwrap());
        b.add_diff_pair("D", p, n, None).unwrap();
        let (top, bot) = (b.stackup().all().iter().next().unwrap(), b.stackup().all().iter().last().unwrap());
        let seg = |y, len| (Point::new(2 * MM, y), Point::new(2 * MM + len, y));
        b.add_track(p, top, seg(5 * MM, 10 * MM).0, seg(5 * MM, 10 * MM).1, 100 * UM, FixedState::Unfixed).unwrap();
        b.add_track(n, top, seg(6 * MM, 10 * MM).0, seg(6 * MM, 10 * MM).1, 100 * UM, FixedState::Unfixed).unwrap();
        assert!(layer_skews(&b).is_empty());
        // 2 mm longer on top, made up on the bottom: equal in total, unbalanced per layer.
        b.add_track(p, top, seg(8 * MM, 2 * MM).0, seg(8 * MM, 2 * MM).1, 100 * UM, FixedState::Unfixed).unwrap();
        b.add_track(n, bot, seg(10 * MM, 2 * MM).0, seg(10 * MM, 2 * MM).1, 100 * UM, FixedState::Unfixed).unwrap();
        let w = layer_skews(&b);
        assert_eq!(w.len(), 1);
        assert!(w[0].message.starts_with("layer skew: D legs differ by"), "{}", w[0].message);
    }

    #[test]
    fn pair_legs_take_the_same_number_of_vias() {
        let mut b = board();
        let (p, n) = (b.add_net("D_P", None).unwrap(), b.add_net("D_N", None).unwrap());
        b.add_diff_pair("D", p, n, None).unwrap();
        let all = b.stackup().all();
        let ps = b.add_padstack(Padstack::through("V", all, Shape::circle(Point::ORIGIN, 200 * UM), 200 * UM));
        b.add_via(p, Point::new(5 * MM, 5 * MM), ps, None, FixedState::Unfixed).unwrap();
        b.add_via(n, Point::new(5 * MM, 6 * MM), ps, None, FixedState::Unfixed).unwrap();
        assert!(pair_via_counts(&b).is_empty());
        b.add_via(p, Point::new(10 * MM, 5 * MM), ps, None, FixedState::Unfixed).unwrap();
        let w = pair_via_counts(&b);
        assert_eq!(w.len(), 1);
        assert_eq!(w[0].message, "pair via count: D has 2 via(s) on D_P and 1 on D_N");
        // A multi-drop pair (three pads on a leg) is routed single-ended: not compared.
        let smd = b.add_padstack(Padstack::smd("P", LayerId(0), Shape::circle(Point::ORIGIN, 300 * UM)));
        let fp = b.add_footprint(Footprint {
            name: "TP".into(),
            pins: vec![FootprintPin { name: "1".into(), padstack: smd, offset: Point::ORIGIN, rotation_mdeg: 0 }],
            courtyard: None,
        });
        for k in 0..3 {
            let name = format!("TP{k}");
            b.place_component(&name, fp, Placement::front(Point::new((12 + 2 * k) * MM, 12 * MM), 0)).unwrap();
            let pad = b.pad_by_pin(&name, "1").unwrap();
            b.connect_pad(pad, p).unwrap();
        }
        assert!(pair_via_counts(&b).is_empty());
    }

    #[test]
    fn fab_edge_clearance_warns_and_binds_only_when_required() {
        let mut rules = Rules::new(NetClass::new("DEFAULT", LayerRule::new(100 * UM, 100 * UM)));
        rules.edge_clearance = 250 * UM;
        let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(20 * MM, 20 * MM)));
        let mut b = Board::new("edge", Stackup::kicad_signal(4), rules, outline);
        let a = b.add_net("A", None).unwrap();
        // Edges 300 µm from the outline: inside the design's 250 µm, short of 15 mil on
        // In1, past 10 mil on F.Cu.
        let x = 350 * UM;
        b.add_track(a, LayerId(1), Point::new(x, 2 * MM), Point::new(x, 8 * MM), 100 * UM, FixedState::Unfixed)
            .unwrap();
        b.add_track(a, LayerId(0), Point::new(x, 2 * MM), Point::new(x, 8 * MM), 100 * UM, FixedState::Unfixed)
            .unwrap();
        let r = check(&b);
        assert!(r.is_clean());
        let w: Vec<_> = r.warnings.iter().filter(|w| w.kind == ViolationKind::FabEdgeClearance).collect();
        assert_eq!(w.len(), 1);
        assert_eq!(w[0].layer, Some(LayerId(1)));
        // A fab requirement binds: a violation, no warning.
        b.rules.limits.min_inner_edge_clearance = crate::rules::FAB_INNER_EDGE_CLEARANCE;
        assert_eq!(b.edge_clearance(LayerId(1)), crate::rules::FAB_INNER_EDGE_CLEARANCE);
        assert_eq!(b.edge_clearance(LayerId(0)), 250 * UM);
        let r = check(&b);
        assert_eq!(r.count(ViolationKind::EdgeClearance), 1);
        assert_eq!(r.warnings.iter().filter(|w| w.kind == ViolationKind::FabEdgeClearance).count(), 0);
    }

    #[test]
    fn copper_weight_sets_track_and_space() {
        // 1 oz inner: 4 mil wide, 4.25 mil apart. 1 oz finished outer starts at ½ oz.
        assert_eq!(copper_weight_limits(35 * UM, false), Some((101_600, 107_950)));
        assert_eq!(copper_weight_limits(35 * UM, true), Some((101_600, 88_900)));
        assert_eq!(copper_weight_limits(70 * UM, false), Some((152_400, 158_750)));
        assert_eq!(copper_weight_limits(12 * UM, false), None);
        let rules = Rules::new(NetClass::new("DEFAULT", LayerRule::new(90 * UM, 90 * UM)));
        let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(20 * MM, 20 * MM)));
        let mut st = Stackup::kicad_signal(4);
        st.layer_mut(LayerId(1)).copper_thickness = Some(35 * UM);
        let mut b = Board::new("cw", st, rules, outline);
        let (a, c) = (b.add_net("A", None).unwrap(), b.add_net("C", None).unwrap());
        let l = LayerId(1);
        // 90 µm wide (under 4 mil) and 90 µm apart (under 4.25 mil): one width warning
        // per track and one space warning for the pair.
        b.add_track(a, l, Point::new(2 * MM, 5 * MM), Point::new(8 * MM, 5 * MM), 90 * UM, FixedState::Unfixed)
            .unwrap();
        b.add_track(
            c,
            l,
            Point::new(2 * MM, 5 * MM + 180 * UM),
            Point::new(8 * MM, 5 * MM + 180 * UM),
            90 * UM,
            FixedState::Unfixed,
        )
        .unwrap();
        assert!(check(&b).is_clean());
        let w = copper_weights(&b);
        assert_eq!(w.iter().filter(|v| v.b.is_none()).count(), 2);
        assert_eq!(w.iter().filter(|v| v.b.is_some()).count(), 1);
        // The same copper on F.Cu, whose thickness is not given, is not checked.
        b.add_track(
            a,
            LayerId(0),
            Point::new(2 * MM, 9 * MM),
            Point::new(8 * MM, 9 * MM),
            90 * UM,
            FixedState::Unfixed,
        )
        .unwrap();
        assert_eq!(copper_weights(&b).len(), 3);
    }

    #[test]
    fn lamination_cycles_follow_hole_depths() {
        let rules = Rules::new(NetClass::new("DEFAULT", LayerRule::new(100 * UM, 100 * UM)));
        let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(40 * MM, 40 * MM)));
        let mut b = Board::new("lam", Stackup::kicad_signal(10), rules, outline);
        let gnd = b.add_net("GND", None).unwrap();
        let ps = b.add_padstack(Padstack::through(
            "Via_400:200_um",
            LayerSet::all(10),
            Shape::circle(Point::ORIGIN, 200 * UM),
            200 * UM,
        ));
        let count =
            |b: &Board| check(b).warnings.iter().filter(|w| w.kind == ViolationKind::SequentialLaminations).count();
        let mut x = 2 * MM;
        let mut via = |b: &mut Board, span: Option<(u8, u8)>| {
            x += 2 * MM;
            b.add_via(gnd, Point::new(x, 5 * MM), ps, span.map(|(a, c)| (LayerId(a), LayerId(c))), FixedState::Unfixed)
                .unwrap();
        };
        via(&mut b, None);
        assert_eq!(lamination_cycles(&b).0, 1);
        // 1-N-1: microvias L1-L2 and L9-L10 at depth 0, a buried core via L2-L9 at 1.
        via(&mut b, Some((0, 1)));
        via(&mut b, Some((8, 9)));
        via(&mut b, Some((1, 8)));
        assert_eq!(lamination_cycles(&b).0, 2);
        // 2-N-2: the L2-L3 microvia is drilled in the depth-1 composite; the core at 2.
        via(&mut b, Some((1, 2)));
        via(&mut b, Some((2, 7)));
        assert_eq!(lamination_cycles(&b).0, 3);
        assert_eq!(count(&b), 0);
        // 4-N-4: four presses after the first, one over the default three.
        via(&mut b, Some((3, 6)));
        via(&mut b, Some((4, 5)));
        assert_eq!(lamination_cycles(&b).0, 5);
        assert_eq!(count(&b), 1);
        b.rules.limits.max_sequential_laminations = 4;
        assert_eq!(count(&b), 0);
    }

    #[test]
    fn drill_to_copper_by_cores_and_laminations() {
        assert_eq!(core_count(2), 1);
        assert_eq!(core_count(4), 1);
        assert_eq!(core_count(6), 2);
        assert_eq!(core_count(10), 4);
        assert_eq!(drill_to_copper(1, false), 127_000);
        assert_eq!(drill_to_copper(3, false), 139_700);
        assert_eq!(drill_to_copper(4, false), 177_800);
        assert_eq!(drill_to_copper(4, true), 203_200);
        let rules = Rules::new(NetClass::new("DEFAULT", LayerRule::new(100 * UM, 100 * UM)));
        let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(20 * MM, 20 * MM)));
        let mut b = Board::new("d2c", Stackup::kicad_signal(4), rules, outline);
        let (gnd, sig) = (b.add_net("GND", None).unwrap(), b.add_net("SIG", None).unwrap());
        // A 0.3 mm hole with a 50 µm ring: another net's track at the 100 µm clearance
        // on In1 sits 150 µm from the wall, past the 127 µm a 4-layer (1 core) board needs.
        let ps = b.add_padstack(Padstack::through(
            "Via[0-3]_400:300_um",
            LayerSet::all(4),
            Shape::circle(Point::ORIGIN, 200 * UM),
            300 * UM,
        ));
        let at = Point::new(5 * MM, 5 * MM);
        b.add_via(gnd, at, ps, None, FixedState::Unfixed).unwrap();
        let y = 5 * MM + 350 * UM;
        b.add_track(sig, LayerId(1), Point::new(3 * MM, y), Point::new(7 * MM, y), 100 * UM, FixedState::Unfixed)
            .unwrap();
        let count = |b: &Board| check(b).warnings.iter().filter(|w| w.kind == ViolationKind::DrillToCopper).count();
        assert!(check(&b).is_clean());
        assert_eq!(count(&b), 0);
        // The same track on F.Cu is not checked (outer layers are drilled after imaging).
        b.add_track(sig, LayerId(0), Point::new(3 * MM, y), Point::new(7 * MM, y), 100 * UM, FixedState::Unfixed)
            .unwrap();
        // A fab that holds only 8 mil flags the inner one.
        b.rules.limits.min_drill_to_copper = 203_200;
        assert_eq!(count(&b), 1);
        let w = check(&b).warnings.into_iter().find(|w| w.kind == ViolationKind::DrillToCopper).unwrap();
        assert_eq!(w.layer, Some(LayerId(1)));
        assert!((w.actual - 150_000.0).abs() < 1_000.0, "{}", w.actual);
    }

    #[test]
    fn edge_keepout_width_and_via_checks() {
        let mut b = board();
        let a = b.add_net("A", None).unwrap();
        let l = LayerId(0);
        // 100 µm from the left edge (needs 200 µm): edge violation.
        b.add_track(a, l, Point::new(150 * UM, 2 * MM), Point::new(150 * UM, 6 * MM), 100 * UM, FixedState::Unfixed)
            .unwrap();
        // Entirely outside.
        b.add_track(a, l, Point::new(-5 * MM, 2 * MM), Point::new(-3 * MM, 2 * MM), 100 * UM, FixedState::Unfixed)
            .unwrap();
        // Too narrow.
        b.add_track(a, l, Point::new(5 * MM, 15 * MM), Point::new(8 * MM, 15 * MM), 80 * UM, FixedState::Unfixed)
            .unwrap();
        b.add_keepout(Keepout {
            name: Some("MH1".into()),
            shape: Shape::circle(Point::new(15 * MM, 15 * MM), MM),
            layers: LayerSet::all(2),
            kind: crate::board::KeepoutKind::All,
            holes: Vec::new(),
            net: None,
        })
        .unwrap();
        b.add_track(
            a,
            LayerId(1),
            Point::new(12 * MM, 15 * MM),
            Point::new(18 * MM, 15 * MM),
            100 * UM,
            FixedState::Unfixed,
        )
        .unwrap();
        let tiny_via = b.add_padstack(Padstack::through(
            "tiny",
            LayerSet::all(2),
            Shape::circle(Point::ORIGIN, 100 * UM),
            100 * UM,
        ));
        b.add_via(a, Point::new(5 * MM, 10 * MM), tiny_via, None, FixedState::Unfixed).unwrap();
        let r = check(&b);
        assert_eq!(r.count(ViolationKind::EdgeClearance), 2, "{:#?}", r.violations);
        assert_eq!(r.count(ViolationKind::TrackWidth), 1);
        assert_eq!(r.count(ViolationKind::Keepout), 1);
        assert_eq!(r.count(ViolationKind::ViaSize), 1);
        assert!(r.violations.iter().any(|v| v.message.contains("outside the board")));
    }

    #[test]
    fn exposed_pads_need_thermal_vias_for_their_power() {
        let mut b = board();
        let slug =
            b.add_padstack(Padstack::smd("slug", LayerId(0), Shape::rect(Rect::from_center(Point::ORIGIN, MM, MM))));
        let lead = b.add_padstack(Padstack::smd(
            "lead",
            LayerId(0),
            Shape::rect(Rect::from_center(Point::ORIGIN, 125 * UM, 300 * UM)),
        ));
        let mut pins =
            vec![FootprintPin { name: "EP".into(), padstack: slug, offset: Point::ORIGIN, rotation_mdeg: 0 }];
        for (k, x) in [-1, 0, 1].into_iter().enumerate() {
            for (side, y) in [("N", 1_700 * UM), ("S", -1_700 * UM)] {
                pins.push(FootprintPin {
                    name: format!("{side}{k}"),
                    padstack: lead,
                    offset: Point::new(x * 650 * UM, y),
                    rotation_mdeg: 0,
                });
            }
        }
        let fp = b.add_footprint(Footprint { name: "QFN".into(), pins, courtyard: None });
        let at = Point::new(10 * MM, 10 * MM);
        let u = b.place_component("U1", fp, Placement::front(at, 0)).unwrap();
        let gnd = b.add_net("GND", None).unwrap();
        b.connect_pad(b.pad_by_pin("U1", "EP").unwrap(), gnd).unwrap();
        let thermal = |b: &Board| thermal_vias(b);
        let w = thermal(&b);
        assert_eq!(w.len(), 1, "{w:#?}");
        assert!(w[0].message.contains("no via under its exposed pad EP"), "{}", w[0].message);
        // One 0.3 mm via (0.12 W with 25 µm plating) is enough when no power is given, not
        // for 1 W: that takes a 3×3 array.
        let all = b.stackup().all();
        let ps = b.add_padstack(Padstack::through("V", all, Shape::circle(Point::ORIGIN, 250 * UM), 300 * UM));
        b.add_via(gnd, at, ps, None, FixedState::Unfixed).unwrap();
        assert!(thermal(&b).is_empty());
        b.set_component_power(u, Some(1.0));
        let w = thermal(&b);
        assert_eq!(w.len(), 1, "{w:#?}");
        assert!(w[0].message.contains("about 9 needed"), "{}", w[0].message);
        for (x, y) in [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)] {
            b.add_via(gnd, Point::new(at.x + x * 600 * UM, at.y + y * 600 * UM), ps, None, FixedState::Unfixed)
                .unwrap();
        }
        assert!(thermal(&b).is_empty(), "{:#?}", thermal(&b));
        assert!((thermal_via_watts(254_000, 35_000) - 0.15).abs() < 1e-9);
    }

    #[test]
    fn thermal_spokes_must_carry_the_class_current() {
        use crate::board::{PadThermal, ThermalRelief, Zone, ZoneConnection};
        let mut b = board();
        let all = b.stackup().all();
        let pin = b.add_padstack(Padstack::through("TH", all, Shape::circle(Point::ORIGIN, 800 * UM), 1_000 * UM));
        let fp = b.add_footprint(Footprint {
            name: "TERM".into(),
            pins: vec![FootprintPin { name: "1".into(), padstack: pin, offset: Point::ORIGIN, rotation_mdeg: 0 }],
            courtyard: None,
        });
        b.place_component("J1", fp, Placement::front(Point::new(10 * MM, 10 * MM), 0)).unwrap();
        let pwr = b.add_net("VIN", None).unwrap();
        let pad = b.pad_by_pin("J1", "1").unwrap();
        b.connect_pad(pad, pwr).unwrap();
        let relief = ThermalRelief { connection: ZoneConnection::Thermal, spoke_width: 250 * UM, gap: 500 * UM };
        b.add_zone(Zone {
            name: None,
            net: pwr,
            layer: LayerId(0),
            outline: Polygon::from_rect(&Rect::new(Point::new(5 * MM, 5 * MM), Point::new(15 * MM, 15 * MM))),
            priority: 0,
            holes: Vec::new(),
            thermal: Some(relief),
            hatched: false,
            clearance: None,
            min_thickness: None,
            remove_islands: None,
        })
        .unwrap();
        let reliefs = |b: &Board| thermal_reliefs(b);
        // No current: no requirement.
        assert!(reliefs(&b).is_empty());
        let d = b.rules.default_class();
        b.rules.class_mut(d).current_a = Some(5.0);
        let need = b.rules.class(d).current_width(b.stackup(), LayerId(0), &b.rules.limits);
        assert!(need > 4 * 250 * UM, "{need}");
        let w = reliefs(&b);
        assert_eq!(w.len(), 1, "{w:#?}");
        assert!(w[0].message.contains("J1-1 (VIN)"), "{}", w[0].message);
        // The pad's own wider spokes, or a solid connection, carry it.
        b.set_pad_thermal(pad, PadThermal { connection: None, spoke_width: Some(need / 4 + 1_000) });
        assert!(reliefs(&b).is_empty());
        b.set_pad_thermal(pad, PadThermal { connection: Some(ZoneConnection::Solid), spoke_width: None });
        assert!(reliefs(&b).is_empty());
    }

    /// A thermal pad whose spokes other copper blocks on three sides reaches its pour
    /// through one spoke: starved. With the way clear (or a joined track) it is fine.
    #[test]
    fn thermal_spokes_blocked_by_other_copper_starve_a_pad() {
        use crate::board::{ThermalRelief, Zone, ZoneConnection};
        let build = |sides: &[(i64, i64)], joined: bool| {
            let mut b = board();
            let smd = b.add_padstack(Padstack::smd(
                "P",
                LayerId(0),
                Shape::rect(Rect::from_center(Point::ORIGIN, 700 * UM, 700 * UM)),
            ));
            let fp = b.add_footprint(Footprint {
                name: "C".into(),
                pins: vec![FootprintPin { name: "1".into(), padstack: smd, offset: Point::ORIGIN, rotation_mdeg: 0 }],
                courtyard: None,
            });
            let c = Point::new(10 * MM, 10 * MM);
            b.place_component("C1", fp, Placement::front(c, 0)).unwrap();
            let gnd = b.add_net("GND", None).unwrap();
            let sig = b.add_net("S", None).unwrap();
            let pad = b.pad_by_pin("C1", "1").unwrap();
            b.connect_pad(pad, gnd).unwrap();
            let relief = ThermalRelief { connection: ZoneConnection::Thermal, spoke_width: 300 * UM, gap: 300 * UM };
            b.add_zone(Zone {
                name: None,
                net: gnd,
                layer: LayerId(0),
                outline: Polygon::from_rect(&Rect::new(Point::new(5 * MM, 5 * MM), Point::new(15 * MM, 15 * MM))),
                priority: 0,
                holes: Vec::new(),
                thermal: Some(relief),
                hatched: false,
                clearance: None,
                min_thickness: None,
                remove_islands: None,
            })
            .unwrap();
            // Another net's tracks 0.8 mm off the pad's centre, across the given sides.
            for &(dx, dy) in sides {
                let mid = c + Point::new(dx * 800 * UM, dy * 800 * UM);
                let along = Point::new(dy * 2 * MM, dx * 2 * MM);
                b.add_track(sig, LayerId(0), mid - along, mid + along, 150 * UM, FixedState::Unfixed).unwrap();
            }
            if joined {
                b.add_track(gnd, LayerId(0), c, c + Point::new(0, 3 * MM), 200 * UM, FixedState::Unfixed).unwrap();
            }
            starved_thermals(&b)
        };
        let w = build(&[(1, 0), (-1, 0), (0, 1)], false);
        assert_eq!(w.len(), 1, "{w:#?}");
        assert!(w[0].message.contains("C1-1 (GND)") && w[0].message.contains("through 1 "), "{}", w[0].message);
        assert!(build(&[], false).is_empty(), "four spokes reach the pour");
        assert!(build(&[(1, 0), (-1, 0)], false).is_empty(), "two spokes are enough");
        assert!(build(&[(1, 0), (-1, 0), (0, 1)], true).is_empty(), "a joined track counts as a spoke");
    }

    #[test]
    fn solder_mask_webs_and_bare_copper_are_warnings() {
        use crate::board::PadMask;
        let mut b = board();
        let ps = b.add_padstack(Padstack::smd(
            "p",
            LayerId(0),
            Shape::rect(Rect::from_center(Point::ORIGIN, 125 * UM, 400 * UM)),
        ));
        // Three pads at 0.4 mm pitch: 150 µm of copper gap between neighbours.
        let pins = (0..3)
            .map(|k| FootprintPin {
                name: format!("{}", k + 1),
                padstack: ps,
                offset: Point::new(k * 400 * UM, 0),
                rotation_mdeg: 0,
            })
            .collect();
        let fp = b.add_footprint(Footprint { name: "ROW".into(), pins, courtyard: None });
        b.place_component("U1", fp, Placement::front(Point::new(10 * MM, 10 * MM), 0)).unwrap();
        let nets: Vec<_> = (0..3).map(|k| b.add_net(format!("N{k}"), None).unwrap()).collect();
        for (k, &net) in nets.iter().enumerate() {
            let pad = b.pad_by_pin("U1", &format!("{}", k + 1)).unwrap();
            b.connect_pad(pad, net).unwrap();
        }
        let mask = |b: &Board| solder_mask(b);
        // No expansion: 150 µm of mask between openings, over the 4 mil minimum.
        assert!(mask(&b).is_empty(), "{:#?}", mask(&b));
        // 30 µm of expansion each side leaves 90 µm: two thin webs.
        b.rules.limits.mask_expansion = 30 * UM;
        let w = mask(&b);
        assert_eq!(w.len(), 2, "{w:#?}");
        assert!(w[0].message.contains("0.090 mm web"), "{}", w[0].message);
        // A pad that sets its own (negative) margin, or has no opening, frees its webs.
        let mid = b.pad_by_pin("U1", "2").unwrap();
        b.set_pad_mask(
            mid,
            Some(PadMask { top: true, bottom: false, margin: Some(-10 * UM), paste_top: false, paste_bottom: false }),
        );
        assert!(mask(&b).is_empty(), "{:#?}", mask(&b));
        b.set_pad_mask(
            mid,
            Some(PadMask { top: false, bottom: false, margin: None, paste_top: false, paste_bottom: false }),
        );
        assert!(mask(&b).is_empty());
        // A track of another net passing inside an opening is bare copper.
        b.rules.limits.mask_expansion = 60 * UM;
        b.set_pad_mask(mid, None);
        let x = 10 * MM - 125 * UM - 40 * UM - 25 * UM;
        let other = b.add_net("OTHER", None).unwrap();
        b.add_track(other, LayerId(0), Point::new(x, 12 * MM), Point::new(x, 11 * MM), 50 * UM, FixedState::Unfixed)
            .unwrap();
        assert!(!mask(&b).iter().any(|v| v.message.contains("bare")));
        b.add_track(other, LayerId(0), Point::new(x, 11 * MM), Point::new(x, 10 * MM), 50 * UM, FixedState::Unfixed)
            .unwrap();
        assert!(
            mask(&b).iter().any(|v| v.message.contains("OTHER copper lies bare in the opening of U1-1")),
            "{:#?}",
            mask(&b)
        );
    }

    #[test]
    fn ground_planes_are_fenced_along_the_edge_at_a_twentieth_of_a_wavelength() {
        use crate::layer::Layer;
        let st = Stackup::new(vec![
            Layer::signal("F.Cu").with_thickness_below(200 * UM),
            Layer::plane("In1.Cu", Some("GND")).with_thickness_below(200 * UM),
            Layer::plane("In2.Cu", Some("GND")).with_thickness_below(200 * UM),
            Layer::signal("B.Cu"),
        ]);
        let rules = Rules::new(NetClass::new("DEFAULT", LayerRule::new(100 * UM, 100 * UM)));
        let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(40 * MM, 20 * MM)));
        let mut b = Board::new("fence", st, rules, outline);
        let gnd = b.add_net("GND", None).unwrap();
        let all = b.stackup().all();
        let ps = b.add_padstack(Padstack::through("V", all, Shape::circle(Point::ORIGIN, 250 * UM), 300 * UM));
        let fence = |b: &Board| via_fence(b);
        // No frequency of concern: nothing to space for.
        assert!(fence(&b).is_empty());
        b.add_via(gnd, Point::new(20 * MM, 10 * MM), ps, None, FixedState::Unfixed).unwrap();
        // 2 GHz: λ/20 is about 3.6 mm at Dk 4.2 (the board's default Dk is used here).
        b.rules.emc_frequency_ghz = Some(2.0);
        let spacing = crate::layer::C_MM_PER_PS * 500.0 / b.stackup().via_dk().sqrt() / 20.0;
        assert!(spacing > 3.0 && spacing < 4.5, "{spacing}");
        let w = fence(&b);
        assert_eq!(w.len(), 1, "{w:#?}");
        assert!(w[0].message.contains("120.0 mm of the board edge"), "{}", w[0].message);
        // Vias every 2.5 mm, 1 mm inside the edge, all round except one 10 mm gap on the top.
        let mut at = Vec::new();
        for k in 0..=16 {
            at.push(Point::new(k * 2_500 * UM, MM));
            if !(6..=9).contains(&k) {
                at.push(Point::new(k * 2_500 * UM, 19 * MM));
            }
        }
        for k in 1..8 {
            at.push(Point::new(MM, k * 2_500 * UM));
            at.push(Point::new(39 * MM, k * 2_500 * UM));
        }
        for p in at {
            let p = Point::new(p.x.clamp(MM, 39 * MM), p.y);
            b.add_via(gnd, p, ps, None, FixedState::Unfixed).unwrap();
        }
        let w = fence(&b);
        assert_eq!(w.len(), 1, "{w:#?}");
        assert!(w[0].location.y == 20 * MM && (w[0].location.x - 20 * MM).abs() < 2 * MM, "{:?}", w[0].location);
        assert!(w[0].message.contains("12.5 mm"), "{}", w[0].message);
    }

    #[test]
    fn neckdown_relaxes_rules_inside_courtyard() {
        let mut b = board();
        b.rules.neckdown = Some(NeckDown { trace_width: 65 * UM, clearance: 65 * UM });
        b.rules.limits.min_trace_width = 60 * UM;
        b.rules.limits.min_clearance = 60 * UM;
        let ps = b.add_padstack(Padstack::smd("ball", LayerId(0), Shape::circle(Point::ORIGIN, 200 * UM)));
        let fp = b.add_footprint(Footprint {
            name: "BGA".into(),
            pins: vec![FootprintPin { name: "A1".into(), padstack: ps, offset: Point::ORIGIN, rotation_mdeg: 0 }],
            courtyard: Some(Polygon::from_rect(&Rect::from_center(Point::ORIGIN, 2 * MM, 2 * MM))),
        });
        let u1 = b.place_component("U1", fp, Placement::front(Point::new(10 * MM, 10 * MM), 0)).unwrap();
        let gnd = b.add_net("GND", None).unwrap();
        let sig = b.add_net("SIG", None).unwrap();
        b.connect_pad(b.pad_by_pin("U1", "A1").unwrap(), gnd).unwrap();
        // 70 µm wide track, 70 µm from the ball edge: violates DEFAULT, legal under neck-down.
        let y = 10 * MM + 200 * UM + 70 * UM + 35 * UM;
        b.add_track(sig, LayerId(0), Point::new(9 * MM, y), Point::new(11 * MM, y), 70 * UM, FixedState::Unfixed)
            .unwrap();
        let r = check(&b);
        assert_eq!(r.count(ViolationKind::Clearance), 1);
        assert_eq!(r.count(ViolationKind::TrackWidth), 1);
        b.set_component_neckdown(u1, true);
        let r = check(&b);
        assert!(r.is_clean(), "{:#?}", r.violations);
        // A neck-down wider than a class's own width asks nothing more of it.
        b.rules.neckdown = Some(NeckDown { trace_width: 200 * UM, clearance: 65 * UM });
        b.rules.class_width_is_minimum = false;
        let r = check(&b);
        assert_eq!(r.count(ViolationKind::TrackWidth), 0, "{:#?}", r.violations);
    }

    #[test]
    fn acute_junctions_are_warnings_right_and_obtuse_ones_are_not() {
        let mut b = board();
        let l = LayerId(0);
        let pt = |x: i64, y: i64| Point::new(x * MM, y * MM);
        let mut tr = |net: &str, a: Point, c: Point| {
            let n = b.net_by_name(net).unwrap_or_else(|| b.add_net(net, None).unwrap());
            b.add_track(n, l, a, c, 100 * UM, FixedState::Unfixed).unwrap();
        };
        // A: two tracks forking from one point at about 22°.
        tr("A", pt(1, 1), pt(6, 1));
        tr("A", pt(1, 1), pt(6, 3));
        // B: a right-angle T-join.
        tr("B", pt(1, 10), pt(9, 10));
        tr("B", pt(5, 10), pt(5, 15));
        // C: a 45° turn (135° inside).
        tr("C", pt(1, 16), pt(5, 16));
        tr("C", pt(5, 16), pt(8, 19));
        // D: a 45° T-join: acute on one side.
        tr("D", pt(10, 1), pt(18, 1));
        tr("D", pt(14, 1), pt(17, 4));
        let r = check(&b);
        assert!(r.is_clean(), "{:#?}", r.violations);
        let nets: Vec<String> = r
            .warnings
            .iter()
            .filter(|w| w.kind == ViolationKind::AcuteAngle)
            .map(|w| b.net(b.item_net(w.a).unwrap()).name.clone())
            .collect();
        assert_eq!(nets, ["A", "D"], "{:#?}", r.warnings);
        assert!((r.warnings[0].actual - 21.8).abs() < 0.1 && (r.warnings[1].actual - 45.0).abs() < 1e-6);
    }

    #[test]
    fn long_parallel_runs_between_nets_are_warnings() {
        let mut b = board();
        let d = b.rules.default_class();
        b.rules.class_mut(d).max_parallel_length = Some(5 * MM);
        b.rules.class_mut(d).parallel_gap = Some(300 * UM);
        let l = LayerId(0);
        let pt = |x: i64, y: i64| Point::new(x * UM, y * UM);
        let mut tr = |net: &str, a: Point, c: Point| {
            let n = b.net_by_name(net).unwrap_or_else(|| b.add_net(net, None).unwrap());
            b.add_track(n, l, a, c, 100 * UM, FixedState::Unfixed).unwrap();
        };
        // A and B: 0.3 mm apart edge to edge for 8 mm (B in two pieces).
        tr("A", pt(1_000, 1_000), pt(11_000, 1_000));
        tr("B", pt(1_000, 1_400), pt(5_000, 1_400));
        tr("B", pt(5_000, 1_400), pt(9_000, 1_400));
        // C and D: 0.5 mm apart: not coupled enough to count.
        tr("C", pt(1_000, 5_000), pt(11_000, 5_000));
        tr("D", pt(1_000, 5_600), pt(11_000, 5_600));
        let r = check(&b);
        assert!(r.is_clean(), "{:#?}", r.violations);
        let runs: Vec<&Violation> = r.warnings.iter().filter(|w| w.kind == ViolationKind::ParallelRun).collect();
        assert_eq!(runs.len(), 1, "{runs:#?}");
        assert!((runs[0].actual / 1e6 - 8.0).abs() < 1e-6 && runs[0].required == 5 * MM);
        assert!(runs[0].message.contains("A runs 8.00 mm beside B"), "{}", runs[0].message);
        // A tighter gap leaves A and B uncounted.
        b.rules.class_mut(d).parallel_gap = Some(200 * UM);
        assert!(check(&b).warnings.iter().all(|w| w.kind != ViolationKind::ParallelRun));
    }

    #[test]
    fn vias_of_a_current_class_must_carry_its_current_between_them() {
        let mut b = board();
        let d = b.rules.default_class();
        b.rules.class_mut(d).current_a = Some(3.0);
        // 0.3 mm drill, 25 µm plating: about 0.95 A each under IPC-2221's inner model.
        b.rules.limits.via_current_model = crate::current::ViaCurrentModel::Ipc2221Inner;
        let ps = b.add_padstack(crate::board::Padstack::through(
            "V",
            b.stackup().all(),
            Shape::circle(Point::ORIGIN, 300 * UM),
            300 * UM,
        ));
        let p = b.add_net("P", None).unwrap();
        let mut via = |x: i64, y: i64| {
            b.add_via(p, Point::new(x * UM, y * UM), ps, None, FixedState::Unfixed).unwrap();
        };
        via(3_000, 3_000); // alone: 0.95 A
        for (x, y) in [(12_000, 12_000), (12_800, 12_000), (12_000, 12_800), (12_800, 12_800)] {
            via(x, y); // four within 1 mm: 3.8 A
        }
        let r = check(&b);
        let w: Vec<&Violation> = r.warnings.iter().filter(|w| w.kind == ViolationKind::ViaCurrent).collect();
        assert_eq!(w.len(), 1, "{w:#?}");
        assert_eq!(w[0].location, Point::new(3 * MM, 3 * MM));
        assert!(w[0].message.contains("(4 needed"), "{}", w[0].message);
        // IPC-2152's chart (the default) rates each at about 1.68 A: two are needed.
        b.rules.limits.via_current_model = crate::current::ViaCurrentModel::Ipc2152;
        let r = check(&b);
        let w: Vec<&Violation> = r.warnings.iter().filter(|w| w.kind == ViolationKind::ViaCurrent).collect();
        assert_eq!(w.len(), 1, "{w:#?}");
        assert!(w[0].message.contains("(2 needed"), "{}", w[0].message);
        // Thinner plating under IPC-2221: the array of four falls short too.
        b.rules.limits.via_current_model = crate::current::ViaCurrentModel::Ipc2221Inner;
        b.rules.limits.via_plating = 15_000;
        assert_eq!(check(&b).warnings.iter().filter(|w| w.kind == ViolationKind::ViaCurrent).count(), 2);
    }

    #[test]
    fn a_reference_change_between_plane_nets_asks_for_a_stitching_capacitor() {
        use crate::layer::Layer;
        let st = Stackup::new(vec![
            Layer::signal("F.Cu").with_thickness_below(200 * UM),
            Layer::plane("In1.Cu", Some("GND")).with_thickness_below(200 * UM),
            Layer::signal("In2.Cu").with_thickness_below(200 * UM),
            Layer::plane("In3.Cu", Some("VCC")).with_thickness_below(200 * UM),
            Layer::signal("B.Cu"),
        ]);
        let rules = Rules::new(NetClass::new("DEFAULT", LayerRule::new(100 * UM, 100 * UM)));
        let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(20 * MM, 20 * MM)));
        let mut b = Board::new("refs", st, rules, outline);
        b.add_net("GND", None).unwrap();
        b.add_net("VCC", None).unwrap();
        let a = b.add_net("A", None).unwrap();
        let all = b.stackup().all();
        let ps =
            b.add_padstack(crate::board::Padstack::through("V", all, Shape::circle(Point::ORIGIN, 300 * UM), 300 * UM));
        let hop = |b: &mut Board, y: i64, to: LayerId| {
            let (p, q, r) = (Point::new(2 * MM, y * MM), Point::new(5 * MM, y * MM), Point::new(8 * MM, y * MM));
            b.add_track(a, LayerId(0), p, q, 100 * UM, FixedState::Unfixed).unwrap();
            b.add_via(a, q, ps, None, FixedState::Unfixed).unwrap();
            b.add_track(a, to, q, r, 100 * UM, FixedState::Unfixed).unwrap();
        };
        hop(&mut b, 5, LayerId(2)); // F.Cu (GND) to In2.Cu (GND and VCC): GND carries on
        hop(&mut b, 12, LayerId(4)); // F.Cu (GND) to B.Cu (VCC): needs a capacitor
        let caps = |b: &Board| {
            check(b).warnings.into_iter().filter(|w| w.kind == ViolationKind::StitchingCapacitor).collect::<Vec<_>>()
        };
        // A plain net is not return-sensitive.
        assert!(caps(&b).is_empty());
        let d = b.rules.default_class();
        b.rules.class_mut(d).impedance = Some(50.0);
        let w = caps(&b);
        assert_eq!(w.len(), 1, "{w:#?}");
        assert_eq!(w[0].location, Point::new(5 * MM, 12 * MM));
        assert!(w[0].message.contains("GND and VCC"), "{}", w[0].message);
        // A capacitor from GND to VCC: too far (16 mm) does nothing, 3 mm away carries it.
        let smd = b.add_padstack(Padstack::smd(
            "C",
            LayerId(0),
            Shape::rect(Rect::from_center(Point::ORIGIN, 300 * UM, 300 * UM)),
        ));
        let fp = b.add_footprint(Footprint {
            name: "C0402".into(),
            pins: ["1", "2"]
                .iter()
                .enumerate()
                .map(|(i, n)| FootprintPin {
                    name: (*n).into(),
                    padstack: smd,
                    offset: Point::new((i as i64 * 2 - 1) * 500 * UM, 0),
                    rotation_mdeg: 0,
                })
                .collect(),
            courtyard: None,
        });
        let (gnd, vcc) = (b.net_by_name("GND").unwrap(), b.net_by_name("VCC").unwrap());
        let cap = |b: &mut Board, refdes: &str, at: Point| {
            b.place_component(refdes, fp, Placement::front(at, 0)).unwrap();
            b.connect_pad(b.pad_by_pin(refdes, "1").unwrap(), gnd).unwrap();
            b.connect_pad(b.pad_by_pin(refdes, "2").unwrap(), vcc).unwrap();
        };
        cap(&mut b, "C1", Point::new(17 * MM, MM));
        assert_eq!(caps(&b).len(), 1);
        cap(&mut b, "C2", Point::new(5 * MM, 15 * MM));
        assert!(caps(&b).is_empty());
    }

    #[test]
    fn a_trace_over_a_split_plane_asks_for_a_bridging_capacitor() {
        use crate::board::Zone;
        use crate::layer::Layer;
        let st = Stackup::new(vec![
            Layer::signal("F.Cu").with_thickness_below(200 * UM),
            Layer::plane("In1.Cu", None).with_thickness_below(200 * UM),
            Layer::signal("B.Cu"),
        ]);
        let rules = Rules::new(NetClass::new("DEFAULT", LayerRule::new(100 * UM, 100 * UM)));
        let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(20 * MM, 20 * MM)));
        let mut b = Board::new("split", st, rules, outline);
        // A power plane split down the middle: 1.8 V on the left, 3.3 V on the right.
        let (v18, v33) = (b.add_net("V1V8", None).unwrap(), b.add_net("V3V3", None).unwrap());
        for (net, x0, x1) in [(v18, 0, 9_500), (v33, 10_500, 20_000)] {
            b.add_zone(Zone {
                name: None,
                net,
                layer: LayerId(1),
                outline: Polygon::from_rect(&Rect::new(Point::new(x0 * UM, 0), Point::new(x1 * UM, 20 * MM))),
                priority: 0,
                holes: vec![],
                thermal: None,
                hatched: false,
                clearance: None,
                min_thickness: None,
                remove_islands: None,
            })
            .unwrap();
        }
        let a = b.add_net("A", None).unwrap();
        b.add_track(
            a,
            LayerId(0),
            Point::new(2 * MM, 10 * MM),
            Point::new(18 * MM, 10 * MM),
            100 * UM,
            FixedState::Unfixed,
        )
        .unwrap();
        // A track staying over one side does not cross.
        b.add_track(
            a,
            LayerId(0),
            Point::new(2 * MM, 4 * MM),
            Point::new(8 * MM, 4 * MM),
            100 * UM,
            FixedState::Unfixed,
        )
        .unwrap();
        let crossings = |b: &Board| {
            check(b).warnings.into_iter().filter(|w| w.kind == ViolationKind::SplitCrossing).collect::<Vec<_>>()
        };
        // A plain net is not return-sensitive.
        assert!(crossings(&b).is_empty());
        let d = b.rules.default_class();
        b.rules.class_mut(d).impedance = Some(50.0);
        let w = crossings(&b);
        assert_eq!(w.len(), 1, "{w:#?}");
        assert!((w[0].location.x - 10 * MM).abs() <= 100 * UM, "{:?}", w[0].location);
        assert!(w[0].message.contains("from V1V8 to V3V3"), "{}", w[0].message);
        // A capacitor across the split beside the crossing bridges it.
        let smd = b.add_padstack(Padstack::smd(
            "C",
            LayerId(0),
            Shape::rect(Rect::from_center(Point::ORIGIN, 300 * UM, 300 * UM)),
        ));
        let fp = b.add_footprint(Footprint {
            name: "C0402".into(),
            pins: ["1", "2"]
                .iter()
                .enumerate()
                .map(|(i, n)| FootprintPin {
                    name: (*n).into(),
                    padstack: smd,
                    offset: Point::new((i as i64 * 2 - 1) * 500 * UM, 0),
                    rotation_mdeg: 0,
                })
                .collect(),
            courtyard: None,
        });
        b.place_component("C1", fp, Placement::front(Point::new(10 * MM, 12 * MM), 0)).unwrap();
        b.connect_pad(b.pad_by_pin("C1", "1").unwrap(), v18).unwrap();
        b.connect_pad(b.pad_by_pin("C1", "2").unwrap(), v33).unwrap();
        assert!(crossings(&b).is_empty());
    }

    #[test]
    fn guard_traces_must_be_shorted_along_the_rise_length() {
        use crate::layer::Layer;
        let st = Stackup::new(vec![
            Layer::signal("F.Cu").with_thickness_below(200 * UM),
            Layer::plane("In1.Cu", Some("GND")).with_thickness_below(200 * UM),
            Layer::signal("B.Cu"),
        ]);
        let rules = Rules::new(NetClass::new("DEFAULT", LayerRule::new(100 * UM, 100 * UM)));
        let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(60 * MM, 20 * MM)));
        let mut b = Board::new("guard", st, rules, outline);
        let gnd = b.add_net("GND", None).unwrap();
        let sig = b.add_net("SIG", None).unwrap();
        let all = b.stackup().all();
        let ps =
            b.add_padstack(crate::board::Padstack::through("V", all, Shape::circle(Point::ORIGIN, 250 * UM), 300 * UM));
        let f = LayerId(0);
        // A 50 mm signal with a ground guard 0.2 mm beside it (centre to centre).
        let (y, g) = (5 * MM, 5 * MM + 200 * UM);
        b.add_track(sig, f, Point::new(5 * MM, y), Point::new(55 * MM, y), 100 * UM, FixedState::Unfixed).unwrap();
        b.add_track(gnd, f, Point::new(5 * MM, g), Point::new(55 * MM, g), 100 * UM, FixedState::Unfixed).unwrap();
        let guards = |b: &Board| guard_traces(b);
        // No rise time: nothing to guard against.
        assert!(guards(&b).is_empty());
        let d = b.rules.default_class();
        b.rules.class_mut(d).rise_time_ps = Some(200.0);
        let w = guards(&b);
        assert_eq!(w.len(), 1, "{w:#?}");
        assert!(w[0].message.contains("floating"), "{}", w[0].message);
        // Shorted at the ends only: the middle is 25 mm from a short. The rise length on
        // the layer is about 30 mm (200 ps over ~6.7 ps/mm), so shorts every 5 mm.
        b.add_via(gnd, Point::new(5 * MM, g + 400 * UM), ps, None, FixedState::Unfixed).unwrap();
        b.add_via(gnd, Point::new(55 * MM, g + 400 * UM), ps, None, FixedState::Unfixed).unwrap();
        let w = guards(&b);
        assert_eq!(w.len(), 1, "{w:#?}");
        assert!(w[0].message.contains("from its nearest short"), "{}", w[0].message);
        assert!((w[0].location.x - 30 * MM).abs() <= MM, "{:?}", w[0].location);
        for x in (10..55).step_by(5) {
            b.add_via(gnd, Point::new(x * MM, g + 400 * UM), ps, None, FixedState::Unfixed).unwrap();
        }
        assert!(guards(&b).is_empty(), "{:#?}", guards(&b));
        assert!(check(&b).warnings.iter().all(|x| x.kind != ViolationKind::GuardTrace));
    }

    #[test]
    fn antipads_that_merge_in_a_plane_are_warnings() {
        use crate::layer::Layer;
        let st = Stackup::new(vec![
            Layer::signal("F.Cu").with_thickness_below(200 * UM),
            Layer::plane("In1.Cu", Some("GND")).with_thickness_below(200 * UM),
            Layer::signal("B.Cu"),
        ]);
        let rules = Rules::new(NetClass::new("DEFAULT", LayerRule::new(100 * UM, 200 * UM)));
        let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(20 * MM, 20 * MM)));
        let mut b = Board::new("cheese", st, rules, outline);
        let gnd = b.add_net("GND", None).unwrap();
        let a = b.add_net("A", None).unwrap();
        let c = b.add_net("C", None).unwrap();
        let all = b.stackup().all();
        let ps =
            b.add_padstack(crate::board::Padstack::through("V", all, Shape::circle(Point::ORIGIN, 250 * UM), 300 * UM));
        // Voids of 0.25 + 0.2 = 0.45 mm radius: 0.8 mm apart they merge, 1.2 mm apart a
        // 0.3 mm web is left, and ground vias get no void at all.
        b.add_via(a, Point::new(5 * MM, 5 * MM), ps, None, FixedState::Unfixed).unwrap();
        b.add_via(c, Point::new(5 * MM + 800 * UM, 5 * MM), ps, None, FixedState::Unfixed).unwrap();
        b.add_via(a, Point::new(5 * MM, 12 * MM), ps, None, FixedState::Unfixed).unwrap();
        b.add_via(c, Point::new(5 * MM + 1200 * UM, 12 * MM), ps, None, FixedState::Unfixed).unwrap();
        b.add_via(gnd, Point::new(12 * MM, 5 * MM), ps, None, FixedState::Unfixed).unwrap();
        b.add_via(gnd, Point::new(12 * MM + 800 * UM, 5 * MM), ps, None, FixedState::Unfixed).unwrap();
        let webs = |b: &Board| antipad_webs(b);
        let w = webs(&b);
        assert_eq!(w.len(), 1, "{w:#?}");
        assert_eq!(w[0].layer, Some(LayerId(1)));
        assert!(w[0].message.contains("merge"), "{}", w[0].message);
        assert!(check(&b).warnings.iter().any(|x| x.kind == ViolationKind::AntipadWeb));
        // A fab that etches no line under 0.35 mm finds the 0.3 mm web too thin as well.
        b.rules.limits.min_trace_width = 350 * UM;
        let w = webs(&b);
        assert_eq!(w.len(), 2, "{w:#?}");
        assert!(w.iter().any(|x| x.message.contains("0.300 mm web")), "{w:#?}");
    }

    #[test]
    fn nets_over_their_loss_budget_are_warnings() {
        let mut b = board();
        let d = b.rules.default_class();
        // 6 dB at 4 GHz. A 100 µm, 50 Ω trace on FR4 (default Dk_eff, Df 0.02) loses about
        // 0.03 dB/mm there, so about 200 mm fit.
        b.rules.class_mut(d).loss_budget_db = Some(6.0);
        b.rules.class_mut(d).loss_frequency_ghz = Some(4.0);
        let per_mm = crate::loss::db_per_mm(b.stackup(), LayerId(0), 100 * UM, 50.0, 4.0);
        assert!((0.025..0.035).contains(&per_mm), "{per_mm}");
        let (short, long) = (b.add_net("SHORT", None).unwrap(), b.add_net("LONG", None).unwrap());
        b.add_track(
            short,
            LayerId(0),
            Point::new(2 * MM, 2 * MM),
            Point::new(18 * MM, 2 * MM),
            100 * UM,
            FixedState::Unfixed,
        )
        .unwrap();
        // 17 runs of 16 mm: 272 mm.
        for k in 0..17 {
            let y = 4 * MM + k * 500 * UM;
            let (x0, x1) = if k % 2 == 0 { (2 * MM, 18 * MM) } else { (18 * MM, 2 * MM) };
            b.add_track(long, LayerId(0), Point::new(x0, y), Point::new(x1, y), 100 * UM, FixedState::Unfixed).unwrap();
        }
        let w: Vec<Violation> =
            check(&b).warnings.into_iter().filter(|w| w.kind == ViolationKind::LossBudget).collect();
        assert_eq!(w.len(), 1, "{w:#?}");
        assert!(w[0].message.starts_with("loss budget: LONG loses"), "{}", w[0].message);
        assert!((w[0].actual - 272.0 * per_mm).abs() < 0.01, "{}", w[0].actual);
        // A lower-loss laminate (Df 0.002) brings it within budget.
        b.stackup_mut().layer_mut(LayerId(0)).dielectric_df = Some(0.002);
        b.stackup_mut().layer_mut(LayerId(1)).dielectric_df = Some(0.002);
        assert!(check(&b).warnings.iter().all(|w| w.kind != ViolationKind::LossBudget));
        // Connectors and vias count in: 5 dB of fixed loss leaves too little again.
        b.rules.class_mut(d).loss_fixed_db = Some(5.0);
        let all = b.stackup().all();
        let ps = b.add_padstack(Padstack::through("V", all, Shape::circle(Point::ORIGIN, 200 * UM), 200 * UM));
        b.add_via(long, Point::new(2 * MM, 4 * MM), ps, None, FixedState::Unfixed).unwrap();
        b.rules.class_mut(d).loss_per_via_db = Some(0.5);
        let w = loss_budgets(&b);
        assert_eq!(w.len(), 1, "{w:#?}");
        assert!(w[0].message.contains("5.50 dB of it fixed and in 1 vias"), "{}", w[0].message);
        // Rough foil raises the copper loss.
        let smooth = w[0].actual;
        b.stackup_mut().set_copper_roughness_um(Some(2.0));
        assert!(loss_budgets(&b)[0].actual > smooth);
    }

    #[test]
    fn long_branches_off_a_fast_net_are_stub_warnings() {
        let stubs = |branch_mm: i64| {
            let mut b = board();
            let d = b.rules.default_class();
            b.rules.class_mut(d).rise_time_ps = Some(200.0);
            let a = b.add_net("A", None).unwrap();
            let l = LayerId(0);
            let mut track = |p: Point, q: Point| {
                b.add_track(a, l, p, q, 100 * UM, FixedState::Unfixed).unwrap();
            };
            // One straight track; the branch's end lands on its middle.
            track(Point::new(2 * MM, 10 * MM), Point::new(18 * MM, 10 * MM));
            track(Point::new(10 * MM, 10 * MM), Point::new(10 * MM, (10 + branch_mm) * MM));
            let w: Vec<Violation> =
                check(&b).warnings.into_iter().filter(|w| w.kind == ViolationKind::TopologyStub).collect();
            (w, b.stackup().layer(l).ps_per_mm())
        };
        // 8 mm: well over 40 ps (20 % of 200 ps).
        let (w, ps_mm) = stubs(8);
        assert_eq!(w.len(), 1, "{w:#?}");
        assert!((w[0].actual - 8.0 * ps_mm).abs() < 0.01, "{} vs {}", w[0].actual, 8.0 * ps_mm);
        assert!(w[0].message.starts_with("stub: A has a"), "{}", w[0].message);
        // 2 mm: within it.
        assert!(stubs(2).0.is_empty());
    }

    #[test]
    fn broadside_runs_across_a_thin_dielectric_count_as_parallel() {
        let rules = Rules::new(NetClass::new("DEFAULT", LayerRule::new(100 * UM, 100 * UM)));
        let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(20 * MM, 20 * MM)));
        // F.Cu / In1.Cu 100 µm apart, In1.Cu / In2.Cu 1.4 mm, In2.Cu / B.Cu 100 µm.
        let mut b = Board::new("broadside", hdi4(), rules, outline);
        let d = b.rules.default_class();
        b.rules.class_mut(d).max_parallel_length = Some(5 * MM);
        b.rules.class_mut(d).parallel_gap = Some(300 * UM);
        let (x, y, z) = (b.add_net("X", None).unwrap(), b.add_net("Y", None).unwrap(), b.add_net("Z", None).unwrap());
        let run = |b: &mut Board, n, l: u8, y: i64| {
            b.add_track(n, LayerId(l), Point::new(2 * MM, y), Point::new(12 * MM, y), 100 * UM, FixedState::Unfixed)
                .unwrap();
        };
        // X on F.Cu right over Y on In1.Cu for 10 mm.
        run(&mut b, x, 0, 5 * MM);
        run(&mut b, y, 1, 5 * MM);
        // Z on In2.Cu under Y, but 1.4 mm down: too far to count.
        run(&mut b, z, 2, 5 * MM);
        let w: Vec<Violation> =
            check(&b).warnings.into_iter().filter(|w| w.kind == ViolationKind::ParallelRun).collect();
        assert_eq!(w.len(), 1, "{w:#?}");
        assert!(w[0].message.contains("X runs 10.00 mm over or under (broadside)"), "{}", w[0].message);
        assert!(w[0].message.contains(" Y "), "{}", w[0].message);
    }

    #[test]
    fn other_copper_between_the_legs_of_a_pair_is_a_warning() {
        let mut b = board();
        // 100 µm legs 600 µm apart (edge to edge): room for a 100 µm track with 100 µm
        // clearance on either side, so DRC proper is clean.
        let d = b.rules.default_class();
        b.rules.class_mut(d).default_rule.diff_pair_gap = Some(600 * UM);
        let (p, n, x) =
            (b.add_net("CLK_P", None).unwrap(), b.add_net("CLK_N", None).unwrap(), b.add_net("X", None).unwrap());
        b.add_diff_pair("CLK", p, n, None).unwrap();
        let l = LayerId(0);
        let tr = |b: &mut Board, net, y0: i64, y1: i64| {
            b.add_track(net, l, Point::new(2 * MM, y0), Point::new(12 * MM, y1), 100 * UM, FixedState::Unfixed)
                .unwrap();
        };
        tr(&mut b, p, 10 * MM, 10 * MM);
        tr(&mut b, n, 10 * MM - 700 * UM, 10 * MM - 700 * UM);
        assert!(check(&b).warnings.iter().all(|w| w.kind != ViolationKind::BetweenPairLegs));
        // X threads between them for a while.
        b.add_track(
            x,
            l,
            Point::new(5 * MM, 10 * MM - 350 * UM),
            Point::new(8 * MM, 10 * MM - 350 * UM),
            100 * UM,
            FixedState::Unfixed,
        )
        .unwrap();
        let r = check(&b);
        assert!(r.is_clean(), "{:#?}", r.violations);
        let w: Vec<&Violation> = r.warnings.iter().filter(|w| w.kind == ViolationKind::BetweenPairLegs).collect();
        assert_eq!(w.len(), 1, "{w:#?}");
        assert!(w[0].message.contains("X copper runs between the legs of CLK"), "{}", w[0].message);
        // The other way up (N above P), with the intruder only beside the pair: nothing.
        let (q, m, y) =
            (b.add_net("D_P", None).unwrap(), b.add_net("D_N", None).unwrap(), b.add_net("Y", None).unwrap());
        b.add_diff_pair("D", q, m, None).unwrap();
        tr(&mut b, q, 15 * MM, 15 * MM);
        tr(&mut b, m, 15 * MM + 700 * UM, 15 * MM + 700 * UM);
        b.add_track(y, l, Point::new(5 * MM, 14 * MM), Point::new(8 * MM, 14 * MM), 100 * UM, FixedState::Unfixed)
            .unwrap();
        let between =
            |b: &Board| check(b).warnings.into_iter().filter(|w| w.kind == ViolationKind::BetweenPairLegs).count();
        assert_eq!(between(&b), 1);
        // Inside: one more.
        b.add_track(
            y,
            l,
            Point::new(5 * MM, 15 * MM + 350 * UM),
            Point::new(8 * MM, 15 * MM + 350 * UM),
            100 * UM,
            FixedState::Unfixed,
        )
        .unwrap();
        assert_eq!(between(&b), 2);
    }
}
