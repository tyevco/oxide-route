//! PathFinder negotiated-congestion routing (Phase 3).
//!
//! 1. Every connection (an MST edge between two copper islands of a net; a differential
//!    pair counts as one job) is routed with [`crate::astar`], ignoring nothing but pricing
//!    overlaps with other nets' tentative copper at `pf · overlaps`.
//! 2. After each pass the jobs whose copper violates clearance with another net are
//!    collected; the lattice nodes under the offending copper get extra history cost and
//!    `pf` grows. Only those jobs are ripped up and re-routed in the next pass.
//! 3. Once no conflicts remain, match-group members well short of their group's target
//!    delay are re-routed through detours ([`crate::elongate`]): first negotiated (detours
//!    priced against congestion, members at their targets frozen), then greedy and
//!    conflict-free.
//! 4. The routes are committed to the board as `Unfixed` tracks and vias; GND stitching vias
//!    and diff-pair phase bumps are added afterwards.

use std::collections::{BTreeMap, BTreeSet};
use std::time::Instant;

use router_core::connectivity::items_by_net;
use router_core::ids::{DiffPairId, ItemRef, NetId};
use router_core::units::{Coord, MM, UM};
use router_core::{Board, FixedState, LayerId, LayerSet, Point, Rect, Shape};

use crate::access::{Conn, net_connections};
use crate::astar::{Congestion, Env, Path, Tune, route};
use crate::grid::Grid;
use crate::pair::{PairJob, PairRoute, pair_jobs, route_pair};
use crate::soft::{SoftIndex, SoftItem};

/// Router parameters.
#[derive(Clone, Debug, PartialEq)]
pub struct RouteOptions {
    /// Lattice pitch.
    pub pitch: Coord,
    /// A lattice node: the lattice is aligned to it (see `router_bga::routing_lattice`,
    /// which aligns it to the finest BGA's ball grid). Default: the origin.
    pub grid_origin: Point,
    /// Maximum negotiation passes.
    pub max_iterations: usize,
    /// Cost of a via, as an equivalent length (mm).
    pub via_cost_mm: f64,
    /// Extra cost of a via with no GND stitching via in reach, when the class requires one (mm).
    pub stitch_penalty_mm: f64,
    /// A* heuristic weight: 1 is optimal, `w` bounds the path cost at `w ×` optimal and is
    /// much faster on congested boards.
    pub heuristic_weight: f64,
    /// A* expansion budget per connection.
    pub budget: usize,
    /// Initial present-overlap factor.
    pub present_factor: f64,
    /// Growth of the present factor per pass.
    pub present_growth: f64,
    /// History cost added per pass under conflicting copper.
    pub history_increment: f64,
    /// Route only these nets (every net with two or more pads when `None`).
    pub nets: Option<Vec<NetId>>,
    /// Route differential pairs as coupled ribbons.
    pub diff_pairs: bool,
    /// Insert phase-matching bumps when a pair's skew exceeds its tolerance.
    pub phase_match: bool,
    /// Add GND stitching vias next to layer changes of classes that require them.
    pub stitching_vias: bool,
    /// Stitching radius for return-sensitive classes (pairs, impedance targets) that
    /// declare none (`None`: only classes with `require_stitching_via_radius` stitch).
    pub stitch_radius: Option<Coord>,
    /// Stitch every layer change, also those that keep their return plane.
    pub stitch_all: bool,
    /// Remove existing unlocked tracks and vias of the routed nets first.
    pub remove_existing: bool,
    /// Output grid: computed geometry (pair legs, mitres, phase bumps) is rounded to
    /// multiples of this, so a `.ses` written at that resolution reproduces it exactly.
    /// Use the design's resolution step (100 nm for KiCad's `um 10`).
    pub snap: Coord,
    /// Re-route match-group members that are well short of their group's target delay
    /// through detours that land just under it (see `docs/algorithms.md`, section E).
    pub delay_detours: bool,
    /// Negotiation passes allowed for the delay-aware stage.
    pub delay_passes: usize,
    /// Coupled pairs may change layer mid-route through a pair of vias (both legs fan out
    /// to two vias and back in on the new layer; see `docs/algorithms.md`, section B).
    pub pair_vias: bool,
    /// Rounds of pour repair after routing: zones are poured again around the new copper,
    /// and what a pour no longer joins (pads behind a track that now crosses it) is
    /// connected. Each round routes only nets with zones that are still open.
    pub pour_repairs: usize,
    /// Plan rails (nets other than ground, with a pour on a routable layer and no plane)
    /// on their pours as poured (`pour_fed`): only what no pour reaches gets a track.
    /// Off by default: the main negotiation then lays no copper where the pour joins
    /// pads, other nets' routes cut those pours, and the pour repair has to find a way
    /// through a settled board; on a 6-layer field-trial board that left 5 connections
    /// open (0 without). Planning leaves routable-layer pours out otherwise; decoupling
    /// capacitors over a rail's pour still drop to it by their own vias either way. On
    /// boards whose rails are carried by pours, it keeps the router from threading
    /// narrow tracks between pads the pour already joins.
    pub plan_on_supply_pours: bool,
    /// Plan connections counting pours on routable layers as copper. Off by default:
    /// routing cuts such pours up, and a pad that relied on one can end up boxed in with
    /// no way left to connect it, so every pad of a zone net is connected for real (a via
    /// to its plane, or a track) and pours only count on layers the router leaves alone.
    /// The repair rounds turn it on: they connect what is still open on the board as it
    /// is, pours included.
    pub trust_pours: bool,
    /// Decoupling capacitors over a pour of their net on the other side drop to it by
    /// their own vias (`access::net_connections`). Transactional: when the board is left
    /// open, it is routed again without and the run with fewer open connections is kept.
    pub decap_drops: bool,
    /// After routing, plain nets left with a hairpin, a branch off a pad or more vias
    /// than their budget are routed again alone on the finished board
    /// ([`cleanup_reroute`]), each kept only if it is better.
    pub cleanup: bool,
    /// Single-ended connections of low-speed signal nets price vias higher where their
    /// net would exceed its via budget (`router_core::drc::layout::via_budget`, the vias
    /// shared by the net's connections; soft: `Env::via_budget`) while negotiating, and
    /// [`cleanup_reroute`] also searches within it (`via_budget_cap`). The dearer-via
    /// search prices other nets' pours by the same scale and refuses a path running
    /// further over them, so no via is bought with a pour crossing. Opt-in
    /// (`--via-budgets`): the changed congestion still moves pairs, delay tuning and
    /// supply pours unpredictably; off, nothing of it runs while negotiating.
    pub via_budgets: bool,
    /// Once routing is settled (after the held-pour sparing), nets over the board
    /// checker's via budget (`drc::layout::via_budget`) are routed again alone within it
    /// ([`budget_reroute`]), kept only on the cleanup's terms and where no other net's
    /// pour is cut into more pieces. On by default (`--no-cleanup-via-budgets` turns it
    /// off): negotiation, the first cleanup and the sparing are untouched, so it moves
    /// nothing else. Needs `cleanup`.
    pub cleanup_via_budgets: bool,
    /// With `cleanup_via_budgets`, a net still over its via budget whose within-budget
    /// route is walled in by a few other plain signal nets' routes is routed within it and
    /// those nets again round it (`budget_ripup`), kept only where nothing gets worse.
    /// Opt-in (`--budget-ripup`): on a real board's partial and full runs it kept nothing
    /// (a within-budget route crossed more nets than it may move, or the moved nets ended
    /// further over their own budgets) and cost minutes. Also adds the round that moves
    /// other nets to [`crate::keep_via_budgets`], on the finished board.
    pub budget_ripup: bool,
    /// With `via_budgets`, a path still over the budget is searched again within it and
    /// kept if one exists (`Env::via_budget_cap`). Set by [`cleanup_reroute`] for the nets
    /// it routes again when `via_budgets` is on.
    pub via_budget_cap: bool,
    /// Cells of pours of nets the run holds that routed copper must not take again
    /// (`crate::held`): moves over them cost more. Set by `route_board` itself when a
    /// partial route cuts a held pour; `None` prices nothing.
    pub pour_guard: Option<std::sync::Arc<crate::held::PourGuard>>,
    /// After routing, plain signal nets (`access::daisy_chainable`) left with a strict tee
    /// (a pad or via with a third track end, a branch off a track) are routed again alone
    /// as a daisy chain, pad to pad ([`chain_reroute`]), each kept only if it is better.
    pub daisy_chains: bool,
    /// Plan daisy-chainable nets as one open chain of their islands rather than a
    /// spanning tree (`access::net_connections`). Set by [`chain_reroute`] for the net it
    /// routes again.
    pub plan_daisy: bool,
    /// After routing, nets whose routed copper starves a thermal pad of its spokes are
    /// routed again alone with those spokes kept clear
    /// ([`crate::relieve_starved_thermals`]), each kept only if fewer pads are starved and
    /// nothing else gets worse. Off by default: on a real board's full re-route one kept
    /// reroute ended, after the optimiser, with more bends than a simpler route needed
    /// (an `ExtraBends` the judge before the optimiser cannot foresee).
    pub thermal_relief: bool,
    /// Price moves that would take a thermal spoke a pad cannot spare
    /// ([`router_core::drc::SpokeGuard`], taken on the board as `route_board` starts).
    pub price_spokes: bool,
    /// The spokes priced (`price_spokes`): set by `route_board` itself; `None` prices
    /// nothing.
    pub spoke_guard: Option<std::sync::Arc<router_core::drc::SpokeGuard>>,
    /// Price ground vias whose site lies inside, or within its radius plus
    /// `drc::POUR_EDGE_MARGIN` of, another net's zone outline on any layer (the board
    /// checker's `POUR_EDGE_WRAP`: a supply pour's edge bending round a ground via), so
    /// the drop lands outside where there is room (`Env::wraps_pour`). Off by default:
    /// on a real board's full re-route it reshuffled the negotiation enough to grow
    /// other warning kinds (antipad webs, strict tees); the optimiser's
    /// `wrap::slide_wrapped_drops` moves drops locally instead.
    pub wrap_vias: bool,
    /// What a single-ended net's move over another net's supply pour (a zone of a net that
    /// is not ground) costs, times its length (1: nothing more). Set by
    /// [`crate::leave_pours`] for the nets it routes again alone. Not for whole runs: on a
    /// real board's full re-route a price of 2 left as much in the pours, only elsewhere, and
    /// more antipad webs, pour wraps and strict tees.
    pub supply_pour_price: f64,
}

impl Default for RouteOptions {
    fn default() -> Self {
        RouteOptions {
            pitch: 200 * UM,
            grid_origin: Point::ORIGIN,
            max_iterations: 30,
            via_cost_mm: 0.8,
            stitch_penalty_mm: 2.0,
            heuristic_weight: 2.0,
            budget: 200_000,
            present_factor: 0.5,
            present_growth: 1.8,
            history_increment: 0.5,
            nets: None,
            diff_pairs: true,
            phase_match: true,
            stitching_vias: true,
            stitch_radius: None,
            stitch_all: false,
            remove_existing: true,
            snap: 100,
            delay_detours: true,
            delay_passes: 16,
            pair_vias: true,
            pour_repairs: 3,
            plan_on_supply_pours: false,
            trust_pours: false,
            decap_drops: true,
            cleanup: true,
            via_budgets: false,
            cleanup_via_budgets: true,
            budget_ripup: false,
            via_budget_cap: false,
            pour_guard: None,
            daisy_chains: true,
            plan_daisy: false,
            thermal_relief: false,
            price_spokes: false,
            spoke_guard: None,
            wrap_vias: false,
            supply_pour_price: 1.0,
        }
    }
}

/// One routed (or failed) connection.
#[derive(Clone, Debug, PartialEq)]
pub struct ConnReport {
    /// Net name.
    pub net: String,
    /// Pair name, when routed as part of a differential pair.
    pub pair: Option<String>,
    /// Routed?
    pub routed: bool,
    /// Copper length (mm).
    pub length_mm: f64,
    /// Propagation delay (ps), per-layer velocity.
    pub delay_ps: f64,
    /// Vias.
    pub vias: usize,
    /// Routed at its class's narrow width: the class width did not fit.
    pub narrowed: bool,
}

/// One differential pair.
#[derive(Clone, Debug, PartialEq)]
pub struct PairReport {
    /// Pair name.
    pub name: String,
    /// Routed as a coupled ribbon.
    pub coupled: bool,
    /// Ribbon layer.
    pub layer: Option<String>,
    /// Coupled length (mm).
    pub coupled_mm: f64,
    /// Longest uncoupled breakout (mm) at either end.
    pub uncoupled_mm: f64,
    /// Uncoupled length of the whole pair as KiCad measures it (mm,
    /// `router_core::drc::uncoupled_length`): its limit is twice `max_uncoupled_mm`.
    pub uncoupled_total_mm: f64,
    /// The class's `max_uncoupled_length` (mm), if any.
    pub max_uncoupled_mm: Option<f64>,
    /// Intra-pair skew before phase matching (ps).
    pub skew_ps_before: f64,
    /// Skew after phase matching (ps).
    pub skew_ps: f64,
    /// Skew after phase matching in KiCad's length model (mm, P − N), where the class's
    /// limit is a length (`NetClass::intra_pair_skew_nm`).
    pub skew_mm: Option<f64>,
    /// Phase-matching bumps inserted (serpentine cycles for a pair routed uncoupled).
    pub bumps: usize,
    /// Router vias on the P and N legs (unequal counts convert modes).
    pub leg_vias: [usize; 2],
    /// Why the pair was not coupled, if it was not.
    pub note: Option<String>,
}

/// One negotiation pass.
#[derive(Clone, Debug, PartialEq)]
pub struct IterationReport {
    /// Pass number (1-based).
    pub iteration: usize,
    /// Jobs (re)routed in this pass.
    pub rerouted: usize,
    /// Jobs still in conflict after the pass.
    pub conflicts: usize,
    /// Conflicting copper items after the pass.
    pub conflict_items: usize,
    /// Wall time (ms).
    pub ms: f64,
}

/// Result of [`route_board`].
#[derive(Clone, Debug, Default, PartialEq)]
pub struct RouteReport {
    /// No conflicts remain.
    pub converged: bool,
    /// Per-pass statistics.
    pub iterations: Vec<IterationReport>,
    /// Per-connection results.
    pub connections: Vec<ConnReport>,
    /// Differential pairs.
    pub pairs: Vec<PairReport>,
    /// Connections that could not be routed (`NET: reason`).
    pub failed: Vec<String>,
    /// GND stitching vias added.
    pub stitching_vias: usize,
    /// Signal vias still without a GND via in reach.
    pub stitching_missing: usize,
    /// Vias added beside router vias of `current_a` nets so each layer change carries the
    /// current (`via_array`).
    pub current_vias: usize,
    /// Via groups of `current_a` nets still short of the current.
    pub current_vias_short: usize,
    /// Nets that need a continuous return path (pairs, match groups, impedance classes)
    /// with track over a gap in their reference plane: (net, mm over the gap).
    pub reference_gaps: Vec<(String, f64)>,
    /// Tracks committed.
    pub tracks: usize,
    /// Vias committed.
    pub vias: usize,
    /// Residual conflicts resolved by push-and-shove after the last pass.
    pub shoves: usize,
    /// Delay-aware detours taken by short match-group members.
    pub detours: Vec<crate::elongate::DetourReport>,
}

/// Present-overlap scale for differential-pair jobs.
const PAIR_PRIORITY: f64 = 0.3;
/// Via cost scale of a single-ended net re-routed under its length ceiling.
const BOUNDED_VIA_SCALE: f64 = 0.1;

/// A unit of routing work.
pub(crate) enum Job {
    Single(Conn),
    Pair(PairJob),
}

/// What a job produced.
#[derive(Clone, Debug)]
pub(crate) enum JobRoute {
    Single(NetId, Path),
    Pair(PairRoute),
}

impl JobRoute {
    pub fn paths(&self) -> Vec<(NetId, &Path)> {
        match self {
            JobRoute::Single(n, p) => vec![(*n, p)],
            JobRoute::Pair(pr) => pr.paths(),
        }
    }
}

pub(crate) fn tune(opts: &RouteOptions) -> Tune {
    let ratio = RouteOptions::default().pitch as f64 / opts.pitch.max(1) as f64;
    let lattice_scale = (ratio * ratio).round().max(1.0) as usize;
    Tune {
        via_cost: opts.via_cost_mm * MM as f64,
        stitch_penalty: opts.stitch_penalty_mm * MM as f64,
        weight: opts.heuristic_weight,
        budget: opts.budget.saturating_mul(lattice_scale),
        lattice_scale,
        pair_vias: opts.pair_vias,
        landing_radius: 2,
        snap: opts.snap.max(1),
        pf_scale: 1.0,
        antipad_price: true,
        wrap_vias: opts.wrap_vias,
        uncoupled_price: 0.0,
    }
}

/// Adds a path to the soft index.
pub(crate) fn register(board: &Board, soft: &mut SoftIndex, conn: usize, net: NetId, path: &Path) {
    for s in &path.segs {
        soft.insert(SoftItem { net, conn, layer: s.layer, shape: Shape::track(s.a, s.b, s.width), drill: None });
    }
    for v in &path.vias {
        for (l, sh) in &board.padstack(v.padstack).shapes {
            let drill = board.padstack(v.padstack).drill;
            soft.insert(SoftItem { net, conn, layer: *l, shape: sh.translated(v.at), drill });
        }
    }
}

/// Splits `a → b` into consecutive pieces, each flagged `true` when it lies outside every
/// rectangle of `zone` (exact Liang–Barsky clipping per rectangle).
pub(crate) fn split_by_zone(zone: &[Rect], a: Point, b: Point) -> Vec<(Point, Point, bool)> {
    let d = ((), (b - a).x as f64, (b - a).y as f64);
    let mut inside: Vec<(f64, f64)> = Vec::new();
    for r in zone {
        let (mut t0, mut t1) = (0.0f64, 1.0f64);
        let mut ok = true;
        for (p, q) in [
            (-d.1, (a.x - r.min.x) as f64),
            (d.1, (r.max.x - a.x) as f64),
            (-d.2, (a.y - r.min.y) as f64),
            (d.2, (r.max.y - a.y) as f64),
        ] {
            if p == 0.0 {
                if q < 0.0 {
                    ok = false;
                    break;
                }
            } else {
                let t = q / p;
                if p < 0.0 { t0 = t0.max(t) } else { t1 = t1.min(t) }
            }
        }
        if ok && t0 < t1 {
            inside.push((t0, t1));
        }
    }
    inside.sort_by(|x, y| x.0.total_cmp(&y.0));
    let at = |t: f64| a + Point::new((d.1 * t).round() as Coord, (d.2 * t).round() as Coord);
    let mut out = Vec::new();
    let mut t = 0.0;
    for (s0, s1) in inside {
        if s1 <= t {
            continue;
        }
        if s0 > t {
            out.push((at(t), at(s0), true));
        }
        out.push((at(t.max(s0)), at(s1), false));
        t = s1;
    }
    if t < 1.0 {
        out.push((at(t), b, true));
    }
    out.retain(|(p, q, _)| p != q);
    if out.is_empty() {
        out.push((a, b, !zone.iter().any(|r| r.contains(a))));
    }
    out
}

/// Margin around component courtyards that detours keep out of.
const ZONE_MARGIN: Coord = 500 * UM;

/// Component courtyards (or pad extents) inflated by [`ZONE_MARGIN`]: nets converge on pins
/// there, so detours start and end outside.
fn courtyard_zone(board: &Board) -> Vec<Rect> {
    board
        .components()
        .filter_map(|(_, c)| {
            let bbox = c.courtyard.as_ref().map(|cy| cy.bbox()).or_else(|| {
                c.pads
                    .iter()
                    .map(|&p| board.pad(p))
                    .flat_map(|p| p.layers.iter().filter_map(|l| p.shape_on(l).map(|s| s.bbox())))
                    .reduce(|x, y| x.union(&y))
            })?;
            Some(bbox.inflate(ZONE_MARGIN))
        })
        .collect()
}

/// Length (mm) and delay (ps) of a path.
pub(crate) fn path_metrics(board: &Board, path: &Path) -> (f64, f64) {
    let st = board.stackup();
    let mut len = 0.0;
    let mut ps = 0.0;
    for s in &path.segs {
        let l = (s.b - s.a).length() / MM as f64;
        len += l;
        ps += l * st.layer(s.layer).ps_per_mm();
    }
    (len, ps)
}

/// PathFinder state shared by the negotiation stages.
pub(crate) struct Negotiation<'b> {
    pub board: &'b Board,
    pub jobs: &'b [Job],
    pub grid: Grid,
    pub soft: SoftIndex,
    pub cong: Congestion,
    pub tune: Tune,
    pub zone: Vec<Rect>,
    /// Per job: what negotiation has learned and produced so far (indexed like `jobs`).
    pub state: Vec<JobState>,
    /// Per job: properties fixed for the whole run (indexed like `jobs`).
    facts: Vec<JobFacts>,
    /// Per job: routes a differential pair. Kept as its own slice because searches borrow
    /// it whole (`Env::pair_jobs`).
    pair_jobs: Vec<bool>,
    /// The present factor bounded pairs pay while the length repair runs (infinite
    /// otherwise: the normal price).
    bound_pf: f64,
    /// `run` stops (not converged) once more jobs than this have been given up: a
    /// transactional stage that may not lose a connection has then failed.
    max_lost: Option<usize>,
    /// Multiplies every pair's ribbon search budget (the renegotiated recouple raises it).
    ribbon_scale: usize,
    /// Search-guide masks (fixed copper only, so valid for the whole run).
    pub masks: crate::guide::Masks,
    /// Gaps in the reference planes (fixed for the run).
    pub refmap: router_core::reference::ReferenceMap,
    /// Held pours' cells routed copper must not take again (`RouteOptions::pour_guard`).
    pub pour_guard: Option<std::sync::Arc<crate::held::PourGuard>>,
    /// Thermal spokes routed copper must not take (`RouteOptions::spoke_guard`).
    pub spoke_guard: Option<std::sync::Arc<router_core::drc::SpokeGuard>>,
}

/// Fills each single-ended job's share of its net's via budget (the board checker's
/// `SIGNAL_VIA_BUDGET`, `drc::layout::via_budget`): the budget less the vias the net
/// already has on the board (held or escape copper), shared by the net's jobs.
fn set_via_budgets(facts: &mut [JobFacts], board: &Board, jobs: &[Job]) {
    let mut by_net: BTreeMap<NetId, Vec<usize>> = BTreeMap::new();
    for (k, j) in jobs.iter().enumerate() {
        if let Job::Single(c) = j {
            by_net.entry(c.net).or_default().push(k);
        }
    }
    let mut on_board: BTreeMap<NetId, usize> = BTreeMap::new();
    for (_, v) in board.vias() {
        if by_net.contains_key(&v.net) {
            *on_board.entry(v.net).or_default() += 1;
        }
    }
    for (net, ks) in by_net {
        let Some(budget) = router_core::drc::layout::via_budget(board, net) else { continue };
        let left = budget.saturating_sub(on_board.get(&net).copied().unwrap_or(0)) as u32;
        for &k in &ks {
            facts[k].via_budget = Some((left, ks.iter().copied().filter(|&o| o != k).collect()));
        }
    }
}

/// The negotiation state of one job. Adding per-job state means adding a field here and
/// deciding, in [`Checkpoint`], whether a rolled-back stage restores it.
#[derive(Clone)]
pub(crate) struct JobState {
    /// The job's current route (tentative: registered in the soft index).
    pub route: Option<JobRoute>,
    /// Why the job has no route.
    pub error: Option<String>,
    /// Search budget multiplier. A job that exhausts its search budget is retried in the
    /// next pass with 4× the budget. Retries also search from the other end, which is often
    /// far less confined (e.g. a header pin behind its own row).
    boost: usize,
    /// Search from `dst` to `src` (the other half of the retry ladder).
    reverse: bool,
    /// Delay goal of a short match-group member (negotiated detours) and its cached bump
    /// shape.
    pub goal: Option<crate::elongate::Plan>,
    pub shape: Option<crate::elongate::BumpShape>,
    /// The route must not change (a match-group member that sets or already meets its
    /// group's target, during the delay stage): conflicts are resolved by moving the other
    /// side.
    pub frozen: bool,
    /// A pair job that fell back to uncoupled routing (ribbons are not retried).
    pub uncoupled: bool,
    /// Why a pair job fell back to uncoupled routing (the layers' ribbon errors).
    why_uncoupled: Option<String>,
    /// A single-ended job that did not fit at its class width and routes at its narrow
    /// width (`NetClass::narrow_width`) from then on.
    pub narrow: bool,
    /// A pair that searches under its length window's maximum first (set by the length
    /// repair for pairs that came out over it).
    bounded: bool,
    /// Pair jobs: last coupled layer, layers whose ribbon failed (see `Env::ribbon_memory`).
    pub ribbon_memory: (Option<LayerId>, LayerSet),
}

impl JobState {
    fn new() -> Self {
        JobState {
            route: None,
            error: None,
            boost: 1,
            reverse: false,
            goal: None,
            shape: None,
            frozen: false,
            uncoupled: false,
            why_uncoupled: None,
            narrow: false,
            bounded: false,
            ribbon_memory: (None, LayerSet::EMPTY),
        }
    }
}

/// Properties of one job fixed for the run, plus caches of outcomes congestion cannot
/// change (shared through a lock, so they need no `&mut`).
struct JobFacts {
    /// Single-ended job whose class has a narrower width to fall back to.
    narrowable: bool,
    /// Needs a continuous return path (see [`needs_reference`]).
    needs_ref: bool,
    /// Pair jobs: ribbon ends whose breakouts failed in earlier searches. A cache of
    /// outcomes congestion cannot change, so it survives rollbacks.
    breakouts: crate::pair::BreakoutCache,
    /// Single-ended jobs of a net with a via budget (`drc::layout::via_budget`): the vias
    /// its connections may share (the budget less the net's vias already on the board),
    /// and the other jobs of the net.
    via_budget: Option<(u32, Vec<usize>)>,
}

/// What a transactional stage (second chance, length repair, recouple) restores when it
/// is rolled back: every job's route, error, coupling, length bound and retry ladder, and
/// the congestion. Not restored, on purpose: `narrow` (a connection that did not fit at its
/// class width keeps the narrow width), `why_uncoupled` (only read while `uncoupled`), the
/// delay-stage fields (`goal`, `shape`, `frozen`: unset outside that stage) and the
/// breakout caches in [`JobFacts`].
struct Checkpoint {
    jobs: Vec<SavedJob>,
    cong: Congestion,
}

struct SavedJob {
    route: Option<JobRoute>,
    error: Option<String>,
    uncoupled: bool,
    bounded: bool,
    boost: usize,
    reverse: bool,
    ribbon_memory: (Option<LayerId>, LayerSet),
}

/// `true` if a job's copper should stay over its reference plane: differential pairs,
/// members of match groups and classes with an impedance target.
pub(crate) fn needs_reference(board: &Board, job: &Job) -> bool {
    match job {
        Job::Pair(_) => true,
        Job::Single(c) => {
            let class = board.rules.class(board.net(c.net).class);
            class.impedance.is_some()
                || class.diff_impedance.is_some()
                || board.match_groups.iter().any(|g| g.nets.contains(&c.net) || g.reference == Some(c.net))
        }
    }
}

const MAX_BOOST: usize = 16;
/// Most the retry ladder multiplies a pair's ribbon search budget by.
const RIBBON_RETRY_MAX: usize = 4;
/// Ribbon budget multiplier (on top of the retry ladder's) for pairs still uncoupled
/// after the board settled.
const RECOUPLE_RIBBON_SCALE: usize = 2;
/// Negotiation passes of the second chance given to jobs lost before the board settled.
const SECOND_CHANCE_PASSES: usize = 20;

/// Most overlaps with other copper a pair delay detour may bring into renegotiation.
const PAIR_DETOUR_MAX_OVERLAPS: usize = 64;

/// Least improvement (ps outside tolerance after tuning) a pair delay detour must bring.
const PAIR_DETOUR_MIN_GAIN_PS: f64 = 1.0;
/// Rounds of the length repair (each bounds the pairs still over their window) and the
/// negotiation passes one round may take.
/// Present factor bounded pairs pay, per round. On the KVM boards with planes kept: 16
/// converges and helps a little, 8 and 4 help more where they do not lose a connection
/// (then the round is rolled back); the starting factor for everyone made both boards
/// worse.
const LENGTH_REPAIR_PF: [f64; 3] = [16.0, 8.0, 4.0];
const LENGTH_REPAIR_PASSES: usize = 16;
/// A job whose searches ran out of budget from both ends (boost at least this) is routed
/// at the capped present factor `FALLBACK_PF` instead of being left without a route.
const FALLBACK_BOOST: usize = 4;
/// Eight times the starting present factor: enough to prefer free room where there is
/// some, low enough that the search crosses a blocker before it floods the board. Measured
/// on the KVM boards with planes inferred, retrying given-up jobs after convergence: at 8
/// and above they ran out of budget again, at 2 and below they ploughed through the bus.
const FALLBACK_PF: f64 = 4.0;

impl Negotiation<'_> {
    /// After convergence, pairs that fell back to uncoupled routing get one more, longer
    /// coupled search against the settled board; a coupled route is kept only if it
    /// overlaps nothing, so the board stays converged.
    fn recouple(&mut self) {
        let board = self.board;
        for k in 0..self.jobs.len() {
            let Job::Pair(pj) = &self.jobs[k] else { continue };
            if !self.state[k].uncoupled || self.state[k].route.is_none() {
                continue;
            }
            self.soft.remove_conn(k);
            let mut tn = self.tune;
            tn.pf_scale = PAIR_PRIORITY;
            let mut env = Env::new(board, &self.grid, &self.soft, &self.cong, tn);
            env.masks = Some(&self.masks);
            env.refmap = self.facts[k].needs_ref.then_some(&self.refmap);
            env.prefs.for_job(board, &self.jobs[k]);
            env.prefs.pour_guard = self.pour_guard.as_deref();
            env.prefs.spokes = self.spoke_guard.as_deref();
            env.breakouts = Some(&self.facts[k].breakouts);
            env.ribbon_boost = 3;
            let fresh = crate::pair::route_pair(&env, pj)
                .ok()
                .filter(|r| r.coupled && crate::pair::route_overlaps(&env, r) == 0);
            if let Some(r) = fresh {
                self.state[k].uncoupled = false;
                self.state[k].route = Some(JobRoute::Pair(r));
            }
            if let Some(r) = &self.state[k].route {
                for (net, p) in r.paths() {
                    register(board, &mut self.soft, k, net, p);
                }
            }
        }
    }

    /// Saves what a rolled-back stage restores (see [`Checkpoint`]).
    fn checkpoint(&self) -> Checkpoint {
        Checkpoint {
            jobs: self
                .state
                .iter()
                .map(|s| SavedJob {
                    route: s.route.clone(),
                    error: s.error.clone(),
                    uncoupled: s.uncoupled,
                    bounded: s.bounded,
                    boost: s.boost,
                    reverse: s.reverse,
                    ribbon_memory: s.ribbon_memory,
                })
                .collect(),
            cong: self.cong.clone(),
        }
    }

    /// Rolls a stage back to `cp` and re-registers the restored routes.
    fn restore(&mut self, cp: Checkpoint) {
        for (s, j) in self.state.iter_mut().zip(cp.jobs) {
            s.route = j.route;
            s.error = j.error;
            s.uncoupled = j.uncoupled;
            s.bounded = j.bounded;
            s.boost = j.boost;
            s.reverse = j.reverse;
            s.ribbon_memory = j.ribbon_memory;
        }
        self.cong = cp.cong;
        self.reregister();
    }

    /// The routes jobs hold now.
    pub(crate) fn routes(&self) -> impl Iterator<Item = &JobRoute> + '_ {
        self.state.iter().filter_map(|s| s.route.as_ref())
    }

    /// Number of jobs with a route.
    fn routed(&self) -> usize {
        self.state.iter().filter(|s| s.route.is_some()).count()
    }

    /// Number of jobs that fell back to uncoupled routing.
    fn uncoupled(&self) -> usize {
        self.state.iter().filter(|s| s.uncoupled).count()
    }

    /// Re-registers every route with the current reserves.
    fn reregister(&mut self) {
        for k in 0..self.jobs.len() {
            self.reregister_job(k);
        }
    }

    /// Connections routed, and coupled pairs among them (a pair given up is not a coupled
    /// pair; counting jobs not marked uncoupled said it was, so a second chance that
    /// brought it back routed single-ended looked like losing one).
    fn routed_and_coupled(&self) -> (usize, usize) {
        let routed = self.routed();
        let coupled = self.state.iter().filter(|s| matches!(&s.route, Some(JobRoute::Pair(p)) if p.coupled)).count();
        (routed, coupled)
    }

    /// Puts job `k`'s current route (alone) back in the soft index.
    fn reregister_job(&mut self, k: usize) {
        self.soft.remove_conn(k);
        if let Some(r) = &self.state[k].route {
            for (net, p) in r.paths() {
                register(self.board, &mut self.soft, k, net, p);
            }
        }
    }

    /// Vias job `k` may use under its net's via budget: the net's share less what the
    /// net's other jobs hold now (`None`: no budget).
    fn via_room(&self, k: usize) -> Option<u32> {
        let (left, others) = self.facts[k].via_budget.as_ref()?;
        let held: usize = others
            .iter()
            .filter_map(|&o| self.state[o].route.as_ref())
            .flat_map(|r| r.paths())
            .map(|(_, p)| p.vias.len())
            .sum();
        Some(left.saturating_sub(held as u32))
    }

    /// Up to `passes` negotiation passes starting with the jobs in `todo`. Returns whether
    /// it converged (no conflicts, every job routed or out of retries).
    fn run(&mut self, mut todo: Vec<usize>, passes: usize, opts: &RouteOptions, report: &mut RouteReport) -> bool {
        let board = self.board;
        let nlayers = board.stackup().routable().iter().count();
        for pass in 0..passes {
            let t = Instant::now();
            self.masks.set_history(&self.cong, &self.grid, nlayers);
            for &k in &todo {
                if self.state[k].frozen && self.state[k].route.is_some() {
                    continue;
                }
                self.soft.remove_conn(k);
                // Out of retries and in conflict again: given up.
                if self.state[k].boost > MAX_BOOST {
                    self.state[k].route = None;
                    self.state[k].error.get_or_insert_with(|| "no path".to_owned());
                    continue;
                }
                let mut shape = None;
                let mut escalate = false;
                let mut narrowed = self.state[k].narrow;
                let mut result = if let (Some(plan), Job::Single(c)) = (&self.state[k].goal, &self.jobs[k]) {
                    // A member with a delay goal: plain route or detour, whichever is cheaper
                    // with the shortfall priced in; a full shape search every fourth pass.
                    let full = self.state[k].shape.is_none() || pass % 4 == 3;
                    crate::elongate::route_goal(self, plan, self.state[k].shape, full, self.state[k].boost)
                        .map(|(p, s)| {
                            shape = s;
                            JobRoute::Single(c.net, p)
                        })
                        .ok_or_else(|| "no path".to_owned())
                } else {
                    let attempt = |capped: bool, narrow: bool| {
                        let mut tn = self.tune;
                        tn.budget = self.tune.budget.saturating_mul(self.state[k].boost);
                        // Differential pairs suffer most from detours: they pay less for
                        // overlapping, so single-ended nets are the ones that move.
                        if matches!(self.jobs[k], Job::Pair(_)) {
                            tn.pf_scale = PAIR_PRIORITY;
                        }
                        if capped {
                            tn.pf_scale = tn.pf_scale.min(FALLBACK_PF / self.cong.pf);
                        }
                        if self.state[k].bounded {
                            tn.pf_scale = tn.pf_scale.min(self.bound_pf / self.cong.pf);
                            // A single-ended net over its length ceiling: vias come cheap,
                            // so the search trades layer changes for length.
                            if matches!(self.jobs[k], Job::Single(_)) {
                                tn.via_cost *= BOUNDED_VIA_SCALE;
                            }
                        }
                        let mut env = Env::new(board, &self.grid, &self.soft, &self.cong, tn);
                        env.narrow = narrow;
                        if let Job::Single(c) = &self.jobs[k] {
                            let ends: Vec<&crate::access::Access> = c.src.iter().chain(&c.dst).collect();
                            env.pin_necks = crate::access::pin_necks(board, c.net, &ends);
                            env.via_budget = self.via_room(k);
                            env.via_budget_cap = opts.via_budget_cap;
                        }
                        // A pair that already fell back to uncoupled routing does not retry the
                        // ribbon search every pass.
                        env.ribbons = !self.state[k].uncoupled;
                        env.masks = Some(&self.masks);
                        env.refmap = self.facts[k].needs_ref.then_some(&self.refmap);
                        env.prefs.for_job(board, &self.jobs[k]);
                        env.prefs.pour_guard = self.pour_guard.as_deref();
                        env.prefs.spokes = self.spoke_guard.as_deref();
                        if let (Job::Single(c), true) = (&self.jobs[k], opts.supply_pour_price > 1.0) {
                            env.prefs.price_supply_pours(board, &env.layers, c.net, opts.supply_pour_price);
                        }
                        // A job that failed twice (from both ends) is guided whatever its length.
                        if self.state[k].boost >= 4 {
                            env.guide_span = 0;
                        }
                        env.ribbon_memory = self.state[k].ribbon_memory;
                        // The ribbon search grows with the retry ladder too (its budget is
                        // capped below the single-ended one): a pair that keeps failing gets
                        // the room to go the long way round.
                        env.ribbon_boost = self.state[k].boost.min(RIBBON_RETRY_MAX) * self.ribbon_scale;
                        env.breakouts = Some(&self.facts[k].breakouts);
                        env.pair_jobs = Some(&self.pair_jobs);
                        env.length_cap = self.state[k].bounded;
                        match &self.jobs[k] {
                            Job::Single(c) => {
                                let (from, to) =
                                    if self.state[k].reverse { (&c.dst, &c.src) } else { (&c.src, &c.dst) };
                                route(&env, c.net, from, to)
                                    .map(|p| JobRoute::Single(c.net, p))
                                    .ok_or_else(|| "no path".to_owned())
                            }
                            Job::Pair(pj) => route_pair(&env, pj).map(JobRoute::Pair),
                        }
                    };
                    // A search that ran out of budget from both ends leaves the job without
                    // a route, so nothing is in conflict with it and nothing moves for it:
                    // by then an overlap costs more than a trip around the board, and a job
                    // whose way out is under other copper floods instead of crossing it. It
                    // is searched again at once at a capped present factor, crosses what
                    // blocks it, and the conflict is negotiated like any other. It still
                    // counts as a failure for the retry ladder (other end, more budget).
                    // A connection that does not fit at its class width (a wide power
                    // net through a pin field) falls back to the class's narrow width at
                    // once, and keeps it.
                    let mut narrow = self.state[k].narrow;
                    let mut first = attempt(false, narrow);
                    if first.is_err() && !narrow && self.facts[k].narrowable {
                        narrow = true;
                        first = attempt(false, true);
                    }
                    narrowed = narrow;
                    if first.is_err() && self.state[k].boost >= FALLBACK_BOOST {
                        escalate = true;
                        attempt(true, narrow)
                    } else {
                        first
                    }
                };
                self.state[k].narrow |= narrowed;
                if self.state[k].goal.is_some() {
                    self.state[k].shape = shape;
                }
                if let Ok(JobRoute::Pair(pr)) = &mut result {
                    // Later passes skip the ribbon search of a pair that fell back; its
                    // report keeps the reasons of the pass in which it did.
                    if !pr.coupled {
                        if self.state[k].uncoupled {
                            pr.note.clone_from(&self.state[k].why_uncoupled);
                        } else {
                            self.state[k].why_uncoupled.clone_from(&pr.note);
                        }
                    }
                    self.state[k].uncoupled |= !pr.coupled;
                    let mem = &mut self.state[k].ribbon_memory;
                    mem.1 = mem.1.union(pr.failed_layers);
                    if pr.coupled {
                        mem.0 = pr.layer;
                    }
                }
                match result {
                    Ok(r) => {
                        for (net, p) in r.paths() {
                            register(board, &mut self.soft, k, net, p);
                        }
                        self.state[k].route = Some(r);
                        self.state[k].error = None;
                    }
                    Err(e) => {
                        self.state[k].route = None;
                        self.state[k].error = Some(e);
                        escalate = true;
                    }
                }
                if escalate {
                    self.state[k].reverse = !self.state[k].reverse;
                    if !self.state[k].reverse {
                        self.state[k].boost = self.state[k].boost.saturating_mul(4);
                    }
                }
            }
            let n = self.jobs.len();
            let retry: Vec<usize> =
                (0..n).filter(|&k| self.state[k].route.is_none() && self.state[k].boost <= MAX_BOOST).collect();
            let (conflicts, items) = self.soft.conflict_set(board);
            report.iterations.push(IterationReport {
                iteration: report.iterations.len() + 1,
                rerouted: todo.len(),
                conflicts: conflicts.len(),
                conflict_items: items.len(),
                ms: t.elapsed().as_secs_f64() * 1e3,
            });
            let lost = (0..n).filter(|&k| self.state[k].route.is_none() && self.state[k].boost > MAX_BOOST).count();
            // One line per pass so long runs can be followed (`--log-format json` too).
            tracing::info!(
                phase = "route",
                pass = report.iterations.len(),
                rerouted = todo.len(),
                conflicts = conflicts.len(),
                conflict_items = items.len(),
                unrouted = (0..n).filter(|&k| self.state[k].route.is_none()).count(),
                lost,
                jobs = n,
                pass_s = format_args!("{:.1}", t.elapsed().as_secs_f64()),
                "negotiation pass"
            );
            if conflicts.is_empty() && retry.is_empty() {
                return true;
            }
            if self.max_lost.is_some_and(|m| lost > m) {
                return false;
            }
            let layer_index = |l: LayerId| board.stackup().routable().iter().position(|x| x == l);
            for id in items {
                if let Some(item) = self.soft.item(id) {
                    let Some(li) = layer_index(item.layer) else { continue };
                    let (a, b) = match &item.shape.core {
                        router_core::geom::Core::Segment(s) => (s.a, s.b),
                        other => (other.anchor(), other.anchor()),
                    };
                    self.cong.bump(&self.grid, li, a, b, opts.history_increment);
                }
            }
            self.cong.pf *= opts.present_growth;
            let mut set: BTreeSet<usize> = conflicts;
            set.extend(retry);
            todo = (0..n).filter(|k| set.contains(k)).collect();
        }
        false
    }
}

/// A connection end for messages: the pad of `net` under the first access point, a zone,
/// or the point (mm, board coordinates as in DRC messages).
fn where_is(board: &Board, net: NetId, ends: &[crate::access::Access]) -> String {
    let Some(a) = ends.first() else { return "?".to_owned() };
    if let Some(area) = &a.area {
        return format!("zone on {}", board.stackup().layer(area.layer).name);
    }
    let pad = a.layers.iter().find_map(|l| {
        board.query_rect(l, Rect::from_points([a.point, a.point]).expect("a point")).find_map(|it| match it {
            ItemRef::Pad(id) if board.pad(id).net == Some(net) => Some(id),
            _ => None,
        })
    });
    let at = board.at_mm(a.point);
    match pad {
        Some(id) => format!("pad {} {at}", board.pad_label(id)),
        None => at,
    }
}

/// Adds every route to the board as `Unfixed` copper. Returns (tracks, vias) added.
/// How far match-group members end outside their tolerance (ps) once `routes` are
/// committed on a copy of the board and tuned, measured as `bench` does: the sum, and each
/// member's (a pair by its P net).
fn tuned_outside<'r>(
    board: &Board,
    routes: impl IntoIterator<Item = &'r JobRoute>,
    snap: Coord,
) -> (f64, Vec<(String, f64)>) {
    let mut b = board.clone();
    commit(&mut b, routes);
    let r = crate::tune::tune_match_groups(&mut b, &crate::tune::TuneOptions { snap, ..Default::default() });
    let per: Vec<(String, f64)> = r
        .groups
        .iter()
        .flat_map(|g| {
            g.nets.iter().map(|n| (n.net.clone(), ((g.target_ps - n.after_ps).abs() - g.tolerance_ps).max(0.0)))
        })
        .collect();
    (per.iter().map(|x| x.1).sum(), per)
}

/// Single-ended nets are then tidied (`optimize::tidy`: copper laid back over the net's own,
/// escape stubs past the join), so delays measured on the result count only real copper.
pub(crate) fn commit<'r>(board: &mut Board, routes: impl IntoIterator<Item = &'r JobRoute>) -> (usize, usize) {
    let (mut tracks, mut vias) = (0, 0);
    let mut nets: Vec<NetId> = Vec::new();
    for r in routes {
        for (net, p) in r.paths() {
            if !nets.contains(&net) {
                nets.push(net);
            }
            if let Some(q) = p.break_point() {
                tracing::warn!(phase = "route", net = %board.net(net).name, "committed copper falls apart near {}", board.at_mm(q));
            }
            for s in &p.segs {
                // A segment exactly on a track the net already has there (a breakout running
                // back along its own escape) adds nothing.
                let twin = board.query_rect(s.layer, Rect::from_points([s.a, s.b]).expect("two points")).any(|it| {
                    matches!(it, router_core::ids::ItemRef::Track(t) if {
                        let t = board.track(t);
                        t.net == net && t.width >= s.width && ((t.seg.a, t.seg.b) == (s.a, s.b) || (t.seg.a, t.seg.b) == (s.b, s.a))
                    })
                });
                if !twin {
                    tracks +=
                        usize::from(board.add_track(net, s.layer, s.a, s.b, s.width, FixedState::Unfixed).is_ok());
                }
            }
            for v in &p.vias {
                // A via exactly on one the net already has there (two connections changing
                // layer at one spot) adds nothing but a co-located hole.
                let span = board.padstack(v.padstack).shapes.iter().fold(LayerSet::EMPTY, |mut s, (l, _)| {
                    s.insert(*l);
                    s
                });
                let twin = span.first().is_some_and(|l| {
                    board.query_rect(l, Rect::from_center(v.at, 0, 0)).any(|it| {
                        matches!(it, router_core::ids::ItemRef::Via(o) if {
                            let o = board.via(o);
                            o.net == net && o.position == v.at && o.layers.union(span) == o.layers
                        })
                    })
                });
                if !twin {
                    vias += usize::from(board.add_via(net, v.at, v.padstack, None, FixedState::Unfixed).is_ok());
                }
            }
        }
    }
    crate::optimize::tidy_nets(board, &nets, false, false);
    (tracks, vias)
}

/// Drops connections from the soft index until no two conflict: each time the one with
/// the most conflicting items (single-ended before pairs, later jobs, which are longer,
/// before earlier ones on ties). Returns the dropped jobs.
fn shed_conflicts(board: &Board, soft: &mut SoftIndex, jobs: &[Job]) -> Vec<(usize, String)> {
    let mut dropped = Vec::new();
    loop {
        let (conns, items) = soft.conflict_set(board);
        if conns.is_empty() {
            return dropped;
        }
        let mut count: BTreeMap<usize, usize> = BTreeMap::new();
        for id in items {
            if let Some(it) = soft.item(id) {
                *count.entry(it.conn).or_default() += 1;
            }
        }
        let Some((&k, _)) = count.iter().max_by_key(|&(&k, &n)| (n, !matches!(jobs.get(k), Some(Job::Pair(_))), k))
        else {
            return dropped;
        };
        // What it still clashed with: the other nets, and where the first clash was.
        let mut with: Vec<String> = Vec::new();
        let mut at = None;
        for (_, it) in soft.items().filter(|(_, it)| it.conn == k) {
            for (_, o) in soft.conflicts(board, &it.shape, it.layer, it.net) {
                // A pair job's legs clashing with each other (the message goes to both).
                let name = if o.conn == k { "its own pair legs".to_owned() } else { board.net(o.net).name.clone() };
                if !with.contains(&name) {
                    with.push(name);
                }
                at.get_or_insert((it.layer, crate::soft::shape_anchor(&it.shape)));
            }
        }
        let why = match at {
            Some((l, p)) => {
                format!(" (against {} on {} near {})", with.join(", "), board.stackup().layer(l).name, board.at_mm(p))
            }
            None => String::new(),
        };
        soft.remove_conn(k);
        dropped.push((k, why));
    }
}

/// Routes the board: negotiated congestion over all connections (or `opts.nets`), coupled
/// differential pairs, then stitching vias and phase matching.
pub fn route_board(board: &mut Board, opts: &RouteOptions) -> RouteReport {
    let before: std::collections::HashSet<_> = board.vias().map(|(id, _)| id).collect();
    // Thermal spokes pads cannot spare, on the board as it is before routing.
    let priced;
    let opts = if opts.price_spokes && opts.spoke_guard.is_none() && !opts.trust_pours {
        let g = router_core::drc::SpokeGuard::new(board);
        tracing::debug!(phase = "route", spokes = g.len(), "thermal spokes priced");
        priced = RouteOptions { spoke_guard: (!g.is_empty()).then(|| std::sync::Arc::new(g)), ..opts.clone() };
        &priced
    } else {
        opts
    };
    // Nets with copper areas this run does not route (held): the routes must not cut their
    // pours apart (`spare_held_pours`).
    let watch = match &opts.nets {
        Some(ns) if opts.pour_repairs > 0 && !opts.trust_pours && opts.pour_guard.is_none() => {
            let held: Vec<NetId> = board
                .nets()
                .map(|(id, _)| id)
                .filter(|id| !ns.contains(id) && board.zones().any(|(_, z)| z.net == *id))
                .collect();
            (!held.is_empty()).then(|| crate::held::HeldPours::new(board, &held, ns)).filter(|w| !w.is_empty())
        }
        _ => None,
    };
    let start = watch.as_ref().map(|_| board.clone());
    let mut report = route_once(board, opts);
    if let (Some(watch), Some(start)) = (&watch, &start) {
        report = spare_held_pours(board, start, opts, watch, report);
    }
    if opts.daisy_chains && opts.cleanup {
        let t0 = std::time::Instant::now();
        let n = chain_reroute(board, opts, watch.as_ref());
        tracing::info!(
            phase = "route",
            rerouted = n,
            elapsed_ms = t0.elapsed().as_secs_f64() * 1e3,
            "daisy-chain reroute"
        );
    }
    // Nets over their via budget, routed again within it on the settled board (unless
    // negotiation and the cleanup already kept budgets, `via_budgets`). After the daisy
    // chains: the other way round left more jogs and bends on a real board.
    if opts.cleanup && opts.cleanup_via_budgets && !opts.via_budgets && !opts.trust_pours {
        let n = budget_reroute(board, opts);
        tracing::info!(phase = "route", rerouted = n, "via budget reroute");
    }
    if opts.thermal_relief && !opts.trust_pours {
        let n = crate::thermals::relieve_starved_thermals(board, opts);
        tracing::info!(phase = "route", rerouted = n, "thermal relief");
    }
    // Vias the router drilled into soldered pads (plane drops at decoupling capacitors)
    // are specified filled and capped.
    router_core::drc::seal_vias_in_pads(board, |id, _| !before.contains(&id));
    report
}

/// One routing of the board: negotiation, decoupling drops (transactional) and the
/// cleanup reroute.
fn route_once(board: &mut Board, opts: &RouteOptions) -> RouteReport {
    let drops = opts.decap_drops && !opts.trust_pours && {
        let by_net = items_by_net(board);
        let nets: Vec<NetId> = match &opts.nets {
            Some(n) => n.clone(),
            None => board.nets().map(|(id, _)| id).collect(),
        };
        nets.iter().any(|&n| {
            let fed = opts.plan_on_supply_pours && pour_fed(board, n);
            crate::access::plans_decap_drops(board, n, by_net.get(n).map_or(&[][..], |v| &v[..]), fed, !fed)
        })
    };
    let report = if drops {
        // Drops lean on a pour the routes may cut up: keep them only if the board is no
        // more open than without them.
        let mut with = board.clone();
        let r = route_board_unsealed(&mut with, opts);
        let open = router_core::connectivity::ratsnest(&with).airwires.len();
        if open == 0 {
            *board = with;
            r
        } else {
            let mut without = board.clone();
            let r2 = route_board_unsealed(&mut without, &RouteOptions { decap_drops: false, ..opts.clone() });
            if router_core::connectivity::ratsnest(&without).airwires.len() < open {
                *board = without;
                r2
            } else {
                *board = with;
                r
            }
        }
    } else {
        route_board_unsealed(board, opts)
    };
    if opts.cleanup {
        let n = cleanup_reroute(board, opts);
        tracing::info!(phase = "route", rerouted = n, "cleanup reroute");
    }
    report
}

/// Copper (nm) [`budget_reroute`] may add for each via it saves, beyond the cleanup's
/// 10 % plus 1 mm.
pub(crate) const BUDGET_VIA_LENGTH: f64 = 3_000_000.0;

/// Rounds of [`spare_held_pours`].
const POUR_GUARD_ROUNDS: usize = 8;
/// [`spare_held_pours`] stops after this many rounds in a row kept nothing.
const POUR_GUARD_STALE: usize = 2;

/// A run that routes some nets lays tracks across the pours of nets it holds (planning
/// does not count pours on routable layers: routing cuts them), and nothing may add copper
/// to a held net. Where the routed copper cuts a held pour into more islands than it had,
/// the copper that does it is found (`HeldPours::cutting`), and the pour cells it takes and
/// the pieces it cuts off join a [`crate::held::PourGuard`] that prices moves over them
/// (`prefs::held_pour`). Each round then routes the culprit nets again together on the
/// board as kept (the rest of it fixed); if that does not help, the whole run is routed
/// again from `start` with every routed net priced, so they settle round those necks
/// together, by another way or under on another layer. Rounds repeat with the culprits of
/// the last try added, until nothing is cut, the guard stops growing, or
/// [`POUR_GUARD_STALE`] rounds in a row keep nothing. A try is kept only if the held nets
/// have fewer islands in all (the board fewer open connections) and the routed nets lose
/// nothing (open connections; for a whole run, failed jobs and coupled pairs too).
fn spare_held_pours(
    board: &mut Board,
    start: &Board,
    opts: &RouteOptions,
    watch: &crate::held::HeldPours,
    mut report: RouteReport,
) -> RouteReport {
    let t0 = std::time::Instant::now();
    let routed: Vec<NetId> = opts.nets.clone().unwrap_or_default();
    let mut cuts = watch.cuts(board);
    let first: usize = cuts.iter().sum();
    let mut quality = routed_quality(board, &routed, &report);
    let mut guard = crate::held::PourGuard::default();
    let mut probe = (board.clone(), cuts.clone());
    let (mut rounds, mut kept, mut stale) = (0, 0, 0);
    let mut culprits: Vec<NetId> = Vec::new();
    while cuts.iter().sum::<usize>() > 0 && rounds < POUR_GUARD_ROUNDS {
        rounds += 1;
        culprits.clear();
        let mut added = 0;
        for k in 0..watch.len() {
            if probe.1[k] > 0 {
                let t = std::time::Instant::now();
                let items = watch.cutting(&probe.0, k);
                if tracing::enabled!(tracing::Level::DEBUG) {
                    let b = &probe.0;
                    let what: Vec<String> = items
                        .iter()
                        .map(|&it| {
                            let net = b.item_net(it).map_or("?", |n| b.net(n).name.as_str());
                            format!("{net}@{}", b.at_mm(b.item_anchor(it)))
                        })
                        .collect();
                    tracing::debug!(
                        held = %b.net(watch.net(k)).name,
                        cut = probe.1[k],
                        ms = t.elapsed().as_secs_f64() * 1e3,
                        "held pours: cut by {}",
                        what.join(" ")
                    );
                }
                added += watch.guard(&probe.0, k, &items, &mut guard);
                for &it in &items {
                    if let Some(n) = probe.0.item_net(it)
                        && !culprits.contains(&n)
                    {
                        culprits.push(n);
                    }
                }
            }
        }
        if added == 0 {
            break;
        }
        let guarded = Some(std::sync::Arc::new(guard.clone()));
        // First the culprits alone (on the board as kept, the rest of it fixed): cheap,
        // and enough where another way is free. Pairs and nets with delay or length goals
        // are left to the whole run.
        culprits.retain(|&n| {
            board.diff_pair_of(n).is_none()
                && !board.match_groups.iter().any(|g| g.nets.contains(&n))
                && !board.length_windows.iter().any(|w| w.nets.contains(&n))
        });
        if !culprits.is_empty() {
            let mut trial = board.clone();
            let o = RouteOptions {
                nets: Some(std::mem::take(&mut culprits)),
                remove_existing: true,
                pour_repairs: 0,
                cleanup: false,
                pour_guard: guarded.clone(),
                // A held pour comes before a via budget: under it is the way round.
                via_budgets: false,
                ..opts.clone()
            };
            let _ = route_board_unsealed(&mut trial, &o);
            let tc = watch.cuts(&trial);
            let open = routed_quality(&trial, &routed, &report).0;
            let keep = tc.iter().sum::<usize>() < cuts.iter().sum::<usize>() && open <= quality.0;
            tracing::debug!(
                round = rounds,
                nets = o.nets.as_ref().map_or(0, Vec::len),
                cut_before = cuts.iter().sum::<usize>(),
                cut_after = tc.iter().sum::<usize>(),
                open,
                keep,
                "held pours: culprits rerouted"
            );
            if keep {
                *board = trial;
                cuts = tc;
                quality.0 = open;
                kept += 1;
                stale = 0;
                probe = (board.clone(), cuts.clone());
                continue;
            }
        }
        // Then the whole run again, every routed net priced over the guarded cells.
        let mut trial = start.clone();
        let o = RouteOptions { pour_guard: guarded, ..opts.clone() };
        let r = route_once(&mut trial, &o);
        let tc = watch.cuts(&trial);
        let q = routed_quality(&trial, &routed, &r);
        let fewer = tc.iter().sum::<usize>() < cuts.iter().sum::<usize>();
        let keep = fewer && q.0 <= quality.0 && q.1 <= quality.1 && q.2 >= quality.2;
        tracing::debug!(
            round = rounds,
            guarded = guard.len(),
            cut_before = cuts.iter().sum::<usize>(),
            cut_after = tc.iter().sum::<usize>(),
            open = q.0,
            failed = q.1,
            coupled = q.2,
            keep,
            "held pours: guarded reroute"
        );
        if keep {
            *board = trial.clone();
            report = r;
            cuts = tc.clone();
            quality = q;
            kept += 1;
            stale = 0;
        } else {
            stale += 1;
            if stale >= POUR_GUARD_STALE {
                break;
            }
        }
        probe = (trial, tc);
    }
    if first > 0 {
        let left: usize = cuts.iter().sum();
        let nets: Vec<&str> =
            (0..watch.len()).filter(|&k| cuts[k] > 0).map(|k| board.net(watch.net(k)).name.as_str()).collect();
        tracing::info!(
            phase = "route",
            cut_before = first,
            cut_after = left,
            rounds,
            kept,
            elapsed_ms = t0.elapsed().as_secs_f64() * 1e3,
            "held pours spared{}",
            if nets.is_empty() { String::new() } else { format!(" (still cut: {})", nets.join(", ")) }
        );
    }
    report
}

/// What a reroute may not lose: (open connections of the routed nets, failed jobs,
/// coupled pairs).
fn routed_quality(board: &Board, routed: &[NetId], report: &RouteReport) -> (usize, usize, usize) {
    let open = routed
        .iter()
        .map(|&n| router_core::connectivity::islands(board, &crate::held::net_items(board, n)).len().saturating_sub(1))
        .sum();
    (open, report.failed.len(), report.pairs.iter().filter(|p| p.coupled).count())
}

/// A net with a pour on a routable layer and no plane is fed by that pour: its
/// connections are planned on the pours as poured (`connectivity::net_islands`), so only
/// what no pour reaches gets a track, rather than a tree of tracks between pads the pour
/// already joins (thin, since full width rarely fits, and a rail carrying amps belongs in
/// copper area: the board checker's `RAIL_DISTRIBUTION`, a current path judged by
/// max-flow through pours). What later routes cut is reconnected by the pour repair.
/// Ground is not: its pours on signal layers are return copper the signals cut, and its
/// pads drop to the reference plane by vias of their own. Nor is a net with a plane
/// layer (an area off the routable layers): the plane carries it, its pads drop to it.
/// Any other net the design gives a pour is taken to be distributed by it, whatever its
/// name (rail names do not always say so, nor do hierarchical names such as `/sheet/VIN`).
fn pour_fed(board: &Board, net: NetId) -> bool {
    let routable = board.stackup().routable();
    board.net(net).kind != router_core::board::NetKind::Ground
        && board.zones().any(|(_, z)| z.net == net && routable.contains(z.layer))
        && board.areas_of(net).iter().all(|a| routable.contains(a.layer))
}

/// Layout rules 6, 11, 12 and 13 after negotiation: each plain net (no delay, length,
/// pair or return path to keep, no copper areas) with a `Hairpin`, `BranchOffPad`,
/// `PowerBranch` or `ViaBudget` warning is routed again alone, with everything else
/// fixed. Kept only if the net is as connected (with pours and on copper alone), those
/// warnings of the net go down (no other net's go up), the board's `FabEdgeClearance` and
/// `AntipadWeb` counts do not grow, and it has no more vias and at most 10 % (plus 1 mm)
/// more copper. Everything else is hard, so what it commits is as clean as the router's own.
/// With `RouteOptions::via_budgets` (opt-in) nets are picked and judged by the board
/// checker's via budget, each reroute searches within it where a path does
/// (`via_budget_cap`), and a reroute is never kept where it cuts another net's pour into
/// more pieces ([`pours_whole`]) or starves more thermal pads.
pub fn cleanup_reroute(board: &mut Board, opts: &RouteOptions) -> usize {
    // Pours are judged on every try, most of them as they were: remembered (no pad,
    // keepout, zone or rule changes in there).
    router_core::memo::with_memo(|| cleanup_pass(board, opts, opts.via_budgets, Pass::Cleanup))
}

/// The via budget's own cleanup pass (`RouteOptions::cleanup_via_budgets`, default), run
/// once routing is settled (after the held-pour sparing): each plain net over the board
/// checker's via budget (`drc::layout::via_budget`) is routed again alone within it, kept
/// on [`cleanup_reroute`]'s terms with the checker's count, and never where it cuts
/// another net's pour, held or not, into more pieces ([`pours_whole`]) or leaves more
/// thermal pads starved of spokes (`drc::starved_thermals`), more pour warnings near it
/// ([`more_pour_warnings`]) or more jogs and extra bends on it or its neighbours
/// ([`more_bends`]). Two rounds: routes within the budget first, then any with fewer
/// vias. Negotiation, the first cleanup and the sparing are untouched, so nothing else
/// moves. With `RouteOptions::budget_ripup`, [`budget_ripup`] follows.
pub fn budget_reroute(board: &mut Board, opts: &RouteOptions) -> usize {
    router_core::memo::with_memo(|| budget_passes(board, opts))
}

/// [`budget_reroute`]'s rounds, pours remembered (`router_core::memo`).
fn budget_passes(board: &mut Board, opts: &RouteOptions) -> usize {
    let mut n = 0;
    // First only routes within the budget (what the checker counts), then any with fewer
    // vias: a net kept still over its budget takes room a later net could have used to
    // get within its own.
    for partial in [false, true] {
        let t0 = Instant::now();
        let k = cleanup_pass(board, opts, true, if partial { Pass::BudgetFewer } else { Pass::BudgetWithin });
        tracing::debug!(target: "via_budget", partial, kept = k, ms = t0.elapsed().as_secs_f64() * 1e3, "via budget round");
        n += k;
    }
    n + if opts.budget_ripup { budget_ripup(board, opts) } else { 0 }
}

/// Which nets [`cleanup_pass`] routes again, and what it keeps.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Pass {
    /// Nets with a warning it fixes, kept with fewer warnings.
    Cleanup,
    /// Nets over their via budget, kept only within it.
    BudgetWithin,
    /// Nets over their via budget, kept with fewer vias (within it or not).
    BudgetFewer,
}

/// Most other nets [`budget_ripup`] may route again to make room for one net.
const RIPUP_MAX_BLOCKERS: usize = 4;

/// A net [`budget_ripup`] may move: a plain low-speed signal of the run (it has a via
/// budget: no supply, rail, pair or delay / impedance / length goal), no copper areas, no
/// match group or length window, with router copper of its own.
pub(crate) fn ripup_movable(board: &Board, opts: &RouteOptions, net: NetId) -> bool {
    opts.nets.as_ref().is_none_or(|s| s.contains(&net))
        && router_core::drc::layout::via_budget(board, net).is_some()
        && board.areas_of(net).is_empty()
        && !board.match_groups.iter().any(|g| g.nets.contains(&net) || g.reference == Some(net))
        && !board.length_windows.iter().any(|w| w.nets.contains(&net))
        && board.tracks().any(|(_, t)| t.net == net && t.fixed == FixedState::Unfixed)
}

/// Removes the router (`Unfixed`) copper of `nets`.
pub(crate) fn strip_unfixed(board: &mut Board, nets: &BTreeSet<NetId>) {
    let tracks: Vec<_> = board
        .tracks()
        .filter(|(_, t)| t.fixed == FixedState::Unfixed && nets.contains(&t.net))
        .map(|(id, _)| id)
        .collect();
    let vias: Vec<_> = board
        .vias()
        .filter(|(_, v)| v.fixed == FixedState::Unfixed && nets.contains(&v.net))
        .map(|(id, _)| id)
        .collect();
    for id in tracks {
        board.remove_track(id);
    }
    for id in vias {
        board.remove_via(id);
    }
}

/// The nets whose copper on `board` the router copper of `net` on `other` would clash
/// with (clearance, hole clearance, hole to hole), `net`'s own copper on `board` left out.
pub(crate) fn clashing_nets(board: &Board, other: &Board, net: NetId) -> BTreeSet<NetId> {
    use router_core::board::ProbeKind;
    let mut out = BTreeSet::new();
    let mut add = |b: &Board, items: Vec<ItemRef>| {
        out.extend(items.into_iter().filter_map(|it| b.item_net(it)).filter(|&n| n != net));
    };
    for (_, t) in other.tracks().filter(|(_, t)| t.net == net && t.fixed == FixedState::Unfixed) {
        add(board, board.clearance_conflicts(&t.shape(), t.layer, Some(net), ProbeKind::Track));
    }
    for (_, v) in other.vias().filter(|(_, v)| v.net == net && v.fixed == FixedState::Unfixed) {
        for (l, sh) in &v.shapes {
            add(board, board.clearance_conflicts(sh, *l, Some(net), ProbeKind::Via));
        }
        if let Some(d) = v.drill {
            for l in v.layers.iter() {
                add(board, board.hole_copper_conflicts(v.position, d, l, Some(net)));
            }
            add(board, board.hole_conflicts(v.position, d, v.layers, None));
        }
    }
    out
}

/// Nets still over the board checker's via budget after [`budget_reroute`]'s own pass
/// are usually walled in by other nets' routes, not by fixed copper. Each such net
/// ([`ripup_movable`]) is routed alone, within its budget, on a copy of the board without
/// any movable net's router copper; the movable nets that route then clashes with (at
/// most [`RIPUP_MAX_BLOCKERS`]) are the blockers. Two tries, on copies of the board
/// without the net's and the blockers' router copper: the net within its budget first
/// and the blockers round it (negotiating together, each within its own budget where a
/// path keeps it, chained where daisy-chainable); else all of them negotiated together.
/// The first try that passes [`RipupJudge::why`] is kept. Each outcome is logged (target
/// `via_budget`).
fn budget_ripup(board: &mut Board, opts: &RouteOptions) -> usize {
    use router_core::drc::layout;
    let mut targets: Vec<(NetId, usize)> = layout::via_budget_rules(board)
        .iter()
        .filter_map(|v| board.item_net(v.a))
        .collect::<BTreeSet<_>>()
        .into_iter()
        .filter(|&n| ripup_movable(board, opts, n))
        .map(|n| (n, via_overrun(board, n)))
        .collect();
    targets.sort_by_key(|&(n, k)| (k, board.net(n).name.clone()));
    if targets.is_empty() {
        return 0;
    }
    let sub = |nets: Vec<NetId>| RouteOptions {
        nets: Some(nets),
        remove_existing: true,
        delay_detours: false,
        pour_repairs: 0,
        decap_drops: false,
        cleanup: false,
        daisy_chains: false,
        plan_daisy: true,
        via_budgets: true,
        via_budget_cap: true,
        ..opts.clone()
    };
    let mut judge = RipupJudge::new(board);
    let mut done = 0;
    for (net, _) in targets {
        let before_over = via_overrun(board, net);
        if before_over == 0 || !ripup_movable(board, opts, net) {
            continue;
        }
        let t0 = Instant::now();
        let movable: BTreeSet<NetId> =
            board.nets().map(|(id, _)| id).filter(|&n| n != net && ripup_movable(board, opts, n)).collect();
        // The net alone, every movable net's router copper gone.
        let mut free = board.clone();
        strip_unfixed(&mut free, &movable);
        let rep = route_board_unsealed(&mut free, &sub(vec![net]));
        let mut blockers: BTreeSet<NetId> = BTreeSet::new();
        let mut kept: Option<(Board, &str)> = None;
        let mut whys: Vec<String> = Vec::new();
        if !rep.failed.is_empty() {
            whys.push("does not route with movable nets cleared".into());
        } else if via_overrun(&free, net) >= before_over {
            whys.push("over budget with movable nets cleared".into());
        } else {
            let mut base = board.clone();
            strip_unfixed(&mut base, &BTreeSet::from([net]));
            blockers = clashing_nets(&base, &free, net);
            if blockers.is_empty() {
                whys.push("no blockers".into());
            } else if blockers.iter().any(|n| !movable.contains(n)) {
                whys.push("blocked by fixed copper".into());
            } else if blockers.len() > RIPUP_MAX_BLOCKERS {
                whys.push("too many blockers".into());
            } else {
                let mut touched = blockers.clone();
                touched.insert(net);
                let mut cleared = board.clone();
                strip_unfixed(&mut cleared, &touched);
                for how in ["net first", "together"] {
                    let mut t = cleared.clone();
                    let routed = if how == "net first" {
                        let r1 = route_board_unsealed(&mut t, &sub(vec![net]));
                        if !r1.failed.is_empty() || via_overrun(&t, net) >= before_over {
                            Err("net not within budget with blockers cleared")
                        } else if !route_board_unsealed(&mut t, &sub(blockers.iter().copied().collect()))
                            .failed
                            .is_empty()
                        {
                            Err("blockers did not route again")
                        } else {
                            Ok(())
                        }
                    } else if !route_board_unsealed(&mut t, &sub(touched.iter().copied().collect())).failed.is_empty() {
                        Err("did not route")
                    } else {
                        Ok(())
                    };
                    let why = match routed {
                        Err(w) => w,
                        Ok(()) => judge.why(board, &t, &touched, opts),
                    };
                    if why.is_empty() {
                        kept = Some((t, how));
                        break;
                    }
                    whys.push(format!("{how}: {why}"));
                }
            }
        }
        let names: Vec<&str> = blockers.iter().map(|&n| board.net(n).name.as_str()).collect();
        tracing::debug!(
            target: "via_budget",
            net = %board.net(net).name,
            over = before_over,
            over_after = kept.as_ref().map_or(before_over, |(t, _)| via_overrun(t, net)),
            blockers = %names.join(" "),
            ms = t0.elapsed().as_secs_f64() * 1e3,
            kept = kept.as_ref().map_or("", |k| k.1),
            why = %whys.join("; "),
            "via budget rip-up"
        );
        if let Some((t, _)) = kept {
            judge = RipupJudge::new(&t);
            *board = t;
            done += 1;
        }
    }
    done
}

/// Vias of `net` past its via budget (`drc::layout::via_budget`; 0 without one).
fn via_overrun(board: &Board, net: NetId) -> usize {
    router_core::drc::layout::via_budget(board, net)
        .map_or(0, |k| board.vias().filter(|(_, v)| v.net == net).count().saturating_sub(k))
}

/// What [`budget_ripup`] may not make worse, taken on the board as kept.
struct RipupJudge {
    shapes: BTreeMap<(NetId, router_core::drc::ViolationKind), usize>,
    guard: (usize, usize),
    open: usize,
    starved: usize,
}

impl RipupJudge {
    fn new(board: &Board) -> Self {
        Self {
            shapes: Self::shapes(board),
            guard: Self::guard(board),
            open: router_core::connectivity::ratsnest(board).airwires.len(),
            starved: router_core::drc::starved_thermals(board).len(),
        }
    }

    /// Shape warnings per (net, kind) (`route_shape_rules`), via budgets left out.
    fn shapes(b: &Board) -> BTreeMap<(NetId, router_core::drc::ViolationKind), usize> {
        let mut m = BTreeMap::new();
        for v in router_core::drc::layout::route_shape_rules(b) {
            if v.kind != router_core::drc::ViolationKind::ViaBudget
                && let Some(n) = b.item_net(v.a)
            {
                *m.entry((n, v.kind)).or_default() += 1;
            }
        }
        m
    }

    /// Board-wide advice the shape rules do not see: copper nearer the edge than fabs
    /// like, and plane webs between antipads.
    fn guard(b: &Board) -> (usize, usize) {
        (router_core::drc::fab_edge_clearances(b).len(), router_core::drc::antipad_webs(b).len())
    }

    /// `true` if `b` has more `FabEdgeClearance` or `AntipadWeb` advice.
    fn guard_up(&self, b: &Board) -> bool {
        let g = Self::guard(b);
        g.0 > self.guard.0 || g.1 > self.guard.1
    }

    /// Why `trial` (`touched` nets routed again on `board`) is not kept; empty if it is.
    /// Kept only if the touched nets are over their via budgets by fewer vias in all and
    /// none by more, have fewer vias and at most the budget pass's copper allowance (10 %
    /// plus 1 mm, plus [`BUDGET_VIA_LENGTH`] per via saved), each is as connected (with
    /// pours and on copper alone) with no more strict tees or topology warnings, no net's
    /// shape warning (`route_shape_rules`, per kind) goes up, the board's
    /// `FabEdgeClearance` / `AntipadWeb` counts, open connections and starved thermal pads
    /// do not grow, no other net's pour is cut into more pieces ([`pours_whole`]) nor
    /// gets more pour warnings near the changed copper ([`more_pour_warnings`]), and the
    /// touched nets and their neighbours have no more jogs or extra bends ([`more_bends`]).
    fn why(&self, board: &Board, trial: &Board, touched: &BTreeSet<NetId>, opts: &RouteOptions) -> &'static str {
        use router_core::drc::layout;
        let copper = |b: &Board| {
            let len: f64 = b
                .tracks()
                .filter(|(_, t)| touched.contains(&t.net) && t.fixed == FixedState::Unfixed)
                .map(|(_, t)| t.seg.length())
                .sum();
            let vias = b.vias().filter(|(_, v)| touched.contains(&v.net) && v.fixed == FixedState::Unfixed).count();
            (len, vias)
        };
        let over_before: usize = touched.iter().map(|&n| via_overrun(board, n)).sum();
        let over_after: usize = touched.iter().map(|&n| via_overrun(trial, n)).sum();
        let (len, vias) = copper(board);
        let (nlen, nvias) = copper(trial);
        let islands =
            |b: &Board, n: NetId| (crate::optimize::islands_of(b, n), crate::optimize::copper_islands_of(b, n));
        if over_after >= over_before || touched.iter().any(|&n| via_overrun(trial, n) > via_overrun(board, n)) {
            "not fewer vias over budget"
        } else if nvias >= vias {
            "no fewer vias"
        } else if nlen > 1.1 * len + 1e6 + BUDGET_VIA_LENGTH * (vias - nvias) as f64 {
            "too much copper"
        } else if touched.iter().any(|&n| islands(trial, n) > islands(board, n)) {
            "less connected"
        } else if touched.iter().any(|&n| {
            layout::net_strict_tees(trial, n).len() > layout::net_strict_tees(board, n).len()
                || layout::net_topology_rules(trial, n).len() > layout::net_topology_rules(board, n).len()
        }) {
            "strict tees or topology warnings up"
        } else if Self::shapes(trial).iter().any(|(k, &v)| v > self.shapes.get(k).copied().unwrap_or(0)) {
            "shape warnings up"
        } else if self.guard_up(trial) {
            "edge or antipad advice up"
        } else if touched.iter().any(|&n| !pours_whole(board, trial, n)) {
            "cuts a pour"
        } else if router_core::connectivity::ratsnest(trial).airwires.len() > self.open {
            "board more open"
        } else if router_core::drc::starved_thermals(trial).len() > self.starved {
            "starves a thermal"
        } else if more_pour_warnings(board, trial, touched) {
            "pour warnings up"
        } else if more_bends(board, trial, touched, opts, 0) {
            "more jogs or extra bends"
        } else {
            ""
        }
    }
}

/// [`cleanup_reroute`] judging via budgets as the board checker does (`checker`, which
/// also searches within them and keeps every pour whole), on the nets over their via
/// budget only (`Pass::BudgetWithin` / `BudgetFewer`, which also refuse a route leaving
/// more pour warnings near it, [`more_pour_warnings`], or more jogs or extra bends on it
/// or its neighbours, [`more_bends`]) or on every net with a warning it fixes.
fn cleanup_pass(board: &mut Board, opts: &RouteOptions, checker: bool, pass: Pass) -> usize {
    let only_budget = pass != Pass::Cleanup;
    use router_core::drc::{ViolationKind as K, layout};
    let per_net = |b: &Board| {
        let mut m: BTreeMap<NetId, usize> = BTreeMap::new();
        // The router judges via budgets per piece of copper; with budgets on as the
        // board checker counts them (`layout::via_budget`), which it then keeps.
        let shapes = layout::route_shape_rules(b).into_iter().filter(|v| !checker || v.kind != K::ViaBudget);
        let budgets = if checker { layout::via_budget_rules(b) } else { Vec::new() };
        for v in shapes.chain(budgets) {
            if matches!(v.kind, K::Hairpin | K::BranchOffPad | K::PowerBranch | K::ViaBudget)
                && let Some(n) = b.item_net(v.a)
            {
                *m.entry(n).or_default() += 1;
            }
        }
        m
    };
    let copper = |b: &Board, net: NetId| {
        let len: f64 = b
            .tracks()
            .filter(|(_, t)| t.net == net && t.fixed == FixedState::Unfixed)
            .map(|(_, t)| t.seg.length())
            .sum();
        let vias = b.vias().filter(|(_, v)| v.net == net && v.fixed == FixedState::Unfixed).count();
        (len, vias)
    };
    let mut warned: Vec<(NetId, usize)> = per_net(board)
        .into_iter()
        .filter(|&(n, _)| {
            opts.nets.as_ref().is_none_or(|s| s.contains(&n))
                // Match-group members too: the tuner sets their delay afterwards, with
                // tagged meanders rather than zig-zags in the route. Not pairs (coupled
                // geometry) or length windows (measured before tuning).
                && !board.length_windows.iter().any(|w| w.nets.contains(&n))
                && board.diff_pair_of(n).is_none()
                && board.areas_of(n).is_empty()
                && board.tracks().any(|(_, t)| t.net == n && t.fixed == FixedState::Unfixed)
        })
        .collect();
    if only_budget {
        let over: BTreeSet<NetId> =
            layout::via_budget_rules(board).iter().filter_map(|v| board.item_net(v.a)).collect();
        warned.retain(|(n, _)| over.contains(n));
    }
    warned.sort_by_key(|&(n, k)| (std::cmp::Reverse(k), board.net(n).name.clone()));
    let mut done = 0;
    let mut cur = per_net(board);
    // Board-wide advice the shape rules do not see: copper nearer the edge than fabs
    // like, and plane webs between antipads; neither may grow.
    let guard = |b: &Board| (router_core::drc::fab_edge_clearances(b).len(), router_core::drc::antipad_webs(b).len());
    let mut cur_guard = guard(board);
    // Delay: a match-group member's reroute (which may drop a detour) is kept only if the
    // board, tuned on a copy, ends no further outside tolerance.
    let has_groups = !board.match_groups.is_empty();
    let tuned_outside_now = |b: &Board| -> f64 {
        let mut c = b.clone();
        let r =
            crate::tune::tune_match_groups(&mut c, &crate::tune::TuneOptions { snap: opts.snap, ..Default::default() });
        r.groups
            .iter()
            .flat_map(|g| g.nets.iter().map(move |n| ((g.target_ps - n.after_ps).abs() - g.tolerance_ps).max(0.0)))
            .sum()
    };
    let mut cur_outside: Option<f64> = None;
    let mut cur_starved: Option<usize> = None;
    for (net, _) in warned {
        let before = cur.get(&net).copied().unwrap_or(0);
        if before == 0 {
            continue;
        }
        let t0 = Instant::now();
        let islands = (crate::optimize::islands_of(board, net), crate::optimize::copper_islands_of(board, net));
        let (len, vias) = copper(board, net);
        let mut scratch = board.clone();
        let sub = RouteOptions {
            nets: Some(vec![net]),
            remove_existing: true,
            delay_detours: false,
            pour_repairs: 0,
            decap_drops: false,
            cleanup: false,
            // The net's via budget (`cleanup_via_budgets`, `--via-budgets`), searched
            // within where a path keeps it.
            via_budgets: checker,
            via_budget_cap: checker,
            ..opts.clone()
        };
        let rep = route_board_unsealed(&mut scratch, &sub);
        let route_ms = t0.elapsed().as_secs_f64() * 1e3;
        let (nlen, nvias) = copper(&scratch, net);
        let next = per_net(&scratch);
        let after = next.get(&net).copied().unwrap_or(0);
        // The net's warnings other than its via budget: the second round's equal count
        // stands for a net still over its budget, never for one that traded its
        // `ViaBudget` warning for a shape warning (a branch off a pad).
        let shape_up = || {
            let shape = |b: &Board| {
                layout::route_shape_rules(b)
                    .into_iter()
                    .filter(|v| {
                        matches!(v.kind, K::Hairpin | K::BranchOffPad | K::PowerBranch) && b.item_net(v.a) == Some(net)
                    })
                    .count()
            };
            shape(&scratch) > shape(board)
        };
        let next_guard = guard(&scratch);
        let member = has_groups && board.match_groups.iter().any(|g| g.nets.contains(&net) || g.reference == Some(net));
        // The budget pass may spend some length on each via it saves.
        let allowance =
            1.1 * len + 1e6 + if only_budget { BUDGET_VIA_LENGTH * vias.saturating_sub(nvias) as f64 } else { 0.0 };
        let why = if !rep.failed.is_empty() {
            "did not route"
        } else if only_budget && nvias >= vias {
            "no path with fewer vias"
        } else if after > before || (after == before && (pass != Pass::BudgetFewer || shape_up())) {
            // The budget pass's second round also keeps a route with fewer vias that is
            // still over the budget: less layer hopping.
            "warnings not down"
        } else if pass == Pass::BudgetWithin && via_overrun(&scratch, net) > 0 {
            // The first round keeps only routes within the budget: fewer of the net's
            // other warnings (a hairpin gone) do not make one still over it count.
            "still over budget"
        } else if !next.iter().all(|(n, &k)| *n == net || k <= cur.get(n).copied().unwrap_or(0)) {
            "another net's warnings up"
        } else if next_guard.0 > cur_guard.0 || next_guard.1 > cur_guard.1 {
            "edge or antipad advice up"
        } else if nvias > vias {
            "more vias"
        } else if !member && nlen > allowance {
            "too much copper"
        } else if (crate::optimize::islands_of(&scratch, net), crate::optimize::copper_islands_of(&scratch, net))
            > islands
        {
            "less connected"
        } else if member && {
            let before = *cur_outside.get_or_insert_with(|| tuned_outside_now(board));
            let after = tuned_outside_now(&scratch);
            let ok = after <= before + 1e-6;
            if ok {
                cur_outside = Some(after);
            }
            !ok
        } {
            "delay further outside tolerance"
        } else if checker && !pours_whole(board, &scratch, net) {
            "cuts a pour"
        } else if checker && {
            // Nor starves a thermal pad of the spokes its pour reaches it by.
            let before = *cur_starved.get_or_insert_with(|| router_core::drc::starved_thermals(board).len());
            let after = router_core::drc::starved_thermals(&scratch).len();
            let ok = after <= before;
            if ok {
                cur_starved = Some(after);
            }
            !ok
        } {
            "starves a thermal"
        } else if only_budget && more_pour_warnings(board, &scratch, &BTreeSet::from([net])) {
            "pour warnings up"
        } else if only_budget
            && more_bends(board, &scratch, &BTreeSet::from([net]), opts, usize::from(pass == Pass::BudgetWithin))
        {
            // A detour saving vias must not leave bends the optimiser cannot take out,
            // on the net or on the nets beside its changed copper; a net brought within
            // its budget may trade its `ViaBudget` warning for one of them.
            "more jogs or extra bends"
        } else {
            ""
        };
        if only_budget {
            tracing::debug!(
                target: "via_budget",
                net = %board.net(net).name,
                vias,
                new_vias = nvias,
                len_mm = len / 1e6,
                new_len_mm = nlen / 1e6,
                kept = why.is_empty(),
                route_ms,
                judge_ms = t0.elapsed().as_secs_f64() * 1e3 - route_ms,
                why,
                "via budget reroute"
            );
        }
        if why.is_empty() {
            *board = scratch;
            cur = next;
            cur_guard = next_guard;
            done += 1;
        }
    }
    done
}

/// How far from a rerouted net's changed copper another net counts as its neighbour in
/// [`more_bends`].
const BENDS_REACH: Coord = 300 * UM;

/// Router copper of `nets` on one board and not on the other, both ways: (layer, box
/// grown by `grow` and the track's width) per track or via pad.
fn changed_copper(before: &Board, after: &Board, nets: &BTreeSet<NetId>, grow: Coord) -> Vec<(LayerId, Rect)> {
    type Key = (LayerId, Point, Point, Coord);
    let tracks = |b: &Board| -> BTreeSet<Key> {
        b.tracks()
            .filter(|(_, t)| nets.contains(&t.net) && t.fixed == FixedState::Unfixed)
            .map(|(_, t)| (t.layer, t.seg.a, t.seg.b, t.width))
            .collect()
    };
    let vias = |b: &Board| -> BTreeSet<(Point, Vec<LayerId>)> {
        b.vias()
            .filter(|(_, v)| nets.contains(&v.net) && v.fixed == FixedState::Unfixed)
            .map(|(_, v)| (v.position, v.layers.iter().collect()))
            .collect()
    };
    let (t0, t1) = (tracks(before), tracks(after));
    let (v0, v1) = (vias(before), vias(after));
    let mut out: Vec<(LayerId, Rect)> =
        t0.symmetric_difference(&t1).map(|&(l, a, b, w)| (l, Rect::new(a, b).inflate(w + grow))).collect();
    for (p, layers) in v0.symmetric_difference(&v1) {
        out.extend(layers.iter().map(|&l| (l, Rect::from_center(*p, grow + MM / 2, grow + MM / 2))));
    }
    out
}

/// `true` if `after` (the `nets` routed again on `before`) leaves more `Jogs` and
/// `ExtraBends` warnings ([`bends_of`]) on those nets (past `allow`), or any more on
/// the plain nets of the run with router copper within [`BENDS_REACH`] of their changed
/// copper: the optimiser reshapes a neighbour by the room it is left, and a reroute that
/// saves vias must not leave a jog or bend the optimiser makes beside it.
fn more_bends(before: &Board, after: &Board, nets: &BTreeSet<NetId>, opts: &RouteOptions, allow: usize) -> bool {
    let near = changed_copper(before, after, nets, BENDS_REACH);
    let mut judged = nets.clone();
    for b in [before, after] {
        for (_, t) in b.tracks() {
            if t.fixed == FixedState::Unfixed
                && !judged.contains(&t.net)
                && opts.nets.as_ref().is_none_or(|s| s.contains(&t.net))
                && near.iter().any(|(l, r)| *l == t.layer && Rect::new(t.seg.a, t.seg.b).intersects(r))
            {
                judged.insert(t.net);
            }
        }
    }
    let judged: Vec<NetId> = judged.into_iter().collect();
    let split = |b: &Board| {
        let per = bends_of(b, &judged, opts.snap);
        let own: usize = judged.iter().zip(&per).filter(|(n, _)| nets.contains(n)).map(|(_, k)| k).sum();
        (own, per.iter().sum::<usize>() - own)
    };
    let ((own0, near0), (own1, near1)) = router_core::memo::join(|| split(before), || split(after));
    own1 > own0 + allow || near1 > near0
}

/// `true` if `after` (the `nets` routed again on `before`) has more pour warnings
/// (`PourSliver`, and `PourEdgeWrap` at vias of `nets`: `drc::layout::pours_near`) on the
/// zones whose outline meets their changed copper ([`changed_copper`]). A `PourEdgeWrap`
/// at another net's via (a ground via a supply pour stands round) is that via's: the
/// routes change it only by where the pour is poured, and a reroute that stops cutting
/// a pour lets a piece the refill removed stand round the ground vias in it again.
fn more_pour_warnings(before: &Board, after: &Board, nets: &BTreeSet<NetId>) -> bool {
    use router_core::drc::ViolationKind as K;
    let mut by_layer: BTreeMap<LayerId, Rect> = BTreeMap::new();
    for (l, r) in changed_copper(before, after, nets, 0) {
        by_layer.entry(l).and_modify(|u| *u = u.union(&r)).or_insert(r);
    }
    let count = |b: &Board| -> usize {
        by_layer
            .iter()
            .flat_map(|(&l, &r)| router_core::drc::layout::pours_near(b, l, r))
            .filter(|v| v.kind != K::PourEdgeWrap || b.item_net(v.a).is_some_and(|n| nets.contains(&n)))
            .count()
    };
    !by_layer.is_empty() && count(after) > count(before)
}

/// `Jogs` and `ExtraBends` warnings of each of `nets` once the optimiser's shape passes
/// have run on them (tidy, `optimize::straighten`, dejog, mitre, dejog), on a copy of
/// `board`: what DRC will finally report of their bends.
fn bends_of(board: &Board, nets: &[NetId], snap: Coord) -> Vec<usize> {
    use router_core::drc::{ViolationKind as K, layout};
    let mut b = board.clone();
    let snap = snap.max(1);
    crate::optimize::tidy(&mut b, nets);
    crate::optimize::straighten(&mut b, nets, snap);
    crate::optimize::dejog(&mut b, nets, snap);
    crate::optimize::mitre(&mut b, nets, snap);
    crate::optimize::dejog(&mut b, nets, snap);
    nets.iter()
        .zip(layout::nets_chain_rules(&b, nets))
        .map(|(&n, chains)| {
            layout::net_review_rules(&b, n).iter().filter(|v| v.kind == K::Jogs).count()
                + chains.iter().filter(|v| v.kind == K::ExtraBends).count()
        })
        .collect()
}

/// `true` if `net`'s router copper on `after` leaves every other net whose zones it
/// lies over (bounding boxes, per layer) in no more islands than on `before`, pours
/// included (`connectivity::net_islands`): a reroute that saves a via or a bend never
/// cuts a pour apart, held or not.
pub(crate) fn pours_whole(before: &Board, after: &Board, net: NetId) -> bool {
    pours_whole_as(|z| crate::optimize::islands_of(before, z), after, net)
}

/// [`pours_whole`] with the islands each net had given by `before`.
pub(crate) fn pours_whole_as(mut before: impl FnMut(NetId) -> usize, after: &Board, net: NetId) -> bool {
    let mut near: Vec<(LayerId, router_core::Rect)> = after
        .tracks()
        .filter(|(_, t)| t.net == net && t.fixed == FixedState::Unfixed)
        .map(|(_, t)| (t.layer, Rect::new(t.seg.a, t.seg.b).inflate(t.width)))
        .collect();
    for (_, v) in after.vias().filter(|(_, v)| v.net == net && v.fixed == FixedState::Unfixed) {
        let r = Rect::from_center(v.position, 1, 1);
        near.extend(v.shapes.iter().map(|(l, s)| (*l, s.bbox().union(&r))));
    }
    let mut nets: BTreeSet<NetId> = BTreeSet::new();
    for (_, z) in after.zones() {
        if z.net != net && near.iter().any(|(l, r)| *l == z.layer && z.outline.bbox().intersects(r)) {
            nets.insert(z.net);
        }
    }
    nets.into_iter().all(|z| crate::optimize::islands_of(after, z) <= before(z))
}

/// Copper a chain may add over the tree it replaces: this fraction of the net's routed
/// length, plus [`CHAIN_EXTRA_NM`].
const CHAIN_EXTRA_FRAC: f64 = 0.5;
/// See [`CHAIN_EXTRA_FRAC`].
const CHAIN_EXTRA_NM: f64 = 2_000_000.0;

/// The board checker's strict tee rule (`drc::layout::strict_tees`): a plain signal net is
/// a daisy chain, each pad and via entered and left once. Negotiation joins a net's
/// islands by a spanning tree, so a pad (or a via two connections share) can end up with
/// three track ends. After routing, each daisy-chainable net (`access::daisy_chainable`,
/// three pads or more, in the run) with a `StrictTee` warning is routed again alone on the
/// finished board, everything else fixed, its islands joined as one open chain
/// (`access::chain_order`). Kept only if the net's `StrictTee` warnings go down (counted
/// on the routes as laid: judging them after a trial `trim_anchor_stubs` was ten times
/// slower and kept no more chains on a real board), no shape warning of
/// any net goes up (`route_shape_rules` per net and kind, the net's topology rules), the
/// board's `FabEdgeClearance` / `AntipadWeb` counts and held pours' cuts do not grow,
/// the net is as connected (with pours and on copper alone) and the board has no more
/// open connections, with at most [`CHAIN_EXTRA_FRAC`] (plus [`CHAIN_EXTRA_NM`]) more
/// copper (a chain is longer than the tree it replaces) and no more vias, unless one
/// more per tee removed and the net within the checker's via budget
/// (`layout::via_budget`). Where the chain does not route, or is not better, the tree
/// stays.
pub fn chain_reroute(board: &mut Board, opts: &RouteOptions, watch: Option<&crate::held::HeldPours>) -> usize {
    router_core::memo::with_memo(|| chain_passes(board, opts, watch))
}

/// [`chain_reroute`] with pours remembered (`router_core::memo`).
fn chain_passes(board: &mut Board, opts: &RouteOptions, watch: Option<&crate::held::HeldPours>) -> usize {
    use router_core::drc::{ViolationKind as K, layout};
    let candidates: Vec<NetId> = board
        .nets()
        .filter(|(id, n)| {
            n.pads.len() >= 3
                && opts.nets.as_ref().is_none_or(|s| s.contains(id))
                && crate::access::daisy_chainable(board, *id)
                && board.tracks().any(|(_, t)| t.net == *id && t.fixed == FixedState::Unfixed)
        })
        .map(|(id, _)| id)
        .collect();
    if candidates.is_empty() {
        return 0;
    }
    let mut warned: Vec<(NetId, usize)> =
        candidates.into_iter().map(|n| (n, layout::net_strict_tees(board, n).len())).filter(|&(_, k)| k > 0).collect();
    if warned.is_empty() {
        return 0;
    }
    warned.sort_by_key(|&(n, k)| (std::cmp::Reverse(k), board.net(n).name.clone()));
    let shapes = |b: &Board| {
        let mut m: BTreeMap<(NetId, K), usize> = BTreeMap::new();
        for v in layout::route_shape_rules(b) {
            if let Some(n) = b.item_net(v.a) {
                *m.entry((n, v.kind)).or_default() += 1;
            }
        }
        m
    };
    let copper = |b: &Board, net: NetId| {
        let len: f64 = b
            .tracks()
            .filter(|(_, t)| t.net == net && t.fixed == FixedState::Unfixed)
            .map(|(_, t)| t.seg.length())
            .sum();
        let vias = b.vias().filter(|(_, v)| v.net == net && v.fixed == FixedState::Unfixed).count();
        (len, vias)
    };
    let guard = |b: &Board| (router_core::drc::fab_edge_clearances(b).len(), router_core::drc::antipad_webs(b).len());
    let mut cur = shapes(board);
    let mut cur_guard = guard(board);
    let mut cur_cuts: Option<usize> = watch.map(|w| w.cuts(board).iter().sum());
    let mut cur_open: Option<usize> = None;
    let mut done = 0;
    for (net, before) in warned {
        let islands = (crate::optimize::islands_of(board, net), crate::optimize::copper_islands_of(board, net));
        let topo = layout::net_topology_rules(board, net).len();
        let (len, vias) = copper(board, net);
        let mut scratch = board.clone();
        let sub = RouteOptions {
            nets: Some(vec![net]),
            remove_existing: true,
            delay_detours: false,
            pour_repairs: 0,
            decap_drops: false,
            cleanup: false,
            daisy_chains: false,
            plan_daisy: true,
            via_budget_cap: opts.via_budgets,
            ..opts.clone()
        };
        let rep = route_board_unsealed(&mut scratch, &sub);
        let after = layout::net_strict_tees(&scratch, net).len();
        let (nlen, nvias) = copper(&scratch, net);
        // A via more per strict tee removed, while the net keeps the board checker's via
        // budget (`layout::via_budget`, over all its vias).
        let all_vias = |b: &Board| b.vias().filter(|(_, v)| v.net == net).count();
        let vias_ok = nvias <= vias
            || (nvias - vias <= before - after.min(before)
                && layout::via_budget(&scratch, net).is_some_and(|k| all_vias(&scratch) <= k));
        let why = if !rep.failed.is_empty() {
            "chain did not route"
        } else if after >= before {
            "no fewer strict tees"
        } else if !vias_ok {
            "more vias"
        } else if nlen > (1.0 + CHAIN_EXTRA_FRAC) * len + CHAIN_EXTRA_NM {
            "too much copper"
        } else if (crate::optimize::islands_of(&scratch, net), crate::optimize::copper_islands_of(&scratch, net))
            > islands
        {
            "less connected"
        } else if layout::net_topology_rules(&scratch, net).len() > topo {
            "topology warnings up"
        } else {
            ""
        };
        let mut next = None;
        let mut next_guard = None;
        let mut next_cuts = None;
        let mut next_open = None;
        let why = if !why.is_empty() {
            why
        } else {
            let m = shapes(&scratch);
            let g = guard(&scratch);
            if m.iter().any(|(k, &v)| v > cur.get(k).copied().unwrap_or(0)) {
                "shape warnings up"
            } else if g.0 > cur_guard.0 || g.1 > cur_guard.1 {
                "edge or antipad advice up"
            } else {
                next = Some(m);
                next_guard = Some(g);
                let cuts = watch.map(|w| w.cuts(&scratch).iter().sum::<usize>());
                if cuts > cur_cuts {
                    "cuts a held pour"
                } else {
                    next_cuts = cuts;
                    let before_open =
                        *cur_open.get_or_insert_with(|| router_core::connectivity::ratsnest(board).airwires.len());
                    let open = router_core::connectivity::ratsnest(&scratch).airwires.len();
                    next_open = Some(open);
                    if open > before_open { "board more open" } else { "" }
                }
            }
        };
        tracing::debug!(
            net = %board.net(net).name,
            tees_before = before,
            tees_after = after,
            len_mm = len / 1e6,
            new_len_mm = nlen / 1e6,
            vias,
            new_vias = nvias,
            kept = why.is_empty(),
            why,
            "daisy chain"
        );
        if why.is_empty() {
            *board = scratch;
            cur = next.expect("judged");
            cur_guard = next_guard.expect("judged");
            cur_cuts = next_cuts;
            cur_open = next_open;
            done += 1;
        }
    }
    done
}

/// Moves the turns of the settled coupled pairs' legs out of the pads and vias they end on
/// (`pair_anchors::clear_finished`), each pair judged phase matched among all other routes.
pub(crate) fn clear_pair_anchors(env: &Env<'_>, jobs: &[Job], routes: &mut [Option<JobRoute>], opts: &RouteOptions) {
    let t0 = std::time::Instant::now();
    let board = env.board;
    let same_pair =
        |a: usize, b: usize| matches!((&jobs[a], &jobs[b]), (Job::Pair(p), Job::Pair(q)) if p.pair == q.pair);
    // Every route on one board; a pair's own come off a copy of it while it is judged.
    let mut full: Option<Board> = None;
    let mut done = 0;
    for k in 0..routes.len() {
        let (Job::Pair(pj), Some(JobRoute::Pair(pr))) = (&jobs[k], &routes[k]) else { continue };
        if !crate::pair_anchors::has_tees(board, pr) {
            continue;
        }
        let siblings: Vec<&JobRoute> =
            (0..routes.len()).filter(|&o| o != k && same_pair(o, k)).filter_map(|o| routes[o].as_ref()).collect();
        let mut base = board.clone();
        commit(&mut base, siblings.iter().copied());
        let mut others = full
            .get_or_insert_with(|| {
                let mut b = board.clone();
                commit(&mut b, routes.iter().flatten());
                b
            })
            .clone();
        let own = |n: NetId| n == pr.p_net || n == pr.n_net;
        let kept: std::collections::HashSet<_> = board.tracks().filter(|(_, t)| own(t.net)).map(|(id, _)| id).collect();
        let gone: Vec<_> =
            others.tracks().filter(|(id, t)| own(t.net) && !kept.contains(id)).map(|(id, _)| id).collect();
        for id in gone {
            others.remove_track(id);
        }
        let kept: std::collections::HashSet<_> = board.vias().filter(|(_, v)| own(v.net)).map(|(id, _)| id).collect();
        let gone: Vec<_> = others.vias().filter(|(id, v)| own(v.net) && !kept.contains(id)).map(|(id, _)| id).collect();
        for id in gone {
            others.remove_via(id);
        }
        commit(&mut others, siblings.iter().copied());
        // As the report stage finishes it: a branched pair is matched on its last segment.
        let last = !(k + 1..jobs.len()).any(|o| same_pair(o, k));
        let o = RouteOptions { phase_match: opts.phase_match && last, ..opts.clone() };
        let found = crate::pair_anchors::clear_finished(env, &base, &others, pj, pr, |b, r| {
            crate::pair::finish_pair(b, pj, Some(r), None, &o)
        });
        if let Some((new, n)) = found {
            done += n;
            let new = JobRoute::Pair(new);
            commit(&mut others, [&new]);
            full = Some(others);
            routes[k] = Some(new);
        }
    }
    if done > 0 {
        let elapsed_ms = t0.elapsed().as_secs_f64() * 1e3;
        tracing::info!(phase = "route", anchors = done, elapsed_ms, "pair turns moved out of pads and vias");
    }
}

pub(crate) fn route_board_unsealed(board: &mut Board, opts: &RouteOptions) -> RouteReport {
    let mut report = RouteReport::default();
    let nets: Vec<NetId> = match &opts.nets {
        Some(n) => n.clone(),
        None => board.nets().filter(|(_, n)| n.pads.len() >= 2).map(|(id, _)| id).collect(),
    };
    // Nets carried by zones or plane layers are routed too: only their islands that do not
    // touch a copper area of the net need connections (usually a via into the plane).
    if opts.remove_existing {
        let tracks: Vec<_> = board
            .tracks()
            .filter(|(_, t)| t.fixed == FixedState::Unfixed && nets.contains(&t.net))
            .map(|(id, _)| id)
            .collect();
        let vias: Vec<_> = board
            .vias()
            .filter(|(_, v)| v.fixed == FixedState::Unfixed && nets.contains(&v.net))
            .map(|(id, _)| id)
            .collect();
        for id in tracks {
            board.remove_track(id);
        }
        for id in vias {
            board.remove_via(id);
        }
    }

    // Jobs.
    let by_net = items_by_net(board);
    let mut conns: Vec<Conn> = Vec::new();
    for &n in &nets {
        let items = by_net.get(n).map_or(&[][..], |v| &v[..]);
        // A pour-fed supply net plans on its pours; their loose pieces need nothing.
        let fed = opts.plan_on_supply_pours && !opts.trust_pours && pour_fed(board, n);
        let daisy = opts.plan_daisy && crate::access::daisy_chainable(board, n);
        conns.extend(net_connections(board, n, items, opts.trust_pours || fed, opts.decap_drops, !fed, daisy));
    }
    let (pairs, singles, skipped_pairs): (Vec<PairJob>, Vec<Conn>, Vec<(DiffPairId, String)>) =
        if opts.diff_pairs { pair_jobs(board, conns) } else { (Vec::new(), conns, Vec::new()) };
    let mut jobs: Vec<Job> = pairs.into_iter().map(Job::Pair).collect();
    let n_pairs = jobs.len();
    let mut singles = singles;
    singles.sort_by(|a, b| a.est.total_cmp(&b.est));
    jobs.extend(singles.into_iter().map(Job::Single));
    let pair_ids: Vec<Option<DiffPairId>> =
        jobs.iter().map(|j| if let Job::Pair(p) = j { Some(p.pair) } else { None }).collect();

    let mut neg = Negotiation {
        board,
        jobs: &jobs,
        grid: Grid::aligned(board.outline().bbox(), opts.pitch, opts.grid_origin),
        soft: SoftIndex::new(
            board.stackup().len(),
            board.rules.max_clearance().max(board.rules.limits.min_hole_clearance),
        ),
        cong: Congestion { history: Default::default(), pf: opts.present_factor },
        tune: tune(opts),
        zone: courtyard_zone(board),
        state: vec![JobState::new(); jobs.len()],
        facts: jobs
            .iter()
            .map(|j| JobFacts {
                narrowable: match j {
                    Job::Single(c) => {
                        let class = board.rules.class(board.net(c.net).class);
                        let lim = board.rules.limits;
                        board.stackup().routable().iter().any(|l| {
                            class.narrow_width(board.stackup(), l, &lim)
                                < class.rule(l).trace_width.max(lim.min_trace_width)
                        })
                    }
                    Job::Pair(_) => false,
                },
                needs_ref: needs_reference(board, j),
                breakouts: Default::default(),
                via_budget: None,
            })
            .collect(),
        pair_jobs: jobs.iter().map(|j| matches!(j, Job::Pair(_))).collect(),
        bound_pf: f64::INFINITY,
        max_lost: None,
        ribbon_scale: 1,
        masks: crate::guide::Masks::new(board),
        refmap: router_core::reference::ReferenceMap::new(board),
        pour_guard: opts.pour_guard.clone(),
        spoke_guard: opts.spoke_guard.clone(),
    };
    if opts.via_budgets {
        set_via_budgets(&mut neg.facts, board, &jobs);
    }
    report.converged = neg.run((0..jobs.len()).collect(), opts.max_iterations.max(1), opts, &mut report);
    // Second chance for jobs given up before the board settled.
    if report.converged {
        second_chance(&mut neg, opts, &mut report);
    }
    // Length repair: pairs and nets over their length ceiling, re-routed with a bound.
    let ceilings = !board.length_windows.is_empty() || board.rules.classes().any(|(_, c)| c.loss_budget_db.is_some());
    if report.converged && ceilings {
        length_repair(&mut neg, opts, &mut report);
    }
    if report.converged {
        neg.recouple();
    }
    // Pairs still uncoupled: a longer ribbon search, renegotiated.
    if report.converged {
        recouple_renegotiated(&mut neg, opts, &mut report);
    }

    // Delay detours for short match-group members.
    if opts.delay_detours && report.converged {
        delay_stage(&mut neg, opts, &mut report);
    }
    // Pairs short of their group's target: ribbons sent round walls (#7).
    if opts.delay_detours && report.converged {
        pair_delay_detours(&mut neg, opts, &mut report);
    }

    let Negotiation { state, grid, mut soft, cong, tune: neg_tune, .. } = neg;
    let narrow: Vec<bool> = state.iter().map(|s| s.narrow).collect();
    let (mut routes, mut errors): (Vec<_>, Vec<_>) = state.into_iter().map(|s| (s.route, s.error)).unzip();

    // Commit. Residual conflicts after the last pass are shoved apart; whatever the shove
    // cannot fix is never committed: the board is restored and the most conflicted
    // connections are dropped (reported unrouted) until the rest is conflict-free, so the
    // router never leaves shorts or clearance violations (an open net can be finished by
    // hand, a short makes the board unusable).
    // Pair legs' joins are cleaned once, on the settled routes (before phase matching),
    // curls into vias cut short (not on delay-detoured pairs).
    // Then the leg with fewer vias at a crossed end gets a layer change of its own (#9).
    for (k, r) in routes.iter_mut().enumerate() {
        if let Some(JobRoute::Pair(pr)) = r
            && pr.coupled
        {
            let env = Env::new(board, &grid, &soft, &cong, neg_tune);
            // A pair sent round a wall for delay (`pair_delay_detours`) keeps its curls:
            // they may be the length it was given.
            let detoured = matches!(&jobs[k], Job::Pair(pj)
                if report.detours.iter().any(|d| d.net == board.diff_pair(pj.pair).name));
            crate::pair::clean_route(&env, pr, !detoured);
            if let Job::Pair(pj) = &jobs[k] {
                crate::pair::balance_route(&env, pj, pr);
            }
        }
    }
    // Turns inside the pads and vias the legs end on are slid out.
    clear_pair_anchors(&Env::new(board, &grid, &soft, &cong, neg_tune), &jobs, &mut routes, opts);
    let before = (!report.converged).then(|| board.clone());
    (report.tracks, report.vias) = commit(board, routes.iter().flatten());
    if let Some(before) = before {
        let (fixed, left) = crate::shove::shove_repair(board, opts.snap.max(1));
        report.shoves = fixed;
        if left > 0 {
            *board = before;
            report.shoves = 0;
            let dropped = shed_conflicts(board, &mut soft, &jobs);
            for (k, why) in &dropped {
                routes[*k] = None;
                errors[*k] = Some(format!("dropped: still in conflict when negotiation stopped{why}"));
            }
            (report.tracks, report.vias) = commit(board, routes.iter().flatten());
            // Rescue: each dropped job searched again alone on the committed board, whose
            // copper is now a hard obstacle; a pair is held to its own clearance whole,
            // since nothing negotiates it afterwards. Kept only if DRC finds nothing new
            // (an uncoupled pair's two legs do not see each other).
            let mut clean = (!dropped.is_empty()).then(|| router_core::drc::judge(board).violations.len());
            for (k, _) in &dropped {
                let empty = SoftIndex::new(
                    board.stackup().len(),
                    board.rules.max_clearance().max(board.rules.limits.min_hole_clearance),
                );
                let mut tn = neg_tune;
                tn.budget = tn.budget.saturating_mul(4);
                let mut env = Env::new(board, &grid, &empty, &cong, tn);
                env.narrow = narrow[*k];
                env.strict_legs = true;
                let found = match &jobs[*k] {
                    Job::Single(c) => route(&env, c.net, &c.src, &c.dst)
                        .map(|p| JobRoute::Single(c.net, p))
                        .ok_or("no path".to_owned()),
                    Job::Pair(pj) => route_pair(&env, pj).map(JobRoute::Pair),
                };
                // The outcome goes into the job's reason (and the log), kept or not.
                let mut note = |why: String| {
                    tracing::info!(phase = "route", job = *k, "rescue: {why}");
                    if let Some(e) = errors[*k].as_mut() {
                        *e = format!("{e}; rescue: {why}");
                    }
                };
                let r = match found {
                    Ok(r) => r,
                    Err(e) => {
                        note(format!("not routed alone either ({e})"));
                        continue;
                    }
                };
                let one = [Some(r)];
                let saved = board.clone();
                let (t, v) = commit(board, one.iter().flatten());
                let now = router_core::drc::judge(board).violations.len();
                if let Some(c) = clean.filter(|&c| now > c) {
                    *board = saved;
                    note(format!("refused, its route would add {} DRC violation(s)", now - c));
                    continue;
                }
                clean = Some(now);
                report.tracks += t;
                report.vias += v;
                let [r] = one;
                routes[*k] = r;
                errors[*k] = None;
            }
        }
        report.converged = left == 0 && errors.iter().all(Option::is_none);
    }

    // Reports.
    for (k, job) in jobs.iter().enumerate() {
        let pair_name = pair_ids[k].map(|p| board.diff_pair(p).name.clone());
        let job_nets: Vec<NetId> = match job {
            Job::Single(c) => vec![c.net],
            Job::Pair(p) => vec![p.p.net, p.n.net],
        };
        for net in job_nets {
            let path =
                routes[k].as_ref().and_then(|r| r.paths().into_iter().find(|(n, _)| *n == net).map(|(_, p)| p.clone()));
            let (length_mm, delay_ps) = path.as_ref().map_or((0.0, 0.0), |p| path_metrics(board, p));
            report.connections.push(ConnReport {
                net: board.net(net).name.clone(),
                pair: pair_name.clone(),
                routed: path.is_some(),
                length_mm,
                delay_ps,
                vias: path.as_ref().map_or(0, |p| p.vias.len()),
                narrowed: path.is_some() && narrow[k],
            });
            if path.is_none() {
                // Where: the two ends of a single-ended connection, so a failure can be found.
                let ends = match job {
                    Job::Single(c) => format!(" ({} → {})", where_is(board, net, &c.src), where_is(board, net, &c.dst)),
                    Job::Pair(_) => String::new(),
                };
                report.failed.push(format!(
                    "{}: {}{ends}",
                    board.net(net).name,
                    errors[k].clone().unwrap_or_else(|| "not routed".into())
                ));
            }
        }
    }
    for (k, job) in jobs.iter().enumerate().take(n_pairs) {
        let Job::Pair(pj) = job else { continue };
        // A branched pair is matched once, on its last segment (skew is pin-to-pin over
        // the whole nets, so every segment would otherwise correct it again).
        let last = !jobs[k + 1..n_pairs].iter().any(|j| matches!(j, Job::Pair(q) if q.pair == pj.pair));
        let o = RouteOptions { phase_match: opts.phase_match && last, ..opts.clone() };
        let rep = crate::pair::finish_pair(board, pj, routes[k].as_ref(), errors[k].as_deref(), &o);
        report.pairs.push(rep);
    }
    // Pairs routed single-ended are listed too, with the reason.
    for (pid, why) in skipped_pairs {
        let d = board.diff_pair(pid);
        let delays = crate::delay::net_delays(board, &[d.p, d.n]);
        let skew = delays.get(&d.p).zip(delays.get(&d.n)).map_or(0.0, |(a, b)| a.total_ps() - b.total_ps());
        report.pairs.push(PairReport {
            name: d.name.clone(),
            coupled: false,
            layer: None,
            coupled_mm: 0.0,
            uncoupled_mm: 0.0,
            uncoupled_total_mm: 0.0,
            max_uncoupled_mm: None,
            skew_ps_before: skew,
            skew_ps: skew,
            skew_mm: None,
            bumps: 0,
            leg_vias: [0, 0],
            note: Some(why),
        });
    }
    // Track of return-sensitive nets left over reference-plane gaps.
    let refmap = router_core::reference::ReferenceMap::new(board);
    if !refmap.is_empty() {
        let mut sensitive: Vec<NetId> = Vec::new();
        for job in jobs.iter().filter(|j| needs_reference(board, j)) {
            match job {
                Job::Single(c) => sensitive.push(c.net),
                Job::Pair(pj) => {
                    let p = board.diff_pair(pj.pair);
                    sensitive.extend([p.p, p.n]);
                }
            }
        }
        sensitive.sort();
        sensitive.dedup();
        for net in sensitive {
            let mm: f64 = board
                .tracks()
                .filter(|(_, t)| t.net == net)
                .map(|(_, t)| refmap.gap_length(t.layer, t.seg.a, t.seg.b))
                .sum::<f64>()
                / 1e6;
            if mm >= 0.01 {
                report.reference_gaps.push((board.net(net).name.clone(), mm));
            }
        }
    }
    (report.current_vias, report.current_vias_short) = crate::via_array::reinforce(board, opts.snap.max(1));
    if opts.stitching_vias {
        let (added, missing) = crate::stitch::stitch(board, &grid, &nets, opts.stitch_radius, opts.stitch_all);
        report.stitching_vias = added;
        report.stitching_missing = missing;
    }
    // Pour repair. Connections were planned on the pours as they stood before routing;
    // the routes just laid cut into them. Nets with zones are checked again on the board
    // as it is now, and their loose ends routed (existing copper stays).
    if opts.pour_repairs > 0 && report.tracks + report.vias > 0 {
        let zoned: Vec<NetId> = nets.iter().copied().filter(|&n| board.zones().any(|(_, z)| z.net == n)).collect();
        if !zoned.is_empty() {
            let rn = router_core::connectivity::ratsnest(board);
            let open: Vec<NetId> = zoned.into_iter().filter(|n| rn.airwires.iter().any(|a| a.net == *n)).collect();
            if !open.is_empty() {
                let more = route_board(
                    board,
                    &RouteOptions {
                        nets: Some(open),
                        remove_existing: false,
                        delay_detours: false,
                        stitching_vias: false,
                        trust_pours: true,
                        pour_repairs: opts.pour_repairs - 1,
                        ..opts.clone()
                    },
                );
                report.converged &= more.converged;
                report.iterations.extend(more.iterations);
                report.connections.extend(more.connections);
                report.failed.extend(more.failed);
                report.tracks += more.tracks;
                report.vias += more.vias;
                report.shoves += more.shoves;
            }
        }
    }
    report
}

/// Second chance. A job given up while the board was still in flux (out of retries) may
/// fit now that the rest has settled: its retry ladder restarts and the board negotiates
/// again, transactionally, kept only if it converges with more connections and no fewer
/// coupled pairs.
fn second_chance(neg: &mut Negotiation<'_>, opts: &RouteOptions, report: &mut RouteReport) {
    let jobs = neg.jobs;
    let lost: Vec<usize> = (0..jobs.len()).filter(|&k| neg.state[k].route.is_none()).collect();
    if !lost.is_empty() {
        let score = |neg: &Negotiation<'_>| neg.routed_and_coupled();
        let before = score(neg);
        let settled = neg.checkpoint();
        let passes = report.iterations.len();
        for &k in &lost {
            neg.state[k].boost = 1;
            neg.state[k].reverse = false;
        }
        // Vias that keep plane voids apart are a preference: where single-ended nets
        // that avoided vias crowded a connection out, they may take vias again.
        neg.tune.antipad_price = false;
        let ok = neg.run(lost, SECOND_CHANCE_PASSES, opts, report);
        neg.tune.antipad_price = true;
        let after = score(neg);
        if !ok || after.0 <= before.0 || after.1 < before.1 {
            neg.restore(settled);
            report.iterations.truncate(passes);
        }
    }
}

/// Length repair. A pair that came out over its length window's maximum cannot be
/// fixed afterwards (the tuner only adds length). Bounding every pair's search from the
/// start packs them onto the same short corridors and someone loses (on the KVM bridge:
/// more nets outside, pairs uncoupled). So the bound is applied after the board has
/// settled, to the pairs that need it, and the negotiation that follows is kept only
/// if the board is strictly better: no fewer connections or coupled pairs, and less
/// over-length. A bounded pair pays a capped present factor (at the settled one it
/// cannot afford to cross anything), in rounds of falling price: a gentle round often
/// helps a little and converges, a cheap one helps more where it converges at all. A
/// round stops as soon as it gives a connection up.
fn length_repair(neg: &mut Negotiation<'_>, opts: &RouteOptions, report: &mut RouteReport) {
    let (jobs, board) = (neg.jobs, neg.board);
    // Single-ended nets: their connections' routes together against the net's room.
    let rooms: BTreeMap<NetId, f64> = jobs
        .iter()
        .filter_map(|j| match j {
            Job::Single(c) => Some(c.net),
            Job::Pair(_) => None,
        })
        .collect::<BTreeSet<_>>()
        .into_iter()
        .filter_map(|n| crate::pair::single_room(board, n).map(|r| (n, r)))
        .collect();
    let over = |neg: &Negotiation<'_>| -> Vec<(usize, f64)> {
        let mut used: BTreeMap<NetId, f64> = BTreeMap::new();
        for (k, j) in jobs.iter().enumerate() {
            if let (Job::Single(c), Some(JobRoute::Single(_, p))) = (j, &neg.state[k].route) {
                if rooms.contains_key(&c.net) {
                    *used.entry(c.net).or_default() += crate::pair::path_nm(board, p);
                }
            }
        }
        (0..jobs.len())
            .filter_map(|k| match (&jobs[k], &neg.state[k].route) {
                (Job::Pair(pj), Some(JobRoute::Pair(r))) => {
                    Some((k, crate::pair::over_window(board, pj, r))).filter(|x| x.1 > 0.0)
                }
                (Job::Single(c), Some(JobRoute::Single(..))) => {
                    let o = used.get(&c.net).zip(rooms.get(&c.net)).map_or(0.0, |(u, r)| u - r);
                    Some((k, o)).filter(|x| x.1 > 0.0)
                }
                _ => None,
            })
            .collect()
    };
    let score = |neg: &Negotiation<'_>| {
        let o = over(neg);
        (neg.state.len() - neg.routed(), neg.uncoupled(), o.len(), o.iter().map(|x| x.1).sum::<f64>().round() as i64)
    };
    for &price in &LENGTH_REPAIR_PF {
        let todo: Vec<usize> = over(neg).into_iter().map(|x| x.0).collect();
        if todo.is_empty() {
            break;
        }
        let settled = neg.checkpoint();
        let (passes, before) = (report.iterations.len(), score(neg));
        for &k in &todo {
            neg.state[k].bounded = true;
        }
        neg.bound_pf = price;
        neg.max_lost = Some(before.0);
        let ok = neg.run(todo, LENGTH_REPAIR_PASSES, opts, report);
        if !ok || score(neg) >= before {
            neg.restore(settled);
            report.iterations.truncate(passes);
        }
    }
    neg.bound_pf = f64::INFINITY;
    neg.max_lost = None;
}

/// Pairs still uncoupled: a coupled route that overlaps something was refused by the negotiation.
/// Here they search again with a larger ribbon budget and the board negotiates around
/// them, transactionally: kept only if it converges with no connection lost and more
/// pairs coupled.
fn recouple_renegotiated(neg: &mut Negotiation<'_>, opts: &RouteOptions, report: &mut RouteReport) {
    let jobs = neg.jobs;
    let todo: Vec<usize> = (0..jobs.len())
        .filter(|&k| matches!(jobs[k], Job::Pair(_)) && neg.state[k].uncoupled && neg.state[k].route.is_some())
        .collect();
    if !todo.is_empty() {
        let score = |neg: &Negotiation<'_>| neg.routed_and_coupled();
        let before = score(neg);
        let settled = neg.checkpoint();
        let passes = report.iterations.len();
        for &k in &todo {
            neg.state[k].uncoupled = false;
            neg.state[k].boost = RIBBON_RETRY_MAX;
            neg.state[k].ribbon_memory = (None, LayerSet::EMPTY);
        }
        neg.ribbon_scale = RECOUPLE_RIBBON_SCALE;
        neg.max_lost = Some(jobs.len() - before.0);
        let ok = neg.run(todo, SECOND_CHANCE_PASSES, opts, report);
        neg.ribbon_scale = 1;
        neg.max_lost = None;
        let after = score(neg);
        if !ok || after.0 < before.0 || after.1 <= before.1 {
            neg.restore(settled);
            report.iterations.truncate(passes);
        }
    }
}

/// Short match-group members detour towards their group's target: first negotiated
/// (detours priced against congestion, so the corridor can reorganise), then greedy,
/// conflict-free top-ups. If the negotiated stage cannot converge it is abandoned.
fn delay_stage(neg: &mut Negotiation<'_>, opts: &RouteOptions, report: &mut RouteReport) {
    let board = neg.board;
    let plans = crate::elongate::plans(neg, 0.5);
    let planned: Vec<(usize, crate::elongate::Plan)> =
        plans.iter().enumerate().filter_map(|(k, p)| p.clone().map(|p| (k, p))).collect();
    if !planned.is_empty() {
        // Abandoning this stage restores the routes only (not a full `Checkpoint`).
        let plain: Vec<_> = neg.state.iter().map(|s| (s.route.clone(), s.error.clone())).collect();
        // Group members without a goal keep their routes, so no target moves.
        let grouped = crate::elongate::group_jobs(neg);
        for ((s, plan), g) in neg.state.iter_mut().zip(plans).zip(grouped) {
            s.frozen = g && plan.is_none();
            s.goal = plan;
            s.shape = None;
        }
        neg.cong.pf = opts.present_factor;
        let todo: Vec<usize> = planned.iter().map(|(k, _)| *k).collect();
        let ok = neg.run(todo, opts.delay_passes, opts, report);
        for s in &mut neg.state {
            s.goal = None;
            s.frozen = false;
        }
        if !ok {
            let (conflicts, _) = neg.soft.conflict_set(board);
            let settled =
                conflicts.is_empty() || neg.run(conflicts.into_iter().collect(), opts.max_iterations, opts, report);
            if !settled {
                for (s, (route, error)) in neg.state.iter_mut().zip(plain) {
                    s.route = route;
                    s.error = error;
                }
                neg.reregister();
            }
        }
        crate::elongate::elongate(neg);
        report.detours = crate::elongate::reports(neg, &planned);
    }
}

/// Pairs short of their group's target: ribbons sent round walls (#7). One pair at a
/// time, transactionally: the detour is frozen while what it overlaps renegotiates, and
/// it is kept only if that converges with no connection or coupled pair lost and the
/// groups' total shortfall shrinks.
fn pair_delay_detours(neg: &mut Negotiation<'_>, opts: &RouteOptions, report: &mut RouteReport) {
    let (board, jobs) = (neg.board, neg.jobs);
    // Outside tolerance after tuning for the routes as they stand (reset when a detour
    // is kept).
    let short_pairs = crate::elongate::short_pairs(neg);
    let mut settled_outside =
        if short_pairs.is_empty() { None } else { Some(tuned_outside(board, neg.routes(), opts.snap)) };
    for k in short_pairs {
        // Only pairs the tuner leaves outside tolerance need a detour.
        let Some((_, per)) = &settled_outside else { break };
        let Job::Pair(pj) = &jobs[k] else { continue };
        if per.iter().find(|x| x.0 == board.net(pj.p.net).name).is_none_or(|x| x.1 <= PAIR_DETOUR_MIN_GAIN_PS) {
            continue;
        }
        neg.soft.remove_conn(k);
        let found = crate::elongate::pair_detours(neg, k, opts.present_factor);
        neg.reregister_job(k);
        for (route, overlaps, detour) in found {
            if overlaps > PAIR_DETOUR_MAX_OVERLAPS {
                continue;
            }
            let score = |neg: &Negotiation<'_>| neg.routed_and_coupled();
            let before = score(neg);
            let Job::Pair(pj) = &jobs[k] else { unreachable!() };
            let short = crate::elongate::pair_shortfall(board, neg.routes(), pj.p.net);
            let outside0 = settled_outside.as_ref().map_or(0.0, |x| x.0);
            let settled = neg.checkpoint();
            let passes = report.iterations.len();
            neg.soft.remove_conn(k);
            neg.state[k].route = Some(JobRoute::Pair(route));
            neg.reregister_job(k);
            let mut ok = true;
            if overlaps > 0 {
                neg.state[k].frozen = true;
                neg.max_lost = Some(jobs.len() - before.0);
                let (conflicts, _) = neg.soft.conflict_set(board);
                let todo: Vec<usize> = conflicts.into_iter().filter(|&c| c != k).collect();
                ok = neg.run(todo, SECOND_CHANCE_PASSES, opts, report);
                for s in &mut neg.state {
                    s.frozen = false;
                }
                neg.max_lost = None;
            }
            let after = score(neg);
            let kept = ok
                && neg.soft.conflict_set(board).0.is_empty()
                && after.0 >= before.0
                && after.1 >= before.1
                && crate::elongate::pair_shortfall(board, neg.routes(), pj.p.net) < short;
            // Judged after tuning, as the board will be: members the detour displaced
            // may lose delay the tuner gives back, or may not.
            let judged = kept.then(|| tuned_outside(board, neg.routes(), opts.snap));
            let outside = judged.as_ref().map_or(f64::INFINITY, |x| x.0);
            let kept = kept && outside < outside0 - PAIR_DETOUR_MIN_GAIN_PS;
            if kept {
                settled_outside = judged;
                report.detours.push(detour);
                break;
            }
            neg.restore(settled);
            report.iterations.truncate(passes);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use router_core::board::{Footprint, FootprintPin, Padstack, Placement, Zone};
    use router_core::rules::{LayerRule, NetClass, Rules};
    use router_core::{Polygon, Stackup};

    fn mm(x: f64, y: f64) -> Point {
        Point::new((x * 1e6).round() as i64, (y * 1e6).round() as i64)
    }

    #[test]
    fn a_track_that_splits_another_nets_pour_is_not_whole() {
        // A ground pour on F.Cu joining two ground pads; a signal track across it, between
        // them, splits it in two; one beside it, or on B.Cu, does not.
        let rules = Rules::new(NetClass::new("default", LayerRule::new(150 * UM, 150 * UM)));
        let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, mm(20.0, 20.0)));
        let mut b = Board::new("t", Stackup::kicad_signal(2), rules, outline);
        let gnd = b.add_net("GND", None).unwrap();
        let sig = b.add_net("S", None).unwrap();
        let ps = b.add_padstack(Padstack::smd("tp", LayerId(0), Shape::circle(Point::ORIGIN, 300 * UM)));
        for (name, x) in [("G1", 4.0), ("G2", 16.0)] {
            let fp = b.add_footprint(Footprint {
                name: name.into(),
                pins: vec![FootprintPin { name: "1".into(), padstack: ps, offset: Point::ORIGIN, rotation_mdeg: 0 }],
                courtyard: None,
            });
            let c = b.place_component(name, fp, Placement::front(mm(x, 10.0), 0)).unwrap();
            let pad = b.component(c).pads[0];
            b.connect_pad(pad, gnd).unwrap();
        }
        b.add_zone(Zone {
            name: None,
            net: gnd,
            layer: LayerId(0),
            outline: Polygon::from_rect(&Rect::new(mm(2.0, 7.0), mm(18.0, 13.0))),
            priority: 0,
            holes: Vec::new(),
            thermal: None,
            hatched: false,
            clearance: None,
            min_thickness: None,
            remove_islands: None,
        })
        .unwrap();
        let with = |layer: LayerId, a: Point, c: Point| {
            let mut after = b.clone();
            after.add_track(sig, layer, a, c, 150 * UM, FixedState::Unfixed).unwrap();
            after
        };
        let across = with(LayerId(0), mm(10.0, 5.0), mm(10.0, 15.0));
        assert!(!pours_whole(&b, &across, sig), "the track cuts the pour between the pads");
        assert!(pours_whole(&b, &with(LayerId(1), mm(10.0, 5.0), mm(10.0, 15.0)), sig), "under it");
        assert!(pours_whole(&b, &with(LayerId(0), mm(1.0, 5.0), mm(19.0, 5.0)), sig), "beside it");
        assert!(pours_whole(&b, &with(LayerId(0), mm(10.0, 5.0), mm(10.0, 10.0)), sig), "into it");
    }

    /// A signal track cutting a supply pour off its pad leaves the far piece an island
    /// the refill removes; routed elsewhere, the piece stands again and its edge wraps
    /// round the ground via in it. That `PourEdgeWrap` is the ground via's, not the
    /// reroute's: the reroute is not refused for it. A neck the reroute leaves is.
    #[test]
    fn pour_warnings_of_a_reroute_leave_out_other_nets_vias() {
        use router_core::drc::{ViolationKind as K, layout};
        let rules = Rules::new(NetClass::new("default", LayerRule::new(150 * UM, 150 * UM)));
        let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, mm(20.0, 20.0)));
        let mut b = Board::new("t", Stackup::kicad_signal(2), rules, outline);
        let vcc = b.add_net("VCC", None).unwrap();
        let gnd = b.add_net("GND", None).unwrap();
        let sig = b.add_net("S", None).unwrap();
        let ps = b.add_padstack(Padstack::smd("tp", LayerId(0), Shape::circle(Point::ORIGIN, 300 * UM)));
        let fp = b.add_footprint(Footprint {
            name: "P".into(),
            pins: vec![FootprintPin { name: "1".into(), padstack: ps, offset: Point::ORIGIN, rotation_mdeg: 0 }],
            courtyard: None,
        });
        let c = b.place_component("P1", fp, Placement::front(mm(4.0, 10.0), 0)).unwrap();
        let pad = b.component(c).pads[0];
        b.connect_pad(pad, vcc).unwrap();
        b.add_zone(Zone {
            name: None,
            net: vcc,
            layer: LayerId(0),
            outline: Polygon::from_rect(&Rect::new(mm(2.0, 4.0), mm(18.0, 16.0))),
            priority: 0,
            holes: Vec::new(),
            thermal: None,
            hatched: false,
            clearance: None,
            min_thickness: None,
            remove_islands: Some(true),
        })
        .unwrap();
        let all = b.stackup().all();
        let vps = b.add_padstack(Padstack::through("v", all, Shape::circle(Point::ORIGIN, 300 * UM), 300 * UM));
        b.add_via(gnd, mm(14.0, 10.0), vps, None, FixedState::UserFixed).unwrap();
        let wraps = |b: &Board| {
            let near = layout::pours_near(b, LayerId(0), Rect::new(mm(0.0, 0.0), mm(20.0, 20.0)));
            near.into_iter().filter(|v| v.kind == K::PourEdgeWrap).count()
        };
        // Cut across the pour: the piece holding the ground via is an island, removed.
        let mut cut = b.clone();
        cut.add_track(sig, LayerId(0), mm(10.0, 2.0), mm(10.0, 18.0), 150 * UM, FixedState::Unfixed).unwrap();
        // Routed again round the pour's end instead.
        let mut round = b.clone();
        for (a, z) in
            [(mm(10.0, 2.0), mm(19.0, 2.0)), (mm(19.0, 2.0), mm(19.0, 18.0)), (mm(19.0, 18.0), mm(10.0, 18.0))]
        {
            round.add_track(sig, LayerId(0), a, z, 150 * UM, FixedState::Unfixed).unwrap();
        }
        assert_eq!((wraps(&cut), wraps(&round)), (0, 1), "the piece stands round the ground via again");
        let nets = BTreeSet::from([sig]);
        assert!(!more_pour_warnings(&cut, &round, &nets), "the wrap is the ground via's");
        // A reroute leaving the pour a neck under its minimum width is still refused.
        let mut neck = b.clone();
        neck.add_track(sig, LayerId(0), mm(10.0, 2.0), mm(10.0, 15.5), 150 * UM, FixedState::Unfixed).unwrap();
        assert!(more_pour_warnings(&round, &neck, &nets), "a neck beside the track's end");
    }
}
