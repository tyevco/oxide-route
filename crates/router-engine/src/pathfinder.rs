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
fn needs_reference(board: &Board, job: &Job) -> bool {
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
                        }
                        // A pair that already fell back to uncoupled routing does not retry the
                        // ribbon search every pass.
                        env.ribbons = !self.state[k].uncoupled;
                        env.masks = Some(&self.masks);
                        env.refmap = self.facts[k].needs_ref.then_some(&self.refmap);
                        env.prefs.for_job(board, &self.jobs[k]);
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
    // Nets with copper areas this run does not route (held): the routes must not cut their
    // pours apart (`spare_held_pours`).
    let held: Vec<NetId> = match &opts.nets {
        Some(ns) if opts.pour_repairs > 0 && !opts.trust_pours => board
            .nets()
            .map(|(id, _)| id)
            .filter(|id| !ns.contains(id) && board.zones().any(|(_, z)| z.net == *id))
            .collect(),
        _ => Vec::new(),
    };
    let held_base: BTreeMap<NetId, usize> = held.iter().map(|&n| (n, island_count(board, n))).collect();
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
    if !held.is_empty() {
        let (rerouted, left) = spare_held_pours(board, opts, &held_base);
        if rerouted + left > 0 {
            tracing::info!(phase = "route", rerouted, pours_still_cut = left, "held pours spared");
        }
    }
    // Vias the router drilled into soldered pads (plane drops at decoupling capacitors)
    // are specified filled and capped.
    router_core::drc::seal_vias_in_pads(board, |id, _| !before.contains(&id));
    report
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

/// Islands of `net`'s copper, its pours as poured (`connectivity::net_islands`).
fn island_count(board: &Board, net: NetId) -> usize {
    router_core::connectivity::islands(board, &net_items(board, net)).len()
}

/// `net`'s pads, tracks and vias.
fn net_items(board: &Board, net: NetId) -> Vec<ItemRef> {
    let mut items: Vec<ItemRef> = board.net(net).pads.iter().map(|&p| ItemRef::Pad(p)).collect();
    items.extend(board.tracks().filter(|(_, t)| t.net == net).map(|(id, _)| ItemRef::Track(id)));
    items.extend(board.vias().filter(|(_, v)| v.net == net).map(|(id, _)| ItemRef::Via(id)));
    items
}

/// Rounds of [`spare_held_pours`].
const POUR_SPARE_ROUNDS: usize = 3;
/// How far from a split-off piece of a held net's copper the cutting routes are looked for.
const POUR_SPARE_REACH: Coord = 1_500 * UM;

/// A run that routes some nets lays tracks across the pours of nets it holds (planning
/// does not count pours on routable layers: routing cuts them), and the pour repair may
/// not add copper to a held net. Here each held net with copper areas whose islands grew
/// since the run started (its pours refilled around the new copper) has the routed nets
/// whose new copper near the split-off pieces cuts it found (taking that copper off joins
/// the islands again); those nets are routed again with that copper's places forbidden
/// on the pour's layers (temporary keepouts), kept only if no held net ends with more
/// islands, the held nets' islands go down overall, and the rerouted nets are as
/// connected. Returns (nets rerouted, held nets still cut).
fn spare_held_pours(board: &mut Board, opts: &RouteOptions, base: &BTreeMap<NetId, usize>) -> (usize, usize) {
    let routed: Vec<NetId> = opts.nets.clone().unwrap_or_default();
    let counts = |b: &Board| -> BTreeMap<NetId, usize> { base.keys().map(|&n| (n, island_count(b, n))).collect() };
    let cut = |c: &BTreeMap<NetId, usize>| -> usize { c.iter().map(|(n, &k)| k.saturating_sub(base[n])).sum() };
    let mut now = counts(board);
    let mut rerouted = 0;
    for _ in 0..POUR_SPARE_ROUNDS {
        if cut(&now) == 0 {
            break;
        }
        // Culprit nets with the copper of theirs to forbid: (layer, shape).
        let mut forbid: BTreeMap<NetId, Vec<(LayerId, Shape)>> = BTreeMap::new();
        for (&victim, &k) in &now {
            if k <= base[&victim] {
                continue;
            }
            let cand = cut_candidates(board, victim, &routed);
            let nets: Vec<NetId> = cand.keys().copied().collect();
            let found = culprits(board, victim, k, &nets, &cand);
            for &net in &found {
                // Within the net, only the copper that cuts (the rest of the culprits off
                // alongside, for cuts several nets make together).
                let others: Vec<ItemRef> =
                    found.iter().filter(|&&n| n != net).flat_map(|n| cand[n].iter().map(|c| c.2)).collect();
                let mine: Vec<ItemRef> = cand[&net].iter().map(|c| c.2).collect();
                let cutting = cutting_items(board, victim, k, &mine, &others);
                let keep = if cutting.is_empty() { mine } else { cutting };
                let items = cand[&net].iter().filter(|c| keep.contains(&c.2)).map(|(l, sh, _)| (*l, sh.clone()));
                forbid.entry(net).or_default().extend(items);
            }
        }
        if forbid.is_empty() {
            break;
        }
        let before = cut(&now);
        // One culprit at a time, most-cutting first is not known cheaply: in net order.
        for (net, shapes) in forbid {
            let mut trial = board.clone();
            let clear = trial.rules.max_clearance();
            let ids: Vec<_> = shapes
                .iter()
                .filter_map(|(l, sh)| {
                    trial
                        .add_keepout(router_core::board::Keepout {
                            name: Some("pour spare".into()),
                            shape: Shape { core: sh.core.clone(), inflate: sh.inflate + clear },
                            layers: LayerSet::single(*l),
                            kind: router_core::board::KeepoutKind::All,
                            holes: Vec::new(),
                            net: None,
                        })
                        .ok()
                })
                .collect();
            let open_before = island_count(board, net);
            let _ = route_board_unsealed(
                &mut trial,
                &RouteOptions {
                    nets: Some(vec![net]),
                    remove_existing: true,
                    pour_repairs: 0,
                    cleanup: false,
                    ..opts.clone()
                },
            );
            for id in ids {
                trial.remove_keepout(id);
            }
            let after = counts(&trial);
            let open_after = island_count(&trial, net);
            let worse = after.iter().any(|(n, &k)| k > now[n].max(base[n]));
            tracing::debug!(net = %board.net(net).name, cut_before = cut(&now), cut_after = cut(&after), open_before, open_after, worse, "pour spare: trial");
            if !worse && cut(&after) < cut(&now) && open_after <= open_before {
                *board = trial;
                now = after;
                rerouted += 1;
            }
        }
        if cut(&now) >= before {
            break;
        }
    }
    (rerouted, now.iter().filter(|&(n, &k)| k > base[n]).count())
}

/// Routed copper (by net) near the pieces `victim`'s copper split into, on its pour
/// layers: track and via shapes there, not those touching the net's own pads (its way in
/// and out of them stays open).
fn cut_candidates(board: &Board, victim: NetId, routed: &[NetId]) -> BTreeMap<NetId, Vec<(LayerId, Shape, ItemRef)>> {
    let layers: LayerSet = board.zones().filter(|(_, z)| z.net == victim).fold(LayerSet::EMPTY, |mut s, (_, z)| {
        s.insert(z.layer);
        s
    });
    let items = net_items(board, victim);
    let mut isl = router_core::connectivity::islands(board, &items);
    isl.sort_by_key(|i| std::cmp::Reverse(i.len()));
    let near: Vec<Rect> = isl
        .iter()
        .skip(1)
        .filter_map(|piece| Rect::from_points(piece.iter().map(|&it| board.item_anchor(it))))
        .map(|r| r.inflate(POUR_SPARE_REACH))
        .collect();
    let on_own_pad = |net: NetId, layer: LayerId, sh: &Shape| {
        board.net(net).pads.iter().any(|&p| board.pad(p).shape_on(layer).is_some_and(|ps| ps.intersects(sh)))
    };
    let mut cand: BTreeMap<NetId, Vec<(LayerId, Shape, ItemRef)>> = BTreeMap::new();
    for (tid, t) in board.tracks() {
        if t.fixed != FixedState::Unfixed || !routed.contains(&t.net) || !layers.contains(t.layer) {
            continue;
        }
        let sh = t.shape();
        if near.iter().any(|r| r.intersects(&sh.bbox())) && !on_own_pad(t.net, t.layer, &sh) {
            cand.entry(t.net).or_default().push((t.layer, sh, ItemRef::Track(tid)));
        }
    }
    for (vid, v) in board.vias() {
        if v.fixed != FixedState::Unfixed || !routed.contains(&v.net) {
            continue;
        }
        for (l, sh) in &v.shapes {
            if layers.contains(*l) && near.iter().any(|r| r.intersects(&sh.bbox())) && !on_own_pad(v.net, *l, sh) {
                cand.entry(v.net).or_default().push((*l, sh.clone(), ItemRef::Via(vid)));
            }
        }
    }
    cand
}

/// Board without `items` (tracks and vias).
fn without(board: &Board, items: &[ItemRef]) -> Board {
    let mut b = board.clone();
    for &it in items {
        match it {
            ItemRef::Track(t) => {
                b.remove_track(t);
            }
            ItemRef::Via(v) => {
                b.remove_via(v);
            }
            _ => {}
        }
    }
    b
}

/// The items among `items` whose removal (with `others` off too) joins some of `victim`'s
/// `k` islands, found by halving like [`culprits`]; empty when `items` cannot.
fn cutting_items(board: &Board, victim: NetId, k: usize, items: &[ItemRef], others: &[ItemRef]) -> Vec<ItemRef> {
    let joins = |g: &[ItemRef]| island_count(&without(board, &[g, others].concat()), victim) < k;
    let mut out = Vec::new();
    let mut stack: Vec<(Vec<ItemRef>, Vec<ItemRef>)> =
        if items.is_empty() || !joins(items) { Vec::new() } else { vec![(items.to_vec(), Vec::new())] };
    while let Some((group, with)) = stack.pop() {
        if group.len() == 1 {
            out.push(group[0]);
            continue;
        }
        let (l, r) = group.split_at(group.len() / 2);
        let off = |g: &[ItemRef]| [g, &with[..]].concat();
        let (jl, jr) = (joins(&off(l)), joins(&off(r)));
        if jl {
            stack.push((l.to_vec(), with.clone()));
        }
        if jr {
            stack.push((r.to_vec(), with.clone()));
        }
        if !jl && !jr {
            stack.push((l.to_vec(), off(r)));
            stack.push((r.to_vec(), off(l)));
        }
    }
    out
}

/// The nets among `nets` whose candidate copper, taken off, joins some of `victim`'s
/// `k` islands: found by halving (one pour per test of a group), so a few culprits
/// among many candidates cost a few pours each.
fn culprits(
    board: &Board,
    victim: NetId,
    k: usize,
    nets: &[NetId],
    cand: &BTreeMap<NetId, Vec<(LayerId, Shape, ItemRef)>>,
) -> Vec<NetId> {
    let joins = |group: &[NetId]| {
        let mut b = board.clone();
        for n in group {
            for &(_, _, it) in &cand[n] {
                match it {
                    ItemRef::Track(t) => {
                        b.remove_track(t);
                    }
                    ItemRef::Via(v) => {
                        b.remove_via(v);
                    }
                    _ => {}
                }
            }
        }
        island_count(&b, victim) < k
    };
    // Groups to split, each with the candidates taken off alongside it (a cut two nets
    // make side by side joins only when both are off).
    let mut out = Vec::new();
    let mut stack: Vec<(Vec<NetId>, Vec<NetId>)> =
        if nets.is_empty() || !joins(nets) { Vec::new() } else { vec![(nets.to_vec(), Vec::new())] };
    while let Some((group, with)) = stack.pop() {
        if group.len() == 1 {
            out.push(group[0]);
            continue;
        }
        let (l, r) = group.split_at(group.len() / 2);
        let off = |g: &[NetId]| [g, &with[..]].concat();
        let (jl, jr) = (joins(&off(l)), joins(&off(r)));
        if jl {
            stack.push((l.to_vec(), with.clone()));
        }
        if jr {
            stack.push((r.to_vec(), with.clone()));
        }
        if !jl && !jr {
            // Each half matters only with the other off: search each with the other taken off.
            stack.push((l.to_vec(), off(r)));
            stack.push((r.to_vec(), off(l)));
        }
    }
    out.sort();
    out.dedup();
    out
}

/// Layout rules 6, 11, 12 and 13 after negotiation: each plain net (no delay, length,
/// pair or return path to keep, no copper areas) with a `Hairpin`, `BranchOffPad`,
/// `PowerBranch` or `ViaBudget` warning is routed again alone, with everything else
/// fixed. Kept only if the net is as connected (with pours and on copper alone), those
/// warnings of the net go down (no other net's go up), the board's `FabEdgeClearance` and
/// `AntipadWeb` counts do not grow, and it has no more vias and at most 10 % (plus 1 mm)
/// more copper. Everything else is hard, so what it commits is as clean as the router's own.
pub fn cleanup_reroute(board: &mut Board, opts: &RouteOptions) -> usize {
    use router_core::drc::{ViolationKind as K, layout};
    let per_net = |b: &Board| {
        let mut m: BTreeMap<NetId, usize> = BTreeMap::new();
        for v in layout::route_shape_rules(b) {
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
    for (net, _) in warned {
        let before = cur.get(&net).copied().unwrap_or(0);
        if before == 0 {
            continue;
        }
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
            ..opts.clone()
        };
        let rep = route_board_unsealed(&mut scratch, &sub);
        if !rep.failed.is_empty() {
            continue;
        }
        let (nlen, nvias) = copper(&scratch, net);
        let next = per_net(&scratch);
        let after = next.get(&net).copied().unwrap_or(0);
        let others_ok = next.iter().all(|(n, &k)| *n == net || k <= cur.get(n).copied().unwrap_or(0));
        if !(after < before && others_ok) {
            continue;
        }
        let next_guard = guard(&scratch);
        let member = has_groups && board.match_groups.iter().any(|g| g.nets.contains(&net) || g.reference == Some(net));
        if next_guard.0 <= cur_guard.0
            && next_guard.1 <= cur_guard.1
            && nvias <= vias
            && (member || nlen <= 1.1 * len + 1e6)
            && (crate::optimize::islands_of(&scratch, net), crate::optimize::copper_islands_of(&scratch, net))
                <= islands
            && (!member || {
                let before = *cur_outside.get_or_insert_with(|| tuned_outside_now(board));
                let after = tuned_outside_now(&scratch);
                let ok = after <= before + 1e-6;
                if ok {
                    cur_outside = Some(after);
                }
                ok
            })
        {
            *board = scratch;
            cur = next;
            cur_guard = next_guard;
            done += 1;
        }
    }
    done
}

fn route_board_unsealed(board: &mut Board, opts: &RouteOptions) -> RouteReport {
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
        conns.extend(net_connections(board, n, items, opts.trust_pours || fed, opts.decap_drops, !fed));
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
            })
            .collect(),
        pair_jobs: jobs.iter().map(|j| matches!(j, Job::Pair(_))).collect(),
        bound_pf: f64::INFINITY,
        max_lost: None,
        ribbon_scale: 1,
        masks: crate::guide::Masks::new(board),
        refmap: router_core::reference::ReferenceMap::new(board),
    };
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
            let mut clean = (!dropped.is_empty()).then(|| router_core::drc::check(board).violations.len());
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
                let now = router_core::drc::check(board).violations.len();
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
