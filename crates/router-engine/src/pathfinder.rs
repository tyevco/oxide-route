//! PathFinder negotiated-congestion routing (Phase 3).
//!
//! 1. Every connection (an MST edge between two copper islands of a net; a differential
//!    pair counts as one job) is routed with [`crate::astar`], ignoring nothing but pricing
//!    overlaps with other nets' tentative copper at `pf · overlaps`.
//! 2. After each pass the jobs whose copper violates clearance with another net are
//!    collected; the lattice nodes under the offending copper get extra history cost and
//!    `pf` grows. Only those jobs are ripped up and re-routed in the next pass.
//! 3. When no conflicts remain (or the iteration limit is hit) the routes are committed to
//!    the board as `Unfixed` tracks and vias; GND stitching vias and diff-pair phase bumps
//!    are added afterwards.

use std::collections::BTreeSet;
use std::time::Instant;

use router_core::connectivity::items_by_net;
use router_core::ids::{DiffPairId, NetId};
use router_core::units::{Coord, MM, UM};
use router_core::{Board, FixedState, LayerId, Shape};

use crate::access::{Conn, is_plane_net, net_connections};
use crate::astar::{Congestion, Env, Path, Tune, route};
use crate::grid::Grid;
use crate::pair::{PairJob, PairRoute, pair_jobs, route_pair};
use crate::soft::{SoftIndex, SoftItem};

/// Router parameters.
#[derive(Clone, Debug, PartialEq)]
pub struct RouteOptions {
    /// Lattice pitch.
    pub pitch: Coord,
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
    /// Route only these nets (all non-plane nets when `None`).
    pub nets: Option<Vec<NetId>>,
    /// Route differential pairs as coupled ribbons.
    pub diff_pairs: bool,
    /// Insert phase-matching bumps when a pair's skew exceeds its tolerance.
    pub phase_match: bool,
    /// Add GND stitching vias next to layer changes of classes that require them.
    pub stitching_vias: bool,
    /// Remove existing unlocked tracks and vias of the routed nets first.
    pub remove_existing: bool,
    /// Output grid: computed geometry (pair legs, mitres, phase bumps) is rounded to
    /// multiples of this, so a `.ses` written at that resolution reproduces it exactly.
    /// Use the design's resolution step (100 nm for KiCad's `um 10`).
    pub snap: Coord,
}

impl Default for RouteOptions {
    fn default() -> Self {
        RouteOptions {
            pitch: 200 * UM,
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
            remove_existing: true,
            snap: 100,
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
    /// The class's `max_uncoupled_length` (mm), if any.
    pub max_uncoupled_mm: Option<f64>,
    /// Intra-pair skew before phase matching (ps).
    pub skew_ps_before: f64,
    /// Skew after phase matching (ps).
    pub skew_ps: f64,
    /// Phase-matching bumps inserted (serpentine cycles for a pair routed uncoupled).
    pub bumps: usize,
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
    /// Tracks committed.
    pub tracks: usize,
    /// Vias committed.
    pub vias: usize,
    /// Residual conflicts resolved by push-and-shove after the last pass.
    pub shoves: usize,
}

/// Present-overlap scale for differential-pair jobs.
const PAIR_PRIORITY: f64 = 0.3;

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
    Tune {
        via_cost: opts.via_cost_mm * MM as f64,
        stitch_penalty: opts.stitch_penalty_mm * MM as f64,
        weight: opts.heuristic_weight,
        budget: opts.budget,
        landing_radius: 2,
        snap: opts.snap.max(1),
        pf_scale: 1.0,
    }
}

pub(crate) fn register(board: &Board, soft: &mut SoftIndex, conn: usize, net: NetId, path: &Path) {
    for s in &path.segs {
        soft.insert(SoftItem { net, conn, layer: s.layer, shape: Shape::track(s.a, s.b, s.width) });
    }
    for v in &path.vias {
        for (l, sh) in &board.padstack(v.padstack).shapes {
            soft.insert(SoftItem { net, conn, layer: *l, shape: sh.translated(v.at) });
        }
    }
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

/// Routes the board: negotiated congestion over all connections (or `opts.nets`), coupled
/// differential pairs, then stitching vias and phase matching.
pub fn route_board(board: &mut Board, opts: &RouteOptions) -> RouteReport {
    let mut report = RouteReport::default();
    let nets: Vec<NetId> = match &opts.nets {
        Some(n) => n.clone(),
        None => board.nets().filter(|(_, n)| n.pads.len() >= 2).map(|(id, _)| id).collect(),
    };
    let nets: Vec<NetId> = nets.into_iter().filter(|&n| !is_plane_net(board, n)).collect();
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
        conns.extend(net_connections(board, n, by_net.get(n).map_or(&[][..], |v| &v[..])));
    }
    let (pairs, singles): (Vec<PairJob>, Vec<Conn>) =
        if opts.diff_pairs { pair_jobs(board, conns) } else { (Vec::new(), conns) };
    let mut jobs: Vec<Job> = pairs.into_iter().map(Job::Pair).collect();
    let n_pairs = jobs.len();
    let mut singles = singles;
    singles.sort_by(|a, b| a.est.total_cmp(&b.est));
    jobs.extend(singles.into_iter().map(Job::Single));
    let pair_ids: Vec<Option<DiffPairId>> =
        jobs.iter().map(|j| if let Job::Pair(p) = j { Some(p.pair) } else { None }).collect();

    let grid = Grid::new(board.outline().bbox(), opts.pitch);
    let mut soft = SoftIndex::new(board.stackup().len(), board.rules.max_clearance());
    let mut cong = Congestion { history: Default::default(), pf: opts.present_factor };
    let tune = tune(opts);
    let mut routes: Vec<Option<JobRoute>> = vec![None; jobs.len()];
    let mut errors: Vec<Option<String>> = vec![None; jobs.len()];
    // A job that exhausts its search budget is retried in the next pass with 4× the budget.
    // Retries also search from the other end, which is often far less confined (e.g. a
    // header pin behind its own row).
    let mut boost: Vec<usize> = vec![1; jobs.len()];
    let mut reverse: Vec<bool> = vec![false; jobs.len()];
    const MAX_BOOST: usize = 16;
    let mut todo: Vec<usize> = (0..jobs.len()).collect();

    for it in 1..=opts.max_iterations.max(1) {
        let t = Instant::now();
        for &k in &todo {
            soft.remove_conn(k);
            let result = {
                let mut t = tune;
                t.budget = tune.budget.saturating_mul(boost[k]);
                // Differential pairs suffer most from detours: they pay less for overlapping,
                // so single-ended nets are the ones that move.
                if matches!(jobs[k], Job::Pair(_)) {
                    t.pf_scale = PAIR_PRIORITY;
                }
                let env = Env::new(board, &grid, &soft, &cong, t);
                match &jobs[k] {
                    Job::Single(c) => {
                        let (from, to) = if reverse[k] { (&c.dst, &c.src) } else { (&c.src, &c.dst) };
                        route(&env, c.net, from, to)
                            .map(|p| JobRoute::Single(c.net, p))
                            .ok_or_else(|| "no path".to_owned())
                    }
                    Job::Pair(pj) => route_pair(&env, pj).map(JobRoute::Pair),
                }
            };
            match result {
                Ok(r) => {
                    for (net, p) in r.paths() {
                        register(board, &mut soft, k, net, p);
                    }
                    routes[k] = Some(r);
                    errors[k] = None;
                }
                Err(e) => {
                    routes[k] = None;
                    errors[k] = Some(e);
                    reverse[k] = !reverse[k];
                    if !reverse[k] {
                        boost[k] = boost[k].saturating_mul(4);
                    }
                }
            }
        }
        let retry: Vec<usize> = (0..jobs.len()).filter(|&k| routes[k].is_none() && boost[k] <= MAX_BOOST).collect();
        let (conflicts, items) = soft.conflict_set(board);
        report.iterations.push(IterationReport {
            iteration: it,
            rerouted: todo.len(),
            conflicts: conflicts.len(),
            conflict_items: items.len(),
            ms: t.elapsed().as_secs_f64() * 1e3,
        });
        if conflicts.is_empty() && retry.is_empty() {
            report.converged = true;
            break;
        }
        let layer_index = |l: LayerId| board.stackup().routable().iter().position(|x| x == l);
        for id in items {
            if let Some(item) = soft.item(id) {
                let Some(li) = layer_index(item.layer) else { continue };
                let (a, b) = match &item.shape.core {
                    router_core::geom::Core::Segment(s) => (s.a, s.b),
                    other => (other.anchor(), other.anchor()),
                };
                cong.bump(&grid, li, a, b, opts.history_increment);
            }
        }
        cong.pf *= opts.present_growth;
        let mut set: BTreeSet<usize> = conflicts;
        set.extend(retry);
        todo = (0..jobs.len()).filter(|k| set.contains(k)).collect();
    }

    // Commit.
    for (k, r) in routes.iter().enumerate() {
        let Some(r) = r else { continue };
        for (net, p) in r.paths() {
            for s in &p.segs {
                if board.add_track(net, s.layer, s.a, s.b, s.width, FixedState::Unfixed).is_ok() {
                    report.tracks += 1;
                }
            }
            for v in &p.vias {
                if board.add_via(net, v.at, v.padstack, None, FixedState::Unfixed).is_ok() {
                    report.vias += 1;
                }
            }
        }
        let _ = k;
    }

    // Residual conflicts after the last pass: shove before giving up.
    if !report.converged {
        let (fixed, left) = crate::shove::shove_repair(board, opts.snap.max(1));
        report.shoves = fixed;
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
            });
            if path.is_none() {
                report.failed.push(format!(
                    "{}: {}",
                    board.net(net).name,
                    errors[k].clone().unwrap_or_else(|| "not routed".into())
                ));
            }
        }
    }
    for (k, job) in jobs.iter().enumerate().take(n_pairs) {
        let Job::Pair(pj) = job else { continue };
        let rep = crate::pair::finish_pair(board, pj, routes[k].as_ref(), errors[k].as_deref(), opts);
        report.pairs.push(rep);
    }
    if opts.stitching_vias {
        let (added, missing) = crate::stitch::stitch(board, &grid, &nets);
        report.stitching_vias = added;
        report.stitching_missing = missing;
    }
    report
}
