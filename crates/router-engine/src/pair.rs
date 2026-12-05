//! Coupled differential-pair routing.
//!
//! A pair is routed as a ribbon: an octilinear A* over the pair's centre-line on one
//! layer, where every move probes both legs, offset by ±(w + gap)/2 using that layer's
//! rule (`LayerRule::trace_width`, `diff_pair_gap`). The state carries which side the P
//! leg runs on, so the legs never swap; turns are limited to 45°. The exact legs are the
//! centre-line offset with mitred corners, so the gap stays constant through bends.
//!
//! Each end is joined to the pair's terminals with single-ended *breakouts* (the
//! uncoupled region, reported against `max_uncoupled_length`), routed with the normal A*
//! (vias allowed, so the ribbon may run on another layer than the terminals) while the
//! partner's copper counts as an obstacle at the clearance DRC asks for between the two
//! nets. The first breakout of an end can wall off its partner, so a blocked end is
//! retried in the other order.
//!
//! Ribbon ends are *verified*: when the search first takes a candidate end, both of its
//! breakouts are routed for real; infeasible ends are dropped and feasible ones priced on
//! geometry (length, vias, the pin-to-pin skew they leave given the escapes' skew, and
//! length beyond `max_uncoupled_length`). The breakouts found are reused when the route is
//! finished. A coarse guide (`crate::guide`) steers the search around cutouts and congested
//! pin fields. Layers are tried terminal-sharing first, then inner, then outer; a route
//! that breaks `max_uncoupled_length` or overlaps other copper is compared with a couple
//! more layers.
//!
//! After commit, the skew between the legs (ps, per-layer velocity) is compensated with
//! octilinear trapezoid bumps on the shorter leg, starting at the BGA (escape) end.

use std::cmp::Reverse;

use rayon::prelude::*;
use std::collections::{BinaryHeap, HashMap, HashSet};

use router_core::board::ProbeKind;
use router_core::ids::{DiffPairId, NetClassId, NetId};
use router_core::units::{Coord, MM, UM};
use router_core::{Board, FixedState, LayerId, LayerSet, Point, Shape};

use crate::access::{Access, Conn};
use crate::astar::{Env, F, NoRoute, Path, Seg, route, route_search};
use crate::fx::{FxMap, FxSet};
use crate::grid::{DIRS, dir_of, octile, turn};
use crate::pathfinder::{JobRoute, PairReport, RouteOptions};
use crate::soft::SoftItem;

/// A differential pair to route as one job.
#[derive(Clone, Debug)]
pub(crate) struct PairJob {
    pub pair: DiffPairId,
    pub class: NetClassId,
    pub p: Conn,
    pub n: Conn,
}

/// A routed pair.
#[derive(Clone, Debug)]
pub(crate) struct PairRoute {
    pub p_net: NetId,
    pub n_net: NetId,
    pub p: Path,
    pub n: Path,
    pub coupled: bool,
    pub layer: Option<LayerId>,
    /// Centre-line length (nm).
    pub coupled_len: f64,
    /// Longest breakout at each end (nm).
    pub breakout: [f64; 2],
    /// The legs (P, N) as polylines, source end first.
    pub legs: Option<(Vec<Point>, Vec<Point>)>,
    pub note: Option<String>,
    /// Layers whose ribbon search failed in this attempt.
    pub failed_layers: LayerSet,
    /// Search cost (ribbon plus breakouts).
    pub cost: f64,
}

impl PairRoute {
    pub fn paths(&self) -> Vec<(NetId, &Path)> {
        vec![(self.p_net, &self.p), (self.n_net, &self.n)]
    }
}

fn centroid(a: &[Access]) -> Point {
    let n = a.len().max(1) as i64;
    let s = a.iter().fold(Point::ORIGIN, |acc, x| acc + x.point);
    Point::new(s.x / n, s.y / n)
}

/// Splits connections into pair jobs (both nets of a pair with exactly one connection
/// each) and single connections.
pub(crate) fn pair_jobs(board: &Board, conns: Vec<Conn>) -> (Vec<PairJob>, Vec<Conn>) {
    let mut count: HashMap<NetId, usize> = HashMap::new();
    for c in &conns {
        *count.entry(c.net).or_default() += 1;
    }
    let mut taken: HashSet<NetId> = HashSet::new();
    let mut jobs = Vec::new();
    for (pid, d) in board.diff_pairs() {
        if count.get(&d.p) != Some(&1) || count.get(&d.n) != Some(&1) {
            continue;
        }
        let mut p = conns.iter().find(|c| c.net == d.p).expect("counted").clone();
        let mut n = conns.iter().find(|c| c.net == d.n).expect("counted").clone();
        // Pair up the ends.
        let dist = |a: &[Access], b: &[Access]| (centroid(a) - centroid(b)).length();
        if dist(&p.src, &n.dst) + dist(&p.dst, &n.src) < dist(&p.src, &n.src) + dist(&p.dst, &n.dst) {
            std::mem::swap(&mut n.src, &mut n.dst);
        }
        // Source = the BGA (escape) end when only the other end lacks escapes.
        let esc = |a: &[Access]| a.iter().any(|x| x.escape);
        if !esc(&p.src) && esc(&p.dst) {
            std::mem::swap(&mut p.src, &mut p.dst);
            std::mem::swap(&mut n.src, &mut n.dst);
        }
        let class = d.class.unwrap_or(board.net(d.p).class);
        taken.insert(d.p);
        taken.insert(d.n);
        jobs.push(PairJob { pair: pid, class, p, n });
    }
    let singles = conns.into_iter().filter(|c| !taken.contains(&c.net)).collect();
    (jobs, singles)
}

/// The closest (P, N) access points of one end.
fn end_pair(p: &[Access], n: &[Access]) -> Option<(Access, Access)> {
    let mut best: Option<(i128, Access, Access)> = None;
    for a in p {
        for b in n {
            let d = (a.point - b.point).norm2();
            if best.as_ref().is_none_or(|(bd, _, _)| d < *bd) {
                best = Some((d, a.clone(), b.clone()));
            }
        }
    }
    best.map(|(_, a, b)| (a, b))
}

/// Ribbon search expansions per layer (scaled by `Env::ribbon_boost`).
const RIBBON_BUDGET: usize = 40_000;
/// Coupled routes compared per pair when the first one still overlaps other copper.
const LAYER_CHOICES: usize = 3;
/// Candidate ends per side of the ribbon search, best estimates first.
const MAX_ENDS: usize = 400;
/// Ribbon moves an end must have room for (towards the board, away from the terminals).
const END_ROOM: i64 = 1;
/// Start ends verified (breakouts routed) per ribbon search at most.
const START_VERIFY: usize = 32;
/// Goal ends verified (breakouts routed) per ribbon search at most.
const END_VERIFY: usize = 32;
/// Cost weight of skew, per nm of the fastest layer's trace it amounts to.
const SKEW_WEIGHT: f64 = 2.0;
/// Cost weight (per nm) of breakout length beyond max_uncoupled_length.
const UNCOUPLED_WEIGHT: f64 = 25.0;
/// Breakout length beyond max_uncoupled_length is compared between layers in these steps.
const UNCOUPLED_STEP: Coord = 250 * UM;
/// Pin-to-pin skew is compared between layers in these steps (ps).
const SKEW_STEP_PS: f64 = 10.0;
/// Pin-to-pin skew (ps) above which the uncoupled fallback also tries the other leg first.
const UNCOUPLED_RETRY_PS: f64 = 20.0;
/// Extra end cost (nm) of a ribbon end whose legs are crossed relative to the terminals.
const CROSSOVER_PENALTY: f64 = 4.0 * MM as f64;

/// Copper shape of the `net` pad at `at` (any layer, preferring `layer`), if a pad is there.
fn terminal_pad(board: &router_core::Board, net: NetId, at: Point, layer: LayerId) -> Option<Shape> {
    let pad = board.net(net).pads.iter().map(|&p| board.pad(p)).find(|p| p.position == at)?;
    pad.shape_on(layer).cloned().or_else(|| pad.shapes.first().map(|(_, s)| s.clone()))
}

/// Left unit normal of a lattice direction, scaled to `d` nm.
fn normal(dir: usize, d: f64) -> (f64, f64) {
    let (dx, dy) = DIRS[dir];
    let len = ((dx * dx + dy * dy) as f64).sqrt();
    (-dy as f64 / len * d, dx as f64 / len * d)
}

/// `p + v`, rounded to the `snap` grid (`p` is assumed to be on it).
fn shift(p: Point, v: (f64, f64), snap: Coord) -> Point {
    let r = |x: f64| ((x / snap as f64).round() as Coord) * snap;
    Point::new(p.x + r(v.0), p.y + r(v.1))
}

/// Offsets an octilinear polyline by `dist` (left positive) with mitred corners, rounding
/// the vertices to the `snap` grid.
pub(crate) fn offset_polyline(pts: &[Point], dist: f64, snap: Coord) -> Vec<Point> {
    let n = pts.len();
    let unit = |a: Point, b: Point| {
        let v = b - a;
        let l = (v.x as f64).hypot(v.y as f64);
        (v.x as f64 / l, v.y as f64 / l)
    };
    let left = |u: (f64, f64)| (-u.1, u.0);
    (0..n)
        .map(|k| {
            let nin = if k > 0 { Some(left(unit(pts[k - 1], pts[k]))) } else { None };
            let nout = if k + 1 < n { Some(left(unit(pts[k], pts[k + 1]))) } else { None };
            let v = match (nin, nout) {
                (Some(a), Some(b)) => {
                    let s = dist / (1.0 + a.0 * b.0 + a.1 * b.1);
                    ((a.0 + b.0) * s, (a.1 + b.1) * s)
                }
                (Some(a), None) | (None, Some(a)) => (a.0 * dist, a.1 * dist),
                (None, None) => (0.0, 0.0),
            };
            shift(pts[k], v, snap)
        })
        .collect()
}

/// (node i, node j, direction, P-on-left).
type RState = (i64, i64, usize, bool);

/// Ribbon ends of one pair job, by (ribbon layer, end state, arriving), proven to have no
/// breakouts (see [`BreakoutCtx::route`]), kept for the whole routing run: such a failure
/// comes from fixed copper, the board edge and the end itself (congestion only prices
/// moves), so it stays a failure. Verifying ends is most of the cost of a pair search,
/// negotiation re-routes the same pairs pass after pass, and about half the
/// verifications were ends that had failed before.
pub(crate) type BreakoutCache = std::sync::Mutex<FxSet<(LayerId, RState, bool)>>;

struct Ribbon<'e, 'a> {
    env: &'e Env<'a>,
    pj: &'e PairJob,
    layer: LayerId,
    half: f64,
}

impl Ribbon<'_, '_> {
    fn legs_at(&self, node: (i64, i64), dir: usize, p_left: bool) -> (Point, Point) {
        let c = self.env.grid.pt(node.0, node.1);
        let n = normal(dir, self.half);
        let snap = self.env.tune.snap;
        let (l, r) = (shift(c, n, snap), shift(c, (-n.0, -n.1), snap));
        if p_left { (l, r) } else { (r, l) }
    }

    /// Overlaps of a ribbon move, or `None` if a leg hits fixed copper.
    fn move_eval(&self, a: (i64, i64), b: (i64, i64), dir: usize, p_left: bool) -> Option<usize> {
        let (pa, na) = self.legs_at(a, dir, p_left);
        let (pb, nb) = self.legs_at(b, dir, p_left);
        let margin = 24 * UM;
        let (_, op) = self.env.seg_eval(self.pj.p.net, self.layer, pa, pb, margin)?;
        let (_, on) = self.env.seg_eval(self.pj.n.net, self.layer, na, nb, margin)?;
        Some(op + on)
    }
}

/// Tries a coupled ribbon on `layer`. `offset_ps` is the pair's skew (P − N) from copper
/// already on the board (e.g. unequal BGA escapes), which the breakouts should not add to.
fn ribbon_on(env: &Env<'_>, pj: &PairJob, layer: LayerId, budget: usize, offset_ps: f64) -> Result<PairRoute, String> {
    let board = env.board;
    let li = env.layer_index(layer).ok_or("layer not routable")?;
    let rule = board.rules.class(pj.class).rule(layer);
    let gap = rule.diff_pair_gap.ok_or("class has no diff_pair_gap on this layer")?;
    let w = rule.trace_width.max(board.rules.limits.min_trace_width);
    // One output-grid step of cushion so rounding (diagonal / mitred) vertices to the grid
    // never eats into the gap.
    let half = (w + gap) as f64 / 2.0 + env.tune.snap.max(2) as f64;
    let (ps, ns) = end_pair(&pj.p.src, &pj.n.src).ok_or("no source terminals")?;
    let (pd, nd) = end_pair(&pj.p.dst, &pj.n.dst).ok_or("no target terminals")?;
    let max_unc = board.rules.class(pj.class).max_uncoupled_length;
    let grid = env.grid;
    let rib = Ribbon { env, pj, layer, half };
    // Room a breakout needs: terminal pads may be long (card-edge fingers), and when the
    // ribbon is on another layer the breakout's via has to sit clear of the pad.
    let via_r = env
        .via_padstack(pj.p.net)
        .map_or(0, |ps| board.padstack(ps).shapes.iter().map(|(_, s)| s.bbox().width() / 2).max().unwrap_or(0));
    let clearance = rule.clearance;
    let end_info = |a: &Access, b: &Access| {
        let pads: Vec<(NetId, Shape)> = [(pj.p.net, a), (pj.n.net, b)]
            .into_iter()
            .filter_map(|(net, acc)| terminal_pad(board, net, acc.point, layer).map(|s| (net, s)))
            .collect();
        let on_layer = a.layers.contains(layer) && b.layers.contains(layer);
        let extent = pads.iter().map(|(_, s)| s.bbox().width().max(s.bbox().height()) / 2).max().unwrap_or(0);
        let need = if on_layer { 0 } else { via_r + clearance + w / 2 };
        let reach = max_unc.unwrap_or(MM).max(2 * grid.pitch).max(extent + need + 3 * grid.pitch);
        (pads, need, reach)
    };
    let (src_pads, src_need, src_reach) = end_info(&ps, &ns);
    let (dst_pads, dst_need, dst_reach) = end_info(&pd, &nd);

    // Candidate ends: centre nodes near the terminals' midpoint, all directions, both sides.
    // Legs must not start on other copper, nor (when a via is needed) within a via's reach
    // of the terminal pads. Ordered by an estimate; each end is then verified by routing its
    // breakouts for real, which also prices it (length, vias, congestion).
    let edge = board.rules.edge_clearance;
    let ends = |pt: Point, nt: Point, arriving: bool, reach: Coord, pads: &[(NetId, Shape)], need: Coord| {
        let radius = (reach / grid.pitch).clamp(2, 20);
        let mid = Point::new((pt.x + nt.x) / 2, (pt.y + nt.y) / 2);
        let mut out: Vec<(RState, f64, f64)> = Vec::new();
        for (i, j) in grid.near(mid, radius) {
            for (dir, &(dx, dy)) in DIRS.iter().enumerate() {
                // Leave towards / arrive from away from the terminals.
                let c = grid.pt(i, j);
                let away = (c.x - mid.x) * dx + (c.y - mid.y) * dy;
                if (arriving && away > 0) || (!arriving && away < 0) {
                    continue;
                }
                for p_left in [true, false] {
                    let (lp, ln) = rib.legs_at((i, j), dir, p_left);
                    // Whether the breakouts fit is checked by routing them (`verify`).
                    let legs_ok = [(pj.p.net, lp), (pj.n.net, ln)].iter().all(|&(net, q)| {
                        let dot = Shape::circle(q, w / 2);
                        !board.has_conflict(&dot, layer, Some(net), ProbeKind::Track)
                            && pads.iter().all(|(_, s)| need == 0 || s.clearance_ok(&dot, need))
                    });
                    // The ribbon must be able to move a few steps from the end (into the
                    // board, past neighbouring pads): ends facing the board edge are dead.
                    let room = legs_ok
                        && [lp, ln].iter().all(|&q| crate::grid::edge_ok(board, q, edge + w / 2))
                        && (0..END_ROOM).all(|k| {
                            let step =
                                |n: i64| if arriving { (i - dx * n, j - dy * n) } else { (i + dx * n, j + dy * n) };
                            let (a, b) = if arriving { (step(k + 1), step(k)) } else { (step(k), step(k + 1)) };
                            grid.contains(a.0, a.1)
                                && grid.contains(b.0, b.1)
                                && rib.move_eval(a, b, dir, p_left).is_some()
                        });
                    if !room {
                        continue;
                    }
                    let (bp, bn) = (octile(pt, lp), octile(nt, ln));
                    if bp.max(bn) > 2.0 * reach as f64 {
                        continue;
                    }
                    // Prefer straight (uncrossed) and balanced breakouts: their difference
                    // is skew. The search itself starts from the lower bound bp + bn.
                    let crossed = bp + bn > octile(pt, ln) + octile(nt, lp);
                    let est = bp + bn + 2.0 * (bp - bn).abs() + if crossed { CROSSOVER_PENALTY } else { 0.0 };
                    out.push(((i, j, dir, p_left), est, bp + bn));
                }
            }
        }
        out.sort_by(|a, b| a.1.total_cmp(&b.1).then(a.0.cmp(&b.0)));
        out.truncate(MAX_ENDS);
        out
    };
    let bo = BreakoutCtx::new(env, pj, layer);
    let min_delay = env.delay[li];
    // Verifies an end by routing both breakouts against a one-step stub of the legs, and
    // prices it on geometry: length, vias, the pin-to-pin skew it leaves and any length
    // beyond max_uncoupled_length. Congestion is left out on purpose: a pair has priority
    // over single-ended nets, which make way for it, so its ends stay short.
    let verify = |st: RState, arriving: bool, (pt, nt): (&Access, &Access)| -> Option<f64> {
        let (i, j, dir, p_left) = st;
        let (di, dj) = DIRS[dir];
        let other = if arriving { (i - di, j - dj) } else { (i + di, j + dj) };
        let (lp, ln) = rib.legs_at((i, j), dir, p_left);
        let (op, on) = rib.legs_at(other, dir, p_left);
        let stubs = [vec![(layer, Shape::track(lp, op, w))], vec![(layer, Shape::track(ln, on, w))]];
        let at = |q: Point| Access::at(q, LayerSet::single(layer), false);
        let jobs = if arriving {
            [(at(lp), pt.clone()), (at(ln), nt.clone())]
        } else {
            [(pt.clone(), at(lp)), (nt.clone(), at(ln))]
        };
        let key = (layer, st, arriving);
        if env.breakouts.is_some_and(|c| c.lock().expect("breakout cache").contains(&key)) {
            return None;
        }
        let paths = match bo.route(&jobs, &stubs, &[]) {
            Ok(p) => p,
            Err(proven) => {
                if let (true, Some(c)) = (proven, env.breakouts) {
                    c.lock().expect("breakout cache").insert(key);
                }
                return None;
            }
        };
        let len = |p: &Path| p.segs.iter().map(|s| (s.b - s.a).length()).sum::<f64>();
        let (lp, ln) = (len(&paths[0]), len(&paths[1]));
        let vias = (paths[0].vias.len() + paths[1].vias.len()) as f64;
        // Half the skew already on the board is this end's to cancel.
        let skew = offset_ps / 2.0 + path_ps(board, &paths[0]) - path_ps(board, &paths[1]);
        let excess = max_unc.map_or(0.0, |m| (lp.max(ln) - m as f64).max(0.0));
        bo.verified.borrow_mut().insert((st, arriving), paths);
        let penalty = SKEW_WEIGHT * skew.abs() * nm_per_ps(board) + UNCOUPLED_WEIGHT * excess;
        Some((lp + ln + penalty) * min_delay + vias * env.tune.via_cost)
    };
    // Starts are queued at their estimate and verified when first popped: an infeasible
    // start is dropped, a feasible one is re-queued at the price of its breakouts. Goals
    // are verified lazily too, when the search reaches them.
    let starts = ends(ps.point, ns.point, false, src_reach, &src_pads, src_need);
    let goals: HashMap<RState, f64> = ends(pd.point, nd.point, true, dst_reach, &dst_pads, dst_need)
        .into_iter()
        .map(|(st, _, lb)| (st, lb))
        .collect();
    if starts.is_empty() || goals.is_empty() {
        return Err("no room for the ribbon near the terminals".into());
    }
    let dst_mid = Point::new((pd.point.x + nd.point.x) / 2, (pd.point.y + nd.point.y) / 2);
    // Cost-to-go: around large obstacles (cutouts, key slots, pad rows) when a guide is
    // available, else the straight-line distance.
    // Goal cells are seeded with their breakout estimate (per leg, as `h` counts two legs),
    // so the heuristic stays informative inside the goal region.
    // Cells are scaled by their congestion history on this layer, so heavily negotiated
    // areas (pin fields) do not make the search flood everything cheaper first.
    let field = env.masks.map(|m| {
        let seeds: Vec<(Point, f64)> = goals.iter().map(|(s, lb)| (grid.pt(s.0, s.1), lb / 2.0)).collect();
        m.get(board, layer, half as Coord + w / 2).field(&seeds, &m.scale(li))
    });
    let h = |p: Point| {
        let d = field.as_ref().map_or_else(|| octile(p, dst_mid), |f| f.at(p));
        d * 2.0 * min_delay * env.tune.weight
    };

    // A* over ribbon states. Reaching a goal queues a completion entry at the goal's lower
    // bound; when popped, the goal is verified (breakouts routed) and re-queued at its real
    // cost. So the cheapest complete route (both ends included) wins, and only goals the
    // search actually reaches are verified.
    const NODE: u8 = 0;
    const START: u8 = 1;
    const START_ADJ: u8 = 4;
    const DONE_ADJ: u8 = 5;
    const DONE: u8 = 2;
    const DONE_OK: u8 = 3;
    // A finished route, re-queued at its price with the legs' skew included.
    const FINAL: u8 = 6;
    let mut finals: FxMap<u64, PairRoute> = FxMap::default();
    let mut g: FxMap<RState, f64> = FxMap::default();
    let mut parent: FxMap<RState, RState> = FxMap::default();
    let mut is_start: FxSet<RState> = FxSet::default();
    let mut goal_cost: FxMap<RState, Option<f64>> = FxMap::default();
    let mut goal_excess: FxMap<(i64, i64), f64> = FxMap::default();
    let mut heap = BinaryHeap::new();
    let mut tick = 0u64;
    // Verified starts' cost above their estimate, per centre node: the other headings at a
    // node are re-queued with it before they are verified, so verification spreads over
    // positions instead of trying every heading of the first few nodes.
    let mut node_excess: FxMap<(i64, i64), f64> = FxMap::default();
    let mut start_est: FxMap<RState, f64> = FxMap::default();
    for (st, est, _) in &starts {
        start_est.insert(*st, est * min_delay);
        tick += 1;
        heap.push(Reverse((F(est * min_delay + h(grid.pt(st.0, st.1))), tick, *st, START)));
    }
    let mut start_checks = 0;
    let pitch = grid.pitch as f64;
    let mut cache: FxMap<(i64, i64, usize, bool), Option<usize>> = FxMap::default();
    let mut expanded = 0;
    let mut attempts = 0;
    let mut verified = 0;
    let mut last_err = String::from("no ribbon path");
    while let Some(Reverse((F(f), tk, st, kind))) = heap.pop() {
        match kind {
            START | START_ADJ => {
                if g.contains_key(&st) {
                    continue;
                }
                if kind == START {
                    if let Some(&x) = node_excess.get(&(st.0, st.1)).filter(|&&x| x > 0.0) {
                        tick += 1;
                        heap.push(Reverse((F(f + x), tick, st, START_ADJ)));
                        continue;
                    }
                }
                start_checks += 1;
                if start_checks > START_VERIFY {
                    continue;
                }
                let Some(price) = verify(st, false, (&ps, &ns)) else { continue };
                let x = node_excess.entry((st.0, st.1)).or_insert(f64::INFINITY);
                *x = x.min(price - start_est[&st]);
                g.insert(st, price);
                is_start.insert(st);
                tick += 1;
                heap.push(Reverse((F(price + h(grid.pt(st.0, st.1))), tick, st, NODE)));
                continue;
            }
            DONE | DONE_ADJ => {
                let gc = g[&st];
                let cost = match goal_cost.get(&st) {
                    Some(&c) => c,
                    None => {
                        // Like starts: other headings at a node with a verified goal wait
                        // for that node's excess first.
                        if kind == DONE {
                            if let Some(&x) = goal_excess.get(&(st.0, st.1)).filter(|&&x| x > 0.0) {
                                tick += 1;
                                heap.push(Reverse((F(f + x), tick, st, DONE_ADJ)));
                                continue;
                            }
                        }
                        // Past the cap, only goals already verified are taken.
                        verified += 1;
                        if verified > END_VERIFY {
                            continue;
                        }
                        let c = verify(st, true, (&pd, &nd));
                        goal_cost.insert(st, c);
                        if let Some(c) = c {
                            let x = goal_excess.entry((st.0, st.1)).or_insert(f64::INFINITY);
                            *x = x.min(c - goals[&st] * min_delay);
                        }
                        c
                    }
                };
                if let Some(c) = cost {
                    tick += 1;
                    heap.push(Reverse((F(gc + c), tick, st, DONE_OK)));
                }
                continue;
            }
            DONE_OK => {
                // Skip completions superseded by a cheaper arrival at the same goal.
                if f <= g[&st] + goal_cost[&st].unwrap_or(f64::INFINITY) + 1e-6 {
                    attempts += 1;
                    match finish(env, &rib, &bo, pj, st, &parent, (&ps, &ns), (&pd, &nd), max_unc) {
                        Ok(mut r) => {
                            // The ends were priced on their own skew; the legs' share (the
                            // outer leg gains on every turn) is only known now. Skew the
                            // phase bumps cannot make up along these legs is priced and the
                            // route re-queued, so a better balanced route found meanwhile
                            // wins; within that capacity the route is taken as it is.
                            let skew = offset_ps + path_ps(board, &r.p) - path_ps(board, &r.n);
                            let excess = skew.abs() - phase_capacity_ps(board, pj.class, &r);
                            r.cost = f;
                            if excess <= 0.0 {
                                return Ok(r);
                            }
                            r.cost += SKEW_WEIGHT * excess * nm_per_ps(board) * min_delay;
                            tick += 1;
                            heap.push(Reverse((F(r.cost), tick, st, FINAL)));
                            finals.insert(tick, r);
                        }
                        Err(e) => last_err = e,
                    }
                    if attempts > 10 {
                        return best_final(finals, last_err);
                    }
                }
                continue;
            }
            FINAL => {
                if let Some(r) = finals.remove(&tk) {
                    return Ok(r);
                }
                continue;
            }
            _ => {}
        }
        let gc = g[&st];
        let (i, j, dir, p_left) = st;
        if f > gc + h(grid.pt(i, j)) + 1e-6 {
            continue; // stale: reached more cheaply since this entry was queued
        }
        expanded += 1;
        if expanded > budget {
            return best_final(finals, "ribbon search budget exhausted".into());
        }
        for (d, &(di, dj)) in DIRS.iter().enumerate() {
            let tn = turn(dir, d);
            if tn > 1 || (is_start.contains(&st) && d != dir) {
                continue;
            }
            let (ni, nj) = (i + di, j + dj);
            if !grid.contains(ni, nj) {
                continue;
            }
            let Some(ov) =
                *cache.entry((i, j, d, p_left)).or_insert_with(|| rib.move_eval((i, j), (ni, nj), d, p_left))
            else {
                continue;
            };
            let (a, b) = (grid.pt(i, j), grid.pt(ni, nj));
            let ng = gc + 2.0 * env.move_cost(li, a, b, ov, (i, j)) + if tn > 0 { 0.5 * pitch } else { 0.0 };
            let ns = (ni, nj, d, p_left);
            if g.get(&ns).is_none_or(|&old| ng < old) {
                g.insert(ns, ng);
                parent.insert(ns, st);
                tick += 1;
                heap.push(Reverse((F(ng + h(b)), tick, ns, NODE)));
                if let Some(&lb) = goals.get(&ns).filter(|_| !is_start.contains(&ns)) {
                    // Known goal costs are exact; unknown ones start at the lower bound.
                    let (cost, k) = match goal_cost.get(&ns) {
                        Some(Some(c)) => (*c, DONE_OK),
                        Some(None) => continue,
                        None => (lb * min_delay, DONE),
                    };
                    tick += 1;
                    heap.push(Reverse((F(ng + cost), tick, ns, k)));
                }
            }
        }
    }
    best_final(finals, last_err)
}

/// The cheapest finished route held back for its skew, if the search stops before taking
/// one; else `err`.
fn best_final(finals: FxMap<u64, PairRoute>, err: String) -> Result<PairRoute, String> {
    finals.into_values().min_by(|a, b| a.cost.total_cmp(&b.cost)).ok_or(err)
}

/// Rough skew (ps) [`phase_match`] can make up along a coupled route's legs: one bump of
/// height `3w` (its maximum) per `4w + 3·3w` of leg, each adding `2(√2 − 1)·3w`, with only
/// half the leg usable (corners, ends, neighbours).
fn phase_capacity_ps(board: &Board, class: NetClassId, r: &PairRoute) -> f64 {
    let (Some(layer), Some((leg, _))) = (r.layer, &r.legs) else { return 0.0 };
    let w = board.rules.class(class).rule(layer).trace_width.max(board.rules.limits.min_trace_width) as f64;
    let len: f64 = leg.windows(2).map(|s| (s[1] - s[0]).length()).sum();
    let q = 3.0 * w;
    let bumps = (0.5 * len / (4.0 * w + 3.0 * q)).floor();
    let gain = 2.0 * (std::f64::consts::SQRT_2 - 1.0) * q;
    bumps * gain * board.stackup().layer(layer).ps_per_mm() / MM as f64
}

/// Delay of a path (ps): traces on their layers plus via barrels between the layers its
/// segments use at each via.
fn path_ps(board: &Board, p: &Path) -> f64 {
    let st = board.stackup();
    let mut ps: f64 = p.segs.iter().map(|s| st.trace_delay_ps(s.layer, (s.b - s.a).length())).sum();
    for v in &p.vias {
        let used = p.segs.iter().filter(|s| s.a == v.at || s.b == v.at).map(|s| s.layer);
        let (lo, hi) = used.fold((None::<LayerId>, None::<LayerId>), |(lo, hi), l| {
            (
                Some(lo.map_or(l, |x| if l.0 < x.0 { l } else { x })),
                Some(hi.map_or(l, |x| if l.0 > x.0 { l } else { x })),
            )
        });
        if let (Some(lo), Some(hi)) = (lo, hi) {
            ps += st.via_delay_ps(lo, hi);
        }
    }
    ps
}

/// Trace length (nm) on the fastest routable layer per ps of delay.
fn nm_per_ps(board: &Board) -> f64 {
    let st = board.stackup();
    let fastest = st.routable().iter().map(|l| st.layer(l).ps_per_mm()).fold(f64::INFINITY, f64::min);
    MM as f64 / fastest.max(1e-9)
}

/// Routes the single-ended breakouts that join a ribbon end to the pair's terminals.
struct BreakoutCtx<'e, 'a> {
    env: &'e Env<'a>,
    nets: [NetId; 2],
    /// Search bounds margin around each breakout's endpoints.
    local: Coord,
    /// Clearance DRC asks for between the two nets on each layer (the pair gap is the
    /// coupled spacing, not a clearance; it may differ per layer).
    pair_clear: Vec<(LayerId, Coord)>,
    /// Breakouts found when verifying ends, by (end state, arriving): reused when the
    /// route is finished, so the end is built as it was priced.
    verified: std::cell::RefCell<FxMap<(RState, bool), [Path; 2]>>,
}

impl<'e, 'a> BreakoutCtx<'e, 'a> {
    fn new(env: &'e Env<'a>, pj: &PairJob, layer: LayerId) -> Self {
        let board = env.board;
        let nets = [pj.p.net, pj.n.net];
        let gap = board.rules.class(pj.class).rule(layer).diff_pair_gap.unwrap_or(0);
        let via_r = env
            .via_padstack(pj.p.net)
            .map_or(0, |ps| board.padstack(ps).shapes.iter().map(|(_, s)| s.bbox().width() / 2).max().unwrap_or(0));
        let pair_clear =
            env.layers.iter().map(|&l| (l, board.required_clearance(l, Some(nets[0]), Some(nets[1])))).collect();
        BreakoutCtx { env, nets, local: 2 * env.grid.pitch + 2 * via_r + gap, pair_clear, verified: Default::default() }
    }

    /// `true` if `path` keeps the pair clearance from `partner` copper.
    fn clear_of(&self, path: &Path, partner: &[(LayerId, Shape)]) -> bool {
        self.copper(path).iter().all(|(l, s)| {
            let gap = self.pair_clear.iter().find(|(pl, _)| pl == l).map_or(0, |&(_, g)| g);
            partner.iter().all(|(pl, ps)| pl != l || s.clearance_ok(ps, gap))
        })
    }

    /// Copper of a path as (layer, shape).
    fn copper(&self, p: &Path) -> Vec<(LayerId, Shape)> {
        let mut out: Vec<(LayerId, Shape)> =
            p.segs.iter().map(|s| (s.layer, Shape::track(s.a, s.b, s.width))).collect();
        for v in &p.vias {
            for (l, sh) in &self.env.board.padstack(v.padstack).shapes {
                out.push((*l, sh.translated(v.at)));
            }
        }
        out
    }

    /// Routes both breakouts of one end: `jobs[k]` = (from, to) for P (k = 0) and N (1).
    /// Each keeps clear of its partner's copper (`copper[1 - k]` plus the partner's
    /// breakout) as a hard rule, so crossed ends must hop over on another layer instead of
    /// overlapping; `extra` is other tentative copper of the pair. Breakouts stay local: a
    /// blocked one fails the end instead of wandering off past max_uncoupled_length. The
    /// first breakout can wall off its partner (e.g. by crossing its pad), so a blocked end
    /// is retried in the other order.
    ///
    /// On failure, `Err(true)` means no breakout exists whatever the congestion: in both
    /// orders the first breakout, which depends only on fixed copper and the end, ran out
    /// of states (not of budget).
    fn route(
        &self,
        jobs: &[(Access, Access); 2],
        copper: &[Vec<(LayerId, Shape)>; 2],
        extra: &[SoftItem],
    ) -> Result<[Path; 2], bool> {
        let mut proven = true;
        for order in [[0usize, 1], [1, 0]] {
            let mut cu = copper.clone();
            let mut ex = extra.to_vec();
            let mut got: [Option<Path>; 2] = Default::default();
            for (step, &k) in order.iter().enumerate() {
                let (from, to) = &jobs[k];
                let net = self.nets[k];
                let mut e = self.env.with_extra(ex.clone());
                e.tune.budget = 40_000 * self.env.tune.lattice_scale;
                e.bounds = router_core::Rect::from_points([from.point, to.point]).map(|r| r.inflate(self.local));
                e.avoid = cu[1 - k].clone();
                e.avoid_gaps = self.pair_clear.clone();
                let path = match route_search(&e, net, std::slice::from_ref(from), std::slice::from_ref(to)) {
                    Ok((path, _)) => path,
                    Err(why) => {
                        proven &= step == 0 && why == NoRoute::Exhausted;
                        break;
                    }
                };
                for (l, sh) in self.copper(&path) {
                    ex.push(SoftItem { net, conn: usize::MAX, layer: l, shape: sh.clone() });
                    cu[k].push((l, sh));
                }
                got[k] = Some(path);
            }
            if let [Some(p), Some(n)] = got {
                return Ok([p, n]);
            }
        }
        Err(proven)
    }
}

/// Builds exact legs and breakouts for a ribbon ending in `last`.
#[allow(clippy::too_many_arguments)]
fn finish(
    env: &Env<'_>,
    rib: &Ribbon<'_, '_>,
    bo: &BreakoutCtx<'_, '_>,
    pj: &PairJob,
    last: RState,
    parent: &FxMap<RState, RState>,
    src: (&Access, &Access),
    dst: (&Access, &Access),
    max_unc: Option<Coord>,
) -> Result<PairRoute, String> {
    let grid = env.grid;
    let mut nodes = vec![last];
    while let Some(&p) = parent.get(nodes.last().expect("non-empty")) {
        nodes.push(p);
    }
    nodes.reverse();
    let p_left = last.3;
    let centre: Vec<Point> = crate::astar::simplify(&nodes.iter().map(|s| grid.pt(s.0, s.1)).collect::<Vec<_>>());
    if centre.len() < 2 {
        return Err("ribbon too short".into());
    }
    let side = if p_left { rib.half } else { -rib.half };
    let leg_p = offset_polyline(&centre, side, env.tune.snap);
    let leg_n = offset_polyline(&centre, -side, env.tune.snap);
    let (pn, nn) = (pj.p.net, pj.n.net);
    let layer = rib.layer;
    let mut extra: Vec<SoftItem> = Vec::new();
    let mut segs_p = Vec::new();
    let mut segs_n = Vec::new();
    for (net, leg, out) in [(pn, &leg_p, &mut segs_p), (nn, &leg_n, &mut segs_n)] {
        for w in leg.windows(2) {
            let (width, _) = env.seg_eval(net, layer, w[0], w[1], 0).ok_or("leg blocked after mitring")?;
            out.push(Seg { layer, a: w[0], b: w[1], width });
            extra.push(SoftItem { net, conn: usize::MAX, layer, shape: Shape::track(w[0], w[1], width) });
        }
    }
    // Breakouts: source terminals → leg starts, leg ends → target terminals.
    let mut copper: [Vec<(LayerId, Shape)>; 2] = [Vec::new(), Vec::new()];
    for (k, leg) in [&segs_p, &segs_n].into_iter().enumerate() {
        copper[k].extend(leg.iter().map(|s| (s.layer, Shape::track(s.a, s.b, s.width))));
    }
    let at = |p: Point| Access::at(p, LayerSet::single(layer), false);
    let mut breakout = [0.0f64; 2];
    let mut paths: Vec<Path> = Vec::new();
    let ends = [
        [(src.0.clone(), at(leg_p[0])), (src.1.clone(), at(leg_n[0]))],
        [(at(*leg_p.last().expect("leg")), dst.0.clone()), (at(*leg_n.last().expect("leg")), dst.1.clone())],
    ];
    for (end, jobs) in ends.iter().enumerate() {
        // The breakouts this end was verified with, if they still clear the full legs.
        let key = if end == 0 { (nodes[0], false) } else { (last, true) };
        let cached = bo
            .verified
            .borrow()
            .get(&key)
            .cloned()
            .filter(|[p, n]| bo.clear_of(p, &copper[1]) && bo.clear_of(n, &copper[0]));
        let found = match cached {
            Some(paths) => paths,
            None => bo.route(jobs, &copper, &extra).map_err(|_| "breakout blocked")?,
        };
        for (k, p) in found.into_iter().enumerate() {
            let net = bo.nets[k];
            for (l, sh) in bo.copper(&p) {
                extra.push(SoftItem { net, conn: usize::MAX, layer: l, shape: sh.clone() });
                copper[k].push((l, sh));
            }
            let len: f64 = p.segs.iter().map(|s| (s.b - s.a).length()).sum();
            breakout[end] = breakout[end].max(len);
            paths.push(p);
        }
    }
    // paths: P source, N source, P target, N target.
    // A little slack (0.5 %): dogleg rounding should not turn a breakout at the limit into
    // a violation.
    let note = max_unc.filter(|&m| breakout.iter().any(|&b| b > m as f64 * 1.005)).map(|m| {
        format!(
            "breakout {:.2} mm exceeds max_uncoupled_length {:.2} mm",
            breakout[0].max(breakout[1]) / 1e6,
            m as f64 / 1e6
        )
    });
    let join = |a: &Path, legs: Vec<Seg>, b: &Path| Path {
        segs: a.segs.iter().copied().chain(legs).chain(b.segs.iter().copied()).collect(),
        vias: a.vias.iter().chain(&b.vias).copied().collect(),
    };
    let coupled_len = centre.windows(2).map(|w| (w[1] - w[0]).length()).sum();
    // Pre-chamfer 90° corners (e.g. where a breakout meets its leg) as the optimiser would,
    // so phase matching sees the final geometry: mitring one leg after matching would bring
    // the skew back. Each leg keeps the pair clearance from the other.
    let mut p_path = join(&paths[0], segs_p, &paths[2]);
    let mut n_path = join(&paths[1], segs_n, &paths[3]);
    for k in 0..2 {
        let mut e = env.with_extra(Vec::new());
        let other = if k == 0 { &n_path } else { &p_path };
        e.avoid = bo.copper(other);
        e.avoid_gaps = bo.pair_clear.clone();
        if k == 0 {
            p_path = crate::astar::chamfer(&e, pn, p_path);
        } else {
            n_path = crate::astar::chamfer(&e, nn, n_path);
        }
    }
    Ok(PairRoute {
        p_net: pn,
        n_net: nn,
        p: p_path,
        n: n_path,
        coupled: true,
        layer: Some(layer),
        coupled_len,
        breakout,
        legs: Some((leg_p, leg_n)),
        note,
        failed_layers: LayerSet::EMPTY,
        cost: 0.0,
    })
}

/// Soft overlaps of a pair route's copper with other nets' tentative copper.
pub(crate) fn route_overlaps(env: &Env<'_>, r: &PairRoute) -> usize {
    r.paths().into_iter().map(|(net, p)| path_overlaps(env, net, p)).sum()
}

/// Overlaps of one path of `net` with other nets' tentative copper.
fn path_overlaps(env: &Env<'_>, net: NetId, p: &Path) -> usize {
    let mut n = 0;
    for s in &p.segs {
        n += env.overlaps(&Shape::track(s.a, s.b, s.width), s.layer, net);
    }
    for v in &p.vias {
        for (l, sh) in &env.board.padstack(v.padstack).shapes {
            n += env.overlaps(&sh.translated(v.at), *l, net);
        }
    }
    n
}

/// Routes a pair: coupled on the best layer, else as two uncoupled connections.
pub(crate) fn route_pair(env: &Env<'_>, pj: &PairJob) -> Result<PairRoute, String> {
    let board = env.board;
    // Ribbon layers: those both source terminals reach first, then the rest.
    let both: LayerSet =
        pj.p.src
            .iter()
            .fold(LayerSet::EMPTY, |a, x| a.union(x.layers))
            .intersection(pj.n.src.iter().fold(LayerSet::EMPTY, |a, x| a.union(x.layers)));
    // Across negotiation passes the layer that worked last time goes first and layers that
    // failed go last, so a congested layer is not searched to exhaustion every pass.
    let mut layers: Vec<LayerId> = env.layers.clone();
    let (first, failed) = env.ribbon_memory;
    // Otherwise: layers both source terminals are on (no breakout vias), then inner layers
    // (stripline, and away from the surface escapes of a BGA, where phase bumps rarely
    // fit), then the outer ones.
    let st = board.stackup();
    let outer = |l: LayerId| l == st.top() || l == st.bottom();
    layers.sort_by_key(|&l| (Some(l) != first, failed.contains(l), !both.contains(l), outer(l), l.0));
    let mut reasons = Vec::new();
    if !env.ribbons {
        layers.clear();
        reasons.push("coupled routing failed in an earlier pass".to_owned());
    }
    // A route that still overlaps other copper, or whose breakouts exceed
    // max_uncoupled_length, may be better elsewhere: then a few more layers are tried and
    // the cheapest wins (so a pair in conflict can change layer).
    let mut failed_layers = LayerSet::EMPTY;
    let mut best: Option<(u32, PairRoute)> = None;
    let max_unc = board.rules.class(pj.class).max_uncoupled_length;
    // Skew already on the board (escapes): routes are compared on pin-to-pin skew.
    let d = crate::delay::net_delays(board, &[pj.p.net, pj.n.net]);
    let offset_ps = d[&pj.p.net].total_ps() - d[&pj.n.net].total_ps();
    let mut found = 0;
    let budget = env.tune.budget.min(RIBBON_BUDGET * env.tune.lattice_scale) * env.ribbon_boost;
    // Probes are independent searches with the same budget, so once a route is in hand the
    // next layers are searched ahead in parallel batches; the loop below still takes them
    // in order and stops where it would have stopped, so the result is the same.
    let mut ahead: Vec<(LayerId, Result<PairRoute, String>)> = Vec::new();
    for (idx, &l) in layers.iter().enumerate() {
        // Once a route is in hand, other layers only get a short probe.
        let b = if found == 0 { budget } else { budget / 4 };
        let result = if found == 0 {
            ribbon_on(env, pj, l, b, offset_ps)
        } else {
            if ahead.is_empty() {
                let batch = rayon::current_num_threads().max(1);
                let next: Vec<LayerId> = layers[idx..].iter().copied().take(batch).collect();
                ahead = next.par_iter().map(|&nl| (nl, ribbon_on(env, pj, nl, b, offset_ps))).collect();
                ahead.reverse();
            }
            match ahead.pop() {
                Some((al, r)) if al == l => r,
                _ => ribbon_on(env, pj, l, b, offset_ps),
            }
        };
        match result {
            Ok(mut r) => {
                let skew = offset_ps + path_ps(board, &r.p) - path_ps(board, &r.n);
                r.cost += SKEW_WEIGHT
                    * skew.abs()
                    * nm_per_ps(board)
                    * env.delay.iter().copied().fold(f64::INFINITY, f64::min);
                found += 1;
                // Rank: flaws first, in coarse steps, then cost (which already prices
                // overlaps, excess and skew). Flaws are breakout length beyond
                // max_uncoupled_length (a rule; a fraction of a millimetre must not buy a far
                // longer route) and large pin-to-pin skew (phase bumps for it may not fit). A
                // route that breaks the rule or overlaps other copper is compared with a
                // couple more layers.
                let excess = max_unc.map_or(0.0, |m| r.breakout[0].max(r.breakout[1]) - m as f64);
                let flaws = (excess / UNCOUPLED_STEP as f64).max(0.0) as u32 + (skew.abs() / SKEW_STEP_PS) as u32;
                let clean = excess <= 0.0 && route_overlaps(env, &r) == 0;
                if best.as_ref().is_none_or(|(bf, b)| (flaws, r.cost) < (*bf, b.cost)) {
                    best = Some((flaws, r));
                }
                if clean || found >= LAYER_CHOICES {
                    break;
                }
            }
            Err(e) => {
                failed_layers.insert(l);
                reasons.push(format!("{}: {e}", board.stackup().layer(l).name));
            }
        }
    }
    if let Some((_, mut r)) = best {
        r.failed_layers = failed_layers;
        return Ok(r);
    }
    // Uncoupled fallback: one leg, then the other around it. The second leg can be pushed
    // into a long detour by the first; when the legs come out far apart in delay, the
    // other order is tried too and the pair with less pin-to-pin skew is kept.
    let copper_of = |net: NetId, path: &Path| {
        let mut out = Vec::new();
        for s in &path.segs {
            out.push(SoftItem { net, conn: usize::MAX, layer: s.layer, shape: Shape::track(s.a, s.b, s.width) });
        }
        for v in &path.vias {
            for (l, sh) in &board.padstack(v.padstack).shapes {
                out.push(SoftItem { net, conn: usize::MAX, layer: *l, shape: sh.translated(v.at) });
            }
        }
        out
    };
    let legs = |first: &Conn, second: &Conn| -> Option<(Path, Path)> {
        let a = route(env, first.net, &first.src, &first.dst)?;
        let b = route(&env.with_extra(copper_of(first.net, &a)), second.net, &second.src, &second.dst)?;
        Some((a, b))
    };
    let skew_of = |p: &Path, n: &Path| (offset_ps + path_ps(board, p) - path_ps(board, n)).abs();
    let (p, n) = legs(&pj.p, &pj.n).ok_or("P or N leg unroutable")?;
    let (p, n) = if skew_of(&p, &n) > UNCOUPLED_RETRY_PS {
        match legs(&pj.n, &pj.p) {
            Some((n2, p2)) if skew_of(&p2, &n2) < skew_of(&p, &n) => (p2, n2),
            _ => (p, n),
        }
    } else {
        (p, n)
    };
    Ok(PairRoute {
        p_net: pj.p.net,
        n_net: pj.n.net,
        p,
        n,
        coupled: false,
        layer: None,
        coupled_len: 0.0,
        breakout: [0.0; 2],
        legs: None,
        note: Some(format!("routed uncoupled ({})", reasons.join("; "))),
        failed_layers,
        cost: 0.0,
    })
}

/// Integer step vectors (direction, outward normal) of an octilinear segment.
fn steps(a: Point, b: Point, outward: (f64, f64)) -> Option<(Point, Point)> {
    let d = dir_of(b - a)?;
    let (ux, uy) = DIRS[d];
    let u = Point::new(ux, uy);
    let o = Point::new(-uy, ux); // left normal, same step length as u
    let o = if (o.x as f64) * outward.0 + (o.y as f64) * outward.1 >= 0.0 { o } else { -o };
    Some((u, o))
}

/// Inserts trapezoid bumps on the shorter leg to remove skew. `partner` is the other leg
/// (same vertex count: both are offsets of one centre-line). Bump dimensions are
/// multiples of `snap`. Returns (bumps, ps added).
fn phase_match(
    board: &mut Board,
    net: NetId,
    leg: &[Point],
    partner: &[Point],
    need_ps: f64,
    snap: Coord,
) -> (usize, f64) {
    let up = |v: Coord| (v + snap - 1) / snap * snap;
    let down = |v: Coord| v / snap * snap;
    let mut remaining = need_ps;
    let mut bumps = 0;
    let mut added_ps = 0.0;
    // Work list of (segment, outward direction) in path order from the escape (BGA) end:
    // bumps go right after the fanout exit, which leaves the long coupled sections whole
    // for the group tuner's accordions. After a bump the rest of the segment goes back on
    // the list, so a segment can take several bumps.
    let mut work: Vec<(Point, Point, (f64, f64))> = (0..leg.len().saturating_sub(1))
        .filter_map(|k| {
            partner.get(k).map(|&q| (leg[k], leg[k + 1], ((leg[k].x - q.x) as f64, (leg[k].y - q.y) as f64)))
        })
        .collect();
    let mut guard = 0;
    while let Some((a, b, away)) = (!work.is_empty()).then(|| work.remove(0)) {
        guard += 1;
        if remaining <= 0.01 || guard > 200 {
            break;
        }
        let Some((tid, t)) = board
            .tracks()
            .find(|(_, t)| t.net == net && ((t.seg.a == a && t.seg.b == b) || (t.seg.a == b && t.seg.b == a)))
            .map(|(id, t)| (id, t.clone()))
        else {
            continue;
        };
        let Some((u, o)) = steps(a, b, away) else { continue };
        let ulen = (u.x as f64).hypot(u.y as f64);
        let ps_per_nm = board.stackup().layer(t.layer).ps_per_mm() / MM as f64;
        // Added length per unit of q: 2(|u+o| − |u|).
        let gain = 2.0 * ((u + o).length() - ulen);
        let q_need = up((remaining / ps_per_nm / gain).ceil() as Coord);
        let units = (b - a).x.abs().max((b - a).y.abs()); // segment length in u-steps
        let lead = up((2 * t.width) / if u.x != 0 && u.y != 0 { 2 } else { 1 });
        let q_max = down(3 * t.width).max(snap);
        let q0 = down(q_need.min(q_max).min((units - 2 * lead) / 3));
        // Try full, half and quarter height before giving up on this segment.
        let mut placed = None;
        for div in [1, 2, 4] {
            let q = down(q0 / div);
            if q < t.width / 2 {
                break;
            }
            let p0 = a + u * lead;
            let p1 = p0 + (u + o) * q;
            let p2 = p1 + u * q;
            let p3 = p2 + (u - o) * q;
            let pts = [a, p0, p1, p2, p3, b];
            let clear = pts.windows(2).all(|s| {
                let shape = Shape::track(s[0], s[1], t.width);
                board
                    .clearance_conflicts(&shape, t.layer, Some(net), ProbeKind::Track)
                    .into_iter()
                    .all(|it| it == router_core::ItemRef::Track(tid))
                    && crate::grid::edge_ok(board, s[1], board.rules.edge_clearance + t.width / 2)
            });
            if clear {
                placed = Some(pts);
                break;
            }
        }
        let Some(pts) = placed else { continue };
        board.remove_track(tid);
        for s in pts.windows(2) {
            let _ = board.add_track(net, t.layer, s[0], s[1], t.width, FixedState::Unfixed);
        }
        let added_nm: f64 = pts.windows(2).map(|s| (s[1] - s[0]).length()).sum::<f64>() - (b - a).length();
        let ps = added_nm * ps_per_nm;
        remaining -= ps;
        added_ps += ps;
        bumps += 1;
        // The rest of the segment (after the bump) may take another one.
        work.insert(0, (pts[4], b, away));
    }
    (bumps, added_ps)
}

/// Report for a pair, after phase matching on the committed board.
pub(crate) fn finish_pair(
    board: &mut Board,
    pj: &PairJob,
    route: Option<&JobRoute>,
    err: Option<&str>,
    opts: &RouteOptions,
) -> PairReport {
    let name = board.diff_pair(pj.pair).name.clone();
    let class = board.rules.class(pj.class);
    let tol = class.intra_pair_skew_tolerance_ps.unwrap_or(1.0);
    let max_unc = class.max_uncoupled_length.map(|m| m as f64 / 1e6);
    let Some(JobRoute::Pair(r)) = route else {
        return PairReport {
            name,
            coupled: false,
            layer: None,
            coupled_mm: 0.0,
            uncoupled_mm: 0.0,
            max_uncoupled_mm: max_unc,
            skew_ps_before: 0.0,
            skew_ps: 0.0,
            bumps: 0,
            note: Some(err.unwrap_or("not routed").to_owned()),
        };
    };
    // Pin-to-pin skew: whole nets, so the BGA escapes and via barrels on either side of the
    // routed section count too.
    let d = crate::delay::net_delays(board, &[r.p_net, r.n_net]);
    let before = d[&r.p_net].total_ps() - d[&r.n_net].total_ps();
    let mut skew = before;
    let mut bumps = 0;
    if opts.phase_match && skew.abs() > tol {
        let added = match &r.legs {
            // Coupled: bumps on the shorter leg right where the ribbon meets its breakouts.
            Some((lp, ln)) if r.coupled => {
                let (net, leg, partner) = if skew < 0.0 { (r.p_net, lp, ln) } else { (r.n_net, ln, lp) };
                let (b, added) = phase_match(board, net, leg, partner, skew.abs(), opts.snap.max(1));
                bumps = b;
                added
            }
            // Routed uncoupled: serpentines on the shorter net.
            _ => {
                let net = if skew < 0.0 { r.p_net } else { r.n_net };
                let (added, cycles) = crate::tune::lengthen(board, net, skew.abs(), opts.snap.max(1));
                bumps = cycles;
                added
            }
        };
        skew = if skew < 0.0 { skew + added } else { skew - added };
        // Bumps that did not fit (e.g. other nets' detours took the room near the fanout
        // exit): serpentines on the shorter leg make up the rest.
        if r.coupled && skew.abs() > tol {
            let net = if skew < 0.0 { r.p_net } else { r.n_net };
            let (more, cycles) = crate::tune::lengthen(board, net, skew.abs(), opts.snap.max(1));
            bumps += cycles;
            skew = if skew < 0.0 { skew + more } else { skew - more };
        }
    }
    PairReport {
        name,
        coupled: r.coupled,
        layer: r.layer.map(|l| board.stackup().layer(l).name.clone()),
        coupled_mm: r.coupled_len / 1e6,
        uncoupled_mm: r.breakout[0].max(r.breakout[1]) / 1e6,
        max_uncoupled_mm: max_unc,
        skew_ps_before: before,
        skew_ps: skew,
        bumps,
        note: r.note.clone(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mitred_offsets_keep_the_gap() {
        // An L with a 45° chamfer: offsets stay parallel at exactly ±100.
        let c = [Point::new(0, 0), Point::new(10_000, 0), Point::new(15_000, 5_000), Point::new(15_000, 12_000)];
        let l = offset_polyline(&c, 100.0, 1);
        let r = offset_polyline(&c, -100.0, 1);
        assert_eq!(l[0], Point::new(0, 100));
        assert_eq!(r[0], Point::new(0, -100));
        assert_eq!(l[3], Point::new(14_900, 12_000));
        // Segment-to-segment distance between the legs is 200 everywhere (±1 nm rounding).
        for k in 0..3 {
            let s1 = router_core::Segment::new(l[k], l[k + 1]);
            let s2 = router_core::Segment::new(r[k], r[k + 1]);
            let d = s1.dist_to_segment(&s2);
            assert!((d - 200.0).abs() <= 1.5, "segment {k}: {d}");
        }
        // Inner leg shorter than outer around a left turn: the skew per 45° bend is
        // 2·s·tan(22.5°) with s = 200.
        let len = |p: &[Point]| p.windows(2).map(|w| (w[1] - w[0]).length()).sum::<f64>();
        let skew = len(&r) - len(&l);
        let expect = 2.0 * 2.0 * 200.0 * (22.5f64.to_radians()).tan();
        assert!((skew - expect).abs() < 3.0, "skew {skew} vs {expect}");
    }

    #[test]
    fn bump_steps_are_octilinear() {
        let (u, o) = steps(Point::new(0, 0), Point::new(1_000, 0), (0.0, -1.0)).unwrap();
        assert_eq!((u, o), (Point::new(1, 0), Point::new(0, -1)));
        let (u, o) = steps(Point::new(0, 0), Point::new(1_000, 1_000), (1.0, -1.0)).unwrap();
        assert_eq!((u, o), (Point::new(1, 1), Point::new(1, -1)));
        assert!(dir_of(u + o).is_some() && dir_of(u - o).is_some());
    }
}
