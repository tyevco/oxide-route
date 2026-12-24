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
use router_core::ids::{DiffPairId, NetClassId, NetId, PadstackId};
use router_core::units::{Coord, MM, UM};
use router_core::{Board, FixedState, LayerId, LayerSet, Point, Shape};

use crate::access::{Access, Conn};
use crate::astar::{Avoid, Env, F, NoRoute, Path, Seg, route, route_search};
use crate::fx::{FxMap, FxSet};
use crate::grid::{DIRS, dir_of, octile, turn};
use crate::pathfinder::{JobRoute, PairReport, RouteOptions};
use crate::soft::SoftItem;
use crate::soft::shape_anchor;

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
    /// Overlaps of the breakouts with other pairs' tentative copper (the ribbon's own
    /// overlaps are priced in `cost`; ends are priced on geometry only, and single-ended
    /// nets make way for them).
    pub breakout_overlaps: usize,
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

/// Most connections per net of a branched pair (a pair through a series or ESD part, or
/// to two connectors) that are paired up segment by segment.
const MAX_PAIR_SEGMENTS: usize = 4;

/// Splits connections into pair jobs and single connections. A pair whose nets have one
/// connection each is one job; a branched pair whose nets have the same number of
/// connections, each P connection running beside an N one (ends within
/// `PAIR_SEGMENT_REACH` of each other), is one job per segment. Pairs that fit neither
/// are routed single-ended and listed with the reason (the third value).
pub(crate) fn pair_jobs(board: &Board, conns: Vec<Conn>) -> (Vec<PairJob>, Vec<Conn>, Vec<(DiffPairId, String)>) {
    let mut count: HashMap<NetId, usize> = HashMap::new();
    for c in &conns {
        *count.entry(c.net).or_default() += 1;
    }
    let mut taken: HashSet<NetId> = HashSet::new();
    let mut jobs = Vec::new();
    let mut skipped = Vec::new();
    let dist = |a: &[Access], b: &[Access]| (centroid(a) - centroid(b)).length();
    for (pid, d) in board.diff_pairs() {
        let (kp, kn) = (count.get(&d.p).copied().unwrap_or(0), count.get(&d.n).copied().unwrap_or(0));
        if kp == 0 && kn == 0 {
            continue;
        }
        let ps: Vec<&Conn> = conns.iter().filter(|c| c.net == d.p).collect();
        let mut ns: Vec<&Conn> = conns.iter().filter(|c| c.net == d.n).collect();
        if kp != kn || kp > MAX_PAIR_SEGMENTS {
            skipped.push((pid, format!("routed single-ended: {kp} connection(s) on P, {kn} on N")));
            continue;
        }
        // Each P connection with the N connection whose ends lie nearest.
        let mut segs: Vec<(Conn, Conn)> = Vec::new();
        for p in &ps {
            let span = |n: &Conn| {
                let straight = dist(&p.src, &n.src).max(dist(&p.dst, &n.dst));
                let crossed = dist(&p.src, &n.dst).max(dist(&p.dst, &n.src));
                straight.min(crossed)
            };
            let Some((i, reach)) = ns.iter().enumerate().map(|(i, n)| (i, span(n))).min_by(|a, b| a.1.total_cmp(&b.1))
            else {
                break;
            };
            if kp > 1 && reach > PAIR_SEGMENT_REACH as f64 {
                break;
            }
            segs.push(((*p).clone(), ns.remove(i).clone()));
        }
        if segs.len() != kp {
            skipped.push((pid, "routed single-ended: its branches do not run side by side".into()));
            continue;
        }
        let class = d.class.unwrap_or(board.net(d.p).class);
        for (mut p, mut n) in segs {
            // Pair up the ends.
            if dist(&p.src, &n.dst) + dist(&p.dst, &n.src) < dist(&p.src, &n.src) + dist(&p.dst, &n.dst) {
                std::mem::swap(&mut n.src, &mut n.dst);
            }
            // Source = the BGA (escape) end when only the other end lacks escapes.
            let esc = |a: &[Access]| a.iter().any(|x| x.escape);
            if !esc(&p.src) && esc(&p.dst) {
                std::mem::swap(&mut p.src, &mut p.dst);
                std::mem::swap(&mut n.src, &mut n.dst);
            }
            jobs.push(PairJob { pair: pid, class, p, n });
        }
        taken.insert(d.p);
        taken.insert(d.n);
    }
    let singles = conns.into_iter().filter(|c| !taken.contains(&c.net)).collect();
    (jobs, singles, skipped)
}

/// How far apart (nm) the ends of a branched pair's P and N segments may be.
const PAIR_SEGMENT_REACH: Coord = 3_000_000;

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
/// The budget grows with the distance between the pair's ends: one more `RIBBON_BUDGET` per
/// this much, up to `RIBBON_BUDGET_MAX` times (a search across 64 mm needs more expansions
/// than one across a BGA's neighbourhood).
const RIBBON_BUDGET_SPAN: Coord = 30 * MM;
const RIBBON_BUDGET_MAX: usize = 4;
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
/// Coupled length one 45° turn costs in KiCad's measure, in pair pitches (the outer leg
/// overhangs the inner one at the corner).
const TURN_UNCOUPLED: f64 = 0.8;
/// Breakout length beyond max_uncoupled_length is compared between layers in these steps.
const UNCOUPLED_STEP: Coord = 250 * UM;
/// Pin-to-pin skew is compared between layers in these steps (ps).
const SKEW_STEP_PS: f64 = 10.0;

/// How far (ps) a breakout routed again for equal via counts may exceed the longer of its
/// own and its partner's breakout delay (`BreakoutCtx::balance_leg`).
const BALANCE_SLACK_PS: f64 = 5.0;
/// Kept free under a length window's maximum when it bounds a pair's search.
const LENGTH_MARGIN: Coord = MM / 2;
/// How far a breakout may be searched from its terminal when the pad geometry needs no
/// more, whatever `max_uncoupled_length` allows.
const LOCAL_REACH: Coord = 2 * MM;

/// Lattice pitches within which a ribbon's centre passes a delay detour's waypoint.
pub(crate) const WAYPOINT_REACH: f64 = 2.0;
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

/// A coupled layer change ("pair via") in a ribbon: over `k` lattice steps straight ahead
/// (axis-aligned headings only), both legs fan out at 45° to two vias `2·vh` apart across
/// the heading, and fan back in on the new layer to that layer's pair spacing. The two
/// legs mirror each other, so the change adds no skew.
struct PairVia {
    ps: PadstackId,
    /// Half the centre distance of the two vias: the via pads keep the pair clearance.
    vh: Coord,
    /// Lattice steps the change takes.
    k: i64,
    /// Layers the via connects.
    span: LayerSet,
}

/// One leg of a pair via: its points on the old layer (ending at the via), the via centre,
/// and its points on the new layer (starting at the via).
type ViaLeg = (Vec<Point>, Point, Vec<Point>);

/// The legs (P, N) of a pair via leaving node `a` of ribbon `from` with heading `dir` and
/// arriving `pv.k` steps ahead on ribbon `to`. `None` for diagonal headings or when the
/// fan-out does not fit in the steps.
/// Cleans the joins of a finished coupled route's legs (`astar::clean_joins`: doubled-back
/// segments folded, acute corners cut), each leg kept at the pair clearance from the
/// other; with `curls`, a leg curling into a via is cut short into it. Run once on the
/// routes negotiation settled, before they are committed and phase matched, so it never
/// changes which candidates negotiation picks.
pub(crate) fn clean_route(env: &Env<'_>, r: &mut PairRoute, curls: bool) {
    for k in 0..2 {
        let e = leg_env(env, r, k);
        let Some((leg_p, leg_n)) = r.legs.as_mut() else { return };
        if k == 0 {
            r.p = crate::astar::clean_joins(&e, r.p_net, std::mem::take(&mut r.p), leg_p, curls);
        } else {
            r.n = crate::astar::clean_joins(&e, r.n_net, std::mem::take(&mut r.n), leg_n, curls);
        }
    }
}

/// `env` for new copper of leg `k` (0: P, 1: N) of `r`: the other leg is kept clear of at
/// the pair clearance.
pub(crate) fn leg_env<'a>(env: &Env<'a>, r: &PairRoute, k: usize) -> Env<'a> {
    let mut e = env.with_extra(Vec::new());
    e.avoid = crate::pair_anchors::leg_copper(env.board, if k == 0 { &r.n } else { &r.p });
    e.avoid_other_net = true;
    e.avoid_gaps =
        env.layers.iter().map(|&l| (l, env.board.required_clearance(l, Some(r.p_net), Some(r.n_net)))).collect();
    e
}

/// A leg split at its ribbon's first and last vertices: (source breakout, ribbon, target
/// breakout). A via goes with a breakout when it sits on one of its points (a via at the
/// ribbon's first or last vertex is the breakout's drop). `None` if a vertex is not a
/// segment end.
fn split_leg(path: &Path, first: Point, last: Point) -> Option<[Path; 3]> {
    let ia = path.segs.iter().position(|s| s.a == first)?;
    let ib = path.segs.iter().rposition(|s| s.b == last)?;
    if ib < ia {
        return None;
    }
    let mut parts: [Path; 3] = Default::default();
    parts[0].segs = path.segs[..ia].to_vec();
    parts[1].segs = path.segs[ia..=ib].to_vec();
    parts[2].segs = path.segs[ib + 1..].to_vec();
    let on = |part: &Path, p: Point, end: Point| p == end || part.segs.iter().any(|s| s.a == p || s.b == p);
    for v in &path.vias {
        let k = if on(&parts[0], v.at, first) {
            0
        } else if on(&parts[2], v.at, last) {
            2
        } else {
            1
        };
        parts[k].vias.push(*v);
    }
    Some(parts)
}

/// Equal via counts at a pair's ends (#9), on the settled routes before commit: where one
/// leg's breakout hops a layer to get past its partner (a crossed end) and the other's
/// does not, the leg with fewer vias leaves through a layer change of its own, beside the
/// partner's vias (from its end to a point on another layer, then on). A new breakout is
/// kept only if the counts then match, the leg keeps its via, stub and hole-to-hole
/// limits, nothing else's copper is in its way, and its delay grows at most to the
/// partner's breakout's (phase matching follows). Returns `true` if a leg changed.
pub(crate) fn balance_route(env: &Env<'_>, pj: &PairJob, r: &mut PairRoute) -> bool {
    if r.p.vias.len() == r.n.vias.len() {
        return false;
    }
    let (Some((leg_p, leg_n)), Some(layer)) = (r.legs.as_ref(), r.layer) else { return false };
    let (Some(&p0), Some(&p1), Some(&n0), Some(&n1)) = (leg_p.first(), leg_p.last(), leg_n.first(), leg_n.last())
    else {
        return false;
    };
    let (Some(mut pp), Some(mut np)) = (split_leg(&r.p, p0, p1), split_leg(&r.n, n0, n1)) else { return false };
    let board = env.board;
    let bo = BreakoutCtx::new(env, pj, layer);
    let mut changed = false;
    for end in [0usize, 2] {
        let (ca, cb) = (pp[end].vias.len(), np[end].vias.len());
        if ca == cb {
            continue;
        }
        let k = usize::from(ca > cb);
        let (own, partner, conn, ribbon) =
            if k == 0 { (&pp, &np, &pj.p, [p0, p1]) } else { (&np, &pp, &pj.n, [n0, n1]) };
        let full = |parts: &[Path; 3]| Path {
            segs: parts.iter().flat_map(|p| p.segs.iter().copied()).collect(),
            vias: parts.iter().flat_map(|p| p.vias.iter().copied()).collect(),
        };
        // The terminal end of the breakout, and the access it was routed from.
        let term = if end == 0 { own[0].segs.first().map(|s| s.a) } else { own[2].segs.last().map(|s| s.b) };
        let Some(term) = term.or_else(|| own[end].vias.first().map(|v| v.at)) else { continue };
        let pool = if end == 0 { &conn.src } else { &conn.dst };
        let Some(t) = pool.iter().min_by_key(|a| ((a.point - term).norm2(), a.point.x, a.point.y)).cloned() else {
            continue;
        };
        let rib = Access::at(if end == 0 { ribbon[0] } else { ribbon[1] }, LayerSet::single(layer), false);
        let (from, to) = if end == 0 { (t, rib) } else { (rib, t) };
        let class = board.rules.class(board.net(bo.nets[k]).class);
        let chosen =
            bo.balance_leg(k, &from, &to, &own[end], &partner[end], &full(partner)).into_iter().find_map(|new| {
                let mut parts = own.clone();
                parts[end] = new;
                let leg = full(&parts);
                // No acute corner (the optimiser never reshapes pair copper): consecutive
                // segments on one layer turn by 90° at most.
                let acute = leg.segs.windows(2).any(|w| {
                    let (u, v) = (w[0].b - w[0].a, w[1].b - w[1].a);
                    w[0].b == w[1].a && w[0].layer == w[1].layer && u.dot(v) < 0
                });
                let fits = !acute
                    && class.max_vias.is_none_or(|m| leg.vias.len() <= m as usize)
                    && class.max_via_stub.is_none_or(|m| leg.max_stub(board) <= m)
                    && !leg.hole_clash(board);
                fits.then_some(parts)
            });
        if let Some(parts) = chosen {
            if k == 0 {
                pp = parts
            } else {
                np = parts
            }
            changed = true;
        }
    }
    if changed {
        let full = |parts: &[Path; 3]| Path {
            segs: parts.iter().flat_map(|p| p.segs.iter().copied()).collect(),
            vias: parts.iter().flat_map(|p| p.vias.iter().copied()).collect(),
        };
        r.p = full(&pp);
        r.n = full(&np);
    }
    changed
}

/// Joins a leg's fan out of a pair via (ending on the via's axis-aligned heading) to the
/// next run's leg, which starts at the perpendicular offset of the run's first point and may
/// turn at once: where the two lines meet ahead of the fan's last bend they share that
/// corner (each end cut or extended to it), otherwise a straight piece links them, so the
/// leg's copper never falls apart at the turn.
fn join_fan(fan: &mut Vec<Point>, leg: &mut [Point], snap: Coord) {
    let (Some(&e), Some(&l0)) = (fan.last(), leg.first()) else { return };
    if e == l0 {
        return;
    }
    if fan.len() >= 2 && leg.len() >= 2 {
        let (a, c, d) = (fan[fan.len() - 2], l0, leg[1]);
        let (u, v) = (e - a, d - c);
        let den = (u.x as i128) * (v.y as i128) - (u.y as i128) * (v.x as i128);
        if den != 0 {
            let w = c - a;
            let t = ((w.x as i128) * (v.y as i128) - (w.y as i128) * (v.x as i128)) as f64 / den as f64;
            let s = ((w.x as i128) * (u.y as i128) - (w.y as i128) * (u.x as i128)) as f64 / den as f64;
            if t > 0.0 && (0.0..1.0).contains(&s) {
                let snap = snap.max(1) as f64;
                let r = |x: f64| ((x / snap).round() * snap) as Coord;
                let x = Point::new(r(a.x as f64 + u.x as f64 * t), r(a.y as f64 + u.y as f64 * t));
                *fan.last_mut().expect("non-empty") = x;
                leg[0] = x;
                return;
            }
        }
    }
    fan.push(l0);
}

fn pair_via_legs(
    from: &Ribbon<'_, '_>,
    to: &Ribbon<'_, '_>,
    a: (i64, i64),
    dir: usize,
    p_left: bool,
    pv: &PairVia,
) -> Option<[ViaLeg; 2]> {
    let (dx, dy) = DIRS[dir];
    if dx != 0 && dy != 0 {
        return None;
    }
    let grid = from.env.grid;
    let (u, nrm) = (Point::new(dx, dy), Point::new(-dy, dx));
    let (pa, pb) = (grid.pt(a.0, a.1), grid.pt(a.0 + dx * pv.k, a.1 + dy * pv.k));
    let run = pv.k * grid.pitch / 2;
    let m = pa + u * run;
    let (la, lb) = (from.legs_at(a, dir, p_left), to.legs_at((a.0 + dx * pv.k, a.1 + dy * pv.k), dir, p_left));
    let leg = |qa: Point, qb: Point| -> Option<ViaLeg> {
        // Signed lateral positions of the leg on either layer (exact: the heading is axial).
        let lat = |q: Point, c: Point| (q - c).x * nrm.x + (q - c).y * nrm.y;
        let (ta, tb) = (lat(qa, pa), lat(qb, pb));
        if ta == 0 || ta.signum() != tb.signum() {
            return None;
        }
        let (da, db) = (pv.vh - ta.abs(), pv.vh - tb.abs());
        if da < 0 || db < 0 || da > run || db > run {
            return None;
        }
        let v = m + nrm * (ta.signum() * pv.vh);
        let mut old = vec![qa, pa + u * (run - da) + nrm * ta, v];
        let mut new = vec![v, pb - u * (run - db) + nrm * tb, qb];
        old.dedup();
        new.dedup();
        Some((old, v, new))
    };
    Some([leg(la.0, lb.0)?, leg(la.1, lb.1)?])
}

/// Overlaps of the polyline `pts` of `net` on `layer`, or `None` if fixed copper blocks it.
fn eval_polyline(env: &Env<'_>, net: NetId, layer: LayerId, pts: &[Point]) -> Option<usize> {
    let mut n = 0;
    for w in pts.windows(2) {
        n += env.seg_eval(net, layer, w[0], w[1], 24 * UM)?.1;
    }
    Some(n)
}

/// A ribbon search state on a routable layer (index into `Env::layers`).
type Key = (RState, usize);

/// A ribbon search's result: the route, or why not and whether it was stuck.
type RibbonResult = Result<PairRoute, (String, bool)>;

/// Tries a coupled ribbon starting and ending on `layer` (it may change layer in between
/// through pair vias, see [`PairVia`]). `offset_ps` is the pair's skew (P − N) from copper
/// already on the board (e.g. unequal BGA escapes), which the breakouts should not add to.
///
/// `cap` bounds the new copper of either leg (nm): centre-line states that cannot reach the
/// target under it are not expanded, and a finished route is checked exactly. The bound is
/// a resource on top of the cost search (a state keeps the length of its cheapest arrival
/// only), so it can miss a route that exists; the caller falls back to an unbounded search.
///
/// The error says whether the search was stuck: no start or no goal end broke out (then
/// [`route_pair`] may try breakouts through the pads' exits, `exits`).
fn ribbon_on(
    env: &Env<'_>,
    pj: &PairJob,
    layer: LayerId,
    budget: usize,
    offset_ps: f64,
    cap: Option<f64>,
    exits: bool,
) -> RibbonResult {
    let stuck = std::cell::Cell::new(false);
    ribbon_search(env, pj, layer, budget, offset_ps, cap, exits, &stuck, &[]).map_err(|e| (e, stuck.get()))
}

/// [`ribbon_on`]'s search; `stuck` is set when no start or no goal end broke out. The
/// ribbon's centre passes within `WAYPOINT_REACH` pitches of each of `waypoints` in turn
/// (a stage in the search state; goals count only once all are passed).
#[allow(clippy::too_many_arguments)]
fn ribbon_search(
    env: &Env<'_>,
    pj: &PairJob,
    layer: LayerId,
    budget: usize,
    offset_ps: f64,
    cap: Option<f64>,
    exits: bool,
    stuck: &std::cell::Cell<bool>,
    waypoints: &[Point],
) -> Result<PairRoute, String> {
    let board = env.board;
    let li = env.layer_index(layer).ok_or("layer not routable")?;
    let rule = board.rules.class(pj.class).rule(layer);
    let gap = board.rules.class(pj.class).pair_gap(layer);
    let w = rule.trace_width.max(board.rules.limits.min_trace_width);
    // One output-grid step of cushion so rounding (diagonal / mitred) vertices to the grid
    // never eats into the gap.
    let cushion = env.tune.snap.max(2) as f64;
    let half = (w + gap) as f64 / 2.0 + cushion;
    let (ps, ns) = end_pair(&pj.p.src, &pj.n.src).ok_or("no source terminals")?;
    let (pd, nd) = end_pair(&pj.p.dst, &pj.n.dst).ok_or("no target terminals")?;
    let max_unc = board.rules.class(pj.class).max_uncoupled_length;
    let grid = env.grid;
    let rib = Ribbon { env, pj, layer, half };
    // The ribbon on every routable layer where the class has a pair gap.
    let ribs: Vec<Option<Ribbon<'_, '_>>> = env
        .layers
        .iter()
        .map(|&l| {
            let class = board.rules.class(pj.class);
            let r = class.rule(l);
            let half =
                (r.trace_width.max(board.rules.limits.min_trace_width) + class.pair_gap(l)) as f64 / 2.0 + cushion;
            Some(Ribbon { env, pj, layer: l, half })
        })
        .collect();
    // Room a breakout needs: terminal pads may be long (card-edge fingers), and when the
    // ribbon is on another layer the breakout's via has to sit clear of the pad.
    let via_r = env
        .via_padstack(pj.p.net)
        .map_or(0, |ps| board.padstack(ps).shapes.iter().map(|(_, s)| s.bbox().width() / 2).max().unwrap_or(0));
    let room = EndRoom { rib: &rib, w, via_r, clearance: rule.clearance, max_unc };
    let src = room.at(&ps, &ns);
    let dst = room.at(&pd, &nd);
    let mut bo = BreakoutCtx::new(env, pj, layer);
    bo.exits = exits;
    let pair_via = pair_via_for(env, pj, &ribs, &bo, via_r);
    let starts = ribbon_ends(&rib, w, ps.point, ns.point, false, &src);
    let goals: HashMap<RState, f64> =
        ribbon_ends(&rib, w, pd.point, nd.point, true, &dst).into_iter().map(|(st, _, lb)| (st, lb)).collect();
    if starts.is_empty() || goals.is_empty() {
        return Err("no room for the ribbon near the terminals".into());
    }
    let dst_mid = Point::new((pd.point.x + nd.point.x) / 2, (pd.point.y + nd.point.y) / 2);
    // Least centre-line length still to go from a point: to the edge of the goal region.
    let goal_radius = goals.keys().map(|s| octile(grid.pt(s.0, s.1), dst_mid)).fold(0.0, f64::max);
    // Goal cells are seeded with their breakout estimate (per leg, as `h` counts two legs),
    // so the heuristic stays informative inside the goal region.
    let seeds: Vec<(Point, f64)> = goals.iter().map(|(s, lb)| (grid.pt(s.0, s.1), lb / 2.0)).collect();
    // Waypoints: the cost-to-go from each one through those after it to the far end.
    let mut rest = vec![0.0; waypoints.len()];
    for k in (0..waypoints.len()).rev() {
        rest[k] =
            waypoints.get(k + 1).map_or(octile(waypoints[k], dst_mid), |&n| octile(waypoints[k], n) + rest[k + 1]);
    }
    let search = RibbonSearch {
        env,
        pj,
        li,
        w,
        half,
        budget,
        offset_ps,
        cap,
        max_unc,
        min_delay: env.delay[li],
        rib,
        ribs,
        bo,
        pair_via,
        src: (ps, ns),
        dst: (pd, nd),
        goals,
        dst_mid,
        goal_radius,
        seeds,
        fields: env.layers.iter().map(|_| std::cell::OnceCell::new()).collect(),
        waypoints,
        wp_reach: WAYPOINT_REACH * grid.pitch as f64,
        rest,
        stuck,
    };
    search.run(&starts)
}

/// Room a ribbon end needs near its terminals.
struct EndRoom<'r, 'e, 'a> {
    rib: &'r Ribbon<'e, 'a>,
    w: Coord,
    via_r: Coord,
    clearance: Coord,
    max_unc: Option<Coord>,
}

/// The terminal pads at one end, the clearance a breakout via needs from them (0 when
/// the terminals are on the ribbon's layer) and how far the end may be from them.
struct EndInfo {
    pads: Vec<(NetId, Shape)>,
    need: Coord,
    reach: Coord,
}

impl EndRoom<'_, '_, '_> {
    fn at(&self, a: &Access, b: &Access) -> EndInfo {
        let (board, pj, layer) = (self.rib.env.board, self.rib.pj, self.rib.layer);
        let grid = self.rib.env.grid;
        let pads: Vec<(NetId, Shape)> = [(pj.p.net, a), (pj.n.net, b)]
            .into_iter()
            .filter_map(|(net, acc)| terminal_pad(board, net, acc.point, layer).map(|s| (net, s)))
            .collect();
        let on_layer = a.layers.contains(layer) && b.layers.contains(layer);
        let extent = pads.iter().map(|(_, s)| s.bbox().width().max(s.bbox().height()) / 2).max().unwrap_or(0);
        let need = if on_layer { 0 } else { self.via_r + self.clearance + self.w / 2 };
        // A breakout is a local affair: a lax limit (KiCad's `diff_pair_uncoupled` allows
        // tens of millimetres) is a ceiling, not an invitation to search that far.
        let reach = self.max_unc.unwrap_or(MM).min(LOCAL_REACH).max(2 * grid.pitch).max(extent + need + 3 * grid.pitch);
        EndInfo { pads, need, reach }
    }
}

/// Candidate ends: centre nodes near the terminals' midpoint, all directions, both sides,
/// as (state, estimate, breakout lower bound), best first. Legs must not start on other
/// copper, nor (when a via is needed) within a via's reach of the terminal pads. Each end
/// is then verified by routing its breakouts for real, which also prices it (length,
/// vias, congestion).
fn ribbon_ends(
    rib: &Ribbon<'_, '_>,
    w: Coord,
    pt: Point,
    nt: Point,
    arriving: bool,
    end: &EndInfo,
) -> Vec<(RState, f64, f64)> {
    let (board, pj, layer, grid) = (rib.env.board, rib.pj, rib.layer, rib.env.grid);
    let edge = board.edge_clearance(layer);
    let (pads, need, reach) = (&end.pads, end.need, end.reach);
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
                        let step = |n: i64| if arriving { (i - dx * n, j - dy * n) } else { (i + dx * n, j + dy * n) };
                        let (a, b) = if arriving { (step(k + 1), step(k)) } else { (step(k), step(k + 1)) };
                        grid.contains(a.0, a.1) && grid.contains(b.0, b.1) && rib.move_eval(a, b, dir, p_left).is_some()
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
}

/// Pair vias: two vias of the class's padstack, their pads the pair clearance apart (and
/// never closer than the widest pair spacing), on lattices whose half pitch is on the
/// output grid.
fn pair_via_for(
    env: &Env<'_>,
    pj: &PairJob,
    ribs: &[Option<Ribbon<'_, '_>>],
    bo: &BreakoutCtx<'_, '_>,
    via_r: Coord,
) -> Option<PairVia> {
    let (board, grid) = (env.board, env.grid);
    env.via_padstack(pj.p.net).filter(|_| env.tune.pair_vias).and_then(|vps| {
        let snap = env.tune.snap.max(1);
        let up = |v: Coord| (v + snap - 1) / snap * snap;
        let halves: Vec<Coord> = ribs.iter().flatten().map(|r| up(r.half.ceil() as Coord)).collect();
        let clear = bo.pair_clear.iter().map(|x| x.1).max().unwrap_or(0);
        // Each drill keeps the hole clearance from the partner's pad, also where a
        // neck-down region relaxes the pair clearance below it.
        let hc = board.rules.limits.min_hole_clearance;
        let ring = board.padstack(vps).drill.map_or(0, |d| via_r - d / 2);
        let clear = clear.max(hc - ring);
        let vh = up(via_r + (clear + 1) / 2 + snap).max(halves.iter().copied().max()?);
        let half_step = grid.pitch / 2;
        if grid.pitch % 2 != 0 || half_step % snap != 0 {
            return None;
        }
        let widest = vh - halves.iter().copied().min()? + snap;
        let k = ((widest + half_step - 1) / half_step).max(1);
        Some(PairVia { ps: vps, vh, k, span: board.padstack(vps).layers() })
    })
}

// Ribbon search queue entry kinds. Reaching a goal queues a completion entry at the
// goal's lower bound; when popped, the goal is verified (breakouts routed) and re-queued
// at its real cost. So the cheapest complete route (both ends included) wins, and only
// goals the search actually reaches are verified.
const NODE: u8 = 0;
const START: u8 = 1;
const DONE: u8 = 2;
const DONE_OK: u8 = 3;
const START_ADJ: u8 = 4;
const DONE_ADJ: u8 = 5;
/// A finished route, re-queued at its price with the legs' skew included.
const FINAL: u8 = 6;
/// A pair via to the layer in the entry's last field, queued at its cost without
/// overlaps and evaluated (clearance probes on every layer) only when popped.
const VIA: u8 = 7;

/// A search key: the ribbon state and layer, and the waypoint stage (how many waypoints
/// the ribbon's centre has passed).
type SKey = (RState, usize, u8);

/// A queued ribbon search entry: (f, tick, key, kind, aux — a pair via's target layer).
type Entry = (F, u64, SKey, u8, usize);

/// What a ribbon search fixes before it starts.
struct RibbonSearch<'e, 'a> {
    env: &'e Env<'a>,
    pj: &'e PairJob,
    /// The end layer (index into `Env::layers`).
    li: usize,
    w: Coord,
    half: f64,
    budget: usize,
    offset_ps: f64,
    cap: Option<f64>,
    max_unc: Option<Coord>,
    min_delay: f64,
    rib: Ribbon<'e, 'a>,
    ribs: Vec<Option<Ribbon<'e, 'a>>>,
    bo: BreakoutCtx<'e, 'a>,
    pair_via: Option<PairVia>,
    src: (Access, Access),
    dst: (Access, Access),
    /// Goal states and their breakout lower bound.
    goals: HashMap<RState, f64>,
    dst_mid: Point,
    goal_radius: f64,
    seeds: Vec<(Point, f64)>,
    /// One cost-to-go field per layer, built when the search first reaches that layer.
    fields: Vec<std::cell::OnceCell<Option<crate::guide::Field>>>,
    /// Points the ribbon's centre passes within `wp_reach` of, in turn (goals count only
    /// once all are passed), and the cost-to-go from each through the rest.
    waypoints: &'e [Point],
    wp_reach: f64,
    rest: Vec<f64>,
    /// Set when the search ends with no start or no goal end broken out.
    stuck: &'e std::cell::Cell<bool>,
}

/// The ribbon search's tables.
#[derive(Default)]
struct SearchState {
    heap: BinaryHeap<Reverse<Entry>>,
    tick: u64,
    finals: FxMap<u64, PairRoute>,
    g: FxMap<SKey, f64>,
    /// Centre-line length of the cheapest arrival at each state (for `cap`).
    glen: FxMap<SKey, f64>,
    parent: FxMap<SKey, SKey>,
    is_start: FxSet<RState>,
    goal_cost: FxMap<RState, Option<f64>>,
    goal_excess: FxMap<(i64, i64), f64>,
    /// Verified starts' cost above their estimate, per centre node: the other headings at
    /// a node are re-queued with it before they are verified, so verification spreads
    /// over positions instead of trying every heading of the first few nodes.
    node_excess: FxMap<(i64, i64), f64>,
    start_est: FxMap<RState, f64>,
    start_checks: usize,
    cache: FxMap<(RState, usize), Option<usize>>,
    /// Pair-via probes: the two vias per (state), each layer's side per (state, layer).
    via_sites: FxMap<RState, Option<usize>>,
    via_sides: FxMap<(RState, usize, bool), Option<usize>>,
    expanded: usize,
    off_layer: usize,
    /// The furthest waypoint stage expanded on the end layer.
    max_sg: u8,
    attempts: usize,
    verified: usize,
    // For the message when the states run out: ends that broke out, goals verified, how
    // close the search came to the far end, moves the length cap pruned.
    starts_ok: usize,
    goals_ok: usize,
    capped: usize,
    closest: Option<(f64, Point)>,
    /// Why the last completed candidate was refused, if one was.
    last_err: Option<String>,
}

impl SearchState {
    /// Queues an entry; returns its tick.
    fn push(&mut self, f: f64, key: SKey, kind: u8, aux: usize) -> u64 {
        self.tick += 1;
        self.heap.push(Reverse((F(f), self.tick, key, kind, aux)));
        self.tick
    }

    /// The search's answer when it stops early.
    fn give_up(&mut self, err: String) -> Result<PairRoute, String> {
        best_final(std::mem::take(&mut self.finals), err)
    }
}

impl RibbonSearch<'_, '_> {
    /// A* over ribbon states.
    fn run(&self, starts: &[(RState, f64, f64)]) -> Result<PairRoute, String> {
        let grid = self.env.grid;
        let mut s = SearchState::default();
        // Starts are queued at their estimate and verified when first popped: an
        // infeasible start is dropped, a feasible one is re-queued at the price of its
        // breakouts. Goals are verified lazily too, when the search reaches them.
        for (st, est, _) in starts {
            s.start_est.insert(*st, est * self.min_delay);
            let sg = self.stage_of(0, grid.pt(st.0, st.1));
            s.push(est * self.min_delay + self.h(grid.pt(st.0, st.1), self.li, sg), (*st, self.li, sg), START, 0);
        }
        while let Some(Reverse((F(f), tk, key, kind, aux))) = s.heap.pop() {
            let done = match kind {
                START | START_ADJ => {
                    self.pop_start(&mut s, f, key, kind);
                    None
                }
                DONE | DONE_ADJ => {
                    self.pop_goal(&mut s, f, key, kind);
                    None
                }
                DONE_OK => self.pop_complete(&mut s, f, key),
                FINAL => s.finals.remove(&tk).map(Ok),
                VIA => {
                    self.pop_pair_via(&mut s, key, aux);
                    None
                }
                _ => self.expand(&mut s, f, key),
            };
            if let Some(r) = done {
                return r;
            }
        }
        if let Some(e) = s.last_err.take() {
            return s.give_up(e);
        }
        self.stuck.set(s.finals.is_empty() && (s.starts_ok == 0 || s.goals_ok == 0));
        let mut why = format!(
            "no ribbon path: {}/{} start ends broke out, {}/{} goal ends broke out",
            s.starts_ok,
            starts.len().min(START_VERIFY),
            s.goals_ok,
            self.goals.len()
        );
        if let Some((d, at)) = s.closest.filter(|_| s.starts_ok > 0) {
            why += &format!(", closest {:.2} mm short of the far end at {}", d / MM as f64, self.env.board.at_mm(at));
        }
        if s.capped > 0 {
            why += &format!(", {} moves over the length cap", s.capped);
        }
        s.give_up(why)
    }

    /// The waypoint stage after reaching `p` at stage `sg`.
    fn stage_of(&self, mut sg: u8, p: Point) -> u8 {
        while (sg as usize) < self.waypoints.len() && octile(p, self.waypoints[sg as usize]) <= self.wp_reach {
            sg += 1;
        }
        sg
    }

    /// Cost-to-go: around large obstacles (cutouts, key slots, pad rows) when a guide is
    /// available, else the straight-line distance. Cells are scaled by their congestion
    /// history on this layer, so heavily negotiated areas (pin fields) do not make the
    /// search flood everything cheaper first. Before the last waypoint, it runs through the
    /// waypoints still ahead.
    fn h(&self, p: Point, lk: usize, sg: u8) -> f64 {
        let env = self.env;
        if (sg as usize) < self.waypoints.len() {
            let d = (octile(p, self.waypoints[sg as usize]) - self.wp_reach).max(0.0) + self.rest[sg as usize];
            return d * 2.0 * self.min_delay * env.tune.weight
                + if lk == self.li { 0.0 } else { 2.0 * env.tune.via_cost };
        }
        let field = self.fields[lk].get_or_init(|| {
            env.masks.map(|m| {
                let r = self.ribs[lk].as_ref().map_or(self.half, |r| r.half);
                m.get(env.board, env.layers[lk], r as Coord + self.w / 2).field(&self.seeds, &m.scale(lk))
            })
        });
        let d = field.as_ref().map_or_else(|| octile(p, self.dst_mid), |f| f.at(p));
        // Off the end layer, a pair via back is still to come.
        d * 2.0 * self.min_delay * env.tune.weight + if lk == self.li { 0.0 } else { 2.0 * env.tune.via_cost }
    }

    /// Least centre-line length still to go from a point: to the edge of the goal region.
    fn to_goal(&self, p: Point) -> f64 {
        (octile(p, self.dst_mid) - self.goal_radius).max(0.0)
    }

    /// What a pair via's fans cost as uncoupled copper (`Tune::uncoupled_price`).
    fn hop_price(&self, pv: &PairVia) -> f64 {
        self.env.tune.uncoupled_price * pv.k as f64 * self.env.grid.pitch as f64
    }

    /// Verifies an end by routing both breakouts against a one-step stub of the legs, and
    /// prices it on geometry: length, vias, the pin-to-pin skew it leaves and any length
    /// beyond max_uncoupled_length. Congestion is left out on purpose: a pair has priority
    /// over single-ended nets, which make way for it, so its ends stay short.
    fn verify(&self, st: RState, arriving: bool) -> Option<f64> {
        let (env, board, layer, w) = (self.env, self.env.board, self.rib.layer, self.w);
        let (pt, nt) = if arriving { (&self.dst.0, &self.dst.1) } else { (&self.src.0, &self.src.1) };
        let (i, j, dir, p_left) = st;
        let (di, dj) = DIRS[dir];
        let other = if arriving { (i - di, j - dj) } else { (i + di, j + dj) };
        let (lp, ln) = self.rib.legs_at((i, j), dir, p_left);
        let (op, on) = self.rib.legs_at(other, dir, p_left);
        let stubs = [vec![(layer, Shape::track(lp, op, w), None)], vec![(layer, Shape::track(ln, on, w), None)]];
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
        let paths = match self.bo.route(&jobs, &stubs, &[]) {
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
        let skew = self.offset_ps / 2.0 + path_ps(board, &paths[0]) - path_ps(board, &paths[1]);
        let excess = self.max_unc.map_or(0.0, |m| (lp.max(ln) - m as f64).max(0.0));
        self.bo.verified.borrow_mut().insert((st, arriving), paths);
        let penalty = SKEW_WEIGHT * skew.abs() * nm_per_ps(board)
            + UNCOUPLED_WEIGHT * excess
            + env.tune.uncoupled_price * lp.max(ln);
        Some((lp + ln + penalty) * self.min_delay + vias * env.tune.via_cost)
    }

    /// A start popped: verified (within `START_VERIFY`) and queued at its real price.
    fn pop_start(&self, s: &mut SearchState, f: f64, key: SKey, kind: u8) {
        let (st, lk, sg) = key;
        if s.g.contains_key(&key) {
            return;
        }
        if kind == START {
            if let Some(&x) = s.node_excess.get(&(st.0, st.1)).filter(|&&x| x > 0.0) {
                s.push(f + x, key, START_ADJ, 0);
                return;
            }
        }
        s.start_checks += 1;
        if s.start_checks > START_VERIFY {
            return;
        }
        let Some(price) = self.verify(st, false) else { return };
        s.starts_ok += 1;
        let x = s.node_excess.entry((st.0, st.1)).or_insert(f64::INFINITY);
        *x = x.min(price - s.start_est[&st]);
        s.g.insert(key, price);
        s.is_start.insert(st);
        s.push(price + self.h(self.env.grid.pt(st.0, st.1), lk, sg), key, NODE, 0);
    }

    /// A goal reached: verified once (within `END_VERIFY`), then a completion queued at
    /// the arrival's cost plus the goal's.
    fn pop_goal(&self, s: &mut SearchState, f: f64, key: SKey, kind: u8) {
        let st = key.0;
        let gc = s.g[&key];
        let cost = match s.goal_cost.get(&st) {
            Some(&c) => c,
            None => {
                // Like starts: other headings at a node with a verified goal wait for that
                // node's excess first.
                if kind == DONE {
                    if let Some(&x) = s.goal_excess.get(&(st.0, st.1)).filter(|&&x| x > 0.0) {
                        s.push(f + x, key, DONE_ADJ, 0);
                        return;
                    }
                }
                // Past the cap, only goals already verified are taken.
                s.verified += 1;
                if s.verified > END_VERIFY {
                    return;
                }
                let c = self.verify(st, true);
                s.goals_ok += usize::from(c.is_some());
                s.goal_cost.insert(st, c);
                if let Some(c) = c {
                    let x = s.goal_excess.entry((st.0, st.1)).or_insert(f64::INFINITY);
                    *x = x.min(c - self.goals[&st] * self.min_delay);
                }
                c
            }
        };
        if let Some(c) = cost {
            s.push(gc + c, key, DONE_OK, 0);
        }
    }

    /// A completion popped: the route is built; returned if its skew is within what phase
    /// bumps can make up, else re-queued at a price that includes the rest.
    fn pop_complete(&self, s: &mut SearchState, f: f64, key: SKey) -> Option<Result<PairRoute, String>> {
        let (env, board, pj) = (self.env, self.env.board, self.pj);
        // Skip completions superseded by a cheaper arrival at the same goal.
        if f > s.g[&key] + s.goal_cost[&key.0].unwrap_or(f64::INFINITY) + 1e-6 {
            return None;
        }
        s.attempts += 1;
        let mut chain = vec![key];
        while let Some(&p) = s.parent.get(chain.last().expect("non-empty")) {
            chain.push(p);
        }
        chain.reverse();
        let chain: Vec<Key> = chain.iter().map(|k| (k.0, k.1)).collect();
        let (src, dst) = ((&self.src.0, &self.src.1), (&self.dst.0, &self.dst.1));
        match finish(env, &self.ribs, self.li, self.pair_via.as_ref(), &self.bo, pj, &chain, src, dst, self.max_unc) {
            Ok(r) if self.cap.is_some_and(|c| path_nm(board, &r.p).max(path_nm(board, &r.n)) > c) => {
                s.last_err = Some("longer than the pair's length window allows".into());
            }
            Ok(mut r) => {
                // The ends were priced on their own skew; the legs' share (the outer leg
                // gains on every turn) is only known now. Skew the phase bumps cannot make
                // up along these legs is priced and the route re-queued, so a better
                // balanced route found meanwhile wins; within that capacity the route is
                // taken as it is.
                let skew = self.offset_ps + path_ps(board, &r.p) - path_ps(board, &r.n);
                let excess = skew.abs() - phase_capacity_ps(board, pj.class, &r);
                r.cost = f;
                if excess <= 0.0 {
                    return Some(Ok(r));
                }
                r.cost += SKEW_WEIGHT * excess * nm_per_ps(board) * self.min_delay;
                let tick = s.push(r.cost, key, FINAL, 0);
                s.finals.insert(tick, r);
            }
            Err(e) => s.last_err = Some(e),
        }
        if s.attempts > 10 {
            let err = s.last_err.take().unwrap_or_else(|| "no ribbon path".into());
            return Some(s.give_up(err));
        }
        None
    }

    /// A pair via popped: probed on both layers and, if clear, its far side queued.
    fn pop_pair_via(&self, s: &mut SearchState, key: SKey, aux: usize) {
        let (env, board, grid) = (self.env, self.env.board, self.env.grid);
        let (st, lk, sg) = key;
        let (Some(pv), Some(from), Some(to)) = (&self.pair_via, self.ribs[lk].as_ref(), self.ribs[aux].as_ref()) else {
            return;
        };
        let Some(&gc) = s.g.get(&key) else { return };
        let (i, j, dir, p_left) = st;
        let Some(legs) = pair_via_legs(from, to, (i, j), dir, p_left, pv) else { return };
        if s.off_layer >= self.budget {
            return;
        }
        // A pair via beside the start's breakout vias would clash hole-to-hole with them:
        // one connection, so nothing would negotiate them apart later.
        let mut root = key;
        while let Some(&p) = s.parent.get(&root) {
            root = p;
        }
        let clash = self.bo.verified.borrow().get(&(root.0, false)).is_some_and(|paths| {
            (0..2).any(|k| {
                let mut vias = paths[k].vias.clone();
                vias.push(crate::astar::ViaAt { at: legs[k].1, padstack: pv.ps });
                Path { segs: Vec::new(), vias }.hole_clash(env.board)
            })
        });
        if clash {
            return;
        }
        s.off_layer += 1;
        let nets = [self.pj.p.net, self.pj.n.net];
        let Some(ov_via) = *s.via_sites.entry(st).or_insert_with(|| {
            Some(env.via_eval(nets[0], pv.ps, legs[0].1)? + env.via_eval(nets[1], pv.ps, legs[1].1)?)
        }) else {
            return;
        };
        let Some(ov_old) = *s.via_sides.entry((st, lk, false)).or_insert_with(|| {
            Some(
                eval_polyline(env, nets[0], from.layer, &legs[0].0)?
                    + eval_polyline(env, nets[1], from.layer, &legs[1].0)?,
            )
        }) else {
            return;
        };
        let Some(ov_new) = *s.via_sides.entry((st, aux, true)).or_insert_with(|| {
            Some(
                eval_polyline(env, nets[0], to.layer, &legs[0].2)? + eval_polyline(env, nets[1], to.layer, &legs[1].2)?,
            )
        }) else {
            return;
        };
        let (di, dj) = DIRS[dir];
        let nb = (i + di * pv.k, j + dj * pv.k);
        let (a, b) = (grid.pt(i, j), grid.pt(nb.0, nb.1));
        let m = a.midpoint(b);
        let ng = gc
            + 2.0 * env.move_cost(lk, a, m, ov_old, (i, j))
            + 2.0 * env.move_cost(aux, m, b, ov_new, nb)
            + env.tune.via_cost * (2.0 + env.cong.pf * env.tune.pf_scale * ov_via as f64)
            + self.hop_price(pv);
        let nkey = ((nb.0, nb.1, dir, p_left), aux, self.stage_of(sg, b));
        // A length rule measures the barrels too: the hop's runs between the layers.
        let stk = board.stackup();
        let barrel = (stk.layer_z(env.layers[lk]) - stk.layer_z(env.layers[aux])).abs() as f64;
        let nlen = s.glen.get(&key).copied().unwrap_or(0.0) + octile(a, b) + barrel;
        if self.cap.is_some_and(|c| nlen + self.to_goal(b) > c) {
            s.capped += 1;
            return;
        }
        if s.g.get(&nkey).is_none_or(|&old| ng < old) {
            s.g.insert(nkey, ng);
            s.glen.insert(nkey, nlen);
            s.parent.insert(nkey, key);
            s.push(ng + self.h(b, aux, nkey.2), nkey, NODE, 0);
        }
    }

    /// A ribbon node popped: its moves (straight or one 45° turn) queued, goals reached
    /// queued for completion, and pair vias to the other layers queued unprobed.
    fn expand(&self, s: &mut SearchState, f: f64, key: SKey) -> Option<Result<PairRoute, String>> {
        let (env, grid, li) = (self.env, self.env.grid, self.li);
        let (st, lk, sg) = key;
        let gc = s.g[&key];
        let (i, j, dir, p_left) = st;
        if f > gc + self.h(grid.pt(i, j), lk, sg) + 1e-6 {
            return None; // stale: reached more cheaply since this entry was queued
        }
        // Work off the end layer (pair vias and the runs behind them) has a budget of its
        // own, so it never takes expansions from the single-layer search.
        if lk != li {
            if s.off_layer >= self.budget {
                return None;
            }
            s.off_layer += 1;
        } else {
            s.expanded += 1;
            s.max_sg = s.max_sg.max(sg);
            if s.expanded > self.budget {
                let nwp = self.waypoints.len();
                let why = if nwp > 0 {
                    format!(
                        "ribbon search budget exhausted ({}/{nwp} waypoints passed, {} off-layer)",
                        s.max_sg, s.off_layer
                    )
                } else {
                    "ribbon search budget exhausted".into()
                };
                return Some(s.give_up(why));
            }
        }
        if lk == li && sg as usize == self.waypoints.len() {
            let here = grid.pt(i, j);
            let d = self.to_goal(here);
            if s.closest.is_none_or(|(c, _)| d < c) {
                s.closest = Some((d, here));
            }
        }
        let rk = self.ribs[lk].as_ref()?;
        // The first step from an end, and the first after a pair via, goes straight: the
        // breakouts (the via's fan-in) were built for that heading.
        let via_in = s.parent.get(&key).is_some_and(|p| p.1 != lk);
        let straight = via_in || (lk == li && s.is_start.contains(&st));
        let len_here = s.glen.get(&key).copied().unwrap_or(0.0);
        let pitch = grid.pitch as f64;
        for (d, &(di, dj)) in DIRS.iter().enumerate() {
            let tn = turn(dir, d);
            if tn > 1 || (straight && d != dir) {
                continue;
            }
            let (ni, nj) = (i + di, j + dj);
            if !grid.contains(ni, nj) {
                continue;
            }
            let Some(ov) =
                *s.cache.entry(((i, j, d, p_left), lk)).or_insert_with(|| rk.move_eval((i, j), (ni, nj), d, p_left))
            else {
                continue;
            };
            let (a, b) = (grid.pt(i, j), grid.pt(ni, nj));
            let corner =
                if tn > 0 { 0.5 * pitch + env.tune.uncoupled_price * TURN_UNCOUPLED * 2.0 * rk.half } else { 0.0 };
            let ng = gc + 2.0 * env.move_cost(lk, a, b, ov, (i, j)) + corner;
            let ns = (ni, nj, d, p_left);
            let nsg = self.stage_of(sg, b);
            let nkey = (ns, lk, nsg);
            let nlen = len_here + octile(a, b);
            if self.cap.is_some_and(|c| nlen + self.to_goal(b) > c) {
                s.capped += 1;
                continue;
            }
            if s.g.get(&nkey).is_none_or(|&old| ng < old) {
                s.g.insert(nkey, ng);
                s.glen.insert(nkey, nlen);
                s.parent.insert(nkey, key);
                s.push(ng + self.h(b, lk, nsg), nkey, NODE, 0);
                let all_passed = nsg as usize == self.waypoints.len();
                if let Some(&lb) = self.goals.get(&ns).filter(|_| lk == li && all_passed && !s.is_start.contains(&ns)) {
                    // Known goal costs are exact; unknown ones start at the lower bound.
                    let (cost, k) = match s.goal_cost.get(&ns) {
                        Some(Some(c)) => (*c, DONE_OK),
                        Some(None) => continue,
                        None => (lb * self.min_delay, DONE),
                    };
                    s.push(ng + cost, nkey, k, 0);
                }
            }
        }
        // Pair vias to the other layers, from every second node along an axial heading (a
        // run needs two nodes on either side, so not from an end or straight after a via).
        if let Some(pv) = self.pair_via.as_ref().filter(|_| dir % 2 == 0 && !straight) {
            let (di, dj) = DIRS[dir];
            let nb = (i + di * pv.k, j + dj * pv.k);
            if (i * di + j * dj).rem_euclid(2) == 0 && grid.contains(nb.0, nb.1) && pv.span.contains(env.layers[lk]) {
                let (a, b) = (grid.pt(i, j), grid.pt(nb.0, nb.1));
                let m = a.midpoint(b);
                for lj in 0..env.layers.len() {
                    if lj == lk || self.ribs[lj].is_none() || !pv.span.contains(env.layers[lj]) {
                        continue;
                    }
                    let low = gc
                        + 2.0 * env.move_cost(lk, a, m, 0, (i, j))
                        + 2.0 * env.move_cost(lj, m, b, 0, nb)
                        + 2.0 * env.tune.via_cost
                        + self.hop_price(pv);
                    s.push(low + self.h(b, lj, self.stage_of(sg, b)), key, VIA, lj);
                }
            }
        }
        None
    }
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
        if let Some((lo, hi)) = crate::delay::traversed(used, board.padstack(v.padstack).layers()) {
            ps += st.via_delay_ps(lo, hi);
        }
    }
    ps
}

/// New copper either leg of the pair may still get under its length window's maximum (nm):
/// the smallest maximum of a window with one of its nets, less the copper already on the
/// board. `None` without such a window.
pub(crate) fn length_room(board: &Board, pj: &PairJob) -> Option<f64> {
    // A loss budget is a ceiling too (Bogatin SI/PI pp 460–463).
    let loss = [pj.p.net, pj.n.net].into_iter().filter_map(|n| router_core::drc::loss_length_ceiling(board, n));
    let max = board
        .length_windows
        .iter()
        .filter(|w| w.nets.contains(&pj.p.net) || w.nets.contains(&pj.n.net))
        .filter_map(|w| w.max)
        .chain(loss)
        .min()?;
    let d = crate::delay::net_delays(board, &[pj.p.net, pj.n.net]);
    Some(max as f64 - d[&pj.p.net].routed_mm().max(d[&pj.n.net].routed_mm()) * MM as f64)
}

/// Room (nm) a single-ended net has under its length ceilings (length windows' maxima and
/// its loss budget) after the copper it already has.
pub(crate) fn single_room(board: &Board, net: NetId) -> Option<f64> {
    let max = board
        .length_windows
        .iter()
        .filter(|w| w.nets.contains(&net))
        .filter_map(|w| w.max)
        .chain(router_core::drc::loss_length_ceiling(board, net))
        .min()?;
    let d = crate::delay::net_delays(board, &[net]);
    Some(max as f64 - d[&net].routed_mm() * MM as f64)
}

/// How far a pair's route runs over its length window's maximum (nm; 0 when inside or
/// without a window).
pub(crate) fn over_window(board: &Board, pj: &PairJob, r: &PairRoute) -> f64 {
    length_room(board, pj).map_or(0.0, |room| (path_nm(board, &r.p).max(path_nm(board, &r.n)) - room).max(0.0))
}

/// Length of a path (nm): its segments plus the via barrels between the layers it uses at
/// each via (what a length rule measures).
pub(crate) fn path_nm(board: &Board, p: &Path) -> f64 {
    let st = board.stackup();
    let mut len: f64 = p.segs.iter().map(|s| (s.b - s.a).length()).sum();
    for v in &p.vias {
        let used = p.segs.iter().filter(|s| s.a == v.at || s.b == v.at).map(|s| s.layer);
        if let Some((lo, hi)) = crate::delay::traversed(used, board.padstack(v.padstack).layers()) {
            len += (st.layer_z(hi) - st.layer_z(lo)).abs() as f64;
        }
    }
    len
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
    /// Breakouts whose first leg walls the second in retry through the pads' exits (only
    /// when an ordinary search found no end that breaks out).
    exits: bool,
}

impl<'e, 'a> BreakoutCtx<'e, 'a> {
    fn new(env: &'e Env<'a>, pj: &PairJob, layer: LayerId) -> Self {
        let board = env.board;
        let nets = [pj.p.net, pj.n.net];
        let gap = board.rules.class(pj.class).pair_gap(layer);
        let via_r = env
            .via_padstack(pj.p.net)
            .map_or(0, |ps| board.padstack(ps).shapes.iter().map(|(_, s)| s.bbox().width() / 2).max().unwrap_or(0));
        let pair_clear =
            env.layers.iter().map(|&l| (l, board.required_clearance(l, Some(nets[0]), Some(nets[1])))).collect();
        BreakoutCtx {
            env,
            nets,
            local: 2 * env.grid.pitch + 2 * via_r + gap,
            pair_clear,
            verified: Default::default(),
            exits: false,
        }
    }

    /// The straight stubs a long pad's exits start with (see `Env::exit_landings`), as
    /// copper of `net` at its width on each layer of `a`.
    fn exit_stubs(&self, net: NetId, a: &Access) -> Vec<Avoid> {
        let board = self.env.board;
        let class = board.rules.class(board.net(net).class);
        let snap = self.env.tune.snap.max(1);
        let mut out = Vec::new();
        for &(d, dist) in &a.exits {
            let (dx, dy) = DIRS[d];
            let step = if dx != 0 && dy != 0 { (dist as f64 / std::f64::consts::SQRT_2).ceil() as Coord } else { dist };
            let step = (step + snap - 1) / snap * snap;
            let e = a.point + Point::new(dx * step, dy * step);
            for l in a.layers.iter().filter(|&l| self.env.layer_index(l).is_some()) {
                let w = class.rule(l).trace_width.max(board.rules.limits.min_trace_width);
                out.push((l, Shape::track(a.point, e, w), None));
            }
        }
        out
    }

    /// `true` if `path` keeps the pair clearance from `partner` copper.
    fn clear_of(&self, path: &Path, partner: &[Avoid]) -> bool {
        let hc = self.env.board.rules.limits.min_hole_clearance;
        let hole_ok = |a: &Shape, b: &Shape, drill: Option<Coord>| {
            drill.is_none_or(|d| hc <= 0 || a.clearance_ok(&Shape::circle(shape_anchor(b), d / 2), hc))
        };
        self.copper(path).iter().all(|(l, s, sd)| {
            let gap = self.pair_clear.iter().find(|(pl, _)| pl == l).map_or(0, |&(_, g)| g);
            partner
                .iter()
                .all(|(pl, ps, pd)| pl != l || (s.clearance_ok(ps, gap) && hole_ok(s, ps, *pd) && hole_ok(ps, s, *sd)))
        })
    }

    /// Copper of a path as (layer, shape).
    fn copper(&self, p: &Path) -> Vec<Avoid> {
        let mut out: Vec<Avoid> = p.segs.iter().map(|s| (s.layer, Shape::track(s.a, s.b, s.width), None)).collect();
        for v in &p.vias {
            let ps = self.env.board.padstack(v.padstack);
            for (l, sh) in &ps.shapes {
                out.push((*l, sh.translated(v.at), ps.drill));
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
        copper: &[Vec<Avoid>; 2],
        extra: &[SoftItem],
    ) -> Result<[Path; 2], bool> {
        let plain = self.route_with(jobs, copper, extra, false);
        // Long pads side by side: a landing along one pad's edge can leave the partner no
        // room. When the first leg routed and walled the second in (its search proved
        // there is no way), both leave straight through their exits instead.
        let exits = jobs.iter().any(|(a, b)| !a.exits.is_empty() || !b.exits.is_empty());
        match plain {
            Err((proven, true)) if exits && self.exits => {
                self.route_with(jobs, copper, extra, true).map_err(|(p, _)| p && proven)
            }
            r => r.map_err(|(p, _)| p),
        }
    }

    fn route_with(
        &self,
        jobs: &[(Access, Access); 2],
        copper: &[Vec<Avoid>; 2],
        extra: &[SoftItem],
        exits: bool,
    ) -> Result<[Path; 2], (bool, bool)> {
        let mut proven = true;
        // A second leg proven unroutable after the first was routed.
        let mut walled = false;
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
                e.prefer_exits = exits;
                e.avoid_other_net = true;
                // The first leg keeps clear of the partner's way off a long pad (its exit
                // stubs): two long pads side by side leave the same way, and a first leg
                // cutting across the partner's exit walls it in.
                if exits && step == 0 {
                    let partner = &jobs[1 - k];
                    for a in [&partner.0, &partner.1] {
                        e.avoid.extend(self.exit_stubs(self.nets[1 - k], a));
                    }
                }
                e.avoid_gaps = self.pair_clear.clone();
                let res = route_search(&e, net, std::slice::from_ref(from), std::slice::from_ref(to));
                let path = match res {
                    Ok((path, _)) => path,
                    Err(why) => {
                        proven &= step == 0 && why == NoRoute::Exhausted;
                        walled |= step == 1 && why == NoRoute::Exhausted;
                        break;
                    }
                };
                for (l, sh, drill) in self.copper(&path) {
                    ex.push(SoftItem { net, conn: usize::MAX, layer: l, shape: sh.clone(), drill });
                    cu[k].push((l, sh, drill));
                }
                got[k] = Some(path);
            }
            if let [Some(p), Some(n)] = got {
                return Ok([p, n]);
            }
        }
        Err((proven, walled))
    }

    /// Leg `k`'s breakout `old` routed again from `from` to `to` through a layer change
    /// beside the partner's breakout vias, with as many vias as the partner's breakout,
    /// crowding no more plane voids than the partner's vias do;
    /// every such breakout that clears everything and keeps its delay within reach,
    /// shortest delay first.
    fn balance_leg(
        &self,
        k: usize,
        from: &Access,
        to: &Access,
        old: &Path,
        partner: &Path,
        partner_leg: &Path,
    ) -> Vec<Path> {
        let board = self.env.board;
        let net = self.nets[k];
        let want = partner.vias.len();
        // Phase matching absorbs a few picoseconds; a long wander it cannot.
        let ceiling = path_ps(board, old).max(path_ps(board, partner)) + BALANCE_SLACK_PS;
        let avoid = self.copper(partner_leg);
        let pitch = self.env.grid.pitch;
        let mut sites: Vec<Point> = Vec::new();
        for v in &partner.vias {
            for &(dx, dy) in &crate::grid::DIRS {
                for r in [2, 3] {
                    let w = self.env.grid.snap(v.at + Point::new(dx * r * pitch, dy * r * pitch));
                    if !sites.contains(&w) {
                        sites.push(w);
                    }
                }
            }
        }
        let Some(anchor) = partner.vias.first().map(|v| v.at) else { return Vec::new() };
        sites.sort_by_key(|&w| ((w - anchor).norm2(), w.x, w.y));
        let bounds = router_core::Rect::from_points([from.point, to.point]).map(|r| r.inflate(self.local + 3 * pitch));
        let leg_env = |spent: u32| {
            let mut e = self.env.with_extra(Vec::new());
            e.tune.budget = 20_000 * self.env.tune.lattice_scale;
            e.bounds = bounds;
            e.avoid = avoid.clone();
            e.avoid_other_net = true;
            e.avoid_gaps = self.pair_clear.clone();
            e.vias_spent = spent;
            e
        };
        let clear = |path: &Path| {
            let soft = self.env.soft;
            path.segs.iter().all(|s| soft.count(board, &Shape::track(s.a, s.b, s.width), s.layer, net) == 0)
                && path.vias.iter().all(|v| {
                    board
                        .padstack(v.padstack)
                        .shapes
                        .iter()
                        .all(|(l, sh)| soft.count(board, &sh.translated(v.at), *l, net) == 0)
                })
        };
        let start = from.layers.union(to.layers);
        // The new vias may crowd no more plane voids than the partner's hop already does.
        let crowd_cap = self.voids_crowded(self.nets[1 - k], partner);
        let mut found: Vec<(usize, f64, Path)> = Vec::new();
        for &layer in self.env.layers.iter().filter(|l| !start.contains(**l)) {
            for &w in sites.iter().take(16) {
                let mid = Access::at(w, LayerSet::single(layer), false);
                let Ok((a, _)) = route_search(&leg_env(0), net, std::slice::from_ref(from), std::slice::from_ref(&mid))
                else {
                    continue;
                };
                // A real run on the other layer: arriving there by a track, not by a via
                // dropped on the waypoint and lifted straight back.
                if a.segs.last().is_none_or(|s| s.b != w || s.layer != layer || s.a == s.b) {
                    continue;
                }
                let Ok((b, _)) = route_search(
                    &leg_env(a.vias.len() as u32),
                    net,
                    std::slice::from_ref(&mid),
                    std::slice::from_ref(to),
                ) else {
                    continue;
                };
                if b.segs.first().is_none_or(|s| s.layer != layer) {
                    continue;
                }
                let path = Path {
                    segs: a.segs.iter().chain(&b.segs).copied().collect(),
                    vias: a.vias.iter().chain(&b.vias).copied().collect(),
                };
                let distinct = path.vias.iter().enumerate().all(|(i, v)| path.vias[..i].iter().all(|u| u.at != v.at));
                if !distinct {
                    continue;
                }
                let ps = path_ps(board, &path);
                if path.vias.len() == want && ps <= ceiling && clear(&path) {
                    let crowd = self.voids_crowded(net, &path);
                    if crowd <= crowd_cap {
                        found.push((crowd, ps, path));
                    }
                }
            }
        }
        found.sort_by(|a, b| a.0.cmp(&b.0).then(a.1.total_cmp(&b.1)));
        found.into_iter().map(|f| f.2).collect()
    }

    /// Drilled items of other nets whose plane voids the path's vias would merge with or
    /// crowd to under a web of `min_trace_width` (the rule `drc::antipad_webs` warns
    /// about), on every plane layer: the balance step prefers vias among fewer of them.
    fn voids_crowded(&self, net: NetId, path: &Path) -> usize {
        let board = self.env.board;
        let st = board.stackup();
        let web = board.rules.limits.min_trace_width;
        let mut n = 0;
        for l in st.ids().filter(|&l| st.layer(l).kind != router_core::layer::LayerKind::Signal) {
            let plane = st.layer(l).plane_net.as_deref().and_then(|x| board.net_by_name(x));
            for v in &path.vias {
                let ps = board.padstack(v.padstack);
                let Some(own) = ps
                    .shapes
                    .iter()
                    .find(|(pl, _)| *pl == l)
                    .map(|(_, s)| s.bbox().width() / 2)
                    .or(ps.drill.map(|d| d / 2))
                else {
                    continue;
                };
                let void = own + board.required_clearance(l, plane, Some(net));
                let reach = 2 * void + web + board.rules.max_clearance();
                for it in board.query_rect(l, router_core::Rect::from_center(v.at, reach, reach)) {
                    let (q, other, r) = match it {
                        router_core::ItemRef::Via(id) => {
                            let o = board.via(id);
                            (
                                o.position,
                                Some(o.net),
                                o.shape_on(l).map(|s| s.bbox().width() / 2).or(o.drill.map(|d| d / 2)),
                            )
                        }
                        router_core::ItemRef::Pad(id) => {
                            let o = board.pad(id);
                            if o.drill.is_none_or(|d| d == 0) {
                                continue;
                            }
                            (o.position, o.net, o.shape_on(l).map(|s| s.bbox().width() / 2).or(o.drill.map(|d| d / 2)))
                        }
                        _ => continue,
                    };
                    let (Some(other), Some(r)) = (other, r) else { continue };
                    if other == net || Some(other) == plane {
                        continue;
                    }
                    let need = (void + web + r + board.required_clearance(l, plane, Some(other))) as i128;
                    n += usize::from((q - v.at).norm2() < need * need);
                }
                // Tentative vias (the partner's and other routes', not yet committed).
                for it in self.env.soft.holes_near(l, v.at, reach) {
                    if it.net == net || Some(it.net) == plane {
                        continue;
                    }
                    let r = it.shape.bbox().width() / 2;
                    let need = (void + web + r + board.required_clearance(l, plane, Some(it.net))) as i128;
                    n += usize::from((it.anchor() - v.at).norm2() < need * need);
                }
            }
        }
        n
    }
}

/// Where P's and N's copper come closer than the soft index allows between them (the
/// clearance between the two nets, and each drill's hole clearance), if anywhere; with
/// `strict` false, only where they overlap (a short no negotiation can undo).
fn legs_clash(
    board: &Board,
    bo: &BreakoutCtx<'_, '_>,
    pn: NetId,
    nn: NetId,
    p: &Path,
    n: &Path,
    strict: bool,
) -> Option<(LayerId, Point)> {
    let hc = board.rules.limits.min_hole_clearance;
    let (pc, nc) = (bo.copper(p), bo.copper(n));
    for (l, a, ad) in &pc {
        let (aa, abox) = (shape_anchor(a), a.bbox());
        for (m, b, bd) in &nc {
            if m != l {
                continue;
            }
            let ba = shape_anchor(b);
            let required = if strict { board.effective_clearance(*l, Some(pn), Some(nn), aa, ba) } else { 0 };
            let reach = required.max(hc) + 1;
            if !abox.inflate(reach).intersects(&b.bbox()) {
                continue;
            }
            let hole = |s: &Shape, at: Point, d: Coord| hc > 0 && !s.clearance_ok(&Shape::circle(at, d / 2), hc);
            let holes = strict && (bd.is_some_and(|d| hole(a, ba, d)) || ad.is_some_and(|d| hole(b, aa, d)));
            let close = if strict { !a.clearance_ok(b, required) } else { a.intersects(b) };
            if close || holes {
                return Some((*l, aa));
            }
        }
    }
    None
}

/// Builds exact legs and breakouts for the ribbon whose states are `chain` (start to goal,
/// both on layer index `li`; runs on other layers are joined by pair vias).
#[allow(clippy::too_many_arguments)]
fn finish(
    env: &Env<'_>,
    ribs: &[Option<Ribbon<'_, '_>>],
    li: usize,
    pair_via: Option<&PairVia>,
    bo: &BreakoutCtx<'_, '_>,
    pj: &PairJob,
    chain: &[Key],
    src: (&Access, &Access),
    dst: (&Access, &Access),
    max_unc: Option<Coord>,
) -> Result<PairRoute, String> {
    let grid = env.grid;
    let board = env.board;
    let (first, last) = (chain[0].0, chain[chain.len() - 1].0);
    let p_left = last.3;
    let (pn, nn) = (pj.p.net, pj.n.net);
    let nets = [pn, nn];
    let layer = env.layers[li];
    // Runs of states on one layer.
    let mut runs: Vec<(usize, Vec<RState>)> = Vec::new();
    for &(st, lk) in chain {
        match runs.last_mut() {
            Some((l, v)) if *l == lk => v.push(st),
            _ => runs.push((lk, vec![st])),
        }
    }
    let mut extra: Vec<SoftItem> = Vec::new();
    let mut segs: [Vec<Seg>; 2] = [Vec::new(), Vec::new()];
    let mut leg_vias: [Vec<crate::astar::ViaAt>; 2] = [Vec::new(), Vec::new()];
    let mut legs: [Vec<Point>; 2] = [Vec::new(), Vec::new()];
    // Copper of each leg, for the breakouts to keep clear of.
    let mut copper: [Vec<Avoid>; 2] = [Vec::new(), Vec::new()];
    let mut coupled_len = 0.0;
    let mut add_seg = |k: usize, lyr: LayerId, a: Point, b: Point| -> Result<(), String> {
        if a == b {
            return Ok(());
        }
        let (width, _) = env.seg_eval(nets[k], lyr, a, b, 0).ok_or("leg blocked after mitring")?;
        segs[k].push(Seg { layer: lyr, a, b, width });
        extra.push(SoftItem {
            net: nets[k],
            conn: usize::MAX,
            layer: lyr,
            shape: Shape::track(a, b, width),
            drill: None,
        });
        copper[k].push((lyr, Shape::track(a, b, width), None));
        Ok(())
    };
    let mut via_copper: Vec<(usize, LayerId, Shape, Option<Coord>)> = Vec::new();
    // Each leg's fan out of the last pair via, joined to the next run's leg there.
    let mut entry: [Option<Vec<Point>>; 2] = [None, None];
    for (r, (lk, states)) in runs.iter().enumerate() {
        let rib = ribs[*lk].as_ref().ok_or("no pair rule on a ribbon layer")?;
        let centre: Vec<Point> = crate::astar::simplify(&states.iter().map(|s| grid.pt(s.0, s.1)).collect::<Vec<_>>());
        if centre.len() < 2 {
            return Err("ribbon too short".into());
        }
        coupled_len += centre.windows(2).map(|w| (w[1] - w[0]).length()).sum::<f64>();
        let side = if p_left { rib.half } else { -rib.half };
        for (k, d) in [(0, side), (1, -side)] {
            let mut leg = offset_polyline(&centre, d, env.tune.snap);
            if let Some(mut fan) = entry[k].take() {
                join_fan(&mut fan, &mut leg, env.tune.snap);
                for w in fan.windows(2) {
                    add_seg(k, rib.layer, w[0], w[1])?;
                }
            }
            for w in leg.windows(2) {
                add_seg(k, rib.layer, w[0], w[1])?;
            }
            legs[k].extend(leg);
        }
        // The pair via into the next run.
        let Some((lj, next)) = runs.get(r + 1) else { continue };
        let (pv, to) = (pair_via.ok_or("no pair via")?, ribs[*lj].as_ref().ok_or("no pair rule on a ribbon layer")?);
        let a = states[states.len() - 1];
        let (di, dj) = DIRS[a.2];
        if (next[0].0, next[0].1, next[0].2) != (a.0 + di * pv.k, a.1 + dj * pv.k, a.2) {
            return Err("ribbon changes layer off a pair via".into());
        }
        let via = pair_via_legs(rib, to, (a.0, a.1), a.2, p_left, pv).ok_or("pair via does not fit")?;
        for (k, (old, v, new)) in via.into_iter().enumerate() {
            for w in old.windows(2) {
                add_seg(k, rib.layer, w[0], w[1])?;
            }
            leg_vias[k].push(crate::astar::ViaAt { at: v, padstack: pv.ps });
            for (l, sh) in &board.padstack(pv.ps).shapes {
                via_copper.push((k, *l, sh.translated(v), board.padstack(pv.ps).drill));
            }
            entry[k] = Some(new);
        }
        coupled_len += pv.k as f64 * grid.pitch as f64;
    }
    for (k, l, sh, drill) in via_copper {
        extra.push(SoftItem { net: nets[k], conn: usize::MAX, layer: l, shape: sh.clone(), drill });
        copper[k].push((l, sh, drill));
    }
    let [segs_p, segs_n] = segs;
    let [leg_p, leg_n] = legs;
    // Breakouts: source terminals → leg starts, leg ends → target terminals.
    let at = |p: Point| Access::at(p, LayerSet::single(layer), false);
    let mut breakout = [0.0f64; 2];
    let mut breakout_overlaps = 0;
    let mut paths: Vec<Path> = Vec::new();
    let ends = [
        [(src.0.clone(), at(leg_p[0])), (src.1.clone(), at(leg_n[0]))],
        [(at(*leg_p.last().expect("leg")), dst.0.clone()), (at(*leg_n.last().expect("leg")), dst.1.clone())],
    ];
    for (end, jobs) in ends.iter().enumerate() {
        // The breakouts this end was verified with, if they still clear the full legs.
        let key = if end == 0 { (first, false) } else { (last, true) };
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
            for (l, sh, drill) in bo.copper(&p) {
                extra.push(SoftItem { net, conn: usize::MAX, layer: l, shape: sh.clone(), drill });
                copper[k].push((l, sh, drill));
            }
            let len: f64 = p.segs.iter().map(|s| (s.b - s.a).length()).sum();
            breakout[end] = breakout[end].max(len);
            breakout_overlaps += pair_overlaps(env, net, &p);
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
    let join = |a: &Path, legs: Vec<Seg>, vias: &[crate::astar::ViaAt], b: &Path| Path {
        segs: a.segs.iter().copied().chain(legs).chain(b.segs.iter().copied()).collect(),
        vias: a.vias.iter().chain(vias).chain(&b.vias).copied().collect(),
    };
    // Pre-chamfer 90° corners (e.g. where a breakout meets its leg) as the optimiser would,
    // so phase matching sees the final geometry: mitring one leg after matching would bring
    // the skew back. Each leg keeps the pair clearance from the other.
    let mut p_path = join(&paths[0], segs_p, &leg_vias[0], &paths[2]);
    let mut n_path = join(&paths[1], segs_n, &leg_vias[1], &paths[3]);
    for k in 0..2 {
        let mut e = env.with_extra(Vec::new());
        let other = if k == 0 { &n_path } else { &p_path };
        e.avoid = bo.copper(other);
        e.avoid_other_net = true;
        e.avoid_gaps = bo.pair_clear.clone();
        if k == 0 {
            p_path = crate::astar::chamfer(&e, pn, p_path);
        } else {
            n_path = crate::astar::chamfer(&e, nn, n_path);
        }
    }
    // Breakout and ribbon vias of one leg are one connection: nothing negotiates them
    // apart. A breakout via with a pair via right beside it (a drop, then a hop) becomes
    // one via; a candidate whose own holes still clash is rejected here.
    for k in 0..2 {
        let (net, other) = if k == 0 { (pn, &n_path) } else { (nn, &p_path) };
        let mine = if k == 0 { &p_path } else { &n_path };
        if !mine.hole_clash(board) {
            continue;
        }
        let mut e = env.with_extra(Vec::new());
        e.avoid = bo.copper(other);
        e.avoid_other_net = true;
        e.avoid_gaps = bo.pair_clear.clone();
        if let Some(merged) = mine.clone().merge_clashing_vias(&e, net) {
            if k == 0 {
                p_path = merged;
            } else {
                n_path = merged;
            }
        }
    }
    if p_path.hole_clash(board) || n_path.hole_clash(board) {
        return Err("vias of one leg too close (hole to hole)".to_owned());
    }
    // The legs, breakouts and vias were built in stages; the finished pair must keep its
    // own clearance whole, as negotiation will judge it.
    // In full only for the exit-mode retry and where nothing negotiates afterwards:
    // elsewhere negotiation settles near misses better than refusing the candidate, but
    // legs that overlap (crossed at a pair via) are a short it never undoes within one job.
    let strict = bo.exits || env.strict_legs;
    if let Some((l, at)) = legs_clash(board, bo, pn, nn, &p_path, &n_path, strict) {
        return Err(format!("its legs come too close on {} at {}", board.stackup().layer(l).name, board.at_mm(at)));
    }
    // Breakout searches each keep the class's via limit; the whole leg must too.
    let max_vias = board
        .rules
        .class(board.net(pn).class)
        .max_vias
        .into_iter()
        .chain(board.rules.class(board.net(nn).class).max_vias)
        .min();
    let max_stub = board.rules.class(board.net(pn).class).max_via_stub;
    if max_stub.is_some_and(|m| p_path.max_stub(board).max(n_path.max_stub(board)) > m) {
        return Err("a leg's via leaves a stub over max_via_stub".to_owned());
    }
    if max_vias.is_some_and(|m| p_path.vias.len().max(n_path.vias.len()) > m as usize) {
        return Err(format!("a leg needs more than max_vias ({}) vias", max_vias.unwrap_or(0)));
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
        breakout_overlaps,
    })
}

/// Soft overlaps of a pair route's copper with other nets' tentative copper.
pub(crate) fn route_overlaps(env: &Env<'_>, r: &PairRoute) -> usize {
    r.paths().into_iter().map(|(net, p)| path_overlaps(env, net, p)).sum()
}

/// Overlaps of one path of `net` with the tentative copper of other differential pairs (none
/// when the environment does not say which jobs are pairs).
fn pair_overlaps(env: &Env<'_>, net: NetId, p: &Path) -> usize {
    let Some(pairs) = env.pair_jobs else { return 0 };
    let count = |shape: &Shape, layer: LayerId| {
        env.soft
            .conflicts(env.board, shape, layer, net)
            .filter(|(_, it)| pairs.get(it.conn).copied().unwrap_or(false))
            .count()
    };
    let mut n = 0;
    for s in &p.segs {
        n += count(&Shape::track(s.a, s.b, s.width), s.layer);
    }
    for v in &p.vias {
        for (l, sh) in &env.board.padstack(v.padstack).shapes {
            n += count(&sh.translated(v.at), *l);
        }
    }
    n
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
/// A coupled route of `pj` on `layer` whose ribbon passes, in order, within
/// `WAYPOINT_REACH` lattice pitches of each of `waypoints` (pair delay detours,
/// `elongate::pair_detours`), with a larger search budget than `route_pair` gives it (a
/// detour is longer). Its legs must clear each other whole (`Env::strict_legs`): the
/// detour is held while the board renegotiates round it.
pub(crate) fn ribbon_via(
    env: &Env<'_>,
    pj: &PairJob,
    layer: LayerId,
    waypoints: &[Point],
    cap: Option<f64>,
    try_exits: bool,
) -> Option<PairRoute> {
    let board = env.board;
    // A waypoint where the ribbon cannot sit (fixed copper, the edge) would only exhaust
    // the search.
    let class = board.rules.class(pj.class);
    let r = (class.rule(layer).trace_width.max(board.rules.limits.min_trace_width) + class.pair_gap(layer)) / 2
        + class.rule(layer).trace_width / 2;
    let free = |p: Point| {
        let dot = Shape::circle(p, r);
        [pj.p.net, pj.n.net].iter().all(|&n| !board.has_conflict(&dot, layer, Some(n), ProbeKind::Track))
            && crate::grid::edge_ok(board, p, board.edge_clearance(layer) + r)
    };
    if !waypoints.iter().all(|&p| free(p)) {
        return None;
    }
    let d = crate::delay::net_delays(board, &[pj.p.net, pj.n.net]);
    let offset_ps = d[&pj.p.net].total_ps() - d[&pj.n.net].total_ps();
    let span = octile(centroid(&pj.p.src), centroid(&pj.p.dst));
    let reach = (1 + (span / RIBBON_BUDGET_SPAN as f64) as usize).min(RIBBON_BUDGET_MAX);
    let budget = 4 * env.tune.budget.min(RIBBON_BUDGET * env.tune.lattice_scale) * reach * env.ribbon_boost;
    let mut e = env.with_extra(Vec::new());
    e.strict_legs = true;
    let stuck = std::cell::Cell::new(false);
    let mut last = None;
    for exits in [false, true] {
        match ribbon_search(&e, pj, layer, budget, offset_ps, cap, exits, &stuck, waypoints) {
            Ok(r) => return Some(r),
            Err(why) => {
                last = Some(why);
                if !(try_exits && stuck.replace(false)) {
                    break;
                }
            }
        }
    }
    tracing::debug!(layer = layer.0, why = last, "ribbon search");
    None
}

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
    let span = octile(centroid(&pj.p.src), centroid(&pj.p.dst));
    let reach = (1 + (span / RIBBON_BUDGET_SPAN as f64) as usize).min(RIBBON_BUDGET_MAX);
    let budget = env.tune.budget.min(RIBBON_BUDGET * env.tune.lattice_scale) * reach * env.ribbon_boost;
    // When asked to (the length repair of `route_board`), the search is bounded by the
    // pair's length window, less a margin for phase bumps and barrels the estimate misses.
    // When nothing fits under the bound the pair is routed without it.
    let cap = length_room(board, pj).map(|room| room - LENGTH_MARGIN as f64).filter(|_| env.ribbons && env.length_cap);
    let caps: &[Option<f64>] = if cap.is_some() { &[cap, None] } else { &[None] };
    let mut all_stuck = true;
    for &cap in caps {
        failed_layers = LayerSet::EMPTY;
        // Probes are independent searches with the same budget, so once a route is in hand the
        // next layers are searched ahead in parallel batches; the loop below still takes them
        // in order and stops where it would have stopped, so the result is the same.
        let mut ahead: Vec<(LayerId, RibbonResult)> = Vec::new();
        for (idx, &l) in layers.iter().enumerate() {
            // Once a route is in hand, other layers only get a short probe.
            let b = if found == 0 { budget } else { budget / 4 };
            let result = if found == 0 {
                ribbon_on(env, pj, l, b, offset_ps, cap, false)
            } else {
                if ahead.is_empty() {
                    let batch = rayon::current_num_threads().max(1);
                    let next: Vec<LayerId> = layers[idx..].iter().copied().take(batch).collect();
                    ahead = next.par_iter().map(|&nl| (nl, ribbon_on(env, pj, nl, b, offset_ps, cap, false))).collect();
                    ahead.reverse();
                }
                match ahead.pop() {
                    Some((al, r)) if al == l => r,
                    _ => ribbon_on(env, pj, l, b, offset_ps, cap, false),
                }
            };
            match result {
                Ok(mut r) => {
                    let skew = offset_ps + path_ps(board, &r.p) - path_ps(board, &r.n);
                    r.cost += SKEW_WEIGHT
                        * skew.abs()
                        * nm_per_ps(board)
                        * env.delay.iter().copied().fold(f64::INFINITY, f64::min);
                    // Ends are chosen without congestion (single-ended nets make way), but a
                    // start layer whose breakouts sit in another pair's copper (the vias of a
                    // pair on the far side of the same fingers) must lose to one whose do
                    // not: each such overlap costs like a via under the present factor.
                    r.cost += env.tune.via_cost * env.cong.pf * r.breakout_overlaps as f64;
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
                Err((e, stuck)) => {
                    failed_layers.insert(l);
                    all_stuck &= stuck;
                    reasons.push(format!("{}: {e}", board.stackup().layer(l).name));
                }
            }
        }
        if best.is_some() {
            break;
        }
    }
    // Stuck on every layer (no end broke out anywhere): breakouts that leave long pads
    // through their exits, where the first leg would wall the second in.
    if best.is_none() && all_stuck && !layers.is_empty() {
        for &l in &layers {
            if let Ok(r) = ribbon_on(env, pj, l, budget, offset_ps, None, true) {
                failed_layers.remove(l);
                best = Some((0, r));
                break;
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
            out.push(SoftItem {
                net,
                conn: usize::MAX,
                layer: s.layer,
                shape: Shape::track(s.a, s.b, s.width),
                drill: None,
            });
        }
        for v in &path.vias {
            let ps = board.padstack(v.padstack);
            for (l, sh) in &ps.shapes {
                out.push(SoftItem { net, conn: usize::MAX, layer: *l, shape: sh.translated(v.at), drill: ps.drill });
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
        breakout_overlaps: 0,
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
/// multiples of `snap`; a bump rises at most 3 widths and at most twice the pair's gap on
/// its layer (`gaps`, by layer index), so the legs stay coupled across it. Returns (bumps,
/// ps added).
fn phase_match(
    board: &mut Board,
    net: NetId,
    leg: &[Point],
    partner: &[Point],
    need_ps: f64,
    snap: Coord,
    gaps: &[Option<Coord>],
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
        let mut q_max = down(3 * t.width).max(snap);
        if let Some(g) = gaps.get(t.layer.idx()).copied().flatten() {
            // Height of a bump q steps high: q·|o|.
            q_max = q_max.min(down((2.0 * g as f64 / o.length()) as Coord));
        }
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
            // The flat top adds no length: keep it short (1.5 widths, the shortest meander
            // segment) so more bumps fit before the coupled run the group tuner needs.
            let top = up(((3 * t.width / 2) as f64 / ulen).ceil() as Coord).min(q);
            let p2 = p1 + u * top;
            let p3 = p2 + (u - o) * q;
            let pts = [a, p0, p1, p2, p3, b];
            let clear = pts.windows(2).all(|s| {
                let shape = Shape::track(s[0], s[1], t.width);
                board
                    .clearance_conflicts(&shape, t.layer, Some(net), ProbeKind::Track)
                    .into_iter()
                    .all(|it| it == router_core::ItemRef::Track(tid))
                    && crate::grid::edge_ok(board, s[1], board.edge_clearance(t.layer) + t.width / 2)
            });
            if clear {
                placed = Some(pts);
                break;
            }
        }
        let Some(pts) = placed else { continue };
        board.remove_track(tid);
        for s in pts.windows(2) {
            if let Ok(id) = board.add_track(net, t.layer, s[0], s[1], t.width, FixedState::Unfixed) {
                board.meander_tracks.insert(id);
            }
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

/// Phase bumps ([`phase_match`]) on a finished board, where the pair's route is no longer
/// at hand: each straight `Unfixed` track of `net` (longest first, tagged meanders left
/// alone) that runs beside a parallel track of `partner` on its layer, within twice the
/// pair's gap plus a width, takes bumps away from it until `need_ps` is added; only on
/// `on`, if given. Returns (bumps, ps added).
pub(crate) fn phase_bumps(
    board: &mut Board,
    net: NetId,
    partner: NetId,
    need_ps: f64,
    on: Option<LayerId>,
    snap: Coord,
) -> (usize, f64) {
    let snap = snap.max(1);
    let class = board.diff_pair_of(net).and_then(|d| board.diff_pair(d).class).unwrap_or(board.net(net).class);
    let class = board.rules.class(class);
    let gaps: Vec<Option<Coord>> = board.stackup().all().iter().map(|l| Some(class.pair_gap(l))).collect();
    let mut segs: Vec<(Point, Point, LayerId, Coord)> = board
        .tracks()
        .filter(|(id, t)| t.net == net && t.fixed == FixedState::Unfixed && !board.meander_tracks.contains(id))
        .filter(|(_, t)| on.is_none_or(|l| l == t.layer))
        .map(|(_, t)| (t.seg.a, t.seg.b, t.layer, t.width))
        .collect();
    segs.sort_by(|x, y| (y.1 - y.0).length().total_cmp(&(x.1 - x.0).length()).then((x.0, x.1).cmp(&(y.0, y.1))));
    let (mut bumps, mut added) = (0, 0.0);
    for (a, b, layer, width) in segs {
        if need_ps - added <= 0.01 {
            break;
        }
        let reach = 2.0 * gaps[layer.idx()].unwrap_or(0) as f64 + width as f64;
        let ab = b - a;
        let len = ab.length();
        if len <= 0.0 {
            continue;
        }
        // The partner's nearest parallel track overlapping this one along its direction.
        let Some(foot) = board
            .tracks()
            .filter(|(_, t)| t.net == partner && t.layer == layer)
            .filter_map(|(_, t)| {
                let d = t.seg.b - t.seg.a;
                if (ab.x as i128) * (d.y as i128) != (ab.y as i128) * (d.x as i128) {
                    return None;
                }
                let along = |q: Point| ((q - a).x as f64 * ab.x as f64 + (q - a).y as f64 * ab.y as f64) / len;
                let (s0, s1) = (along(t.seg.a), along(t.seg.b));
                if s0.max(s1) <= 0.0 || s0.min(s1) >= len {
                    return None;
                }
                let off = ((t.seg.a - a).x as f64 * ab.y as f64 - (t.seg.a - a).y as f64 * ab.x as f64) / len;
                (off.abs() > 0.0 && off.abs() <= reach).then_some(off)
            })
            .min_by(|x, y| x.abs().total_cmp(&y.abs()))
        else {
            continue;
        };
        // `foot` is the partner's signed offset to the right of a→b; the leg's away
        // direction is the opposite side.
        let (nx, ny) = (ab.y as f64 / len, -(ab.x as f64) / len);
        let q = |p: Point| Point::new(p.x + (nx * foot).round() as Coord, p.y + (ny * foot).round() as Coord);
        let (k, ps) = phase_match(board, net, &[a, b], &[q(a), q(b)], need_ps - added, snap, &gaps);
        bumps += k;
        added += ps;
    }
    (bumps, added)
}

/// Per layer, how much longer (ps) the P leg's tracks are than the N leg's.
pub(crate) fn layer_skews(board: &Board, p: NetId, n: NetId) -> Vec<(LayerId, f64)> {
    let st = board.stackup();
    st.all()
        .iter()
        .filter_map(|l| {
            let len = |net: NetId| -> f64 {
                board
                    .tracks()
                    .filter(|(_, t)| t.net == net && t.layer == l)
                    .map(|(_, t)| (t.seg.b - t.seg.a).length())
                    .sum()
            };
            let d = (len(p) - len(n)) / MM as f64 * st.layer(l).ps_per_mm();
            (d != 0.0).then_some((l, d))
        })
        .collect()
}

/// Phase matching of a routed pair whose legs differ by `skew` (P − N, ps): bumps on the
/// shorter leg where the ribbon meets its breakouts (coupled), serpentines on it for the
/// rest or when routed uncoupled. Returns the cycles added and the skew left.
fn match_skew(
    board: &mut Board,
    r: &PairRoute,
    skew: f64,
    tol: f64,
    opts: &RouteOptions,
    gaps: &[Option<Coord>],
) -> (usize, f64) {
    let snap = opts.snap.max(1);
    let (mut bumps, added) = match &r.legs {
        // Coupled: bumps on the shorter leg right where the ribbon meets its breakouts.
        Some((lp, ln)) if r.coupled => {
            let (net, leg, partner) = if skew < 0.0 { (r.p_net, lp, ln) } else { (r.n_net, ln, lp) };
            phase_match(board, net, leg, partner, skew.abs(), snap, gaps)
        }
        // Routed uncoupled: serpentines on the shorter net.
        _ => {
            let net = if skew < 0.0 { r.p_net } else { r.n_net };
            let (added, cycles) = crate::tune::lengthen(board, net, skew.abs(), snap);
            (cycles, added)
        }
    };
    let mut skew = if skew < 0.0 { skew + added } else { skew - added };
    // Bumps that did not fit (e.g. other nets' detours took the room near the fanout
    // exit): serpentines on the shorter leg make up the rest.
    if r.coupled && skew.abs() > tol {
        let net = if skew < 0.0 { r.p_net } else { r.n_net };
        let (more, cycles) = crate::tune::lengthen(board, net, skew.abs(), snap);
        bumps += cycles;
        skew = if skew < 0.0 { skew + more } else { skew - more };
    }
    (bumps, skew)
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
    // KiCad's precedence: a pair whose nets a later lane-group `skew` rule takes is held
    // to the group, not to its pair rule. The group compares every net with its longest
    // in KiCad's length model, the two legs included, so the legs are matched in that
    // model too (to a quarter of the group's limit, or the class's pair limit if
    // tighter), unless a sidecar delay tolerance replaces the length limits.
    let group_nm = [pj.p.net, pj.n.net]
        .iter()
        .filter_map(|&n| board.skew_rule_of(n).filter(|r| !r.within_diff_pairs).map(|r| r.max / 4))
        .min();
    let sidecar_ps = class.intra_pair_skew_tolerance_ps.is_some() && class.intra_pair_skew_nm.is_none();
    let skew_nm = match group_nm {
        Some(g) if !sidecar_ps => Some(class.intra_pair_skew_nm.map_or(g, |c| c.min(g))),
        _ => class.intra_pair_skew_nm,
    };
    let max_unc = class.max_uncoupled_length.map(|m| m as f64 / 1e6);
    let gaps: Vec<Option<Coord>> = board.stackup().all().iter().map(|l| Some(class.pair_gap(l))).collect();
    let Some(JobRoute::Pair(r)) = route else {
        return PairReport {
            name,
            coupled: false,
            layer: None,
            coupled_mm: 0.0,
            uncoupled_mm: 0.0,
            uncoupled_total_mm: 0.0,
            max_uncoupled_mm: max_unc,
            skew_ps_before: 0.0,
            skew_ps: 0.0,
            skew_mm: None,
            bumps: 0,
            leg_vias: [0, 0],
            note: Some(err.unwrap_or("not routed").to_owned()),
        };
    };
    // A leg laid back along its own escape (a breakout via on the escape): the doubled
    // copper and the escape's stub past the via go now, so phase matching sees the copper
    // the board keeps.
    if r.coupled {
        crate::optimize::tidy_pair_escapes(board, [r.p_net, r.n_net]);
    }
    // Pin-to-pin skew: whole nets, so the BGA escapes and via barrels on either side of the
    // routed section count too.
    let d = crate::delay::net_delays(board, &[r.p_net, r.n_net]);
    let before = d[&r.p_net].total_ps() - d[&r.n_net].total_ps();
    let mut skew = before;
    let mut bumps = 0;
    // The board before the per-layer bumps, kept when the pair is held to a KiCad length
    // skew: if the length matching below cannot meet it after them, it is tried again
    // without them (KiCad's rule is the pass / fail; per-layer skew is our refinement).
    let mut pre_layer: Option<Board> = None;
    // Skew is corrected where it arises: a layer whose legs differ by more than the
    // tolerance gets serpentines on its shorter leg on that layer (SC 10 pp 36–37, 93; TI
    // p 6), on a clone, kept only if the worst layer's skew shrinks and the pin-to-pin
    // skew gets no worse; only where two or more layers carry skew. Bumps on one layer for
    // the total then do the rest.
    if opts.phase_match {
        let worst = layer_skews(board, r.p_net, r.n_net);
        // Skew on one layer only is the total: phase bumps there keep the legs coupled.
        if worst.iter().filter(|&&(_, s)| s.abs() > tol).count() >= 2 {
            let mut trial = board.clone();
            let mut cycles = 0;
            for &(l, s) in &worst {
                if s.abs() > tol {
                    let net = if s < 0.0 { r.p_net } else { r.n_net };
                    cycles += crate::tune::lengthen_on(&mut trial, net, l, s.abs(), opts.snap.max(1)).1;
                }
            }
            let peak = |w: &[(LayerId, f64)]| w.iter().map(|x| x.1.abs()).fold(0.0, f64::max);
            let d = crate::delay::net_delays(&trial, &[r.p_net, r.n_net]);
            let total = d[&r.p_net].total_ps() - d[&r.n_net].total_ps();
            // No leg may cross a length ceiling (window maximum, loss budget) it was under.
            let ceiling = |net: NetId| {
                board
                    .length_windows
                    .iter()
                    .filter(|w| w.nets.contains(&net))
                    .filter_map(|w| w.max)
                    .chain(router_core::drc::loss_length_ceiling(board, net))
                    .min()
                    .map(|c| c as f64 / MM as f64)
            };
            let was = crate::delay::net_delays(board, &[r.p_net, r.n_net]);
            let fits = [r.p_net, r.n_net]
                .iter()
                .all(|&net| ceiling(net).is_none_or(|c| d[&net].routed_mm() <= c.max(was[&net].routed_mm())));
            // A pair held to a KiCad length skew (`skew_nm`) may not leave it, or get
            // further past it, in that length model: per-layer bumps in delay can lengthen
            // the leg that is longer in length, which the length matching below may have
            // no room to undo.
            let length_skew = |b: &Board| {
                let l = router_core::drc::kicad_lengths(b, &[r.p_net, r.n_net]);
                (l[&r.p_net] - l[&r.n_net]).abs()
            };
            let length_ok = skew_nm.is_none_or(|m| length_skew(&trial) <= length_skew(board).max(m as f64));
            if fits
                && length_ok
                && peak(&layer_skews(&trial, r.p_net, r.n_net)) < peak(&worst)
                && total.abs() <= skew.abs().max(tol)
            {
                let was = std::mem::replace(board, trial);
                if skew_nm.is_some() {
                    pre_layer = Some(was);
                }
                bumps += cycles;
                skew = total;
            }
        }
    }
    // KiCad's `skew (within_diff_pairs)` is a length: the legs are matched in its length
    // model (`drc::kicad_lengths`: copper plus the via barrels used) on a copy of the
    // stackup with one velocity everywhere (the fastest layer's, as the ps tolerance was
    // converted), so every "ps" below is length at that rate.
    let mut skew_mm = None;
    if let Some(max_nm) = skew_nm.filter(|_| opts.phase_match) {
        let length_skew = |b: &Board| {
            let l = router_core::drc::kicad_lengths(b, &[r.p_net, r.n_net]);
            l[&r.p_net] - l[&r.n_net]
        };
        let length_match = |b: &mut Board| {
            let real = b.stackup().clone();
            *b.stackup_mut() = real.uniform(crate::tune::length_dk(&real));
            let rate = b.stackup().layer(LayerId(0)).ps_per_mm() / MM as f64;
            let ls = length_skew(b) * rate;
            let tol = max_nm as f64 * rate;
            let added = if ls.abs() > tol { match_skew(b, r, ls, tol, opts, &gaps).0 } else { 0 };
            *b.stackup_mut() = real;
            added
        };
        bumps += length_match(board);
        if let Some(mut alt) = pre_layer.take().filter(|_| length_skew(board).abs() > max_nm as f64) {
            let alt_bumps = length_match(&mut alt);
            if length_skew(&alt).abs() < length_skew(board).abs() {
                *board = alt;
                bumps = alt_bumps;
            }
        }
        skew_mm = Some(length_skew(board) / MM as f64);
        let d = crate::delay::net_delays(board, &[r.p_net, r.n_net]);
        skew = d[&r.p_net].total_ps() - d[&r.n_net].total_ps();
    } else if opts.phase_match && skew.abs() > tol {
        let (b, left) = match_skew(board, r, skew, tol, opts, &gaps);
        bumps = b;
        skew = left;
    }
    PairReport {
        name,
        coupled: r.coupled,
        layer: r.layer.map(|l| board.stackup().layer(l).name.clone()),
        coupled_mm: r.coupled_len / 1e6,
        uncoupled_mm: r.breakout[0].max(r.breakout[1]) / 1e6,
        uncoupled_total_mm: router_core::drc::uncoupled_length(board, r.p_net, r.n_net).0 / 1e6,
        max_uncoupled_mm: max_unc,
        skew_ps_before: before,
        skew_ps: skew,
        skew_mm,
        bumps,
        leg_vias: [r.p.vias.len(), r.n.vias.len()],
        note: r.note.clone(),
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn a_fan_out_of_a_pair_via_joins_a_leg_that_turns_at_once() {
        let pt = |x, y| Point::new(x, y);
        // Outer leg: the turn's corner lies ahead of the fan's end: both meet there.
        let mut fan = vec![pt(0, 0), pt(75, 75), pt(100, 75)];
        let mut leg = vec![pt(259, 159), pt(500, -82)];
        super::join_fan(&mut fan, &mut leg, 1);
        assert_eq!(fan.last(), leg.first());
        assert_eq!(leg[0], pt(343, 75));
        // Inner leg: the corner lies behind the fan's last bend: a straight link.
        let mut fan = vec![pt(0, 0), pt(75, 75), pt(100, 75)];
        let mut leg = vec![pt(-59, 141), pt(200, -118)];
        super::join_fan(&mut fan, &mut leg, 1);
        assert_eq!(fan.last(), leg.first());
    }

    use super::*;

    /// A leg splits at its ribbon's first and last vertices; a via goes with the breakout
    /// whose point it sits on, including the breakout's drop at the ribbon's first vertex.
    #[test]
    fn legs_split_into_breakouts_and_ribbon() {
        use crate::astar::{Seg, ViaAt};
        let (f, b) = (LayerId(0), LayerId(1));
        let seg = |l, a: (i64, i64), c: (i64, i64)| Seg {
            layer: l,
            a: Point::new(a.0, a.1),
            b: Point::new(c.0, c.1),
            width: 100,
        };
        let via = |x, y| ViaAt { at: Point::new(x, y), padstack: Default::default() };
        let leg = Path {
            segs: vec![
                seg(f, (0, 0), (1_000, 0)),
                seg(b, (1_000, 0), (9_000, 0)),
                seg(b, (9_000, 0), (9_500, 500)),
                seg(f, (9_500, 500), (10_000, 500)),
            ],
            vias: vec![via(1_000, 0), via(9_500, 500), via(5_000, 0)],
        };
        let [src, mid, dst] = split_leg(&leg, Point::new(1_000, 0), Point::new(9_000, 0)).unwrap();
        assert_eq!((src.segs.len(), mid.segs.len(), dst.segs.len()), (1, 1, 2));
        assert_eq!(src.vias, vec![via(1_000, 0)]);
        assert_eq!(mid.vias, vec![via(5_000, 0)]);
        assert_eq!(dst.vias, vec![via(9_500, 500)]);
        // A vertex that is not a segment end: no split.
        assert!(split_leg(&leg, Point::new(1_500, 0), Point::new(9_000, 0)).is_none());
    }

    /// Waypoints send a ribbon through a bump: a straight pair across an empty board gains
    /// about twice the bump's height and stays coupled.
    #[test]
    fn waypoints_send_a_ribbon_through_a_bump() {
        use crate::access::Conn;
        use crate::astar::Congestion;
        use crate::soft::SoftIndex;
        use router_core::rules::{LayerRule, NetClass, Rules};
        use router_core::units::UM;
        use router_core::{Polygon, Rect, Stackup};
        let mm = |x: f64, y: f64| Point::new((x * 1e6) as Coord, (y * 1e6) as Coord);
        let rules = Rules::new(NetClass::new("default", LayerRule::new(150 * UM, 150 * UM)));
        let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, mm(30.0, 20.0)));
        let mut b = Board::new("bump", Stackup::kicad_signal(2), rules, outline);
        let class = b.rules.add_class(NetClass::new("diff", LayerRule::diff(150 * UM, 150 * UM, 200 * UM)));
        let (p, n) = (b.add_net("CLK_P", Some(class)).unwrap(), b.add_net("CLK_N", Some(class)).unwrap());
        let pair = b.add_diff_pair("CLK", p, n, None).unwrap();
        let at = |q: Point| vec![Access::at(q, LayerSet::single(LayerId(0)), false)];
        let conn = |net, y: f64| Conn { net, src: at(mm(2.0, y)), dst: at(mm(28.0, y)), est: 26.0 * MM as f64 };
        let pj = PairJob { pair, class, p: conn(p, 10.0), n: conn(n, 10.35) };
        let grid = crate::grid::Grid::aligned(b.outline().bbox(), 200 * UM, Point::ORIGIN);
        let soft = SoftIndex::new(b.stackup().len(), b.rules.max_clearance());
        let cong = Congestion::default();
        let env =
            Env::new(&b, &grid, &soft, &cong, crate::pathfinder::tune(&crate::pathfinder::RouteOptions::default()));
        let plain = ribbon_via(&env, &pj, LayerId(0), &[], None, false).expect("plain ribbon");
        // Feet on the centre line, corners 4 mm up plus the waypoint reach.
        let up = 10.175 + 4.0 + WAYPOINT_REACH * 0.2;
        let wps = [mm(10.0, 10.175), mm(10.0, up), mm(20.0, up), mm(20.0, 10.175)];
        let bumped = ribbon_via(&env, &pj, LayerId(0), &wps, None, false).expect("bumped ribbon");
        assert!(bumped.coupled);
        let added = (path_nm(&b, &bumped.p) - path_nm(&b, &plain.p)) / MM as f64;
        assert!((7.0..=9.5).contains(&added), "bump added {added:.2} mm");
    }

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
