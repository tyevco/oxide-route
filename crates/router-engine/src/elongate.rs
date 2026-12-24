//! Delay-aware detours: match-group members that are well short of their group's target
//! delay are re-routed through waypoints so the route itself lands just under the target,
//! instead of relying on serpentines alone (which need room the corridor may not have).
//!
//! **Shape.** For a member short by `Δ` ps, the stretch of its route outside component
//! courtyards (from `E1`, where it leaves the first courtyard margin, to `E2`) is replaced by
//! `k` rectangular bumps of height `h` on one side of the `E1 → E2` baseline (`k = 1…3`,
//! both sides, inset from both ends). A bump adds about `2h`, so `h` starts at `ΔL / 2k`
//! (`ΔL` = the extra length worth `Δ` at the member's own ps/mm) and is refined from what
//! the routed legs really add. Each leg between consecutive waypoints is an ordinary A*
//! search (it may weave around obstacles or change layers) that keeps
//! `meander_gap_multiplier` widths from the member's earlier legs and turns by at most 90°
//! where it continues the previous leg. Corners are chamfered as the post-route optimiser
//! would, so the delay measured is the delay kept. Candidate delays are whole-net delays
//! computed exactly as [`crate::delay::net_delays`] does (escapes, via barrels).
//!
//! **Window.** A member aims at `target − tolerance/2` and is never allowed past
//! `target − tolerance/10`: an overshoot would raise the target for the whole group.
//!
//! **Two stages** (after plain negotiation has converged):
//! 1. *Negotiated.* Short members are re-routed inside PathFinder: each pass, a member takes
//!    the cheapest of its plain route and its detour candidates, where a candidate's score
//!    is its search cost (overlaps with other nets priced as usual) plus 3× the cost of the
//!    track length it falls short of the aim by. Other nets negotiate around the detours,
//!    so the corridor can reorganise. Group members that set or already meet the target are
//!    frozen meanwhile, so no target moves. If this stage cannot converge it is abandoned
//!    (its conflicts are settled by plain negotiation, or the plain routes are restored).
//! 2. *Greedy.* Members still short try conflict-free detours, largest shortfall first, for
//!    up to three rounds, with several insets and partial heights so a member can nest a
//!    bump inside a neighbour's.
//!
//! References, pairs and members already close to the target are never detoured; the
//! serpentine tuner trims what is left.

use rayon::prelude::*;
use router_core::board::ProbeKind;
use router_core::ids::NetId;
use router_core::units::{Coord, MM};
use router_core::{Board, LayerId, LayerSet, Point, Rect, Shape};

use crate::access::Access;
use crate::astar::{Env, Path, merge, route_with_cost};
use crate::grid::{DIRS, dir_of};
use crate::pathfinder::{Job, JobRoute, Negotiation, register, split_by_zone};

/// Lowest present-overlap scale a short member's searches get (the member furthest from
/// its target, relative to the group tolerance).
const MIN_DELAY_PRIORITY: f64 = 0.1;

/// Candidates a pair delay detour tries, best first, until one survives renegotiation.
const PAIR_DETOUR_TRIES: usize = 3;

/// A detour that was taken.
#[derive(Clone, Debug, PartialEq)]
pub struct DetourReport {
    /// Net name.
    pub net: String,
    /// Match group.
    pub group: String,
    /// Delay short of the group's target before the detour (ps).
    pub short_ps: f64,
    /// Delay the detour added (ps).
    pub added_ps: f64,
}

/// A match-group member short of its group's target.
struct Shortfall {
    group: usize,
    net: NetId,
    target_ps: f64,
    short_ps: f64,
    tolerance_ps: f64,
    gap_mult: f64,
}

/// Members (single-ended) short of their group's target by more than `frac` of the group
/// tolerance (and at least 0.5 ps), from the routes as they stand (whole nets: escapes
/// included).
fn shortfalls<'r>(board: &Board, routes: impl IntoIterator<Item = &'r JobRoute>, frac: f64) -> Vec<Shortfall> {
    unit_shortfalls(board, routes, frac, false)
}

/// [`shortfalls`] of single-ended members, or with `pairs` of differential pairs (a pair
/// unit's delay is its slower leg's; `net` is its P net).
fn unit_shortfalls<'r>(
    board: &Board,
    routes: impl IntoIterator<Item = &'r JobRoute>,
    frac: f64,
    pairs: bool,
) -> Vec<Shortfall> {
    if board.match_groups.is_empty() {
        return Vec::new();
    }
    let mut b = board.clone();
    crate::pathfinder::commit(&mut b, routes);
    let mut out = Vec::new();
    for (gi, g) in board.match_groups.iter().enumerate() {
        let mut units: Vec<Vec<NetId>> = Vec::new();
        for net in g.reference.into_iter().chain(g.nets.iter().copied()) {
            let u = match board.diff_pair_of(net).map(|id| board.diff_pair(id)) {
                Some(d) => vec![d.p, d.n],
                None => vec![net],
            };
            if !units.contains(&u) {
                units.push(u);
            }
        }
        let all: Vec<NetId> = units.iter().flatten().copied().collect();
        let d = crate::delay::net_delays(&b, &all);
        let unit_ps: Vec<f64> =
            units.iter().map(|u| u.iter().map(|n| d[n].total_ps()).fold(f64::MIN, f64::max)).collect();
        let target = unit_ps.iter().copied().fold(f64::MIN, f64::max);
        for (u, &ps) in units.iter().zip(&unit_ps) {
            let short = target - ps;
            if (u.len() == 2) == pairs && short > (frac * g.tolerance_ps).max(0.5) {
                out.push(Shortfall {
                    group: gi,
                    net: u[0],
                    target_ps: target,
                    short_ps: short,
                    tolerance_ps: g.tolerance_ps,
                    gap_mult: g.meander_gap_multiplier.max(1.0),
                });
            }
        }
    }
    out.sort_by(|a, b| b.short_ps.total_cmp(&a.short_ps));
    out
}

/// The net's copper on the board (escapes, pads, locked wiring), so a candidate route's
/// whole-net delay can be computed exactly as [`crate::delay::net_delays`] would.
pub(crate) struct NetCopper {
    tracks: Vec<(LayerId, Point, Point)>,
    /// Position and layer span.
    vias: Vec<(Point, router_core::LayerSet)>,
    pads: Vec<(LayerId, Shape)>,
}

impl NetCopper {
    fn of(board: &Board, net: NetId) -> Self {
        NetCopper {
            tracks: board.tracks().filter(|(_, t)| t.net == net).map(|(_, t)| (t.layer, t.seg.a, t.seg.b)).collect(),
            vias: board.vias().filter(|(_, v)| v.net == net).map(|(_, v)| (v.position, v.layers)).collect(),
            pads: board
                .net(net)
                .pads
                .iter()
                .flat_map(|&p| {
                    let pad = board.pad(p);
                    pad.layers.iter().filter_map(move |l| pad.shape_on(l).map(|s| (l, s.clone())))
                })
                .collect(),
        }
    }

    /// Delay of the net with `path` added: tracks at their layer's ps/mm plus, per via, the
    /// barrel between the outermost layers used there (tracks ending at it, pads covering it).
    fn delay_with(&self, board: &Board, path: &Path) -> f64 {
        let st = board.stackup();
        let tracks: Vec<(LayerId, Point, Point)> =
            self.tracks.iter().copied().chain(path.segs.iter().map(|s| (s.layer, s.a, s.b))).collect();
        let mut trace: f64 = tracks.iter().map(|&(l, a, b)| st.trace_delay_ps(l, (b - a).length())).sum();
        // Where the path runs back over the net's own copper (a breakout along its escape),
        // commit's tidy removes the doubled stretch and the escape's stub past the join.
        for s in &path.segs {
            let u = s.b - s.a;
            let len = u.length();
            if len == 0.0 {
                continue;
            }
            for &(l, a, b) in &self.tracks {
                if l != s.layer || u.cross(b - a) != 0 || u.cross(a - s.a) != 0 {
                    continue;
                }
                let along = |p: Point| (p - s.a).dot(u) as f64 / len;
                let (oa, ob) = (along(a), along(b));
                let overlap = len.min(oa.max(ob)) - 0f64.max(oa.min(ob));
                if overlap > 0.0 {
                    trace -= 2.0 * st.trace_delay_ps(l, overlap);
                }
            }
        }
        let vias: f64 = self
            .vias
            .iter()
            .copied()
            .chain(path.vias.iter().map(|v| (v.at, board.padstack(v.padstack).layers())))
            .map(|(p, span)| {
                let used = tracks
                    .iter()
                    .filter(|t| t.1 == p || t.2 == p)
                    .map(|t| t.0)
                    .chain(self.pads.iter().filter(|(_, s)| s.contains_point(p)).map(|(l, _)| *l));
                crate::delay::traversed(used, span).map_or(0.0, |(lo, hi)| st.via_delay_ps(lo, hi))
            })
            .sum();
        trace + vias
    }
}

/// First and last points of the path outside the zone.
fn free_ends(path: &Path, zone: &[Rect]) -> Option<(Point, Point)> {
    let pieces: Vec<(Point, Point)> =
        path.segs.iter().flat_map(|s| split_by_zone(zone, s.a, s.b)).filter(|x| x.2).map(|(a, b, _)| (a, b)).collect();
    Some((pieces.first()?.0, pieces.last()?.1))
}

/// Same-net copper of earlier legs, clipped back by `r0` around the waypoint `w` the next
/// leg starts from (so it can leave the waypoint).
fn avoid_list(legs: &[Path], w: Point, r0: f64) -> Vec<crate::astar::Avoid> {
    let mut out = Vec::new();
    for s in legs.iter().flat_map(|p| p.segs.iter()) {
        let (mut a, mut b) = (s.a, s.b);
        for (near, far) in [(&mut a, s.b), (&mut b, s.a)] {
            if *near == w {
                let l = (far - w).length();
                if l <= r0 {
                    *near = far;
                } else {
                    let t = r0 / l;
                    let d = far - w;
                    *near = w + Point::new((d.x as f64 * t).round() as Coord, (d.y as f64 * t).round() as Coord);
                }
            }
        }
        if a != b {
            out.push((s.layer, Shape::track(a, b, s.width), None));
        }
    }
    out
}

/// What a member's detour aims for, fixed when the member is planned: the baseline of its
/// route outside the courtyards and an absolute window for its whole-net delay.
#[derive(Clone)]
pub(crate) struct Plan {
    net: NetId,
    group: usize,
    src: Vec<Access>,
    dst: Vec<Access>,
    /// Baseline start, vector and snapped octilinear direction.
    e1: Point,
    v: Point,
    d: usize,
    /// Extra length the planned route already had over the baseline (nm).
    extra0: f64,
    /// Delay of the planned route (ps), and of the rest of the net (other connections).
    full0: f64,
    offset: f64,
    w: Coord,
    ps_per_nm: f64,
    copper: std::sync::Arc<NetCopper>,
    /// Whole-net delay window: within tolerance from `lo`, aim at `aim`, never above `hi`.
    lo: f64,
    aim: f64,
    hi: f64,
    short0: f64,
    gap: Coord,
    r0: f64,
    /// Scale of the present-overlap price for this member's searches: members further
    /// short of their target pay less, so neighbours that need less length yield the room.
    pf_scale: f64,
}

/// A detour shape: bumps of height `h` inset `inset_mm` from both ends of the baseline, on
/// side `side` (2 = left, 6 = right of the baseline direction).
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct BumpShape {
    inset_mm: f64,
    bumps: usize,
    side: usize,
    h: f64,
}

/// A routed candidate: path, whole-net delay, search cost and the shape (`None` = the
/// plain route).
struct Candidate {
    path: Path,
    full: f64,
    cost: f64,
    shape: Option<BumpShape>,
}

/// Plans for every member short of its group's target by more than `frac` of the
/// tolerance (indexed by job).
pub(crate) fn plans(neg: &Negotiation<'_>, frac: f64) -> Vec<Option<Plan>> {
    let board = neg.board;
    let mut out: Vec<Option<Plan>> = vec![None; neg.jobs.len()];
    for sf in shortfalls(board, neg.routes(), frac) {
        let Some(k) = (0..neg.jobs.len()).find(|&k| matches!(&neg.jobs[k], Job::Single(c) if c.net == sf.net)) else {
            continue;
        };
        if let Some(p) = plan(neg, k, &sf) {
            out[k] = Some(p);
        }
    }
    out
}

fn plan(neg: &Negotiation<'_>, k: usize, sf: &Shortfall) -> Option<Plan> {
    let board = neg.board;
    let pitch = neg.grid.pitch;
    let (Job::Single(conn), Some(JobRoute::Single(_, cur))) = (&neg.jobs[k], &neg.state[k].route) else { return None };
    let (e1, e2) = free_ends(cur, &neg.zone)?;
    let (e1, e2) = (neg.grid.snap(e1), neg.grid.snap(e2));
    let v = e2 - e1;
    if v.length() < (4 * pitch) as f64 {
        return None;
    }
    let ang = (v.y as f64).atan2(v.x as f64);
    let d = ((ang / std::f64::consts::FRAC_PI_4).round() as i64).rem_euclid(8) as usize;
    let w = cur.segs.iter().map(|s| s.width).max().unwrap_or(pitch);
    let len: f64 = cur.segs.iter().map(|s| (s.b - s.a).length()).sum();
    if len <= 0.0 {
        return None;
    }
    let ps_per_nm =
        cur.segs.iter().map(|s| board.stackup().trace_delay_ps(s.layer, (s.b - s.a).length())).sum::<f64>() / len;
    let free_len: f64 = cur
        .segs
        .iter()
        .flat_map(|s| split_by_zone(&neg.zone, s.a, s.b))
        .filter(|x| x.2)
        .map(|(a, b, _)| (b - a).length())
        .sum();
    let copper = NetCopper::of(board, sf.net);
    let own = copper.delay_with(board, cur);
    let full0 = sf.target_ps - sf.short_ps;
    let tol = sf.tolerance_ps.max(0.5);
    let gap = (sf.gap_mult * w as f64) as Coord;
    Some(Plan {
        net: sf.net,
        group: sf.group,
        src: conn.src.clone(),
        dst: conn.dst.clone(),
        e1,
        v,
        d,
        extra0: (free_len - crate::grid::octile(e1, e2)).max(0.0),
        full0,
        offset: full0 - own,
        w,
        ps_per_nm,
        copper: std::sync::Arc::new(copper),
        lo: sf.target_ps - tol,
        aim: sf.target_ps - 0.5 * tol.min(sf.short_ps),
        hi: sf.target_ps - 0.1 * tol,
        short0: sf.short_ps,
        gap,
        r0: (gap + 2 * w + pitch) as f64,
        pf_scale: (tol / sf.short_ps).clamp(MIN_DELAY_PRIORITY, 1.0),
    })
}

/// Waypoints of a bump shape, if they are inside the board and outside the zone.
fn waypoints(neg: &Negotiation<'_>, plan: &Plan, s: &BumpShape) -> Option<Vec<Point>> {
    let pitch = neg.grid.pitch;
    let inner = neg.board.outline().bbox().inflate(-MM);
    if s.bumps == 0 {
        // One waypoint on the ellipse with the free ends as foci: every point of it adds
        // the same length (`h`) to the straight run, so the angle (`side` of
        // `ELLIPSE_STEPS`) only chooses where the detour goes, e.g. into free board space
        // beside a packed corridor.
        if s.h < 2.0 * pitch as f64 {
            return None;
        }
        let d = plan.v.length();
        let (a, half) = ((d + s.h) / 2.0, d / 2.0);
        let b = (a * a - half * half).max(0.0).sqrt();
        let phi = (s.side as f64 + 0.5) * std::f64::consts::TAU / ELLIPSE_STEPS as f64;
        let (ux, uy) = (plan.v.x as f64 / d, plan.v.y as f64 / d);
        let (x, y) = (a * phi.cos(), b * phi.sin());
        let c = plan.e1 + Point::new(plan.v.x / 2, plan.v.y / 2);
        let p = neg.grid.snap(c + Point::new((x * ux - y * uy).round() as Coord, (x * uy + y * ux).round() as Coord));
        return (inner.contains(p) && !neg.zone.iter().any(|z| z.contains(p))).then(|| vec![p]);
    }
    let inset = s.inset_mm * MM as f64 / plan.v.length();
    if inset > 0.35 || s.h < 2.0 * pitch as f64 {
        return None;
    }
    let (nx, ny) = DIRS[(plan.d + s.side) % 8];
    let nlen = ((nx * nx + ny * ny) as f64).sqrt();
    let off = Point::new((nx as f64 * s.h / nlen).round() as Coord, (ny as f64 * s.h / nlen).round() as Coord);
    let parts = (2 * s.bumps - 1) as f64;
    let (e1, v) = (plan.e1, plan.v);
    let at = |t: f64| {
        let t = inset + (1.0 - 2.0 * inset) * t;
        e1 + Point::new((v.x as f64 * t).round() as Coord, (v.y as f64 * t).round() as Coord)
    };
    let mut wps = Vec::new();
    for b in 0..s.bumps {
        let (t0, t1) = (2.0 * b as f64 / parts, (2 * b + 1) as f64 / parts);
        wps.extend([at(t0), at(t0) + off, at(t1) + off, at(t1)].map(|p| neg.grid.snap(p)));
    }
    wps.iter().all(|p| inner.contains(*p) && !neg.zone.iter().any(|z| z.contains(*p))).then_some(wps)
}

/// Waypoint angles tried around a detour's ellipse.
const ELLIPSE_STEPS: usize = 8;

/// Single-waypoint detours on the free ends' ellipse, one per angle, sized for the plan's
/// aim (see [`waypoints`]): they reach free space in any direction, where bumps on the
/// straight run must find it beside the run.
fn ellipse_shapes(plan: &Plan) -> Vec<BumpShape> {
    let h = plan.extra0 + (plan.aim - plan.full0) / plan.ps_per_nm;
    (0..ELLIPSE_STEPS).map(|side| BumpShape { inset_mm: 0.0, bumps: 0, side, h }).collect()
}

/// Bump height that should land on the plan's aim with `bumps` bumps (from the length
/// estimate; refined from measurements by the callers).
fn initial_height(plan: &Plan, bumps: usize) -> f64 {
    (plan.extra0 + (plan.aim - plan.full0) / plan.ps_per_nm) / (2.0 * bumps as f64)
}

/// Routes one shape with up to `attempts` height refinements towards the aim. In strict
/// mode only conflict-free routes count; partial (lower) bumps are tried when the full one
/// does not fit. Returns the best candidate under the window's ceiling.
fn try_shape(neg: &Negotiation<'_>, plan: &Plan, mut s: BumpShape, strict: bool, attempts: usize) -> Option<Candidate> {
    let full_h = s.h;
    let mut partial = [0.6, 0.35, 0.2, 0.1].into_iter();
    let mut best: Option<Candidate> = None;
    for _ in 0..attempts + 2 {
        let routed = waypoints(neg, plan, &s).and_then(|wps| {
            if strict && !wps.iter().all(|&p| node_free(neg, plan.net, p, plan.w)) {
                return None;
            }
            detour(neg, plan, &wps, strict)
        });
        let Some((path, cost)) = routed else {
            match partial.next() {
                Some(f) if strict && best.is_none() => {
                    s.h = full_h * f;
                    continue;
                }
                _ => break,
            }
        };
        let full = plan.offset + plan.copper.delay_with(neg.board, &path);
        if full <= plan.hi && best.as_ref().is_none_or(|b| full > b.full) {
            best = Some(Candidate { path, full, cost, shape: Some(s) });
        }
        if best.as_ref().is_some_and(|b| b.full >= plan.lo) {
            break;
        }
        // The added length grows about linearly with the height.
        let have = plan.extra0 + (full - plan.full0) / plan.ps_per_nm;
        let want = plan.extra0 + (plan.aim - plan.full0) / plan.ps_per_nm;
        s.h *= (want / have.max(1.0)).clamp(0.3, 3.0);
    }
    best
}

/// All shapes for one inset, evaluated in parallel.
fn shapes_at(plan: &Plan, inset_mm: f64) -> Vec<BumpShape> {
    (1..=3usize)
        .flat_map(|bumps| [2usize, 6].map(|side| BumpShape { inset_mm, bumps, side, h: initial_height(plan, bumps) }))
        .collect()
}

/// Negotiated routing of a member with a delay goal: the cheapest of the plain route and the
/// detour candidates, where a candidate's score is its search cost (overlaps priced as
/// usual) plus a penalty for falling short of the aim. With a cached shape only that shape
/// is re-routed; a full search runs when `full` or when it no longer routes.
pub(crate) fn route_goal(
    neg: &Negotiation<'_>,
    plan: &Plan,
    cached: Option<BumpShape>,
    full: bool,
    boost: usize,
) -> Option<(Path, Option<BumpShape>)> {
    let fastest = neg
        .board
        .stackup()
        .routable()
        .iter()
        .map(|l| neg.board.stackup().layer(l).ps_per_mm())
        .fold(f64::INFINITY, f64::min);
    // Missing 1 ps costs as much as three times the track length worth 1 ps.
    let lambda = 3.0 * MM as f64 / fastest;
    // Over the ceiling is never chosen unless nothing else routes (the plain route always
    // stays available, so a member never ends up unrouted).
    let score =
        |c: &Candidate| c.cost + lambda * (plan.aim - c.full).max(0.0) + if c.full > plan.hi { 1e18 } else { 0.0 };
    let mut cands: Vec<Candidate> = Vec::new();
    let mut tn = neg.tune;
    tn.budget = neg.tune.budget.saturating_mul(boost);
    tn.pf_scale = plan.pf_scale;
    let env = Env::new(neg.board, &neg.grid, &neg.soft, &neg.cong, tn);
    let plain = route_with_cost(&env, plan.net, &plan.src, &plan.dst)
        .or_else(|| route_with_cost(&env, plan.net, &plan.dst, &plan.src));
    if let Some((path, cost)) = plain {
        let full = plan.offset + plan.copper.delay_with(neg.board, &path);
        cands.push(Candidate { path, full, cost, shape: None });
    }
    let cached_ok = cached.and_then(|s| try_shape(neg, plan, s, false, 1));
    match cached_ok {
        Some(c) if !full => cands.push(c),
        _ => {
            let shapes: Vec<BumpShape> =
                [1.0, 2.0].iter().flat_map(|&i| shapes_at(plan, i)).chain(ellipse_shapes(plan)).collect();
            cands.extend(shapes.par_iter().filter_map(|&s| try_shape(neg, plan, s, false, 2)).collect::<Vec<_>>());
        }
    }
    let mut best = cands.into_iter().min_by(|a, b| score(a).total_cmp(&score(b)))?;
    if best.full > plan.hi && plan.pf_scale > MIN_DELAY_PRIORITY {
        // Every candidate overshoots: members with priority pushed this one around. An
        // overshoot would raise the whole group's target, which is worse than any one
        // shortfall, so its plain route takes top priority instead.
        tn.pf_scale = MIN_DELAY_PRIORITY;
        let env = Env::new(neg.board, &neg.grid, &neg.soft, &neg.cong, tn);
        let plain = route_with_cost(&env, plan.net, &plan.src, &plan.dst)
            .or_else(|| route_with_cost(&env, plan.net, &plan.dst, &plan.src));
        if let Some((path, cost)) = plain {
            let full = plan.offset + plan.copper.delay_with(neg.board, &path);
            if full < best.full {
                best = Candidate { path, full, cost, shape: None };
            }
        }
    }
    Some((best.path, best.shape))
}

/// `true` per job that routes a match-group member (any unit: single or pair).
pub(crate) fn group_jobs(neg: &Negotiation<'_>) -> Vec<bool> {
    let board = neg.board;
    let mut members: Vec<NetId> = Vec::new();
    for g in &board.match_groups {
        for net in g.reference.into_iter().chain(g.nets.iter().copied()) {
            members.push(net);
            if let Some(d) = board.diff_pair_of(net).map(|id| board.diff_pair(id)) {
                members.extend([d.p, d.n]);
            }
        }
    }
    neg.jobs
        .iter()
        .map(|j| match j {
            Job::Single(c) => members.contains(&c.net),
            Job::Pair(p) => members.contains(&p.p.net) || members.contains(&p.n.net),
        })
        .collect()
}

/// Greedy, conflict-free detours for members still short (see the module docs). Returns
/// the members whose route changed.
///
/// Up to three rounds: a member whose bumps were blocked may succeed once its neighbours
/// have moved (an outer member's bump frees its lane, and the next member can nest a bump
/// inside it, which is why several insets and partial heights are tried).
pub(crate) fn elongate(neg: &mut Negotiation<'_>) -> usize {
    let mut changed_total = 0;
    for round in 0..3 {
        let mut changed = false;
        for (k, plan) in plans(neg, 0.5).into_iter().enumerate() {
            let Some(plan) = plan else { continue };
            // After the first round, only members still outside their tolerance retry.
            if round > 0 && plan.full0 >= plan.lo {
                continue;
            }
            neg.soft.remove_conn(k);
            let mut best: Option<Candidate> = None;
            // Bumps at three insets, then waypoints around the ellipse (`None` below).
            for inset_mm in [Some(1.0), Some(1.8), Some(2.6), None] {
                let shapes = inset_mm.map_or_else(|| ellipse_shapes(&plan), |i| shapes_at(&plan, i));
                let found: Vec<Candidate> = {
                    let n: &Negotiation<'_> = neg;
                    shapes.par_iter().filter_map(|&s| try_shape(n, &plan, s, true, 3)).collect()
                };
                for c in found {
                    if c.full > plan.full0 + 0.2 * plan.short0 && best.as_ref().is_none_or(|b| c.full > b.full) {
                        best = Some(c);
                    }
                }
                if best.as_ref().is_some_and(|b| b.full >= plan.lo) {
                    break; // within tolerance
                }
            }
            if let Some(c) = best {
                neg.state[k].route = Some(JobRoute::Single(plan.net, c.path));
                changed = true;
                changed_total += 1;
            }
            if let Some(JobRoute::Single(_, p)) = &neg.state[k].route {
                register(neg.board, &mut neg.soft, k, plan.net, p);
            }
        }
        if !changed {
            break;
        }
    }
    changed_total
}

/// Detour reports: every match-group member whose whole-net delay grew from `before`.
pub(crate) fn reports(neg: &Negotiation<'_>, before: &[(usize, Plan)]) -> Vec<DetourReport> {
    let board = neg.board;
    let mut out = Vec::new();
    for (k, plan) in before {
        let Some(JobRoute::Single(_, p)) = &neg.state[*k].route else { continue };
        let full = plan.offset + plan.copper.delay_with(board, p);
        let added = full - plan.full0;
        if added > 0.5 {
            out.push(DetourReport {
                net: board.net(plan.net).name.clone(),
                group: board.match_groups[plan.group].name.clone(),
                short_ps: plan.short0,
                added_ps: added,
            });
        }
    }
    out
}

/// Routes `plan.src → wps… → plan.dst` leg by leg. `Some((path, cost))` if every leg
/// routes and no waypoint turns by more than 90°; in strict mode the path must also be
/// conflict-free against every other net.
fn detour(neg: &Negotiation<'_>, plan: &Plan, wps: &[Point], strict: bool) -> Option<(Path, f64)> {
    let board = neg.board;
    let net = plan.net;
    let mut routable = LayerSet::default();
    for l in board.stackup().routable().iter() {
        routable.insert(l);
    }
    let mut legs: Vec<Path> = Vec::new();
    let mut cost = 0.0;
    let mut from: Vec<Access> = plan.src.clone();
    for i in 0..=wps.len() {
        let to: Vec<Access> = match wps.get(i) {
            Some(&p) => vec![Access::at(p, routable, false)],
            None => plan.dst.clone(),
        };
        // Legs are local: a small search budget makes hopeless candidates fail fast.
        let mut tn = neg.tune;
        tn.budget = (neg.tune.budget / 4).max(1);
        tn.pf_scale = plan.pf_scale;
        let mut env = Env::new(board, &neg.grid, &neg.soft, &neg.cong, tn);
        env.vias_spent = legs.iter().map(|l| l.vias.len() as u32).sum();
        if i > 0 {
            env.avoid = avoid_list(&legs, wps[i - 1], plan.r0);
            env.avoid_gap = plan.gap;
            env.start_dir = legs.last().and_then(|l| l.segs.last()).and_then(|s| dir_of(s.b - s.a));
        }
        let (leg, c) = route_with_cost(&env, net, &from, &to)?;
        cost += c;
        let last = leg.segs.last()?;
        if let Some(&p) = wps.get(i) {
            if last.b != p {
                return None;
            }
            from = vec![Access::at(p, LayerSet::single(last.layer), false)];
        }
        legs.push(leg);
    }
    // Each leg keeps the class's via limit; the detour as a whole must too.
    let max_vias = board.rules.class(board.net(net).class).max_vias;
    if max_vias.is_some_and(|m| legs.iter().map(|l| l.vias.len()).sum::<usize>() > m as usize) {
        return None;
    }
    // No sharp turns where legs meet.
    for pair in legs.windows(2) {
        let (a, b) = (pair[0].segs.last()?, pair[1].segs.first()?);
        let (u, w) = (a.b - a.a, b.b - b.a);
        if dir_of(u).is_none() || dir_of(w).is_none() || u.x * w.x + u.y * w.y < 0 {
            return None;
        }
    }
    let env = Env::new(board, &neg.grid, &neg.soft, &neg.cong, neg.tune);
    let segs = merge(&env, net, legs.iter().flat_map(|l| l.segs.iter().copied()).collect());
    // Pre-chamfered, so the delay measured is the one the detour keeps after mitring.
    let env = Env::new(neg.board, &neg.grid, &neg.soft, &neg.cong, neg.tune);
    let path = crate::astar::chamfer(
        &env,
        net,
        Path { segs, vias: legs.iter().flat_map(|l| l.vias.iter().copied()).collect() },
    );
    if strict {
        for s in &path.segs {
            if neg.soft.count(board, &Shape::track(s.a, s.b, s.width), s.layer, net) > 0 {
                return None;
            }
        }
        for v in &path.vias {
            for (l, sh) in &board.padstack(v.padstack).shapes {
                if neg.soft.count(board, &sh.translated(v.at), *l, net) > 0 {
                    return None;
                }
            }
        }
    }
    Some((path, cost))
}

/// `true` if a track of width `w` through `p` would clear fixed copper and other nets'
/// tentative copper on at least one routable layer.
fn node_free(neg: &Negotiation<'_>, net: NetId, p: Point, w: Coord) -> bool {
    let board = neg.board;
    let probe = Shape::circle(p, w / 2);
    board.stackup().routable().iter().any(|l| {
        !board.has_conflict(&probe, l, Some(net), ProbeKind::Track) && neg.soft.count(board, &probe, l, net) == 0
    })
}

/// How far the pair whose P net is `net` falls short of its group's target (ps), if it is
/// short by more than 0.5 ps.
pub(crate) fn pair_shortfall<'r>(board: &Board, routes: impl IntoIterator<Item = &'r JobRoute>, net: NetId) -> f64 {
    unit_shortfalls(board, routes, 0.0, true).into_iter().find(|s| s.net == net).map_or(0.0, |s| s.short_ps)
}

/// Jobs of coupled pairs short of their group's target by more than half the tolerance,
/// the pair furthest short first.
pub(crate) fn short_pairs(neg: &Negotiation<'_>) -> Vec<usize> {
    let mut sf = unit_shortfalls(neg.board, neg.routes(), 0.5, true);
    sf.sort_by(|a, b| b.short_ps.total_cmp(&a.short_ps));
    sf.iter()
        .filter_map(|s| (0..neg.jobs.len()).find(|&k| matches!(&neg.jobs[k], Job::Pair(pj) if pj.p.net == s.net)))
        .collect()
}

/// A delay detour for the pair of job `k` (#7): the pair is searched again with its
/// ribbon sent through waypoints (`pair::ribbon_via`) that make one to three bumps beside
/// its old centre line, heights from the shortfall, on either side. A candidate counts
/// only if it stays coupled, its breakouts are no longer than before, and its whole-net
/// delay (the slower leg's) lands in the group's window (above `target − tolerance`, under
/// `target − tolerance/10`): a partial detour would leave the tuner less room than it had.
/// Conflict-free candidates win, then the fewest overlaps with other copper (the caller
/// renegotiates round them), then the one closest to `target −
/// tolerance/2`. Returns up to `PAIR_DETOUR_TRIES` candidates in that order, with their
/// overlaps and reports. The pair's own copper must be out of the soft index
/// (`SoftIndex::remove_conn`).
pub(crate) fn pair_detours(
    neg: &Negotiation<'_>,
    k: usize,
    present_factor: f64,
) -> Vec<(crate::pair::PairRoute, usize, DetourReport)> {
    let board = neg.board;
    let (Job::Pair(pj), Some(JobRoute::Pair(pr))) = (&neg.jobs[k], &neg.state[k].route) else { return Vec::new() };
    let Some(sf) = unit_shortfalls(board, neg.routes(), 0.5, true).into_iter().find(|s| s.net == pj.p.net) else {
        return Vec::new();
    };
    let (Some(layer), Some((leg_p, leg_n)), true) = (pr.layer, pr.legs.as_ref(), pr.coupled) else {
        return Vec::new();
    };
    let (cp, cn) = (NetCopper::of(board, pj.p.net), NetCopper::of(board, pj.n.net));
    let unit = |r: &crate::pair::PairRoute| cp.delay_with(board, &r.p).max(cn.delay_with(board, &r.n));
    let full0 = sf.target_ps - sf.short_ps;
    let offset = full0 - unit(pr);
    let tol = sf.tolerance_ps.max(0.5);
    let (aim, lo, hi) = (sf.target_ps - 0.5 * tol, sf.target_ps - tol, sf.target_ps - 0.1 * tol);
    // The ribbon's centre line, and the extra length the shortfall is worth on it.
    let centre: Vec<Point> = if leg_p.len() == leg_n.len() {
        leg_p.iter().zip(leg_n).map(|(a, b)| Point::new((a.x + b.x) / 2, (a.y + b.y) / 2)).collect()
    } else {
        leg_p.clone()
    };
    let ps_per_nm = board.stackup().trace_delay_ps(layer, 1_000_000.0) / 1e6;
    let need = sf.short_ps / ps_per_nm.max(1e-9);
    let pitch = neg.grid.pitch;
    // `k` bumps on one side of the ribbon's middle stretch (from a fifth to four fifths of
    // the way along), each four waypoints: up a height `hb` off the centre line, along and
    // back down, adding about `2·hb` a bump.
    let mut tries: Vec<Vec<Point>> = Vec::new();
    for nb in 1..=3usize {
        let slot = 0.6 / nb as f64;
        for side in [1.0, -1.0] {
            for m in 0..8 {
                // The ribbon passes a waypoint within `WAYPOINT_REACH` pitches: corners sit
                // that much further out.
                let reach = crate::pair::WAYPOINT_REACH * pitch as f64;
                let hb = (need / (2.0 * nb as f64) * (0.7 + 0.1 * m as f64)).max(2.0 * pitch as f64) + reach;
                let off = |f: f64, t: f64| {
                    point_along(&centre, f)
                        .map(|(c, d)| Point::new(c.x + (-d.1 * side * t) as Coord, c.y + (d.0 * side * t) as Coord))
                };
                // Feet on the centre line and corners at the height: a square bump (corners
                // alone would be cut diagonally, adding a fraction of the height).
                let wps: Option<Vec<Point>> = (0..nb)
                    .flat_map(|i| {
                        let (f0, f1) = (0.2 + slot * (i as f64 + 0.1), 0.2 + slot * (i as f64 + 0.7));
                        [off(f0, 0.0), off(f0, hb), off(f1, hb), off(f1, 0.0)]
                    })
                    .collect();
                tries.extend(wps);
            }
        }
    }
    // Like single-ended members: the further short, the cheaper other nets' copper is to
    // cross (the board renegotiates round the detour afterwards).
    let mut tn = neg.tune;
    tn.pf_scale = (tol / sf.short_ps).clamp(MIN_DELAY_PRIORITY, 1.0);
    // As in the negotiated delay stage, overlaps are priced from the first pass's present
    // factor: the settled one has grown to keep everything where it is.
    let mut cong = neg.cong.clone();
    cong.pf = present_factor;
    let env = Env::new(board, &neg.grid, &neg.soft, &cong, tn);
    // Breakouts no longer than before (a pitch of slack), or than the class's uncoupled
    // limit where it declares one.
    let max_unc = board.rules.class(pj.class).max_uncoupled_length.map_or(0.0, |m| m as f64);
    let max_bo = (pr.breakout[0].max(pr.breakout[1]) + pitch as f64).max(max_unc);
    let found: Vec<(usize, f64, crate::pair::PairRoute)> = tries
        .into_par_iter()
        .filter_map(|wps| {
            let r = crate::pair::ribbon_via(&env, pj, layer, &wps, None, false)?;
            let full = offset + unit(&r);
            let ok = r.coupled && full >= lo && full <= hi && r.breakout[0].max(r.breakout[1]) <= max_bo;
            ok.then(|| (crate::pair::route_overlaps(&env, &r), full, r))
        })
        .collect();
    let mut found = found;
    found.sort_by(|a, b| a.0.cmp(&b.0).then((a.1 - aim).abs().total_cmp(&(b.1 - aim).abs())));
    found.dedup_by(|a, b| (a.1 - b.1).abs() < 0.05);
    found
        .into_iter()
        .take(PAIR_DETOUR_TRIES)
        .map(|(ov, full, r)| {
            let report = DetourReport {
                net: board.diff_pair(pj.pair).name.clone(),
                group: board.match_groups[sf.group].name.clone(),
                short_ps: sf.short_ps,
                added_ps: full - full0,
            };
            (r, ov, report)
        })
        .collect()
}

/// The point a fraction `f` of the way along polyline `pts`, and the unit direction of the
/// segment it lies on.
fn point_along(pts: &[Point], f: f64) -> Option<(Point, (f64, f64))> {
    let total: f64 = pts.windows(2).map(|w| (w[1] - w[0]).length()).sum();
    if total <= 0.0 {
        return None;
    }
    let mut left = f * total;
    for w in pts.windows(2) {
        let len = (w[1] - w[0]).length();
        if len > 0.0 && left <= len {
            let t = left / len;
            let d = w[1] - w[0];
            let p = Point::new(w[0].x + (d.x as f64 * t) as Coord, w[0].y + (d.y as f64 * t) as Coord);
            return Some((p, (d.x as f64 / len, d.y as f64 / len)));
        }
        left -= len;
    }
    None
}
