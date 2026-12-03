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
//! while the partner leg counts as an obstacle at the pair gap.
//!
//! After commit, the skew between the legs (ps, per-layer velocity) is compensated with
//! octilinear trapezoid bumps on the shorter leg, starting at the BGA (escape) end.

use std::cmp::Reverse;
use std::collections::{BinaryHeap, HashMap, HashSet};

use router_core::board::ProbeKind;
use router_core::ids::{DiffPairId, NetClassId, NetId};
use router_core::units::{Coord, MM, UM};
use router_core::{Board, FixedState, LayerId, LayerSet, Point, Shape};

use crate::access::{Access, Conn};
use crate::astar::{Env, F, Path, Seg, route};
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

/// Tries a coupled ribbon on `layer`.
fn ribbon_on(env: &Env<'_>, pj: &PairJob, layer: LayerId) -> Result<PairRoute, String> {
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
    let reach = max_unc.unwrap_or(MM).max(2 * grid.pitch);
    let radius = (reach / grid.pitch).clamp(2, 6);

    // Candidate ends: centre nodes near the terminals' midpoint, all directions, both sides;
    // the P leg must be the one nearer the P terminal.
    let ends = |pt: Point, nt: Point, arriving: bool| -> Vec<(RState, f64)> {
        let mid = Point::new((pt.x + nt.x) / 2, (pt.y + nt.y) / 2);
        let mut out = Vec::new();
        for (i, j) in grid.near(mid, radius) {
            for (dir, &(dx, dy)) in DIRS.iter().enumerate() {
                for p_left in [true, false] {
                    let (lp, ln) = rib.legs_at((i, j), dir, p_left);
                    let (bp, bn) = (octile(pt, lp), octile(nt, ln));
                    let (sp, sw) = (bp + bn, octile(pt, ln) + octile(nt, lp));
                    if sp > sw {
                        continue;
                    }
                    // Prefer balanced breakouts: their difference is skew.
                    let sp = sp + 2.0 * (bp - bn).abs();
                    // Leave towards / arrive from away from the terminals.
                    let c = grid.pt(i, j);
                    let away = (c.x - mid.x) * dx + (c.y - mid.y) * dy;
                    if (arriving && away > 0) || (!arriving && away < 0) {
                        continue;
                    }
                    if octile(pt, lp).max(octile(nt, ln)) > 2.0 * reach as f64 {
                        continue;
                    }
                    out.push(((i, j, dir, p_left), sp));
                }
            }
        }
        out.sort_by(|a, b| a.1.total_cmp(&b.1).then(a.0.cmp(&b.0)));
        out.truncate(48);
        out
    };
    let starts = ends(ps.point, ns.point, false);
    let goal_list = ends(pd.point, nd.point, true);
    let goals: HashMap<RState, f64> = goal_list.into_iter().collect();
    if starts.is_empty() || goals.is_empty() {
        return Err("no room for the ribbon near the terminals".into());
    }
    let dst_mid = Point::new((pd.point.x + nd.point.x) / 2, (pd.point.y + nd.point.y) / 2);
    let min_delay = env.delay[li];
    let h = |p: Point| octile(p, dst_mid) * 2.0 * min_delay * env.tune.weight;

    let mut g: FxMap<RState, f64> = FxMap::default();
    let mut parent: FxMap<RState, RState> = FxMap::default();
    let mut is_start: FxSet<RState> = FxSet::default();
    let mut heap = BinaryHeap::new();
    let mut tick = 0u64;
    for (st, est) in &starts {
        let c = est * min_delay;
        g.insert(*st, c);
        is_start.insert(*st);
        tick += 1;
        heap.push(Reverse((F(c + h(grid.pt(st.0, st.1))), tick, *st)));
    }
    let pitch = grid.pitch as f64;
    let mut cache: FxMap<(i64, i64, usize, bool), Option<usize>> = FxMap::default();
    let mut expanded = 0;
    let mut attempts = 0;
    let mut last_err = String::from("no ribbon path");
    while let Some(Reverse((_, _, st))) = heap.pop() {
        let gc = g[&st];
        let (i, j, dir, p_left) = st;
        if goals.contains_key(&st) && !is_start.contains(&st) {
            attempts += 1;
            match finish(env, &rib, pj, st, &parent, (&ps, &ns), (&pd, &nd), max_unc) {
                Ok(r) => return Ok(r),
                Err(e) => last_err = e,
            }
            if attempts > 10 {
                return Err(last_err);
            }
        }
        expanded += 1;
        if expanded > env.tune.budget.min(60_000) {
            return Err("ribbon search budget exhausted".into());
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
                heap.push(Reverse((F(ng + h(b)), tick, ns)));
            }
        }
    }
    Err(last_err)
}

/// Builds exact legs and breakouts for a ribbon ending in `last`.
#[allow(clippy::too_many_arguments)]
fn finish(
    env: &Env<'_>,
    rib: &Ribbon<'_, '_>,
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
    // Breakouts: source terminal → leg start, leg end → target terminal.
    let at = |p: Point| Access::at(p, LayerSet::single(layer), false);
    let mut breakout = [0.0f64; 2];
    let mut paths: Vec<Path> = Vec::new();
    for (k, (net, from, to)) in [
        (pn, src.0.clone(), at(leg_p[0])),
        (nn, src.1.clone(), at(leg_n[0])),
        (pn, at(*leg_p.last().expect("leg")), dst.0.clone()),
        (nn, at(*leg_n.last().expect("leg")), dst.1.clone()),
    ]
    .into_iter()
    .enumerate()
    {
        // Breakouts stay local: a blocked breakout overlaps (and makes PathFinder move the
        // other net) instead of wandering off and breaking max_uncoupled_length.
        let mut e = env.with_extra(extra.clone());
        e.tune.budget = 40_000;
        let local = 2 * grid.pitch;
        e.bounds = router_core::Rect::from_points([from.point, to.point]).map(|r| r.inflate(local));
        let path = route(&e, net, std::slice::from_ref(&from), std::slice::from_ref(&to)).ok_or("breakout blocked")?;
        let len: f64 = path.segs.iter().map(|s| (s.b - s.a).length()).sum();
        breakout[k / 2] = breakout[k / 2].max(len);
        for s in &path.segs {
            extra.push(SoftItem { net, conn: usize::MAX, layer: s.layer, shape: Shape::track(s.a, s.b, s.width) });
        }
        for v in &path.vias {
            for (l, sh) in &env.board.padstack(v.padstack).shapes {
                extra.push(SoftItem { net, conn: usize::MAX, layer: *l, shape: sh.translated(v.at) });
            }
        }
        paths.push(path);
    }
    let note = max_unc.filter(|&m| breakout.iter().any(|&b| b > m as f64)).map(|m| {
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
    Ok(PairRoute {
        p_net: pn,
        n_net: nn,
        p: join(&paths[0], segs_p, &paths[2]),
        n: join(&paths[1], segs_n, &paths[3]),
        coupled: true,
        layer: Some(layer),
        coupled_len,
        breakout,
        legs: Some((leg_p, leg_n)),
        note,
    })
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
    let mut layers: Vec<LayerId> = env.layers.clone();
    layers.sort_by_key(|l| (!both.contains(*l), l.0));
    let mut reasons = Vec::new();
    if !env.ribbons {
        layers.clear();
        reasons.push("coupled routing failed in an earlier pass".to_owned());
    }
    for l in layers {
        match ribbon_on(env, pj, l) {
            Ok(r) => return Ok(r),
            Err(e) => reasons.push(format!("{}: {e}", board.stackup().layer(l).name)),
        }
    }
    // Uncoupled fallback.
    let p = route(env, pj.p.net, &pj.p.src, &pj.p.dst).ok_or("P leg unroutable")?;
    let mut extra = Vec::new();
    for s in &p.segs {
        extra.push(SoftItem {
            net: pj.p.net,
            conn: usize::MAX,
            layer: s.layer,
            shape: Shape::track(s.a, s.b, s.width),
        });
    }
    for v in &p.vias {
        for (l, sh) in &board.padstack(v.padstack).shapes {
            extra.push(SoftItem { net: pj.p.net, conn: usize::MAX, layer: *l, shape: sh.translated(v.at) });
        }
    }
    let n = route(&env.with_extra(extra), pj.n.net, &pj.n.src, &pj.n.dst).ok_or("N leg unroutable")?;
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
    // Work list of (segment, outward direction), longest first; after a bump the rest of
    // the segment goes back on the list so long segments can take several bumps.
    let mut work: Vec<(Point, Point, (f64, f64))> = (0..leg.len().saturating_sub(1))
        .filter_map(|k| {
            partner.get(k).map(|&q| (leg[k], leg[k + 1], ((leg[k].x - q.x) as f64, (leg[k].y - q.y) as f64)))
        })
        .collect();
    work.sort_by_key(|&(a, b, _)| std::cmp::Reverse((b - a).norm2()));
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
