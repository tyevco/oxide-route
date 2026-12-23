//! Turns of a coupled pair's legs moved out of the pads and vias they end on.
//!
//! The strict tee rule (`drc::layout::strict_tees`, the board checker's
//! `TRACK_T_JUNCTION`) counts every track end of a signal net inside a pad or via: a leg
//! entered and left once has two. A leg's last turn often lies inside the copper it ends
//! on: a pair via's fan is one 45° step shorter than the via's radius, and at a row of
//! long pads the legs converge from the pad pitch to the pair's spacing before they leave
//! the pads. The optimiser never reshapes pairs, so [`clear_anchors`] slides those turns
//! out along the leg on the settled routes, before they are committed and phase matched.

use crate::astar::{Avoid, Env, Path, Seg};
use crate::pair::{PairJob, PairRoute};
use crate::pathfinder::{JobRoute, PairReport, commit};
use router_core::board::ProbeKind;
use router_core::ids::{ItemRef, NetId};
use router_core::units::{Coord, MM, UM};
use router_core::{Board, LayerId, Point, Rect, Segment, Shape};

/// How far outside a pad's or via's copper a turn must lie (the board checker counts ends
/// within 1 µm of it).
const TURN_MARGIN: Coord = 2 * UM;
/// Farthest a leg runs straight out of an anchor before its first turn.
const MAX_STRAIGHT: Coord = 3 * MM;
/// Step of that run, and the lengths tried past the shortest one.
const STRAIGHT_STEP: Coord = 10 * UM;
const EXTRA_STRAIGHT: [Coord; 5] = [0, 50 * UM, 100 * UM, 200 * UM, 300 * UM];
/// Most a leg's end may lengthen or shorten (the plain slide changes nothing).
const MAX_CHANGE: f64 = 250_000.0;
/// Weight of a change of length against the length off the old line.
const CHANGE_WEIGHT: f64 = 2.0;
/// Farthest past the anchor's copper a new end may be back on the old line.
const MAX_REJOIN: f64 = 1_000_000.0;
/// Growth of the skew left past the tolerance that is rounding, not a loss (ps or mm).
const SKEW_SLACK: f64 = 0.01;
/// Segments past the anchor's copper a new end may join.
const REACH: usize = 3;

/// The eight octilinear directions.
const DIRS: [(Coord, Coord); 8] = [(1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0), (-1, -1), (0, -1), (1, -1)];

/// The copper of `net` (pads and vias on the board, vias of the leg) on one layer.
struct Anchors<'a> {
    board: &'a Board,
    net: NetId,
    vias: Vec<(LayerId, Shape)>,
}

impl<'a> Anchors<'a> {
    fn new(board: &'a Board, net: NetId, path: &Path) -> Self {
        let vias = path
            .vias
            .iter()
            .flat_map(|v| board.padstack(v.padstack).shapes.iter().map(|(l, s)| (*l, s.translated(v.at))))
            .collect();
        Anchors { board, net, vias }
    }

    /// The shapes on `layer` that hold `p`, with a margin.
    fn at(&self, layer: LayerId, p: Point, margin: Coord) -> Vec<Shape> {
        let dot = Shape::circle(p, margin);
        let fixed = self
            .board
            .query_rect(layer, Rect::from_center(p, 2 * margin + 1, 2 * margin + 1))
            .filter(|&it| matches!(it, ItemRef::Pad(_) | ItemRef::Via(_)) && self.board.item_net(it) == Some(self.net))
            .filter_map(|it| self.board.item_shape(it, layer).map(|s| s.into_owned()))
            .filter(|s| s.intersects(&dot));
        fixed
            .chain(self.vias.iter().filter(|(l, s)| *l == layer && s.intersects(&dot)).map(|(_, s)| s.clone()))
            .collect()
    }

    /// Track ends of the board and of `path` that the copper at `p` counts, as the strict
    /// tee rule does: the worst via or pad holding `p` (a pad also counts its vias).
    fn ends(&self, path: &Path, p: Point) -> usize {
        let mut worst = 0;
        let inside = |s: &Shape, q: Point| s.intersects(&Shape::circle(q, 0));
        let count = |shapes: &[(LayerId, Shape)], pad: bool| {
            let mut n = 0;
            for (l, s) in shapes {
                let own = path.segs.iter().filter(|g| g.layer == *l && g.a != g.b).flat_map(|g| [g.a, g.b]);
                n += own.filter(|&q| inside(s, q)).count();
                for it in self.board.query_rect(*l, s.bbox()) {
                    if let ItemRef::Track(t) = it
                        && self.board.track(t).net == self.net
                    {
                        let g = self.board.track(t).seg;
                        n += [g.a, g.b].into_iter().filter(|&q| inside(s, q)).count();
                    }
                }
            }
            if pad {
                n += path.vias.iter().filter(|v| shapes.iter().any(|(_, s)| inside(s, v.at))).count();
            }
            n
        };
        for v in path.vias.iter().filter(|v| v.at == p) {
            let shapes: Vec<_> =
                self.board.padstack(v.padstack).shapes.iter().map(|(l, s)| (*l, s.translated(v.at))).collect();
            worst = worst.max(count(&shapes, false));
        }
        let mut seen: Vec<ItemRef> = Vec::new();
        for l in self.board.stackup().all().iter() {
            for it in self.board.query_rect(l, Rect::from_center(p, 1, 1)) {
                if seen.contains(&it) || self.board.item_net(it) != Some(self.net) {
                    continue;
                }
                let pad = match it {
                    ItemRef::Pad(_) => true,
                    ItemRef::Via(_) => false,
                    _ => continue,
                };
                let shapes: Vec<_> = self
                    .board
                    .stackup()
                    .all()
                    .iter()
                    .filter_map(|l| self.board.item_shape(it, l).map(|s| (l, s.into_owned())))
                    .collect();
                if shapes.iter().any(|(_, s)| inside(s, p)) {
                    seen.push(it);
                    worst = worst.max(count(&shapes, pad));
                }
            }
        }
        worst
    }
}

fn len(a: Point, b: Point) -> f64 {
    a.dist(b)
}

/// How far along `u` (an axis step) a leg must run out of the pads and vias of `net` at
/// `at` before it may turn clear of them; `None` if it never leaves them.
pub(crate) fn straight_out(
    board: &Board,
    net: NetId,
    layer: LayerId,
    at: Point,
    u: Point,
    snap: Coord,
) -> Option<Coord> {
    let path = Path { segs: Vec::new(), vias: Vec::new() };
    let shapes = Anchors::new(board, net, &path).at(layer, at, 0);
    let step = (STRAIGHT_STEP / snap).max(1) * snap;
    (1..=MAX_STRAIGHT / step)
        .map(|k| k * step)
        .find(|&e| !shapes.iter().any(|s| s.intersects(&Shape::circle(at + u * e, TURN_MARGIN))))
}

/// Unit-free cosine of the turn from `u` to `v` (1 straight on, 0 square).
fn cos(u: Point, v: Point) -> f64 {
    u.dot(v) as f64 / (len(Point::ORIGIN, u) * len(Point::ORIGIN, v)).max(1.0)
}

/// Turns of 45° at most (offset ribbon diagonals are a snap step off exact).
const MAX_TURN_COS: f64 = 0.70;

fn octilinear(v: Point) -> bool {
    let deg = (v.y as f64).atan2(v.x as f64).to_degrees().rem_euclid(45.0);
    v != Point::ORIGIN && deg.min(45.0 - deg) <= router_core::drc::layout::ANGLE_TOLERANCE_DEG
}

/// A new start with its rank: (rank, new points, index of the first old point kept).
type Slide = ((bool, i64, usize), Vec<Point>, usize);

/// New starts for the polyline `pts`, which leaves the anchor copper `shapes` from its
/// first point with a turn inside them: straight out to a point clear of the copper, then
/// (over at most one more 45° piece) onto one of the next segments. Each is the new
/// points up to where the old line goes on and the index of the first old point kept.
/// Those that leave what stays of the old segment exactly on its line come first (KiCad
/// counts only exactly parallel legs as coupled), then those that are back on the old
/// line soonest (a change of length counting [`CHANGE_WEIGHT`] times), then the fewest
/// bends.
fn slides(pts: &[Point], shapes: &[Shape], snap: Coord) -> Vec<(Vec<Point>, usize)> {
    let c = pts[0];
    let inside = |q: Point| shapes.iter().any(|s| s.intersects(&Shape::circle(q, TURN_MARGIN)));
    let Some(m) = (1..pts.len()).find(|&i| !inside(pts[i])) else { return Vec::new() };
    if m == 1 {
        return Vec::new();
    }
    let step = (STRAIGHT_STEP / snap).max(1) * snap;
    let round = |x: f64| ((x / snap as f64).round() as Coord) * snap;
    let mut out: Vec<Slide> = Vec::new();
    let mut upto = 0.0;
    let mut cum = vec![0.0];
    for w in pts.windows(2) {
        upto += len(w[0], w[1]);
        cum.push(upto);
    }
    let mut push = |head: Vec<Point>, x: Point, t: usize| {
        // `x` lies on segment t → t+1; the old line goes on from t+1.
        let end = pts[t + 1];
        let mut new = head;
        if x != end {
            new.push(x);
        }
        let mut full = new.clone();
        full.push(end);
        if x == end && t + 2 < pts.len() {
            full.push(pts[t + 2]); // a new turn there
        }
        let ok = full.windows(2).all(|w| w[0] != w[1] && octilinear(w[1] - w[0]))
            && full.windows(3).all(|w| cos(w[1] - w[0], w[2] - w[1]) >= MAX_TURN_COS)
            && new[1..].iter().all(|&q| !inside(q))
            && !inside(end);
        let l: f64 = new.windows(2).map(|w| len(w[0], w[1])).sum::<f64>() + len(*new.last().expect("start"), end);
        let change = l - cum[t + 1];
        let back = cum[t] + len(pts[t], x);
        if ok && change.abs() <= MAX_CHANGE && back <= cum[m] + MAX_REJOIN {
            let rest = end - *new.last().expect("start");
            let bent = rest.cross(end - pts[t]) != 0;
            out.push(((bent, ((back + CHANGE_WEIGHT * change.abs()) / 1_000.0) as i64, new.len()), new, t + 1));
        }
    };
    for t in m - 1..(m + REACH).min(pts.len() - 1) {
        let (a, b) = (pts[t], pts[t + 1]);
        let v = b - a;
        // Straight from the anchor to the segment's end, or onto it (a run a snap step off
        // the anchor's axis).
        push(vec![c], b, t);
        if let Some(&(dx, dy)) =
            DIRS.iter().find(|&&(x, y)| v.cross(Point::new(x, y)) == 0 && v.dot(Point::new(x, y)) > 0)
        {
            let d = Point::new(dx, dy);
            let long = (v.x.abs().max(v.y.abs())) / step;
            if let Some(k) = (0..long).find(|&k| !inside(a + d * (k * step))) {
                push(vec![c], a + d * (k * step), t);
            }
        }
        for &(ex, ey) in &DIRS {
            let e = Point::new(ex, ey);
            // Where the line c + e·τ (or, after Y, Y + f·σ) meets the segment.
            let meet = |from: Point, d: Point| -> Option<Point> {
                let den = d.cross(v);
                if den == 0 {
                    return None;
                }
                let w = a - from;
                let along = w.cross(v) as f64 / den as f64;
                let on = w.cross(d) as f64 / den as f64;
                (along > 0.0 && (0.0..=1.0).contains(&on))
                    .then(|| from + Point::new(round(d.x as f64 * along), round(d.y as f64 * along)))
            };
            if let Some(x) = meet(c, e) {
                push(vec![c], x, t);
            }
            // Onto the segment's start, the whole segment kept: the corner of the line out
            // of the anchor and a 45° line through that start.
            if !inside(a) {
                for &(fx, fy) in &DIRS {
                    let f = Point::new(fx, fy);
                    let den = e.cross(f);
                    if f.dot(e) <= 0 || den == 0 {
                        continue;
                    }
                    let k = (a - c).cross(f) as f64 / den as f64;
                    if k > 0.0 {
                        let y = c + Point::new(round(e.x as f64 * k), round(e.y as f64 * k));
                        push(vec![c, y], a, t);
                    }
                }
            }
            let Some(first) = (1..=MAX_STRAIGHT / step).map(|k| k * step).find(|&k| !inside(c + e * k)) else {
                continue;
            };
            for extra in EXTRA_STRAIGHT {
                let y = c + e * (first + extra / step * step);
                for &(fx, fy) in &DIRS {
                    let f = Point::new(fx, fy);
                    if f.dot(e) <= 0 || f.cross(e) == 0 {
                        continue;
                    }
                    if let Some(x) = meet(y, f) {
                        push(vec![c, y], x, t);
                    }
                }
            }
        }
    }
    out.sort();
    out.dedup();
    out.into_iter().map(|(_, new, k)| (new, k)).collect()
}

/// The run of `path` (one layer, one width, no via between) leaving `at` that starts with
/// segment `i`, forward or backward: its segment range and its points from `at` on.
fn run_from(path: &Path, i: usize, forward: bool) -> (std::ops::Range<usize>, Vec<Point>) {
    let s = path.segs[i];
    let same = |a: &Seg, b: &Seg| a.b == b.a && a.layer == b.layer && a.width == b.width;
    let via = |p: Point| path.vias.iter().any(|v| v.at == p);
    if forward {
        let mut j = i + 1;
        while j < path.segs.len() && same(&path.segs[j - 1], &path.segs[j]) && !via(path.segs[j].a) {
            j += 1;
        }
        (i..j, std::iter::once(s.a).chain(path.segs[i..j].iter().map(|s| s.b)).collect())
    } else {
        let mut j = i;
        while j > 0 && same(&path.segs[j - 1], &path.segs[j]) && !via(path.segs[j].a) {
            j -= 1;
        }
        (j..i + 1, std::iter::once(s.b).chain(path.segs[j..=i].iter().rev().map(|s| s.a)).collect())
    }
}

/// `path` with every turn inside the anchor copper at `at` slid out along its run, and
/// the ribbon's vertices moved with it (never removed: phase matching finds the ribbon's
/// tracks by them); `None` if a run cannot be cleared. `others` holds every other route as
/// it is now: the soft index still has them as negotiated, before they were cleaned,
/// balanced and slid themselves.
fn clear_anchor(
    env: &Env<'_>,
    others: &Board,
    net: NetId,
    path: &Path,
    ribbon: &[Point],
    at: Point,
) -> Option<(Path, Vec<Point>)> {
    let board = env.board;
    let snap = env.tune.snap.max(1);
    let (mut path, mut ribbon) = (path.clone(), ribbon.to_vec());
    let mut changed = false;
    let mut i = 0;
    while i < path.segs.len() {
        for forward in [true, false] {
            let s = path.segs[i];
            if (if forward { s.a } else { s.b }) != at || s.a == s.b {
                continue;
            }
            let anchors = Anchors::new(board, net, &path);
            let shapes = anchors.at(s.layer, at, 0);
            let (range, pts) = run_from(&path, i, forward);
            // Clear already, or never leaves the copper.
            if pts.len() < 3 || !shapes.iter().any(|a| a.intersects(&Shape::circle(pts[1], TURN_MARGIN))) {
                continue;
            }
            let free = |a: Point, b: Point| {
                let shape = Shape::track(a, b, s.width);
                // Out of a neck-down region the run's width may be too narrow.
                s.width >= env.width(net, s.layer, a, b)
                    && !others.has_conflict(&shape, s.layer, Some(net), ProbeKind::Track)
                    && env.avoid_ok(&shape, s.layer)
                    && env.overlaps(&shape, s.layer, net) == 0
                    && board.segment_edge_ok(a, b, board.edge_clearance(s.layer) + s.width / 2)
            };
            // The leg's other copper on the layer (its other runs) may not be crossed.
            let others: Vec<Segment> = path
                .segs
                .iter()
                .enumerate()
                .filter(|(k, o)| !range.contains(k) && o.layer == s.layer && o.a != o.b)
                .map(|(_, o)| Segment::new(o.a, o.b))
                .collect();
            let found = slides(&pts, &shapes, snap).into_iter().find(|(new, k)| {
                let line: Vec<Point> = new.iter().chain(&pts[*k..]).copied().collect();
                let segs: Vec<Segment> = line.windows(2).map(|w| Segment::new(w[0], w[1])).collect();
                segs[..new.len()].iter().enumerate().all(|(j, g)| {
                    free(g.a, g.b)
                        && segs.iter().skip(j + 2).all(|o| !g.intersects(o))
                        && others.iter().all(|o| !g.intersects(o) || o.a == at || o.b == at)
                }) && new[1..].iter().all(|&q| anchors.at(s.layer, q, TURN_MARGIN).is_empty())
            });
            let (new, k) = found?;
            // Ribbon vertices on the copper that goes slide to the new corners, in order.
            let gone = &pts[1..k];
            let mut next = 1;
            let order: Vec<usize> =
                if forward { (0..ribbon.len()).collect() } else { (0..ribbon.len()).rev().collect() };
            for r in order {
                if gone.contains(&ribbon[r]) {
                    ribbon[r] = new.get(next).copied().unwrap_or(pts[k]);
                    next += 1;
                }
            }
            let mut line: Vec<Point> = new.iter().chain(&pts[k..]).copied().collect();
            if !forward {
                line.reverse();
            }
            let segs: Vec<Seg> = line.windows(2).map(|w| Seg { a: w[0], b: w[1], ..s }).collect();
            let n = segs.len();
            let start = range.start;
            path.segs.splice(range, segs);
            i = if forward { start } else { start + n - 1 };
            changed = true;
        }
        i += 1;
    }
    changed.then_some((path, ribbon))
}

/// What the pair's own checks say of a board holding its copper: KiCad's uncoupled length
/// past `limit` (nm), and its breakout length and asymmetry warnings.
type Verdict = (f64, [usize; 2]);

fn verdict(b: &Board, pj: &PairJob, limit: f64) -> Verdict {
    use router_core::drc;
    let over = drc::uncoupled_length(b, pj.p.net, pj.n.net).0 - limit;
    (over.max(0.0), drc::breakout_warnings_of(b, pj.pair))
}

/// `now` is no worse than `was` in any respect (a rounding error of 1 nm aside).
fn no_worse(now: Verdict, was: Verdict) -> bool {
    now.0 <= was.0 + 1.0 && now.1[0] <= was.1[0] && now.1[1] <= was.1[1]
}

/// The other layout warnings of a net's copper: topology, junctions, hairpins, overlaps.
fn shape_warnings(b: &Board, net: NetId) -> usize {
    router_core::drc::layout::net_review_rules(b, net).len() + crate::overlaps::overlaps(b, net).len()
}

/// Skew (ps, or mm for a pair held to a length) a finished pair has left past its class's
/// tolerance.
fn skew_left(board: &Board, pj: &PairJob, rep: &PairReport) -> f64 {
    let class = board.rules.class(pj.class);
    match rep.skew_mm {
        Some(mm) => mm.abs() - class.intra_pair_skew_nm.map_or(0.0, |m| m as f64 / MM as f64),
        None => rep.skew_ps.abs() - class.intra_pair_skew_tolerance_ps.unwrap_or(1.0),
    }
    .max(0.0)
}

/// How far (mm) the pair's nets are past the ceilings of the board's length windows: the
/// length repair has run, so nothing would take a slide's extra length back.
fn over_length(b: &Board, pj: &PairJob) -> f64 {
    let mut over = 0.0;
    for w in &b.length_windows {
        for n in [pj.p.net, pj.n.net].into_iter().filter(|n| w.nets.contains(n)) {
            let mm = crate::delay::net_delays(b, &[n])[&n].routed_mm();
            over += w.max.map_or(0.0, |m| (mm - m as f64 / MM as f64).max(0.0));
        }
    }
    over
}

/// The whole-pair uncoupled limit (KiCad's `diff_pair_uncoupled`, twice the per-end one).
fn uncoupled_limit(board: &Board, pj: &PairJob) -> f64 {
    board.rules.class(pj.class).max_uncoupled_length.map_or(f64::INFINITY, |m| 2.0 * m as f64)
}

/// [`clear_anchors`] for a pair that must still be within its limits once it is phase
/// matched: bumps cost coupled length too, so what they leave is not known before. The
/// route is cleared, finished (`finish`, on a copy of `others`, the board with every other
/// route on it) and measured: first with every slide there is, then with those that keep
/// the unmatched pair within its limits, then with the room the bumps were short of kept
/// back, last with those that cost nothing. The first that ends no further past its
/// uncoupled limit, its skew tolerance and its length windows' ceilings, and with no more
/// breakout warnings, than the untouched route does is taken, `None` if there is none.
pub(crate) fn clear_finished(
    env: &Env<'_>,
    base: &Board,
    others: &Board,
    pj: &PairJob,
    r: &PairRoute,
    finish: impl Fn(&mut Board, &JobRoute) -> PairReport,
) -> Option<(PairRoute, usize)> {
    let limit = uncoupled_limit(env.board, pj);
    let finished = |r: &PairRoute| {
        let route = JobRoute::Pair(r.clone());
        let mut b = others.clone();
        commit(&mut b, [&route]);
        let skew = skew_left(env.board, pj, &finish(&mut b, &route));
        (verdict(&b, pj, limit), skew, over_length(&b, pj))
    };
    let mut was = None;
    let mut short = 0.0;
    let mut tried: Vec<[Path; 2]> = Vec::new();
    for round in 0..4 {
        let room = match round {
            0 => f64::INFINITY,
            1 => limit,
            2 => limit - short,
            _ => f64::NEG_INFINITY,
        };
        let mut new = r.clone();
        let n = clear_anchors(env, base, others, pj, &mut new, room);
        if n == 0 {
            return None;
        }
        let legs = [new.p.clone(), new.n.clone()];
        if tried.contains(&legs) {
            continue;
        }
        tried.push(legs);
        let was = *was.get_or_insert_with(|| finished(r));
        let now = finished(&new);
        tracing::debug!(target: "pair_anchors", pair = %env.board.diff_pair(pj.pair).name, n, round, ?was, ?now, "finished");
        if no_worse(now.0, was.0) && now.1 <= was.1 + SKEW_SLACK && now.2 <= was.2 + 1e-6 {
            return Some((new, n));
        }
        short = (now.0.0 - was.0.0).max(0.0);
    }
    None
}

/// The points where leg `path` ends on or passes through a pad or via.
fn anchor_points(path: &Path) -> Vec<Point> {
    let mut at: Vec<Point> = path.segs.first().map(|s| s.a).into_iter().collect();
    at.extend(path.segs.windows(2).filter(|w| w[0].layer != w[1].layer).map(|w| w[0].b));
    at.extend(path.segs.last().map(|s| s.b));
    at.dedup();
    at
}

/// Whether a leg of `r` has an anchor the strict tee rule warns about, for [`clear_finished`].
pub(crate) fn has_tees(board: &Board, r: &PairRoute) -> bool {
    r.coupled
        && r.legs.is_some()
        && [(r.p_net, &r.p), (r.n_net, &r.n)].into_iter().any(|(net, path)| {
            let anchors = Anchors::new(board, net, path);
            !router_core::drc::layout::strict_power(board, net)
                && anchor_points(path).into_iter().any(|p| anchors.ends(path, p) >= 3)
        })
}

/// Slides the turns of a settled coupled route's legs out of the pads and vias they end
/// on (see the module notes), one anchor at a time: kept only where the strict tee rule
/// then has nothing left to say of that anchor, the leg keeps its partner's pair clearance
/// and everything else's, its net has no more other layout warnings, and the pair's
/// uncoupled length and breakouts stay within their limits, the uncoupled one being
/// `limit` (infinite: neither is judged). `base` is the board with the pair's other
/// segments on it, `others` that with every other route too. Returns the anchors cleared.
fn clear_anchors(env: &Env<'_>, base: &Board, others: &Board, pj: &PairJob, r: &mut PairRoute, limit: f64) -> usize {
    let board = env.board;
    // Below zero nothing is within it: then any slide that adds uncoupled length is refused.
    let limit = limit.max(0.0);
    let judge = |r: &PairRoute| {
        let mut b = base.clone();
        commit(&mut b, [&JobRoute::Pair(r.clone())]);
        let v = if limit.is_infinite() { (0.0, [0; 2]) } else { verdict(&b, pj, limit) };
        (v, [r.p_net, r.n_net].map(|n| shape_warnings(&b, n)))
    };
    let mut done = 0;
    let mut was = None;
    // Twice: a slide may give back coupled length that another needs (the second leg of a
    // pair via costs nothing once the first has moved).
    for k in [0, 1, 0, 1] {
        let net = if k == 0 { r.p_net } else { r.n_net };
        if router_core::drc::layout::strict_power(board, net) {
            continue;
        }
        let e = crate::pair::leg_env(env, r, k);
        let path = if k == 0 { &r.p } else { &r.n };
        for p in anchor_points(path) {
            let (path, legs) = (if k == 0 { &r.p } else { &r.n }, r.legs.as_ref().expect("coupled"));
            let leg = if k == 0 { &legs.0 } else { &legs.1 };
            let before = Anchors::new(board, net, path).ends(path, p);
            if before < 3 {
                continue;
            }
            let Some((new, ribbon)) = clear_anchor(&e, others, net, path, leg, p) else {
                tracing::debug!(target: "pair_anchors", net = %board.net(net).name, "no slide at {} ({before} ends)", board.at_mm(p));
                continue;
            };
            let after = Anchors::new(board, net, &new).ends(&new, p);
            let mut trial = r.clone();
            let l = trial.legs.as_mut().expect("coupled");
            if k == 0 {
                trial.p = new;
                l.0 = ribbon;
            } else {
                trial.n = new;
                l.1 = ribbon;
            }
            let was0 = *was.get_or_insert_with(|| judge(r));
            let now = judge(&trial);
            let ok = after < 3 && no_worse(now.0, was0.0) && now.1[k] <= was0.1[k];
            tracing::debug!(target: "pair_anchors", net = %board.net(net).name, before, after, ?was0, ?now, ok, "slide at {}", board.at_mm(p));
            if ok {
                *r = trial;
                was = Some(now);
                done += 1;
            }
        }
    }
    done
}

/// The copper of a leg as its partner must keep clear of it.
pub(crate) fn leg_copper(board: &Board, p: &Path) -> Vec<Avoid> {
    let mut out: Vec<Avoid> = p.segs.iter().map(|s| (s.layer, Shape::track(s.a, s.b, s.width), None)).collect();
    for v in &p.vias {
        let ps = board.padstack(v.padstack);
        for (l, sh) in &ps.shapes {
            out.push((*l, sh.translated(v.at), ps.drill));
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::access::{Access, Conn};
    use crate::astar::{Congestion, ViaAt};
    use crate::soft::SoftIndex;
    use router_core::board::Padstack;
    use router_core::rules::{LayerRule, NetClass, Rules};
    use router_core::{FixedState, LayerSet, Polygon, Stackup};

    fn pt(x: i64, y: i64) -> Point {
        Point::new(x * UM, y * UM)
    }

    /// A fan one 45° step into a via is slid out past the via's copper: straight out of the
    /// centre, then the same step, onto the same line, at the same length.
    #[test]
    fn a_fan_slides_out_of_its_via() {
        let pad = [Shape::circle(Point::ORIGIN, 225 * UM)];
        let pts = [pt(0, 0), pt(130, 130), pt(200, 130), pt(2_000, 130)];
        let (new, k) = slides(&pts, &pad, 100).into_iter().next().expect("a slide");
        assert_eq!((new, k), (vec![pt(0, 0), pt(230, 0), pt(360, 130)], 3));
        // Where the leg turns back across the via's axis at once, straight onto that piece.
        let pts = [pt(0, 0), pt(130, 130), pt(200, 130), pt(330, 130), pt(1_330, -870)];
        let (new, k) = slides(&pts, &pad, 100).into_iter().next().expect("a slide");
        assert_eq!((new, k), (vec![pt(0, 0), pt(460, 0)], 4));
        // A leg that leaves its via straight is left alone.
        assert!(slides(&[pt(0, 0), pt(300, 0), pt(500, 200)], &pad, 100).is_empty());
    }

    /// Both legs of a coupled route through a pair via: every fan leaves its via straight,
    /// no via counts more than two track ends, the legs keep their length and their pair
    /// clearance, and every ribbon vertex is still a segment end. A pair already at its
    /// uncoupled limit keeps its fans, and so does a leg whose way out another route has
    /// taken since the soft index was filled.
    #[test]
    fn pair_via_fans_are_cleared_within_the_uncoupled_limit() {
        for (limit, blocked, cleared) in [(5 * MM, false, 2), (100 * UM, false, 0), (5 * MM, true, 1)] {
            let rules = Rules::new(NetClass::new("default", LayerRule::new(150 * UM, 150 * UM)));
            let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, pt(30_000, 20_000)));
            let mut b = Board::new("fans", Stackup::kicad_signal(2), rules, outline);
            let all = b.stackup().all();
            let via = b.add_padstack(Padstack::through("Via", all, Shape::circle(Point::ORIGIN, 225 * UM), 200 * UM));
            let mut class = NetClass::new("diff", LayerRule::diff(150 * UM, 150 * UM, 150 * UM));
            class.max_uncoupled_length = Some(limit);
            let class = b.rules.add_class(class);
            let (p, n) = (b.add_net("CLK_P", Some(class)).unwrap(), b.add_net("CLK_N", Some(class)).unwrap());
            let pair = b.add_diff_pair("CLK", p, n, None).unwrap();
            let y = 10_000;
            let leg = |s: i64| {
                let q = |x: i64, off: i64| pt(x, y + s * off);
                let line = |l: usize, v: &[Point]| -> Vec<Seg> {
                    v.windows(2).map(|w| Seg { layer: LayerId(l as _), a: w[0], b: w[1], width: 150 * UM }).collect()
                };
                let (f, g) =
                    ([q(2_000, 150), q(9_850, 150), q(10_000, 300)], [q(10_000, 300), q(10_150, 150), q(18_000, 150)]);
                let segs = line(0, &f).into_iter().chain(line(1, &g)).collect();
                (Path { segs, vias: vec![ViaAt { at: q(10_000, 300), padstack: via }] }, [&f[..], &g[1..]].concat())
            };
            let ((pp, lp), (np, ln)) = (leg(1), leg(-1));
            let ends = |v: &[Point]| {
                let at = |q: Point, l: usize| vec![Access::at(q, LayerSet::single(LayerId(l as _)), false)];
                (at(v[0], 0), at(*v.last().unwrap(), 1))
            };
            let conn = |net, v: &[Point]| {
                let (src, dst) = ends(v);
                Conn { net, src, dst, est: 16.0 * MM as f64 }
            };
            let pj = PairJob { pair, class, p: conn(p, &lp), n: conn(n, &ln) };
            let mut r = PairRoute {
                p_net: p,
                n_net: n,
                p: pp,
                n: np,
                coupled: true,
                layer: Some(LayerId(0)),
                coupled_len: 0.0,
                breakout: [0.0; 2],
                legs: Some((lp, ln)),
                note: None,
                failed_layers: LayerSet::EMPTY,
                cost: 0.0,
                breakout_overlaps: 0,
            };
            let grid = crate::grid::Grid::aligned(b.outline().bbox(), 200 * UM, Point::ORIGIN);
            let soft = SoftIndex::new(b.stackup().len(), b.rules.max_clearance());
            let cong = Congestion::default();
            let tune = crate::pathfinder::tune(&crate::pathfinder::RouteOptions::default());
            let env = Env::new(&b, &grid, &soft, &cong, tune);
            let total = |p: &Path| p.segs.iter().map(|s| len(s.a, s.b)).sum::<f64>();
            let before = total(&r.p);
            // Clear of the pair as it is, too close to where P's fan would slide to.
            let mut others = b.clone();
            if blocked {
                let net = others.add_net("OTHER", None).unwrap();
                let (a, z) = (pt(9_620, y + 550), pt(9_620, y + 900));
                others.add_track(net, LayerId(0), a, z, 150 * UM, FixedState::Unfixed).unwrap();
            }
            assert_eq!(clear_anchors(&env, &b, &others, &pj, &mut r, uncoupled_limit(&b, &pj)), cleared);
            assert!((total(&r.p) - before).abs() < 1.0 && (total(&r.n) - before).abs() < 1.0);
            let legs = r.legs.clone().unwrap();
            for (path, leg) in [(&r.p, &legs.0), (&r.n, &legs.1)] {
                assert_eq!(leg.len(), 5, "no ribbon vertex goes");
                assert!(leg.iter().all(|v| path.segs.iter().any(|s| s.a == *v || s.b == *v)), "{leg:?} {path:?}");
                assert_eq!(path.break_point(), None);
            }
            let mut done = others;
            commit(&mut done, [&JobRoute::Pair(r)]);
            let tees = router_core::drc::layout::strict_tees(&done).len();
            assert_eq!(tees, 2 - cleared);
            assert!(router_core::drc::check(&done).violations.is_empty());
        }
    }
}
