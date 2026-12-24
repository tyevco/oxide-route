//! Propagation-delay length matching (Phase 4).
//!
//! For every match group the target is the slowest member (delay in ps, via barrels
//! included; see [`crate::delay`]); every faster member is lengthened to it with serpentine
//! accordions inserted into its own straight segments:
//!
//! * one-sided trombones with 45° chamfers on every corner (no 90° corners, no acid traps);
//! * parallel meander legs `(meander_gap_multiplier + 1) · w` apart centre to centre, i.e.
//!   at least `meander_gap_multiplier` (≥ 3) trace widths of gap, against self-coupling;
//! * per segment, the fewest cycles whose amplitude stays under the cap; amplitude is solved
//!   from the exact gain per cycle, so the result lands on the target;
//! * a member that belongs to a differential pair is tuned as a pair: the accordion is built
//!   on the pair's centre-line and offset to both legs with mitred corners, so the gap stays
//!   constant and the pair's own skew is unchanged (every bump turns left and right equally).
//!
//! Every new segment is clearance-checked against the board and against the net's other
//! copper; segments inside BGA courtyards (neck-down regions) are never meandered. When a
//! meander is blocked only by other nets' unfixed tracks, they are shoved aside
//! ([`crate::shove`]) to make room.

use std::collections::HashMap;

use router_core::board::ProbeKind;
use router_core::ids::{ItemRef, NetId, TrackId};
use router_core::units::{Coord, MM};
use router_core::{Board, FixedState, LayerId, Point, Shape};

use crate::delay::net_delays;
use crate::grid::{DIRS, dir_of};

/// Tuner parameters.
#[derive(Clone, Debug, PartialEq)]
pub struct TuneOptions {
    /// Output grid; meander dimensions are multiples of it.
    pub snap: Coord,
    /// Largest meander amplitude.
    pub max_amplitude: Coord,
    /// Tune only these groups (all when `None`).
    pub groups: Option<Vec<String>>,
    /// Shove other nets' unfixed tracks aside to make room for a meander.
    pub shove: bool,
}

impl Default for TuneOptions {
    fn default() -> Self {
        TuneOptions { snap: 100, max_amplitude: 3_000_000, groups: None, shove: true }
    }
}

/// One tuned member.
#[derive(Clone, Debug, PartialEq)]
pub struct NetTune {
    /// Net (the P net for a pair).
    pub net: String,
    /// Tuned as a differential pair.
    pub pair: bool,
    /// Delay before (ps).
    pub before_ps: f64,
    /// Delay after (ps).
    pub after_ps: f64,
    /// Meander cycles inserted.
    pub meanders: usize,
}

/// One match group.
#[derive(Clone, Debug, PartialEq)]
pub struct GroupTune {
    /// Group name.
    pub name: String,
    /// Target delay: the slowest member (ps).
    pub target_ps: f64,
    /// Allowed deviation (ps).
    pub tolerance_ps: f64,
    /// Max − min delay before (ps).
    pub spread_before_ps: f64,
    /// Max − min delay after (ps).
    pub spread_after_ps: f64,
    /// Every member within tolerance of the target.
    pub within: bool,
    /// Members.
    pub nets: Vec<NetTune>,
}

/// Result of [`tune_match_groups`].
#[derive(Clone, Debug, Default, PartialEq)]
pub struct TuneReport {
    /// Per group.
    pub groups: Vec<GroupTune>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Unit {
    Single(NetId),
    Pair(NetId, NetId),
}

impl Unit {
    fn nets(self) -> Vec<NetId> {
        match self {
            Unit::Single(n) => vec![n],
            Unit::Pair(p, n) => vec![p, n],
        }
    }
}

/// One bump of an accordion: its first leg `at` steps along the segment, `h` steps high, on
/// the side of the outward step `o`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Bump {
    at: Coord,
    h: Coord,
    o: Point,
}

/// The chamfered polyline from `a` to `b` (direction step `u`) through `bumps`, sorted by
/// position, each `s` steps wide, every corner cut by `c` steps (45°).
fn bump_line(a: Point, b: Point, u: Point, bumps: &[Bump], s: Coord, c: Coord) -> Vec<Point> {
    let mut pts = Vec::with_capacity(8 * bumps.len() + 2);
    pts.push(a);
    for bp in bumps {
        let (base, o) = (a + u * bp.at, bp.o);
        for (v, din, dout) in
            [(base, u, o), (base + o * bp.h, o, u), (base + o * bp.h + u * s, u, -o), (base + u * s, -o, u)]
        {
            pts.push(v - din * c);
            pts.push(v + dout * c);
        }
    }
    pts.push(b);
    pts
}

/// The chamfered accordion polyline from `a` to `b`: `n` bumps of height `h` on side `o`,
/// the first `lead` steps from `a`, `2s` apart.
#[allow(clippy::too_many_arguments)]
fn accordion(
    a: Point,
    b: Point,
    u: Point,
    o: Point,
    lead: Coord,
    n: usize,
    h: Coord,
    s: Coord,
    c: Coord,
) -> Vec<Point> {
    let bumps: Vec<Bump> = (0..n as Coord).map(|k| Bump { at: lead + 2 * s * k, h, o }).collect();
    bump_line(a, b, u, &bumps, s, c)
}

/// The longest run `[f0, f1]` of steps along `a + u·k`, `0 ≤ k ≤ units`, outside every
/// neck-down courtyard (sampled every `step`; the ends are conservative by one sample).
fn free_span(board: &Board, a: Point, u: Point, units: Coord, step: Coord) -> Option<(Coord, Coord)> {
    let mut samples: Vec<Coord> = (0..).map(|i| i * step).take_while(|&k| k < units).collect();
    samples.push(units);
    let (mut best, mut start, mut last): (Option<(Coord, Coord)>, Option<Coord>, Coord) = (None, None, 0);
    let close = |s: Coord, e: Coord, best: &mut Option<(Coord, Coord)>| {
        if e > s && best.is_none_or(|(b0, b1)| e - s > b1 - b0) {
            *best = Some((s, e));
        }
    };
    for &k in &samples {
        if board.in_neckdown_region(a + u * k) {
            if let Some(s) = start.take() {
                close(s, last, &mut best);
            }
        } else {
            start.get_or_insert(k);
            last = k;
        }
    }
    if let Some(s) = start {
        close(s, last, &mut best);
    }
    best
}

/// Offsets an octilinear polyline by the perpendicular distance `d` to `side` (+1 left,
/// −1 right), exactly on the `snap` grid: each segment's offset line is shifted by whole
/// grid steps along its normal, rounded away from the centre-line (never closer than `d`),
/// and consecutive lines are intersected in integers. Every turn must be 45° (as in an
/// accordion), so the intersections are exact; `None` otherwise.
fn offset_exact(pts: &[Point], side: Coord, d: f64, snap: Coord) -> Option<Vec<Point>> {
    let mut v: Vec<Point> = Vec::new();
    for &p in pts {
        if v.last() != Some(&p) {
            v.push(p);
        }
    }
    let mut i = 1;
    while i + 1 < v.len() {
        if dir_of(v[i] - v[i - 1]) == dir_of(v[i + 1] - v[i]) {
            v.remove(i);
        } else {
            i += 1;
        }
    }
    if v.len() < 2 {
        return None;
    }
    // (point on the offset line, direction step) per segment.
    let mut lines: Vec<(Point, Point)> = Vec::with_capacity(v.len() - 1);
    for w in v.windows(2) {
        let (dx, dy) = DIRS[dir_of(w[1] - w[0])?];
        let per = if dx != 0 && dy != 0 { d / std::f64::consts::SQRT_2 } else { d };
        let m = ((per - 1e-6) / snap as f64).ceil() as Coord * snap;
        lines.push((w[0] + Point::new(-dy, dx) * (side * m), Point::new(dx, dy)));
    }
    let mut out = vec![lines[0].0];
    for k in 1..lines.len() {
        let ((q0, d0), (q1, d1)) = (lines[k - 1], lines[k]);
        let det = d0.x * d1.y - d0.y * d1.x;
        let w = q1 - q0;
        let num = w.x * d1.y - w.y * d1.x;
        if det == 0 || num % det != 0 {
            return None;
        }
        out.push(q0 + d0 * (num / det));
    }
    let (ql, dl) = lines[lines.len() - 1];
    let last = v[v.len() - 1];
    // The last vertex: the end point projected onto the last offset line.
    let along = (last - ql).x * dl.x + (last - ql).y * dl.y;
    let norm = dl.x * dl.x + dl.y * dl.y;
    if along % norm != 0 {
        return None;
    }
    out.push(ql + dl * (along / norm));
    Some(out)
}

fn poly_len(p: &[Point]) -> f64 {
    p.windows(2).map(|w| (w[1] - w[0]).length()).sum()
}

/// Integer steps (along, outward) for an octilinear segment and a side.
fn frame(a: Point, b: Point, left: bool) -> Option<(Point, Point)> {
    let (dx, dy) = DIRS[dir_of(b - a)?];
    let u = Point::new(dx, dy);
    let o = Point::new(-dy, dx);
    Some((u, if left { o } else { -o }))
}

struct Ctx<'a> {
    snap: Coord,
    max_amp: Coord,
    gap_mult: f64,
    shove: bool,
    /// Bumps may be as low as the chamfers allow (sides shorter than 1.5 widths), for the
    /// fine trims that pair phase matching needs.
    fine: bool,
    _board: std::marker::PhantomData<&'a Board>,
}

impl Ctx<'_> {
    fn up(&self, v: Coord) -> Coord {
        (v + self.snap - 1) / self.snap * self.snap
    }
    fn down(&self, v: Coord) -> Coord {
        v / self.snap * self.snap
    }
}

/// `true` if the polyline (net `net`, width `w`, on `layer`) clears all other-net copper
/// (ignoring `skip`) and keeps a meander gap to the net's own other copper.
#[allow(clippy::too_many_arguments)]
fn poly_clear(
    board: &Board,
    net: NetId,
    layer: LayerId,
    w: Coord,
    pts: &[Point],
    skip: &[TrackId],
    self_gap: Coord,
    others: &[NetId],
    anchors: &[Point],
) -> bool {
    let edge = board.edge_clearance(layer) + w / 2;
    for s in pts.windows(2) {
        if s[0] == s[1] {
            continue;
        }
        if !crate::grid::edge_ok(board, s[1], edge) {
            return false;
        }
        let shape = Shape::track(s[0], s[1], w);
        let blocked =
            board.clearance_conflicts(&shape, layer, Some(net), ProbeKind::Track).into_iter().any(|it| match it {
                ItemRef::Track(t) => !skip.contains(&t),
                _ => true,
            });
        if blocked {
            return false;
        }
    }
    // The meander itself: pieces that are not neighbours never touch (overlapping bumps).
    let pieces: Vec<router_core::Segment> =
        pts.windows(2).filter(|s| s[0] != s[1]).map(|s| router_core::Segment::new(s[0], s[1])).collect();
    for i in 0..pieces.len() {
        for j in i + 2..pieces.len() {
            if pieces[i].intersects(&pieces[j]) {
                return false;
            }
        }
    }
    // No piece of the meander may cross a track of the net (or the partner) on this layer
    // other than at a shared end: ordinary clearance asks nothing of the net's own copper,
    // and a meander laid over its neighbour (another meander on the next piece, or the
    // track it hangs off) is a self-crossing with acute corners.
    for s in pts.windows(2).filter(|s| s[0] != s[1]) {
        let core = router_core::Segment::new(s[0], s[1]);
        let bb = core.bbox().inflate(1);
        for it in board.query_rect(layer, bb) {
            let ItemRef::Track(t) = it else { continue };
            if skip.contains(&t) || !others.contains(&board.track(t).net) {
                continue;
            }
            let o = board.track(t).seg;
            // A zero-length track is a point: it can be touched, not crossed.
            if o.a == o.b || !core.intersects(&o) {
                continue;
            }
            let shared = [s[0], s[1]].iter().any(|p| *p == o.a || *p == o.b);
            // Touching only at a common end, not lying along each other.
            let along = core.dist_to_point(o.a) == 0.0 && core.dist_to_point(o.b) == 0.0
                || o.dist_to_point(s[0]) == 0.0 && o.dist_to_point(s[1]) == 0.0;
            let only_end = shared && !along && {
                let far = |p: Point| p != s[0] && p != s[1];
                (!far(o.a) || core.dist_to_point(o.a) > 0.0)
                    && (!far(o.b) || core.dist_to_point(o.b) > 0.0)
                    && [s[0], s[1]].iter().all(|&p| p == o.a || p == o.b || o.dist_to_point(p) > 0.0)
            };
            if !only_end {
                return false;
            }
        }
    }
    // Self-coupling: the interior of the meander keeps `self_gap` to the net's (and the
    // pair partner's) other tracks on this layer, except the tracks it (or its partner leg)
    // attaches to at the `anchors`, which only need ordinary clearance.
    let interior = &pts[1.min(pts.len())..pts.len().saturating_sub(1)];
    for s in interior.windows(2) {
        let shape = Shape::track(s[0], s[1], w);
        let near = board.query_rect(layer, shape.bbox().inflate(self_gap + w)).filter_map(|it| match it {
            ItemRef::Track(t) if !skip.contains(&t) && others.contains(&board.track(t).net) => Some(t),
            _ => None,
        });
        for t in near {
            let o = board.track(t);
            let touches = [o.seg.a, o.seg.b].iter().any(|p| anchors.contains(p));
            if touches {
                continue;
            }
            if !shape.clearance_ok(&o.shape(), self_gap) {
                return false;
            }
        }
    }
    true
}

/// Lengthens one net by about `need_ps` with single-ended serpentines (3-width leg gap,
/// default amplitude cap, shoving other nets aside where needed). Returns (ps added,
/// cycles). Used to phase-match a differential pair (it runs before the group tuner, so a
/// shoved neighbour is re-matched later).
pub(crate) fn lengthen(board: &mut Board, net: NetId, need_ps: f64, snap: Coord) -> (f64, usize) {
    let cx = Ctx {
        snap: snap.max(1),
        max_amp: TuneOptions::default().max_amplitude,
        gap_mult: 3.0,
        shove: true,
        fine: true,
        _board: std::marker::PhantomData,
    };
    tune_single(board, &cx, net, need_ps, &[], None)
}

/// [`lengthen`] with serpentines on `layer` only (per-layer skew of a pair).
pub(crate) fn lengthen_on(board: &mut Board, net: NetId, layer: LayerId, need_ps: f64, snap: Coord) -> (f64, usize) {
    let cx = Ctx {
        snap: snap.max(1),
        max_amp: TuneOptions::default().max_amplitude,
        gap_mult: 3.0,
        shove: true,
        fine: true,
        _board: std::marker::PhantomData,
    };
    tune_single(board, &cx, net, need_ps, &[], Some(layer))
}

/// Full (not necked-down) track width of `net` on `layer`.
fn full_width(board: &Board, net: NetId, layer: LayerId) -> Coord {
    let rules = &board.rules;
    rules.class(board.net(net).class).rule(layer).trace_width.max(rules.limits.min_trace_width)
}

/// `true` if every guarded net is still at most its allowed delay (ps).
fn guard_holds(board: &Board, guard: &[(NetId, f64)]) -> bool {
    let nets: Vec<NetId> = guard.iter().map(|g| g.0).collect();
    let d = net_delays(board, &nets);
    guard.iter().all(|(n, max)| d[n].total_ps() <= *max)
}

/// Accordion dimensions for one straight track, in direction steps.
#[derive(Clone, Copy, Debug)]
struct Comb {
    /// Leg pitch (centre to centre): `meander_gap_multiplier + 1` widths.
    s: Coord,
    /// Lowest and highest bump.
    h_min: Coord,
    h_max: Coord,
    /// Self-coupling gap to the net's own copper.
    gap: Coord,
    /// Length lost to the four chamfers of one bump.
    corner: f64,
}

impl Comb {
    fn gain(&self, h: Coord) -> f64 {
        2.0 * h as f64 - self.corner
    }
}

/// The straight run a skyline accordion replaces: from `a` to `b` on `layer`, a footprint
/// `width` wide (one track, or both legs of a pair around its centre-line), owned by `nets`
/// and drawn by the tracks `skip`.
struct Run<'a> {
    a: Point,
    b: Point,
    layer: LayerId,
    width: Coord,
    nets: &'a [NetId],
    skip: &'a [TrackId],
}

/// Variable-height meanders for a straight run, `need_steps` long (direction steps),
/// inside the free span `[f0, f1]` of the run.
///
/// The free height beside the run is measured on both sides at fine steps along it (the
/// highest leg that clears other nets' copper, keeps the self-coupling gap to the run's own
/// copper and stays out of neck-down courtyards). A dynamic programme then places the bumps
/// of greatest total gain wherever the room is, each as high as its whole width allows, so
/// a bump can rise inside a neighbour's bump or between its legs where a uniform accordion
/// finds nothing. The fewest, tallest bumps that cover the need are kept and levelled to a
/// common cap so the gain lands on the need. `finish` turns bumps into copper and checks
/// it exactly (`None` if it does not clear). Returns its result and the bump count.
#[allow(clippy::too_many_arguments)]
fn skyline<T>(
    board: &Board,
    cx: &Ctx<'_>,
    run: &Run<'_>,
    span: (Coord, Coord),
    comb: Comb,
    lead: Coord,
    need_steps: f64,
    finish: impl Fn(&[Bump], Coord) -> Option<T>,
) -> Option<(T, usize)> {
    let (a, b, w, layer) = (run.a, run.b, run.width, run.layer);
    let (u, o) = frame(a, b, true)?;
    let diag = u.x != 0 && u.y != 0;
    let unit_len = if diag { std::f64::consts::SQRT_2 } else { 1.0 };
    // Columns: a leg at `lo + i·q`; a bump spans `cols` columns, legs `s` apart.
    let q = cx.up(comb.s / 4).max(cx.snap);
    let cols = (comb.s + q - 1) / q;
    let s = cols * q;
    let lo = span.0 + lead;
    let hi = span.1 - lead;
    if hi - lo < s {
        return None;
    }
    let n = ((hi - lo) / q + 1) as usize;
    let edge = board.edge_clearance(layer) + w / 2;
    let own = |it: ItemRef| match it {
        ItemRef::Track(t) if run.skip.contains(&t) => true,
        _ => board.item_net(it).is_some_and(|net| run.nets.contains(&net)),
    };
    let leg_clear = |base: Point, top: Point| -> bool {
        let mid = Point::new((base.x + top.x) / 2, (base.y + top.y) / 2);
        if !crate::grid::edge_ok(board, top, edge) || board.in_neckdown_region(top) || board.in_neckdown_region(mid) {
            return false;
        }
        let shape = Shape::track(base, top, w);
        if board.has_conflict_except(&shape, layer, Some(run.nets[0]), ProbeKind::Track, own) {
            return false;
        }
        board.query_rect(layer, shape.bbox().inflate(comb.gap + w)).all(|it| match it {
            ItemRef::Track(t) if !run.skip.contains(&t) && run.nets.contains(&board.track(t).net) => {
                shape.clearance_ok(&board.track(t).shape(), comb.gap)
            }
            _ => true,
        })
    };
    // Free height per side and column (0: not even the lowest bump fits).
    let quant = cx.up((10_000.0 / unit_len) as Coord);
    let height = |k: Coord, o: Point| -> Coord {
        let base = a + u * k;
        let ok = |h: Coord| leg_clear(base, base + o * h);
        if ok(comb.h_max) {
            return comb.h_max;
        }
        if !ok(comb.h_min) {
            return 0;
        }
        let (mut good, mut bad) = (comb.h_min, comb.h_max);
        while bad - good > quant {
            let mid = cx.down((good + bad) / 2);
            if mid <= good {
                break;
            }
            if ok(mid) {
                good = mid;
            } else {
                bad = mid;
            }
        }
        good
    };
    let sides = [o, -o];
    let free: Vec<Vec<Coord>> =
        sides.iter().map(|&side| (0..n).map(|i| height(lo + i as Coord * q, side)).collect()).collect();
    // Highest bump with its first leg at column i: the lowest free height under its top.
    let cols = cols as usize;
    let top: Vec<Vec<Coord>> = free
        .iter()
        .map(|f| {
            (0..n).map(|i| if i + cols < n { f[i..=i + cols].iter().copied().min().unwrap_or(0) } else { 0 }).collect()
        })
        .collect();
    // best[i]: greatest gain from bumps starting at column i or later; consecutive bumps
    // keep a straight run of at least `s` between them.
    let mut best = vec![0.0f64; n + 2 * cols + 1];
    let mut pick: Vec<Option<usize>> = vec![None; n];
    for i in (0..n).rev() {
        best[i] = best[i + 1];
        for (side, heights) in top.iter().enumerate() {
            let h = heights[i];
            if h >= comb.h_min {
                let g = comb.gain(h) + best[i + 2 * cols];
                if g > best[i] {
                    best[i] = g;
                    pick[i] = Some(side);
                }
            }
        }
    }
    let mut room: Vec<Bump> = Vec::new();
    let mut i = 0;
    while i < n {
        match pick[i] {
            Some(side) => {
                room.push(Bump { at: lo + i as Coord * q, h: top[side][i], o: sides[side] });
                i += 2 * cols;
            }
            None => i += 1,
        }
    }
    let centre = (lo + hi - s) / 2;
    loop {
        if room.is_empty() {
            return None;
        }
        // The fewest tallest bumps (nearest the middle on ties) that cover the need ...
        let mut order: Vec<usize> = (0..room.len()).collect();
        order.sort_by_key(|&k| (std::cmp::Reverse(room[k].h), (room[k].at - centre).abs(), k));
        let (mut m, mut total) = (0, 0.0);
        while m < order.len() && total < need_steps {
            total += comb.gain(room[order[m]].h);
            m += 1;
        }
        let chosen = &order[..m];
        // ... levelled: the lowest common cap whose gain still covers it.
        let gain_at = |cap: Coord| chosen.iter().map(|&k| comb.gain(room[k].h.min(cap))).sum::<f64>();
        let tallest = chosen.iter().map(|&k| room[k].h).max().unwrap_or(comb.h_min);
        let cap = if gain_at(tallest) <= need_steps {
            tallest
        } else {
            let (mut lo_c, mut hi_c) = (comb.h_min, tallest);
            if gain_at(lo_c) >= need_steps {
                hi_c = lo_c;
            }
            while hi_c - lo_c > cx.snap {
                let mid = cx.up((lo_c + hi_c) / 2);
                if mid >= hi_c {
                    break;
                }
                if gain_at(mid) >= need_steps {
                    hi_c = mid;
                } else {
                    lo_c = mid;
                }
            }
            hi_c
        };
        let mut bumps: Vec<Bump> = chosen.iter().map(|&k| Bump { h: room[k].h.min(cap), ..room[k] }).collect();
        bumps.sort_by_key(|bp| bp.at);
        if let Some(done) = finish(&bumps, s) {
            return Some((done, bumps.len()));
        }
        // Sampling missed something: drop the bumps that fail on their own and retry.
        let before = room.len();
        room.retain(|bp| finish(&[Bump { h: bp.h.min(cap), ..*bp }], s).is_some());
        if room.len() == before {
            return None;
        }
    }
}

/// Lengthens a single-ended net by about `need_ps`. Returns (ps added, cycles).
fn tune_single(
    board: &mut Board,
    cx: &Ctx<'_>,
    net: NetId,
    mut need_ps: f64,
    guard: &[(NetId, f64)],
    only: Option<LayerId>,
) -> (f64, usize) {
    let (mut added, mut cycles) = (0.0, 0);
    let mut tried: Vec<(Point, Point)> = Vec::new();
    loop {
        if need_ps <= 0.02 {
            break;
        }
        // The untried unfixed straight segment with the longest run outside neck-down
        // regions (BGA courtyards are never meandered, nor are necked-down tracks, whose
        // width is only legal inside them).
        let step = cx.up(50_000);
        let cand = board
            .tracks()
            .filter(|(_, t)| t.net == net && t.fixed == FixedState::Unfixed && !tried.contains(&(t.seg.a, t.seg.b)))
            .filter(|(_, t)| only.is_none_or(|l| t.layer == l))
            .filter(|(_, t)| t.width >= full_width(board, t.net, t.layer))
            .filter_map(|(id, t)| {
                let (u, _) = frame(t.seg.a, t.seg.b, true)?;
                let units = (t.seg.b - t.seg.a).x.abs().max((t.seg.b - t.seg.a).y.abs());
                let span = free_span(board, t.seg.a, u, units, step)?;
                let weight = if u.x != 0 && u.y != 0 { 1414 } else { 1000 };
                Some((id, t.clone(), span, (span.1 - span.0) * weight))
            })
            .max_by_key(|&(id, _, _, free)| (free, std::cmp::Reverse(id)));
        let Some((tid, t, (f0, f1), _)) = cand else { break };
        tried.push((t.seg.a, t.seg.b));
        let ps_per_nm = board.stackup().layer(t.layer).ps_per_mm() / MM as f64;
        let w = t.width;
        let (a, b) = (t.seg.a, t.seg.b);
        let Some((u0, _)) = frame(a, b, true) else { continue };
        let diag = (b - a).x != 0 && (b - a).y != 0;
        let unit_len = if diag { std::f64::consts::SQRT_2 } else { 1.0 };
        // Geometry in direction steps.
        let s = cx.up(((((cx.gap_mult + 1.0) * w as f64) / unit_len).ceil()) as Coord);
        // Every bend segment at least 1.5 widths (Sierra Circuits, High-Speed PCB Design
        // Guide p 87): a chamfer of c steps is c·√2 steps long.
        let seg = 1.5 * w as f64 / unit_len;
        let c = cx.up((seg / std::f64::consts::SQRT_2).ceil() as Coord).min(s / 2);
        let lead = cx.up(((2 * w) as f64 / unit_len).ceil() as Coord).max(c);
        let n_max = ((f1 - f0 - 2 * lead) / (2 * s)).max(0) as usize;
        if n_max == 0 {
            continue;
        }
        let corner = 4.0 * c as f64 * (2.0 - std::f64::consts::SQRT_2); // steps saved per cycle
        let h_max = cx.down((cx.max_amp as f64 / unit_len) as Coord);
        // Low bumps are fine (the legs keep their pitch); they allow fine trims. Their
        // straight sides stay 1.5 widths long too, except for pair phase matching.
        let side = if cx.fine { cx.snap } else { seg.ceil() as Coord };
        let h_min = cx.up(2 * c + side);
        let need_steps = need_ps / ps_per_nm / unit_len;
        // Amplitude that lands exactly on the need with `n` cycles.
        let h_for = |n: usize| ((need_steps / n as f64 + corner) / 2.0).ceil() as Coord;
        // Amplitude caps to try, highest first; under each cap, the fewest cycles that fit
        // (so a lower cap trades amplitude for more cycles at the same gain).
        let mut caps = Vec::new();
        let mut cap = h_max.min(cx.up(h_for(1).max(h_min)));
        while cap >= h_min {
            caps.push(cap);
            cap = cx.down(cap * 3 / 5);
        }
        let gap = cx.up((cx.gap_mult * w as f64) as Coord);
        // Variable-height bumps wherever there is room first; a uniform accordion (which may
        // shove neighbours aside) when there is none.
        let comb = Comb { s, h_min, h_max, gap, corner };
        // The lowest bump would overshoot by more than it leaves short: stop here.
        if need_steps < comb.gain(h_min) / 2.0 {
            continue;
        }
        let skyline_lead = cx.up((((cx.gap_mult + 1.0) * w as f64) / unit_len).ceil() as Coord).max(lead);
        let run = Run { a, b, layer: t.layer, width: w, nets: &[net], skip: &[tid] };
        let mut placed = skyline(board, cx, &run, (f0, f1), comb, skyline_lead, need_steps, |bumps, s| {
            let pts = bump_line(a, b, u0, bumps, s, c);
            poly_clear(board, net, t.layer, w, &pts, &[tid], gap, &[net], &[a, b]).then_some(pts)
        });
        'search: for &cap in &caps {
            if placed.is_some() {
                break;
            }
            let n = (1..=n_max).find(|&n| h_for(n) <= cap).unwrap_or(n_max);
            let h = cx.up(h_for(n).max(h_min)).min(cap);
            // Where along the free span: centred first (segment ends tend to be crowded by
            // pads and corners), then hugging either end.
            let lo = f0 + lead;
            let spare = f1 - lead - 2 * s * n as Coord - lo;
            let mut leads = vec![lo + cx.down(spare / 2), lo, lo + cx.down(spare)];
            leads.dedup();
            for left in [true, false] {
                let Some((u, o)) = frame(a, b, left) else { continue };
                for &at in &leads {
                    let pts = accordion(a, b, u, o, at, n, h, s, c);
                    let fits = |bd: &Board| poly_clear(bd, net, t.layer, w, &pts, &[tid], gap, &[net], &[a, b]);
                    // Blocked only by other nets' unfixed tracks? Shove them aside, keeping
                    // the shove only if it made room and no guarded group member got slower
                    // than allowed (shoved tracks get longer).
                    if fits(board)
                        || (cx.shove
                            && crate::shove::make_room(board, net, t.layer, w, &pts, &[tid], o, 8, cx.snap, &|bd| {
                                fits(bd) && guard_holds(bd, guard)
                            }))
                    {
                        placed = Some((pts, n));
                        break 'search;
                    }
                }
            }
        }
        if let Some((pts, n)) = placed {
            board.remove_track(tid);
            for seg in pts.windows(2).filter(|s| s[0] != s[1]) {
                if let Ok(id) = board.add_track(net, t.layer, seg[0], seg[1], w, FixedState::Unfixed) {
                    board.meander_tracks.insert(id);
                }
            }
            let ps = (poly_len(&pts) - (b - a).length()) * ps_per_nm;
            added += ps;
            need_ps -= ps;
            cycles += n;
        }
    }
    (added, cycles)
}

/// Splits `a`'s unfixed straight tracks at the projections of the ends of `b`'s parallel
/// tracks running beside them at the pair spacing (collinear pieces, on the `snap` grid).
fn split_to_partner(board: &mut Board, class: router_core::ids::NetClassId, a: NetId, b: NetId, snap: Coord) {
    let snap = snap.max(1);
    let tracks: Vec<(TrackId, router_core::board::Track)> = board
        .tracks()
        .filter(|(_, t)| t.net == a && t.fixed == FixedState::Unfixed)
        .map(|(id, t)| (id, t.clone()))
        .collect();
    for (tid, t) in tracks {
        let Some(d) = dir_of(t.seg.b - t.seg.a) else { continue };
        let rule = board.rules.class(class).rule(t.layer);
        let gap = board.rules.class(class).pair_gap(t.layer);
        let pitch = (rule.trace_width.max(board.rules.limits.min_trace_width) + gap) as f64;
        let (ux, uy) = crate::grid::DIRS[d];
        // Position along the track in lattice steps of `u` (exact for octilinear points).
        let along = |q: Point| ((q - t.seg.a).x * ux + (q - t.seg.a).y * uy) / (ux * ux + uy * uy);
        let total = along(t.seg.b);
        let mut cuts: Vec<Coord> = Vec::new();
        for (_, o) in board.tracks().filter(|(_, o)| o.net == b && o.layer == t.layer) {
            let Some(od) = dir_of(o.seg.b - o.seg.a) else { continue };
            if od != d && od != (d + 4) % 8 {
                continue;
            }
            if (t.seg.dist_to_segment(&o.seg) - pitch).abs() > 4.0 * snap as f64 + 10.0 {
                continue;
            }
            for q in [o.seg.a, o.seg.b] {
                let s = along(q) / snap * snap;
                if s > snap && s < total - snap {
                    cuts.push(s);
                }
            }
        }
        cuts.sort_unstable();
        cuts.dedup();
        if cuts.is_empty() {
            continue;
        }
        let pt = |s: Coord| Point::new(t.seg.a.x + ux * s, t.seg.a.y + uy * s);
        board.remove_track(tid);
        // Pieces of a tagged meander (phase bumps, earlier accordions) stay tagged.
        let tagged = board.meander_tracks.remove(&tid);
        let mut prev = t.seg.a;
        for s in cuts.into_iter().chain(std::iter::once(total)) {
            let q = if s == total { t.seg.b } else { pt(s) };
            if q != prev {
                if let Ok(id) = board.add_track(a, t.layer, prev, q, t.width, FixedState::Unfixed)
                    && tagged
                {
                    board.meander_tracks.insert(id);
                }
                prev = q;
            }
        }
    }
}

/// Lengthens a differential pair by about `need_ps` with coupled accordions on its
/// coupled straight sections. Returns (ps added to the P leg, cycles).
/// With `spend` a pair may go past its uncoupled limit.
fn tune_pair(
    board: &mut Board,
    cx: &Ctx<'_>,
    p: NetId,
    n: NetId,
    mut need_ps: f64,
    tol: f64,
    spend: bool,
) -> (f64, usize) {
    let (mut added, mut cycles) = (0.0, 0);
    let mut tried: Vec<(Point, Point)> = Vec::new();
    let class = board.diff_pair_of(p).and_then(|id| board.diff_pair(id).class).unwrap_or(board.net(p).class);
    // Phase bumps (or a breakout) break one leg's straight run where the other's is whole:
    // cut each leg where the partner's straight segments start and end, so every stretch
    // where both legs run straight is a coupled section of matching segments.
    split_to_partner(board, class, p, n, cx.snap);
    split_to_partner(board, class, n, p, cx.snap);
    // Every bump's turns cost coupled length (the inner leg's corners are shorter): a bump
    // that would take a pair within its uncoupled limit (KiCad's `diff_pair_uncoupled`,
    // DRC `PairUncoupled`) past it is taken back. A pair already past it fails that rule
    // whatever its bumps cost, so it is tuned as before.
    let unc_limit = board
        .rules
        .class(class)
        .max_uncoupled_length
        .map(|m| (2 * m) as f64 + 500.0)
        .filter(|_| !spend)
        .filter(|&lim| router_core::drc::uncoupled_length(board, p, n).0 <= lim);
    loop {
        if need_ps <= 0.02 {
            break;
        }
        let Some((pid, nid)) = coupled_section(board, cx, class, p, n, &tried) else { break };
        let (pt, nt) = (board.track(pid).clone(), board.track(nid).clone());
        tried.push((pt.seg.a, pt.seg.b));
        let w = pt.width;
        let ps_per_nm = board.stackup().layer(pt.layer).ps_per_mm() / MM as f64;
        // The whole need first; where that bump would take the pair past its uncoupled
        // limit, the least that brings it within tolerance (a lower bump on fewer turns),
        // then both as a hump, which turns half as often.
        let mut tries = vec![(need_ps, false)];
        let least = need_ps - 0.9 * tol;
        if unc_limit.is_some() {
            let low = (least > 0.02 && least < need_ps).then_some(least);
            tries.extend(low.map(|x| (x, false)));
            tries.push((need_ps, true));
            tries.extend(low.map(|x| (x, true)));
        }
        let (mut pid, mut nid) = (pid, nid);
        for (want, hump) in tries {
            let Some((lp, ln, k)) = pair_bump(board, cx, p, n, pid, nid, want, tol, hump) else { continue };
            board.remove_track(pid);
            board.remove_track(nid);
            let (p_tagged, n_tagged) = (board.meander_tracks.remove(&pid), board.meander_tracks.remove(&nid));
            let mut added_ids = Vec::new();
            for seg in lp.windows(2).filter(|s| s[0] != s[1]) {
                if let Ok(id) = board.add_track(p, pt.layer, seg[0], seg[1], w, FixedState::Unfixed) {
                    board.meander_tracks.insert(id);
                    added_ids.push(id);
                }
            }
            for seg in ln.windows(2).filter(|s| s[0] != s[1]) {
                if let Ok(id) = board.add_track(n, pt.layer, seg[0], seg[1], nt.width, FixedState::Unfixed) {
                    board.meander_tracks.insert(id);
                    added_ids.push(id);
                }
            }
            if unc_limit.is_some_and(|lim| router_core::drc::uncoupled_length(board, p, n).0 > lim) {
                for id in added_ids {
                    board.meander_tracks.remove(&id);
                    board.remove_track(id);
                }
                let (Ok(a), Ok(b)) = (
                    board.add_track(p, pt.layer, pt.seg.a, pt.seg.b, w, FixedState::Unfixed),
                    board.add_track(n, nt.layer, nt.seg.a, nt.seg.b, nt.width, FixedState::Unfixed),
                ) else {
                    break;
                };
                for (id, was) in [(a, p_tagged), (b, n_tagged)] {
                    if was {
                        board.meander_tracks.insert(id);
                    }
                }
                (pid, nid) = (a, b);
                continue;
            }
            let ps = (poly_len(&lp) - (pt.seg.b - pt.seg.a).length()) * ps_per_nm;
            added += ps;
            need_ps -= ps;
            cycles += k;
            break;
        }
    }
    (added, cycles)
}

/// The longest untried coupled section of a pair: an unfixed full-width octilinear P
/// segment with an N segment beside it at the pair pitch, parallel and of about its length.
fn coupled_section(
    board: &Board,
    cx: &Ctx<'_>,
    class: router_core::ids::NetClassId,
    p: NetId,
    n: NetId,
    tried: &[(Point, Point)],
) -> Option<(TrackId, TrackId)> {
    // Coupled sections: a P segment with a parallel N segment at the pair spacing.
    let mut best: Option<(TrackId, TrackId, f64)> = None;
    for (pid, pt) in board.tracks().filter(|(_, t)| t.net == p && t.fixed == FixedState::Unfixed) {
        if tried.contains(&(pt.seg.a, pt.seg.b)) || dir_of(pt.seg.b - pt.seg.a).is_none() {
            continue;
        }
        if pt.width < full_width(board, p, pt.layer) {
            continue;
        }
        let rule = board.rules.class(class).rule(pt.layer);
        let gap = board.rules.class(class).pair_gap(pt.layer);
        let pitch = (rule.trace_width.max(board.rules.limits.min_trace_width) + gap) as f64;
        let len = (pt.seg.b - pt.seg.a).length();
        for (nid, nt) in
            board.tracks().filter(|(_, t)| t.net == n && t.layer == pt.layer && t.fixed == FixedState::Unfixed)
        {
            let same = dir_of(nt.seg.b - nt.seg.a) == dir_of(pt.seg.b - pt.seg.a);
            let rev = dir_of(nt.seg.a - nt.seg.b) == dir_of(pt.seg.b - pt.seg.a);
            if !same && !rev {
                continue;
            }
            let d = pt.seg.dist_to_segment(&nt.seg);
            if (d - pitch).abs() > 4.0 * cx.snap as f64 + 10.0 {
                continue;
            }
            let nl = (nt.seg.b - nt.seg.a).length();
            if (nl - len).abs() > 0.2 * len {
                continue;
            }
            if best.is_none_or(|(_, _, bl)| len > bl) {
                best = Some((pid, nid, len));
            }
        }
    }
    best.map(|(pid, nid, _)| (pid, nid))
}

/// A coupled accordion on one coupled section (`pid` beside `nid`): variable-height bumps
/// on the pair's centre-line first, else uniform accordions, both legs offset from the
/// centre-line and probed clear. With `hump`, one 45° trapezoid instead: it adds only
/// 0.83 of its height, but at half a bump's turns, which are what costs coupled length.
/// The new P and N legs and the cycles, or `None`.
#[allow(clippy::too_many_arguments)]
fn pair_bump(
    board: &Board,
    cx: &Ctx<'_>,
    p: NetId,
    n: NetId,
    pid: TrackId,
    nid: TrackId,
    need_ps: f64,
    tol: f64,
    hump: bool,
) -> Option<(Vec<Point>, Vec<Point>, usize)> {
    let (pt, nt) = (board.track(pid).clone(), board.track(nid).clone());
    // Orient N like P.
    let (na, nb) = if dir_of(nt.seg.b - nt.seg.a) == dir_of(pt.seg.b - pt.seg.a) {
        (nt.seg.a, nt.seg.b)
    } else {
        (nt.seg.b, nt.seg.a)
    };
    let w = pt.width;
    let (u0, l0) = frame(pt.seg.a, pt.seg.b, true)?;
    let diag = u0.x != 0 && u0.y != 0;
    let unit_len = if diag { std::f64::consts::SQRT_2 } else { 1.0 };
    // N's line, in normal steps from P's line (signed: + is P's left).
    let off = (na - pt.seg.a).x * l0.x + (na - pt.seg.a).y * l0.y;
    let l2 = l0.x * l0.x + l0.y * l0.y;
    if off == 0 || off % l2 != 0 {
        return None;
    }
    let (n_side, k_steps) = (off.signum(), off.abs() / l2);
    // The centre-line sits `kp` steps from P (on the grid), `k_steps - kp` from N.
    let kp = cx.down(k_steps / 2).max(0);
    let (ca, cb) = (pt.seg.a + l0 * (n_side * kp), pt.seg.b + l0 * (n_side * kp));
    let half = k_steps as f64 * unit_len / 2.0;
    let units = (cb - ca).x.abs().max((cb - ca).y.abs());
    // N's ends must sit beside the accordion's straight leads.
    let stagger = |q: Point, c: Point| ((q - c).x * u0.x + (q - c).y * u0.y).abs();
    let (f0, f1) = free_span(board, ca, u0, units, cx.up(50_000))?;
    let s = cx.up((((2.0 * half + w as f64 + cx.gap_mult * w as f64) / unit_len).ceil()) as Coord);
    // The inner leg's chamfers are shorter than the centre-line's by 2·tan(22.5°) per
    // unit of offset: size them so that leg's still reach 1.5 widths.
    let inner = (1.5 * w as f64 + 2.0 * (std::f64::consts::SQRT_2 - 1.0) * half) / std::f64::consts::SQRT_2;
    let c = cx.up((half.max(inner) / unit_len).ceil() as Coord).min(s / 2);
    let lead = cx.up(((2.0 * half + 2.0 * w as f64) / unit_len).ceil() as Coord).max(c);
    let n_max = ((f1 - f0 - 2 * lead) / (2 * s)).max(0) as usize;
    if n_max == 0 || stagger(na, ca).max(stagger(nb, cb)) * 2 > lead {
        return None;
    }
    let ps_per_nm = board.stackup().layer(pt.layer).ps_per_mm() / MM as f64;
    // Every cycle turns left and right equally, so both legs gain what the centre-line
    // gains.
    let corner = 4.0 * c as f64 * (2.0 - std::f64::consts::SQRT_2);
    let h_max = cx.down((cx.max_amp as f64 / unit_len) as Coord);
    // The inner leg's chamfers need the bump to be at least 2c + the pair spacing high.
    let h_min = cx.up(2 * c + (2.0 * half / unit_len).ceil() as Coord);
    let need_steps = need_ps / ps_per_nm / unit_len;
    let h_for = |k: usize| ((need_steps / k as f64 + corner) / 2.0).ceil() as Coord;
    let mut caps = Vec::new();
    let mut cap = h_max.min(cx.up(h_for(1).max(h_min)));
    while cap >= h_min {
        caps.push(cap);
        cap = cx.down(cap * 3 / 5);
    }
    let gap = cx.up((cx.gap_mult * w as f64) as Coord);
    let anchors = [pt.seg.a, pt.seg.b, na, nb];
    let skip = [pid, nid];
    let base_len = (pt.seg.b - pt.seg.a).length();
    let dp = kp as f64 * unit_len;
    let dn = (k_steps - kp) as f64 * unit_len;
    // Both legs of a bump offset from its centre-line; `None` unless they clear and the
    // gain stays within `over` of the need.
    let legs = |centre: &[Point], over: f64| -> Option<(Vec<Point>, Vec<Point>)> {
        let mut lp = offset_exact(centre, -n_side, dp, cx.snap)?;
        let mut ln = offset_exact(centre, n_side, dn, cx.snap)?;
        let (lp_len, ln_len) = (lp.len(), ln.len());
        lp[0] = pt.seg.a;
        lp[lp_len - 1] = pt.seg.b;
        ln[0] = na;
        ln[ln_len - 1] = nb;
        if (poly_len(&lp) - base_len) * ps_per_nm > need_ps + over {
            return None;
        }
        (poly_clear(board, p, pt.layer, w, &lp, &skip, gap, &[p, n], &anchors)
            && poly_clear(board, n, pt.layer, nt.width, &ln, &skip, gap, &[p, n], &anchors))
        .then_some((lp, ln))
    };
    if hump {
        let h = cx.up((need_steps / (2.0 * (std::f64::consts::SQRT_2 - 1.0))).ceil() as Coord).max(c);
        let run = 2 * h + lead;
        let (lo, spare) = (f0 + lead, f1 - f0 - 2 * lead - run);
        if h > h_max || spare < 0 {
            return None;
        }
        let mut leads = vec![lo + cx.down(spare / 2), lo, lo + cx.down(spare)];
        leads.dedup();
        for left in [true, false] {
            let Some((u, o)) = frame(ca, cb, left) else { continue };
            for &at in &leads {
                let up = ca + u * at;
                let centre = [ca, up, up + (u + o) * h, up + (u + o) * h + u * lead, up + u * run, cb];
                if let Some((lp, ln)) = legs(&centre, 0.5 * tol) {
                    return Some((lp, ln, 1));
                }
            }
        }
        return None;
    }
    // Variable-height bumps on the centre-line first (the probe covers both legs).
    let comb = Comb { s, h_min, h_max, gap, corner };
    let run = Run {
        a: ca,
        b: cb,
        layer: pt.layer,
        width: 2 * dp.max(dn).ceil() as Coord + w.max(nt.width),
        nets: &[p, n],
        skip: &skip,
    };
    let mut placed = skyline(board, cx, &run, (f0, f1), comb, lead.max(s), need_steps, |bumps, s| {
        legs(&bump_line(ca, cb, u0, bumps, s, c), 0.5 * tol)
    })
    .map(|((lp, ln), k)| (lp, ln, k));
    // An accordion's step is coarse (minimum height, grid rounding): first only one that
    // lands within target + tolerance / 2 (as shoves for meanders), else one within
    // target + tolerance (still matched).
    'tier: for over in [0.5 * tol, tol] {
        if placed.is_some() {
            break;
        }
        for &cap in &caps {
            let k = (1..=n_max).find(|&k| h_for(k) <= cap).unwrap_or(n_max);
            let h = cx.up(h_for(k).max(h_min)).min(cap);
            let lo = f0 + lead;
            let spare = f1 - lead - 2 * s * k as Coord - lo;
            let mut leads = vec![lo + cx.down(spare / 2), lo, lo + cx.down(spare)];
            leads.dedup();
            for left in [true, false] {
                let Some((u, o)) = frame(ca, cb, left) else { continue };
                for &at in &leads {
                    let centre = accordion(ca, cb, u, o, at, k, h, s, c);
                    if let Some((lp, ln)) = legs(&centre, over) {
                        placed = Some((lp, ln, k));
                        break 'tier;
                    }
                }
            }
        }
    }
    placed
}

/// Lengthens every match group's members to the group's slowest member.
pub fn tune_match_groups(board: &mut Board, opts: &TuneOptions) -> TuneReport {
    tune_match_groups_spending(board, opts, &[])
}

/// [`tune_match_groups`], the pairs whose P net is in `spend` free to go past their
/// uncoupled limit.
pub(crate) fn tune_match_groups_spending(board: &mut Board, opts: &TuneOptions, spend: &[NetId]) -> TuneReport {
    let mut report = TuneReport::default();
    let groups = board.match_groups.clone();
    for g in groups {
        if opts.groups.as_ref().is_some_and(|only| !only.contains(&g.name)) {
            continue;
        }
        // A group whose limit is a length (KiCad `skew` in mm) is matched in length:
        // copper plus via barrels, as KiCad measures it. Tuning runs against a copy of
        // the stackup with one velocity everywhere (the fastest layer's, the one the
        // tolerance was converted with), so every delay below is length × that rate.
        let saved = g.by_length.then(|| {
            let real = board.stackup().clone();
            *board.stackup_mut() = real.uniform(length_dk(&real));
            real
        });
        // Units: pair members tuned together.
        let mut units: Vec<Unit> = Vec::new();
        for net in g.reference.into_iter().chain(g.nets.iter().copied()) {
            let unit = match board.diff_pair_of(net).map(|id| board.diff_pair(id)) {
                Some(d) => Unit::Pair(d.p, d.n),
                None => Unit::Single(net),
            };
            if !units.contains(&unit) {
                units.push(unit);
            }
        }
        // Delays; for a group matched in length, KiCad's lengths at the one velocity (it
        // leaves out what winds inside the vias and pads a run ends on, `kicad_lengths`).
        let rate = saved.as_ref().map(|_| board.stackup().layer(LayerId(0)).ps_per_mm() / MM as f64);
        let measure = |board: &Board, nets: &[NetId]| -> HashMap<NetId, f64> {
            match rate {
                Some(r) => router_core::drc::kicad_lengths(board, nets).into_iter().map(|(n, l)| (n, l * r)).collect(),
                None => net_delays(board, nets).into_iter().map(|(n, d)| (n, d.total_ps())).collect(),
            }
        };
        let delay_of = |board: &Board, u: Unit| -> f64 {
            let d = measure(board, &u.nets());
            u.nets().iter().map(|n| d[n]).fold(f64::MIN, f64::max)
        };
        let all: Vec<NetId> = units.iter().flat_map(|u| u.nets()).collect();
        let before: Vec<f64> = units.iter().map(|&u| delay_of(board, u)).collect();
        let target = before.iter().copied().fold(f64::MIN, f64::max);
        let cx = Ctx {
            snap: opts.snap.max(1),
            max_amp: opts.max_amplitude,
            gap_mult: g.meander_gap_multiplier.max(1.0),
            shove: opts.shove,
            fine: false,
            _board: std::marker::PhantomData,
        };
        // A few passes: a member left short can retry once its neighbours have moved.
        // Shoving may lengthen other members, but never past target + tolerance / 2, so
        // members already matched stay matched and the target does not move.
        let mut cycles = vec![0usize; units.len()];
        for _pass in 0..3 {
            let mut progressed = false;
            // Largest need first: the members furthest from the target claim the free room
            // beside them before members already near it (which fit in small bumps) take it.
            let needs: Vec<f64> = units.iter().map(|&u| target - delay_of(board, u)).collect();
            let mut order: Vec<usize> = (0..units.len()).collect();
            order.sort_by(|&x, &y| needs[y].total_cmp(&needs[x]).then(x.cmp(&y)));
            for k in order {
                let u = units[k];
                let need = target - delay_of(board, u);
                if need <= 0.02 {
                    continue;
                }
                // Shoves are held to raw delays: each member's ceiling in that measure.
                let (d, m) = (net_delays(board, &all), measure(board, &all));
                let guard: Vec<(NetId, f64)> = units
                    .iter()
                    .enumerate()
                    .filter(|&(j, _)| j != k)
                    .flat_map(|(_, v)| v.nets())
                    .map(|n| {
                        let raw = d[&n].total_ps();
                        (n, (target + 0.5 * g.tolerance_ps.max(0.0) + raw - m[&n]).max(raw + 0.01))
                    })
                    .collect();
                let c = match u {
                    Unit::Single(n) => tune_single(board, &cx, n, need, &guard, None).1,
                    Unit::Pair(p, n) => {
                        tune_pair(board, &cx, p, n, need, g.tolerance_ps.max(0.0), spend.contains(&p)).1
                    }
                };
                cycles[k] += c;
                progressed |= c > 0;
            }
            if !progressed {
                break;
            }
        }
        let nets: Vec<NetTune> = units
            .iter()
            .enumerate()
            .map(|(k, &u)| NetTune {
                net: board.net(u.nets()[0]).name.clone(),
                pair: matches!(u, Unit::Pair(..)),
                before_ps: before[k],
                after_ps: delay_of(board, u),
                meanders: cycles[k],
            })
            .collect();
        let spread =
            |v: &[f64]| v.iter().copied().fold(f64::MIN, f64::max) - v.iter().copied().fold(f64::MAX, f64::min);
        let after: Vec<f64> = nets.iter().map(|n| n.after_ps).collect();
        if let Some(real) = saved {
            *board.stackup_mut() = real;
        }
        report.groups.push(GroupTune {
            name: g.name.clone(),
            target_ps: target,
            tolerance_ps: g.tolerance_ps,
            spread_before_ps: spread(&before),
            spread_after_ps: spread(&after),
            within: after.iter().all(|a| (target - a).abs() <= g.tolerance_ps),
            nets,
        });
    }
    report
}

/// The Dk whose velocity a length-matched group is measured at: the fastest routable
/// layer's (the rate its mm tolerance was converted to ps with).
pub(crate) fn length_dk(st: &router_core::Stackup) -> f64 {
    st.routable().iter().map(|l| st.layer(l).effective_dk()).fold(f64::INFINITY, f64::min)
}

/// One net (or pair) brought up to its length window's minimum.
#[derive(Clone, Debug, PartialEq)]
pub struct WindowTune {
    /// The window (rule name).
    pub window: String,
    /// Net (the P net for a pair).
    pub net: String,
    /// Lengthened as a differential pair.
    pub pair: bool,
    /// Routed length before, via barrels included (mm; the shorter leg of a pair).
    pub before_mm: f64,
    /// Routed length after (mm).
    pub after_mm: f64,
    /// Meander cycles inserted.
    pub meanders: usize,
}

/// Lengthens every net shorter than its length window's minimum
/// ([`router_core::board::LengthWindow`]) up to it, pairs as pairs. A window is a length,
/// the tuner works in delay: the need is converted on the slowest layer the net runs on,
/// so the length added is at least what is missing (and at most the layers' velocity
/// ratio more). Nets over their maximum are left alone (see [`crate::length_windows`]
/// for the result): only re-routing can shorten them.
pub fn tune_length_windows(board: &mut Board, opts: &TuneOptions) -> Vec<WindowTune> {
    let mut out = Vec::new();
    let windows = board.length_windows.clone();
    let slowest = |board: &Board, nets: &[NetId]| {
        let st = board.stackup();
        board
            .tracks()
            .filter(|(_, t)| nets.contains(&t.net) && t.fixed == FixedState::Unfixed)
            .map(|(_, t)| st.layer(t.layer).ps_per_mm())
            .fold(0.0, f64::max)
    };
    let fastest = {
        let st = board.stackup();
        st.routable().iter().map(|l| st.layer(l).ps_per_mm()).fold(f64::INFINITY, f64::min)
    };
    let cx = Ctx {
        snap: opts.snap.max(1),
        max_amp: opts.max_amplitude,
        gap_mult: 3.0,
        shove: opts.shove,
        fine: false,
        _board: std::marker::PhantomData,
    };
    for w in &windows {
        let Some(min) = w.min else { continue };
        let min_mm = min as f64 / MM as f64;
        // Aim a little inside the window, never past its middle.
        let margin = w.max.map_or(0.25, |max| ((max - min) as f64 / MM as f64 / 8.0).clamp(0.0, 0.25));
        let mut units: Vec<Unit> = Vec::new();
        for &net in &w.nets {
            let unit = match board.diff_pair_of(net).map(|id| board.diff_pair(id)) {
                Some(d) => Unit::Pair(d.p, d.n),
                None => Unit::Single(net),
            };
            if !units.contains(&unit) {
                units.push(unit);
            }
        }
        let length_of = |board: &Board, u: Unit| -> f64 {
            let d = net_delays(board, &u.nets());
            u.nets().iter().map(|n| d[n].routed_mm()).fold(f64::MAX, f64::min)
        };
        // Largest need first, as for match groups.
        let mut order: Vec<(usize, f64)> =
            units.iter().enumerate().map(|(k, &u)| (k, min_mm - length_of(board, u))).filter(|x| x.1 > 0.0).collect();
        order.sort_by(|a, b| b.1.total_cmp(&a.1).then(a.0.cmp(&b.0)));
        let max_mm = w.max.map(|m| m as f64 / MM as f64);
        for (k, _) in order {
            let u = units[k];
            let before_mm = length_of(board, u);
            let mut meanders = 0;
            // The tuner does not add a bump that would overshoot what it is asked for by
            // more than it leaves short (right for a match target). A window has room
            // above its minimum, so when a net is left short the ask is raised, on a
            // clone, and kept if the net then lands inside the window.
            for ask in [1.0, 1.0, 2.0, 4.0, 8.0] {
                let need_mm = min_mm + margin - length_of(board, u);
                let ps_mm = slowest(board, &u.nets());
                if need_mm <= margin / 2.0 || ps_mm <= 0.0 {
                    break;
                }
                let need_mm = need_mm.max(margin) * ask;
                let mut trial = board.clone();
                // Making room must not push another window net past its maximum: a shove
                // that adds less delay than its headroom on the fastest layer is safe.
                let guard: Vec<(NetId, f64)> = windows
                    .iter()
                    .filter_map(|o| o.max.map(|max| (o, max as f64 / MM as f64)))
                    .flat_map(|(o, max_mm)| o.nets.iter().map(move |&n| (n, max_mm)))
                    .filter(|(n, _)| !u.nets().contains(n))
                    .map(|(n, max_mm)| {
                        let d = crate::delay::net_delay(&trial, n);
                        (n, d.total_ps() + (max_mm - d.routed_mm()).max(0.0) * fastest)
                    })
                    .collect();
                let c = match u {
                    Unit::Single(n) => tune_single(&mut trial, &cx, n, need_mm * ps_mm, &guard, None).1,
                    Unit::Pair(p, n) => {
                        let class = trial
                            .diff_pair_of(p)
                            .and_then(|id| trial.diff_pair(id).class)
                            .unwrap_or(trial.net(p).class);
                        let tol = trial.rules.class(class).intra_pair_skew_tolerance_ps.unwrap_or(1.0);
                        tune_pair(&mut trial, &cx, p, n, need_mm * ps_mm, tol, false).1
                    }
                };
                let longest = {
                    let d = net_delays(&trial, &u.nets());
                    u.nets().iter().map(|n| d[n].routed_mm()).fold(f64::MIN, f64::max)
                };
                if c > 0 && max_mm.is_none_or(|m| longest <= m) {
                    meanders += c;
                    *board = trial;
                }
            }
            out.push(WindowTune {
                window: w.name.clone(),
                net: board.net(u.nets()[0]).name.clone(),
                pair: matches!(u, Unit::Pair(..)),
                before_mm,
                after_mm: length_of(board, u),
                meanders,
            });
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn exact_offsets_stay_octilinear_and_never_closer() {
        let a = Point::new(0, 0);
        let b = Point::new(10_000_000, 0);
        let c = accordion(a, b, Point::new(1, 0), Point::new(0, 1), 1_000_000, 2, 1_500_000, 900_000, 150_000);
        for side in [1, -1] {
            let leg = offset_exact(&c, side, 150_000.0, 100).expect("45° turns only");
            assert_eq!(leg[0], Point::new(0, 150_000 * side));
            assert_eq!(*leg.last().unwrap(), Point::new(10_000_000, 150_000 * side));
            for w in leg.windows(2) {
                assert!(dir_of(w[1] - w[0]).is_some(), "{w:?}");
                assert!(w.iter().all(|p| p.x % 100 == 0 && p.y % 100 == 0));
            }
            // Every leg segment is at least 150 µm from the centre-line segment it follows.
            let cs: Vec<_> = c.windows(2).filter(|w| w[0] != w[1]).collect();
            let ls: Vec<_> = leg.windows(2).collect();
            assert_eq!(cs.len(), ls.len());
            for (cw, lw) in cs.iter().zip(&ls) {
                let cseg = router_core::Segment::new(cw[0], cw[1]);
                let lseg = router_core::Segment::new(lw[0], lw[1]);
                assert!(cseg.dist_to_segment(&lseg) >= 150_000.0 - 1e-6, "{cw:?} {lw:?}");
            }
        }
    }

    #[test]
    fn lengthen_on_meanders_only_its_layer() {
        use router_core::rules::{LayerRule, NetClass, Rules};
        use router_core::{Polygon, Rect, Stackup};
        let rules = Rules::new(NetClass::new("default", LayerRule::new(100_000, 100_000)));
        let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(40 * MM, 40 * MM)));
        let mut b = Board::new("t", Stackup::kicad_signal(2), rules, outline);
        let net = b.add_net("A", None).unwrap();
        for l in [LayerId(0), LayerId(1)] {
            let y = 10 * MM + l.0 as i64 * 20 * MM;
            b.add_track(net, l, Point::new(5 * MM, y), Point::new(35 * MM, y), 100_000, FixedState::Unfixed).unwrap();
        }
        let len = |b: &Board, l: LayerId| -> f64 {
            b.tracks().filter(|(_, t)| t.layer == l).map(|(_, t)| (t.seg.b - t.seg.a).length()).sum()
        };
        let before = len(&b, LayerId(0));
        let (added, cycles) = lengthen_on(&mut b, net, LayerId(1), 5.0, 1000);
        assert!(added >= 5.0 - 0.5 && cycles > 0, "{added} ps in {cycles}");
        assert_eq!(len(&b, LayerId(0)), before, "the other layer is untouched");
        assert!(len(&b, LayerId(1)) > 30.0 * MM as f64);
    }

    #[test]
    fn accordion_geometry() {
        let a = Point::new(0, 0);
        let b = Point::new(10_000, 0);
        let pts = accordion(a, b, Point::new(1, 0), Point::new(0, 1), 1_000, 2, 1_500, 800, 200);
        // Every segment is octilinear and the chamfers are 45°.
        for w in pts.windows(2) {
            assert!(dir_of(w[1] - w[0]).is_some(), "{w:?}");
        }
        assert_eq!(*pts.last().unwrap(), b);
        // Gain per cycle: 2h minus 4 chamfers saving c(2 − √2) each.
        let gain = poly_len(&pts) - 10_000.0;
        let expect = 2.0 * (2.0 * 1_500.0 - 4.0 * 200.0 * (2.0 - std::f64::consts::SQRT_2));
        assert!((gain - expect).abs() < 1e-6, "{gain} vs {expect}");
        // Parallel legs (the vertical runs) are `s` apart.
        let xs: Vec<i64> = pts.windows(2).filter(|w| w[0].x == w[1].x).map(|w| w[0].x).collect();
        assert_eq!(xs, [1_000, 1_800, 2_600, 3_400]);
    }

    /// A coupled bump costs coupled length at its turns: a pair within its uncoupled limit
    /// is not tuned past it; without a limit the same pair is tuned.
    #[test]
    fn pair_bumps_keep_a_pair_within_its_uncoupled_limit() {
        use router_core::board::MatchGroup;
        use router_core::rules::{LayerRule, NetClass, Rules};
        use router_core::{Polygon, Rect, Stackup};
        let run = |per_end: Option<Coord>| {
            let mut class = NetClass::new("default", LayerRule::diff(100_000, 200_000, 100_000));
            class.max_uncoupled_length = per_end;
            let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(40 * MM, 40 * MM)));
            let mut b = Board::new("t", Stackup::kicad_signal(2), Rules::new(class), outline);
            let (a, p, n) =
                (b.add_net("A", None).unwrap(), b.add_net("D_P", None).unwrap(), b.add_net("D_N", None).unwrap());
            b.add_diff_pair("D", p, n, None).unwrap();
            let mut track = |net, y, x1| {
                b.add_track(net, LayerId(0), Point::new(5 * MM, y), Point::new(x1, y), 100_000, FixedState::Unfixed)
                    .unwrap();
            };
            track(a, 4 * MM, 37 * MM);
            track(p, 20 * MM, 33 * MM);
            track(n, 20 * MM + 300_000, 33 * MM);
            b.match_groups.push(MatchGroup {
                name: "g".into(),
                reference: None,
                nets: vec![a, p, n],
                tolerance_ps: 1.0,
                meander_gap_multiplier: 3.0,
                by_length: false,
            });
            let r = tune_match_groups(&mut b, &TuneOptions { snap: 1000, ..TuneOptions::default() });
            let pair = r.groups[0].nets.iter().find(|t| t.pair).expect("pair").clone();
            (pair.meanders, router_core::drc::uncoupled_length(&b, p, n).0)
        };
        let (free, unc_free) = run(None);
        assert!(free > 0 && unc_free > 600_000.0, "{free} cycles, {unc_free} nm uncoupled");
        let (held, unc) = run(Some(300_000));
        assert!(held == 0 && unc <= 600_000.0, "{held} cycles, {unc} nm uncoupled");
    }

    /// Where a bump's four turns would take a pair past its uncoupled limit, one trapezoid
    /// (two) that lands within tolerance is laid instead.
    #[test]
    fn a_pair_short_of_coupled_length_gets_a_hump() {
        use router_core::rules::{LayerRule, NetClass, Rules};
        use router_core::{Polygon, Rect, Stackup};
        let run = |per_end: Option<Coord>, spend: bool| {
            let mut class = NetClass::new("default", LayerRule::diff(100_000, 200_000, 100_000));
            class.max_uncoupled_length = per_end;
            let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(40 * MM, 40 * MM)));
            let mut b = Board::new("t", Stackup::kicad_signal(2), Rules::new(class), outline);
            let (p, n) = (b.add_net("D_P", None).unwrap(), b.add_net("D_N", None).unwrap());
            b.add_diff_pair("D", p, n, None).unwrap();
            for (net, y) in [(p, 20 * MM), (n, 20 * MM + 300_000)] {
                let (from, to) = (Point::new(5 * MM, y), Point::new(33 * MM, y));
                b.add_track(net, LayerId(0), from, to, 100_000, FixedState::Unfixed).unwrap();
            }
            let cx = Ctx {
                snap: 1000,
                max_amp: TuneOptions::default().max_amplitude,
                gap_mult: 3.0,
                shove: true,
                fine: false,
                _board: std::marker::PhantomData,
            };
            let added = tune_pair(&mut b, &cx, p, n, 12.0, 1.0, spend).0;
            (added, router_core::drc::uncoupled_length(&b, p, n).0, b)
        };
        let (free, bump, _) = run(None, false);
        assert!((free - 12.0).abs() <= 1.0 && bump > 0.0, "{free} ps, {bump} nm");
        // Half a bump's coupled length and a little more to spend: the hump.
        let limit = Some((0.35 * bump) as Coord);
        let (held, unc, b) = run(limit, false);
        assert!((held - 12.0).abs() <= 1.0 && unc < 0.7 * bump, "{held} ps, {unc} of {bump} nm");
        assert!(router_core::drc::check(&b).is_clean());
        // Free to spend, the bump again.
        assert_eq!(run(limit, true).1, bump);
    }
}
