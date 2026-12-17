//! Octilinear push-and-shove on committed copper.
//!
//! [`shove`] moves one `Unfixed` track segment perpendicular to itself by at least a given
//! distance, keeping everything octilinear:
//!
//! * the shift is an exact integer vector (axis tracks move along their normal; diagonal
//!   tracks move horizontally by `⌈d·√2⌉`, which moves the line `d` perpendicular);
//! * at an end shared with exactly one other segment of the net that is not parallel, the
//!   neighbour *slides*: the new corner is the exact intersection of the shifted line with
//!   the neighbour's line, so the neighbour keeps its direction (45°/90° corners stay
//!   45°/90°), provided the new corner lies on the output grid;
//! * at an end that cannot move (via, pad, junction, collinear continuation) a 45° *jog* is
//!   inserted;
//! * copper in the swept area is pushed ahead first (parallel unfixed tracks are shoved past
//!   the new position plus clearance, recursively), so a segment never jumps over anything;
//!   anything else the moved copper violates is shoved the same way (depth-limited). Pads,
//!   vias, keepouts and locked copper are never moved: meeting one fails the shove.
//!
//! Callers run a shove on a clone of the board and keep it only if it succeeds
//! ([`try_shove`]), so a failed attempt leaves no trace.

use router_core::board::ProbeKind;
use router_core::ids::{ItemRef, TrackId};
use router_core::units::Coord;
use router_core::{Board, FixedState, Point, Shape};

use crate::grid::{DIRS, dir_of};

fn step(v: Point) -> Option<Point> {
    let (dx, dy) = DIRS[dir_of(v)?];
    Some(Point::new(dx, dy))
}

/// Shift vector moving a track with direction step `u` at least `need` nm towards `side`
/// (an integer step perpendicular to `u`), on the `snap` grid.
fn shift_vector(u: Point, side: Point, need: Coord, snap: Coord) -> Point {
    let up = |v: Coord| (v + snap - 1) / snap * snap;
    if u.x != 0 && u.y != 0 {
        let dx = up((need as f64 * std::f64::consts::SQRT_2).ceil() as Coord);
        Point::new(side.x.signum() * dx, 0)
    } else {
        side * up(need)
    }
}

/// Exact intersection of `p + u·λ` and `f + d·μ`; returns (point, λ, μ) when integral.
fn intersect(p: Point, u: Point, f: Point, d: Point) -> Option<(Point, i64, i64)> {
    let det = -u.x * d.y + u.y * d.x;
    if det == 0 {
        return None;
    }
    let r = f - p;
    let ln = r.x * (-d.y) - r.y * (-d.x);
    let mn = u.x * r.y - u.y * r.x;
    if ln % det != 0 || mn % det != 0 {
        return None;
    }
    let (l, m) = (ln / det, mn / det);
    Some((p + u * l, l, m))
}

/// The single other unfixed segment of the same net and layer ending at `p`, if `p` is a
/// plain corner (no via or pad there, exactly two segments meet).
fn corner_neighbour(board: &Board, tid: TrackId, p: Point) -> Option<(TrackId, Point)> {
    let t = board.track(tid);
    let mut found = None;
    let mut count = 0;
    for (id, o) in board.tracks() {
        if id == tid || o.net != t.net || o.layer != t.layer {
            continue;
        }
        if o.seg.a == p || o.seg.b == p {
            count += 1;
            found = Some((id, if o.seg.a == p { o.seg.b } else { o.seg.a }));
        }
    }
    let blocked = board.vias().any(|(_, v)| v.net == t.net && v.position == p)
        || board.net(t.net).pads.iter().any(|&pd| board.pad(pd).shape_on(t.layer).is_some_and(|s| s.contains_point(p)));
    match (count, found) {
        (1, Some((id, far))) if !blocked && board.track(id).fixed == FixedState::Unfixed => Some((id, far)),
        _ => None,
    }
}

/// Shoves track `tid` towards `side` by at least `need` nm. On failure the board may be
/// partly modified: use [`try_shove`] for a transactional attempt. Tracks of differential
/// pairs are never shoved: moving one leg alone would break the coupling and the skew.
pub(crate) fn shove(board: &mut Board, tid: TrackId, side: Point, need: Coord, depth: usize, snap: Coord) -> bool {
    let Some(t) = board.get_track(tid).cloned() else { return false };
    if t.fixed != FixedState::Unfixed || need <= 0 || board.diff_pair_of(t.net).is_some() {
        return false;
    }
    let Some(u) = step(t.seg.b - t.seg.a) else { return false };
    if u.x * side.x + u.y * side.y != 0 {
        return false;
    }
    let v = shift_vector(u, side, need, snap);
    let jog_len = if u.x != 0 && u.y != 0 { 0 } else { v.x.abs().max(v.y.abs()) };
    let (a, b) = (t.seg.a, t.seg.b);
    // New end points of the shifted segment, plus neighbour rewrites and jogs.
    let mut remove = vec![tid];
    let mut add: Vec<(Point, Point, Coord)> = Vec::new();
    let mut ends = [a + v, b + v];
    for (k, p) in [a, b].into_iter().enumerate() {
        let dir_in = if k == 0 { u } else { -u };
        let slid = corner_neighbour(board, tid, p).and_then(|(nid, far)| {
            let d = step(p - far)?;
            let (q, _, mu) = intersect(p + v, u, far, d)?;
            // Two perpendicular diagonals can meet half a step off the output grid.
            (mu > 0 && q.x % snap == 0 && q.y % snap == 0).then_some((nid, far, q))
        });
        match slid {
            Some((nid, far, q)) => {
                let w = board.track(nid).width;
                remove.push(nid);
                add.push((far, q, w));
                ends[k] = q;
            }
            None => {
                // 45° jog from the fixed end.
                let j = p + v + dir_in * jog_len;
                add.push((p, j, t.width));
                ends[k] = j;
            }
        }
    }
    // The shifted segment must keep its direction and a positive length.
    if step(ends[1] - ends[0]) != Some(u) {
        return false;
    }
    add.push((ends[0], ends[1], t.width));
    // Push ahead: copper in the area the segment sweeps through must be moved past the new
    // position first, otherwise the segment would jump over it. Parallel unfixed tracks are
    // pushed (their own corners slide, which also clears their perpendicular neighbours);
    // anything still in the way afterwards fails the shove.
    if let Some(quad) = router_core::Polygon::try_new(vec![a, b, ends[1], ends[0]]) {
        let reach = board.rules.max_clearance() + t.width;
        let len = (side.x as f64).hypot(side.y as f64);
        let coord = |p: Point| (p.x as f64 * side.x as f64 + p.y as f64 * side.y as f64) / len;
        for _round in 0..16 {
            let mut parallel: Option<(TrackId, Coord)> = None;
            let mut blocked = false;
            let ahead: Vec<ItemRef> = board.query_rect(t.layer, quad.bbox().inflate(reach)).collect();
            for it in ahead {
                if matches!(it, ItemRef::Track(x) if remove.contains(&x)) || board.item_net(it) == Some(t.net) {
                    continue;
                }
                // Copper behind the old position is left behind, not jumped over.
                let behind = match it {
                    ItemRef::Track(oid) => {
                        let o = board.track(oid);
                        coord(o.seg.a).max(coord(o.seg.b)) < coord(a)
                    }
                    _ => coord(board.item_anchor(it)) < coord(a),
                };
                if behind {
                    continue;
                }
                let Some(other) = board.item_shape(it, t.layer) else { continue };
                let req = board.effective_clearance(
                    t.layer,
                    Some(t.net),
                    board.item_net(it),
                    ends[0].midpoint(ends[1]),
                    board.item_anchor(it),
                );
                let margin = Shape { core: router_core::geom::Core::Polygon(quad.clone()), inflate: req + t.width / 2 };
                if !margin.intersects(&other) {
                    continue;
                }
                match it {
                    ItemRef::Track(oid) => {
                        let o = board.track(oid);
                        let is_parallel = step(o.seg.b - o.seg.a).map(|d| d.x * side.x + d.y * side.y) == Some(0);
                        if o.fixed == FixedState::Unfixed && is_parallel {
                            let need_o = coord(ends[0]) - coord(o.seg.a) + (t.width / 2 + req + o.width / 2) as f64;
                            if need_o > 0.0 && parallel.is_none() {
                                parallel = Some((oid, need_o.ceil() as Coord + snap));
                            }
                        } else {
                            blocked = true;
                        }
                    }
                    _ => return false,
                }
            }
            match parallel {
                Some((oid, need_o)) => {
                    if depth == 0 || !shove(board, oid, side, need_o, depth - 1, snap) {
                        return false;
                    }
                }
                None if blocked => return false,
                None => break,
            }
        }
    }
    // Below the class's narrow width (its width, unless it declares a minimum) a track is
    // only legal with both ends inside a neck-down courtyard.
    let full = board.rules.class(board.net(t.net).class).narrow_width(board.stackup(), t.layer, &board.rules.limits);
    if add.iter().any(|&(p, q, w)| w < full && board.neck_width_for(t.net, t.layer, p, q).is_none_or(|n| w < n)) {
        return false;
    }
    for &id in &remove {
        board.remove_track(id);
    }
    let mut new_ids = Vec::new();
    for (p, q, w) in add {
        if p == q {
            continue;
        }
        match board.add_track(t.net, t.layer, p, q, w, FixedState::Unfixed) {
            Ok(id) => new_ids.push(id),
            Err(_) => return false,
        }
    }
    // Resolve what the moved copper now hits.
    for id in new_ids {
        let Some(nt) = board.get_track(id).cloned() else { continue };
        let shape = nt.shape();
        let edge = board.edge_clearance(nt.layer) + nt.width / 2;
        if !crate::grid::edge_ok(board, nt.seg.a, edge) || !crate::grid::edge_ok(board, nt.seg.b, edge) {
            return false;
        }
        for _ in 0..4 {
            let hits = board.clearance_conflicts(&shape, nt.layer, Some(nt.net), ProbeKind::Track);
            if hits.is_empty() {
                break;
            }
            if depth == 0 {
                return false;
            }
            for it in hits {
                let ItemRef::Track(other) = it else { return false };
                let Some(o) = board.get_track(other).cloned() else { continue };
                if o.fixed != FixedState::Unfixed {
                    return false;
                }
                let req = board.effective_clearance(
                    nt.layer,
                    Some(nt.net),
                    Some(o.net),
                    shape_mid(&nt.seg),
                    shape_mid(&o.seg),
                );
                let gap = shape.gap(&o.shape());
                let need = (req as f64 - gap).ceil() as Coord + snap;
                if !shove(board, other, side, need, depth - 1, snap) {
                    return false;
                }
            }
        }
        if board.has_conflict(&shape, nt.layer, Some(nt.net), ProbeKind::Track) {
            return false;
        }
    }
    true
}

fn shape_mid(s: &router_core::Segment) -> Point {
    s.a.midpoint(s.b)
}

/// Transactional [`shove`]: applied only if it succeeds.
pub(crate) fn try_shove(board: &mut Board, tid: TrackId, side: Point, need: Coord, depth: usize, snap: Coord) -> bool {
    let mut scratch = board.clone();
    if shove(&mut scratch, tid, side, need, depth, snap) {
        *board = scratch;
        true
    } else {
        false
    }
}

/// Makes room for a new polyline (`pts`, net `net`, width `w` on `layer`, ignoring tracks in
/// `skip`) by shoving the unfixed tracks it would violate towards `side`. Transactional:
/// returns `true` (board updated) only if the polyline ends up clear and `accept` approves
/// the shoved board.
/// Crossings of `net`'s own tracks on one layer away from a shared end (what DRC calls a
/// `SelfCrossing`).
fn self_crossings(board: &Board, net: router_core::ids::NetId) -> usize {
    let tracks: Vec<_> = board.tracks().filter(|(_, t)| t.net == net).map(|(_, t)| (t.layer, t.seg)).collect();
    let mut n = 0;
    for i in 0..tracks.len() {
        for j in i + 1..tracks.len() {
            let ((la, a), (lb, b)) = (tracks[i], tracks[j]);
            if la != lb || !a.intersects(&b) {
                continue;
            }
            let shared = a.a == b.a || a.a == b.b || a.b == b.a || a.b == b.b;
            let touch = |s: &router_core::Segment, p: Point| s.dist_to_point(p) == 0.0;
            // A join (an end on the other) is not a crossing.
            if shared || touch(&a, b.a) || touch(&a, b.b) || touch(&b, a.a) || touch(&b, a.b) {
                continue;
            }
            n += 1;
        }
    }
    n
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn make_room(
    board: &mut Board,
    net: router_core::ids::NetId,
    layer: router_core::LayerId,
    w: Coord,
    pts: &[Point],
    skip: &[TrackId],
    side: Point,
    depth: usize,
    snap: Coord,
    accept: &dyn Fn(&Board) -> bool,
) -> bool {
    let mut scratch = board.clone();
    let mut shoved: Vec<router_core::ids::NetId> = Vec::new();
    for _ in 0..3 {
        let mut clean = true;
        for s in pts.windows(2).filter(|s| s[0] != s[1]) {
            let shape = Shape::track(s[0], s[1], w);
            let hits: Vec<ItemRef> = scratch
                .clearance_conflicts(&shape, layer, Some(net), ProbeKind::Track)
                .into_iter()
                .filter(|it| !matches!(it, ItemRef::Track(t) if skip.contains(t)))
                .collect();
            for it in hits {
                clean = false;
                let ItemRef::Track(other) = it else { return false };
                let Some(o) = scratch.get_track(other).cloned() else { continue };
                if o.fixed != FixedState::Unfixed {
                    return false;
                }
                let req =
                    scratch.effective_clearance(layer, Some(net), Some(o.net), s[0].midpoint(s[1]), shape_mid(&o.seg));
                let need = (req as f64 - shape.gap(&o.shape())).ceil() as Coord + snap;
                // Shove perpendicular to the blocking track, towards `side`.
                let Some(ou) = step(o.seg.b - o.seg.a) else { return false };
                let perp = Point::new(-ou.y, ou.x);
                let dir = if perp.x * side.x + perp.y * side.y > 0 {
                    perp
                } else if perp.x * side.x + perp.y * side.y < 0 {
                    -perp
                } else {
                    return false;
                };
                if !shove(&mut scratch, other, dir, need, depth, snap) {
                    return false;
                }
                if !shoved.contains(&o.net) {
                    shoved.push(o.net);
                }
            }
        }
        if clean {
            // A shoved net must not end up crossing its own copper (a meander or a branch
            // of it the pushed track now runs over) or with a new acute junction.
            if shoved.iter().any(|&n| self_crossings(&scratch, n) > self_crossings(board, n)) {
                return false;
            }
            // Nor gain an acute junction (acid trap).
            let acute = |b: &Board| {
                router_core::drc::acute_angles(b)
                    .iter()
                    .filter(|v| b.item_net(v.a).is_some_and(|n| shoved.contains(&n)))
                    .count()
            };
            if acute(&scratch) > acute(board) {
                return false;
            }
            if !accept(&scratch) {
                return false;
            }
            *board = scratch;
            return true;
        }
    }
    false
}

/// Resolves clearance violations between unfixed tracks of different nets by shoving one of
/// them aside (the shorter one first). Returns (successful shoves, violations it could not
/// resolve); one shove often clears several violations.
pub(crate) fn shove_repair(board: &mut Board, snap: Coord) -> (usize, usize) {
    use router_core::drc::ViolationKind;
    let report = router_core::drc::check(board);
    let (mut fixed, mut left) = (0, 0);
    // Only violations involving the router's own copper count: the design's pre-existing
    // ones (e.g. card-edge fingers on the edge) are not ours to fix.
    let ours = |board: &Board, it: ItemRef| {
        matches!(it, ItemRef::Track(_) | ItemRef::Via(_)) && board.item_fixed(it) == FixedState::Unfixed
    };
    let todo: Vec<_> =
        report.violations.iter().filter(|v| ours(board, v.a) || v.b.is_some_and(|b| ours(board, b))).collect();
    for v in todo {
        let pair = (v.a, v.b);
        let (ViolationKind::Clearance | ViolationKind::Short, ItemRef::Track(a), Some(ItemRef::Track(b))) =
            (v.kind, pair.0, pair.1)
        else {
            left += 1;
            continue;
        };
        let (Some(ta), Some(tb)) = (board.get_track(a).cloned(), board.get_track(b).cloned()) else {
            // Rewritten by an earlier shove: judged by the final DRC.
            continue;
        };
        let req =
            board.effective_clearance(ta.layer, Some(ta.net), Some(tb.net), shape_mid(&ta.seg), shape_mid(&tb.seg));
        if ta.shape().clearance_ok(&tb.shape(), req) {
            continue; // resolved by an earlier shove
        }
        let mut done = false;
        let mut order = [(b, tb.clone(), ta.clone()), (a, ta, tb)];
        order.sort_by_key(|(_, t, _)| (t.seg.b - t.seg.a).norm2());
        for (id, moving, other) in order {
            let Some(mu) = step(moving.seg.b - moving.seg.a) else { continue };
            let perp = Point::new(-mu.y, mu.x);
            // Away from the other track.
            let rel = shape_mid(&moving.seg) - shape_mid(&other.seg);
            let side = if perp.x * rel.x + perp.y * rel.y >= 0 { perp } else { -perp };
            let req = board.effective_clearance(
                moving.layer,
                Some(moving.net),
                Some(other.net),
                shape_mid(&moving.seg),
                shape_mid(&other.seg),
            );
            let need = (req as f64 - moving.shape().gap(&other.shape())).ceil() as Coord + snap;
            if try_shove(board, id, side, need, 4, snap) {
                done = true;
                break;
            }
        }
        if done { fixed += 1 } else { left += 1 }
    }
    (fixed, left)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn repair_shoves_the_shorter_track_clear() {
        use router_core::rules::{LayerRule, NetClass, Rules};
        use router_core::units::UM;
        use router_core::{LayerId, Polygon, Rect, Stackup};
        let mm = |x: f64, y: f64| Point::new((x * 1e6) as Coord, (y * 1e6) as Coord);
        let rules = Rules::new(NetClass::new("default", LayerRule::new(150 * UM, 150 * UM)));
        let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, mm(20.0, 20.0)));
        let mut b = Board::new("t", Stackup::kicad_signal(2), rules, outline);
        let (na, nb) = (b.add_net("A", None).unwrap(), b.add_net("B", None).unwrap());
        let mut poly = |net, pts: &[Point]| {
            for w in pts.windows(2) {
                b.add_track(net, LayerId(0), w[0], w[1], 150 * UM, FixedState::Unfixed).unwrap();
            }
        };
        // B's middle (and its corners) run 0.1 mm edge to edge above A's: three clearance
        // violations, all resolved by one shove (B's middle, the shorter, moves up).
        poly(na, &[mm(2.0, 5.0), mm(2.0, 10.0), mm(18.0, 10.0), mm(18.0, 5.0)]);
        poly(nb, &[mm(4.0, 14.0), mm(4.0, 10.25), mm(16.0, 10.25), mm(16.0, 14.0)]);
        assert_eq!(router_core::drc::check(&b).violations.len(), 3);
        assert_eq!(shove_repair(&mut b, 100), (1, 0));
        let r = router_core::drc::check(&b);
        assert!(r.is_clean(), "{:#?}", r.violations);
        let mid =
            |net| b.tracks().filter(|(_, t)| t.net == net && t.seg.a.y == t.seg.b.y).map(|(_, t)| t.seg.a.y).max();
        assert!(mid(nb).unwrap() - mid(na).unwrap() >= 300 * UM);
        assert!(b.tracks().all(|(_, t)| super::step(t.seg.b - t.seg.a).is_some()), "octilinear");
    }

    #[test]
    fn shift_and_intersection() {
        assert_eq!(shift_vector(Point::new(1, 0), Point::new(0, 1), 150, 100), Point::new(0, 200));
        // Diagonal: horizontal shift of ⌈d·√2⌉ on the grid moves the line ≥ d.
        let v = shift_vector(Point::new(1, 1), Point::new(-1, 1), 1_000, 100);
        assert_eq!(v, Point::new(-1_500, 0));
        // Shifted horizontal line y = 200 meets the vertical neighbour x = 1000.
        let (q, l, m) =
            intersect(Point::new(0, 200), Point::new(1, 0), Point::new(1_000, 5_000), Point::new(0, -1)).unwrap();
        assert_eq!((q, l, m), (Point::new(1_000, 200), 1_000, 4_800));
        // Two perpendicular diagonals meeting off-grid have no integral intersection.
        assert!(intersect(Point::new(0, 1), Point::new(1, 1), Point::new(10, 0), Point::new(-1, 1)).is_none());
        assert!(intersect(Point::new(0, 0), Point::new(1, 0), Point::new(0, 5), Point::new(1, 0)).is_none());
    }
}
