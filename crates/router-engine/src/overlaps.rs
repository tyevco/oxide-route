//! Same-net overlaps taken out of the router's copper (layout rule 19, DRC `SelfOverlap`,
//! `drc::layout::self_overlaps_of`): a second copy of a run beside the first, a branch
//! lying on another, two routes ending side by side, sub-micron track slivers.
//!
//! Each overlap is repaired with the first of a few candidate edits that the net accepts,
//! tried on a copy of the board: drop a redundant chain of `Unfixed` tracks (and what that
//! leaves dangling); join two runs that end in one pad or via inside it; join the two
//! tracks where their copper touches by a short octilinear connector (inside copper that
//! is already there), then drop the longest run the join made redundant; or collapse a
//! sliver track (under a micron) into one point. An edit is kept only if the net's
//! islands (with pours and on copper alone) do not grow, its overlaps go down, none of
//! its other layout warnings (`drc::layout::net_review_rules`, acute angles, extra bends)
//! go up, and every new piece of copper is clear of other nets. A supply net may trade:
//! `PowerBranch` and `ExtraBends` may each rise by at most the overlaps the edit removes
//! (the board checker's tee and detour are warnings on power nets, its overlap an error).
//! Only `Unfixed` copper is removed or moved, and only on nets with router copper (escape
//! copper may be split, as the tidy does; held, user-locked and system copper is never
//! touched); pair nets get only the sliver collapse.

use std::collections::BTreeMap;

use router_core::board::ProbeKind;
use router_core::drc::ViolationKind;
use router_core::drc::layout::{OverlapKind, SelfOverlap, net_chain_rules, net_review_rules, self_overlaps_of};
use router_core::ids::{ItemRef, NetId, TrackId};
use router_core::units::Coord;
use router_core::{Board, FixedState, LayerId, Point, Shape};

use crate::optimize::{copper_islands_of, islands_of, strip_loose};

/// The overlaps of `net`, every layer.
pub(crate) fn overlaps(board: &Board, net: NetId) -> Vec<(LayerId, SelfOverlap)> {
    let mut by: BTreeMap<LayerId, Vec<TrackId>> = BTreeMap::new();
    for (id, t) in board.tracks().filter(|(_, t)| t.net == net) {
        by.entry(t.layer).or_default().push(id);
    }
    by.into_iter().flat_map(|(l, ids)| self_overlaps_of(board, net, l, &ids).into_iter().map(move |o| (l, o))).collect()
}

/// `net`'s layout warnings by kind (acute angles included).
fn warnings(board: &Board, net: NetId) -> BTreeMap<ViolationKind, usize> {
    let mut out = BTreeMap::new();
    for v in net_review_rules(board, net).into_iter().chain(router_core::drc::acute_angles_of(board, Some(net))) {
        *out.entry(v.kind).or_insert(0) += 1;
    }
    out
}

/// The net as the judge sees it, measured as far as needed.
struct Judge {
    net: NetId,
    supply: bool,
    overlaps: usize,
    warnings: BTreeMap<ViolationKind, usize>,
    islands: Option<(usize, usize)>,
    extra_bends: Option<usize>,
}

/// `net`'s `ExtraBends` warnings (a route search per chain: judged last).
fn extra_bends(board: &Board, net: NetId) -> usize {
    net_chain_rules(board, net).iter().filter(|v| v.kind == ViolationKind::ExtraBends).count()
}

impl Judge {
    fn new(board: &Board, net: NetId, overlaps: usize) -> Self {
        Judge {
            net,
            supply: board.net(net).kind.is_supply(),
            overlaps,
            warnings: warnings(board, net),
            islands: None,
            extra_bends: None,
        }
    }

    /// The fewer overlaps `after` has, if it is no worse than the board judged anywhere
    /// (cheap tests first; islands only when copper went).
    fn accepts(&mut self, before: &Board, after: &Board, removed: bool) -> Option<usize> {
        let n = overlaps(after, self.net).len();
        if n >= self.overlaps {
            return None;
        }
        // A supply net may branch (or bend beyond the minimum) once more for each overlap
        // it loses: the board checker's tee and detour are warnings on power nets, its
        // overlap an error.
        let w = warnings(after, self.net);
        let slack = |k: ViolationKind| match k {
            ViolationKind::PowerBranch if self.supply => self.overlaps - n,
            _ => 0,
        };
        if !w.iter().all(|(&k, &c)| c <= self.warnings.get(&k).copied().unwrap_or(0) + slack(k)) {
            return None;
        }
        if removed {
            let net = self.net;
            let isl = *self.islands.get_or_insert_with(|| (copper_islands_of(before, net), islands_of(before, net)));
            if copper_islands_of(after, net) > isl.0 || islands_of(after, net) > isl.1 {
                return None;
            }
        }
        let net = self.net;
        let base = *self.extra_bends.get_or_insert_with(|| extra_bends(before, net));
        if extra_bends(after, net) > base + if self.supply { self.overlaps - n } else { 0 } {
            return None;
        }
        Some(self.overlaps - n)
    }
}

/// Unfixed tracks of `net` continuing `t` through bare joins (exactly two track ends of
/// the net there, nothing else of it on the point): the run between junctions, pads and
/// vias that `t` is part of.
pub(crate) fn chain_of(board: &Board, net: NetId, t: TrackId) -> Vec<TrackId> {
    let Some(tr) = board.get_track(t) else { return Vec::new() };
    if tr.fixed != FixedState::Unfixed {
        return Vec::new();
    }
    let layer = tr.layer;
    let next = |at: Point, from: TrackId| -> Option<TrackId> {
        if anchored(board, net, layer, at) {
            return None;
        }
        let touching: Vec<(TrackId, bool)> = board
            .tracks()
            .filter(|(id, o)| *id != from && o.net == net && o.layer == layer && o.seg.contains_point(at))
            .map(|(id, o)| (id, o.seg.a == at || o.seg.b == at))
            .collect();
        match touching[..] {
            [(id, true)] if board.track(id).fixed == FixedState::Unfixed => Some(id),
            _ => None,
        }
    };
    let mut chain = vec![t];
    for start in [tr.seg.a, tr.seg.b] {
        let (mut cur, mut at) = (t, start);
        while let Some(n) = next(at, cur) {
            if chain.contains(&n) {
                break;
            }
            chain.push(n);
            let nt = board.track(n);
            at = if nt.seg.a == at { nt.seg.b } else { nt.seg.a };
            cur = n;
        }
    }
    chain
}

/// A pad or via of `net` covers `p` on `layer`.
fn anchored(board: &Board, net: NetId, layer: LayerId, p: Point) -> bool {
    let dot = Shape::circle(p, 0);
    board.vias().any(|(_, v)| v.net == net && v.shapes.iter().any(|(l, s)| *l == layer && s.intersects(&dot)))
        || board.net(net).pads.iter().any(|&q| board.pad(q).shape_on(layer).is_some_and(|s| s.intersects(&dot)))
}

/// Removes `tracks` and what that leaves dangling.
fn drop_tracks(board: &mut Board, net: NetId, tracks: &[TrackId]) {
    for &t in tracks {
        board.remove_track(t);
    }
    strip_loose(board, net);
}

/// The grid point on track `t` nearest `p`, if the track runs at 0 / 45 / 90° (so the
/// point lies exactly on it); else the nearer end.
fn on_track(board: &Board, t: TrackId, p: Point, snap: Coord) -> Point {
    let s = board.track(t).seg;
    let v = s.b - s.a;
    let n = v.x.abs().max(v.y.abs());
    let octilinear = n > 0 && (v.x == 0 || v.y == 0 || v.x.abs() == v.y.abs());
    if !octilinear {
        return if p.dist2(s.a) <= p.dist2(s.b) { s.a } else { s.b };
    }
    let u = Point::new(v.x.signum(), v.y.signum());
    let along = ((p - s.a).dot(u) as f64 / u.dot(u) as f64).clamp(0.0, n as f64);
    let k = ((along / snap as f64).round() as Coord * snap).clamp(0, n);
    let q = s.a + u * k;
    if s.contains_point(q) { q } else { s.a }
}

/// Splits track `t` at `p` when `p` lies inside it (the halves keep its width and
/// state); returns the pieces now ending at `p` (or `t` itself).
fn split_at(board: &mut Board, t: TrackId, p: Point) -> Vec<TrackId> {
    let tr = board.track(t).clone();
    if p == tr.seg.a || p == tr.seg.b || !tr.seg.contains_point(p) {
        return vec![t];
    }
    if !matches!(tr.fixed, FixedState::Unfixed | FixedState::EscapeLocked) {
        return vec![t];
    }
    board.remove_track(t);
    [(tr.seg.a, p), (p, tr.seg.b)]
        .into_iter()
        .filter_map(|(a, b)| board.add_track(tr.net, tr.layer, a, b, tr.width, tr.fixed).ok())
        .collect()
}

/// Joins tracks `a` and `b` between `p` (on `a`) and `q` (on `b`) by an octilinear
/// connector of the narrower width, clear of other nets; `None` if it cannot.
fn bridge(board: &mut Board, net: NetId, a: TrackId, b: TrackId, p: Point, q: Point) -> Option<Vec<TrackId>> {
    let (ta, tb) = (board.track(a).clone(), board.track(b).clone());
    let d = q - p;
    if !(d.x == 0 || d.y == 0 || d.x.abs() == d.y.abs()) {
        return None;
    }
    let w = ta.width.min(tb.width);
    if p != q {
        let shape = Shape::track(p, q, w);
        if !board.clearance_conflicts(&shape, ta.layer, Some(net), ProbeKind::Track).is_empty() {
            return None;
        }
    }
    let mut touched = split_at(board, a, p);
    touched.extend(split_at(board, b, q));
    if p != q {
        touched.push(board.add_track(net, ta.layer, p, q, w, FixedState::Unfixed).ok()?);
    }
    Some(touched)
}

/// Candidate repairs of overlap `o` of `net` on `layer`, each a board to judge.
fn candidates(
    board: &Board,
    net: NetId,
    layer: LayerId,
    o: &SelfOverlap,
    snap: Coord,
    pair: bool,
) -> Vec<(Board, bool)> {
    let mut out = Vec::new();
    let unfixed = |t: TrackId| board.get_track(t).is_some_and(|t| t.fixed == FixedState::Unfixed);
    if o.kind == OverlapKind::ZeroLength {
        out.extend(collapse(board, net, o.a).into_iter().map(|b| (b, true)));
        return out;
    }
    if pair {
        return out;
    }
    // A redundant run: drop it whole.
    for t in [o.a, o.b] {
        let chain = chain_of(board, net, t);
        if !chain.is_empty() {
            let mut s = board.clone();
            drop_tracks(&mut s, net, &chain);
            out.push((s, true));
        }
    }
    if o.kind != OverlapKind::Merge {
        return out;
    }
    if !(unfixed(o.a) || unfixed(o.b)) {
        return out;
    }
    // Two runs ending in one pad or via: join their ends inside it.
    out.extend(pad_joins(board, net, layer, o.a, o.b).into_iter().map(|b| (b, false)));
    // Join the two where they touch (from each end of either onto the other), then drop
    // what the join made redundant.
    let (sa, sb) = (board.track(o.a).seg, board.track(o.b).seg);
    let mut joins: Vec<(Point, Point)> = Vec::new();
    for e in [sa.a, sa.b] {
        joins.push((e, on_track(board, o.b, e, snap)));
    }
    for e in [sb.a, sb.b] {
        joins.push((on_track(board, o.a, e, snap), e));
    }
    let touch = (board.track(o.a).width + board.track(o.b).width) / 2;
    joins.retain(|&(p, q)| p.dist(q) < touch as f64);
    joins.sort_by(|x, y| x.0.dist(x.1).total_cmp(&y.0.dist(y.1)));
    joins.dedup();
    for (p, q) in joins {
        let mut s = board.clone();
        let Some(_) = bridge(&mut s, net, o.a, o.b, p, q) else { continue };
        // Runs leaving the join's ends, each a candidate to drop.
        let mut runs: Vec<Vec<TrackId>> = Vec::new();
        for at in [p, q] {
            for (id, _) in s.tracks().filter(|(_, t)| {
                t.net == net && t.layer == layer && (t.seg.a == at || t.seg.b == at) && t.seg.a != t.seg.b
            }) {
                let c = chain_of(&s, net, id);
                if !c.is_empty() && !runs.iter().any(|r| r.contains(&id)) {
                    runs.push(c);
                }
            }
        }
        // The longest redundant run goes first (the most doubled copper).
        let len = |r: &Vec<TrackId>| r.iter().map(|&t| s.track(t).seg.length()).sum::<f64>();
        runs.sort_by(|x, y| len(y).total_cmp(&len(x)));
        for r in &runs {
            let mut d = s.clone();
            drop_tracks(&mut d, net, r);
            out.push((d, true));
        }
        out.push((s, false));
    }
    out
}

/// The free ends of the run [`chain_of`] finds through `t` (`t`'s own ends when it is
/// locked).
fn run_ends(board: &Board, net: NetId, t: TrackId) -> Vec<Point> {
    let mut run = chain_of(board, net, t);
    if run.is_empty() {
        run.push(t);
    }
    let mut ends: Vec<Point> = Vec::new();
    for &r in &run {
        let s = board.track(r).seg;
        for p in [s.a, s.b] {
            if let Some(i) = ends.iter().position(|&e| e == p) {
                ends.swap_remove(i);
            } else {
                ends.push(p);
            }
        }
    }
    ends
}

/// The pads and vias of `net` covering `p` on `layer`, with their copper there.
fn anchors_at(board: &Board, net: NetId, layer: LayerId, p: Point) -> Vec<(ItemRef, Shape)> {
    let dot = Shape::circle(p, 0);
    let vias = board.vias().filter(|(_, v)| v.net == net).flat_map(|(id, v)| {
        v.shapes.iter().filter(|(l, _)| *l == layer).map(move |(_, s)| (ItemRef::Via(id), s.clone()))
    });
    let pads =
        board.net(net).pads.iter().filter_map(|&q| board.pad(q).shape_on(layer).map(|s| (ItemRef::Pad(q), s.clone())));
    vias.chain(pads).filter(|(_, s)| s.intersects(&dot)).collect()
}

/// Joins of the runs through `a` and `b` where both end in one pad or via of the net: an
/// octilinear connector (straight, or an axis and a 45° piece) between the two ends, its
/// bend inside the pad, of the narrower width and clear of other nets.
fn pad_joins(board: &Board, net: NetId, layer: LayerId, a: TrackId, b: TrackId) -> Vec<Board> {
    let w = board.track(a).width.min(board.track(b).width);
    let mut out = Vec::new();
    for ea in run_ends(board, net, a) {
        let anchors = anchors_at(board, net, layer, ea);
        for eb in run_ends(board, net, b) {
            if ea == eb {
                continue;
            }
            let Some((_, shape)) = anchors.iter().find(|(_, s)| s.intersects(&Shape::circle(eb, 0))) else {
                continue;
            };
            let d = eb - ea;
            let (ax, ay) = (d.x.abs(), d.y.abs());
            let paths: Vec<Vec<Point>> = if d.x == 0 || d.y == 0 || ax == ay {
                vec![vec![ea, eb]]
            } else {
                let m = ax.min(ay);
                let diag = Point::new(d.x.signum() * m, d.y.signum() * m);
                vec![vec![ea, ea + diag, eb], vec![ea, eb - diag, eb]]
            };
            for path in paths {
                if !path.iter().all(|&p| shape.contains_point(p)) {
                    continue;
                }
                let clear = path.windows(2).all(|s| {
                    board
                        .clearance_conflicts(&Shape::track(s[0], s[1], w), layer, Some(net), ProbeKind::Track)
                        .is_empty()
                });
                if !clear {
                    continue;
                }
                let mut s = board.clone();
                for seg in path.windows(2) {
                    let _ = s.add_track(net, layer, seg[0], seg[1], w, FixedState::Unfixed);
                }
                out.push(s);
                break;
            }
        }
    }
    out
}

/// Track `t` (under a micron long) collapsed into one point, each way that can: the
/// `Unfixed` tracks ending at one of its ends moved to the other, clear of other nets.
fn collapse(board: &Board, net: NetId, t: TrackId) -> Vec<Board> {
    let Some(tr) = board.get_track(t).cloned() else { return Vec::new() };
    if tr.fixed != FixedState::Unfixed {
        return Vec::new();
    }
    let at = |p: Point| -> Vec<TrackId> {
        board
            .tracks()
            .filter(|(id, o)| *id != t && o.net == net && o.layer == tr.layer && (o.seg.a == p || o.seg.b == p))
            .map(|(id, _)| id)
            .collect()
    };
    let mut out = Vec::new();
    for (from, to) in [(tr.seg.b, tr.seg.a), (tr.seg.a, tr.seg.b)] {
        let moved = at(from);
        if !moved.iter().all(|&i| board.track(i).fixed == FixedState::Unfixed) {
            continue;
        }
        let mut s = board.clone();
        s.remove_track(t);
        let ok = moved.into_iter().all(|id| {
            let Some(o) = s.remove_track(id) else { return false };
            let (a, b) = (if o.seg.a == from { to } else { o.seg.a }, if o.seg.b == from { to } else { o.seg.b });
            a == b
                || (s
                    .clearance_conflicts(&Shape::track(a, b, o.width), o.layer, Some(net), ProbeKind::Track)
                    .is_empty()
                    && s.add_track(o.net, o.layer, a, b, o.width, o.fixed).is_ok())
        });
        if ok {
            out.push(s);
        }
    }
    out
}

/// Takes same-net overlaps out of `nets`' router copper (see the module docs); returns
/// the overlaps removed.
pub fn merge_overlaps(board: &mut Board, nets: &[NetId], snap: Coord) -> usize {
    let mut removed = 0;
    let mut seen = std::collections::HashSet::new();
    for &net in nets {
        if !seen.insert(net) || !board.tracks().any(|(_, t)| t.net == net && t.fixed == FixedState::Unfixed) {
            continue;
        }
        let pair = board.diff_pair_of(net).is_some();
        // Overlaps no candidate repaired, by the tracks' geometry (a later edit elsewhere
        // on the net rarely changes their outcome).
        let mut failed: std::collections::HashSet<(LayerId, [Point; 4])> = std::collections::HashSet::new();
        let key = |b: &Board, l: LayerId, o: &SelfOverlap| {
            let (sa, sb) = (b.track(o.a).seg, b.track(o.b).seg);
            (l, [sa.a, sa.b, sb.a, sb.b])
        };
        loop {
            let found = overlaps(board, net);
            if found.is_empty() {
                break;
            }
            let mut judge = Judge::new(board, net, found.len());
            let mut kept = None;
            'spots: for (layer, o) in &found {
                let k = key(board, *layer, o);
                if failed.contains(&k) {
                    continue;
                }
                for (cand, dropped) in candidates(board, net, *layer, o, snap, pair) {
                    if let Some(n) = judge.accepts(board, &cand, dropped) {
                        kept = Some((cand, n));
                        break 'spots;
                    }
                }
                failed.insert(k);
            }
            let Some((b, n)) = kept else { break };
            *board = b;
            removed += n;
        }
    }
    removed
}

#[cfg(test)]
mod tests {
    use super::*;
    use router_core::board::{Footprint, FootprintPin, Padstack, Placement};
    use router_core::connectivity::ratsnest;
    use router_core::rules::{LayerRule, NetClass, Rules};
    use router_core::units::UM;
    use router_core::{Polygon, Rect, Stackup};

    fn mm(x: f64, y: f64) -> Point {
        Point::new((x * 1e6).round() as Coord, (y * 1e6).round() as Coord)
    }

    fn board(net: &str) -> (Board, NetId) {
        let rules = Rules::new(NetClass::new("default", LayerRule::new(100 * UM, 100 * UM)));
        let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, mm(20.0, 20.0)));
        let mut b = Board::new("t", Stackup::kicad_signal(2), rules, outline);
        let n = b.add_net(net, None).unwrap();
        (b, n)
    }

    /// A one-pad part of `net` on the top layer at `at`, round of radius `r` (mm).
    fn pad(b: &mut Board, name: &str, at: Point, r: f64, net: NetId) {
        let shape = Shape::circle(Point::ORIGIN, (r * 1e6) as Coord);
        let ps = b.add_padstack(Padstack::smd(format!("p{name}"), LayerId(0), shape));
        let fp = b.add_footprint(Footprint {
            name: name.into(),
            pins: vec![FootprintPin { name: "1".into(), padstack: ps, offset: Point::ORIGIN, rotation_mdeg: 0 }],
            courtyard: None,
        });
        let c = b.place_component(name, fp, Placement::front(at, 0)).unwrap();
        let pad = b.component(c).pads[0];
        b.connect_pad(pad, net).unwrap();
    }

    fn polyline(b: &mut Board, net: NetId, pts: &[Point], w: f64, fixed: FixedState) {
        for s in pts.windows(2) {
            b.add_track(net, LayerId(0), s[0], s[1], (w * 1e6) as Coord, fixed).unwrap();
        }
    }

    fn count(b: &Board) -> usize {
        router_core::drc::layout::self_overlaps(b).len()
    }

    /// A supply branch laid beside the trunk for 5 mm (a second copy, joined only round a
    /// loop back at the first pad) is joined to the trunk and its loop dropped.
    fn branch_on_trunk(fixed: FixedState) -> (Board, NetId) {
        let (mut b, n) = board("VCC");
        pad(&mut b, "A", mm(1.0, 1.0), 0.3, n);
        pad(&mut b, "B", mm(9.0, 1.0), 0.3, n);
        pad(&mut b, "C", mm(8.0, 3.0), 0.3, n);
        polyline(&mut b, n, &[mm(1.0, 1.0), mm(9.0, 1.0)], 0.3, fixed);
        let branch = [mm(1.0, 1.0), mm(1.0, 2.0), mm(2.0, 2.0), mm(2.0, 1.2), mm(7.0, 1.2), mm(8.0, 2.2), mm(8.0, 3.0)];
        polyline(&mut b, n, &branch, 0.3, fixed);
        (b, n)
    }

    #[test]
    fn branch_lying_on_its_trunk_is_merged() {
        let (mut b, n) = branch_on_trunk(FixedState::Unfixed);
        assert!(count(&b) > 0);
        assert_eq!(ratsnest(&b).incomplete_nets, 0);
        assert!(merge_overlaps(&mut b, &[n], 100) > 0);
        assert_eq!(count(&b), 0, "{:?}", router_core::drc::layout::self_overlaps(&b));
        assert_eq!(ratsnest(&b).incomplete_nets, 0);
        assert!(router_core::drc::check(&b).is_clean());
        // The loop back to the first pad is gone.
        assert!(!b.tracks().any(|(_, t)| t.seg.a == mm(1.0, 2.0) || t.seg.b == mm(1.0, 2.0)));
    }

    #[test]
    fn locked_copper_is_left_alone() {
        let (mut b, n) = branch_on_trunk(FixedState::UserFixed);
        let before: Vec<_> = b.tracks().map(|(_, t)| t.seg).collect();
        assert_eq!(merge_overlaps(&mut b, &[n], 100), 0);
        assert_eq!(b.tracks().map(|(_, t)| t.seg).collect::<Vec<_>>(), before);
    }

    /// Two tracks leaving one small pad on neighbouring sides touch outside it: their ends
    /// are joined inside the pad.
    #[test]
    fn runs_ending_in_one_pad_are_joined_there() {
        let (mut b, n) = board("VCC");
        pad(&mut b, "P", mm(5.0, 5.0), 0.25, n);
        pad(&mut b, "N", mm(5.0, 8.0), 0.3, n);
        pad(&mut b, "E", mm(8.0, 5.0), 0.3, n);
        polyline(&mut b, n, &[mm(5.0, 5.2), mm(5.0, 8.0)], 0.4, FixedState::Unfixed);
        polyline(&mut b, n, &[mm(5.2, 5.0), mm(8.0, 5.0)], 0.4, FixedState::Unfixed);
        assert_eq!(count(&b), 1);
        assert_eq!(merge_overlaps(&mut b, &[n], 100), 1);
        assert_eq!(count(&b), 0);
        assert!(b.tracks().any(|(_, t)| t.seg.a == mm(5.0, 5.2) && t.seg.b == mm(5.2, 5.0)));
        assert!(router_core::drc::check(&b).is_clean());
    }

    /// A sub-micron sliver between two pieces is collapsed into one point.
    #[test]
    fn sliver_is_collapsed() {
        let (mut b, n) = board("SIG");
        pad(&mut b, "A", mm(1.0, 1.0), 0.3, n);
        pad(&mut b, "B", mm(5.0, 1.0), 0.3, n);
        let (p, q) = (mm(3.0, 1.0), mm(3.0, 1.0) + Point::new(300, 0));
        polyline(&mut b, n, &[mm(1.0, 1.0), p, q, mm(5.0, 1.0)], 0.2, FixedState::Unfixed);
        assert_eq!(count(&b), 1);
        assert_eq!(merge_overlaps(&mut b, &[n], 100), 1);
        assert_eq!(count(&b), 0);
        assert_eq!(b.tracks().count(), 2);
        assert_eq!(ratsnest(&b).incomplete_nets, 0);
    }
}
