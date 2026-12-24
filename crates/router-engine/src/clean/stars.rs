//! Tees of supply nets off their pads and vias, moved onto one.
//!
//! The strict tee rule lets a supply branch at a pad or via, not between them. Such a tee
//! usually sits a fraction of a millimetre from an anchor its branches could meet at
//! instead. The search (`search`) lays the class width and lattice turns; a supply's
//! tracks are widened piece by piece and meet at any angle its joins had, so here the
//! branches are joined to the anchor by simple routes of at most one 45° bend at the
//! width they had ([`star`]): one branch alone (what is left at the old tee goes straight
//! on), or all of them where one branch led to that anchor.

use super::*;

/// How far (nm) from a tee an anchor may be.
const REACH: Coord = 4 * MM;
/// The nearest anchors tried.
const ANCHORS: usize = 9;
/// Vertices of a branch tried as its new start.
const VERTICES: usize = 4;
/// Trials judged per tee, least copper first.
const JUDGED: usize = 16;

/// A way out of a tee: router tracks on one layer up to an anchor, a fork or a held track.
struct Branch {
    tracks: Vec<TrackId>,
    /// The tee, then the far end of each track.
    pts: Vec<Point>,
    /// Whether the last point is on a pad or via of the net.
    anchored: bool,
}

fn on_anchor(board: &Board, net: NetId, l: LayerId, p: Point) -> bool {
    board.net(net).pads.iter().any(|&pd| board.pad(pd).shape_on(l).is_some_and(|s| s.contains_point(p)))
        || board.vias().any(|(_, v)| v.net == net && v.shape_on(l).is_some_and(|s| s.contains_point(p)))
}

/// The branches of the tee of `net` at `p` on `l` that are the router's.
fn branches(board: &Board, net: NetId, l: LayerId, p: Point) -> Vec<Branch> {
    let own: Vec<(TrackId, Point, Point, bool)> = board
        .tracks()
        .filter(|(_, t)| t.net == net && t.layer == l && t.seg.a != t.seg.b)
        .map(|(id, t)| (id, t.seg.a, t.seg.b, t.fixed == FixedState::Unfixed))
        .collect();
    let at = |q: Point| own.iter().filter(move |t| t.1 == q || t.2 == q);
    let mut out = Vec::new();
    for first in at(p).filter(|t| t.3) {
        let (mut tracks, mut pts) = (Vec::new(), vec![p]);
        let mut t = first;
        loop {
            let q = if t.1 == pts[pts.len() - 1] { t.2 } else { t.1 };
            tracks.push(t.0);
            pts.push(q);
            let mut next = at(q).filter(|o| o.0 != t.0);
            match (next.next(), next.next()) {
                (Some(o), None)
                    if o.3 && !on_anchor(board, net, l, q) && tracks.len() < VERTICES && !tracks.contains(&o.0) =>
                {
                    t = o
                }
                _ => break,
            }
        }
        let anchored = on_anchor(board, net, l, pts[pts.len() - 1]);
        out.push(Branch { tracks, pts, anchored });
    }
    out
}

/// Joins branch `br` to `to` on `b` (its tracks up to the new start are off it already) by
/// the first legal simple route, at the width it had or, failing that, the least of what
/// it replaces.
fn join(b: &mut Board, net: NetId, l: LayerId, widths: &[Coord], from: Point, to: Point) -> bool {
    let wide = widths.iter().copied().max().unwrap_or(0);
    let thin = widths.iter().copied().min().unwrap_or(0);
    for w in [wide, thin] {
        for route in doglegs(from, to) {
            if layout::route_legal(b, net, l, w, &[], &route) {
                for s in route.windows(2).filter(|s| s[0] != s[1]) {
                    if b.add_track(net, l, s[0], s[1], w, FixedState::Unfixed).is_err() {
                        return false;
                    }
                }
                return true;
            }
        }
        if wide == thin {
            break;
        }
    }
    false
}

/// `board` without the first `k` tracks of each of `br`, joined to `to` from there. `lead`:
/// widths of what led them there before.
fn moved(board: &Board, net: NetId, l: LayerId, br: &[(&Branch, usize)], to: Point, lead: &[Coord]) -> Option<Board> {
    let mut b = board.clone();
    for (r, k) in br {
        for &t in &r.tracks[..*k] {
            b.remove_track(t);
        }
    }
    for (r, k) in br {
        let widths: Vec<Coord> =
            r.tracks[..*k].iter().map(|&t| board.track(t).width).chain(lead.iter().copied()).collect();
        if r.pts[*k] != to && !join(&mut b, net, l, &widths, r.pts[*k], to) {
            return None;
        }
    }
    Some(b)
}

/// `board` with branches `x` and `y` of the old tee, all that is left there, made one
/// simpler run where a simple route joins them further out: the least copper.
fn through(board: &Board, net: NetId, l: LayerId, x: &Branch, y: &Branch) -> Option<Board> {
    let mut best: Option<(f64, Board)> = None;
    for i in 0..=x.tracks.len() {
        for j in (0..=y.tracks.len()).filter(|j| i + j > 0) {
            let mut b = board.clone();
            let own: Vec<TrackId> = x.tracks[..i].iter().chain(&y.tracks[..j]).copied().collect();
            let widths: Vec<Coord> = own.iter().map(|&t| board.track(t).width).collect();
            for t in own {
                b.remove_track(t);
            }
            if x.pts[i] != y.pts[j] && join(&mut b, net, l, &widths, x.pts[i], y.pts[j]) {
                let len = copper_len(&b, net);
                if best.as_ref().is_none_or(|o| len < o.0 - 1_000.0) {
                    best = Some((len, b));
                }
            }
        }
    }
    best.map(|x| x.1)
}

/// Where a track may end on a pad of `shape` at `at`: its centre and, on a long pad, short
/// of either end by half its width.
fn entries(at: Point, shape: &Shape) -> Vec<Point> {
    let bb = shape.bbox();
    let (w, h) = (bb.width(), bb.height());
    let off = ((w - h).abs() / 2) / 100 * 100;
    let d = if w > h { Point::new(off, 0) } else { Point::new(0, off) };
    let mut out = vec![at];
    out.extend([at + d, at - d].into_iter().filter(|&q| off > 0 && shape.contains_point(q)));
    out
}

/// Boards with the tee of `net` at `p` on `l` gone, least copper first.
pub(super) fn trials(board: &Board, net: NetId, l: LayerId, p: Point) -> Vec<Board> {
    let brs = branches(board, net, l, p);
    let mut anchors: Vec<Point> = board
        .net(net)
        .pads
        .iter()
        .filter_map(|&pd| Some(entries(board.pad(pd).position, board.pad(pd).shape_on(l)?)))
        .flatten()
        .chain(board.vias().filter(|(_, v)| v.net == net && v.shape_on(l).is_some()).map(|(_, v)| v.position))
        .filter(|q| q.dist(p) <= REACH as f64)
        .collect();
    anchors.sort_by_key(|q| (q.dist(p) as Coord, q.x, q.y));
    anchors.dedup();
    anchors.truncate(ANCHORS);
    let mut out: Vec<Board> = Vec::new();
    // What is left of a tee one branch was taken from: as it is, and straightened.
    let one = |out: &mut Vec<Board>, i: usize, k: usize, to: Point| {
        let Some(b) = moved(board, net, l, &[(&brs[i], k)], to, &[]) else { return };
        let rest: Vec<&Branch> = brs.iter().enumerate().filter(|(j, _)| *j != i).map(|(_, r)| r).collect();
        if let [x, y] = rest[..] {
            out.extend(through(&b, net, l, x, y));
        }
        out.push(b);
    };
    // A branch the rest does not need (its far end is joined another way).
    for (i, r) in brs.iter().enumerate().filter(|(_, r)| r.anchored) {
        one(&mut out, i, r.tracks.len(), r.pts[r.tracks.len()]);
    }
    for &a in &anchors {
        for (i, r) in brs.iter().enumerate() {
            for k in 1..=r.tracks.len() {
                one(&mut out, i, k, a);
            }
        }
        // All but the branch that led there.
        for (i, lead) in brs.iter().enumerate() {
            let end = lead.pts[lead.pts.len() - 1];
            let there = board
                .net(net)
                .pads
                .iter()
                .any(|&pd| board.pad(pd).shape_on(l).is_some_and(|s| s.contains_point(a) && s.contains_point(end)));
            if end != a && !there {
                continue;
            }
            let rest: Vec<&Branch> = brs.iter().enumerate().filter(|(j, _)| *j != i).map(|(_, r)| r).collect();
            let [x, y] = rest[..] else { continue };
            let was: Vec<Coord> = lead.tracks.iter().map(|&t| board.track(t).width).collect();
            for kx in 1..=x.tracks.len() {
                for ky in 1..=y.tracks.len() {
                    let mut b = board.clone();
                    for &t in &lead.tracks {
                        b.remove_track(t);
                    }
                    out.extend(moved(&b, net, l, &[(x, kx), (y, ky)], a, &was));
                }
            }
        }
    }
    for b in &mut out {
        merge_straight(b, net);
    }
    out.sort_by(|a, b| copper_len(a, net).total_cmp(&copper_len(b, net)));
    out
}

/// `board` with a via at the tee itself, where it drops onto a plane or pour of the net:
/// the branches meet at an anchor there.
fn dropped(board: &Board, net: NetId, p: Point) -> Option<Board> {
    let rules = &board.rules;
    let ps = rules.class(board.net(net).class).via_padstack.or(rules.class(rules.default_class()).via_padstack)?;
    let pad = board.padstack(ps);
    let span = pad.layers();
    let r = layout::padstack_radius(board, ps);
    let ok = board.edge_ok(p, r + board.edge_clearance_over(span))
        && board.copper_areas().iter().any(|a| a.net == net && span.contains(a.layer) && a.contains(p))
        && pad.shapes.iter().all(|(l, s)| {
            !board.has_conflict(&s.translated(p), *l, Some(net), router_core::board::ProbeKind::Via)
                && !on_anchor(board, net, *l, p)
        })
        && pad.drill.is_none_or(|d| {
            board.hole_conflicts(p, d, span, None).is_empty()
                && span.iter().all(|l| board.hole_copper_conflicts(p, d, l, Some(net)).is_empty())
        });
    let mut b = board.clone();
    (ok && b.add_via(net, p, ps, None, FixedState::Unfixed).is_ok()).then_some(b)
}

/// Whether the anchors of `net` that tracks of some width join on `board` are joined by
/// tracks at least that wide on `trial` too, at every width: a branch moved to an anchor
/// that hangs from thinner copper would starve what it feeds. (Pours are not counted.)
pub(super) fn carries(board: &Board, trial: &Board, net: NetId) -> bool {
    let of = |b: &Board| -> BTreeMap<TrackId, Coord> {
        b.tracks().filter(|(_, t)| t.net == net).map(|(id, t)| (id, t.width)).collect()
    };
    let (was, now) = (of(board), of(trial));
    let Some(top) = was.iter().filter(|(id, _)| !now.contains_key(id)).map(|x| *x.1).max() else { return true };
    let mut widths: Vec<Coord> = was.values().copied().filter(|&w| w <= top).collect();
    widths.sort();
    widths.dedup();
    let vias = |b: &Board| -> HashSet<ViaId> { b.vias().filter(|(_, v)| v.net == net).map(|x| x.0).collect() };
    let both: HashSet<ViaId> = vias(board).intersection(&vias(trial)).copied().collect();
    // The piece each anchor is in, with only tracks of at least `w` left.
    let groups = |b: &mut Board, ts: &BTreeMap<TrackId, Coord>, w: Coord| -> BTreeMap<ItemRef, usize> {
        for (&t, _) in ts.iter().filter(|x| *x.1 < w) {
            if b.get_track(t).is_some() {
                b.remove_track(t);
            }
        }
        let anchor = |it: &ItemRef| match it {
            ItemRef::Pad(_) => true,
            ItemRef::Via(v) => both.contains(v),
            _ => false,
        };
        let ps = pieces(b, net).into_iter().enumerate();
        ps.flat_map(|(k, p)| p.into_iter().filter(anchor).map(move |it| (it, k)).collect::<Vec<_>>()).collect()
    };
    let (mut a, mut b) = (board.clone(), trial.clone());
    widths.into_iter().all(|w| {
        let (ga, gb) = (groups(&mut a, &was, w), groups(&mut b, &now, w));
        let mut to: BTreeMap<usize, usize> = BTreeMap::new();
        ga.iter().all(|(it, k)| gb.get(it).is_some_and(|g| *to.entry(*k).or_insert(*g) == *g))
    })
}

/// Moves the free tees of supply `net` onto its pads and vias; the number moved.
pub(super) fn star(board: &mut Board, net: NetId, judge: &mut Judge) -> usize {
    let mut done = 0;
    let mut given_up: HashSet<(LayerId, Point)> = HashSet::new();
    loop {
        let tee = layout::net_strict_tees(board, net)
            .into_iter()
            .filter_map(|v| Some((v.layer?, v.location)))
            .find(|t| !given_up.contains(t));
        let Some((l, p)) = tee else { return done };
        let was = faults(board, net);
        let islands = copper_islands_of(board, net);
        let better =
            |b: &Board| faults(b, net) < was && affordable(board, b, net, 0.0) && copper_islands_of(b, net) <= islands;
        let mut ts: Vec<Board> = trials(board, net, l, p).into_iter().filter(better).take(JUDGED).collect();
        ts.extend(dropped(board, net, p).filter(better));
        tracing::trace!(target: "clean_reroute", net = %board.net(net).name, at = %board.at_mm(p), trials = ts.len(), "star");
        // [`carries`] holds what they carry: the net's mean width may go down.
        judge.in_series = true;
        let kept = ts.into_iter().any(|b| judge.keeps(board, b, net));
        judge.in_series = false;
        if kept {
            done += 1;
        } else {
            given_up.insert((l, p));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A branch may move to an anchor that wide copper joins, not behind thin copper.
    #[test]
    fn a_branch_is_not_fed_through_thinner_copper() {
        let mut b = router_core::fixtures::bga_ddr_board(&Default::default());
        let v = b.add_net("VCC5", None).unwrap();
        let class = b.rules.default_class();
        let ps = b.rules.class(class).via_padstack.unwrap();
        let l = LayerId(0);
        let at = |x: Coord, y: Coord| Point::new(x * MM, y * MM);
        // Anchors: the trunk's ends, one hung from it by thin copper, the branch's end.
        let (a, z, thin, end) = (at(100, 100), at(110, 100), at(103, 102), at(102, 106));
        for p in [a, z, thin, end] {
            b.add_via(v, p, ps, None, FixedState::Unfixed).unwrap();
        }
        let lay = |b: &mut Board, p, q, w| b.add_track(v, l, p, q, w, FixedState::Unfixed).unwrap();
        let tee = at(102, 100);
        lay(&mut b, a, tee, 500_000);
        lay(&mut b, tee, z, 500_000);
        lay(&mut b, thin, z, 150_000);
        let branch = lay(&mut b, tee, end, 500_000);
        let to = |p| {
            let mut t = b.clone();
            t.remove_track(branch);
            lay(&mut t, end, p, 500_000);
            t
        };
        let (behind, beside) = (to(thin), to(a));
        assert!(!carries(&b, &behind, v));
        assert!(carries(&b, &beside, v));
    }
}
