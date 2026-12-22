//! Coupled pairs redrawn with fewer turns on the finished board.
//!
//! Every 45° turn of a coupled pair costs coupled length in KiCad's measure
//! (`drc::uncoupled_length`): the outer leg overhangs the inner one by about 0.8 pair
//! pitches at each corner. A ribbon searched on the lattice among negotiated neighbours is
//! a staircase of dozens of short pieces, and the phase bumps between them cost over twice
//! the length they add, so on a dense board the turns, not the breakouts, use up the
//! `diff_pair_uncoupled` limit, and the group tuner has neither budget nor straight runs
//! left for a lane that is short. Once the board is finished most of those turns are
//! needless: [`straighten_pair`] redraws each stretch between two places where the legs run
//! side by side with none, one or two turns where that fits, and [`rephase`] matches the
//! legs again with bumps that cost about half of what they add. Used by [`crate::skew`],
//! which decides whether the result is kept.

use router_core::board::{ProbeKind, Track};
use router_core::ids::{ItemRef, NetId, TrackId};
use router_core::units::Coord;
use router_core::{Board, FixedState, LayerId, Point, Shape};

use crate::grid::{DIRS, dir_of};

/// One leg of a pair as its tracks from end to end, each oriented along the way.
struct Leg {
    tracks: Vec<(TrackId, Track)>,
}

impl Leg {
    /// The net's tracks as one open chain, from the end nearer to `from` (`None`: from
    /// either). `None` when they branch, close or lie in pieces.
    fn of(board: &Board, net: NetId, from: Option<Point>) -> Option<Leg> {
        let all: Vec<(TrackId, Track)> =
            board.tracks().filter(|(_, t)| t.net == net).map(|(id, t)| (id, t.clone())).collect();
        // Track ends join on one layer, or across layers at a via (tracks of two layers may
        // pass over one point without one).
        let vias: std::collections::BTreeSet<Point> =
            board.vias().filter(|(_, v)| v.net == net).map(|(_, v)| v.position).collect();
        let key = |p: Point, l: LayerId| (p, if vias.contains(&p) { u8::MAX } else { l.0 });
        let mut at: std::collections::BTreeMap<(Point, u8), Vec<usize>> = Default::default();
        for (k, (_, t)) in all.iter().enumerate() {
            if t.seg.a == t.seg.b {
                return None;
            }
            at.entry(key(t.seg.a, t.layer)).or_default().push(k);
            at.entry(key(t.seg.b, t.layer)).or_default().push(k);
        }
        if at.values().any(|v| v.len() > 2) {
            return None;
        }
        let ends: Vec<(Point, u8)> = at.iter().filter(|(_, v)| v.len() == 1).map(|(p, _)| *p).collect();
        let &[e0, e1] = &ends[..] else { return None };
        let start = match from {
            Some(f) if (e1.0 - f).norm2() < (e0.0 - f).norm2() => e1,
            _ => e0,
        };
        let (mut cur, mut last) = (start, usize::MAX);
        let mut tracks = Vec::with_capacity(all.len());
        while let Some(&k) = at[&cur].iter().find(|&&k| k != last) {
            let (id, mut t) = all[k].clone();
            if key(t.seg.a, t.layer) != cur {
                std::mem::swap(&mut t.seg.a, &mut t.seg.b);
            }
            cur = key(t.seg.b, t.layer);
            last = k;
            tracks.push((id, t));
            if tracks.len() > all.len() {
                return None;
            }
        }
        (tracks.len() == all.len()).then_some(Leg { tracks })
    }
}

/// A stretch where both legs run side by side at the pair's spacing: the tracks, their
/// heading, and the legs' points beside each other where it starts and ends.
struct Section {
    pi: usize,
    ni: usize,
    d: usize,
    lo: (Point, Point),
    hi: (Point, Point),
}

fn vec(d: usize) -> Point {
    Point::new(DIRS[d].0, DIRS[d].1)
}

/// The pair's centre-to-centre spacing on `layer` and its track width.
fn spacing(board: &Board, class: router_core::ids::NetClassId, layer: LayerId) -> (Coord, Coord) {
    let c = board.rules.class(class);
    let w = c.rule(layer).trace_width.max(board.rules.limits.min_trace_width);
    (w + c.pair_gap(layer), w)
}

fn sections(board: &Board, class: router_core::ids::NetClassId, p: &Leg, n: &Leg, snap: Coord) -> Vec<Section> {
    let mut out = Vec::new();
    for (pi, (_, pt)) in p.tracks.iter().enumerate() {
        let Some(d) = dir_of(pt.seg.b - pt.seg.a) else { continue };
        let (pitch, w) = spacing(board, class, pt.layer);
        if pt.width != w {
            continue;
        }
        let u = vec(d);
        let uu = u.dot(u) as Coord;
        let ulen = (uu as f64).sqrt();
        for (ni, (_, nt)) in n.tracks.iter().enumerate() {
            if nt.layer != pt.layer || nt.width != w || dir_of(nt.seg.b - nt.seg.a) != Some(d) {
                continue;
            }
            let rel = nt.seg.a - pt.seg.a;
            let off = (u.cross(rel) as f64).abs() / ulen;
            if (off - pitch as f64).abs() > 4.0 * snap as f64 + 10.0 {
                continue;
            }
            // Steps of `u` from P's start: N starts beside step `r`.
            let r = (rel.dot(u) as f64 / uu as f64 / snap as f64).round() as Coord * snap;
            let steps = |t: &Track| (t.seg.b - t.seg.a).x.abs().max((t.seg.b - t.seg.a).y.abs());
            let (lo, hi) = (r.max(0), (r + steps(nt)).min(steps(pt)));
            if hi - lo < snap {
                continue;
            }
            let at = |s: Coord| (pt.seg.a + u * s, nt.seg.a + u * (s - r));
            out.push(Section { pi, ni, d, lo: at(lo), hi: at(hi) });
        }
    }
    out.sort_by_key(|s| (s.pi, s.ni));
    out
}

/// The legs from section `a`'s start to section `b`'s end by at most two 45° turns each,
/// fewest first: `(P's points, N's points)`.
fn shapes(a: &Section, b: &Section, pitch: Coord, w: Coord, snap: Coord) -> Vec<(Vec<Point>, Vec<Point>)> {
    let (ua, ub) = (vec(a.d), vec(b.d));
    let side = ua.cross(a.lo.1 - a.lo.0).signum() as Coord;
    if ub.cross(b.hi.1 - b.hi.0).signum() as Coord != side {
        return Vec::new();
    }
    let turn = (b.d as i64 - a.d as i64 + 4).rem_euclid(8) - 4;
    let len = |u: Point, s: Coord| s as f64 * (u.dot(u) as f64).sqrt();
    let mut out = Vec::new();
    // Where the line from `p` along `u` meets the one through `q` along `v`: steps of `u`.
    let meet = |p: Point, u: Point, q: Point, v: Point| (q - p).cross(v) as Coord / u.cross(v) as Coord;
    let room = |p: Point, q: Point, u: Point| (q - p).dot(u) as f64 >= w as f64 * (u.dot(u) as f64).sqrt();
    if turn == 0 && ua.cross(b.hi.0 - a.lo.0) == 0 && ua.cross(b.hi.1 - a.lo.1) == 0 {
        if (b.hi.0 - a.lo.0).dot(ua) > 0 {
            out.push((vec![a.lo.0, b.hi.0], vec![a.lo.1, b.hi.1]));
        }
        return out;
    }
    if turn.abs() == 1 {
        let one = |p: Point, q: Point| {
            let c = p + ua * meet(p, ua, q, ub);
            (room(p, c, ua) && room(c, q, ub)).then(|| vec![p, c, q])
        };
        if let (Some(x), Some(y)) = (one(a.lo.0, b.hi.0), one(a.lo.1, b.hi.1)) {
            out.push((x, y));
        }
        return out;
    }
    let mids: &[i64] = match turn {
        0 => &[1, -1],
        2 => &[1],
        -2 => &[-1],
        _ => return out,
    };
    let reach = (b.hi.0 - a.lo.0).x.abs().max((b.hi.0 - a.lo.0).y.abs());
    for &m in mids {
        let um = vec((a.d as i64 + m).rem_euclid(8) as usize);
        // N's middle line on the same side of P's, at the pair's spacing (cross products
        // are the spacing times |um|).
        let up = |v: f64| (v / snap as f64 - 1e-6).ceil() as Coord * snap;
        let want = side * up(pitch as f64 * (um.dot(um) as f64).sqrt());
        let delta = (want - um.cross(a.lo.1 - a.lo.0) as Coord) / um.cross(ua) as Coord;
        const STEPS: Coord = 24;
        for k in 0..=STEPS {
            let s = (reach * k / STEPS) / snap * snap;
            let leg = |p: Point, q: Point, s: Coord| {
                let c1 = p + ua * s;
                let t = meet(c1, um, q, ub);
                let c2 = c1 + um * t;
                (s > 0 && len(ua, s) >= w as f64 && len(um, t) >= w as f64 && t > 0 && room(c2, q, ub))
                    .then(|| vec![p, c1, c2, q])
            };
            if let (Some(x), Some(y)) = (leg(a.lo.0, b.hi.0, s), leg(a.lo.1, b.hi.1, s + delta)) {
                out.push((x, y));
            }
        }
    }
    out
}

/// `true` if the new legs clear everything but the tracks they replace, stay off the
/// edge and touch no other copper of the pair but where they join it.
fn clear(board: &Board, nets: [NetId; 2], layer: LayerId, w: Coord, legs: [&[Point]; 2], old: &[TrackId]) -> bool {
    let edge = board.edge_clearance(layer) + w / 2;
    legs.iter().zip(nets).all(|(pts, net)| {
        let ends = [pts[0], pts[pts.len() - 1]];
        pts.windows(2).all(|s| {
            let shape = Shape::track(s[0], s[1], w);
            crate::grid::edge_ok(board, s[1], edge)
                && board
                    .clearance_conflicts(&shape, layer, Some(net), ProbeKind::Track)
                    .into_iter()
                    .all(|it| matches!(it, ItemRef::Track(t) if old.contains(&t)))
                && board.query_rect(layer, shape.bbox()).all(|it| match it {
                    ItemRef::Track(t) if !old.contains(&t) && board.track(t).net == net => {
                        let o = board.track(t);
                        ends.contains(&o.seg.a) || ends.contains(&o.seg.b) || !shape.intersects(&o.shape())
                    }
                    _ => true,
                })
        })
    })
}

/// Redraws the coupled stretches of pair `p` / `n` with fewer turns: any stretch between
/// two places where the legs run side by side on one layer is replaced by a straight run,
/// one 45° bend or two where that has fewer corners and fits. Phase bumps inside such a
/// stretch go with it (the caller phase matches again). Only `Unfixed` full-width copper
/// moves. Returns the corners removed.
pub(crate) fn straighten_pair(board: &mut Board, p: NetId, n: NetId, snap: Coord) -> usize {
    let snap = snap.max(1);
    let class = board.diff_pair_of(p).and_then(|d| board.diff_pair(d).class).unwrap_or(board.net(p).class);
    let mut removed = 0;
    'again: loop {
        let Some(lp) = Leg::of(board, p, None) else { return removed };
        let Some(ln) = Leg::of(board, n, Some(lp.tracks[0].1.seg.a)) else { return removed };
        let secs = sections(board, class, &lp, &ln, snap);
        for (i, a) in secs.iter().enumerate() {
            let layer = lp.tracks[a.pi].1.layer;
            let (pitch, w) = spacing(board, class, layer);
            let same = |l: &Leg, k: usize| {
                let t = &l.tracks[k].1;
                t.layer == layer && t.width == w && t.fixed == FixedState::Unfixed
            };
            // The furthest section both legs reach from here on this layer first.
            let run = secs[i + 1..].iter().take_while(|b| (a.pi..=b.pi).all(|k| same(&lp, k)));
            let mut far: Vec<&Section> = run.filter(|b| b.ni >= a.ni && (a.ni..=b.ni).all(|k| same(&ln, k))).collect();
            far.reverse();
            for b in far {
                let corners = (b.pi - a.pi) + (b.ni - a.ni);
                let old: Vec<TrackId> =
                    lp.tracks[a.pi..=b.pi].iter().chain(&ln.tracks[a.ni..=b.ni]).map(|x| x.0).collect();
                let Some((np, nn)) = shapes(a, b, pitch, w, snap)
                    .into_iter()
                    .filter(|(x, y)| x.len() + y.len() - 4 < corners)
                    .find(|(x, y)| clear(board, [p, n], layer, w, [x, y], &old))
                else {
                    continue;
                };
                removed += corners - (np.len() + nn.len() - 4);
                for (net, leg, (k0, k1), mut pts) in [(p, &lp, (a.pi, b.pi), np), (n, &ln, (a.ni, b.ni), nn)] {
                    // What the first and last track had outside the stretch stays.
                    let (first, last) = (leg.tracks[k0].1.seg.a, leg.tracks[k1].1.seg.b);
                    if pts[0] != first {
                        pts[0] = first;
                    }
                    let e = pts.len() - 1;
                    pts[e] = last;
                    for (id, _) in &leg.tracks[k0..=k1] {
                        board.meander_tracks.remove(id);
                        board.remove_track(*id);
                    }
                    for s in pts.windows(2).filter(|s| s[0] != s[1]) {
                        let _ = board.add_track(net, layer, s[0], s[1], w, FixedState::Unfixed);
                    }
                }
                continue 'again;
            }
        }
        return removed;
    }
}

/// Lengthens `short` beside its partner `long` by about `need_nm` with square phase bumps
/// away from the partner, at most twice the pair's gap high (the legs stay side by side
/// across a bump's top). A bump's four chamfers are all the coupled length it costs,
/// about half of what it adds; the 45° trapezoids of [`crate::pair::phase_bumps`] cost
/// over twice what they add, and are left for what is less than one bump. Only on
/// `layer`, if given. Returns (bumps, nm added).
fn square_bumps(
    board: &mut Board,
    short: NetId,
    long: NetId,
    need_nm: f64,
    layer: Option<LayerId>,
    snap: Coord,
) -> (usize, f64) {
    let snap = snap.max(1);
    let up = |v: f64| (v / snap as f64 - 1e-6).ceil() as Coord * snap;
    let class = board.diff_pair_of(short).and_then(|d| board.diff_pair(d).class).unwrap_or(board.net(short).class);
    let (mut bumps, mut added) = (0, 0.0);
    let mut tried: Vec<(Point, Point)> = Vec::new();
    loop {
        let need = need_nm - added;
        let Some(ls) = Leg::of(board, short, None) else { break };
        let Some(ll) = Leg::of(board, long, Some(ls.tracks[0].1.seg.a)) else { break };
        let mut secs = sections(board, class, &ls, &ll, snap);
        secs.retain(|s| {
            let (id, t) = &ls.tracks[s.pi];
            t.fixed == FixedState::Unfixed
                && layer.is_none_or(|l| l == t.layer)
                && !board.meander_tracks.contains(id)
                && !tried.contains(&s.lo)
        });
        // The shortest stretch that takes the bumps first: the long ones are the group
        // tuner's.
        let mut best: Option<(usize, Coord, usize, Vec<Point>, f64)> = None;
        for s in &secs {
            let t = &ls.tracks[s.pi].1;
            let (_, w) = spacing(board, class, t.layer);
            let u = vec(s.d);
            let ulen = (u.dot(u) as f64).sqrt();
            // Outward: away from the partner.
            let side = -(u.cross(s.lo.1 - s.lo.0).signum() as Coord);
            let o = Point::new(-u.y, u.x) * side;
            let c = up(0.75 * w as f64 / ulen);
            let arm = up(4.0 * w as f64 / ulen);
            let corner = 4.0 * c as f64 * (2.0 - std::f64::consts::SQRT_2);
            let h_max = (2.0 * board.rules.class(class).pair_gap(t.layer) as f64 / ulen) as Coord / snap * snap;
            let h_min = 2 * c + up(0.5 * w as f64 / ulen);
            if h_max < h_min {
                continue;
            }
            let gain = |h: Coord| (2.0 * h as f64 - corner) * ulen;
            let lead = up(2.0 * w as f64 / ulen);
            let steps = (s.hi.0 - s.lo.0).x.abs().max((s.hi.0 - s.lo.0).y.abs());
            // k bumps: sides `arm` apart, chamfers at both ends, leads.
            let fits = ((steps - 2 * lead - 2 * c + arm) / (2 * arm)).max(0) as usize;
            let want = (need / gain(h_max)).ceil().max(1.0) as usize;
            for k in (1..=want.min(fits)).rev() {
                let h = (((need / ulen / k as f64 + corner) / 2.0) as Coord / snap * snap).min(h_max);
                if h < h_min {
                    continue;
                }
                let run = (2 * k as Coord - 1) * arm + 2 * c;
                let spare = steps - 2 * lead - run;
                let found = [spare / 2, 0, spare].into_iter().find_map(|x| {
                    let mut at = s.lo.0 + u * (lead + x / snap * snap);
                    let mut pts = vec![t.seg.a, at];
                    for _ in 0..k {
                        let foot = at + u * c;
                        let far = foot + u * arm;
                        pts.extend([foot + o * c, foot + o * (h - c), foot + (o * h) + u * c]);
                        pts.extend([far - u * c + o * h, far + o * (h - c), far + o * c, far + u * c]);
                        at = foot + u * (2 * arm - c);
                        pts.push(at);
                    }
                    pts.pop();
                    pts.push(t.seg.b);
                    // Meanders stay out of neck-down courtyards.
                    let open = pts[1..pts.len() - 1].iter().all(|&q| !board.in_neckdown_region(q));
                    (open && clear(board, [short, short], t.layer, w, [&pts, &pts], &[ls.tracks[s.pi].0]))
                        .then_some(pts)
                });
                if let Some(pts) = found {
                    let better = best.as_ref().is_none_or(|b| (k, -steps) > (b.0, -b.1));
                    if better {
                        best = Some((k, steps, s.pi, pts, k as f64 * gain(h)));
                    }
                    break;
                }
            }
        }
        let Some((k, _, pi, pts, got)) = best else { break };
        let (id, t) = &ls.tracks[pi];
        tried.push((t.seg.a, t.seg.b));
        board.remove_track(*id);
        for s in pts.windows(2).filter(|s| s[0] != s[1]) {
            if let Ok(id) = board.add_track(short, t.layer, s[0], s[1], t.width, FixedState::Unfixed) {
                board.meander_tracks.insert(id);
            }
        }
        bumps += k;
        added += got;
    }
    (bumps, added)
}

/// Matches the legs of pair `p` / `n` in KiCad's length model (`drc::kicad_lengths`)
/// after [`straighten_pair`]: [`square_bumps`] on the shorter leg, on the layers where it
/// is the shorter one first (the skew is corrected where it arises), then trapezoids for
/// what is less than a bump, then serpentines for what found no room. Returns the bumps
/// and the difference left (nm, P − N).
pub(crate) fn rephase(board: &mut Board, p: NetId, n: NetId, snap: Coord) -> (usize, f64) {
    let skew = |b: &Board| {
        let l = router_core::drc::kicad_lengths(b, &[p, n]);
        l[&p] - l[&n]
    };
    let s0 = skew(board);
    let (short, long) = if s0 < 0.0 { (p, n) } else { (n, p) };
    if s0.abs() <= PHASE_SLACK_NM {
        return (0, s0);
    }
    let on = |b: &Board, net: NetId, l: LayerId| -> f64 {
        b.tracks().filter(|(_, t)| t.net == net && t.layer == l).map(|(_, t)| (t.seg.b - t.seg.a).length()).sum()
    };
    let mut wants: Vec<(Option<LayerId>, f64)> = board
        .stackup()
        .routable()
        .iter()
        .map(|l| (Some(l), on(board, long, l) - on(board, short, l)))
        .filter(|x| x.1 > PHASE_SLACK_NM)
        .collect();
    wants.sort_by(|a, b| b.1.total_cmp(&a.1));
    wants.push((None, f64::INFINITY));
    let mut bumps = 0;
    for (layer, most) in wants {
        let left = skew(board).abs();
        if left > PHASE_SLACK_NM {
            bumps += square_bumps(board, short, long, left.min(most), layer, snap).0;
        }
    }
    let left = skew(board).abs();
    if left > PHASE_SLACK_NM {
        // These two work in delay: one velocity everywhere makes it length.
        let real = board.stackup().clone();
        *board.stackup_mut() = real.uniform(crate::tune::length_dk(&real));
        let rate = board.stackup().layer(LayerId(0)).ps_per_mm() / 1e6;
        let (k, added) = crate::pair::phase_bumps(board, short, long, left * rate, snap);
        bumps += k;
        if left * rate - added > PHASE_SLACK_NM * rate {
            bumps += crate::tune::lengthen(board, short, left * rate - added, snap).1;
        }
        *board.stackup_mut() = real;
    }
    (bumps, skew(board))
}

/// Leg differences under this are left alone (nm).
const PHASE_SLACK_NM: f64 = 20_000.0;

#[cfg(test)]
mod tests {
    use super::*;
    use router_core::drc::{kicad_lengths, uncoupled_length};
    use router_core::rules::{LayerRule, NetClass, Rules};
    use router_core::units::MM;
    use router_core::{Polygon, Rect, Stackup};

    const W: Coord = 100_000;
    /// Centre to centre: width plus the 200 µm gap.
    const PITCH: Coord = 300_000;

    fn board() -> (Board, NetId, NetId) {
        let rules = Rules::new(NetClass::new("default", LayerRule::diff(W, 200_000, 200_000)));
        let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(40 * MM, 40 * MM)));
        let mut b = Board::new("t", Stackup::kicad_signal(2), rules, outline);
        let (p, n) = (b.add_net("D_P", None).unwrap(), b.add_net("D_N", None).unwrap());
        b.add_diff_pair("D", p, n, None).unwrap();
        (b, p, n)
    }

    fn lay(b: &mut Board, net: NetId, pts: &[Point], fixed: FixedState) {
        for s in pts.windows(2) {
            b.add_track(net, LayerId(0), s[0], s[1], W, fixed).unwrap();
        }
    }

    /// A staircase of `k` steps up and to the right, N below P at the pair's pitch.
    fn staircase(b: &mut Board, p: NetId, n: NetId, k: Coord, fixed: FixedState) {
        let (run, rise) = (2 * MM, MM);
        // A 45° piece's partner is √2 pitches over along the axis: the corners shift by the
        // difference, rounded up to the grid.
        let shift = 124_300;
        for (net, dx, dy) in [(p, 0, 0), (n, shift, -PITCH)] {
            let mut at = Point::new(5 * MM, 10 * MM + dy);
            let mut pts = vec![at];
            for i in 0..k {
                at.x = 5 * MM + dx + (i + 1) * run + i * rise;
                pts.push(at);
                at += Point::new(rise, rise);
                pts.push(at);
            }
            pts.push(Point::new(5 * MM + k * (run + rise) + run, at.y));
            lay(b, net, &pts, fixed);
        }
    }

    fn ends(b: &Board, net: NetId) -> Vec<Point> {
        let l = Leg::of(b, net, None).unwrap();
        vec![l.tracks[0].1.seg.a, l.tracks.last().unwrap().1.seg.b]
    }

    #[test]
    fn a_staircase_is_redrawn_with_two_turns() {
        let (mut b, p, n) = board();
        staircase(&mut b, p, n, 5, FixedState::Unfixed);
        let (e, unc) = ((ends(&b, p), ends(&b, n)), uncoupled_length(&b, p, n).0);
        // Twenty corners become two on each leg.
        assert_eq!(straighten_pair(&mut b, p, n, 100), 16);
        assert_eq!((ends(&b, p), ends(&b, n)), e);
        assert_eq!(b.tracks().count(), 6);
        assert!(uncoupled_length(&b, p, n).0 < unc / 2.0);
        assert!(router_core::drc::check(&b).is_clean());
        // Nothing more to take.
        assert_eq!(straighten_pair(&mut b, p, n, 100), 0);
    }

    #[test]
    fn held_copper_stays_and_other_copper_is_kept_clear() {
        let (mut b, p, n) = board();
        staircase(&mut b, p, n, 5, FixedState::UserFixed);
        assert_eq!(straighten_pair(&mut b, p, n, 100), 0);
        // Walls hugging the staircase on both sides leave it no other way.
        let (mut b, p, n) = board();
        staircase(&mut b, p, n, 5, FixedState::Unfixed);
        let x = b.add_net("X", None).unwrap();
        for (_, t) in b.tracks().map(|(i, t)| (i, t.clone())).collect::<Vec<_>>() {
            let up = if t.net == p { 310_000 } else { -310_000 };
            if t.seg.a.y == t.seg.b.y {
                let c = t.seg.a.midpoint(t.seg.b) + Point::new(0, up);
                let d = Point::new(MM / 2, 0);
                b.add_track(x, LayerId(0), c - d, c + d, W, FixedState::Unfixed).unwrap();
            }
        }
        assert!(router_core::drc::check(&b).is_clean());
        straighten_pair(&mut b, p, n, 100);
        assert!(router_core::drc::check(&b).is_clean());
        assert!(b.tracks().filter(|(_, t)| t.net == p).count() > 3);
    }

    #[test]
    fn square_bumps_match_the_legs_at_half_the_coupled_length() {
        let (mut b, p, n) = board();
        lay(&mut b, p, &[Point::new(5 * MM, 20 * MM), Point::new(35 * MM, 20 * MM)], FixedState::Unfixed);
        lay(
            &mut b,
            n,
            &[Point::new(5 * MM, 20 * MM - PITCH), Point::new(33 * MM, 20 * MM - PITCH)],
            FixedState::Unfixed,
        );
        let before = uncoupled_length(&b, p, n).0;
        let mut trapezoids = b.clone();
        // None inside a neck-down region.
        let mut necked = b.clone();
        necked.neck_regions.push(router_core::board::NeckRegion {
            outline: Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(40 * MM, 40 * MM))),
            name: "area".into(),
            width: None,
            clearance: Some(W),
            layers: None,
        });
        assert_eq!(square_bumps(&mut necked, n, p, 2.0 * MM as f64, None, 100), (0, 0.0));
        let (bumps, left) = rephase(&mut b, p, n, 100);
        assert!(bumps >= 2 && left.abs() <= PHASE_SLACK_NM, "{bumps} {left}");
        let l = kicad_lengths(&b, &[p, n]);
        assert_eq!(l[&p], 30.0 * MM as f64);
        assert!(router_core::drc::check(&b).is_clean());
        let rate = b.stackup().layer(LayerId(0)).ps_per_mm() / MM as f64;
        crate::pair::phase_bumps(&mut trapezoids, n, p, 2.0 * MM as f64 * rate, 100);
        let (sq, tr) = (uncoupled_length(&b, p, n).0 - before, uncoupled_length(&trapezoids, p, n).0 - before);
        assert!(sq < 0.6 * tr, "square {sq:.0} nm, trapezoid {tr:.0} nm");
    }

    #[test]
    fn a_leg_passing_over_itself_on_another_layer_is_one_chain() {
        let (mut b, p, _) = board();
        let pt = |x: Coord| Point::new(x * MM, 5 * MM);
        let shape = router_core::Shape::circle(Point::ORIGIN, 225_000);
        let ps = b.add_padstack(router_core::board::Padstack::through("v", b.stackup().all(), shape, 200_000));
        // Out to a via, and back on the other layer over the point it came by.
        b.add_track(p, LayerId(0), pt(5), pt(8), W, FixedState::Unfixed).unwrap();
        b.add_track(p, LayerId(0), pt(8), pt(10), W, FixedState::Unfixed).unwrap();
        b.add_via(p, pt(10), ps, None, FixedState::Unfixed).unwrap();
        b.add_track(p, LayerId(1), pt(10), pt(8), W, FixedState::Unfixed).unwrap();
        b.add_track(p, LayerId(1), pt(8), pt(2), W, FixedState::Unfixed).unwrap();
        assert_eq!(Leg::of(&b, p, None).unwrap().tracks.len(), 4);
    }
}
