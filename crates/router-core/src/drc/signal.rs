//! Signal integrity: pair legs, uncoupled length and skew, fibre weave, topology stubs, loss budgets, crosstalk, guard traces, edge margins.

use super::*;

/// Step along guard copper at which it is checked.
pub(super) const GUARD_STEP: Coord = 250_000;

/// Guard traces that are not shorted often enough. A guard is a track of a return net (a
/// net with a copper area on a `Plane` or `Mixed` layer) with copper of a net whose class
/// gives `rise_time_ps` on the same layer within twice their clearance (room for nothing
/// else between them). Left open, a guard picks up noise and passes it on: it makes
/// crosstalk worse. Shorted at its ends and along its length, with at least three shorts
/// within the rise time's spatial extent, it suppresses it (Bogatin, *SI/PI Simplified*
/// pp 545–550; Montrose, *PCB Design Techniques for EMC* pp 152–154). So every guarding
/// point must lie within a sixth of that extent (rise time over the layer's ps/mm) of a
/// short: a via or drilled pin of its net, or its own pour on the layer. One warning per
/// guard net, layer and guarded net, at its worst point.
pub fn guard_traces(board: &Board) -> Vec<Violation> {
    use std::collections::BTreeMap;
    let st = board.stackup();
    let areas = board.copper_areas();
    let returns: std::collections::BTreeSet<crate::ids::NetId> =
        areas.iter().filter(|a| st.layer(a.layer).kind != crate::layer::LayerKind::Signal).map(|a| a.net).collect();
    let sensitive = |n: crate::ids::NetId| board.rules.class(board.net(n).class).rise_time_ps;
    if !board.tracks().any(|(_, t)| sensitive(t.net).is_some()) {
        return Vec::new();
    }
    // Worst point per (guard net, layer, guarded net): (distance to a short, its limit, point).
    let mut worst: BTreeMap<(crate::ids::NetId, LayerId, crate::ids::NetId), (f64, f64, Point)> = BTreeMap::new();
    for (_, t) in board.tracks() {
        if !returns.contains(&t.net) {
            continue;
        }
        let shorts: Vec<Point> = board
            .vias()
            .filter(|(_, v)| v.net == t.net && v.layers.contains(t.layer))
            .map(|(_, v)| v.position)
            .chain(
                board
                    .pads()
                    .filter(|(_, p)| p.net == Some(t.net) && p.drill.is_some() && p.layers.contains(t.layer))
                    .map(|(_, p)| p.position),
            )
            .collect();
        let poured = |q: Point| areas.iter().any(|a| a.net == t.net && a.layer == t.layer && a.contains(q));
        let len = t.seg.a.dist(t.seg.b);
        let n = ((len / GUARD_STEP as f64).ceil() as i64).max(1);
        for k in 0..=n {
            let q =
                Point::new(t.seg.a.x + (t.seg.b.x - t.seg.a.x) * k / n, t.seg.a.y + (t.seg.b.y - t.seg.a.y) * k / n);
            let reach = t.width + 4 * board.rules.max_clearance();
            for item in board.query_rect(t.layer, Rect::from_center(q, reach, reach)) {
                let ItemRef::Track(v) = item else { continue };
                let v = board.track(v);
                let Some(rise) = sensitive(v.net) else { continue };
                if v.net == t.net {
                    continue;
                }
                let gap = 2 * board.required_clearance(t.layer, Some(t.net), Some(v.net)) + (t.width + v.width) / 2;
                if !v.shape().clearance_ok(&Shape::circle(q, 0), gap - v.width / 2) {
                    let limit = rise / st.layer(t.layer).ps_per_mm() * 1e6 / 6.0;
                    let d =
                        if poured(q) { 0.0 } else { shorts.iter().map(|&s| s.dist(q)).fold(f64::INFINITY, f64::min) };
                    let e = worst.entry((t.net, t.layer, v.net)).or_insert((-1.0, limit, q));
                    if d / limit > e.0 / e.1 {
                        *e = (d, limit, q);
                    }
                }
            }
        }
    }
    let mut out = Vec::new();
    for ((g, l, v), (d, limit, q)) in worst {
        if d <= limit {
            continue;
        }
        let what = if d.is_infinite() {
            "is floating (no via, pin or pour shorts it)".to_string()
        } else {
            format!("runs {:.2} mm from its nearest short (at most {:.2} mm)", d / 1e6, limit / 1e6)
        };
        out.push(Violation {
            kind: ViolationKind::GuardTrace,
            layer: Some(l),
            a: ItemRef::Track(
                board
                    .tracks()
                    .find(|(_, t)| t.net == g && t.layer == l && t.seg.dist_to_point(q) < 1.0)
                    .map(|x| x.0)
                    .unwrap(),
            ),
            b: None,
            location: q,
            required: limit.round() as Coord,
            actual: if d.is_finite() { d } else { -1.0 },
            message: format!(
                "guard trace: {} next to {} on {} at ({:.3}, {:.3}) mm {what}; short it to its plane at both \
                 ends and at least three times per rise-time length",
                board.net(g).name,
                board.net(v).name,
                st.layer(l).name,
                to_mm(q.x),
                board.report_y(q.y),
            ),
        });
    }
    out
}

/// Differential pairs whose legs pass through different numbers of vias: each via is a
/// discontinuity and a delay, so the legs should take the same number (TI, *High-Speed
/// Interface Layout Guidelines* p 12; Sierra Circuits, *High-Speed PCB Design Guide*
/// p 92). Every via of each leg's net counts, escapes included. One warning per pair.
/// `true` if both legs of a pair are point to point (at most two pads each): the pair
/// rules that compare legs (via counts, per-layer skew) assume it, and the router couples
/// only such pairs. A multi-drop net named `_P` / `_N` is routed single-ended.
pub(super) fn point_to_point(board: &Board, pair: &crate::board::DiffPair) -> bool {
    board.net(pair.p).pads.len() <= 2 && board.net(pair.n).pads.len() <= 2
}

/// Uncoupled length of a pair as KiCad measures it (`diff_pair_uncoupled`), in nm:
/// `max(P length, N length)` minus the coupled length. From P's side, every N track on
/// the same layer that is parallel to a P track (N's ends within 1 nm of one offset from
/// P's line), does not cross it and whose projection overlaps it adds the length of its
/// clipped part, when the edge-to-edge gap there is within the pair's declared
/// `diff_pair_gap` min / max (`NetClass::pair_gap_range`) and no other copper lies between
/// them (the two tracks, tracks and vias touching the clipped ends, and pads either track
/// leaves are exempt). Returns (uncoupled, total).
pub fn uncoupled_length(board: &Board, p: crate::ids::NetId, n: crate::ids::NetId) -> (f64, f64) {
    type Seg = (LayerId, (f64, f64), (f64, f64), f64, crate::ids::TrackId);
    let segs = |net| -> Vec<Seg> {
        board
            .tracks()
            .filter(|(_, t)| t.net == net)
            .map(|(id, t)| {
                let f = |q: crate::Point| (q.x as f64, q.y as f64);
                (t.layer, f(t.seg.a), f(t.seg.b), t.width as f64, id)
            })
            .collect()
    };
    let (ps, ns) = (segs(p), segs(n));
    let len = |s: &Seg| ((s.2.0 - s.1.0).powi(2) + (s.2.1 - s.1.1).powi(2)).sqrt();
    let total = ps.iter().map(len).sum::<f64>().max(ns.iter().map(len).sum::<f64>());
    // The pair's declared gap limits per layer (KiCad's diff_pair_gap min / max).
    let class = board
        .diff_pair_of(p)
        .and_then(|id| board.diff_pair(id).class)
        .map_or_else(|| board.rules.class(board.net(p).class), |c| board.rules.class(c));
    let eps = DRC_EPSILON as f64;
    // KiCad's measure: from P's side, every N segment on the layer whose projection
    // overlaps a P segment (and does not cross it) adds the length of its clipped part,
    // if the gap between the clipped parts is within the declared limits and nothing
    // else lies between them.
    let mut coupled = 0.0;
    for sp in &ps {
        let (a, b) = (sp.1, sp.2);
        let d = (b.0 - a.0, b.1 - a.1);
        let l2 = d.0 * d.0 + d.1 * d.1;
        if l2 <= 2.0 {
            continue;
        }
        let (gmin, gmax) = class.pair_gap_range(sp.0);
        let t = |q: (f64, f64)| ((q.0 - a.0) * d.0 + (q.1 - a.1) * d.1) / l2;
        let off = |q: (f64, f64)| ((q.0 - a.0) * d.1 - (q.1 - a.1) * d.0) / l2.sqrt();
        for sn in ns.iter().filter(|sn| sn.0 == sp.0) {
            let (c, e) = (sn.1, sn.2);
            if len(sn).powi(2) <= 2.0 || crosses(a, b, c, e) {
                continue;
            }
            // Parallel partners only (counting every angle matches KiCad's figures far worse).
            if (off(c) - off(e)).abs() > 1.0 {
                continue;
            }
            let (tc, te) = (t(c), t(e));
            if (te - tc).abs() < 1e-12 {
                continue;
            }
            let (lo, hi) = (tc.min(te).max(0.0), tc.max(te).min(1.0));
            if hi <= lo {
                continue;
            }
            let at = |u: f64, q0: (f64, f64), q1: (f64, f64)| (q0.0 + (q1.0 - q0.0) * u, q0.1 + (q1.1 - q0.1) * u);
            let (p0, p1) = (at(lo, a, b), at(hi, a, b));
            let s_of = |tt: f64| (tt - tc) / (te - tc);
            let (n0, n1) = (at(s_of(lo), c, e), at(s_of(hi), c, e));
            let (np, nn, dist) = nearest(p0, p1, n0, n1);
            let gap = dist - (sp.3 + sn.3) / 2.0;
            if gmin.is_some_and(|m| gap < m as f64 - eps) || gmax.is_some_and(|m| gap > m as f64 + eps) {
                continue;
            }
            // Nothing else between the legs (only the two tracks themselves, tracks and vias
            // touching the clipped ends, and pads either track leaves are exempt).
            let pt = |q: (f64, f64)| crate::Point::new(q.0.round() as Coord, q.1.round() as Coord);
            let probe = crate::Shape::track(pt(np), pt(nn), 0);
            let ends = [pt(p0), pt(p1), pt(n0), pt(n1)];
            let parents = [ItemRef::Track(sp.4), ItemRef::Track(sn.4)];
            let blocked = board.query_rect(sp.0, probe.bbox()).any(|it| {
                if !it.is_copper() || parents.contains(&it) {
                    return false;
                }
                let Some(shape) = board.item_shape(it, sp.0) else { return false };
                let touches = |q: crate::Point| shape.intersects(&crate::Shape::circle(q, 0));
                let exempt = match it {
                    ItemRef::Track(_) | ItemRef::Via(_) => ends.iter().any(|&q| touches(q)),
                    ItemRef::Pad(_) => {
                        let exits = |q0: (f64, f64), q1: (f64, f64)| touches(pt(q0)) != touches(pt(q1));
                        exits(sp.1, sp.2) || exits(c, e)
                    }
                    ItemRef::Keepout(_) => true,
                };
                !exempt && shape.intersects(&probe)
            });
            if !blocked {
                coupled += ((n1.0 - n0.0).powi(2) + (n1.1 - n0.1).powi(2)).sqrt();
            }
        }
    }
    ((total - coupled).max(0.0), total)
}

/// `true` if segments a→b and c→e cross or touch.
pub(super) fn crosses(a: (f64, f64), b: (f64, f64), c: (f64, f64), e: (f64, f64)) -> bool {
    let cross = |o: (f64, f64), p: (f64, f64), q: (f64, f64)| (p.0 - o.0) * (q.1 - o.1) - (p.1 - o.1) * (q.0 - o.0);
    let (d1, d2, d3, d4) = (cross(c, e, a), cross(c, e, b), cross(a, b, c), cross(a, b, e));
    if ((d1 > 0.0 && d2 < 0.0) || (d1 < 0.0 && d2 > 0.0)) && ((d3 > 0.0 && d4 < 0.0) || (d3 < 0.0 && d4 > 0.0)) {
        return true;
    }
    let on = |p: (f64, f64), q: (f64, f64), r: (f64, f64)| {
        r.0 >= p.0.min(q.0) && r.0 <= p.0.max(q.0) && r.1 >= p.1.min(q.1) && r.1 <= p.1.max(q.1)
    };
    (d1 == 0.0 && on(c, e, a)) || (d2 == 0.0 && on(c, e, b)) || (d3 == 0.0 && on(a, b, c)) || (d4 == 0.0 && on(a, b, e))
}

/// Nearest points of segments p0→p1 and n0→n1, and their distance.
pub(super) fn nearest(p0: (f64, f64), p1: (f64, f64), n0: (f64, f64), n1: (f64, f64)) -> ((f64, f64), (f64, f64), f64) {
    let onto = |q: (f64, f64), a: (f64, f64), b: (f64, f64)| {
        let d = (b.0 - a.0, b.1 - a.1);
        let l2 = d.0 * d.0 + d.1 * d.1;
        let u = if l2 > 0.0 { (((q.0 - a.0) * d.0 + (q.1 - a.1) * d.1) / l2).clamp(0.0, 1.0) } else { 0.0 };
        (a.0 + d.0 * u, a.1 + d.1 * u)
    };
    let dist = |x: (f64, f64), y: (f64, f64)| ((x.0 - y.0).powi(2) + (x.1 - y.1).powi(2)).sqrt();
    let cands = [(p0, onto(p0, n0, n1)), (p1, onto(p1, n0, n1)), (onto(n0, p0, p1), n0), (onto(n1, p0, p1), n1)];
    let (x, y) = cands.into_iter().min_by(|u, v| dist(u.0, u.1).total_cmp(&dist(v.0, v.1))).expect("four");
    (x, y, dist(x, y))
}

/// Pairs whose uncoupled length (KiCad's measure, [`uncoupled_length`]) exceeds their
/// whole-pair limit (twice the class's per-end `max_uncoupled_length`).
pub fn pair_uncoupled(board: &Board) -> Vec<Violation> {
    let mut out = Vec::new();
    for (_, pair) in board.diff_pairs() {
        let class = board.rules.class(pair.class.unwrap_or(board.net(pair.p).class));
        let Some(per_end) = class.max_uncoupled_length else { continue };
        let Some((tid, t)) = board.tracks().find(|(_, t)| t.net == pair.p) else { continue };
        let (unc, _) = uncoupled_length(board, pair.p, pair.n);
        let limit = 2 * per_end;
        if unc <= limit as f64 + DRC_EPSILON as f64 {
            continue;
        }
        out.push(Violation {
            kind: ViolationKind::PairUncoupled,
            layer: Some(t.layer),
            a: ItemRef::Track(tid),
            b: None,
            location: t.seg.a,
            required: limit,
            actual: unc / 1e6,
            message: format!("uncoupled length: {} {:.2} mm > {:.2} mm", pair.name, unc / 1e6, limit as f64 / 1e6),
        });
    }
    out
}

pub fn pair_via_counts(board: &Board) -> Vec<Violation> {
    let mut count: std::collections::HashMap<crate::ids::NetId, (usize, Option<crate::ids::ViaId>)> =
        Default::default();
    for (id, v) in board.vias() {
        let e = count.entry(v.net).or_default();
        e.0 += 1;
        e.1.get_or_insert(id);
    }
    let mut out = Vec::new();
    for (_, pair) in board.diff_pairs().filter(|(_, d)| point_to_point(board, d)) {
        let (p, n) = (count.get(&pair.p).copied().unwrap_or_default(), count.get(&pair.n).copied().unwrap_or_default());
        if p.0 == n.0 {
            continue;
        }
        let Some(via) = (if p.0 > n.0 { p.1 } else { n.1 }) else { continue };
        out.push(Violation {
            kind: ViolationKind::PairViaCount,
            layer: None,
            a: ItemRef::Via(via),
            b: None,
            location: board.via(via).position,
            required: 0,
            actual: p.0.abs_diff(n.0) as f64,
            message: format!(
                "pair via count: {} has {} via(s) on {} and {} on {}",
                pair.name,
                p.0,
                board.net(pair.p).name,
                n.0,
                board.net(pair.n).name
            ),
        });
    }
    out
}

/// Floor of the per-layer skew allowance (ps) when a pair's class gives a tighter one or
/// none: what a phase bump next to the mismatch corrects without trouble.
pub const LAYER_SKEW_FLOOR_PS: f64 = 1.0;

/// Pairs whose legs differ in delay on one layer: skew should be corrected near where it
/// arises and each layer segment matched separately, since a mismatch made up on another
/// layer leaves the signal unbalanced in between (Sierra Circuits, *High-Speed PCB Design
/// Guide* pp 36–37, 93; TI, *High-Speed Interface Layout Guidelines* p 6). The allowance
/// is the class's `intra_pair_skew_tolerance_ps`, at least `LAYER_SKEW_FLOOR_PS`. One
/// warning per pair, at its worst layer.
pub fn layer_skews(board: &Board) -> Vec<Violation> {
    use std::collections::HashMap;
    let st = board.stackup();
    let mut len: HashMap<(crate::ids::NetId, LayerId), (f64, Option<crate::ids::TrackId>)> = HashMap::new();
    for (id, t) in board.tracks() {
        let e = len.entry((t.net, t.layer)).or_default();
        e.0 += (t.seg.b - t.seg.a).length();
        e.1.get_or_insert(id);
    }
    let mut out = Vec::new();
    for (_, pair) in board.diff_pairs().filter(|(_, d)| point_to_point(board, d)) {
        let class = board.rules.class(pair.class.unwrap_or(board.net(pair.p).class));
        let limit = class.intra_pair_skew_tolerance_ps.unwrap_or(0.0).max(LAYER_SKEW_FLOOR_PS);
        let mut worst: Option<(f64, LayerId, crate::ids::TrackId)> = None;
        for l in st.all().iter() {
            let (p, n) = (
                len.get(&(pair.p, l)).copied().unwrap_or_default(),
                len.get(&(pair.n, l)).copied().unwrap_or_default(),
            );
            let Some(t) = (if p.0 >= n.0 { p.1 } else { n.1 }) else { continue };
            let skew = (p.0 - n.0) / crate::units::MM as f64 * st.layer(l).ps_per_mm();
            if skew.abs() > limit && worst.is_none_or(|w| skew.abs() > w.0.abs()) {
                worst = Some((skew, l, t));
            }
        }
        let Some((skew, l, t)) = worst else { continue };
        out.push(Violation {
            kind: ViolationKind::LayerSkew,
            layer: Some(l),
            a: ItemRef::Track(t),
            b: None,
            location: board.track(t).seg.a,
            required: 0,
            actual: skew.abs(),
            message: format!(
                "layer skew: {} legs differ by {:.1} ps on {} (allowed {:.1} ps per layer)",
                pair.name,
                skew.abs(),
                st.layer(l).name,
                limit
            ),
        });
    }
    out
}

/// Longest straight run of a net's tracks along a glass-weave axis (horizontal or
/// vertical) on one layer: collinear axis-aligned tracks that touch or overlap are one
/// run. Returns (length, layer, start).
pub fn longest_weave_run(board: &Board, net: crate::ids::NetId) -> Option<(Coord, LayerId, Point)> {
    // (layer, vertical, line coordinate) → intervals along the line.
    let mut lines: std::collections::BTreeMap<(u8, bool, Coord), Vec<(Coord, Coord)>> = Default::default();
    for (_, t) in board.tracks().filter(|(_, t)| t.net == net) {
        let (a, b) = (t.seg.a, t.seg.b);
        if a.y == b.y && a.x != b.x {
            lines.entry((t.layer.0, false, a.y)).or_default().push((a.x.min(b.x), a.x.max(b.x)));
        } else if a.x == b.x && a.y != b.y {
            lines.entry((t.layer.0, true, a.x)).or_default().push((a.y.min(b.y), a.y.max(b.y)));
        }
    }
    let mut best: Option<(Coord, LayerId, Point)> = None;
    for ((layer, vertical, c), mut iv) in lines {
        iv.sort_unstable();
        let mut run = iv[0];
        let mut close = |r: (Coord, Coord)| {
            if best.is_none_or(|b| r.1 - r.0 > b.0) {
                let at = if vertical { Point::new(c, r.0) } else { Point::new(r.0, c) };
                best = Some((r.1 - r.0, LayerId(layer), at));
            }
        };
        for &(lo, hi) in &iv[1..] {
            if lo <= run.1 {
                run.1 = run.1.max(hi);
            } else {
                close(run);
                run = (lo, hi);
            }
        }
        close(run);
    }
    best
}

/// Differential pairs whose class sets `max_weave_run` and that run straight along a
/// glass-weave axis (0° or 90°) for longer: one leg may then lie over glass bundles and
/// the other over resin (εr about 6 against 3), so the legs' velocities and the pair's
/// skew differ from board to board. Long pairs should run at 10–35° to the weave, zig-zag,
/// or the artwork be rotated on the panel (TI, *High-Speed Interface Layout Guidelines*
/// pp 3–5; Sierra Circuits, *High-Speed Material Design Guide* pp 6–7). Off with
/// `limits.weave_rotated`; 45° runs cross warp and fill alike and do not count. One warning
/// per pair, at its longest run.
pub fn weave_runs(board: &Board) -> Vec<Violation> {
    let mut out = Vec::new();
    if board.rules.limits.weave_rotated {
        return out;
    }
    for (_, pair) in board.diff_pairs() {
        let class = board.rules.class(pair.class.unwrap_or(board.net(pair.p).class));
        let Some(max) = class.max_weave_run else { continue };
        let worst = [pair.p, pair.n].into_iter().filter_map(|n| longest_weave_run(board, n)).max_by_key(|r| r.0);
        let Some((len, layer, at)) = worst.filter(|r| r.0 > max) else { continue };
        // A run is made of tracks, so the pair has one on that layer.
        let Some((track, _)) = board.tracks().find(|(_, t)| (t.net == pair.p || t.net == pair.n) && t.layer == layer)
        else {
            continue;
        };
        let a = ItemRef::Track(track);
        out.push(Violation {
            kind: ViolationKind::WeaveRun,
            layer: Some(layer),
            a,
            b: None,
            location: at,
            required: max,
            actual: len as f64,
            message: format!(
                "fibre weave: pair {} runs {:.1} mm straight along the weave on {} from ({:.3}, {:.3}) mm (limit {:.1} mm); angle it, zig-zag it, or have the panel rotated",
                pair.name,
                to_mm(len),
                board.stackup().layer(layer).name,
                to_mm(at.x),
                board.report_y(at.y),
                to_mm(max),
            ),
        });
    }
    out
}

/// Copper of other nets inside a differential pair (Sierra Circuits, *High-Speed PCB
/// Design Guide* pp 34, 90): wherever a P track and an N track run parallel at most two pair
/// pitches apart on one layer, the strip between their inner edges must hold no other
/// net's copper. One warning per pair and intruding net.
pub fn between_pair_legs(board: &Board) -> Vec<Violation> {
    let mut out = Vec::new();
    for (_, pair) in board.diff_pairs() {
        let class = board.rules.class(pair.class.unwrap_or(board.net(pair.p).class));
        let mut seen: Vec<crate::ids::NetId> = Vec::new();
        for (pid, pt) in board.tracks().filter(|(_, t)| t.net == pair.p) {
            let d = pt.seg.b - pt.seg.a;
            let len = (d.dot(d) as f64).sqrt();
            if len == 0.0 {
                continue;
            }
            let rule = class.rule(pt.layer);
            let pitch = (rule.trace_width + rule.diff_pair_gap.unwrap_or(rule.clearance)) as f64;
            let reach = (2.0 * pitch) as Coord;
            let bbox = Rect::new(pt.seg.a, pt.seg.b);
            let area = Rect::new(
                Point::new(bbox.min.x - reach, bbox.min.y - reach),
                Point::new(bbox.max.x + reach, bbox.max.y + reach),
            );
            for it in board.query_rect(pt.layer, area) {
                let ItemRef::Track(nid) = it else { continue };
                let nt = board.track(nid);
                let e = nt.seg.b - nt.seg.a;
                if nt.net != pair.n || nt.layer != pt.layer || e.dot(e) == 0 || d.cross(e) != 0 {
                    continue;
                }
                let centre = (d.cross(nt.seg.a - pt.seg.a) as f64) / len; // signed, left of P
                let inner = centre.abs() - (pt.width + nt.width) as f64 / 2.0;
                if centre.abs() > 2.0 * pitch || inner <= 0.0 {
                    continue;
                }
                let along = |p: Point| d.dot(p - pt.seg.a) as f64 / len;
                let (s0, s1) =
                    (along(nt.seg.a).min(along(nt.seg.b)).max(0.0), along(nt.seg.a).max(along(nt.seg.b)).min(len));
                // The strip's centre-line, pulled in by its half-width at both ends so its
                // round caps stay between the legs.
                let half = inner / 2.0;
                let (s0, s1) = (s0 + half, s1 - half);
                if s1 <= s0 {
                    continue;
                }
                // Midway between the legs' inner edges, on N's side of P (left normal of d).
                let mid_off = (pt.width as f64 / 2.0 + half) * centre.signum();
                let (ux, uy) = (d.x as f64 / len, d.y as f64 / len);
                let at = |s: f64| {
                    Point::new(
                        (pt.seg.a.x as f64 + ux * s - uy * mid_off).round() as Coord,
                        (pt.seg.a.y as f64 + uy * s + ux * mid_off).round() as Coord,
                    )
                };
                let strip = Shape::track(at(s0), at(s1), ((2.0 * half) as Coord - 2).max(0));
                for other in board.query_rect(pt.layer, strip.bbox()) {
                    let Some(net) = board.item_net(other) else { continue };
                    if net == pair.p || net == pair.n || seen.contains(&net) {
                        continue;
                    }
                    let Some(shape) = board.item_shape(other, pt.layer) else { continue };
                    if !strip.intersects(&shape) {
                        continue;
                    }
                    seen.push(net);
                    out.push(Violation {
                        kind: ViolationKind::BetweenPairLegs,
                        layer: Some(pt.layer),
                        a: ItemRef::Track(pid),
                        b: Some(other),
                        location: at((s0 + s1) / 2.0),
                        required: 0,
                        actual: 0.0,
                        message: format!(
                            "between pair legs: {} copper runs between the legs of {} on {}",
                            board.net(net).name,
                            pair.name,
                            board.stackup().layer(pt.layer).name
                        ),
                    });
                }
            }
        }
    }
    out
}

/// Fraction of the rise time a stub's delay may reach (Bogatin, *SI/PI Simplified* p 352:
/// about 1 inch per ns of rise time).
pub const STUB_RISE_FRACTION: f64 = 0.2;

/// Stubs of nets whose class gives a `rise_time_ps`: branches that leave the net's path at a
/// junction and end (at a pin, or nowhere) with a delay over `STUB_RISE_FRACTION` of the
/// rise time. The net's copper is a graph: track ends by point and layer, joined by vias and
/// pads, with tracks split where another track's end lands on them. At a junction the
/// branches that lead on to other junctions are the path; the two longest branches are the
/// path when fewer lead on; the rest are stubs. A daisy chain (pins on the path) has none.
/// Nets with copper areas are skipped.
pub fn topology_stubs(board: &Board) -> Vec<Violation> {
    let mut out = Vec::new();
    for (net_id, net) in board.nets() {
        let Some(rise) = board.rules.class(net.class).rise_time_ps else { continue };
        if !board.areas_of(net_id).is_empty() {
            continue;
        }
        let tracks: Vec<(crate::ids::TrackId, &crate::board::Track)> =
            board.tracks().filter(|(_, t)| t.net == net_id).collect();
        if tracks.len() < 2 {
            continue;
        }
        let g = stub_graph(board, net_id, &tracks);
        let limit = STUB_RISE_FRACTION * rise;
        let Some((delay, k)) = worst_stub(&g, limit) else { continue };
        let (_, _, _, id, at) = g.edges[k];
        out.push(Violation {
            kind: ViolationKind::TopologyStub,
            layer: Some(board.track(id).layer),
            a: ItemRef::Track(id),
            b: None,
            location: at,
            required: 0,
            actual: delay,
            message: format!(
                "stub: {} has a {:.0} ps branch off its path (limit {:.0} ps, 20 % of the {:.0} ps rise time); \
                 daisy-chain the pins instead",
                net.name, delay, limit, rise
            ),
        });
    }
    out
}

/// A net's copper as a graph for [`topology_stubs`]: track pieces (merged ends, delay in
/// ps, track, start point) and the adjacency on merged nodes.
struct StubGraph {
    edges: Vec<(usize, usize, f64, crate::ids::TrackId, Point)>,
    adj: Vec<Vec<(usize, f64, usize)>>,
}

/// The graph of one net's tracks: ends by point and layer, merged by vias and pads, tracks
/// split where another track's end lands on them.
fn stub_graph(
    board: &Board,
    net_id: crate::ids::NetId,
    tracks: &[(crate::ids::TrackId, &crate::board::Track)],
) -> StubGraph {
    use std::collections::HashMap;
    let st = board.stackup();
    // Nodes: (point, layer) keys merged by vias and pads (union-find).
    let mut key: HashMap<(Point, LayerId), usize> = HashMap::new();
    let mut parent: Vec<usize> = Vec::new();
    let mut node = |p: Point, l: LayerId, parent: &mut Vec<usize>| -> usize {
        *key.entry((p, l)).or_insert_with(|| {
            parent.push(parent.len());
            parent.len() - 1
        })
    };
    fn root(parent: &mut [usize], mut i: usize) -> usize {
        while parent[i] != i {
            parent[i] = parent[parent[i]];
            i = parent[i];
        }
        i
    }
    // Track pieces, split at other track ends lying on their interior.
    let mut edges: Vec<(usize, usize, f64, crate::ids::TrackId, Point)> = Vec::new();
    for &(id, t) in tracks {
        let mut cuts: Vec<Point> = vec![t.seg.a, t.seg.b];
        for &(oid, o) in tracks {
            if oid == id || o.layer != t.layer {
                continue;
            }
            for q in [o.seg.a, o.seg.b] {
                if q != t.seg.a && q != t.seg.b && t.seg.contains_point(q) {
                    cuts.push(q);
                }
            }
        }
        cuts.sort_by_key(|&q| (q - t.seg.a).norm2());
        cuts.dedup();
        for w in cuts.windows(2) {
            let (i, j) = (node(w[0], t.layer, &mut parent), node(w[1], t.layer, &mut parent));
            edges.push((i, j, st.segment_delay_ps(t.layer, w[0], w[1]), id, w[0]));
        }
    }
    let keys: Vec<((Point, LayerId), usize)> = key.iter().map(|(k, v)| (*k, *v)).collect();
    for (_, v) in board.vias().filter(|(_, v)| v.net == net_id) {
        let at: Vec<usize> =
            keys.iter().filter(|((p, l), _)| *p == v.position && v.layers.contains(*l)).map(|x| x.1).collect();
        for w in at.windows(2) {
            let (a, b) = (root(&mut parent, w[0]), root(&mut parent, w[1]));
            parent[a] = b;
        }
    }
    for (_, pad) in board.pads().filter(|(_, p)| p.net == Some(net_id)) {
        let at: Vec<usize> = keys
            .iter()
            .filter(|((p, l), _)| pad.shape_on(*l).is_some_and(|s| s.contains_point(*p)))
            .map(|x| x.1)
            .collect();
        for w in at.windows(2) {
            let (a, b) = (root(&mut parent, w[0]), root(&mut parent, w[1]));
            parent[a] = b;
        }
    }
    let n = parent.len();
    // Adjacency on merged nodes.
    let mut adj: Vec<Vec<(usize, f64, usize)>> = vec![Vec::new(); n];
    for (k, &(a, b, d, _, _)) in edges.iter().enumerate() {
        let (a, b) = (root(&mut parent, a), root(&mut parent, b));
        if a != b {
            adj[a].push((b, d, k));
            adj[b].push((a, d, k));
        }
    }
    StubGraph { edges, adj }
}

/// The longest stub over `limit` (ps): at each junction the branches that lead on to other
/// junctions are the path (the two longest leaves when fewer lead on); the rest are stubs.
/// Its delay and first edge.
fn worst_stub(g: &StubGraph, limit: f64) -> Option<(f64, usize)> {
    let n = g.adj.len();
    let mut worst: Option<(f64, usize)> = None;
    for j in 0..n {
        if g.adj[j].len() < 3 {
            continue;
        }
        // Walk each branch through degree-2 nodes; (delay, leaf, first edge).
        let mut branches: Vec<(f64, bool, usize)> = Vec::new();
        for &(next, d, k) in &g.adj[j] {
            let (mut at, mut delay, mut edge) = (next, d, k);
            let mut steps = 0;
            while g.adj[at].len() == 2 && at != j && steps < g.edges.len() {
                let &(nx, nd, nk) = g.adj[at].iter().find(|e| e.2 != edge).unwrap_or(&g.adj[at][0]);
                at = nx;
                delay += nd;
                edge = nk;
                steps += 1;
            }
            branches.push((delay, g.adj[at].len() == 1, k));
        }
        let through = branches.iter().filter(|b| !b.1).count();
        let mut leaves: Vec<(f64, usize)> = branches.iter().filter(|b| b.1).map(|b| (b.0, b.2)).collect();
        leaves.sort_by(|a, b| b.0.total_cmp(&a.0));
        // The longest leaves carry the path where fewer than two branches lead on.
        for &(delay, k) in leaves.iter().skip(2usize.saturating_sub(through)) {
            if delay > limit && worst.is_none_or(|w| delay > w.0) {
                worst = Some((delay, k));
            }
        }
    }
    worst
}

/// The longest track (nm) a net's class loss budget allows: what the budget leaves after
/// its fixed loss and the net's present vias, on the routable layer that loses least per
/// mm at the class's width there (so a route the budget can carry is never called too
/// long; `loss_budgets` judges the real layers). `None` without a budget.
pub fn loss_length_ceiling(board: &Board, net: crate::ids::NetId) -> Option<Coord> {
    let class = board.rules.class(board.net(net).class);
    let (budget, f) = (class.loss_budget_db?, class.loss_frequency_ghz?);
    let z0 = class.impedance.or(class.diff_impedance.map(|z| z / 2.0)).unwrap_or(crate::loss::DEFAULT_Z0);
    let st = board.stackup();
    let best = st
        .routable()
        .iter()
        .map(|l| crate::loss::db_per_mm(st, l, class.rule(l).trace_width, z0, f))
        .fold(f64::INFINITY, f64::min);
    if !best.is_finite() || best <= 0.0 {
        return None;
    }
    let vias = board.vias().filter(|(_, v)| v.net == net).count();
    let fixed = class.loss_fixed_db.unwrap_or(0.0) + vias as f64 * class.loss_per_via_db.unwrap_or(0.0);
    Some(((budget - fixed).max(0.0) / best * 1e6) as Coord)
}

/// Nets over their class's loss budget: the insertion loss of the net's tracks at the
/// class's `loss_frequency_ghz` (`crate::loss`: conductor and dielectric estimates per
/// layer, at each track's width and the class's impedance target, else 50 Ω; half the
/// differential target for pairs; copper roughness where the stackup gives it), plus the
/// class's `loss_fixed_db` (connectors, packages) and `loss_per_via_db` for each of the
/// net's vias (escape vias included). The length that would fit is what the budget leaves
/// after the fixed and via losses, at the net's own loss per mm.
pub fn loss_budgets(board: &Board) -> Vec<Violation> {
    let st = board.stackup();
    let mut out = Vec::new();
    for (net_id, net) in board.nets() {
        let class = board.rules.class(net.class);
        let (Some(budget), Some(f)) = (class.loss_budget_db, class.loss_frequency_ghz) else { continue };
        let z0 = class.impedance.or(class.diff_impedance.map(|z| z / 2.0)).unwrap_or(crate::loss::DEFAULT_Z0);
        let (mut db, mut mm) = (0.0, 0.0);
        let mut first = None;
        for (id, t) in board.tracks().filter(|(_, t)| t.net == net_id) {
            let len = (t.seg.b - t.seg.a).length() / 1e6;
            db += len * crate::loss::db_per_mm(st, t.layer, t.width, z0, f);
            mm += len;
            first.get_or_insert((id, t.seg.a));
        }
        let vias = board.vias().filter(|(_, v)| v.net == net_id).count();
        let fixed = class.loss_fixed_db.unwrap_or(0.0) + vias as f64 * class.loss_per_via_db.unwrap_or(0.0);
        let copper = db;
        db += fixed;
        let Some((id, at)) = first.filter(|_| db > budget) else { continue };
        let fits = if copper > 0.0 { mm * (budget - fixed).max(0.0) / copper } else { 0.0 };
        out.push(Violation {
            kind: ViolationKind::LossBudget,
            layer: None,
            a: ItemRef::Track(id),
            b: None,
            location: at,
            required: 0,
            actual: db,
            message: format!(
                "loss budget: {} loses {:.2} dB at {} GHz over {:.1} mm of track{} (budget {:.2} dB, about {:.0} mm)",
                net.name,
                db,
                f,
                mm,
                if fixed > 0.0 { format!(", {fixed:.2} dB of it fixed and in {vias} vias") } else { String::new() },
                budget,
                fits
            ),
        });
    }
    out
}

/// Nets whose class keeps an `edge_margin` with tracks inside it: one warning per net, with
/// the length of its tracks that come closer to the board edge than the margin (Ott, *EMC
/// Engineering* p 679; Russ, *Signal Integrity* p 167).
pub fn edge_margins(board: &Board) -> Vec<Violation> {
    let outline = board.outline();
    let mut out = Vec::new();
    for (net_id, net) in board.nets() {
        let Some(margin) = board.rules.class(net.class).edge_margin else { continue };
        let mut total = 0.0;
        let mut first: Option<(crate::ids::TrackId, Point, LayerId, f64)> = None;
        for (id, t) in board.tracks().filter(|(_, t)| t.net == net_id) {
            let shape = t.shape();
            let gap = outline.edges().map(|e| shape.gap(&Shape::track(e.a, e.b, 0))).fold(f64::INFINITY, f64::min);
            if gap < margin as f64 {
                total += (t.seg.b - t.seg.a).length();
                if first.is_none_or(|f| gap < f.3) {
                    first = Some((id, t.seg.a, t.layer, gap));
                }
            }
        }
        let Some((id, at, layer, gap)) = first else { continue };
        out.push(Violation {
            kind: ViolationKind::EdgeMargin,
            layer: Some(layer),
            a: ItemRef::Track(id),
            b: None,
            location: at,
            required: margin,
            actual: gap,
            message: format!(
                "edge margin: {} runs {:.2} mm within {:.2} mm of the board edge (closest {:.2} mm)",
                net.name,
                total / 1e6,
                to_mm(margin),
                gap / 1e6
            ),
        });
    }
    out
}

/// The parallel-run rule for `net`'s tracks on `layer`: (longest total run, widest
/// edge-to-edge gap that counts), both nm. A class's `max_parallel_length` and
/// `parallel_gap` when it sets them. Otherwise, for a class with a rise time, on an
/// outer (microstrip) layer only: runs within 2 widths edge to edge (Bogatin, *SI/PI
/// Simplified* pp 527–528) may total the length at which near-end crosstalk saturates,
/// t_r·v/2 (pp 516–518), past which only far-end crosstalk grows, and it grows on
/// microstrip alone (pp 534–535; Russ p 139). `None`: no rule.
pub fn parallel_rule(board: &Board, net: crate::ids::NetId, layer: LayerId) -> Option<(Coord, Coord)> {
    let class = board.rules.class(board.net(net).class);
    let st = board.stackup();
    if let (Some(len), Some(gap)) = (class.max_parallel_length, class.parallel_gap) {
        return Some((len, gap));
    }
    let rise = class.rise_time_ps?;
    if layer != st.top() && layer != st.bottom() {
        return None;
    }
    let w = class.rule(layer).trace_width.max(board.rules.limits.min_trace_width);
    let saturation_mm = rise / st.layer(layer).ps_per_mm() / 2.0;
    let len = class.max_parallel_length.unwrap_or((saturation_mm * 1e6).round() as Coord);
    Some((len, class.parallel_gap.unwrap_or(2 * w)))
}

/// Nets that share more than their [`parallel_rule`] length side by side with another
/// net: the sum, over the net's tracks, of the stretches where a parallel
/// track of the other net on the same layer lies within the rule's gap edge to edge.
/// Crosstalk between two traces grows with their coupled length (far-end on microstrip;
/// near-end until half a rise time of travel: Bogatin, *SI/PI Simplified* pp 516–518,
/// 534–535). A diff pair's partner is meant to couple and is not counted.
pub fn parallel_runs(board: &Board) -> Vec<Violation> {
    use std::collections::HashMap;
    let partner: HashMap<crate::ids::NetId, crate::ids::NetId> =
        board.diff_pairs().flat_map(|(_, p)| [(p.p, p.n), (p.n, p.p)]).collect();
    // (net, other) -> (total nm, longest single run nm, its tracks and place, broadside)
    type Run = (f64, f64, ItemRef, ItemRef, Point, LayerId, bool);
    let st = board.stackup();
    let routable = st.routable();
    // A track couples to the tracks beside it and, across one dielectric with no plane
    // between, to those above and below it (broadside): the layers' separation counts like
    // the lateral gap, so a thick core keeps the two sides of a board apart.
    let near_layers = |l: LayerId| -> Vec<LayerId> {
        let mut v = vec![l];
        for k in [l.0.checked_sub(1), l.0.checked_add(1)].into_iter().flatten() {
            if (k as usize) < st.len() && routable.contains(LayerId(k)) && routable.contains(l) {
                v.push(LayerId(k));
            }
        }
        v
    };
    let mut runs: HashMap<(crate::ids::NetId, crate::ids::NetId), Run> = HashMap::new();
    for (id, t) in board.tracks() {
        let Some((_, gap)) = parallel_rule(board, t.net, t.layer) else { continue };
        let d = t.seg.b - t.seg.a;
        let len = (d.dot(d) as f64).sqrt();
        if len == 0.0 {
            continue;
        }
        let bbox = Rect::new(t.seg.a, t.seg.b);
        let reach = gap + t.width / 2;
        let area = Rect::new(
            Point::new(bbox.min.x - reach, bbox.min.y - reach),
            Point::new(bbox.max.x + reach, bbox.max.y + reach),
        );
        for (l, it) in near_layers(t.layer).into_iter().flat_map(|l| board.query_rect(l, area).map(move |it| (l, it))) {
            let ItemRef::Track(o) = it else { continue };
            let ot = board.track(o);
            if ot.net == t.net || ot.layer != l || partner.get(&t.net) == Some(&ot.net) {
                continue;
            }
            let e = ot.seg.b - ot.seg.a;
            if e.dot(e) == 0 || d.cross(e) != 0 {
                continue; // not parallel
            }
            let centre = (d.cross(ot.seg.a - t.seg.a) as f64).abs() / len;
            let edge = (centre - (t.width + ot.width) as f64 / 2.0).max(0.0);
            let rise = (st.layer_z(l) - st.layer_z(t.layer)).abs() as f64;
            if edge.hypot(rise) > gap as f64 {
                continue;
            }
            let along = |p: Point| d.dot(p - t.seg.a) as f64 / len;
            let (s0, s1) = (along(ot.seg.a), along(ot.seg.b));
            let overlap = (s0.max(s1).min(len) - s0.min(s1).max(0.0)).max(0.0);
            if overlap <= 0.0 {
                continue;
            }
            let at = t.seg.a
                + Point::new(
                    (d.x as f64 * s0.min(s1).max(0.0) / len) as Coord,
                    (d.y as f64 * s0.min(s1).max(0.0) / len) as Coord,
                );
            let broadside = l != t.layer;
            let r = runs.entry((t.net, ot.net)).or_insert((0.0, 0.0, ItemRef::Track(id), it, at, t.layer, broadside));
            r.0 += overlap;
            if overlap > r.1 {
                *r = (r.0, overlap, ItemRef::Track(id), it, at, t.layer, broadside);
            }
        }
    }
    let mut keys: Vec<_> = runs.keys().copied().collect();
    keys.sort();
    let mut out = Vec::new();
    for (n, m) in keys {
        let (total, _, a, b, at, layer, broadside) = runs[&(n, m)];
        let limit = parallel_rule(board, n, layer).map_or(Coord::MAX, |r| r.0);
        // Both nets limited: one warning for the pair, from the stricter side.
        if let Some(&(back, _, _, _, _, back_layer, _)) = runs.get(&(m, n)) {
            let other = parallel_rule(board, m, back_layer).map_or(Coord::MAX, |r| r.0);
            if (other, m) < (limit, n) && back > other as f64 {
                continue;
            }
        }
        if total <= limit as f64 {
            continue;
        }
        out.push(Violation {
            kind: ViolationKind::ParallelRun,
            layer: Some(layer),
            a,
            b: Some(b),
            location: at,
            required: limit,
            actual: total,
            message: format!(
                "parallel run: {} runs {:.2} mm {} {} (limit {:.2} mm)",
                board.net(n).name,
                total / 1e6,
                if broadside { "over or under (broadside)" } else { "beside" },
                board.net(m).name,
                to_mm(limit)
            ),
        });
    }
    out
}
