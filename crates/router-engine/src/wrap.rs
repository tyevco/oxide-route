//! Ground drops off supply pour edges (`PourEdgeWrap`, the board checker's
//! `POUR_EDGE_WRAP`): a ground via the router dropped from a pad inside, or just beside,
//! another net's zone makes that pour's edge wrap round it. [`slide_wrapped_drops`] moves
//! such a drop along a straight octilinear stub from its pad to the nearest site clear of
//! every non-ground zone outline (and its wrap margin), where one is legal, keeping a move
//! only if the whole board's DRC is no worse in any kind and its `PourEdgeWrap` count
//! drops.

use std::collections::BTreeMap;

use router_core::board::{FixedState, Via};
use router_core::drc::{self, layout};
use router_core::ids::{ItemRef, NetId, TrackId, ViaId};
use router_core::{Board, LayerId, NetKind, Point, Rect, Shape};

/// Stub lengths tried from the pad (nm): from 0.4 mm to [`MAX_SLIDE`] in 0.2 mm steps.
const SLIDE_STEP: i64 = 200_000;
/// Longest stub a slid drop may get (nm).
const MAX_SLIDE: i64 = 2_000_000;
/// Whole-board DRC runs the pass may spend (each judges one candidate move).
const MAX_JUDGED: usize = 60;

/// A router drop: an `Unfixed` ground via joined on one layer only, by a chain of
/// `Unfixed` tracks from a pad of its net (none when the via sits in the pad).
pub(crate) struct Drop {
    pub(crate) via: ViaId,
    pub(crate) layer: LayerId,
    /// Where the stub leaves the pad (the via's position when it sits in the pad).
    pub(crate) anchor: Point,
    pub(crate) tracks: Vec<TrackId>,
    width: i64,
}

/// Warnings and violations by kind, as `bench` counts them.
fn kinds(b: &Board) -> BTreeMap<String, usize> {
    let r = drc::judge(b);
    let mut out = BTreeMap::new();
    for v in
        r.violations.iter().map(|v| format!("E{:?}", v.kind)).chain(crate::judged(&r).map(|v| format!("{:?}", v.kind)))
    {
        *out.entry(v).or_insert(0) += 1;
    }
    out
}

/// Moves router ground drops of `nets` out of other nets' zones and their wrap margin
/// (see the module doc); the number moved. Only `Unfixed` copper moves.
pub(crate) fn slide_wrapped_drops(board: &mut Board, nets: &[NetId], snap: i64) -> usize {
    let snap = snap.max(1);
    let outlines: Vec<(router_core::Polygon, Rect)> =
        layout::wrap_outlines(board).into_iter().map(|(o, r)| (o.clone(), r)).collect();
    if outlines.is_empty() {
        return 0;
    }
    let outline_refs: Vec<(&router_core::Polygon, Rect)> = outlines.iter().map(|(o, r)| (o, *r)).collect();
    let ground: Vec<NetId> = nets.iter().copied().filter(|&n| board.net(n).kind == NetKind::Ground).collect();
    let drops: Vec<Drop> = board
        .vias()
        .filter(|(_, v)| ground.contains(&v.net))
        .map(|(id, _)| id)
        .collect::<Vec<_>>()
        .into_iter()
        .filter_map(|v| drop_of(board, v))
        .filter(|d| {
            let v = board.via(d.via);
            layout::wraps_outline(&outline_refs, v.position, layout::padstack_radius(board, v.padstack))
        })
        .collect();
    if drops.is_empty() {
        return 0;
    }
    let started = std::time::Instant::now();
    let clear = |p: Point, r: i64| !layout::wraps_outline(&outline_refs, p, r);
    let wrap = |k: &BTreeMap<String, usize>| k.get("PourEdgeWrap").copied().unwrap_or(0);
    let better = |after: &BTreeMap<String, usize>, now: &BTreeMap<String, usize>| {
        wrap(after) < wrap(now)
            && !after.iter().any(|(k, &n)| k != "PourEdgeWrap" && n > now.get(k).copied().unwrap_or(0))
    };
    let still = |b: &Board, d: &Drop| {
        b.contains_item(ItemRef::Via(d.via)) && d.tracks.iter().all(|&t| b.contains_item(ItemRef::Track(t)))
    };
    // Connectivity of the ground nets (pours included, and without them): a move never
    // splits one (DRC does not count islands).
    let islands = |b: &Board| -> Vec<(usize, usize)> {
        ground.iter().map(|&n| (crate::optimize::islands_of(b, n), crate::optimize::copper_islands_of(b, n))).collect()
    };
    let kept =
        |after: &[(usize, usize)], now: &[(usize, usize)]| after.iter().zip(now).all(|(a, n)| a.0 <= n.0 && a.1 <= n.1);
    let mut current = kinds(board);
    let mut joined = islands(board);
    // Every move the local judges pass, made one after another, judged whole: one DRC
    // when they are all good.
    let mut batch = board.clone();
    let mut batched = 0;
    for d in &drops {
        if still(&batch, d)
            && let Some(copy) = candidate(&batch, d, &clear, snap, 0)
        {
            batch = copy;
            batched += 1;
        }
    }
    let mut judged = 1;
    let mut moved = 0;
    if batched > 0 {
        judged += 1;
        let after = kinds(&batch);
        if better(&after, &current) && kept(&islands(&batch), &joined) {
            *board = batch;
            moved = batched;
        } else {
            // One by one.
            for d in &drops {
                if judged >= MAX_JUDGED {
                    break;
                }
                if !still(board, d) {
                    continue;
                }
                let Some(copy) = candidate(board, d, &clear, snap, 0) else { continue };
                judged += 1;
                let after = kinds(&copy);
                if !better(&after, &current) {
                    continue;
                }
                let split = islands(&copy);
                if kept(&split, &joined) {
                    *board = copy;
                    current = after;
                    joined = split;
                    moved += 1;
                }
            }
        }
    }
    tracing::info!(
        phase = "optimize",
        drops = drops.len(),
        moved,
        judged,
        elapsed_ms = started.elapsed().as_secs_f64() * 1e3,
        "ground drops slid off supply pour edges"
    );
    moved
}

/// `via` as a [`Drop`], if it is one.
pub(crate) fn drop_of(board: &Board, via: ViaId) -> Option<Drop> {
    let v = board.via(via);
    if v.fixed != FixedState::Unfixed {
        return None;
    }
    let net = v.net;
    // Track ends at the via, over all its layers.
    let mut ends: Vec<(LayerId, TrackId)> = Vec::new();
    for l in v.layers.iter() {
        ends.extend(track_ends(board, net, l, v.position).into_iter().map(|t| (l, t)));
    }
    match ends[..] {
        [] => {
            // In a pad of its net: the pad's layer the via spans.
            let l = v.layers.iter().find(|&l| own_pad_at(board, net, l, v.position))?;
            let width = board.rules.class(board.net(net).class).rule(l).trace_width;
            Some(Drop { via, layer: l, anchor: v.position, tracks: Vec::new(), width })
        }
        [(l, first)] => {
            // A via standing in a pad of its net with a track leaving it is that pad's
            // link to the track too: moving it (and the track) would cut the pad off.
            if v.layers.iter().any(|k| own_pad_at(board, net, k, v.position)) {
                return None;
            }
            // Walk the chain to a pad: each joint a plain two-track point.
            let mut tracks = vec![first];
            let mut at = v.position;
            let mut t = first;
            loop {
                let tr = board.track(t);
                if tr.fixed != FixedState::Unfixed || tr.layer != l {
                    return None;
                }
                let next = if tr.seg.a == at { tr.seg.b } else { tr.seg.a };
                if own_pad_at(board, net, l, next) {
                    let width = tracks.iter().map(|&k| board.track(k).width).max()?;
                    return Some(Drop { via, layer: l, anchor: next, tracks, width });
                }
                let others: Vec<TrackId> = track_ends(board, net, l, next).into_iter().filter(|&k| k != t).collect();
                if others.len() != 1 || tracks.len() > 8 || vias_at(board, net, next) {
                    return None;
                }
                at = next;
                t = others[0];
                tracks.push(t);
            }
        }
        _ => None,
    }
}

/// Tracks of `net` on `layer` with an end at `p`.
pub(crate) fn track_ends(board: &Board, net: NetId, layer: LayerId, p: Point) -> Vec<TrackId> {
    board
        .query_rect(layer, Rect::from_center(p, 1, 1))
        .filter_map(|it| match it {
            ItemRef::Track(t) => {
                let tr = board.track(t);
                (tr.net == net && (tr.seg.a == p || tr.seg.b == p)).then_some(t)
            }
            _ => None,
        })
        .collect()
}

/// `true` if a pad of `net` on `layer` covers `p`.
pub(crate) fn own_pad_at(board: &Board, net: NetId, layer: LayerId, p: Point) -> bool {
    board.query_rect(layer, Rect::from_center(p, 1, 1)).any(|it| {
        matches!(it, ItemRef::Pad(id) if board.pad(id).net == Some(net))
            && board.item_shape(it, layer).is_some_and(|s| s.contains_point(p))
    })
}

/// `true` if a via of `net` stands at `p`.
fn vias_at(board: &Board, net: NetId, p: Point) -> bool {
    board.vias().any(|(_, v)| v.net == net && v.position == p)
}

/// Whether via `v` may stand at `site` on `base` (which it is off) as far as clearances, holes
/// and the edge go, and not in a pad of its net.
pub(crate) fn fits(base: &Board, v: &Via, site: Point) -> bool {
    let r = layout::padstack_radius(base, v.padstack);
    let drill = v.drill.unwrap_or(0);
    base.edge_ok(site, r + base.edge_clearance_over(v.layers))
        && v.shapes.iter().all(|(l, s)| {
            let sh: Shape = s.translated(site - v.position);
            base.clearance_conflicts(&sh, *l, Some(v.net), router_core::board::ProbeKind::Via).is_empty()
                && !own_pad_at(base, v.net, *l, site)
        })
        && base.hole_conflicts(site, drill, v.layers, None).is_empty()
        && v.layers.iter().all(|l| base.hole_copper_conflicts(site, drill, l, Some(v.net)).is_empty())
}

/// `v` (off `board`) put back at `site`.
pub(crate) fn put(board: &mut Board, v: &Via, site: Point) -> Option<ViaId> {
    let span = (v.layers.iter().next()?, v.layers.iter().last()?);
    let nv = board.add_via(v.net, site, v.padstack, Some(span), FixedState::Unfixed).ok()?;
    for l in v.pads_removed.iter() {
        board.remove_via_pad(nv, l);
    }
    Some(nv)
}

/// The board with `d` moved to the nearest legal site `clear` accepts (the via's centre and
/// pad radius), or the one after `skip` nearer: a via of the same padstack and span, a
/// straight octilinear stub from the anchor.
pub(crate) fn candidate(
    board: &Board,
    d: &Drop,
    clear: &dyn Fn(Point, i64) -> bool,
    snap: i64,
    mut skip: usize,
) -> Option<Board> {
    let v = board.via(d.via).clone();
    let r = layout::padstack_radius(board, v.padstack);
    let mut base = board.clone();
    base.remove_via(d.via);
    for &t in &d.tracks {
        base.remove_track(t);
    }
    // Areas of the net the old via reached: the new one must reach them too.
    let areas: Vec<_> =
        base.copper_areas().into_iter().filter(|a| a.net == v.net && v.layers.contains(a.layer)).collect();
    let reached: Vec<usize> = (0..areas.len()).filter(|&k| areas[k].contains(v.position)).collect();
    // Pours of other nets on the stub's layer near the change, by pieces.
    let pieces = |b: &Board, near: Rect| -> Vec<usize> {
        b.copper_areas()
            .into_iter()
            .filter(|a| a.layer == d.layer && a.net != v.net && a.zone.is_some() && a.outline.bbox().intersects(&near))
            .map(|a| router_core::fill::Fill::of(b, &a).pieces())
            .collect()
    };
    let mut sites: Vec<Point> = Vec::new();
    let mut len = 2 * SLIDE_STEP;
    while len <= MAX_SLIDE {
        let s = (len / snap).max(1) * snap;
        let diag = ((len as f64 / std::f64::consts::SQRT_2) as i64 / snap).max(1) * snap;
        for (dx, dy) in [(s, 0), (-s, 0), (0, s), (0, -s), (diag, diag), (-diag, diag), (diag, -diag), (-diag, -diag)] {
            sites.push(d.anchor + Point::new(dx, dy));
        }
        len += SLIDE_STEP;
    }
    for site in sites {
        if !clear(site, r) || !reached.iter().all(|&k| areas[k].contains(site)) || !fits(&base, &v, site) {
            continue;
        }
        let mut copy = base.clone();
        if put(&mut copy, &v, site).is_none() {
            continue;
        }
        if site != d.anchor {
            if !layout::route_legal(&copy, v.net, d.layer, d.width, &[], &[d.anchor, site]) {
                continue;
            }
            if copy.add_track(v.net, d.layer, d.anchor, site, d.width, FixedState::Unfixed).is_err() {
                continue;
            }
        }
        let near = Rect::new(
            Point::new(d.anchor.x.min(site.x).min(v.position.x), d.anchor.y.min(site.y).min(v.position.y)),
            Point::new(d.anchor.x.max(site.x).max(v.position.x), d.anchor.y.max(site.y).max(v.position.y)),
        )
        .inflate(1_000_000);
        let before = pieces(board, near);
        if pieces(&copy, near).iter().zip(&before).any(|(a, b)| a > b) {
            continue;
        }
        if skip > 0 {
            skip -= 1;
            continue;
        }
        return Some(copy);
    }
    None
}
