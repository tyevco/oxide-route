//! Post-route optimisation (Phase 4): 45° mitres on 90° corners and removal of redundant
//! vias. Only `Unfixed` copper is touched; every change is clearance-checked.

use std::collections::HashMap;

use router_core::board::ProbeKind;
use router_core::ids::{ItemRef, NetId, TrackId, ViaId};
use router_core::units::Coord;
use router_core::{Board, FixedState, LayerId, NetKind, Point, Shape};

use crate::access::is_plane_net;
use crate::grid::{DIRS, dir_of};

/// What [`optimize`] changed.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct OptimizeReport {
    /// 90° corners replaced by 45° chamfers.
    pub corners_mitred: usize,
    /// 90° corners left square (no room for a chamfer).
    pub corners_kept: usize,
    /// Vias removed because the net uses only one layer at them.
    pub vias_removed: usize,
    /// Acute junctions (acid traps, `drc::acute_angles`) reshaped to 90° / 135°.
    pub acute_fixed: usize,
    /// Redundant tracks removed: ones closing a loop in a net's copper, and the stubs
    /// that left dangling.
    pub loop_tracks_removed: usize,
    /// Dangling router copper removed: track ends and vias that join nothing.
    pub dangling_removed: usize,
}

/// Removes `Unfixed` copper that joins nothing (KiCad `track_dangling` / `via_dangling`):
/// a track with an end touching no other copper of its net (track, T-join, pad, via or
/// copper area), and a via its net's copper reaches on at most one layer, repeated until
/// none is left. Locked copper is never touched. Per net it is transactional: kept only
/// if the net's islands (pours included) do not grow, since copper can also join by
/// overlap and through pours the test above does not see.
fn remove_dangling(board: &mut Board, nets: &[NetId]) -> usize {
    let measured = measured_nets(board);
    let mut removed = 0;
    for &net in nets {
        if loose_copper(board, net).is_some() {
            let mut scratch = board.clone();
            let n = strip_loose(&mut scratch, net);
            if islands_of(&scratch, net) <= islands_of(board, net) {
                *board = scratch;
                removed += n;
            }
        }
        if !measured.contains(&net) && board.diff_pair_of(net).is_none() {
            removed += remove_tee_stubs(board, net);
        }
    }
    removed
}

/// Short `Unfixed` segments with an end teed onto the middle of another track of their
/// net, removed when the net does not need them (a stub whose other end only crosses
/// copper, which the loop pass's graph does not see). Each attempt also removes what it
/// leaves dangling, and is kept only if the net's islands do not grow, judged both with
/// pours and on copper alone: a pour's fill is only modelled, and a tee whose only other
/// way is through it stays (the fill may not reach there).
fn remove_tee_stubs(board: &mut Board, net: NetId) -> usize {
    const SHORT: Coord = 1_000_000;
    let mut removed = 0;
    let candidates: Vec<TrackId> = board
        .tracks()
        .filter(|(_, t)| {
            t.net == net && t.fixed == FixedState::Unfixed && t.seg.a.dist2(t.seg.b) < (SHORT * SHORT) as i128
        })
        .filter(|(id, t)| {
            [t.seg.a, t.seg.b].into_iter().any(|p| {
                board.tracks().any(|(o, ot)| {
                    o != *id
                        && ot.net == net
                        && ot.layer == t.layer
                        && ot.seg.a != p
                        && ot.seg.b != p
                        && ot.seg.contains_point(p)
                })
            })
        })
        .map(|(id, _)| id)
        .collect();
    if candidates.is_empty() {
        return 0;
    }
    let mut islands = (islands_of(board, net), copper_islands_of(board, net));
    for id in candidates {
        if !board.contains_item(ItemRef::Track(id)) {
            continue;
        }
        let mut scratch = board.clone();
        scratch.remove_track(id);
        let n = 1 + strip_loose(&mut scratch, net);
        let after = (islands_of(&scratch, net), copper_islands_of(&scratch, net));
        if after.0 <= islands.0 && after.1 <= islands.1 {
            *board = scratch;
            islands = after;
            removed += n;
        }
    }
    removed
}

/// Removes [`loose_copper`] of `net` until none is left; returns how many items went.
fn strip_loose(board: &mut Board, net: NetId) -> usize {
    let mut n = 0;
    while let Some((tracks, vias)) = loose_copper(board, net) {
        n += tracks.len() + vias.len();
        for id in tracks {
            board.remove_track(id);
        }
        for id in vias {
            board.remove_via(id);
        }
    }
    n
}

/// How many islands `net`'s copper makes, pours included.
fn islands_of(board: &Board, net: NetId) -> usize {
    let items: Vec<ItemRef> = board
        .net(net)
        .pads
        .iter()
        .map(|&p| ItemRef::Pad(p))
        .chain(board.tracks().filter(|(_, t)| t.net == net).map(|(id, _)| ItemRef::Track(id)))
        .chain(board.vias().filter(|(_, v)| v.net == net).map(|(id, _)| ItemRef::Via(id)))
        .collect();
    router_core::connectivity::net_islands(board, &items).len()
}

/// How many islands `net`'s pads, tracks and vias make without zone pours.
fn copper_islands_of(board: &Board, net: NetId) -> usize {
    let items: Vec<ItemRef> = board
        .net(net)
        .pads
        .iter()
        .map(|&p| ItemRef::Pad(p))
        .chain(board.tracks().filter(|(_, t)| t.net == net).map(|(id, _)| ItemRef::Track(id)))
        .chain(board.vias().filter(|(_, v)| v.net == net).map(|(id, _)| ItemRef::Via(id)))
        .collect();
    router_core::connectivity::copper_islands(board, &items).len()
}

/// Nets whose length or delay is measured (match groups, length windows).
fn measured_nets(board: &Board) -> std::collections::HashSet<NetId> {
    board
        .match_groups
        .iter()
        .flat_map(|g| g.nets.iter().copied().chain(g.reference))
        .chain(board.length_windows.iter().flat_map(|w| w.nets.iter().copied()))
        .collect()
}

/// The `Unfixed` tracks and vias of `net` that join nothing (see [`remove_dangling`]),
/// or `None` if there are none.
fn loose_copper(board: &Board, net: NetId) -> Option<(Vec<TrackId>, Vec<ViaId>)> {
    let areas = board.areas_of(net);
    let tracks: Vec<(TrackId, &router_core::board::Track)> = board.tracks().filter(|(_, t)| t.net == net).collect();
    if !tracks.iter().any(|(_, t)| t.fixed == FixedState::Unfixed)
        && !board.vias().any(|(_, v)| v.net == net && v.fixed == FixedState::Unfixed)
    {
        return None;
    }
    let vias: Vec<(ViaId, &router_core::board::Via)> = board.vias().filter(|(_, v)| v.net == net).collect();
    let pads = &board.net(net).pads;
    // Copper of the net other than track `skip` at `p` on `l`.
    let joined = |l: LayerId, p: Point, skip: TrackId| {
        let dot = Shape::circle(p, 0);
        tracks.iter().any(|(id, o)| *id != skip && o.layer == l && o.shape().contains_point(p))
            || vias.iter().any(|(_, v)| v.shapes.iter().any(|(vl, s)| *vl == l && s.intersects(&dot)))
            || pads.iter().any(|&q| board.pad(q).shape_on(l).is_some_and(|s| s.intersects(&dot)))
            || areas.iter().any(|a| a.layer == l && a.contains(p))
    };
    let loose_tracks: Vec<TrackId> = tracks
        .iter()
        .filter(|(id, t)| {
            t.fixed == FixedState::Unfixed && [t.seg.a, t.seg.b].iter().any(|&p| !joined(t.layer, p, *id))
        })
        .map(|(id, _)| *id)
        .collect();
    // A via joins what reaches it, layer by layer: tracks on it, pads over it, areas
    // holding it.
    let loose_vias: Vec<ViaId> = vias
        .iter()
        .filter(|(_, v)| v.fixed == FixedState::Unfixed)
        .filter(|(_, v)| {
            v.shapes
                .iter()
                .filter(|(l, s)| {
                    tracks.iter().any(|(_, t)| t.layer == *l && t.shape().intersects(s))
                        || pads.iter().any(|&q| board.pad(q).shape_on(*l).is_some_and(|ps| ps.intersects(s)))
                        || areas.iter().any(|a| a.layer == *l && a.contains(v.position))
                })
                .count()
                <= 1
        })
        .map(|(id, _)| *id)
        .collect();
    (!loose_tracks.is_empty() || !loose_vias.is_empty()).then_some((loose_tracks, loose_vias))
}

/// Breaks loops in the router's copper. Two connections that leave one pad a fraction of
/// a millimetre apart and rejoin make a sliver loop whose corners are acid traps
/// (`drc::acute_angles`) and whose copper carries nothing. Per net, `Unfixed` tracks
/// join a spanning forest (longest first) over the net's copper, with pads, vias,
/// locked tracks and T-joins as connections; a track whose ends are already joined is
/// removed, then the stubs that leaves dangling. Not for nets whose length or delay is
/// measured (pairs, match groups, length windows): their copper is accounted for.
fn remove_loops(board: &mut Board, nets: &[NetId]) -> usize {
    let measured = measured_nets(board);
    let mut removed = 0;
    for &net in nets {
        if measured.contains(&net) || board.diff_pair_of(net).is_some() {
            continue;
        }
        let doomed = net_loops(board, net);
        if doomed.is_empty() {
            continue;
        }
        // Kept only if the net stays as connected as it was (ends can also touch by
        // overlap, which the graph does not see).
        let count = |b: &Board| {
            let items: Vec<ItemRef> = b
                .net(net)
                .pads
                .iter()
                .map(|&p| ItemRef::Pad(p))
                .chain(b.tracks().filter(|(_, t)| t.net == net).map(|(id, _)| ItemRef::Track(id)))
                .chain(b.vias().filter(|(_, v)| v.net == net).map(|(id, _)| ItemRef::Via(id)))
                .collect();
            router_core::connectivity::islands(b, &items).len()
        };
        let before = count(board);
        let saved: Vec<router_core::board::Track> = doomed.iter().filter_map(|&t| board.remove_track(t)).collect();
        if count(board) > before {
            for t in saved {
                let _ = board.add_track(t.net, t.layer, t.seg.a, t.seg.b, t.width, t.fixed);
            }
        } else {
            removed += saved.len();
        }
    }
    removed
}

/// The tracks [`remove_loops`] would remove from `net`.
fn net_loops(board: &Board, net: NetId) -> Vec<TrackId> {
    let tracks: Vec<(TrackId, router_core::board::Track)> =
        board.tracks().filter(|(_, t)| t.net == net).map(|(id, t)| (id, t.clone())).collect();
    if !tracks.iter().any(|(_, t)| t.fixed == FixedState::Unfixed) {
        return Vec::new();
    }
    // Nodes: (layer, point) ends; pads and vias are nodes of their own.
    #[derive(Clone, Copy, PartialEq, Eq, Hash)]
    enum Node {
        End(LayerId, Point),
        Pad(router_core::ids::PadId),
        Via(ViaId),
    }
    let mut ids: HashMap<Node, usize> = HashMap::new();
    let mut parent: Vec<usize> = Vec::new();
    let mut id = |n: Node, parent: &mut Vec<usize>| {
        *ids.entry(n).or_insert_with(|| {
            parent.push(parent.len());
            parent.len() - 1
        })
    };
    fn find(parent: &mut [usize], mut x: usize) -> usize {
        while parent[x] != x {
            parent[x] = parent[parent[x]];
            x = parent[x];
        }
        x
    }
    let pads: Vec<router_core::ids::PadId> = board.net(net).pads.clone();
    let vias: Vec<(ViaId, Point, router_core::LayerSet)> =
        board.vias().filter(|(_, v)| v.net == net).map(|(id, v)| (id, v.position, v.layers)).collect();
    // What an end point touches besides tracks.
    let anchors = |l: LayerId, p: Point| -> Vec<Node> {
        let mut out = Vec::new();
        for &pd in &pads {
            let pad = board.pad(pd);
            if pad.layers.contains(l) && pad.shape_on(l).is_some_and(|s| s.contains_point(p)) {
                out.push(Node::Pad(pd));
            }
        }
        for &(v, at, layers) in &vias {
            if at == p && layers.contains(l) {
                out.push(Node::Via(v));
            }
        }
        out
    };
    let mut ends: Vec<[usize; 2]> = Vec::new();
    let mut anchored: HashMap<(LayerId, Point), bool> = HashMap::new();
    for (_, t) in &tracks {
        let mut e = [0; 2];
        for (k, p) in [t.seg.a, t.seg.b].into_iter().enumerate() {
            e[k] = id(Node::End(t.layer, p), &mut parent);
            let an = anchors(t.layer, p);
            anchored.insert((t.layer, p), !an.is_empty());
            for n in an {
                let (x, y) = (find(&mut parent, e[k]), id(n, &mut parent));
                let y = find(&mut parent, y);
                parent[x] = y;
            }
        }
        ends.push(e);
    }
    // Kept for certain: locked tracks, and tracks another track ends on (a T-join).
    let mut keep: Vec<bool> = tracks.iter().map(|(_, t)| t.fixed != FixedState::Unfixed).collect();
    for (i, (_, t)) in tracks.iter().enumerate() {
        for (j, (_, o)) in tracks.iter().enumerate() {
            if i != j && o.layer == t.layer {
                for p in [o.seg.a, o.seg.b] {
                    if p != t.seg.a && p != t.seg.b && t.seg.contains_point(p) {
                        keep[i] = true;
                        let (x, y) = (
                            find(&mut parent, ends[j][if p == o.seg.a { 0 } else { 1 }]),
                            find(&mut parent, ends[i][0]),
                        );
                        parent[x] = y;
                    }
                }
            }
        }
    }
    let union = |parent: &mut Vec<usize>, a: usize, b: usize| -> bool {
        let (x, y) = (find(parent, a), find(parent, b));
        if x == y {
            return false;
        }
        parent[x] = y;
        true
    };
    for (i, e) in ends.iter().enumerate() {
        if keep[i] {
            union(&mut parent, e[0], e[1]);
        }
    }
    let mut order: Vec<usize> = (0..tracks.len()).filter(|&i| !keep[i]).collect();
    order.sort_by_key(|&i| std::cmp::Reverse(tracks[i].1.seg.a.dist2(tracks[i].1.seg.b)));
    let mut gone = vec![false; tracks.len()];
    for i in order {
        if !union(&mut parent, ends[i][0], ends[i][1]) {
            gone[i] = true;
        }
    }
    if !gone.iter().any(|&g| g) {
        return Vec::new();
    }
    // Stubs left dangling: an unanchored end no other remaining track touches.
    loop {
        let mut degree: HashMap<(LayerId, Point), usize> = HashMap::new();
        for (i, (_, t)) in tracks.iter().enumerate() {
            if !gone[i] {
                *degree.entry((t.layer, t.seg.a)).or_default() += 1;
                *degree.entry((t.layer, t.seg.b)).or_default() += 1;
            }
        }
        let tee = |l: LayerId, p: Point| {
            tracks
                .iter()
                .enumerate()
                .any(|(j, (_, o))| !gone[j] && o.layer == l && o.seg.contains_point(p) && o.seg.a != p && o.seg.b != p)
        };
        // Only ends a removed track left bare (a track ending in a pour is deliberate).
        let bared: std::collections::HashSet<(LayerId, Point)> = tracks
            .iter()
            .enumerate()
            .filter(|&(i, _)| gone[i])
            .flat_map(|(_, (_, t))| [(t.layer, t.seg.a), (t.layer, t.seg.b)])
            .collect();
        let loose: Vec<usize> = tracks
            .iter()
            .enumerate()
            .filter(|&(i, (_, t))| {
                !gone[i]
                    && !keep[i]
                    && [t.seg.a, t.seg.b].into_iter().any(|p| {
                        bared.contains(&(t.layer, p))
                            && degree[&(t.layer, p)] == 1
                            && !anchored[&(t.layer, p)]
                            && !tee(t.layer, p)
                    })
            })
            .map(|(i, _)| i)
            .collect();
        let changed = !loose.is_empty();
        for i in loose {
            gone[i] = true;
        }
        if !changed {
            break;
        }
    }
    tracks.iter().enumerate().filter(|&(i, _)| gone[i]).map(|(_, (tid, _))| *tid).collect()
}

/// Removes vias of `nets` that connect copper on at most one layer (never ground or plane
/// nets, whose lone vias are deliberate stitching / plane drops).
fn remove_redundant_vias(board: &mut Board, nets: &[NetId]) -> usize {
    let mut touch: HashMap<(NetId, Point), Vec<LayerId>> = HashMap::new();
    for (_, t) in board.tracks() {
        touch.entry((t.net, t.seg.a)).or_default().push(t.layer);
        touch.entry((t.net, t.seg.b)).or_default().push(t.layer);
    }
    let doomed: Vec<ViaId> = board
        .vias()
        .filter(|(_, v)| v.fixed == FixedState::Unfixed && nets.contains(&v.net))
        .filter(|(_, v)| board.net(v.net).kind != NetKind::Ground && !is_plane_net(board, v.net))
        .filter(|(_, v)| {
            let mut layers = touch.get(&(v.net, v.position)).cloned().unwrap_or_default();
            for &p in &board.net(v.net).pads {
                let pad = board.pad(p);
                layers.extend(
                    pad.layers.iter().filter(|&l| pad.shape_on(l).is_some_and(|s| s.contains_point(v.position))),
                );
            }
            layers.sort_by_key(|l| l.0);
            layers.dedup();
            layers.len() <= 1
        })
        .map(|(id, _)| id)
        .collect();
    for &v in &doomed {
        board.remove_via(v);
    }
    doomed.len()
}

/// Step vector of a track leaving `corner`.
fn away(corner: Point, other: Point) -> Option<Point> {
    let (dx, dy) = DIRS[dir_of(other - corner)?];
    Some(Point::new(dx, dy))
}

/// Chamfers 90° corners between two unfixed tracks of the same net, layer and width.
fn mitre(board: &mut Board, nets: &[NetId], snap: Coord) -> (usize, usize) {
    let mut ends: HashMap<(NetId, LayerId, Point), Vec<TrackId>> = HashMap::new();
    for (id, t) in board.tracks() {
        if nets.contains(&t.net) {
            ends.entry((t.net, t.layer, t.seg.a)).or_default().push(id);
            ends.entry((t.net, t.layer, t.seg.b)).or_default().push(id);
        }
    }
    let mut corners: Vec<(Point, TrackId, TrackId)> = ends
        .iter()
        .filter(|(_, ids)| ids.len() == 2)
        .map(|(&(_, _, p), ids)| (p, ids[0].min(ids[1]), ids[0].max(ids[1])))
        .collect();
    corners.sort_by_key(|&(p, a, b)| (a, b, p.x, p.y));
    let vias: Vec<(NetId, Point)> = board.vias().map(|(_, v)| (v.net, v.position)).collect();
    let (mut done, mut kept) = (0, 0);
    for (v, ta, tb) in corners {
        let (Some(a), Some(b)) = (board.get_track(ta).cloned(), board.get_track(tb).cloned()) else { continue };
        if a.fixed != FixedState::Unfixed || b.fixed != FixedState::Unfixed || a.width != b.width {
            continue;
        }
        if vias.contains(&(a.net, v))
            || board
                .net(a.net)
                .pads
                .iter()
                .any(|&p| board.pad(p).shape_on(a.layer).is_some_and(|s| s.contains_point(v)))
        {
            continue;
        }
        let far_a = if a.seg.a == v { a.seg.b } else { a.seg.a };
        let far_b = if b.seg.a == v { b.seg.b } else { b.seg.a };
        let (Some(ua), Some(ub)) = (away(v, far_a), away(v, far_b)) else { continue };
        if ua.x * ub.x + ua.y * ub.y != 0 {
            continue; // not a right angle
        }
        // Chamfer length in direction steps (a diagonal step is √2 long), up to 3 widths and
        // under half of either track, on the output grid.
        let steps_a = (far_a - v).x.abs().max((far_a - v).y.abs());
        let steps_b = (far_b - v).x.abs().max((far_b - v).y.abs());
        let mut c = (3 * a.width).min(steps_a * 9 / 20).min(steps_b * 9 / 20) / snap * snap;
        let mut placed = false;
        while c >= (a.width / 2).max(snap) {
            let (pa, pb) = (v + ua * c, v + ub * c);
            let shape = Shape::track(pa, pb, a.width);
            let blocked = board
                .clearance_conflicts(&shape, a.layer, Some(a.net), ProbeKind::Track)
                .into_iter()
                .any(|it| it != ItemRef::Track(ta) && it != ItemRef::Track(tb));
            if !blocked {
                board.remove_track(ta);
                board.remove_track(tb);
                let _ = board.add_track(a.net, a.layer, far_a, pa, a.width, FixedState::Unfixed);
                let _ = board.add_track(a.net, a.layer, pa, pb, a.width, FixedState::Unfixed);
                let _ = board.add_track(a.net, a.layer, pb, far_b, a.width, FixedState::Unfixed);
                placed = true;
                break;
            }
            c = c / 2 / snap * snap;
        }
        if placed { done += 1 } else { kept += 1 }
    }
    (done, kept)
}

/// Reshapes acute (45°) junctions of unfixed tracks so no angle under 90° is left:
/// * a corner between an axis-aligned and a diagonal track is cut by a chord square to the
///   axis-aligned one (angles 90° and 135°);
/// * a track ending at 45° on another (a T-join) is bent to arrive square to it (the joint
///   at 90°, the bend at 135°).
///
/// Differential-pair nets are left alone: their legs are phase-matched to the picosecond.
/// Every new piece is clearance-checked against everything but the tracks it replaces.
fn fix_acute(board: &mut Board, nets: &[NetId], snap: Coord) -> usize {
    let pair_nets: Vec<NetId> = board.diff_pairs().flat_map(|(_, p)| [p.p, p.n]).collect();
    let warnings = router_core::drc::acute_angles(board);
    let mut fixed = 0;
    for w in warnings {
        let (ItemRef::Track(ta), Some(ItemRef::Track(tb))) = (w.a, w.b) else { continue };
        let (Some(a), Some(b)) = (board.get_track(ta).cloned(), board.get_track(tb).cloned()) else { continue };
        let v = w.location;
        if !nets.contains(&a.net) || pair_nets.contains(&a.net) || a.layer != b.layer {
            continue;
        }
        let end_a = a.seg.a == v || a.seg.b == v;
        let end_b = b.seg.a == v || b.seg.b == v;
        let (layer, net) = (a.layer, a.net);
        let clear = |board: &Board, from: Point, to: Point, width: Coord, ids: &[TrackId]| {
            board
                .clearance_conflicts(&Shape::track(from, to, width), layer, Some(net), ProbeKind::Track)
                .iter()
                .all(|it| matches!(it, ItemRef::Track(t) if ids.contains(t)))
        };
        let steps = |d: Point| d.x.abs().max(d.y.abs());
        let movable = |t: &router_core::board::Track| t.fixed == FixedState::Unfixed;
        // Copper of the net at `v` besides the two tracks (a third track, a zone): a chord
        // would cut it off, so only a lone pair of tracks is cut.
        let others = board.query_rect(layer, router_core::Rect::from_center(v, 1, 1)).any(|it| {
            it != ItemRef::Track(ta)
                && it != ItemRef::Track(tb)
                && board.item_net(it) == Some(net)
                && board.item_shape(it, layer).is_some_and(|sh| sh.intersects(&Shape::circle(v, 0)))
        }) || board.zones().any(|(_, z)| z.net == net && z.layer == layer && z.outline.contains(v));
        if end_a && end_b && !others && movable(&a) && movable(&b) && a.width == b.width {
            // Corner of two movable tracks.
            let far_a = if a.seg.a == v { a.seg.b } else { a.seg.a };
            let far_b = if b.seg.a == v { b.seg.b } else { b.seg.a };
            let (Some(ua), Some(ub)) = (away(v, far_a), away(v, far_b)) else { continue };
            let room = steps(far_a - v).min(steps(far_b - v)) - snap;
            let mut c = (2 * a.width).min(room) / snap * snap;
            while c >= (a.width / 2).max(snap) {
                let (pa, pb) = (v + ua * c, v + ub * c);
                if clear(board, pa, pb, a.width, &[ta, tb]) {
                    board.remove_track(ta);
                    board.remove_track(tb);
                    let _ = board.add_track(a.net, a.layer, far_a, pa, a.width, FixedState::Unfixed);
                    let _ = board.add_track(a.net, a.layer, pa, pb, a.width, FixedState::Unfixed);
                    let _ = board.add_track(a.net, a.layer, pb, far_b, a.width, FixedState::Unfixed);
                    fixed += 1;
                    break;
                }
                c = c / 2 / snap * snap;
            }
        } else if (end_a && movable(&a)) || (end_b && movable(&b)) {
            // T-join (`stub` ends on `host`'s interior), or a corner with one leg locked:
            // the movable `stub` is bent to meet `host` square, short of a locked end.
            let ((ts, stub), host) = if end_a && movable(&a) { ((ta, a), b) } else { ((tb, b), a) };
            let far = if stub.seg.a == v { stub.seg.b } else { stub.seg.a };
            let Some(us) = away(v, far) else { continue };
            // The host direction the stub makes 45° with.
            let Some(h) = [host.seg.a, host.seg.b].into_iter().filter_map(|e| away(v, e)).find(|h| h.dot(us) > 0)
            else {
                continue;
            };
            let host_end = if away(v, host.seg.a) == Some(h) { host.seg.a } else { host.seg.b };
            let diag_stub = us.x != 0 && us.y != 0;
            let mut c = (2 * stub.width).min(steps(far - v) - snap) / (2 * snap) * (2 * snap);
            while c >= (stub.width / 2).max(2 * snap) {
                let ps = v + us * c;
                // Square onto the host: straight across for a diagonal stub on an axis-aligned
                // host, half-way back along the diagonal otherwise.
                let q = if diag_stub { v + h * c } else { v + h * (c / 2) };
                if steps(q - v) < steps(host_end - v) && clear(board, ps, q, stub.width, &[ts]) {
                    board.remove_track(ts);
                    let _ = board.add_track(stub.net, stub.layer, far, ps, stub.width, FixedState::Unfixed);
                    let _ = board.add_track(stub.net, stub.layer, ps, q, stub.width, FixedState::Unfixed);
                    fixed += 1;
                    break;
                }
                c = c / 2 / (2 * snap) * (2 * snap);
            }
        }
    }
    fixed
}

/// Mitres 90° corners and removes redundant vias on `nets` (all nets when `None`).
/// Computed points stay on the `snap` grid.
pub fn optimize(board: &mut Board, nets: Option<&[NetId]>, snap: Coord) -> OptimizeReport {
    let all: Vec<NetId> = match nets {
        Some(n) => n.to_vec(),
        None => board.nets().map(|(id, _)| id).collect(),
    };
    let vias_removed = remove_redundant_vias(board, &all);
    // After the via pass: a loop's removal can leave a via with track ends on one layer
    // that still joins copper by overlap, which that pass would take for redundant.
    let loop_tracks_removed = remove_loops(board, &all);
    let (corners_mitred, corners_kept) = mitre(board, &all, snap.max(1));
    let acute_fixed = fix_acute(board, &all, snap.max(1));
    let dangling_removed = remove_dangling(board, &all);
    OptimizeReport { corners_mitred, corners_kept, vias_removed, acute_fixed, loop_tracks_removed, dangling_removed }
}
