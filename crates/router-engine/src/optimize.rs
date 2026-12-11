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
    let (corners_mitred, corners_kept) = mitre(board, &all, snap.max(1));
    let acute_fixed = fix_acute(board, &all, snap.max(1));
    OptimizeReport { corners_mitred, corners_kept, vias_removed, acute_fixed }
}
