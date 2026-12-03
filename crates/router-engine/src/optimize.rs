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

/// Mitres 90° corners and removes redundant vias on `nets` (all nets when `None`).
/// Computed points stay on the `snap` grid.
pub fn optimize(board: &mut Board, nets: Option<&[NetId]>, snap: Coord) -> OptimizeReport {
    let all: Vec<NetId> = match nets {
        Some(n) => n.to_vec(),
        None => board.nets().map(|(id, _)| id).collect(),
    };
    let vias_removed = remove_redundant_vias(board, &all);
    let (corners_mitred, corners_kept) = mitre(board, &all, snap.max(1));
    OptimizeReport { corners_mitred, corners_kept, vias_removed }
}
