//! Return-path stitching: every signal via of a class with `require_stitching_via_radius`
//! that changes return plane (the layers it joins share no plane:
//! `Stackup::shares_return_plane`) gets a GND via within that radius, so the return
//! current can change plane next to the signal; it is placed at the nearest clear lattice
//! node when none exists.

use router_core::board::ProbeKind;
use router_core::ids::NetId;
use router_core::{Board, FixedState, ItemRef, LayerId, NetKind, Point};

use crate::grid::{Grid, edge_ok};

fn gnd_via_within(board: &Board, p: Point, r: i64) -> bool {
    board
        .vias()
        .any(|(_, v)| board.net(v.net).kind == NetKind::Ground && (v.position - p).norm2() <= r as i128 * r as i128)
}

/// Adds stitching vias for the router's vias on `nets`. Returns (added, still missing).
pub(crate) fn stitch(board: &mut Board, grid: &Grid, nets: &[NetId]) -> (usize, usize) {
    let st = board.stackup();
    let needs: Vec<(Point, i64)> = board
        .vias()
        .filter(|(_, v)| v.fixed == FixedState::Unfixed && nets.contains(&v.net))
        .filter_map(|(_, v)| {
            let r = board.rules.class(board.net(v.net).class).require_stitching_via_radius?;
            // Layers the net leaves the via on; a change between layers that share a
            // return plane keeps its return path and needs no stitching via.
            let used: Vec<LayerId> = v
                .layers
                .iter()
                .filter(|&l| {
                    v.shape_on(l).is_some_and(|s| {
                        board.query_rect(l, s.bbox()).any(|it| match it {
                            ItemRef::Track(t) => {
                                let t = board.track(t);
                                t.net == v.net && (t.seg.a == v.position || t.seg.b == v.position)
                            }
                            ItemRef::Pad(p) => {
                                let p = board.pad(p);
                                p.net == Some(v.net) && p.shape_on(l).is_some_and(|ps| s.intersects(ps))
                            }
                            _ => false,
                        })
                    })
                })
                .collect();
            let kept = used.iter().all(|&a| used.iter().all(|&b| st.shares_return_plane(a, b)));
            (!kept).then_some((v.position, r))
        })
        .collect();
    if needs.is_empty() {
        return (0, 0);
    }
    let gnd = board
        .nets()
        .filter(|(_, n)| n.kind == NetKind::Ground)
        .max_by_key(|(id, n)| (crate::access::is_plane_net(board, *id), n.pads.len()))
        .map(|(id, _)| id);
    let Some(gnd) = gnd else { return (0, needs.len()) };
    let rules = &board.rules;
    let Some(ps) = rules.class(board.net(gnd).class).via_padstack.or(rules.class(rules.default_class()).via_padstack)
    else {
        return (0, needs.len());
    };
    let radius = board.padstack(ps).shapes.iter().map(|(_, s)| s.bbox().width() / 2).max().unwrap_or(0);
    let (mut added, mut missing) = (0, 0);
    for (p, r) in needs {
        if gnd_via_within(board, p, r) {
            continue;
        }
        let reach = (r / grid.pitch).max(1);
        let spot = grid.near(p, reach).into_iter().map(|(i, j)| grid.pt(i, j)).find(|&q| {
            (q - p).norm2() <= r as i128 * r as i128
                && edge_ok(board, q, board.rules.edge_clearance + radius)
                && board
                    .padstack(ps)
                    .drill
                    .is_none_or(|d| board.hole_conflicts(q, d, board.stackup().all(), None).is_empty())
                && board
                    .padstack(ps)
                    .shapes
                    .iter()
                    .all(|(l, s)| !board.has_conflict(&s.translated(q), *l, Some(gnd), ProbeKind::Via))
        });
        match spot.and_then(|q| board.add_via(gnd, q, ps, None, FixedState::Unfixed).ok()) {
            Some(_) => added += 1,
            None => missing += 1,
        }
    }
    (added, missing)
}
