//! Return-path stitching: every signal via of a class with `require_stitching_via_radius`
//! that changes return plane (the layers it joins share no plane:
//! `Stackup::shares_return_plane`) gets a GND via within that radius, so the return
//! current can change plane next to the signal; it is placed at the nearest clear lattice
//! node when none exists. A differential pair's two vias share one GND via, placed as near
//! the perpendicular bisector of the pair's vias as the lattice allows (Sierra Circuits, PCB
//! Via Design Guide p 55, High-Speed PCB Design Guide p 39: ground vias placed symmetrically
//! with the signal vias, between them where there is room) so both legs see the same return.

use router_core::board::ProbeKind;
use router_core::ids::NetId;
use router_core::{Board, FixedState, ItemRef, LayerId, NetKind, Point};

use crate::grid::{Grid, edge_ok};

/// `true` if a via of any ground net is within `r` of `p` (what [`stitch`] counts as a
/// return path for a layer change there).
pub(crate) fn gnd_via_within(board: &Board, p: Point, r: i64) -> bool {
    board
        .vias()
        .any(|(_, v)| board.net(v.net).kind == NetKind::Ground && (v.position - p).norm2() <= r as i128 * r as i128)
}

/// Adds stitching vias for the router's vias on `nets`. Returns (added, still missing).
/// `default_radius` applies to return-sensitive classes (differential pairs, impedance
/// targets) that declare no radius; `all` stitches layer changes that keep their return
/// plane too.
pub(crate) fn stitch(
    board: &mut Board,
    grid: &Grid,
    nets: &[NetId],
    default_radius: Option<i64>,
    all: bool,
) -> (usize, usize) {
    let needs = stitch_needs(board, nets, default_radius, all);
    place_stitches(board, grid, needs)
}

/// The router's vias on `nets` that need a ground via near them: (position, radius, net).
pub(crate) fn stitch_needs(
    board: &Board,
    nets: &[NetId],
    default_radius: Option<i64>,
    all: bool,
) -> Vec<(Point, i64, NetId)> {
    let st = board.stackup();
    let needs: Vec<(Point, i64, NetId)> = board
        .vias()
        .filter(|(_, v)| v.fixed == FixedState::Unfixed && nets.contains(&v.net))
        .filter_map(|(_, v)| {
            let class = board.rules.class(board.net(v.net).class);
            let sensitive =
                board.diff_pair_of(v.net).is_some() || class.impedance.is_some() || class.diff_impedance.is_some();
            let r = class.require_stitching_via_radius.or(default_radius.filter(|_| sensitive))?;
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
            (all || !kept).then_some((v.position, r, v.net))
        })
        .collect();
    needs
}

/// The ground net stitching vias are laid on: the plane net first, then the most pads.
pub(crate) fn stitch_net(board: &Board) -> Option<NetId> {
    board
        .nets()
        .filter(|(_, n)| n.kind == NetKind::Ground)
        .max_by_key(|(id, n)| (crate::access::is_plane_net(board, *id), n.pads.len()))
        .map(|(id, _)| id)
}

/// Adds a ground via within reach of each need that has none yet. Returns (added, still
/// missing).
pub(crate) fn place_stitches(board: &mut Board, grid: &Grid, needs: Vec<(Point, i64, NetId)>) -> (usize, usize) {
    if needs.is_empty() {
        return (0, 0);
    }
    let Some(gnd) = stitch_net(board) else { return (0, needs.len()) };
    let rules = &board.rules;
    let Some(ps) = rules.class(board.net(gnd).class).via_padstack.or(rules.class(rules.default_class()).via_padstack)
    else {
        return (0, needs.len());
    };
    let radius = board.padstack(ps).shapes.iter().map(|(_, s)| s.bbox().width() / 2).max().unwrap_or(0);
    let partner = |n: NetId| {
        board.diff_pairs().find_map(|(_, d)| {
            if d.p == n {
                Some(d.n)
            } else if d.n == n {
                Some(d.p)
            } else {
                None
            }
        })
    };
    // The partner leg's via changing layer with this one: the nearest within the radius.
    let twins: Vec<Option<Point>> = needs
        .iter()
        .map(|&(p, r, n)| {
            let m = partner(n)?;
            needs
                .iter()
                .filter(|&&(q, _, k)| k == m && (q - p).norm2() <= r as i128 * r as i128)
                .min_by_key(|&&(q, _, _)| (q - p).norm2())
                .map(|&(q, _, _)| q)
        })
        .collect();
    let (mut added, mut missing) = (0, 0);
    for (k, (p, r, _)) in needs.into_iter().enumerate() {
        if gnd_via_within(board, p, r) {
            continue;
        }
        let reach = (r / grid.pitch).max(1);
        let mut spots: Vec<Point> = grid.near(p, reach).into_iter().map(|(i, j)| grid.pt(i, j)).collect();
        if let Some(t) = twins[k] {
            // Symmetric first: least difference in distance to the two vias, then nearest
            // the pair's midpoint; spots out of the twin's reach last.
            let mid = Point::new((p.x + t.x) / 2, (p.y + t.y) / 2);
            let skew = |q: Point| ((q - p).length() - (q - t).length()).abs();
            spots.sort_by(|&a, &b| {
                let key = |q: Point| {
                    (
                        (q - t).norm2() > r as i128 * r as i128,
                        (skew(q) / grid.pitch as f64 * 4.0).round() as i64,
                        (q - mid).norm2(),
                    )
                };
                key(a).cmp(&key(b))
            });
        }
        let spot = spots.into_iter().find(|&q| {
            (q - p).norm2() <= r as i128 * r as i128
                && edge_ok(board, q, board.edge_clearance_over(board.padstack(ps).layers()) + radius)
                && board
                    .padstack(ps)
                    .drill
                    .is_none_or(|d| board.hole_conflicts(q, d, board.stackup().all(), None).is_empty())
                && board
                    .padstack(ps)
                    .shapes
                    .iter()
                    .all(|(l, s)| !board.has_conflict(&s.translated(q), *l, Some(gnd), ProbeKind::Via))
                && board.padstack(ps).drill.is_none_or(|d| board.hole_clear(q, d, board.stackup().all(), Some(gnd)))
        });
        match spot.and_then(|q| board.add_via(gnd, q, ps, None, FixedState::Unfixed).ok()) {
            Some(_) => added += 1,
            None => missing += 1,
        }
    }
    (added, missing)
}
