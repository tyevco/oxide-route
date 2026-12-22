//! Layout rules 11 and 12 on the lattice: branches that leave a net's tree at a free
//! point or a via, joined pad to pad by a search on the routing lattice instead.
//!
//! `optimize::rejoin_branches` tries the simple routes (0–2 bends) first; on a dense board
//! most such pads have none. This pass takes what is left: for each `BranchOffPad` /
//! `PowerBranch` junction of a plain net, the shortest unfixed branch from the junction
//! to a pad P is taken off and P is searched (A*, the committed copper hard, the branch's
//! layer only) to the pads of the piece the branch hung from. Vias and free track ends are
//! not destinations, and the net's own remaining copper is kept at the class clearance
//! (`Env::avoid`, clipped round the end pads), so the new track can only meet the tree at
//! a pad: the junction becomes a daisy chain. Transactional per branch.

use std::collections::BTreeMap;

use router_core::board::ProbeKind;
use router_core::connectivity::copper_islands;
use router_core::drc::{ViolationKind as K, layout};
use router_core::ids::{ItemRef, NetId, PadId};
use router_core::units::Coord;
use router_core::{Board, LayerId, Point, Shape};

use crate::access::{Access, Conn, island_access, pin_necks};
use crate::astar::{Avoid, Congestion, Env, route};
use crate::grid::Grid;
use crate::optimize::{branches_to_pads, copper_islands_of, islands_of};
use crate::pathfinder::{Job, JobRoute, RouteOptions, commit, tune};
use crate::soft::SoftIndex;

/// Branches tried per junction (shortest first).
const BRANCHES_PER_JUNCTION: usize = 3;
/// A new route may be this many times the branch it replaces, plus [`LENGTH_SLACK`].
const LENGTH_FACTOR: f64 = 2.0;
const LENGTH_SLACK: f64 = 2_000_000.0;

/// Per net: its `BranchOffPad` + `PowerBranch` warnings, and the other route-shape
/// warnings that must not grow, each kind on its own (`Hairpin`, `ViaBudget`,
/// `Corner90`: a branch rerouted away can leave its two other tracks meeting at 90°, and
/// a hairpin removed in the same move does not pay for that), from the cheap shape rules.
fn shape_counts(board: &Board) -> BTreeMap<NetId, (usize, [usize; 3])> {
    let mut m: BTreeMap<NetId, (usize, [usize; 3])> = BTreeMap::new();
    for v in layout::route_shape_rules(board) {
        let Some(n) = board.item_net(v.a) else { continue };
        let e = m.entry(n).or_default();
        match v.kind {
            K::BranchOffPad | K::PowerBranch => e.0 += 1,
            K::Hairpin => e.1[0] += 1,
            K::ViaBudget => e.1[1] += 1,
            K::Corner90 => e.1[2] += 1,
            _ => {}
        }
    }
    m
}

/// The optimiser's passes after the reroute (a via left joining one layer, the tidy's
/// merges, the straightening, the mitres), applied to `net` alone: a candidate is judged
/// as it will be left.
fn finish(board: &mut Board, net: NetId, snap: Coord) {
    crate::optimize::remove_redundant_vias(board, &[net]);
    crate::optimize::tidy(board, &[net]);
    crate::optimize::straighten(board, &[net], snap);
    crate::optimize::mitre(board, &[net], snap);
}

/// Hard topology warnings, acute junctions and jogs (`ExtraBends`) of `net`'s copper.
fn net_faults(board: &Board, net: NetId) -> [usize; 3] {
    let topo = layout::net_topology_rules(board, net).len();
    let acute = router_core::drc::acute_angles(board).iter().filter(|v| board.item_net(v.a) == Some(net)).count();
    let jogs = layout::net_chain_rules(board, net).iter().filter(|v| v.kind == K::ExtraBends).count();
    [topo, acute, jogs]
}

/// Pieces of segment `a → b` outside every disc (centre, radius): the copper a search
/// may come no closer to than the avoid gap, with room left to land on the discs' pads.
/// Avoid shapes are never committed, so rounding the cut points is harmless.
pub(crate) fn clip_outside(a: Point, b: Point, discs: &[(Point, f64)]) -> Vec<(Point, Point)> {
    let (dx, dy) = ((b.x - a.x) as f64, (b.y - a.y) as f64);
    let len2 = dx * dx + dy * dy;
    // Parameter intervals of the segment inside some disc.
    let mut cuts: Vec<(f64, f64)> = Vec::new();
    for &(c, r) in discs {
        let (fx, fy) = ((a.x - c.x) as f64, (a.y - c.y) as f64);
        if len2 == 0.0 {
            if fx * fx + fy * fy <= r * r {
                return Vec::new();
            }
            continue;
        }
        // |f + t d|² = r²
        let bq = 2.0 * (fx * dx + fy * dy);
        let cq = fx * fx + fy * fy - r * r;
        let disc = bq * bq - 4.0 * len2 * cq;
        if disc <= 0.0 {
            continue;
        }
        let sq = disc.sqrt();
        let (t0, t1) = ((-bq - sq) / (2.0 * len2), (-bq + sq) / (2.0 * len2));
        if t1 > 0.0 && t0 < 1.0 {
            cuts.push((t0.max(0.0), t1.min(1.0)));
        }
    }
    cuts.sort_by(|x, y| x.0.total_cmp(&y.0));
    let at = |t: f64| Point::new(a.x + (dx * t).round() as Coord, a.y + (dy * t).round() as Coord);
    let mut out = Vec::new();
    let mut from = 0.0f64;
    for (t0, t1) in cuts {
        if t0 > from {
            out.push((at(from), at(t0)));
        }
        from = from.max(t1);
    }
    if from < 1.0 {
        out.push((at(from), b));
    }
    out
}

/// Rules 11 / 12 on the lattice (`pitch`, `origin`): see the module docs. Plain nets only
/// (no delay, length, pair or return path to keep: `layout::high_speed`, `tuned`), nets
/// without copper areas (pours would need the slow fill to judge), boards without
/// partitions. A replacement is kept only if the net stays as connected, its branch
/// warnings go down and, with the passes after it applied to the net (`finish`: via pass,
/// tidy, straightening, mitres) both with and without it,
/// its `Hairpin` / `ViaBudget` / `Corner90` warnings, hard topology warnings
/// (`layout::net_topology_rules`), acute junctions and jogs (`ExtraBends`) do not go up, the
/// board's `FabEdgeClearance` / `AntipadWeb` counts do not grow, and the new track is at
/// most [`LENGTH_FACTOR`] times the branch (plus [`LENGTH_SLACK`]). The search stays on
/// the branch's layer, so no via is added; committed copper is a hard obstacle, so what
/// it lays is as clean as the router's own. Returns the branches replaced.
pub(crate) fn reroute_branches(board: &mut Board, nets: &[NetId], snap: Coord, pitch: Coord, origin: Point) -> usize {
    if !board.partitions.is_empty() {
        return 0;
    }
    let plain = |b: &Board, n: NetId| {
        nets.contains(&n)
            && !layout::high_speed(b, n)
            && !layout::tuned(b, n)
            && b.diff_pair_of(n).is_none()
            && b.areas_of(n).is_empty()
    };
    let mut points: Vec<(NetId, Point)> = Vec::new();
    for v in layout::route_shape_rules(board) {
        if !matches!(v.kind, K::BranchOffPad | K::PowerBranch) || v.message.contains(" apart ") {
            continue;
        }
        let Some(n) = board.item_net(v.a) else { continue };
        if plain(board, n) && !points.contains(&(n, v.location)) {
            points.push((n, v.location));
        }
    }
    if points.is_empty() {
        return 0;
    }
    let opts = RouteOptions { pitch, grid_origin: origin, snap, ..RouteOptions::default() };
    let grid = Grid::aligned(board.outline().bbox(), pitch, origin);
    let soft =
        SoftIndex::new(board.stackup().len(), board.rules.max_clearance().max(board.rules.limits.min_hole_clearance));
    let cong = Congestion { history: Default::default(), pf: opts.present_factor };
    let mut tn = tune(&opts);
    tn.budget = tn.budget.saturating_mul(4);
    let guard = |b: &Board| (router_core::drc::fab_edge_clearances(b).len(), router_core::drc::antipad_webs(b).len());

    let mut cur = shape_counts(board);
    let mut cur_guard: Option<(usize, usize)> = None;
    let mut done = 0;
    for (net, p) in points {
        if cur.get(&net).is_none_or(|c| c.0 == 0) {
            continue;
        }
        let islands = (islands_of(board, net), copper_islands_of(board, net));
        // The net as the passes after this one leave it without the reroute: a candidate is
        // judged against that, both sides finished alike (the mitre takes square corners
        // the straightening leaves, but not one where a junction lost its branch).
        let mut base = board.clone();
        finish(&mut base, net, snap);
        let (branchy, others) = shape_counts(&base).get(&net).copied().unwrap_or_default();
        if branchy == 0 {
            continue;
        }
        let faults = net_faults(&base, net);
        for br in branches_to_pads(board, net, p).into_iter().take(BRANCHES_PER_JUNCTION) {
            let mut scratch = board.clone();
            for &t in &br.tracks {
                scratch.remove_track(t);
            }
            let Some(path) = search(&scratch, net, br.pad, br.layer, p, &grid, &soft, &cong, tn) else { continue };
            let len: f64 = path.segs.iter().map(|s| s.a.dist(s.b)).sum();
            if !path.vias.is_empty() || len > LENGTH_FACTOR * br.len + LENGTH_SLACK {
                continue;
            }
            commit(&mut scratch, [&JobRoute::Single(net, path)]);
            finish(&mut scratch, net, snap);
            if (islands_of(&scratch, net), copper_islands_of(&scratch, net)) != islands {
                continue;
            }
            // Every new track clear of other nets' copper (the search's own probes, checked
            // again on what the commit and the straightening left).
            let old: std::collections::HashSet<(Point, Point, LayerId)> =
                board.tracks().filter(|(_, t)| t.net == net).map(|(_, t)| (t.seg.a, t.seg.b, t.layer)).collect();
            let clash = scratch.tracks().any(|(_, t)| {
                t.net == net
                    && !old.contains(&(t.seg.a, t.seg.b, t.layer))
                    && scratch.has_conflict(
                        &Shape::track(t.seg.a, t.seg.b, t.width),
                        t.layer,
                        Some(net),
                        ProbeKind::Track,
                    )
            });
            if clash {
                continue;
            }
            let next = shape_counts(&scratch);
            let (b2, o2) = next.get(&net).copied().unwrap_or_default();
            let not_up = |a: [usize; 3], b: [usize; 3]| a.iter().zip(&b).all(|(x, y)| x <= y);
            let others_ok = next.iter().all(|(n, c)| {
                let was = cur.get(n).copied().unwrap_or_default();
                *n == net || (c.0 <= was.0 && not_up(c.1, was.1))
            });
            if !(b2 < branchy && not_up(o2, others) && others_ok) {
                continue;
            }
            let f2 = net_faults(&scratch, net);
            if f2.iter().zip(&faults).any(|(x, y)| x > y) {
                continue;
            }
            let g0 = *cur_guard.get_or_insert_with(|| guard(board));
            let g2 = guard(&scratch);
            if g2.0 > g0.0 || g2.1 > g0.1 {
                continue;
            }
            tracing::debug!(net = %board.net(net).name, "branch at {} rejoined on the lattice", board.at_mm(p));
            *board = scratch;
            cur = next;
            cur_guard = Some(g2);
            done += 1;
            break;
        }
    }
    done
}

/// The search from pad `from` (the branch just taken off `board`) to the pads of the
/// piece holding the junction `p`, on `layer` only, keeping clear of the net's other
/// copper except round the end pads.
#[allow(clippy::too_many_arguments)]
fn search(
    board: &Board,
    net: NetId,
    from: PadId,
    layer: LayerId,
    p: Point,
    grid: &Grid,
    soft: &SoftIndex,
    cong: &Congestion,
    tn: crate::astar::Tune,
) -> Option<crate::astar::Path> {
    let items: Vec<ItemRef> = board
        .net(net)
        .pads
        .iter()
        .map(|&pd| ItemRef::Pad(pd))
        .chain(board.tracks().filter(|(_, t)| t.net == net).map(|(id, _)| ItemRef::Track(id)))
        .chain(board.vias().filter(|(_, v)| v.net == net).map(|(id, _)| ItemRef::Via(id)))
        .collect();
    let pieces = copper_islands(board, &items);
    let src_piece = pieces.iter().position(|is| is.contains(&ItemRef::Pad(from)))?;
    // The piece the branch hung from: copper of the net at the junction.
    let at_p = |it: &ItemRef| match *it {
        ItemRef::Track(t) => {
            let t = board.track(t);
            t.seg.a == p || t.seg.b == p
        }
        ItemRef::Via(v) => board.via(v).position == p,
        _ => false,
    };
    let dst_piece = pieces.iter().position(|is| is.iter().any(at_p))?;
    if dst_piece == src_piece {
        return None;
    }
    let on_layer = |pd: PadId| board.pad(pd).shape_on(layer).is_some();
    let dst_pads: Vec<PadId> = pieces[dst_piece]
        .iter()
        .filter_map(|it| if let ItemRef::Pad(pd) = *it { Some(pd) } else { None })
        .filter(|&pd| on_layer(pd))
        .collect();
    if dst_pads.is_empty() || !on_layer(from) {
        return None;
    }
    let single = |a: Vec<Access>| -> Vec<Access> {
        a.into_iter()
            .filter(|x| x.area.is_none() && x.layers.contains(layer))
            .map(|mut x| {
                x.layers = router_core::LayerSet::single(layer);
                x
            })
            .collect()
    };
    let src = single(island_access(board, &[ItemRef::Pad(from)]));
    let dst_items: Vec<ItemRef> = dst_pads.iter().map(|&pd| ItemRef::Pad(pd)).collect();
    let dst = single(island_access(board, &dst_items));
    if src.is_empty() || dst.is_empty() {
        return None;
    }

    let class = board.rules.class(board.net(net).class);
    let gap = class.rule(layer).clearance;
    let width = class.rule(layer).trace_width.max(board.rules.limits.min_trace_width);
    // Room to land on the end pads past the net's copper already on them.
    let discs: Vec<(Point, f64)> = std::iter::once(from)
        .chain(dst_pads.iter().copied())
        .filter_map(|pd| {
            let pad = board.pad(pd);
            let bb = pad.shape_on(layer)?.bbox();
            let half = (bb.max.x - bb.min.x).max(bb.max.y - bb.min.y) as f64 / 2.0;
            Some((pad.position, half + (gap + width) as f64))
        })
        .collect();
    let mut avoid: Vec<Avoid> = Vec::new();
    for (_, t) in board.tracks().filter(|(_, t)| t.net == net && t.layer == layer) {
        for (a, b) in clip_outside(t.seg.a, t.seg.b, &discs) {
            avoid.push((layer, Shape::track(a, b, t.width), None));
        }
    }
    for (vid, v) in board.vias().filter(|(_, v)| v.net == net) {
        if let Some(sh) = board.item_shape(ItemRef::Via(vid), layer) {
            avoid.push((layer, sh.into_owned(), board.padstack(v.padstack).drill));
        }
    }
    // The net's other pads: the new track meets the tree at its end pads only.
    for &pd in &board.net(net).pads {
        if pd == from || dst_pads.contains(&pd) {
            continue;
        }
        if let Some(sh) = board.pad(pd).shape_on(layer) {
            avoid.push((layer, sh.clone(), None));
        }
    }

    let job = Job::Single(Conn { net, src: src.clone(), dst: dst.clone(), est: 0.0 });
    let narrowable = class.narrow_width(board.stackup(), layer, &board.rules.limits)
        < class.rule(layer).trace_width.max(board.rules.limits.min_trace_width);
    for narrow in [false, true] {
        if narrow && !narrowable {
            break;
        }
        let mut env = Env::new(board, grid, soft, cong, tn);
        let li = env.layer_index(layer)?;
        env.avoid = avoid.clone();
        env.avoid_gap = gap;
        env.narrow = narrow;
        let ends: Vec<&Access> = src.iter().chain(&dst).collect();
        env.pin_necks = pin_necks(board, net, &ends);
        env.prefs.for_job(board, &job);
        one_layer(&mut env, li);
        if let Some(path) = route(&env, net, &src, &dst) {
            return Some(path);
        }
    }
    None
}

/// Cuts `env` down to its routable layer index `li`: every vector indexed by routable
/// layer (the layers, their delays and biases, and the preferences' fab edge clearances
/// and crosstalk couplings) keeps that layer's entry alone, so index 0 is that layer's.
/// Call it after `Preferences::for_job`, which builds the couplings over every layer.
fn one_layer(env: &mut Env<'_>, li: usize) {
    env.layers = vec![env.layers[li]];
    env.delay = vec![env.delay[li]];
    env.bias = vec![env.bias[li]];
    env.prefs.fab_edge = vec![env.prefs.fab_edge[li]];
    if let Some((_, near)) = env.prefs.parallel.as_mut() {
        *near = vec![std::mem::take(&mut near[li])];
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The search's one-layer `Env` keeps that layer's preferences, not the first
    /// routable layer's: an inner layer's fab edge clearance and crosstalk couplings.
    #[test]
    fn one_layer_keeps_that_layers_preferences() {
        use router_core::{
            Polygon, Rect, Stackup,
            rules::{FAB_INNER_EDGE_CLEARANCE, FAB_OUTER_EDGE_CLEARANCE, LayerRule, NetClass, Rules},
            units::{MM, UM},
        };
        let rules = Rules::new(NetClass::new("DEFAULT", LayerRule::new(100 * UM, 100 * UM)));
        let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(20 * MM, 20 * MM)));
        let mut b = Board::new("one", Stackup::kicad_signal(4), rules, outline);
        let net = b.add_net("A", None).unwrap();
        let grid = Grid::aligned(b.outline().bbox(), 200 * UM, Point::ORIGIN);
        let soft = SoftIndex::new(b.stackup().len(), b.rules.max_clearance());
        let cong = Congestion::default();
        let mut env = Env::new(&b, &grid, &soft, &cong, tune(&RouteOptions::default()));
        let (inner, li) = (LayerId(1), env.layer_index(LayerId(1)).unwrap());
        assert_eq!(env.prefs.fab_edge.len(), 4);
        assert_eq!(env.prefs.fab_edge[0], FAB_OUTER_EDGE_CLEARANCE + 50 * UM);
        let couplings: Vec<Vec<(LayerId, Coord)>> =
            (0..4).map(|k| vec![(LayerId(k), (k as Coord + 1) * 100 * UM)]).collect();
        env.prefs.parallel = Some(([net, net], couplings));
        let (delay, bias) = (env.delay[li], env.bias[li]);
        one_layer(&mut env, li);
        assert_eq!(env.layers, vec![inner]);
        assert_eq!(env.delay, vec![delay]);
        assert_eq!(env.bias, vec![bias]);
        assert_eq!(env.prefs.fab_edge, vec![FAB_INNER_EDGE_CLEARANCE + 50 * UM]);
        assert_eq!(env.prefs.parallel.as_ref().unwrap().1, vec![vec![(inner, 200 * UM)]]);
    }

    #[test]
    fn clipping_keeps_what_lies_outside_the_discs() {
        let (a, b) = (Point::new(0, 0), Point::new(10_000, 0));
        // No disc: the whole segment.
        assert_eq!(clip_outside(a, b, &[]), vec![(a, b)]);
        // A disc round one end trims it.
        assert_eq!(clip_outside(a, b, &[(a, 2_000.0)]), vec![(Point::new(2_000, 0), b)]);
        // One in the middle splits it.
        assert_eq!(
            clip_outside(a, b, &[(Point::new(5_000, 0), 1_000.0)]),
            vec![(a, Point::new(4_000, 0)), (Point::new(6_000, 0), b)]
        );
        // Overlapping discs at both ends, and one that misses.
        assert_eq!(
            clip_outside(a, b, &[(b, 3_000.0), (a, 1_000.0), (Point::new(5_000, 9_000), 1_000.0)]),
            vec![(Point::new(1_000, 0), Point::new(7_000, 0))]
        );
        // Wholly inside: nothing.
        assert!(clip_outside(a, b, &[(Point::new(5_000, 0), 6_000.0)]).is_empty());
    }
}
