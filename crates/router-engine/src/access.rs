//! What has to be connected: copper islands per net, their access points and the
//! minimum-spanning-tree connections between them.
//!
//! An island that contains a BGA escape (an `EscapeLocked` track with a free end) is only
//! accessible at that free end — the escape terminal — so routes start where the fanout
//! left off instead of cutting back into the BGA. Likewise an island with a held via its
//! copper joins on one layer only (a kept fan-out escape on a loaded board) is accessible
//! only at that via, on its other layers. Other islands are accessible at pad centres,
//! vias and free track ends.

use std::collections::HashMap;

use std::sync::Arc;

use router_core::board::{CopperArea, ProbeKind};
use router_core::connectivity::{Island, net_islands, planning_islands};
use router_core::ids::{ItemRef, NetId};
use router_core::units::Coord;
use router_core::{Board, FixedState, LayerId, LayerSet, Point, Polygon, Shape};

/// A point a route may start or end at, on any of `layers`, or (as a destination only) a
/// copper area anywhere inside which the route may end.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) struct Access {
    pub point: Point,
    pub layers: LayerSet,
    /// An escape terminal (end of fanout).
    pub escape: bool,
    /// A zone / plane fill target; `point` is then only a representative point.
    pub area: Option<Arc<AreaTarget>>,
    /// For a pad: its smaller dimension (tracks may neck down to it near the pin).
    pub pad_width: Option<Coord>,
    /// For a long pad: ways out along its long axis, as (direction index, distance from
    /// `point` to a spot just past the pad's end where a track may turn). A pin in a
    /// fine-pitch row that is off the routing lattice can only be left this way: any
    /// dogleg from its centre to a lattice node cuts the corner of the next pad.
    pub exits: Vec<(usize, Coord)>,
}

impl Access {
    pub fn at(point: Point, layers: LayerSet, escape: bool) -> Self {
        Access { point, layers, escape, area: None, pad_width: None, exits: Vec::new() }
    }
}

/// Pin-entry neck-down zones for a connection's pads: where a pad is narrower than the
/// net's class width, tracks within a short radius of it use the pad width (never below
/// the fabrication minimum). Only for rule sets whose class widths are defaults rather than
/// enforced minimums (KiCad semantics); impedance-controlled designs keep full width.
pub(crate) fn pin_necks(board: &Board, net: NetId, accesses: &[&Access]) -> Vec<(Point, Coord, Coord)> {
    let rules = &board.rules;
    if rules.class_width_is_minimum {
        return Vec::new();
    }
    let class = rules.class(board.net(net).class);
    let widest = board.stackup().ids().map(|l| class.rule(l).trace_width).max().unwrap_or(0);
    accesses
        .iter()
        .filter_map(|a| {
            let pw = a.pad_width?;
            (pw < widest).then(|| {
                let w = pw.max(rules.limits.min_trace_width).max(class.min_trace_width.unwrap_or(0));
                (a.point, (2 * pw + 300_000).min(1_500_000), w)
            })
        })
        .collect()
}

/// A copper area a route may end in: on a routable layer by reaching any lattice node
/// inside it, on a plane layer by dropping a via inside it.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub(crate) struct AreaTarget {
    pub layer: LayerId,
    pub outline: Polygon,
    /// Cut-outs of the area: a route cannot end inside one.
    pub holes: Vec<Polygon>,
    /// The piece of the zone's pour the route must end on (`None`: anywhere in the area).
    pub piece: Option<router_core::fill::Piece>,
    /// The layer is not routable: the route ends with a via inside the outline.
    pub via_drop: bool,
}

impl AreaTarget {
    /// `true` if `p` is on the area's copper: inside the outline, in no cut-out and, for a
    /// piece of a pour, on that piece.
    pub fn contains(&self, p: Point) -> bool {
        if !self.outline.bbox().contains(p) {
            return false;
        }
        match &self.piece {
            Some(piece) => piece.fill.piece_at(p) == Some(piece.id),
            None => self.outline.contains(p) && !self.holes.iter().any(|h| h.contains(p)),
        }
    }

    /// Lower bound of the distance from `p` to the area (distance to its bounding box).
    pub fn bound(&self, p: Point) -> (Coord, Coord) {
        let b = self.outline.bbox();
        ((b.min.x - p.x).max(p.x - b.max.x).max(0), (b.min.y - p.y).max(p.y - b.max.y).max(0))
    }
}

/// One connection between two islands of a net.
#[derive(Clone, Debug)]
pub(crate) struct Conn {
    pub net: NetId,
    pub src: Vec<Access>,
    pub dst: Vec<Access>,
    /// Straight-line distance between the closest access points.
    pub est: f64,
}

/// Access points of one island.
pub(crate) fn island_access(board: &Board, items: &[ItemRef]) -> Vec<Access> {
    let mut ends: HashMap<(Point, LayerId), usize> = HashMap::new();
    for &it in items {
        if let ItemRef::Track(t) = it {
            let t = board.track(t);
            *ends.entry((t.seg.a, t.layer)).or_default() += 1;
            *ends.entry((t.seg.b, t.layer)).or_default() += 1;
        }
    }
    let covered = |p: Point, l: LayerId| {
        items.iter().any(|&it| match it {
            ItemRef::Pad(id) => board.pad(id).shape_on(l).is_some_and(|s| s.contains_point(p)),
            ItemRef::Via(id) => board.via(id).position == p,
            _ => false,
        })
    };
    let mut escapes = Vec::new();
    let mut free = Vec::new();
    for &it in items {
        let ItemRef::Track(id) = it else { continue };
        let t = board.track(id);
        for p in [t.seg.a, t.seg.b] {
            if ends[&(p, t.layer)] == 1 && !covered(p, t.layer) {
                let a = Access::at(p, LayerSet::single(t.layer), t.fixed == FixedState::EscapeLocked);
                if a.escape { escapes.push(a) } else { free.push(a) }
            }
        }
    }
    if !escapes.is_empty() {
        return escapes;
    }
    let mut out = Vec::new();
    for &it in items {
        match it {
            ItemRef::Pad(id) => {
                let p = board.pad(id);
                let pad_width = p.shapes.iter().map(|(_, s)| s.bbox().width().min(s.bbox().height())).min();
                let layers = pin_layers(board, id);
                for q in pad_points(board, id) {
                    let mut a = Access::at(q, layers, false);
                    a.pad_width = pad_width;
                    // Exits are measured from the pad's own position.
                    if q == p.position {
                        a.exits = pad_exits(board, p);
                    }
                    out.push(a);
                }
            }
            ItemRef::Via(id) => {
                let v = board.via(id);
                out.push(Access::at(v.position, v.layers, false));
            }
            _ => {}
        }
    }
    out.extend(free);
    out
}

/// Layers a route may attach to a pad on: all of its own, except that a through-hole pin
/// of a class with a `max_via_stub` is entered only where the barrel left over (from the
/// component's side) stays within it, so a fast connector pin is left from the far layer.
/// When no layer qualifies, all stay (DRC reports the stub).
fn pin_layers(board: &Board, id: router_core::ids::PadId) -> LayerSet {
    let pad = board.pad(id);
    let Some(max) = pad.net.and_then(|n| board.rules.class(board.net(n).class).max_via_stub) else {
        return pad.layers;
    };
    let ok: LayerSet = pad.layers.iter().filter(|&l| board.pin_stub(id, LayerSet::single(l)) <= max).collect();
    if ok.is_empty() { pad.layers } else { ok }
}

/// Where a route may attach to a pad: its centre, or, when a track end cannot sit there
/// (a keepout or another net's clearance reaches it, as around a high-voltage pin next to
/// a big shield pad), the points of the pad that can host one: 8 directions at the pad's
/// edge less half a track, and halfway in. The track then starts on the pad's own copper.
/// Offsets are multiples of 10 µm so the geometry stays on the output grid.
fn pad_points(board: &Board, id: router_core::ids::PadId) -> Vec<Point> {
    let pad = board.pad(id);
    let Some(net) = pad.net else { return vec![pad.position] };
    let class = board.rules.class(board.net(net).class);
    let lim = board.rules.limits;
    let layers: Vec<LayerId> = pad.layers.intersection(board.stackup().routable()).iter().collect();
    let Some(w) = layers.iter().map(|&l| class.narrow_width(board.stackup(), l, &lim)).min() else {
        return vec![pad.position];
    };
    let free = |q: Point| {
        layers.iter().any(|&l| {
            pad.shape_on(l).is_some_and(|s| s.contains_point(q))
                && !board.has_conflict(&Shape::track(q, q, w), l, Some(net), ProbeKind::Track)
        })
    };
    if free(pad.position) {
        return vec![pad.position];
    }
    let half = pad.shapes.iter().map(|(_, s)| s.bbox().width().min(s.bbox().height())).min().unwrap_or(0) / 2;
    let reach = half - w / 2;
    const STEP: Coord = 10_000;
    let mut out = Vec::new();
    if reach > STEP {
        for r in [reach, reach / 2] {
            for k in 0..8 {
                let a = k as f64 * std::f64::consts::FRAC_PI_4;
                let off = |v: f64| ((r as f64 * v) / STEP as f64).trunc() as Coord * STEP;
                let q = Point::new(pad.position.x + off(a.cos()), pad.position.y + off(a.sin()));
                if q != pad.position && !out.contains(&q) && free(q) {
                    out.push(q);
                }
            }
        }
    }
    if out.is_empty() { vec![pad.position] } else { out }
}

/// The ways out of a long pad along its axis: both directions, each as far as the pad
/// reaches from its position plus the room a track of the net needs to turn clear of the
/// pads beside it (clearance and half a width, the largest over the pad's layers). Round
/// pads, pads no longer than wide and pads whose axis is not octilinear have none.
fn pad_exits(board: &Board, pad: &router_core::board::Pad) -> Vec<(usize, Coord)> {
    use router_core::geom::Core;
    let Some(net) = pad.net else { return Vec::new() };
    let class = board.rules.class(board.net(net).class);
    let mut room = 0;
    let mut axis: Option<Point> = None;
    let mut reach = [0f64; 2];
    for (layer, shape) in &pad.shapes {
        let pts: Vec<Point> = match &shape.core {
            Core::Point(_) => return Vec::new(),
            Core::Segment(s) => vec![s.a, s.b],
            Core::Polygon(p) => p.points().to_vec(),
        };
        // The long axis: the longest edge of the core.
        let n = pts.len();
        let long = (0..n).map(|i| pts[(i + 1) % n] - pts[i]).max_by_key(|v| v.norm2()).unwrap_or(Point::ORIGIN);
        // Within 1 % of an octilinear direction counts as it (polygon pads written by
        // other tools are a few nanometres off axis).
        let (ax, ay) = (long.x.abs(), long.y.abs());
        let tol = ax.max(ay) / 100;
        let long = if ay <= tol {
            Point::new(long.x, 0)
        } else if ax <= tol {
            Point::new(0, long.y)
        } else if (ax - ay).abs() <= tol {
            Point::new(long.x.signum() * ax, long.y.signum() * ax)
        } else {
            long
        };
        let Some(d) = crate::grid::dir_of(long) else { return Vec::new() };
        let (dx, dy) = crate::grid::DIRS[d];
        let unit = (dx as f64).hypot(dy as f64);
        let along = |v: Point| ((v.x - pad.position.x) * dx + (v.y - pad.position.y) * dy) as f64 / unit;
        let across = |v: Point| ((v.x - pad.position.x) * -dy + (v.y - pad.position.y) * dx) as f64 / unit;
        let (lo, hi) = pts.iter().fold((f64::MAX, f64::MIN), |(lo, hi), &v| (lo.min(along(v)), hi.max(along(v))));
        let wide = pts.iter().fold(0f64, |w, &v| w.max(across(v).abs()));
        if hi - lo <= 2.0 * wide * 1.2 || axis.is_some_and(|a| crate::grid::dir_of(a) != Some(d)) {
            return Vec::new();
        }
        axis = Some(Point::new(dx, dy));
        reach = [reach[0].max(hi + shape.inflate as f64), reach[1].max(-lo + shape.inflate as f64)];
        let rule = class.rule(*layer);
        room = room.max(rule.clearance + rule.trace_width / 2);
    }
    let Some(d) = axis.and_then(crate::grid::dir_of) else { return Vec::new() };
    vec![(d, reach[0].ceil() as Coord + room), ((d + 4) % 8, reach[1].ceil() as Coord + room)]
}

/// Distance between two access points (an area counts as its bounding box; two areas are
/// never joined directly).
fn access_distance(x: &Access, y: &Access) -> f64 {
    match (&x.area, &y.area) {
        (Some(_), Some(_)) => f64::INFINITY,
        (Some(a), None) | (None, Some(a)) => {
            let p = if x.area.is_some() { y.point } else { x.point };
            let (dx, dy) = a.bound(p);
            (dx as f64).hypot(dy as f64)
        }
        (None, None) => (x.point - y.point).length(),
    }
}

fn island_distance(a: &[Access], b: &[Access]) -> f64 {
    let mut best = f64::INFINITY;
    for x in a {
        for y in b {
            best = best.min(access_distance(x, y));
        }
    }
    best
}

/// Access points of an island: its items' (see [`island_access`]) plus a target for every
/// copper area it includes.
fn access_of(board: &Board, island: &Island) -> Vec<Access> {
    let mut out = if island.items.is_empty() { Vec::new() } else { island_access(board, &island.items) };
    // Held copper left open at a via (a kept fan-out escape: pad, stub, via) is continued
    // from that via, like a BGA escape from its terminal: a route reaching the pad another
    // way would leave the via and its stub dangling, and held copper may not be removed.
    // Loose track ends of the island stay accessible (they are open too), but not those
    // another of its tracks or vias covers (two stub pieces written a fraction of a micron
    // apart, a stub ending a few nanometres off the via's centre).
    if island.areas.is_empty() && !out.iter().any(|a| a.escape) {
        let open = open_held_vias(board, &island.items);
        if !open.is_empty() {
            let loose: Vec<Access> =
                out.into_iter().filter(|a| a.pad_width.is_none() && loose_end(board, &island.items, a)).collect();
            out = open;
            out.extend(loose);
        }
    }
    let routable = board.stackup().routable();
    for a in &island.areas {
        // Where a route that starts from the area starts: on the copper. For a piece of a
        // pour that is a point of the piece, not the middle of the zone's outline.
        let point = a.piece.as_ref().and_then(|p| p.fill.anchor(p.id)).unwrap_or_else(|| a.outline.bbox().center());
        out.push(Access {
            point,
            layers: LayerSet::single(a.layer),
            escape: false,
            pad_width: None,
            exits: Vec::new(),
            area: Some(Arc::new(AreaTarget {
                layer: a.layer,
                outline: a.outline.clone(),
                holes: a.holes.clone(),
                piece: a.piece.clone(),
                via_drop: !routable.contains(a.layer),
            })),
        });
    }
    out
}

/// `true` if the point access `a` (a track end) is loose: no via and at most one track
/// of `items` (its own) covers it on its layer.
fn loose_end(board: &Board, items: &[ItemRef], a: &Access) -> bool {
    let Some(l) = a.layers.first() else { return false };
    let mut tracks = 0;
    for &it in items {
        let covers = board.item_shape(it, l).is_some_and(|s| s.contains_point(a.point));
        match it {
            ItemRef::Via(_) | ItemRef::Pad(_) if covers => return false,
            ItemRef::Track(_) if covers => tracks += 1,
            _ => {}
        }
    }
    tracks <= 1
}

/// Held vias (`UserFixed`: the design's copper on a loaded board) of an island that its
/// copper joins on exactly one layer, as the access points the island is continued from,
/// on the via's other routable layers. A layer counts as joined, as DRC's `Dangling`
/// judges it, where a track end of the island touches the via's pad, a pad or another
/// via of the island overlaps it, or a copper area of the net covers it.
fn open_held_vias(board: &Board, items: &[ItemRef]) -> Vec<Access> {
    let routable = board.stackup().routable();
    let mut out = Vec::new();
    for &it in items {
        let ItemRef::Via(vid) = it else { continue };
        let v = board.via(vid);
        if v.fixed != FixedState::UserFixed {
            continue;
        }
        let mut areas: Option<Vec<router_core::board::CopperArea>> = None;
        let mut used = LayerSet::default();
        for l in v.layers.iter() {
            let Some(sh) = board.item_shape(it, l) else { continue };
            let joined = items.iter().any(|&o| match o {
                ItemRef::Track(t) => {
                    let t = board.track(t);
                    t.layer == l && (sh.contains_point(t.seg.a) || sh.contains_point(t.seg.b))
                }
                ItemRef::Pad(_) | ItemRef::Via(_) if o != it => {
                    board.item_shape(o, l).is_some_and(|os| os.intersects(&sh))
                }
                _ => false,
            }) || areas
                .get_or_insert_with(|| board.areas_of(v.net))
                .iter()
                .any(|a| a.layer == l && a.contains(v.position));
            if joined {
                used.insert(l);
            }
        }
        if used.count() != 1 {
            continue;
        }
        let mut free = v.layers.intersection(routable);
        free.remove(used.first().expect("one layer"));
        if !free.is_empty() {
            out.push(Access::at(v.position, free, false));
        }
    }
    out
}

/// Connections needed to join the islands of `net` (Prim's minimum spanning tree). Copper
/// areas (zones, plane fills) are islands too, so pads can drop straight into a plane;
/// areas are only ever destinations. With `daisy` (and a net [`daisy_chainable`] with
/// three islands or more) the islands are joined as one open chain instead
/// ([`chain_order`]): each island is entered and left once, so no pad or via of the net
/// ends up with a third track end (the board checker's strict tee rule).
pub(crate) fn net_connections(
    board: &Board,
    net: NetId,
    items: &[ItemRef],
    trust_pours: bool,
    decap_drops: bool,
    bare_areas: bool,
    daisy: bool,
) -> Vec<Conn> {
    let Some((mut groups, pours)) = planned_islands(board, net, items, trust_pours, decap_drops, bare_areas) else {
        return Vec::new();
    };
    if daisy && pours.is_empty() && groups.len() > 2 && groups.iter().all(|g| g.areas.is_empty()) {
        let access: Vec<Vec<Access>> = groups.iter().map(|g| access_of(board, g)).collect();
        if access.iter().all(|a| a.iter().all(|x| x.area.is_none())) {
            let n = access.len();
            let mut d = vec![vec![0.0; n]; n];
            for i in 0..n {
                for j in i + 1..n {
                    let v = island_distance(&access[i], &access[j]);
                    d[i][j] = v;
                    d[j][i] = v;
                }
            }
            let order = chain_order(&d);
            let mut out = Vec::new();
            for w in order.windows(2) {
                let (s, t) = (w[0], w[1]);
                let est = d[s][t];
                let points = |k: usize| access[k].iter().filter(|a| a.area.is_none()).cloned().collect::<Vec<_>>();
                let (s, t) = if points(s).is_empty() { (t, s) } else { (s, t) };
                let src = points(s);
                if est.is_finite() && !src.is_empty() {
                    out.push(Conn { net, src, dst: access[t].clone(), est });
                }
            }
            return out;
        }
    }
    let is_cap: Vec<bool> = groups.iter().map(|g| !decap_pads(board, net, g).is_empty()).collect();
    let pour_start = groups.len();
    groups.extend(pours);
    let access: Vec<Vec<Access>> = groups.iter().map(|g| access_of(board, g)).collect();
    let n = access.len();
    let dist = |i: usize, j: usize| {
        let (pi, pj) = (i >= pour_start, j >= pour_start);
        let d = island_distance(&access[i], &access[j]);
        if (pi && !pj && !is_cap[j]) || (pj && !pi && !is_cap[i]) { d + POUR_JOIN_PENALTY } else { d }
    };
    let mut in_tree = vec![false; n];
    let mut best = vec![(f64::INFINITY, 0usize); n];
    in_tree[0] = true;
    for (j, b) in best.iter_mut().enumerate().skip(1) {
        *b = (dist(0, j), 0);
    }
    // Fast edges see every branch as a stub: a net of a class with a rise time and no
    // copper areas is joined as a daisy chain, each island attached to one end of the
    // chain so far, never to its middle (Bogatin SI/PI pp 384–386; Montrose pp 138–139).
    let chain = n > 2
        && board.rules.class(board.net(net).class).rise_time_ps.is_some()
        && access.iter().all(|a| a.iter().all(|x| x.area.is_none()));
    let mut ends = (0usize, 0usize);
    let mut out = Vec::new();
    for _ in 1..n {
        if chain {
            for (j, b) in best.iter_mut().enumerate() {
                if !in_tree[j] {
                    let (dh, dt) = (dist(ends.0, j), dist(ends.1, j));
                    *b = if dh <= dt { (dh, ends.0) } else { (dt, ends.1) };
                }
            }
        }
        let Some(j) = (0..n).filter(|&j| !in_tree[j]).min_by(|&a, &b| best[a].0.total_cmp(&best[b].0).then(a.cmp(&b)))
        else {
            break;
        };
        if chain {
            if best[j].1 == ends.0 && ends.0 != ends.1 {
                ends.0 = j;
            } else {
                ends.1 = j;
            }
        }
        in_tree[j] = true;
        let (est, from) = best[j];
        // Sources must be points and areas can only be reached as destinations: route
        // towards the side with copper areas (a pad drops into the plane next to it).
        let points = |k: usize| access[k].iter().filter(|a| a.area.is_none()).cloned().collect::<Vec<_>>();
        let has_area = |k: usize| access[k].iter().any(|a| a.area.is_some());
        let (s, d) = if has_area(from) && !has_area(j) || points(from).is_empty() { (j, from) } else { (from, j) };
        let (src, dst) = (points(s), access[d].clone());
        if est.is_finite() && !src.is_empty() {
            out.push(Conn { net, src, dst, est });
        }
        for k in 0..n {
            if !in_tree[k] {
                let d = dist(j, k);
                if d < best[k].0 {
                    best[k] = (d, j);
                }
            }
        }
    }
    out
}

/// Exact open-path search ([`chain_order`]) up to this many islands; a greedy path
/// improved by 2-opt above it.
const CHAIN_EXACT_MAX: usize = 12;

/// An order of the islands (distances `d`, symmetric) as one open path of small total
/// length: exact (Held–Karp over subsets) up to [`CHAIN_EXACT_MAX`] islands, else the
/// shortest nearest-neighbour path from any start, improved by 2-opt. Ties break on the
/// lower index, so the order is deterministic.
pub(crate) fn chain_order(d: &[Vec<f64>]) -> Vec<usize> {
    let n = d.len();
    if n <= 2 {
        return (0..n).collect();
    }
    if n <= CHAIN_EXACT_MAX {
        let full = 1usize << n;
        // cost[mask][j]: shortest path visiting `mask`, ending at `j`.
        let mut cost = vec![f64::INFINITY; full * n];
        let mut prev = vec![usize::MAX; full * n];
        for j in 0..n {
            cost[(1 << j) * n + j] = 0.0;
        }
        for mask in 1..full {
            for j in 0..n {
                let c = cost[mask * n + j];
                if mask & (1 << j) == 0 || !c.is_finite() {
                    continue;
                }
                for k in 0..n {
                    if mask & (1 << k) != 0 {
                        continue;
                    }
                    let m2 = mask | (1 << k);
                    let v = c + d[j][k];
                    if v < cost[m2 * n + k] {
                        cost[m2 * n + k] = v;
                        prev[m2 * n + k] = j;
                    }
                }
            }
        }
        let last = full - 1;
        let mut end = 0;
        for j in 1..n {
            if cost[last * n + j] < cost[last * n + end] {
                end = j;
            }
        }
        if cost[last * n + end].is_finite() {
            let mut out = Vec::with_capacity(n);
            let (mut mask, mut j) = (last, end);
            while j != usize::MAX {
                out.push(j);
                let p = prev[mask * n + j];
                mask &= !(1 << j);
                j = p;
            }
            out.reverse();
            return out;
        }
    }
    let len = |o: &[usize]| o.windows(2).map(|w| d[w[0]][w[1]]).sum::<f64>();
    let mut best: Option<(f64, Vec<usize>)> = None;
    for s in 0..n {
        let mut used = vec![false; n];
        let mut o = vec![s];
        used[s] = true;
        while o.len() < n {
            let at = *o.last().expect("non-empty");
            let k = (0..n).filter(|&k| !used[k]).min_by(|&a, &b| d[at][a].total_cmp(&d[at][b]).then(a.cmp(&b)));
            let k = k.expect("unvisited island");
            used[k] = true;
            o.push(k);
        }
        // 2-opt: reverse a stretch while that shortens the path.
        let mut improved = true;
        while improved {
            improved = false;
            for i in 0..n - 1 {
                for j in i + 1..n {
                    let before = (if i > 0 { d[o[i - 1]][o[i]] } else { 0.0 })
                        + (if j + 1 < n { d[o[j]][o[j + 1]] } else { 0.0 });
                    let after = (if i > 0 { d[o[i - 1]][o[j]] } else { 0.0 })
                        + (if j + 1 < n { d[o[i]][o[j + 1]] } else { 0.0 });
                    if after + 1e-6 < before {
                        o[i..=j].reverse();
                        improved = true;
                    }
                }
            }
        }
        let l = len(&o);
        if best.as_ref().is_none_or(|(b, _)| l < *b) {
            best = Some((l, o));
        }
    }
    best.map(|(_, o)| o).unwrap_or_default()
}

/// `true` if `net` may be planned as a daisy chain (`net_connections` with `daisy`): a
/// plain signal net, as the board checker's strict tee rule judges anchors (not a
/// supply: `drc::layout::strict_power`), without copper areas, not a differential pair
/// leg, and with no delay or length goal (match group, length window) or rise time (those
/// are chained already, end-attached, by `net_connections`).
pub(crate) fn daisy_chainable(board: &Board, net: NetId) -> bool {
    !router_core::drc::layout::strict_power(board, net)
        && board.areas_of(net).is_empty()
        && board.diff_pair_of(net).is_none()
        && board.rules.class(board.net(net).class).rise_time_ps.is_none()
        && !board.match_groups.iter().any(|g| g.nets.contains(&net) || g.reference == Some(net))
        && !board.length_windows.iter().any(|w| w.nets.contains(&net))
}

/// What a non-capacitor island pays (nm) to reach a pour put back for decoupling drops.
const POUR_JOIN_PENALTY: f64 = 5_000_000.0;

/// Islands `net_connections` joins, and the pours it adds for decoupling drops (`None`
/// when there is nothing to join).
///
/// Decoupling on a board of pours: a capacitor pad over a pour of its net on the other
/// side drops to it by its own via rather than joining its neighbours' tracks (one via
/// per capacitor; a shared one adds their inductance). Such a pour is a node only
/// capacitors reach at their distance; other islands reach it at `POUR_JOIN_PENALTY`
/// more, so one drop ties it into the tree and ordinary pads still join pad to pad.
/// Planning that leaves pours on routable layers out puts the pour back for this
/// (`decap_pours`); planning on the pours as poured without their loose pieces
/// (`!bare_areas`, a pour-fed supply net) keeps the loose pieces capacitors sit over
/// (`decap_pieces`): a piece that already holds an item is an island like any other,
/// which capacitors over it reach at their distance anyway. The result is judged on the
/// pours as poured (`net_islands`) and the pour repair reconnects what routes cut.
fn planned_islands(
    board: &Board,
    net: NetId,
    items: &[ItemRef],
    trust_pours: bool,
    decap_drops: bool,
    bare_areas: bool,
) -> Option<(Vec<Island>, Vec<Island>)> {
    let mut groups = if trust_pours { net_islands(board, items) } else { planning_islands(board, items) };
    // Pieces of copper area that hold no item need no connection when they are not asked
    // for (a pour's loose pieces: the EDA tool drops them on refill).
    let mut loose = Vec::new();
    if !bare_areas {
        let (held, bare): (Vec<Island>, Vec<Island>) = groups.into_iter().partition(|g| !g.items.is_empty());
        groups = held;
        loose = bare;
    }
    if groups.len() < 2 {
        return None;
    }
    let pours = if !decap_drops {
        Vec::new()
    } else if !trust_pours {
        decap_pours(board, net, &groups)
    } else if !bare_areas {
        decap_pieces(board, net, &groups, loose.into_iter().flat_map(|g| g.areas).collect())
    } else {
        Vec::new()
    };
    Some((groups, pours))
}

/// `true` if planning `net` would put a pour back for decoupling drops (planned as
/// `net_connections` with `trust_pours` and `bare_areas` plans it).
pub(crate) fn plans_decap_drops(
    board: &Board,
    net: NetId,
    items: &[ItemRef],
    trust_pours: bool,
    bare_areas: bool,
) -> bool {
    if items.is_empty() || board.areas_of(net).is_empty() {
        return false;
    }
    planned_islands(board, net, items, trust_pours, true, bare_areas).is_some_and(|(_, pours)| !pours.is_empty())
}

/// Capacitor pads of `net` in `island` (two-pad `C…` parts).
fn decap_pads(board: &Board, net: NetId, island: &Island) -> Vec<router_core::ids::PadId> {
    island
        .items
        .iter()
        .filter_map(|&it| match it {
            ItemRef::Pad(p)
                if board.pad(p).net == Some(net) && router_core::drc::is_capacitor(board, board.pad(p).component) =>
            {
                Some(p)
            }
            _ => None,
        })
        .collect()
}

/// Pours of `net` on routable layers that a capacitor pad of an island without areas sits
/// over from another layer, as islands of their own, for a net whose areas are all zones
/// (a net with a plane layer drops to the plane already).
fn decap_pours(board: &Board, net: NetId, groups: &[Island]) -> Vec<Island> {
    decap_pieces(board, net, groups, board.areas_of(net))
}

/// Of `candidates` (copper areas of `net`: whole zones, or loose pieces of their pours),
/// those on routable layers that a capacitor pad of an island without areas sits over
/// from another layer, as islands of their own; none when the net has a plane layer.
fn decap_pieces(board: &Board, net: NetId, groups: &[Island], candidates: Vec<CopperArea>) -> Vec<Island> {
    let areas = board.areas_of(net);
    if areas.is_empty() || areas.iter().any(|a| a.zone.is_none()) {
        return Vec::new();
    }
    let routable = board.stackup().routable();
    let pads: Vec<_> = groups.iter().filter(|g| g.areas.is_empty()).flat_map(|g| decap_pads(board, net, g)).collect();
    candidates
        .into_iter()
        .filter(|a| routable.contains(a.layer))
        .filter(|a| {
            pads.iter().any(|&p| {
                let pad = board.pad(p);
                !pad.shapes.iter().any(|(l, _)| *l == a.layer) && a.contains(pad.position)
            })
        })
        .map(|a| Island { items: Vec::new(), areas: vec![a] })
        .collect()
}

/// `true` if the net has copper areas (zones or a plane layer): its lone vias may be
/// deliberate plane connections.
pub(crate) fn is_plane_net(board: &Board, net: NetId) -> bool {
    !board.areas_of(net).is_empty()
}

#[cfg(test)]
mod tests {
    use super::chain_order;

    fn dists(p: &[(f64, f64)]) -> Vec<Vec<f64>> {
        p.iter().map(|a| p.iter().map(|b| ((a.0 - b.0).powi(2) + (a.1 - b.1).powi(2)).sqrt()).collect()).collect()
    }

    fn length(d: &[Vec<f64>], o: &[usize]) -> f64 {
        o.windows(2).map(|w| d[w[0]][w[1]]).sum()
    }

    /// The chain visits every island once and, on a line, runs end to end.
    #[test]
    fn chain_order_is_the_short_open_path() {
        let d = dists(&[(5.0, 0.0), (0.0, 0.0), (9.0, 0.0), (2.0, 0.0), (7.0, 0.0)]);
        let o = chain_order(&d);
        assert_eq!(o.len(), 5);
        assert!((length(&d, &o) - 9.0).abs() < 1e-9, "{o:?}");
        // A star: the open path runs along the bar and leaves it once for the arm
        // (A-B-C, then C or A to D).
        let d = dists(&[(10.0, 10.0), (6.0, 10.0), (14.0, 10.0), (10.0, 14.5)]);
        let o = chain_order(&d);
        assert!((length(&d, &o) - (8.0 + (16.0f64 + 20.25).sqrt())).abs() < 1e-6, "{o:?}");
        // Above the exact limit: greedy + 2-opt still finds the line.
        let pts: Vec<(f64, f64)> = (0..20).map(|k| (((k * 7) % 20) as f64, 0.0)).collect();
        let d = dists(&pts);
        let o = chain_order(&d);
        let mut seen = o.clone();
        seen.sort_unstable();
        assert_eq!(seen, (0..20).collect::<Vec<_>>());
        assert!((length(&d, &o) - 19.0).abs() < 1e-9, "{o:?}");
    }
}
