//! What has to be connected: copper islands per net, their access points and the
//! minimum-spanning-tree connections between them.
//!
//! An island that contains a BGA escape (an `EscapeLocked` track with a free end) is only
//! accessible at that free end — the escape terminal — so routes start where the fanout
//! left off instead of cutting back into the BGA. Other islands are accessible at pad
//! centres, vias and free track ends.

use std::collections::HashMap;

use std::sync::Arc;

use router_core::board::ProbeKind;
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
}

impl Access {
    pub fn at(point: Point, layers: LayerSet, escape: bool) -> Self {
        Access { point, layers, escape, area: None, pad_width: None }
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

/// Connections needed to join the islands of `net` (Prim's minimum spanning tree). Copper
/// areas (zones, plane fills) are islands too, so pads can drop straight into a plane;
/// areas are only ever destinations.
pub(crate) fn net_connections(board: &Board, net: NetId, items: &[ItemRef], trust_pours: bool) -> Vec<Conn> {
    let groups = if trust_pours { net_islands(board, items) } else { planning_islands(board, items) };
    if groups.len() < 2 {
        return Vec::new();
    }
    let access: Vec<Vec<Access>> = groups.iter().map(|g| access_of(board, g)).collect();
    let n = access.len();
    let mut in_tree = vec![false; n];
    let mut best = vec![(f64::INFINITY, 0usize); n];
    in_tree[0] = true;
    for j in 1..n {
        best[j] = (island_distance(&access[0], &access[j]), 0);
    }
    let mut out = Vec::new();
    for _ in 1..n {
        let Some(j) = (0..n).filter(|&j| !in_tree[j]).min_by(|&a, &b| best[a].0.total_cmp(&best[b].0).then(a.cmp(&b)))
        else {
            break;
        };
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
                let d = island_distance(&access[j], &access[k]);
                if d < best[k].0 {
                    best[k] = (d, j);
                }
            }
        }
    }
    out
}

/// `true` if the net has copper areas (zones or a plane layer): its lone vias may be
/// deliberate plane connections.
pub(crate) fn is_plane_net(board: &Board, net: NetId) -> bool {
    !board.areas_of(net).is_empty()
}
