//! Net connectivity: copper islands (union-find over touching items) and the ratsnest
//! (minimum spanning tree of air-wires between islands).

use std::collections::HashMap;
use std::sync::Arc;

use serde::{Deserialize, Serialize};
use slotmap::SecondaryMap;

use crate::board::{Board, CopperArea};
use crate::fill::Fill;
use crate::geom::Point;
use crate::ids::{ItemRef, NetId, ZoneId};

/// An unrouted connection between two copper islands of the same net.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Airwire {
    /// Net.
    pub net: NetId,
    /// Start point (on an item of one island).
    pub from: Point,
    /// End point (on an item of the other island).
    pub to: Point,
    /// Item the air-wire starts at.
    pub from_item: ItemRef,
    /// Item the air-wire ends at.
    pub to_item: ItemRef,
}

/// Connectivity summary of a board.
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct Ratsnest {
    /// All air-wires, grouped by net in net order.
    pub airwires: Vec<Airwire>,
    /// Nets with at least two pads.
    pub routable_nets: usize,
    /// Nets whose copper is not yet a single island.
    pub incomplete_nets: usize,
}

struct UnionFind(Vec<usize>);

impl UnionFind {
    fn new(n: usize) -> Self {
        UnionFind((0..n).collect())
    }
    fn find(&mut self, mut i: usize) -> usize {
        while self.0[i] != i {
            self.0[i] = self.0[self.0[i]];
            i = self.0[i];
        }
        i
    }
    fn union(&mut self, a: usize, b: usize) {
        let (ra, rb) = (self.find(a), self.find(b));
        if ra != rb {
            self.0[ra.max(rb)] = ra.min(rb);
        }
    }
}

/// All copper items of every net (pads in net order, then tracks, then vias).
pub fn items_by_net(board: &Board) -> SecondaryMap<NetId, Vec<ItemRef>> {
    let mut map: SecondaryMap<NetId, Vec<ItemRef>> = SecondaryMap::new();
    for (id, net) in board.nets() {
        map.insert(id, net.pads.iter().map(|&p| ItemRef::Pad(p)).collect());
    }
    for (id, t) in board.tracks() {
        if let Some(v) = map.get_mut(t.net) {
            v.push(ItemRef::Track(id));
        }
    }
    for (id, v) in board.vias() {
        if let Some(list) = map.get_mut(v.net) {
            list.push(ItemRef::Via(id));
        }
    }
    map
}

/// A copper island of one net: connected items plus the copper areas (zones, plane fills)
/// they touch.
#[derive(Clone, Debug, PartialEq)]
pub struct Island {
    /// Items (pads, tracks, vias).
    pub items: Vec<ItemRef>,
    /// Copper areas joining the items. An area that no item touches forms an island of its
    /// own (no items), so routers can connect to it.
    pub areas: Vec<CopperArea>,
}

/// Partitions the given same-net items into electrically connected islands (items that
/// overlap or touch on a shared layer). Islands are ordered by their first item.
pub fn islands(board: &Board, items: &[ItemRef]) -> Vec<Vec<ItemRef>> {
    net_islands(board, items).into_iter().filter(|i| !i.items.is_empty()).map(|i| i.items).collect()
}

/// [`islands`] including copper areas: items of the net that touch one of its zones or
/// plane fills are connected through it. Areas no item touches come last, as islands
/// without items.
pub fn net_islands(board: &Board, items: &[ItemRef]) -> Vec<Island> {
    islands_where(board, items, &|_| true, None)
}

/// Zone pours computed once and reused, by zone. A zone's pour ([`Fill::of`]) does not
/// depend on its own net's copper, so the fills of a net's zones stay valid while only
/// that net's copper changes (a net routed again alone).
pub type FillCache = HashMap<ZoneId, Arc<Fill>>;

/// The pours of `net`'s zones on `board` as it stands, for [`net_islands_with`].
pub fn zone_fills(board: &Board, net: NetId) -> FillCache {
    board.areas_of(net).into_iter().filter_map(|a| a.zone.map(|z| (z, Arc::new(Fill::of(board, &a))))).collect()
}

/// [`net_islands`] with the zones' pours taken from `fills` where it has them (poured
/// afresh otherwise). Valid while no other net's copper near the zones has changed since
/// the fills were made.
pub fn net_islands_with(board: &Board, items: &[ItemRef], fills: &FillCache) -> Vec<Island> {
    islands_where(board, items, &|_| true, Some(fills))
}

/// [`islands`] without zone pours: only plane layers join items through copper areas.
/// For stages that must not rely on a pour's modelled fill reaching a spot (KiCad's fill
/// may leave it out after clearances).
pub fn copper_islands(board: &Board, items: &[ItemRef]) -> Vec<Vec<ItemRef>> {
    islands_where(board, items, &|a| a.zone.is_none(), None)
        .into_iter()
        .filter(|i| !i.items.is_empty())
        .map(|i| i.items)
        .collect()
}

/// [`net_islands`] for planning a board's routing: zones on routable layers do not count.
/// Routing lays tracks across them, the pour is cut up, and what it joined before is open
/// afterwards; only areas the router cannot enter (plane layers) are still there when it
/// is done.
pub fn planning_islands(board: &Board, items: &[ItemRef]) -> Vec<Island> {
    let routable = board.stackup().routable();
    islands_where(board, items, &|a| a.zone.is_none() || !routable.contains(a.layer), None)
}

fn islands_where(
    board: &Board,
    items: &[ItemRef],
    keep: &dyn Fn(&CopperArea) -> bool,
    fills: Option<&FillCache>,
) -> Vec<Island> {
    let local: HashMap<ItemRef, usize> = items.iter().enumerate().map(|(i, &it)| (it, i)).collect();
    let mut uf = UnionFind::new(items.len());
    // Pads connected inside their component.
    for &(a, b) in board.pad_links() {
        if let (Some(&i), Some(&j)) = (local.get(&ItemRef::Pad(a)), local.get(&ItemRef::Pad(b))) {
            uf.union(i, j);
        }
    }
    // Copper areas. A plane layer is one area. A zone is poured first (`fill`): each piece
    // other copper leaves of it is an area of its own, and only items a piece reaches are
    // joined by it. A zone no item reaches at all stands as its largest piece, so a router
    // can still connect it; other pieces without items are islands of copper the EDA tool
    // removes, and are left out.
    let net = items.first().and_then(|&it| board.item_net(it));
    let mut areas: Vec<CopperArea> = Vec::new();
    for area in net.map(|n| board.areas_of(n)).unwrap_or_default().into_iter().filter(|a| keep(a)) {
        if area.zone.is_none() {
            areas.push(area);
            continue;
        }
        let fill = match area.zone.and_then(|z| fills?.get(&z)) {
            Some(f) => f.clone(),
            None => Arc::new(Fill::of(board, &area)),
        };
        let mut touched: Vec<u32> = Vec::new();
        for other in board.query_rect(area.layer, area.outline.bbox()) {
            if !local.contains_key(&other) {
                continue;
            }
            if let Some(os) = board.item_shape(other, area.layer) {
                for id in fill.pieces_touching(&os) {
                    if !touched.contains(&id) {
                        touched.push(id);
                    }
                }
            }
        }
        touched.sort_unstable();
        if touched.is_empty() {
            touched.extend(fill.largest());
        }
        for id in touched {
            areas.push(CopperArea { piece: Some(crate::fill::Piece { fill: fill.clone(), id }), ..area.clone() });
        }
    }
    // Item each area attaches to (all items touching an area join one island).
    let mut area_item: Vec<Option<usize>> = vec![None; areas.len()];
    for (a, area) in areas.iter().enumerate() {
        for other in board.query_rect(area.layer, area.outline.bbox()) {
            let Some(&j) = local.get(&other) else { continue };
            if board.item_shape(other, area.layer).is_some_and(|os| area.touches(&os)) {
                match area_item[a] {
                    None => area_item[a] = Some(j),
                    Some(f) => uf.union(f, j),
                }
            }
        }
    }
    for (i, &item) in items.iter().enumerate() {
        for layer in board.item_layers(item).iter() {
            let Some(shape) = board.item_shape(item, layer) else { continue };
            for other in board.query_rect(layer, shape.bbox()) {
                let Some(&j) = local.get(&other) else { continue };
                if j <= i || uf.find(i) == uf.find(j) {
                    continue;
                }
                if let Some(os) = board.item_shape(other, layer) {
                    if shape.intersects(&os) {
                        uf.union(i, j);
                    }
                }
            }
        }
    }
    let mut groups: Vec<Island> = Vec::new();
    let mut root_to_group: HashMap<usize, usize> = HashMap::new();
    for (i, &item) in items.iter().enumerate() {
        let r = uf.find(i);
        let g = *root_to_group.entry(r).or_insert_with(|| {
            groups.push(Island { items: Vec::new(), areas: Vec::new() });
            groups.len() - 1
        });
        groups[g].items.push(item);
    }
    for (area, at) in areas.into_iter().zip(area_item) {
        match at {
            Some(i) => {
                let g = root_to_group[&uf.find(i)];
                groups[g].areas.push(area);
            }
            None => groups.push(Island { items: Vec::new(), areas: vec![area] }),
        }
    }
    groups
}

fn anchor_points(board: &Board, item: ItemRef) -> Vec<Point> {
    match item {
        ItemRef::Track(id) => {
            let s = board.track(id).seg;
            vec![s.a, s.b]
        }
        _ => vec![board.item_anchor(item)],
    }
}

/// Computes the ratsnest: per net, a Euclidean minimum spanning tree over its copper
/// islands (Prim's algorithm on island-to-island anchor distances).
pub fn ratsnest(board: &Board) -> Ratsnest {
    let by_net = items_by_net(board);
    let mut out = Ratsnest::default();
    for (net_id, net) in board.nets() {
        if net.pads.len() < 2 {
            continue;
        }
        out.routable_nets += 1;
        let groups = islands(board, &by_net[net_id]);
        if groups.len() < 2 {
            continue;
        }
        out.incomplete_nets += 1;
        let pts: Vec<Vec<(Point, ItemRef)>> = groups
            .iter()
            .map(|g| g.iter().flat_map(|&it| anchor_points(board, it).into_iter().map(move |p| (p, it))).collect())
            .collect();
        let closest = |a: usize, b: usize| {
            let mut best = (i128::MAX, pts[a][0], pts[b][0]);
            for &pa in &pts[a] {
                for &pb in &pts[b] {
                    let d = pa.0.dist2(pb.0);
                    if d < best.0 {
                        best = (d, pa, pb);
                    }
                }
            }
            best
        };
        // Prim: grow the tree from island 0.
        let n = groups.len();
        let mut in_tree = vec![false; n];
        in_tree[0] = true;
        let mut best: Vec<_> = (0..n).map(|j| closest(0, j)).collect();
        for _ in 1..n {
            let next = (0..n)
                .filter(|&j| !in_tree[j])
                .min_by_key(|&j| best[j].0)
                .expect("at least one island outside the tree");
            let (_, from, to) = best[next];
            out.airwires.push(Airwire { net: net_id, from: from.0, to: to.0, from_item: from.1, to_item: to.1 });
            in_tree[next] = true;
            for j in 0..n {
                if !in_tree[j] {
                    let c = closest(next, j);
                    if c.0 < best[j].0 {
                        best[j] = c;
                    }
                }
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::board::{FixedState, Footprint, FootprintPin, Padstack, Placement};
    use crate::geom::{Polygon, Rect, Shape};
    use crate::layer::{LayerId, Stackup};
    use crate::rules::{LayerRule, NetClass, Rules};
    use crate::units::{MM, UM};

    #[test]
    fn islands_and_airwires() {
        let rules = Rules::new(NetClass::new("DEFAULT", LayerRule::new(100 * UM, 100 * UM)));
        let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(30 * MM, 30 * MM)));
        let mut b = Board::new("conn", Stackup::kicad_signal(2), rules, outline);
        let ps = b.add_padstack(Padstack::smd("c", LayerId(0), Shape::circle(Point::ORIGIN, 300 * UM)));
        let fp = b.add_footprint(Footprint {
            name: "TP".into(),
            pins: vec![FootprintPin { name: "1".into(), padstack: ps, offset: Point::ORIGIN, rotation_mdeg: 0 }],
            courtyard: None,
        });
        let n = b.add_net("N", None).unwrap();
        for (i, x) in [2, 10, 20, 28].into_iter().enumerate() {
            b.place_component(format!("TP{i}"), fp, Placement::front(Point::new(x * MM, 5 * MM), 0)).unwrap();
            let pad = b.pad_by_pin(&format!("TP{i}"), "1").unwrap();
            b.connect_pad(pad, n).unwrap();
        }
        let r = ratsnest(&b);
        assert_eq!(r.airwires.len(), 3);
        assert_eq!(r.incomplete_nets, 1);
        // MST over collinear points connects neighbours.
        let total: f64 = r.airwires.iter().map(|a| a.from.dist(a.to)).sum();
        assert!((total - 26.0 * MM as f64).abs() < 1.0);

        // Route TP0 -> TP1 with a track: one fewer air-wire.
        b.add_track(
            n,
            LayerId(0),
            Point::new(2 * MM, 5 * MM),
            Point::new(10 * MM, 5 * MM),
            100 * UM,
            FixedState::Unfixed,
        )
        .unwrap();
        assert_eq!(ratsnest(&b).airwires.len(), 2);
        // A track on the other layer does not touch SMD pads.
        b.add_track(
            n,
            LayerId(1),
            Point::new(10 * MM, 5 * MM),
            Point::new(20 * MM, 5 * MM),
            100 * UM,
            FixedState::Unfixed,
        )
        .unwrap();
        let items = items_by_net(&b);
        assert_eq!(islands(&b, &items[n]).len(), 4);
        assert_eq!(ratsnest(&b).airwires.len(), 3, "dangling bottom track is its own island");
    }

    /// A zone's pour does not depend on its own net's copper, so fills cached before that
    /// net changes still judge it afterwards (what the cleanup reroute relies on).
    #[test]
    fn cached_fills_survive_own_net_changes() {
        use crate::board::Zone;
        let rules = Rules::new(NetClass::new("DEFAULT", LayerRule::new(100 * UM, 100 * UM)));
        let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(30 * MM, 30 * MM)));
        let mut b = Board::new("fills", Stackup::kicad_signal(2), rules, outline);
        let ps = b.add_padstack(Padstack::smd("c", LayerId(0), Shape::circle(Point::ORIGIN, 300 * UM)));
        let fp = b.add_footprint(Footprint {
            name: "TP".into(),
            pins: vec![FootprintPin { name: "1".into(), padstack: ps, offset: Point::ORIGIN, rotation_mdeg: 0 }],
            courtyard: None,
        });
        let n = b.add_net("N", None).unwrap();
        let m = b.add_net("M", None).unwrap();
        for (i, x) in [2, 28].into_iter().enumerate() {
            b.place_component(format!("TP{i}"), fp, Placement::front(Point::new(x * MM, 5 * MM), 0)).unwrap();
            let pad = b.pad_by_pin(&format!("TP{i}"), "1").unwrap();
            b.connect_pad(pad, n).unwrap();
        }
        let zone = b
            .add_zone(Zone {
                name: None,
                net: n,
                layer: LayerId(0),
                outline: Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(30 * MM, 10 * MM))),
                priority: 0,
                holes: Vec::new(),
                thermal: None,
                hatched: false,
                clearance: None,
                min_thickness: None,
                remove_islands: None,
            })
            .unwrap();
        // Another net's track cuts the pour in two.
        let (l, w, u) = (LayerId(0), 100 * UM, FixedState::Unfixed);
        b.add_track(m, l, Point::new(15 * MM, 0), Point::new(15 * MM, 10 * MM), w, u).unwrap();
        let fills = zone_fills(&b, n);
        assert_eq!(fills.len(), 1);
        let count = |b: &Board| net_islands(b, &items_by_net(b)[n]).len();
        let cached = |b: &Board| net_islands_with(b, &items_by_net(b)[n], &fills).len();
        assert_eq!((count(&b), cached(&b)), (2, 2));
        // The net's own copper changes: the cached pour still matches a fresh one.
        b.add_track(n, l, Point::new(2 * MM, 5 * MM), Point::new(12 * MM, 5 * MM), w, u).unwrap();
        b.add_track(n, LayerId(1), Point::new(2 * MM, 8 * MM), Point::new(28 * MM, 8 * MM), w, u).unwrap();
        // (The back track touches nothing: an island of its own.)
        assert_eq!((count(&b), cached(&b)), (3, 3));
        let area = b.areas_of(n).into_iter().find(|a| a.zone == Some(zone)).unwrap();
        let fresh = Fill::of(&b, &area);
        let old = &fills[&zone];
        for j in 0..100 {
            for i in 0..300 {
                let p = Point::new(i * 100 * UM + 50 * UM, j * 100 * UM + 50 * UM);
                assert_eq!(fresh.piece_at(p), old.piece_at(p), "at {p:?}");
            }
        }
    }
}
