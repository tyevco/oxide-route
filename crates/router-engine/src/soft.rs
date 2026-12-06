//! The router's tentative geometry, kept apart from the board during negotiation.
//!
//! PathFinder lets nets overlap while it negotiates. Routed segments and vias therefore live
//! in this index (one R*-tree per layer) instead of the board: the board only holds fixed
//! copper (pads, escapes, user-locked wiring), which is a hard obstacle, while overlaps with
//! other nets' tentative geometry are counted and priced. Clearance uses the board's own
//! rule ([`Board::effective_clearance`]: class, layer, neck-down and diff-pair gap).

use std::collections::{BTreeSet, HashMap};

use router_core::geom::Core;
use router_core::ids::NetId;
use router_core::units::Coord;
use router_core::{Board, LayerId, Point, Shape};
use rstar::{AABB, RTree, RTreeObject};

/// One piece of tentative copper.
#[derive(Clone, Debug)]
pub(crate) struct SoftItem {
    pub net: NetId,
    pub conn: usize,
    pub layer: LayerId,
    pub shape: Shape,
    /// For a via's copper: the diameter of its hole.
    pub hole: Option<Coord>,
}

impl SoftItem {
    /// Anchor used for the neck-down test (same convention as `Board::item_anchor`).
    pub fn anchor(&self) -> Point {
        shape_anchor(&self.shape)
    }
}

pub(crate) fn shape_anchor(s: &Shape) -> Point {
    match &s.core {
        Core::Point(p) => *p,
        Core::Segment(seg) => seg.a.midpoint(seg.b),
        Core::Polygon(p) => p.bbox().center(),
    }
}

#[derive(Clone, Debug, PartialEq)]
struct Entry {
    env: AABB<[Coord; 2]>,
    id: usize,
}

impl RTreeObject for Entry {
    type Envelope = AABB<[Coord; 2]>;
    fn envelope(&self) -> Self::Envelope {
        self.env
    }
}

/// `true` if one of `items`, the copper of tentative vias, is a via of `net` other than one
/// at `p` itself whose hole a hole of diameter `hole` at `p` through `layers` would
/// overlap or come within `gap` of. An item without a hole size is taken to be drilled
/// like the new via. Holes meet only where the vias share a dielectric: two layers.
pub(crate) fn holes_meet<'a>(
    items: impl Iterator<Item = &'a SoftItem>,
    net: NetId,
    p: Point,
    hole: Coord,
    gap: Coord,
    layers: &[LayerId],
) -> bool {
    let mut seen: Vec<Point> = Vec::new();
    for other in items.filter(|it| it.net == net && layers.contains(&it.layer)) {
        let at = other.anchor();
        let need = ((hole + other.hole.unwrap_or(hole)) / 2 + gap) as i128;
        if at == p || (at - p).norm2() >= need * need {
            continue;
        }
        if seen.contains(&at) {
            return true;
        }
        seen.push(at);
    }
    false
}

/// Per-layer index of tentative copper.
#[derive(Clone, Debug)]
pub(crate) struct SoftIndex {
    trees: Vec<RTree<Entry>>,
    items: Vec<Option<SoftItem>>,
    free: Vec<usize>,
    by_conn: HashMap<usize, Vec<usize>>,
    reach: Coord,
}

impl SoftIndex {
    pub fn new(layers: usize, reach: Coord) -> Self {
        SoftIndex {
            trees: (0..layers).map(|_| RTree::new()).collect(),
            items: Vec::new(),
            free: Vec::new(),
            by_conn: HashMap::new(),
            reach,
        }
    }

    pub fn insert(&mut self, item: SoftItem) -> usize {
        let env = item.shape.bbox().to_aabb();
        let layer = item.layer.idx();
        let conn = item.conn;
        let id = match self.free.pop() {
            Some(id) => {
                self.items[id] = Some(item);
                id
            }
            None => {
                self.items.push(Some(item));
                self.items.len() - 1
            }
        };
        self.trees[layer].insert(Entry { env, id });
        self.by_conn.entry(conn).or_default().push(id);
        id
    }

    /// Removes every item of a connection.
    pub fn remove_conn(&mut self, conn: usize) {
        for id in self.by_conn.remove(&conn).unwrap_or_default() {
            if let Some(item) = self.items[id].take() {
                self.trees[item.layer.idx()].remove(&Entry { env: item.shape.bbox().to_aabb(), id });
                self.free.push(id);
            }
        }
    }

    pub fn items(&self) -> impl Iterator<Item = (usize, &SoftItem)> {
        self.items.iter().enumerate().filter_map(|(i, it)| it.as_ref().map(|it| (i, it)))
    }

    /// Items of other nets that `shape` (net `net`, on `layer`) would violate clearance with.
    pub fn conflicts<'a>(
        &'a self,
        board: &'a Board,
        shape: &'a Shape,
        layer: LayerId,
        net: NetId,
    ) -> impl Iterator<Item = (usize, &'a SoftItem)> + 'a {
        let anchor = shape_anchor(shape);
        let env = shape.bbox().inflate(self.reach).to_aabb();
        self.trees[layer.idx()].locate_in_envelope_intersecting(env).filter_map(move |e| {
            let other = self.items[e.id].as_ref()?;
            if other.net == net {
                return None;
            }
            let required = board.effective_clearance(layer, Some(net), Some(other.net), anchor, other.anchor());
            (!shape.clearance_ok(&other.shape, required)).then_some((e.id, other))
        })
    }

    /// `true` if a tentative via of `net` other than one at `p` itself has a hole that a
    /// hole of diameter `hole` at `p` through `layers` would overlap, or come within `gap`
    /// of. Two vias of one net drilled into each other are never wanted: the second route
    /// uses the first one's via (at `p` exactly) or keeps its distance. Holes meet only
    /// where the vias share a dielectric, that is two layers.
    pub fn own_hole_near(&self, net: NetId, p: Point, hole: Coord, gap: Coord, layers: &[LayerId]) -> bool {
        let reach = hole / 2 + gap;
        let env = AABB::from_corners([p.x - reach, p.y - reach], [p.x + reach, p.y + reach]);
        let near = layers
            .iter()
            .filter_map(|l| self.trees.get(l.idx()))
            .flat_map(|tree| tree.locate_in_envelope_intersecting(env).filter_map(|e| self.items[e.id].as_ref()));
        holes_meet(near.filter(|it| it.hole.is_some()), net, p, hole, gap, layers)
    }

    /// Number of other-net items `shape` conflicts with.
    pub fn count(&self, board: &Board, shape: &Shape, layer: LayerId, net: NetId) -> usize {
        self.conflicts(board, shape, layer, net).count()
    }

    /// Every connection involved in at least one conflict, plus the conflicting items.
    pub fn conflict_set(&self, board: &Board) -> (BTreeSet<usize>, Vec<usize>) {
        let mut conns = BTreeSet::new();
        let mut items = Vec::new();
        for (id, it) in self.items() {
            let mut hit = false;
            for (_, other) in self.conflicts(board, &it.shape, it.layer, it.net) {
                conns.insert(other.conn);
                hit = true;
            }
            if hit {
                conns.insert(it.conn);
                items.push(id);
            }
        }
        (conns, items)
    }

    pub fn item(&self, id: usize) -> Option<&SoftItem> {
        self.items.get(id).and_then(Option::as_ref)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use router_core::units::UM;

    /// A tentative via's hole is in the way of another via of its net beside it, not of one
    /// at the same point, not of another net's (copper clearance sees to those), and not
    /// of a via in another dielectric.
    #[test]
    fn own_holes_are_found_by_distance_and_shared_dielectric() {
        use router_core::rules::{LayerRule, NetClass, Rules};
        use router_core::{Polygon, Rect, Stackup};
        let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(10_000 * UM, 10_000 * UM)));
        let rules = Rules::new(NetClass::new("default", LayerRule::new(150 * UM, 150 * UM)));
        let mut board = Board::new("holes", Stackup::kicad_signal(4), rules, outline);
        let (a, b) = (board.add_net("A", None).unwrap(), board.add_net("B", None).unwrap());
        let at = Point::new(5_000 * UM, 5_000 * UM);
        let mut soft = SoftIndex::new(4, 500 * UM);
        // A through via of net A on four layers.
        for l in 0..4 {
            soft.insert(SoftItem {
                net: a,
                conn: 0,
                layer: LayerId(l),
                shape: Shape::circle(at, 300 * UM),
                hole: Some(300 * UM),
            });
        }
        let all = [LayerId(0), LayerId(1), LayerId(2), LayerId(3)];
        let beside = |d: Coord| Point::new(at.x + d, at.y);
        assert!(soft.own_hole_near(a, beside(200 * UM), 300 * UM, 0, &all), "holes overlap");
        assert!(!soft.own_hole_near(a, beside(400 * UM), 300 * UM, 0, &all), "0.1 mm between the walls");
        assert!(soft.own_hole_near(a, beside(400 * UM), 300 * UM, 250 * UM, &all), "closer than the limit");
        assert!(!soft.own_hole_near(a, beside(600 * UM), 300 * UM, 250 * UM, &all));
        assert!(!soft.own_hole_near(a, at, 300 * UM, 250 * UM, &all), "the same via");
        assert!(!soft.own_hole_near(b, beside(200 * UM), 300 * UM, 250 * UM, &all), "another net's");
        // A microvia that only shares the top pad's layer with nothing below it: one
        // common layer is no common dielectric.
        assert!(!soft.own_hole_near(a, beside(150 * UM), 100 * UM, 0, &all[..1]));
        assert!(soft.own_hole_near(a, beside(150 * UM), 100 * UM, 0, &all[..2]));
    }
}
