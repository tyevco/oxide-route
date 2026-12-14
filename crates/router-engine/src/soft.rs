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
    /// Hole diameter of a via's copper (`None` for tracks): holes keep
    /// `min_hole_to_hole` from each other whatever their nets.
    pub drill: Option<Coord>,
}

impl SoftItem {
    /// Anchor used for the neck-down test (same convention as `Board::item_anchor`).
    pub fn anchor(&self) -> Point {
        shape_anchor(&self.shape)
    }
}

/// `true` if segments `a→b` and `c→d` are parallel, overlap along their length, and lie
/// within `dist` of each other (centre lines).
pub(crate) fn beside(a: Point, b: Point, c: Point, d: Point, dist: Coord) -> bool {
    let (u, v) = (b - a, d - c);
    let (ux, uy, vx, vy) = (u.x as i128, u.y as i128, v.x as i128, v.y as i128);
    if ux * vy - uy * vx != 0 || (ux == 0 && uy == 0) {
        return false;
    }
    let len2 = ux * ux + uy * uy;
    // Projections of c and d on a→b, as fractions of len2.
    let t = |p: Point| ((p.x - a.x) as i128) * ux + ((p.y - a.y) as i128) * uy;
    let (tc, td) = (t(c), t(d));
    if tc.max(td) <= 0 || tc.min(td) >= len2 {
        return false;
    }
    // Distance of c from the line a→b.
    let cross = ((c.x - a.x) as i128) * uy - ((c.y - a.y) as i128) * ux;
    let dist = dist as i128;
    cross * cross < dist * dist * len2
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

    /// `true` if a tentative track of a net other than `own` runs parallel to `a→b` on
    /// `layer`, overlapping it along its length, within `gap` edge to edge (`half` is half
    /// the new track's width).
    pub fn runs_beside(&self, layer: LayerId, a: Point, b: Point, half: Coord, gap: Coord, own: [NetId; 2]) -> bool {
        let reach = gap + half + self.reach;
        let env =
            router_core::Rect::new(Point::new(a.x.min(b.x), a.y.min(b.y)), Point::new(a.x.max(b.x), a.y.max(b.y)))
                .inflate(reach)
                .to_aabb();
        self.trees[layer.idx()].locate_in_envelope_intersecting(env).any(|e| {
            let Some(o) = self.items[e.id].as_ref() else { return false };
            if own.contains(&o.net) || o.drill.is_some() {
                return false;
            }
            let Core::Segment(s) = &o.shape.core else { return false };
            crate::soft::beside(a, b, s.a, s.b, half + o.shape.inflate + gap)
        })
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
            // A via's drill keeps the hole clearance whatever its pad clearance allows.
            let hc = board.rules.limits.min_hole_clearance;
            let hole = |d: Coord| !shape.clearance_ok(&Shape::circle(other.anchor(), d / 2), hc);
            let clash = !shape.clearance_ok(&other.shape, required) || (hc > 0 && other.drill.is_some_and(hole));
            clash.then_some((e.id, other))
        })
    }

    /// Other nets' tentative copper on `layer` closer than `min_hole_clearance` to a drill
    /// of diameter `drill` at `p`.
    pub fn hole_copper<'a>(
        &'a self,
        board: &'a Board,
        p: Point,
        drill: Coord,
        layer: LayerId,
        net: NetId,
    ) -> impl Iterator<Item = (usize, &'a SoftItem)> + 'a {
        let hc = board.rules.limits.min_hole_clearance;
        let hole = Shape::circle(p, drill / 2);
        let r = drill / 2 + hc + self.reach;
        let env = router_core::Rect::from_center(p, r, r).to_aabb();
        self.trees[layer.idx()].locate_in_envelope_intersecting(env).filter_map(move |e| {
            let other = self.items[e.id].as_ref()?;
            (hc > 0 && other.net != net && !hole.clearance_ok(&other.shape, hc)).then_some((e.id, other))
        })
    }

    /// Same-net via items on `layer` whose holes are too close to a hole of diameter
    /// `drill` at `p` (walls nearer than `min_hole_to_hole`, or overlapping); same-net
    /// copper has no clearance, so nothing else keeps them apart. A via exactly at `p` is
    /// not one: commit merges such duplicates.
    pub fn hole_clashes<'a>(
        &'a self,
        board: &'a Board,
        p: Point,
        drill: Coord,
        layer: LayerId,
        net: NetId,
    ) -> impl Iterator<Item = (usize, &'a SoftItem)> + 'a {
        let gap = board.rules.limits.min_hole_to_hole;
        let r = drill / 2 + gap + self.reach;
        let env = router_core::Rect::from_center(p, r, r).to_aabb();
        self.trees[layer.idx()].locate_in_envelope_intersecting(env).filter_map(move |e| {
            let other = self.items[e.id].as_ref()?;
            // Other nets' vias cannot come this close without their copper clashing,
            // which `conflicts` prices already.
            let d = other.drill.filter(|_| other.net == net)?;
            let q = other.anchor();
            if q == p {
                return None;
            }
            let need = (drill / 2 + d / 2 + gap) as i128;
            ((q - p).norm2() < need * need).then_some((e.id, other))
        })
    }

    /// Via items (with a drill) on `layer` whose bounding boxes meet the square of half
    /// side `r` around `p`.
    pub fn holes_near(&self, layer: LayerId, p: Point, r: Coord) -> impl Iterator<Item = &SoftItem> + '_ {
        let env = router_core::Rect::from_center(p, r + self.reach, r + self.reach).to_aabb();
        self.trees[layer.idx()]
            .locate_in_envelope_intersecting(env)
            .filter_map(move |e| self.items[e.id].as_ref().filter(|it| it.drill.is_some()))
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
            // Same-net holes of other connections too close. A connection's own vias are
            // its search's business.
            if let Some(d) = it.drill {
                for (_, other) in self.hole_clashes(board, it.anchor(), d, it.layer, it.net) {
                    if other.conn != it.conn {
                        conns.insert(other.conn);
                        hit = true;
                    }
                }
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
