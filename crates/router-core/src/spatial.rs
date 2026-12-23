//! Per-layer R*-tree spatial index over board items.
//!
//! One `rstar` tree per copper layer stores the bounding boxes of every item present on that
//! layer (through-hole pads and vias appear in several trees). Queries return candidate
//! [`ItemRef`]s in `O(log n + k)`; callers refine them with the exact shape predicates.

use rstar::{AABB, PointDistance, RTree, RTreeObject};

use crate::geom::{Point, Rect};
use crate::ids::ItemRef;
use crate::layer::LayerId;
use crate::shared::Shared;
use crate::units::Coord;

#[derive(Clone, Debug, PartialEq)]
struct Entry {
    env: AABB<[Coord; 2]>,
    item: ItemRef,
}

impl RTreeObject for Entry {
    type Envelope = AABB<[Coord; 2]>;

    fn envelope(&self) -> Self::Envelope {
        self.env
    }
}

impl PointDistance for Entry {
    /// Squared distance from the query point to the item's bounding box (a lower bound of
    /// the distance to the item itself).
    fn distance_2(&self, p: &[Coord; 2]) -> Coord {
        self.env.distance_2(p)
    }
}

/// Spatial index with one R*-tree per copper layer.
#[derive(Clone, Debug, Default)]
pub struct SpatialIndex {
    /// Shared by clones until one changes a layer.
    trees: Vec<Shared<RTree<Entry>>>,
}

impl SpatialIndex {
    /// Creates an empty index for `layer_count` layers.
    pub fn new(layer_count: usize) -> Self {
        SpatialIndex { trees: (0..layer_count).map(|_| Shared::default()).collect() }
    }

    /// Builds an index in one pass using R*-tree bulk loading (much faster than repeated
    /// inserts for freshly loaded boards).
    pub fn bulk_load(layer_count: usize, entries: impl IntoIterator<Item = (LayerId, Rect, ItemRef)>) -> Self {
        let mut per_layer: Vec<Vec<Entry>> = (0..layer_count).map(|_| Vec::new()).collect();
        for (layer, bbox, item) in entries {
            per_layer[layer.idx()].push(Entry { env: bbox.to_aabb(), item });
        }
        SpatialIndex { trees: per_layer.into_iter().map(|e| Shared::new(RTree::bulk_load(e))).collect() }
    }

    /// Number of layers covered.
    #[inline]
    pub fn layer_count(&self) -> usize {
        self.trees.len()
    }

    /// Inserts an item's bounding box on one layer.
    pub fn insert(&mut self, layer: LayerId, bbox: Rect, item: ItemRef) {
        self.trees[layer.idx()].insert(Entry { env: bbox.to_aabb(), item });
    }

    /// Removes an item; `bbox` must equal the box it was inserted with.
    pub fn remove(&mut self, layer: LayerId, bbox: Rect, item: ItemRef) -> bool {
        self.trees[layer.idx()].remove(&Entry { env: bbox.to_aabb(), item }).is_some()
    }

    /// Items whose bounding box intersects (or touches) `rect` on `layer`.
    pub fn query(&self, layer: LayerId, rect: Rect) -> impl Iterator<Item = ItemRef> + '_ {
        self.trees[layer.idx()].locate_in_envelope_intersecting(rect.to_aabb()).map(|e| e.item)
    }

    /// Items on `layer` ordered by increasing bounding-box distance from `p`, yielding the
    /// squared bounding-box distance alongside. Useful as the candidate stream for exact
    /// nearest-obstacle searches: stop once the box distance exceeds the best exact distance.
    pub fn nearest(&self, layer: LayerId, p: Point) -> impl Iterator<Item = (ItemRef, Coord)> + '_ {
        self.trees[layer.idx()].nearest_neighbor_iter_with_distance_2([p.x, p.y]).map(|(e, d2)| (e.item, d2))
    }

    /// Number of entries on one layer.
    #[inline]
    pub fn len(&self, layer: LayerId) -> usize {
        self.trees[layer.idx()].size()
    }

    /// Total number of entries over all layers.
    pub fn total_len(&self) -> usize {
        self.trees.iter().map(|t| t.size()).sum()
    }

    /// `true` if no layer holds any entry.
    pub fn is_empty(&self) -> bool {
        self.total_len() == 0
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ids::TrackId;
    use slotmap::{KeyData, SlotMap};

    /// Tiny deterministic xorshift generator so tests need no extra dependency.
    struct Rng(u64);
    impl Rng {
        fn next(&mut self) -> u64 {
            self.0 ^= self.0 << 13;
            self.0 ^= self.0 >> 7;
            self.0 ^= self.0 << 17;
            self.0
        }
        fn range(&mut self, lo: i64, hi: i64) -> i64 {
            lo + (self.next() % (hi - lo) as u64) as i64
        }
    }

    fn random_rect(rng: &mut Rng) -> Rect {
        let x = rng.range(-50_000_000, 50_000_000);
        let y = rng.range(-50_000_000, 50_000_000);
        Rect::new(Point::new(x, y), Point::new(x + rng.range(0, 2_000_000), y + rng.range(0, 2_000_000)))
    }

    #[test]
    fn query_matches_brute_force() {
        let mut rng = Rng(0x9E37_79B9_7F4A_7C15);
        let mut keys: SlotMap<TrackId, ()> = SlotMap::with_key();
        let mut all = Vec::new();
        let mut idx = SpatialIndex::new(2);
        for i in 0..2_000 {
            let r = random_rect(&mut rng);
            let item = ItemRef::Track(keys.insert(()));
            let layer = LayerId((i % 2) as u8);
            idx.insert(layer, r, item);
            all.push((layer, r, item));
        }
        assert_eq!(idx.total_len(), 2_000);
        for _ in 0..200 {
            let q = random_rect(&mut rng).inflate(3_000_000);
            for layer in [LayerId(0), LayerId(1)] {
                let mut got: Vec<_> = idx.query(layer, q).collect();
                let mut want: Vec<_> =
                    all.iter().filter(|(l, r, _)| *l == layer && r.intersects(&q)).map(|(_, _, it)| *it).collect();
                got.sort();
                want.sort();
                assert_eq!(got, want);
            }
        }
        // Bulk loading yields the same answers.
        let bulk = SpatialIndex::bulk_load(2, all.iter().copied());
        let q = Rect::new(Point::new(-10_000_000, -10_000_000), Point::new(10_000_000, 10_000_000));
        let mut a: Vec<_> = idx.query(LayerId(0), q).collect();
        let mut b: Vec<_> = bulk.query(LayerId(0), q).collect();
        a.sort();
        b.sort();
        assert_eq!(a, b);
    }

    #[test]
    fn remove_and_nearest() {
        let t = |n: u64| ItemRef::Track(TrackId::from(KeyData::from_ffi(n | (1 << 32))));
        let mut idx = SpatialIndex::new(1);
        let l = LayerId(0);
        let r1 = Rect::from_center(Point::new(0, 0), 10, 10);
        let r2 = Rect::from_center(Point::new(100, 0), 10, 10);
        let r3 = Rect::from_center(Point::new(300, 0), 10, 10);
        idx.insert(l, r1, t(1));
        idx.insert(l, r2, t(2));
        idx.insert(l, r3, t(3));
        let order: Vec<_> = idx.nearest(l, Point::new(250, 0)).map(|(i, _)| i).collect();
        assert_eq!(order, vec![t(3), t(2), t(1)]);
        let (_, d2) = idx.nearest(l, Point::new(250, 0)).next().unwrap();
        assert_eq!(d2, 40 * 40);
        assert!(!idx.remove(l, r1, t(2)), "wrong bbox must not remove");
        assert!(idx.remove(l, r2, t(2)));
        assert_eq!(idx.len(l), 2);
        assert_eq!(idx.query(l, Rect::from_center(Point::new(100, 0), 5, 5)).count(), 0);
    }
}
