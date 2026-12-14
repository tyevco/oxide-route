//! Coarse cost-to-go fields that guide lattice searches around large obstacles.
//!
//! An A* with a straight-line (octile) heuristic spends its budget in pockets behind large
//! obstacles (board cutouts, connector key slots, long rows of pads) and in heavily
//! negotiated areas, where PathFinder's history makes every step cost far more than the
//! heuristic expects (pin fields that many connections must enter). A guide fixes both:
//!
//! * a **mask** is a coarse grid over the board recording, per cell, whether a conductor of
//!   a given radius fits at the cell centre. Only fixed copper and the board outline count,
//!   so a mask stays valid for a whole routing run and is cached;
//! * a **scale** per layer and cell is the mean congestion history of the lattice nodes in
//!   the cell, refreshed once per negotiation pass;
//! * each search runs a Dijkstra from its goal cells over mask and scale and uses the
//!   distance as its heuristic. Blocked cells are expensive rather than impassable, because
//!   a narrow passage can fall between cell centres at coarse resolution.

use std::cmp::Reverse;
use std::collections::BinaryHeap;
use std::sync::{Arc, Mutex, RwLock};

use router_core::board::ProbeKind;
use router_core::units::{Coord, MM};
use router_core::{Board, LayerId, Point, Rect, Shape};

use crate::astar::{Congestion, F};
use crate::fx::FxMap;
use crate::grid::Grid;

/// Cost multiplier of a blocked cell.
const BLOCKED: f64 = 8.0;
/// Upper bound on the number of cells (the cell size grows on large boards).
const MAX_CELLS: i64 = 40_000;

/// The coarse cell grid shared by every mask of a board.
#[derive(Clone, Copy, Debug)]
struct Cells {
    origin: Point,
    cell: Coord,
    nx: i64,
    ny: i64,
}

impl Cells {
    fn new(bb: Rect) -> Cells {
        let area = (bb.width() as f64) * (bb.height() as f64);
        let cell = ((area / MAX_CELLS as f64).sqrt() as Coord).max(MM / 2);
        Cells { origin: bb.min, cell, nx: bb.width() / cell + 1, ny: bb.height() / cell + 1 }
    }

    fn len(&self) -> usize {
        (self.nx * self.ny) as usize
    }

    fn index(&self, p: Point) -> (i64, i64) {
        (
            ((p.x - self.origin.x) / self.cell).clamp(0, self.nx - 1),
            ((p.y - self.origin.y) / self.cell).clamp(0, self.ny - 1),
        )
    }

    fn of(&self, p: Point) -> usize {
        let (i, j) = self.index(p);
        (j * self.nx + i) as usize
    }

    fn centre(&self, i: i64, j: i64) -> Point {
        Point::new(self.origin.x + i * self.cell + self.cell / 2, self.origin.y + j * self.cell + self.cell / 2)
    }
}

/// Where a conductor of one radius fits, on the coarse grid.
pub(crate) struct Mask {
    cells: Cells,
    free: Vec<bool>,
}

impl Mask {
    fn build(board: &Board, cells: Cells, layer: LayerId, radius: Coord) -> Mask {
        let edge = board.edge_clearance(layer) + radius;
        let mut free = Vec::with_capacity(cells.len());
        for j in 0..cells.ny {
            for i in 0..cells.nx {
                let c = cells.centre(i, j);
                free.push(
                    crate::grid::edge_ok(board, c, edge)
                        && !board.has_conflict(&Shape::circle(c, radius), layer, None, ProbeKind::Track),
                );
            }
        }
        Mask { cells, free }
    }

    /// Free on any of `masks` (a conductor that may change layers).
    fn union(masks: &[Arc<Mask>]) -> Mask {
        let cells = masks[0].cells;
        let free = (0..cells.len()).map(|k| masks.iter().any(|m| m.free[k])).collect();
        Mask { cells, free }
    }

    /// Cost-to-go from every cell to the cheapest of `goals` (point, cost to finish there),
    /// in nm, with blocked cells weighted and each step multiplied by `scale` (per cell).
    pub fn field(self: &Arc<Self>, goals: &[(Point, f64)], scale: &[f64]) -> Field {
        let c = self.cells;
        let mut dist = vec![f64::INFINITY; c.len()];
        let mut heap = BinaryHeap::new();
        for &(g, cost) in goals {
            let (i, j) = c.index(g);
            let k = (j * c.nx + i) as usize;
            if cost < dist[k] {
                dist[k] = cost;
                heap.push(Reverse((F(cost), i, j)));
            }
        }
        let step = [(1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0), (-1, -1), (0, -1), (1, -1)];
        let diag = c.cell as f64 * std::f64::consts::SQRT_2;
        while let Some(Reverse((F(d), i, j))) = heap.pop() {
            if d > dist[(j * c.nx + i) as usize] {
                continue;
            }
            for &(di, dj) in &step {
                let (ni, nj) = (i + di, j + dj);
                if ni < 0 || nj < 0 || ni >= c.nx || nj >= c.ny {
                    continue;
                }
                let k = (nj * c.nx + ni) as usize;
                let len = if di != 0 && dj != 0 { diag } else { c.cell as f64 };
                let nd = d + len * if self.free[k] { 1.0 } else { BLOCKED } * scale.get(k).copied().unwrap_or(1.0);
                if nd < dist[k] {
                    dist[k] = nd;
                    heap.push(Reverse((F(nd), ni, nj)));
                }
            }
        }
        Field { cells: c, dist }
    }
}

/// Masks and congestion scales for one routing run.
pub(crate) struct Masks {
    cells: Cells,
    /// Per (layer, radius), and unions per (layer set | 1 << 63, radius).
    cache: Mutex<FxMap<(u64, Coord), Arc<Mask>>>,
    /// Per routable-layer index: step multiplier per cell (1 + mean history).
    scales: RwLock<Vec<Arc<Vec<f64>>>>,
}

impl Masks {
    pub fn new(board: &Board) -> Masks {
        Masks { cells: Cells::new(board.outline().bbox()), cache: Mutex::default(), scales: RwLock::default() }
    }

    fn cached(&self, key: (u64, Coord), make: impl FnOnce() -> Mask) -> Arc<Mask> {
        if let Some(m) = self.cache.lock().expect("mask cache").get(&key) {
            return Arc::clone(m);
        }
        let m = Arc::new(make());
        self.cache.lock().expect("mask cache").entry(key).or_insert(m).clone()
    }

    /// The mask of a conductor of `radius` on `layer`.
    pub fn get(&self, board: &Board, layer: LayerId, radius: Coord) -> Arc<Mask> {
        self.cached((u64::from(layer.0), radius), || Mask::build(board, self.cells, layer, radius))
    }

    /// The mask of a conductor of `radius` free to use any of `layers`.
    pub fn get_any(&self, board: &Board, layers: &[LayerId], radius: Coord) -> Arc<Mask> {
        let bits = layers.iter().fold(0u64, |a, l| a | 1 << l.0);
        self.cached((1 << 63 | bits, radius), || {
            let each: Vec<Arc<Mask>> = layers.iter().map(|&l| self.get(board, l, radius)).collect();
            Mask::union(&each)
        })
    }

    /// Refreshes the congestion scales from the history (once per negotiation pass).
    pub fn set_history(&self, cong: &Congestion, grid: &Grid, nlayers: usize) {
        let nodes = ((self.cells.cell as f64 / grid.pitch as f64).powi(2)).max(1.0);
        let mut s = vec![vec![1.0; self.cells.len()]; nlayers];
        for (&(li, i, j), &v) in &cong.history {
            if let Some(layer) = s.get_mut(li) {
                layer[self.cells.of(grid.pt(i, j))] += v / nodes;
            }
        }
        *self.scales.write().expect("scales") = s.into_iter().map(Arc::new).collect();
    }

    /// Congestion scale of one routable layer (empty, i.e. all ones, before the first
    /// refresh).
    pub fn scale(&self, li: usize) -> Arc<Vec<f64>> {
        self.scales.read().expect("scales").get(li).cloned().unwrap_or_default()
    }

    /// Congestion scale for a search free to change layers: the cheapest layer per cell.
    pub fn scale_any(&self) -> Arc<Vec<f64>> {
        let s = self.scales.read().expect("scales");
        if s.is_empty() {
            return Arc::default();
        }
        Arc::new((0..self.cells.len()).map(|k| s.iter().map(|l| l[k]).fold(f64::INFINITY, f64::min)).collect())
    }
}

/// A cost-to-go field for one search.
pub(crate) struct Field {
    cells: Cells,
    dist: Vec<f64>,
}

impl Field {
    /// Cost-to-go (nm) from the cell containing `p`.
    pub fn at(&self, p: Point) -> f64 {
        self.dist[self.cells.of(p)]
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use router_core::rules::{LayerRule, NetClass, Rules};
    use router_core::units::UM;
    use router_core::{Polygon, Stackup};

    #[test]
    fn field_goes_around_a_slot() {
        // A 20 × 10 mm board with a slot from the bottom edge up to y = 8 mm at x = 10 mm.
        let mm = |x: f64, y: f64| Point::new((x * 1e6) as Coord, (y * 1e6) as Coord);
        let outline = Polygon::new(vec![
            mm(0.0, 0.0),
            mm(9.5, 0.0),
            mm(9.5, 8.0),
            mm(10.5, 8.0),
            mm(10.5, 0.0),
            mm(20.0, 0.0),
            mm(20.0, 10.0),
            mm(0.0, 10.0),
        ]);
        let rules = Rules::new(NetClass::new("default", LayerRule::new(150 * UM, 150 * UM)));
        let b = Board::new("t", Stackup::kicad_signal(2), rules, outline);
        let masks = Masks::new(&b);
        let f = masks.get(&b, LayerId(0), 300 * UM).field(&[(mm(15.0, 1.0), 0.0)], &[]);
        // From the other side of the slot the way round (over the slot's top) is far longer
        // than the straight line.
        let d = f.at(mm(5.0, 1.0));
        assert!(d > 15.0 * MM as f64, "{d}");
        assert!(d < 30.0 * MM as f64, "{d}");
        // Cached: the same mask comes back; the union of two identical layers matches.
        assert!(Arc::ptr_eq(&masks.get(&b, LayerId(0), 300 * UM), &masks.get(&b, LayerId(0), 300 * UM)));
        let any = masks.get_any(&b, &[LayerId(0), LayerId(1)], 300 * UM);
        assert!((any.field(&[(mm(15.0, 1.0), 0.0)], &[]).at(mm(5.0, 1.0)) - d).abs() < 1.0);
    }
}
