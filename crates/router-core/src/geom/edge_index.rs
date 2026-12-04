//! Exact, indexed edge-clearance queries against one polygon (the board outline).
//!
//! "Is `p` inside the polygon and at least `d` from every edge?" is asked for nearly every
//! lattice node a search visits. Scanning every edge costs O(edges) per query, and
//! imported outlines are long (arcs become polylines; a card edge with fingers has
//! hundreds of edges). The index answers the same predicate, exactly, from:
//!
//! * **rows** of a coarse grid: the edges whose y-range meets each row, so the winding
//!   test only visits edges that can cross the horizontal ray through `p`;
//! * **cells** of the same grid: the edges within `half-diagonal + REACH` of each cell
//!   centre, so a clearance up to [`REACH`] only checks edges near `p` (none, deep inside).
//!
//! Larger clearances fall back to a full scan.

use std::cmp::Ordering;

use super::segment::point_segment_dist_cmp;
use super::{Point, Polygon, Rect, Segment, orient};
use crate::units::{Coord, MM, UM};

/// Largest clearance answered from the cell lists.
pub const REACH: Coord = 2 * MM;
/// Upper bound on the number of cells (the cell grows on large outlines).
const MAX_CELLS: f64 = 16_384.0;
/// Smallest cell side.
const MIN_CELL: Coord = 250 * UM;

/// Edge index of one polygon (see the module docs).
#[derive(Clone, Debug)]
pub struct EdgeIndex {
    poly: Polygon,
    edges: Vec<Segment>,
    origin: Point,
    cell: Coord,
    nx: i64,
    ny: i64,
    /// Per row: edges whose y-range meets the row (CSR offsets into `row_edges`).
    row_start: Vec<u32>,
    row_edges: Vec<u32>,
    /// Per cell: edges within `half-diagonal + REACH` of its centre (CSR).
    cell_start: Vec<u32>,
    cell_edges: Vec<u32>,
}

/// Compressed rows from per-bucket lists.
fn csr(lists: Vec<Vec<u32>>) -> (Vec<u32>, Vec<u32>) {
    let mut start = Vec::with_capacity(lists.len() + 1);
    let mut flat = Vec::new();
    start.push(0);
    for l in lists {
        flat.extend(l);
        start.push(flat.len() as u32);
    }
    (start, flat)
}

impl EdgeIndex {
    /// Builds the index of `poly`.
    pub fn new(poly: &Polygon) -> EdgeIndex {
        let bb: Rect = poly.bbox();
        let area = (bb.width().max(1) as f64) * (bb.height().max(1) as f64);
        let cell = ((area / MAX_CELLS).sqrt() as Coord).max(MIN_CELL);
        let nx = bb.width() / cell + 1;
        let ny = bb.height() / cell + 1;
        let edges: Vec<Segment> = poly.edges().collect();
        let row_of = |y: Coord| ((y - bb.min.y) / cell).clamp(0, ny - 1);
        let col_of = |x: Coord| ((x - bb.min.x) / cell).clamp(0, nx - 1);
        let mut rows: Vec<Vec<u32>> = vec![Vec::new(); ny as usize];
        let mut cells: Vec<Vec<u32>> = vec![Vec::new(); (nx * ny) as usize];
        // Half-diagonal, rounded up.
        let hd = (cell as f64 * std::f64::consts::FRAC_1_SQRT_2).ceil() as Coord + 1;
        let reach = hd + REACH;
        for (k, e) in edges.iter().enumerate() {
            let (y0, y1) = (e.a.y.min(e.b.y), e.a.y.max(e.b.y));
            for j in row_of(y0)..=row_of(y1) {
                rows[j as usize].push(k as u32);
            }
            let (x0, x1) = (e.a.x.min(e.b.x), e.a.x.max(e.b.x));
            for j in row_of(y0 - reach)..=row_of(y1 + reach) {
                for i in col_of(x0 - reach)..=col_of(x1 + reach) {
                    let c = Point::new(bb.min.x + i * cell + cell / 2, bb.min.y + j * cell + cell / 2);
                    if point_segment_dist_cmp(c, e, reach) != Ordering::Greater {
                        cells[(j * nx + i) as usize].push(k as u32);
                    }
                }
            }
        }
        let (row_start, row_edges) = csr(rows);
        let (cell_start, cell_edges) = csr(cells);
        EdgeIndex {
            poly: poly.clone(),
            edges,
            origin: bb.min,
            cell,
            nx,
            ny,
            row_start,
            row_edges,
            cell_start,
            cell_edges,
        }
    }

    /// The indexed polygon.
    pub fn polygon(&self) -> &Polygon {
        &self.poly
    }

    fn row_list(&self, j: i64) -> &[u32] {
        &self.row_edges[self.row_start[j as usize] as usize..self.row_start[j as usize + 1] as usize]
    }

    fn cell_list(&self, i: i64, j: i64) -> &[u32] {
        let k = (j * self.nx + i) as usize;
        &self.cell_edges[self.cell_start[k] as usize..self.cell_start[k + 1] as usize]
    }

    /// Exactly [`Polygon::contains`] (boundary points count as inside).
    pub fn contains(&self, p: Point) -> bool {
        if !self.poly.bbox().contains(p) {
            return false;
        }
        let j = ((p.y - self.origin.y) / self.cell).clamp(0, self.ny - 1);
        let mut winding = 0i32;
        for &k in self.row_list(j) {
            let e = &self.edges[k as usize];
            if e.contains_point(p) {
                return true;
            }
            if e.a.y <= p.y {
                if e.b.y > p.y && orient(e.a, e.b, p) > 0 {
                    winding += 1;
                }
            } else if e.b.y <= p.y && orient(e.a, e.b, p) < 0 {
                winding -= 1;
            }
        }
        winding != 0
    }

    /// `true` if `p` is inside the polygon and at least `clear` from every edge.
    pub fn clear_of_edges(&self, p: Point, clear: Coord) -> bool {
        if !self.contains(p) {
            return false;
        }
        if clear <= 0 {
            return true;
        }
        if clear > REACH {
            return self.edges.iter().all(|e| point_segment_dist_cmp(p, e, clear) != Ordering::Less);
        }
        let i = ((p.x - self.origin.x) / self.cell).clamp(0, self.nx - 1);
        let j = ((p.y - self.origin.y) / self.cell).clamp(0, self.ny - 1);
        // Edges left out of the cell's list are over REACH from any point of the cell.
        self.cell_list(i, j)
            .iter()
            .all(|&k| point_segment_dist_cmp(p, &self.edges[k as usize], clear) != Ordering::Less)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn brute(poly: &Polygon, p: Point, clear: Coord) -> bool {
        poly.contains(p) && poly.edges().all(|e| point_segment_dist_cmp(p, &e, clear) != Ordering::Less)
    }

    #[test]
    fn matches_the_full_scan() {
        // A comb (card-edge fingers) with a notch: many short edges, concave corners.
        let mm = |x: f64, y: f64| Point::new((x * 1e6) as Coord, (y * 1e6) as Coord);
        let mut pts = vec![mm(0.0, 0.0)];
        for k in 0..20 {
            let x = 2.0 + k as f64 * 1.5;
            pts.extend([mm(x, 0.0), mm(x, -1.0), mm(x + 0.7, -1.0), mm(x + 0.7, 0.0)]);
        }
        pts.extend([mm(40.0, 0.0), mm(40.0, 25.0), mm(22.0, 25.0), mm(21.0, 12.0), mm(19.0, 25.0), mm(0.0, 25.0)]);
        let poly = Polygon::new(pts);
        let idx = EdgeIndex::new(&poly);
        let mut seed = 0x9e3779b97f4a7c15u64;
        let mut rnd = |lo: i64, hi: i64| {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            lo + (seed % (hi - lo) as u64) as i64
        };
        for _ in 0..20_000 {
            let p = Point::new(rnd(-2 * MM, 42 * MM), rnd(-3 * MM, 27 * MM));
            let clear = [0, 50 * UM, 300 * UM, REACH, 3 * MM][rnd(0, 5) as usize];
            assert_eq!(idx.clear_of_edges(p, clear), brute(&poly, p, clear), "{p:?} {clear}");
            assert_eq!(idx.contains(p), poly.contains(p), "{p:?}");
        }
        // Vertices and edge points are inside (boundary).
        for &v in poly.points() {
            assert!(idx.contains(v));
        }
    }
}
