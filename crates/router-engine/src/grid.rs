//! The global routing lattice and octilinear helpers.
//!
//! Lattice nodes sit at absolute multiples of the pitch, so BGA escape terminals and
//! component origins on round coordinates land exactly on nodes; anything else is reached
//! with a two-segment octilinear "dogleg".

use std::cmp::Ordering;

use router_core::geom::segment::point_segment_dist_cmp;
use router_core::units::Coord;
use router_core::{Board, Point, Rect};

/// The 8 octilinear moves, counter-clockwise from +x.
pub(crate) const DIRS: [(i64, i64); 8] = [(1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0), (-1, -1), (0, -1), (1, -1)];

/// Index of an octilinear direction, if `v` is one.
pub(crate) fn dir_of(v: Point) -> Option<usize> {
    if v.x == 0 && v.y == 0 {
        return None;
    }
    if v.x != 0 && v.y != 0 && v.x.abs() != v.y.abs() {
        return None;
    }
    let s = (v.x.signum(), v.y.signum());
    DIRS.iter().position(|&d| d == s)
}

/// Turn between two direction indices in 45° steps (0..=4).
pub(crate) fn turn(a: usize, b: usize) -> usize {
    let d = (a as i64 - b as i64).rem_euclid(8) as usize;
    d.min(8 - d)
}

/// The routing lattice.
#[derive(Clone, Debug)]
pub(crate) struct Grid {
    pub pitch: Coord,
    pub i0: i64,
    pub i1: i64,
    pub j0: i64,
    pub j1: i64,
}

impl Grid {
    /// Lattice covering `area`.
    pub fn new(area: Rect, pitch: Coord) -> Self {
        let lo = |v: Coord| v.div_euclid(pitch) + i64::from(v.rem_euclid(pitch) != 0);
        let hi = |v: Coord| v.div_euclid(pitch);
        Grid { pitch, i0: lo(area.min.x), i1: hi(area.max.x), j0: lo(area.min.y), j1: hi(area.max.y) }
    }

    pub fn pt(&self, i: i64, j: i64) -> Point {
        Point::new(i * self.pitch, j * self.pitch)
    }

    pub fn contains(&self, i: i64, j: i64) -> bool {
        (self.i0..=self.i1).contains(&i) && (self.j0..=self.j1).contains(&j)
    }

    /// Node exactly at `p`, if any.
    pub fn node_at(&self, p: Point) -> Option<(i64, i64)> {
        (p.x.rem_euclid(self.pitch) == 0 && p.y.rem_euclid(self.pitch) == 0)
            .then(|| (p.x.div_euclid(self.pitch), p.y.div_euclid(self.pitch)))
            .filter(|&(i, j)| self.contains(i, j))
    }

    /// Nodes within `r` pitches of `p` (Chebyshev), nearest first.
    pub fn near(&self, p: Point, r: i64) -> Vec<(i64, i64)> {
        let (ci, cj) =
            ((p.x as f64 / self.pitch as f64).round() as i64, (p.y as f64 / self.pitch as f64).round() as i64);
        let mut out = Vec::new();
        for i in ci - r..=ci + r {
            for j in cj - r..=cj + r {
                if self.contains(i, j) {
                    out.push((i, j));
                }
            }
        }
        out.sort_by_key(|&(i, j)| ((self.pt(i, j) - p).norm2(), i, j));
        out
    }
}

/// Octilinear octile distance (length of the shortest 45°/90° path ignoring obstacles).
pub(crate) fn octile(a: Point, b: Point) -> f64 {
    let (dx, dy) = ((b.x - a.x).abs() as f64, (b.y - a.y).abs() as f64);
    let (lo, hi) = if dx < dy { (dx, dy) } else { (dy, dx) };
    hi - lo + lo * std::f64::consts::SQRT_2
}

/// The (up to two) octilinear polylines from `a` to `b` with at most one bend:
/// diagonal-then-straight and straight-then-diagonal.
pub(crate) fn doglegs(a: Point, b: Point) -> Vec<Vec<Point>> {
    let d = b - a;
    if a == b {
        return vec![vec![a]];
    }
    if dir_of(d).is_some() {
        return vec![vec![a, b]];
    }
    let m = d.x.abs().min(d.y.abs());
    let diag = Point::new(d.x.signum() * m, d.y.signum() * m);
    vec![vec![a, a + diag, b], vec![a, b - diag, b]]
}

/// Edge-clearance test: `p` is inside the outline and at least `clear` from every edge.
pub(crate) fn edge_ok(board: &Board, p: Point, clear: Coord) -> bool {
    let outline = board.outline();
    outline.contains(p) && outline.edges().all(|e| point_segment_dist_cmp(p, &e, clear) != Ordering::Less)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lattice_and_doglegs() {
        let g = Grid::new(Rect::new(Point::new(-250, 150), Point::new(1_000, 1_050)), 200);
        assert_eq!((g.i0, g.i1, g.j0, g.j1), (-1, 5, 1, 5));
        assert_eq!(g.node_at(Point::new(400, 600)), Some((2, 3)));
        assert_eq!(g.node_at(Point::new(410, 600)), None);
        assert_eq!(g.near(Point::new(410, 590), 0), vec![(2, 3)]);
        assert_eq!(g.near(Point::new(0, 0), 1).len(), 3, "clipped to the lattice");

        assert_eq!(dir_of(Point::new(5, 5)), Some(1));
        assert_eq!(dir_of(Point::new(0, -3)), Some(6));
        assert_eq!(dir_of(Point::new(2, 3)), None);
        assert_eq!(turn(0, 7), 1);
        assert_eq!(turn(1, 5), 4);

        let a = Point::new(0, 0);
        assert_eq!(doglegs(a, Point::new(300, 300)), vec![vec![a, Point::new(300, 300)]]);
        let d = doglegs(a, Point::new(500, 200));
        assert_eq!(
            d,
            vec![
                vec![a, Point::new(200, 200), Point::new(500, 200)],
                vec![a, Point::new(300, 0), Point::new(500, 200)]
            ]
        );
        assert!((octile(a, Point::new(500, 200)) - (300.0 + 200.0 * std::f64::consts::SQRT_2)).abs() < 1e-9);
    }
}
