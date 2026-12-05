//! The global routing lattice and octilinear helpers.
//!
//! Lattice nodes sit at absolute multiples of the pitch, so BGA escape terminals and
//! component origins on round coordinates land exactly on nodes; anything else is reached
//! with a two-segment octilinear "dogleg".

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

/// The routing lattice: nodes at `origin + (i, j) · pitch`.
#[derive(Clone, Debug)]
pub(crate) struct Grid {
    pub pitch: Coord,
    /// A node; the lattice is aligned to it (e.g. to the finest BGA's ball grid).
    pub origin: Point,
    pub i0: i64,
    pub i1: i64,
    pub j0: i64,
    pub j1: i64,
}

impl Grid {
    /// Lattice covering `area`, with nodes at multiples of `pitch`.
    #[cfg(test)]
    pub fn new(area: Rect, pitch: Coord) -> Self {
        Grid::aligned(area, pitch, Point::ORIGIN)
    }

    /// Lattice covering `area`, with a node at `origin`.
    pub fn aligned(area: Rect, pitch: Coord, origin: Point) -> Self {
        let origin = Point::new(origin.x.rem_euclid(pitch), origin.y.rem_euclid(pitch));
        let lo = |v: Coord| v.div_euclid(pitch) + i64::from(v.rem_euclid(pitch) != 0);
        let hi = |v: Coord| v.div_euclid(pitch);
        let (min, max) = (area.min - origin, area.max - origin);
        Grid { pitch, origin, i0: lo(min.x), i1: hi(max.x), j0: lo(min.y), j1: hi(max.y) }
    }

    pub fn pt(&self, i: i64, j: i64) -> Point {
        self.origin + Point::new(i * self.pitch, j * self.pitch)
    }

    pub fn contains(&self, i: i64, j: i64) -> bool {
        (self.i0..=self.i1).contains(&i) && (self.j0..=self.j1).contains(&j)
    }

    /// Node exactly at `p`, if any.
    pub fn node_at(&self, p: Point) -> Option<(i64, i64)> {
        let q = p - self.origin;
        (q.x.rem_euclid(self.pitch) == 0 && q.y.rem_euclid(self.pitch) == 0)
            .then(|| (q.x.div_euclid(self.pitch), q.y.div_euclid(self.pitch)))
            .filter(|&(i, j)| self.contains(i, j))
    }

    /// Indices of the node nearest to `p` (it may lie outside the lattice).
    pub fn nearest(&self, p: Point) -> (i64, i64) {
        let q = p - self.origin;
        ((q.x as f64 / self.pitch as f64).round() as i64, (q.y as f64 / self.pitch as f64).round() as i64)
    }

    /// The node position nearest to `p`.
    pub fn snap(&self, p: Point) -> Point {
        let (i, j) = self.nearest(p);
        self.pt(i, j)
    }

    /// Nodes within `r` pitches of `p` (Chebyshev), nearest first.
    pub fn near(&self, p: Point, r: i64) -> Vec<(i64, i64)> {
        let (ci, cj) = self.nearest(p);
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
    board.edge_ok(p, clear)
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

    #[test]
    fn aligned_lattice() {
        // Nodes at 125 + 250·k (a 0.5 mm BGA's half-pitch grid, in µm-like units).
        let g = Grid::aligned(Rect::new(Point::new(0, 0), Point::new(1_000, 1_000)), 250, Point::new(2_125, -7_125));
        assert_eq!(g.origin, Point::new(125, 125));
        assert_eq!((g.i0, g.i1, g.j0, g.j1), (0, 3, 0, 3));
        assert_eq!(g.pt(1, 2), Point::new(375, 625));
        assert_eq!(g.node_at(Point::new(375, 625)), Some((1, 2)));
        assert_eq!(g.node_at(Point::new(250, 625)), None);
        assert_eq!(g.nearest(Point::new(380, 600)), (1, 2));
        assert_eq!(g.snap(Point::new(380, 600)), Point::new(375, 625));
        // Default origin: the same lattice as before.
        let d = Grid::aligned(Rect::new(Point::new(-250, 150), Point::new(1_000, 1_050)), 200, Point::ORIGIN);
        let n = Grid::new(Rect::new(Point::new(-250, 150), Point::new(1_000, 1_050)), 200);
        assert_eq!((d.i0, d.i1, d.j0, d.j1, d.origin), (n.i0, n.i1, n.j0, n.j1, n.origin));
    }
}
