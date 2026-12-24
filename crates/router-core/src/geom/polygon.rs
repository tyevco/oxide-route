//! Simple (non-self-intersecting) polygons.

use serde::{Deserialize, Serialize};

use super::{Point, Rect, Segment, Transform, orient};
use crate::units::Coord;

/// A simple polygon given by its vertices (either winding order; the closing edge is
/// implicit). Holds at least three distinct vertices and caches its bounding box.
#[derive(Clone, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct Polygon {
    pts: Vec<Point>,
    bbox: Rect,
}

impl Polygon {
    /// Builds a polygon, removing consecutive duplicate vertices and an explicit closing
    /// vertex. Returns `None` if fewer than three distinct vertices remain or all vertices
    /// are collinear (zero area).
    pub fn try_new(mut pts: Vec<Point>) -> Option<Self> {
        pts.dedup();
        while pts.len() > 1 && pts.first() == pts.last() {
            pts.pop();
        }
        if pts.len() < 3 {
            return None;
        }
        let bbox = Rect::from_points(pts.iter().copied())?;
        let poly = Polygon { pts, bbox };
        (poly.signed_area2() != 0).then_some(poly)
    }

    /// Like [`Polygon::try_new`] but panics on degenerate input.
    ///
    /// # Panics
    /// If the polygon has fewer than three distinct vertices or zero area.
    pub fn new(pts: Vec<Point>) -> Self {
        Self::try_new(pts).expect("degenerate polygon (needs >= 3 non-collinear vertices)")
    }

    /// The convex hull of `pts` grown by `r` (to an octagon's corners round each point).
    pub fn hull(pts: &[Point], r: Coord) -> Option<Self> {
        let d = (r as f64 * std::f64::consts::FRAC_1_SQRT_2).round() as Coord;
        let round = [(r, 0), (d, d), (0, r), (-d, d), (-r, 0), (-d, -d), (0, -r), (d, -d)];
        let mut all: Vec<Point> =
            pts.iter().flat_map(|&p| round.iter().map(move |&(x, y)| p + Point::new(x, y))).collect();
        all.sort_unstable_by_key(|p| (p.x, p.y));
        all.dedup();
        let half = |pts: &mut dyn Iterator<Item = Point>| {
            let mut out: Vec<Point> = Vec::new();
            for p in pts {
                while out.len() > 1 && (out[out.len() - 1] - out[out.len() - 2]).cross(p - out[out.len() - 1]) <= 0 {
                    out.pop();
                }
                out.push(p);
            }
            out.pop();
            out
        };
        let mut hull = half(&mut all.iter().copied());
        hull.extend(half(&mut all.iter().rev().copied()));
        Self::try_new(hull)
    }

    /// Rectangle as a counter-clockwise polygon.
    pub fn from_rect(r: &Rect) -> Self {
        Polygon::new(r.corners().to_vec())
    }

    /// Axis-aligned rectangle with chamfered (45°) corners, counter-clockwise. A chamfer of
    /// zero yields a plain rectangle; the chamfer is clamped to half the shorter side.
    pub fn chamfered_rect(r: &Rect, chamfer: Coord) -> Self {
        let c = chamfer.clamp(0, r.width().min(r.height()) / 2);
        if c == 0 {
            return Self::from_rect(r);
        }
        let (x0, y0, x1, y1) = (r.min.x, r.min.y, r.max.x, r.max.y);
        Polygon::new(vec![
            Point::new(x0 + c, y0),
            Point::new(x1 - c, y0),
            Point::new(x1, y0 + c),
            Point::new(x1, y1 - c),
            Point::new(x1 - c, y1),
            Point::new(x0 + c, y1),
            Point::new(x0, y1 - c),
            Point::new(x0, y0 + c),
        ])
    }

    /// Vertices.
    #[inline]
    pub fn points(&self) -> &[Point] {
        &self.pts
    }

    /// Number of vertices.
    #[inline]
    pub fn len(&self) -> usize {
        self.pts.len()
    }

    /// Always `false` (a polygon has at least three vertices); provided for API symmetry.
    #[inline]
    pub fn is_empty(&self) -> bool {
        self.pts.is_empty()
    }

    /// Cached bounding box.
    #[inline]
    pub fn bbox(&self) -> Rect {
        self.bbox
    }

    /// Edges, including the closing edge.
    pub fn edges(&self) -> impl Iterator<Item = Segment> + '_ {
        let n = self.pts.len();
        (0..n).map(move |i| Segment::new(self.pts[i], self.pts[(i + 1) % n]))
    }

    /// Twice the signed area (positive for counter-clockwise winding).
    pub fn signed_area2(&self) -> i128 {
        let n = self.pts.len();
        (0..n).map(|i| self.pts[i].cross(self.pts[(i + 1) % n])).sum()
    }

    /// `true` when the vertices wind counter-clockwise.
    #[inline]
    pub fn is_ccw(&self) -> bool {
        self.signed_area2() > 0
    }

    /// Exact point-in-polygon test; points on the boundary count as inside.
    pub fn contains(&self, p: Point) -> bool {
        if !self.bbox.contains(p) {
            return false;
        }
        let mut winding = 0i32;
        for e in self.edges() {
            // Edges wholly above or below neither hold the point nor wind round it.
            if (e.a.y > p.y && e.b.y > p.y) || (e.a.y < p.y && e.b.y < p.y) {
                continue;
            }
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

    /// [`Polygon::contains`] for the points `(x0 + i·step, y)`, `i < out.len()`, at once: sets
    /// `out[i]` where it holds.
    pub fn contains_row(&self, x0: Coord, step: Coord, y: Coord, out: &mut [bool]) {
        if y < self.bbox.min.y || y > self.bbox.max.y || out.is_empty() {
            return;
        }
        let n = out.len() as i128;
        // First index at or past `x` (a fraction `num / den`, `den` > 0), at most `n`.
        let from = |num: i128, den: i128| -> usize {
            let (num, den) = (num - i128::from(x0) * den, den * i128::from(step));
            (-(-num).div_euclid(den)).clamp(0, n) as usize
        };
        // Change of the winding number at each index: an edge winds round the points on its left.
        let mut turns = vec![0i32; out.len() + 1];
        for e in self.edges() {
            let (a, b) = (e.a, e.b);
            if (a.y > y && b.y > y) || (a.y < y && b.y < y) {
                continue;
            }
            if a.y == b.y {
                let (lo, hi) = (i128::from(a.x.min(b.x)), i128::from(a.x.max(b.x)));
                out[from(lo, 1)..from(hi + 1, 1).max(from(lo, 1))].fill(true);
                continue;
            }
            // Where the edge crosses the row: num / den.
            let (dy, sign) = (i128::from(b.y - a.y), if b.y > a.y { 1 } else { -1 });
            let den = dy * sign;
            let num = i128::from(a.x) * den + i128::from(y - a.y) * i128::from(b.x - a.x) * sign;
            let k = from(num, den);
            if k < out.len() && (i128::from(x0) + k as i128 * i128::from(step)) * den == num {
                out[k] = true; // on the edge
            }
            // Half-open, as `contains`: the lower end counts, the upper does not.
            if a.y.min(b.y) <= y && a.y.max(b.y) > y {
                turns[0] += sign as i32;
                turns[k] -= sign as i32;
            }
        }
        let mut winding = 0;
        for (o, t) in out.iter_mut().zip(&turns) {
            winding += t;
            *o |= winding != 0;
        }
    }

    /// Translated copy.
    pub fn translated(&self, v: Point) -> Polygon {
        Polygon {
            pts: self.pts.iter().map(|&p| p + v).collect(),
            bbox: Rect::new(self.bbox.min + v, self.bbox.max + v),
        }
    }

    /// Transformed copy. Arbitrary-angle rotation may round vertices to the nearest nm.
    pub fn transformed(&self, t: &Transform) -> Polygon {
        let pts: Vec<Point> = self.pts.iter().map(|&p| t.apply(p)).collect();
        let bbox = Rect::from_points(pts.iter().copied()).expect("non-empty");
        Polygon { pts, bbox }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn p(x: i64, y: i64) -> Point {
        Point::new(x, y)
    }

    #[test]
    fn degenerate_rejected() {
        assert!(Polygon::try_new(vec![p(0, 0), p(1, 1)]).is_none());
        assert!(Polygon::try_new(vec![p(0, 0), p(1, 1), p(2, 2)]).is_none());
        assert!(Polygon::try_new(vec![p(0, 0), p(0, 0), p(1, 0), p(1, 1), p(0, 0)]).is_some());
    }

    #[test]
    fn concave_containment() {
        // U shape, opening upwards.
        let u = Polygon::new(vec![p(0, 0), p(30, 0), p(30, 30), p(20, 30), p(20, 10), p(10, 10), p(10, 30), p(0, 30)]);
        assert!(u.contains(p(5, 25)));
        assert!(u.contains(p(25, 25)));
        assert!(!u.contains(p(15, 25)), "inside the notch");
        assert!(u.contains(p(15, 5)));
        assert!(u.contains(p(15, 10)), "boundary counts as inside");
        assert!(u.contains(p(0, 0)), "vertex counts as inside");
        assert!(!u.contains(p(31, 5)));
        assert_eq!(u.signed_area2(), 2 * (30 * 30 - 10 * 20));
    }

    #[test]
    fn winding_independent() {
        let ccw = Polygon::from_rect(&Rect::new(p(0, 0), p(10, 10)));
        assert!(ccw.is_ccw());
        let mut rev = ccw.points().to_vec();
        rev.reverse();
        let cw = Polygon::new(rev);
        assert!(!cw.is_ccw());
        for q in [p(5, 5), p(0, 5), p(11, 5), p(-1, -1)] {
            assert_eq!(ccw.contains(q), cw.contains(q));
        }
    }

    #[test]
    fn chamfer_shape() {
        let c = Polygon::chamfered_rect(&Rect::new(p(0, 0), p(100, 50)), 10);
        assert_eq!(c.len(), 8);
        assert!(!c.contains(p(1, 1)));
        assert!(c.contains(p(10, 1)));
        assert_eq!(c.signed_area2(), 2 * (100 * 50 - 4 * 50));
    }

    /// A row at once is the points one by one, on edges and corners too.
    #[test]
    fn a_row_is_its_points() {
        let shapes = [
            vec![p(0, 0), p(100, 0), p(100, 60), p(70, 60), p(70, 20), p(30, 20), p(30, 60), p(0, 60)],
            vec![p(0, 0), p(50, 90), p(100, 10), p(20, 40), p(90, 70)],
            vec![p(10, 10), p(47, 31), p(90, 10), p(64, 53), p(90, 97), p(41, 71), p(10, 90), p(29, 50)],
        ];
        for pts in shapes {
            for pts in [pts.clone(), pts.into_iter().rev().collect()] {
                let poly = Polygon::new(pts);
                for step in [1, 7, 10] {
                    for y in -3..=100 {
                        let mut row = vec![false; 120 / step as usize + 1];
                        poly.contains_row(-5, step, y, &mut row);
                        for (i, &on) in row.iter().enumerate() {
                            let q = p(-5 + i as i64 * step, y);
                            assert_eq!(on, poly.contains(q), "{q:?} step {step}");
                        }
                    }
                }
            }
        }
    }
}
