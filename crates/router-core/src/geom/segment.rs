//! Line segments and exact distance predicates.
//!
//! The `*_dist_cmp` functions compare the true Euclidean distance between two primitives
//! with an integer threshold **exactly** (no floating point), using `i128` arithmetic. They
//! are the foundation of DRC clearance checks: a clearance that is met to the nanometer is
//! reported as met, regardless of geometry orientation.
//!
//! Overflow safety: with coordinates bounded by [`crate::units::MAX_COORD`] (2^30) every
//! coordinate difference fits in 2^31, so squared lengths fit in 2^63, cross products of two
//! difference vectors in 2^63 and their squares in 2^126 — all inside `i128`. Thresholds `d`
//! must be below 2^31 nm (≈ 2.1 m), which every clearance/radius sum trivially satisfies.

use std::cmp::Ordering;

use serde::{Deserialize, Serialize};

use super::{Dir8, Point, Rect, orient};
use crate::units::Coord;

/// A closed line segment from `a` to `b` (possibly degenerate, `a == b`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct Segment {
    /// Start point.
    pub a: Point,
    /// End point.
    pub b: Point,
}

impl Segment {
    /// Creates a segment.
    #[inline]
    pub const fn new(a: Point, b: Point) -> Self {
        Segment { a, b }
    }

    /// Direction vector `b - a`.
    #[inline]
    pub fn vector(&self) -> Point {
        self.b - self.a
    }

    /// Exact squared length.
    #[inline]
    pub fn len2(&self) -> i128 {
        self.vector().norm2()
    }

    /// Euclidean length (approximate).
    #[inline]
    pub fn length(&self) -> f64 {
        self.vector().length()
    }

    /// `true` when `a == b`.
    #[inline]
    pub fn is_degenerate(&self) -> bool {
        self.a == self.b
    }

    /// Bounding box.
    #[inline]
    pub fn bbox(&self) -> Rect {
        Rect::new(self.a, self.b)
    }

    /// The same segment traversed from `b` to `a`.
    #[inline]
    pub fn reversed(&self) -> Segment {
        Segment::new(self.b, self.a)
    }

    /// Octilinear direction of travel, if the segment is horizontal, vertical or 45°.
    #[inline]
    pub fn direction(&self) -> Option<Dir8> {
        Dir8::of(self.vector())
    }

    /// `true` when the segment is horizontal, vertical or exactly diagonal.
    #[inline]
    pub fn is_octilinear(&self) -> bool {
        self.is_degenerate() || self.direction().is_some()
    }

    /// Exact test whether `p` lies on the segment.
    #[inline]
    pub fn contains_point(&self, p: Point) -> bool {
        orient(self.a, self.b, p) == 0 && self.bbox().contains(p)
    }

    /// Exact test whether two closed segments share at least one point (touching and
    /// collinear overlap count as intersecting).
    pub fn intersects(&self, o: &Segment) -> bool {
        if !self.bbox().intersects(&o.bbox()) {
            return false;
        }
        let d1 = orient(o.a, o.b, self.a).signum();
        let d2 = orient(o.a, o.b, self.b).signum();
        let d3 = orient(self.a, self.b, o.a).signum();
        let d4 = orient(self.a, self.b, o.b).signum();
        if d1 * d2 < 0 && d3 * d4 < 0 {
            return true;
        }
        (d1 == 0 && o.bbox().contains(self.a))
            || (d2 == 0 && o.bbox().contains(self.b))
            || (d3 == 0 && self.bbox().contains(o.a))
            || (d4 == 0 && self.bbox().contains(o.b))
    }

    /// Closest point on the segment to `p` (approximate, `f64` coordinates).
    pub fn closest_point_f64(&self, p: Point) -> (f64, f64) {
        let len2 = self.len2();
        if len2 == 0 {
            return (self.a.x as f64, self.a.y as f64);
        }
        let t = ((p - self.a).dot(self.vector()) as f64 / len2 as f64).clamp(0.0, 1.0);
        let v = self.vector();
        (self.a.x as f64 + t * v.x as f64, self.a.y as f64 + t * v.y as f64)
    }

    /// Distance from `p` to the segment (approximate).
    pub fn dist_to_point(&self, p: Point) -> f64 {
        let (cx, cy) = self.closest_point_f64(p);
        (p.x as f64 - cx).hypot(p.y as f64 - cy)
    }

    /// Distance between two segments (approximate; exactly 0 when they intersect).
    pub fn dist_to_segment(&self, o: &Segment) -> f64 {
        if self.intersects(o) {
            return 0.0;
        }
        self.dist_to_point(o.a).min(self.dist_to_point(o.b)).min(o.dist_to_point(self.a)).min(o.dist_to_point(self.b))
    }
}

/// Compares an exact squared distance with `d²`.
#[inline]
pub(crate) fn cmp_dist2(dist2: i128, d: Coord) -> Ordering {
    debug_assert!(d >= 0);
    dist2.cmp(&(d as i128 * d as i128))
}

/// Compares the zero distance with `d` (used when primitives touch/overlap).
#[inline]
pub(crate) fn cmp_zero(d: Coord) -> Ordering {
    0.cmp(&d)
}

/// Exactly compares `dist(p, s)` with `d`.
pub fn point_segment_dist_cmp(p: Point, s: &Segment, d: Coord) -> Ordering {
    debug_assert!((0..(1 << 31)).contains(&d), "threshold out of range");
    let ab = s.vector();
    let ap = p - s.a;
    let len2 = ab.norm2();
    if len2 == 0 {
        return cmp_dist2(ap.norm2(), d);
    }
    let t = ap.dot(ab);
    if t <= 0 {
        cmp_dist2(ap.norm2(), d)
    } else if t >= len2 {
        cmp_dist2((p - s.b).norm2(), d)
    } else {
        // Perpendicular foot inside the segment: dist² = cross² / len2.
        let c = ab.cross(ap);
        (c * c).cmp(&(d as i128 * d as i128 * len2))
    }
}

/// Exactly compares the distance between two segments with `d`.
pub fn segment_segment_dist_cmp(s: &Segment, t: &Segment, d: Coord) -> Ordering {
    if s.intersects(t) {
        return cmp_zero(d);
    }
    let mut best = point_segment_dist_cmp(s.a, t, d);
    if best == Ordering::Less {
        return best;
    }
    for o in [point_segment_dist_cmp(s.b, t, d), point_segment_dist_cmp(t.a, s, d), point_segment_dist_cmp(t.b, s, d)] {
        best = best.min(o);
        if best == Ordering::Less {
            break;
        }
    }
    best
}

#[cfg(test)]
mod tests {
    use super::*;

    fn seg(ax: i64, ay: i64, bx: i64, by: i64) -> Segment {
        Segment::new(Point::new(ax, ay), Point::new(bx, by))
    }

    #[test]
    fn intersection_cases() {
        // Proper crossing.
        assert!(seg(0, 0, 10, 10).intersects(&seg(0, 10, 10, 0)));
        // T-junction touching.
        assert!(seg(0, 0, 10, 0).intersects(&seg(5, 0, 5, 10)));
        // Shared endpoint.
        assert!(seg(0, 0, 10, 0).intersects(&seg(10, 0, 20, 5)));
        // Collinear overlap and collinear disjoint.
        assert!(seg(0, 0, 10, 0).intersects(&seg(5, 0, 15, 0)));
        assert!(!seg(0, 0, 10, 0).intersects(&seg(11, 0, 15, 0)));
        // Parallel.
        assert!(!seg(0, 0, 10, 0).intersects(&seg(0, 1, 10, 1)));
        // Degenerate segments.
        assert!(seg(5, 0, 5, 0).intersects(&seg(0, 0, 10, 0)));
        assert!(!seg(5, 1, 5, 1).intersects(&seg(0, 0, 10, 0)));
        assert!(seg(3, 3, 3, 3).intersects(&seg(3, 3, 3, 3)));
        // Near miss on a diagonal.
        assert!(!seg(0, 0, 1_000_000, 1_000_000).intersects(&seg(1, 0, 1_000_001, 1_000_000)));
    }

    #[test]
    fn point_segment_exact_boundary() {
        let s = seg(0, 0, 100, 0);
        // Perpendicular distance exactly 7.
        assert_eq!(point_segment_dist_cmp(Point::new(50, 7), &s, 7), Ordering::Equal);
        assert_eq!(point_segment_dist_cmp(Point::new(50, 7), &s, 8), Ordering::Less);
        assert_eq!(point_segment_dist_cmp(Point::new(50, 7), &s, 6), Ordering::Greater);
        // Beyond the end: distance to endpoint (3-4-5 triangle).
        assert_eq!(point_segment_dist_cmp(Point::new(103, 4), &s, 5), Ordering::Equal);
        // Degenerate segment.
        assert_eq!(point_segment_dist_cmp(Point::new(3, 4), &seg(0, 0, 0, 0), 5), Ordering::Equal);
    }

    #[test]
    fn diagonal_distance_is_exact() {
        // Distance from (0, 2) to the diagonal y = x is sqrt(2): compare against 1 and 2.
        let s = seg(-100, -100, 100, 100);
        assert_eq!(point_segment_dist_cmp(Point::new(0, 2), &s, 1), Ordering::Greater);
        assert_eq!(point_segment_dist_cmp(Point::new(0, 2), &s, 2), Ordering::Less);
        // Large-scale: 45° track and a point exactly 1 mm (perpendicular) away is
        // never exactly representable, but a 3-4-5 rotated configuration is.
        let s = seg(0, 0, 4_000_000, 3_000_000); // direction (4,3)/5
        // Foot at (0.8 mm, 0.6 mm) plus a perpendicular offset of (-3,4)/5 * 1 mm.
        let p = Point::new(200_000, 1_400_000);
        assert_eq!(point_segment_dist_cmp(p, &s, 1_000_000), Ordering::Equal);
        assert_eq!(point_segment_dist_cmp(p, &s, 999_999), Ordering::Greater);
        assert_eq!(point_segment_dist_cmp(p, &s, 1_000_001), Ordering::Less);
    }

    #[test]
    fn segment_segment_cmp() {
        let a = seg(0, 0, 100, 0);
        let b = seg(0, 10, 100, 10);
        assert_eq!(segment_segment_dist_cmp(&a, &b, 10), Ordering::Equal);
        assert_eq!(segment_segment_dist_cmp(&a, &b, 11), Ordering::Less);
        assert_eq!(segment_segment_dist_cmp(&a, &b, 9), Ordering::Greater);
        let crossing = seg(50, -5, 50, 5);
        assert_eq!(segment_segment_dist_cmp(&a, &crossing, 0), Ordering::Equal);
        assert_eq!(segment_segment_dist_cmp(&a, &crossing, 1), Ordering::Less);
    }

    #[test]
    fn approx_distances_agree() {
        let a = seg(0, 0, 100, 0);
        assert!((a.dist_to_point(Point::new(50, 7)) - 7.0).abs() < 1e-9);
        assert!((a.dist_to_segment(&seg(103, 4, 200, 4)) - 5.0).abs() < 1e-9);
        assert_eq!(a.dist_to_segment(&seg(50, -5, 50, 5)), 0.0);
    }

    #[test]
    fn octilinear_detection() {
        assert_eq!(seg(0, 0, 5, 5).direction(), Some(Dir8::NE));
        assert_eq!(seg(0, 0, -5, 0).direction(), Some(Dir8::W));
        assert!(!seg(0, 0, 5, 4).is_octilinear());
    }
}
