//! The unified copper shape: a core primitive Minkowski-inflated by a radius.
//!
//! | PCB primitive        | core                 | inflate          |
//! |----------------------|----------------------|------------------|
//! | circle pad / via     | point                | radius           |
//! | track (capsule)      | segment              | width / 2        |
//! | oval / obround pad   | segment              | width / 2        |
//! | rect / polygon pad   | polygon              | 0                |
//! | rounded rect pad     | shrunken rect polygon| corner radius    |
//!
//! Because every shape has this form, the surface gap between any two shapes is
//! `dist(core_a, core_b) - inflate_a - inflate_b`, and a clearance check reduces to one exact
//! core-distance comparison ([`Shape::dist_cmp`]).

use std::cmp::Ordering;

use serde::{Deserialize, Serialize};

use super::segment::{cmp_dist2, cmp_zero, point_segment_dist_cmp, segment_segment_dist_cmp};
use super::{Point, Polygon, Rect, Segment, Transform};
use crate::units::Coord;

/// The un-inflated skeleton of a [`Shape`].
#[derive(Clone, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum Core {
    /// A single point (circles).
    Point(Point),
    /// A segment (tracks, ovals).
    Segment(Segment),
    /// A simple polygon (rects, custom pads, keepouts).
    Polygon(Polygon),
}

impl Core {
    /// Bounding box of the core.
    pub fn bbox(&self) -> Rect {
        match self {
            Core::Point(p) => Rect::from_point(*p),
            Core::Segment(s) => s.bbox(),
            Core::Polygon(p) => p.bbox(),
        }
    }

    /// A point guaranteed to lie on the core.
    pub fn anchor(&self) -> Point {
        match self {
            Core::Point(p) => *p,
            Core::Segment(s) => s.a,
            Core::Polygon(p) => p.points()[0],
        }
    }

    fn translated(&self, v: Point) -> Core {
        match self {
            Core::Point(p) => Core::Point(*p + v),
            Core::Segment(s) => Core::Segment(Segment::new(s.a + v, s.b + v)),
            Core::Polygon(p) => Core::Polygon(p.translated(v)),
        }
    }

    fn transformed(&self, t: &Transform) -> Core {
        match self {
            Core::Point(p) => Core::Point(t.apply(*p)),
            Core::Segment(s) => Core::Segment(Segment::new(t.apply(s.a), t.apply(s.b))),
            Core::Polygon(p) => Core::Polygon(p.transformed(t)),
        }
    }
}

/// A copper (or keepout) shape: `core` ⊕ disk(`inflate`).
#[derive(Clone, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct Shape {
    /// Skeleton primitive.
    pub core: Core,
    /// Minkowski inflation radius (≥ 0).
    pub inflate: Coord,
}

impl Shape {
    /// Circle of the given radius.
    pub fn circle(center: Point, radius: Coord) -> Self {
        Shape { core: Core::Point(center), inflate: radius }
    }

    /// Capsule-shaped track of the given full width between `a` and `b`.
    ///
    /// Odd widths are rounded **up** to the next even width (≤ 0.5 nm per side) so
    /// clearance checks stay conservative.
    pub fn track(a: Point, b: Point, width: Coord) -> Self {
        Shape { core: Core::Segment(Segment::new(a, b)), inflate: (width + 1) / 2 }
    }

    /// Oval / obround pad (same geometry as a track).
    pub fn oval(a: Point, b: Point, width: Coord) -> Self {
        Self::track(a, b, width)
    }

    /// Axis-aligned rectangle.
    pub fn rect(r: Rect) -> Self {
        Shape { core: Core::Polygon(Polygon::from_rect(&r)), inflate: 0 }
    }

    /// Axis-aligned rectangle with circular corners of radius `radius` (clamped to half
    /// the shorter side). Degenerates into an oval when the radius reaches that limit.
    pub fn rounded_rect(r: Rect, radius: Coord) -> Self {
        let radius = radius.clamp(0, r.width().min(r.height()) / 2);
        if radius == 0 {
            return Self::rect(r);
        }
        let inner = r.inflate(-radius);
        if inner.width() == 0 || inner.height() == 0 {
            return Shape { core: Core::Segment(Segment::new(inner.min, inner.max)), inflate: radius };
        }
        Shape { core: Core::Polygon(Polygon::from_rect(&inner)), inflate: radius }
    }

    /// Polygon with no inflation.
    pub fn polygon(p: Polygon) -> Self {
        Shape { core: Core::Polygon(p), inflate: 0 }
    }

    /// Bounding box of the inflated shape.
    #[inline]
    pub fn bbox(&self) -> Rect {
        self.core.bbox().inflate(self.inflate)
    }

    /// Exactly compares the surface gap between `self` and `other` with `gap`:
    /// `Less` means the shapes are closer than `gap` (a clearance violation when `gap` is the
    /// required clearance), `Equal` means exactly `gap` apart.
    pub fn dist_cmp(&self, other: &Shape, gap: Coord) -> Ordering {
        core_dist_cmp(&self.core, &other.core, self.inflate + other.inflate + gap)
    }

    /// `true` when the surface gap is at least `clearance`.
    #[inline]
    pub fn clearance_ok(&self, other: &Shape, clearance: Coord) -> bool {
        self.dist_cmp(other, clearance) != Ordering::Less
    }

    /// `true` when the shapes overlap or touch (electrical contact).
    #[inline]
    pub fn intersects(&self, other: &Shape) -> bool {
        self.dist_cmp(other, 0) != Ordering::Greater
    }

    /// Approximate surface gap in nm (negative values indicate overlap depth along the
    /// core distance; `-(inflate_a + inflate_b)` when the cores themselves intersect).
    pub fn gap(&self, other: &Shape) -> f64 {
        core_dist(&self.core, &other.core) - (self.inflate + other.inflate) as f64
    }

    /// `true` when the whole shape lies inside `poly`, its surface at least `margin` from
    /// the boundary (exact: one point of the core is inside and the core keeps
    /// `inflate + margin` from every edge, so it cannot cross out).
    pub fn within(&self, poly: &Polygon, margin: Coord) -> bool {
        let anchor = match &self.core {
            Core::Point(p) => *p,
            Core::Segment(s) => s.a,
            Core::Polygon(p) => p.points()[0],
        };
        poly.contains(anchor)
            && poly
                .edges()
                .all(|e| core_dist_cmp(&self.core, &Core::Segment(e), self.inflate + margin) != Ordering::Less)
    }

    /// `true` when the shape overlaps or touches the area `poly` encloses (exact).
    pub fn touches_polygon(&self, poly: &Polygon) -> bool {
        poly.contains(self.core.anchor())
            || poly.points().first().is_some_and(|&p| self.contains_point(p))
            || poly.edges().any(|e| core_dist_cmp(&self.core, &Core::Segment(e), self.inflate) != Ordering::Greater)
    }

    /// Exact test whether `p` is inside (or on the boundary of) the shape.
    pub fn contains_point(&self, p: Point) -> bool {
        core_dist_cmp(&Core::Point(p), &self.core, self.inflate) != Ordering::Greater
    }

    /// How far `p` lies inside the shape: the distance from `p` to the nearest point of the
    /// outline (negative outside). For a pad and its drill centre, this less the drill
    /// radius is the annular ring.
    pub fn depth_of(&self, p: Point) -> f64 {
        let r = self.inflate as f64;
        match &self.core {
            Core::Point(c) => r - c.dist(p),
            Core::Segment(s) => r - s.dist_to_point(p),
            Core::Polygon(poly) => {
                let d = poly.edges().map(|e| e.dist_to_point(p)).fold(f64::INFINITY, f64::min);
                if poly.contains(p) { r + d } else { r - d }
            }
        }
    }

    /// Translated copy.
    pub fn translated(&self, v: Point) -> Shape {
        Shape { core: self.core.translated(v), inflate: self.inflate }
    }

    /// Transformed copy.
    pub fn transformed(&self, t: &Transform) -> Shape {
        Shape { core: self.core.transformed(t), inflate: self.inflate }
    }
}

/// Exactly compares the distance between two cores with `d`.
pub fn core_dist_cmp(a: &Core, b: &Core, d: Coord) -> Ordering {
    // Cheap bounding-box rejection: dist >= max(dx, dy).
    let (dx, dy) = a.bbox().gap_xy(&b.bbox());
    if dx > d || dy > d {
        return Ordering::Greater;
    }
    match (a, b) {
        (Core::Point(p), Core::Point(q)) => cmp_dist2(p.dist2(*q), d),
        (Core::Point(p), Core::Segment(s)) | (Core::Segment(s), Core::Point(p)) => point_segment_dist_cmp(*p, s, d),
        (Core::Segment(s), Core::Segment(t)) => segment_segment_dist_cmp(s, t, d),
        (Core::Point(p), Core::Polygon(poly)) | (Core::Polygon(poly), Core::Point(p)) => {
            if poly.contains(*p) {
                return cmp_zero(d);
            }
            min_over(poly.edges(), |e| point_segment_dist_cmp(*p, &e, d))
        }
        (Core::Segment(s), Core::Polygon(poly)) | (Core::Polygon(poly), Core::Segment(s)) => {
            if poly.contains(s.a) || poly.contains(s.b) || poly.edges().any(|e| e.intersects(s)) {
                return cmp_zero(d);
            }
            min_over(poly.edges(), |e| segment_segment_dist_cmp(s, &e, d))
        }
        (Core::Polygon(p), Core::Polygon(q)) => {
            // Simple polygons overlap iff an edge pair intersects or one contains the other
            // (in which case it contains any vertex of the other).
            if p.contains(q.points()[0])
                || q.contains(p.points()[0])
                || p.edges().any(|e| q.edges().any(|f| e.intersects(&f)))
            {
                return cmp_zero(d);
            }
            min_over(p.edges(), |e| min_over(q.edges(), |f| segment_segment_dist_cmp(&e, &f, d)))
        }
    }
}

fn min_over<I: Iterator, F: FnMut(I::Item) -> Ordering>(it: I, mut f: F) -> Ordering {
    let mut best = Ordering::Greater;
    for x in it {
        best = best.min(f(x));
        if best == Ordering::Less {
            break;
        }
    }
    best
}

/// Approximate distance between two cores (0 when they overlap).
pub fn core_dist(a: &Core, b: &Core) -> f64 {
    match (a, b) {
        (Core::Point(p), Core::Point(q)) => p.dist(*q),
        (Core::Point(p), Core::Segment(s)) | (Core::Segment(s), Core::Point(p)) => s.dist_to_point(*p),
        (Core::Segment(s), Core::Segment(t)) => s.dist_to_segment(t),
        (Core::Point(p), Core::Polygon(poly)) | (Core::Polygon(poly), Core::Point(p)) => {
            if poly.contains(*p) {
                0.0
            } else {
                poly.edges().map(|e| e.dist_to_point(*p)).fold(f64::INFINITY, f64::min)
            }
        }
        (Core::Segment(s), Core::Polygon(poly)) | (Core::Polygon(poly), Core::Segment(s)) => {
            if poly.contains(s.a) || poly.contains(s.b) {
                0.0
            } else {
                poly.edges().map(|e| e.dist_to_segment(s)).fold(f64::INFINITY, f64::min)
            }
        }
        (Core::Polygon(p), Core::Polygon(q)) => {
            if p.contains(q.points()[0]) || q.contains(p.points()[0]) {
                0.0
            } else {
                p.edges().flat_map(|e| q.edges().map(move |f| e.dist_to_segment(&f))).fold(f64::INFINITY, f64::min)
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::units::{MM, UM};

    fn p(x: i64, y: i64) -> Point {
        Point::new(x, y)
    }

    #[test]
    fn within_a_polygon_is_exact_and_counts_the_inflation() {
        let hole = Polygon::from_rect(&Rect::new(p(0, 0), p(10 * MM, 10 * MM)));
        // A 0.2 mm track 0.1 mm from the left edge: its surface touches the boundary.
        let t = Shape::track(p(200 * UM, 5 * MM), p(5 * MM, 5 * MM), 200 * UM);
        assert!(t.within(&hole, 100 * UM));
        assert!(!t.within(&hole, 100 * UM + 1));
        // Crossing the boundary, or outside altogether.
        assert!(!Shape::track(p(-MM, 5 * MM), p(5 * MM, 5 * MM), 200 * UM).within(&hole, 0));
        assert!(!Shape::circle(p(20 * MM, 5 * MM), 100 * UM).within(&hole, 0));
        // A polygon core.
        let pad = Shape::rect(Rect::new(p(MM, MM), p(2 * MM, 2 * MM)));
        assert!(pad.within(&hole, MM) && !pad.within(&hole, MM + 1));
    }

    #[test]
    fn circle_circle_clearance_exact() {
        let a = Shape::circle(p(0, 0), 200 * UM);
        let b = Shape::circle(p(800 * UM, 0), 200 * UM);
        // Gap is exactly 400 µm.
        assert!(a.clearance_ok(&b, 400 * UM));
        assert!(!a.clearance_ok(&b, 400 * UM + 1));
        assert!(!a.intersects(&b));
        assert!((a.gap(&b) - 400_000.0).abs() < 1e-6);
    }

    #[test]
    fn diagonal_ball_to_via_gap() {
        // 0.8 mm pitch BGA: a 0.3 mm via in the middle of four 0.4 mm balls.
        let ball = Shape::circle(p(0, 0), 200 * UM);
        let via = Shape::circle(p(400 * UM, 400 * UM), 150 * UM);
        // Gap = 0.4*sqrt(2) - 0.35 = 0.2157 mm.
        assert!(ball.clearance_ok(&via, 215 * UM));
        assert!(!ball.clearance_ok(&via, 216 * UM));
    }

    #[test]
    fn track_between_balls() {
        // 0.1 mm track centered between two balls at 0.8 mm pitch: 0.15 mm clearance each side.
        let left = Shape::circle(p(0, 0), 200 * UM);
        let right = Shape::circle(p(800 * UM, 0), 200 * UM);
        let t = Shape::track(p(400 * UM, -MM), p(400 * UM, MM), 100 * UM);
        assert!(t.clearance_ok(&left, 150 * UM) && t.clearance_ok(&right, 150 * UM));
        assert!(!t.clearance_ok(&left, 150 * UM + 1));
    }

    #[test]
    fn touching_shapes_intersect() {
        let a = Shape::track(p(0, 0), p(1000, 0), 100);
        let b = Shape::track(p(1000, 0), p(1000, 1000), 100);
        assert!(a.intersects(&b));
        let c = Shape::circle(p(0, 100), 50); // exactly touching a's top edge
        assert!(a.intersects(&c));
        assert_eq!(a.dist_cmp(&c, 0), Ordering::Equal);
    }

    #[test]
    fn polygon_cases() {
        let r = Shape::rect(Rect::new(p(0, 0), p(100, 50)));
        // Point inside -> overlapping circle.
        assert!(r.intersects(&Shape::circle(p(50, 25), 1)));
        // Circle to the right, gap exactly 10.
        let c = Shape::circle(p(130, 25), 20);
        assert_eq!(r.dist_cmp(&c, 10), Ordering::Equal);
        // Track fully inside the rect.
        assert!(r.intersects(&Shape::track(p(10, 10), p(90, 10), 2)));
        // Track crossing the rect without endpoints inside.
        assert!(r.intersects(&Shape::track(p(-10, 25), p(110, 25), 0)));
        // Polygon containing polygon.
        let big = Shape::rect(Rect::new(p(-100, -100), p(500, 500)));
        assert!(big.intersects(&r));
        // Disjoint polygons with a 3-4-5 corner gap.
        let other = Shape::rect(Rect::new(p(103, 54), p(200, 200)));
        assert_eq!(r.dist_cmp(&other, 5), Ordering::Equal);
        assert!((r.gap(&other) - 5.0).abs() < 1e-9);
    }

    #[test]
    fn rounded_rect_corner_is_round() {
        let rr = Shape::rounded_rect(Rect::new(p(0, 0), p(100, 100)), 20);
        assert!(rr.contains_point(p(50, 0)));
        assert!(rr.contains_point(p(20, 1)));
        // The sharp corner is cut away by the rounding.
        assert!(!rr.contains_point(p(1, 1)));
        assert_eq!(rr.bbox(), Rect::new(p(0, 0), p(100, 100)));
        // Fully rounded -> oval.
        let ov = Shape::rounded_rect(Rect::new(p(0, 0), p(100, 40)), 50);
        assert!(matches!(ov.core, Core::Segment(_)));
        assert_eq!(ov.bbox(), Rect::new(p(0, 0), p(100, 40)));
    }

    #[test]
    fn odd_track_width_rounds_up() {
        assert_eq!(Shape::track(p(0, 0), p(1, 0), 101).inflate, 51);
        assert_eq!(Shape::track(p(0, 0), p(1, 0), 100).inflate, 50);
    }

    #[test]
    fn transform_keeps_distances() {
        let a = Shape::oval(p(-100, 0), p(100, 0), 60);
        let t = Transform::new(p(5000, -3000), 90_000, true);
        let at = a.transformed(&t);
        assert_eq!(at.bbox(), Rect::new(p(5000 - 30, -3000 - 130), p(5000 + 30, -3000 + 130)));
        let b = Shape::circle(p(0, 200), 10);
        let bt = b.transformed(&t);
        assert_eq!(a.dist_cmp(&b, 140), bt.dist_cmp(&at, 140));
    }
}
