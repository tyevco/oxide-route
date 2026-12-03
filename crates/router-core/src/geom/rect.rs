//! Axis-aligned bounding rectangles.

use serde::{Deserialize, Serialize};

use super::Point;
use crate::units::Coord;

/// An axis-aligned rectangle with inclusive bounds (`min <= max` on both axes).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct Rect {
    /// Lower-left corner.
    pub min: Point,
    /// Upper-right corner.
    pub max: Point,
}

impl Rect {
    /// Creates the rectangle spanned by two arbitrary corners.
    #[inline]
    pub fn new(a: Point, b: Point) -> Self {
        Rect { min: Point::new(a.x.min(b.x), a.y.min(b.y)), max: Point::new(a.x.max(b.x), a.y.max(b.y)) }
    }

    /// A degenerate rectangle containing a single point.
    #[inline]
    pub fn from_point(p: Point) -> Self {
        Rect { min: p, max: p }
    }

    /// Rectangle centered on `c` with the given half extents.
    #[inline]
    pub fn from_center(c: Point, half_w: Coord, half_h: Coord) -> Self {
        Rect::new(Point::new(c.x - half_w, c.y - half_h), Point::new(c.x + half_w, c.y + half_h))
    }

    /// Bounding box of a set of points (`None` when empty).
    pub fn from_points<I: IntoIterator<Item = Point>>(pts: I) -> Option<Self> {
        let mut it = pts.into_iter();
        let first = it.next()?;
        Some(it.fold(Rect::from_point(first), |r, p| r.expand_to(p)))
    }

    /// Width (x extent).
    #[inline]
    pub fn width(&self) -> Coord {
        self.max.x - self.min.x
    }

    /// Height (y extent).
    #[inline]
    pub fn height(&self) -> Coord {
        self.max.y - self.min.y
    }

    /// Center point (rounded down).
    #[inline]
    pub fn center(&self) -> Point {
        self.min.midpoint(self.max)
    }

    /// Exact area.
    #[inline]
    pub fn area(&self) -> i128 {
        self.width() as i128 * self.height() as i128
    }

    /// `true` if `p` lies inside or on the border.
    #[inline]
    pub fn contains(&self, p: Point) -> bool {
        p.x >= self.min.x && p.x <= self.max.x && p.y >= self.min.y && p.y <= self.max.y
    }

    /// `true` if `o` lies entirely inside `self`.
    #[inline]
    pub fn contains_rect(&self, o: &Rect) -> bool {
        self.contains(o.min) && self.contains(o.max)
    }

    /// `true` if the rectangles overlap or touch.
    #[inline]
    pub fn intersects(&self, o: &Rect) -> bool {
        self.min.x <= o.max.x && o.min.x <= self.max.x && self.min.y <= o.max.y && o.min.y <= self.max.y
    }

    /// The overlapping region, if any.
    pub fn intersection(&self, o: &Rect) -> Option<Rect> {
        self.intersects(o).then(|| Rect {
            min: Point::new(self.min.x.max(o.min.x), self.min.y.max(o.min.y)),
            max: Point::new(self.max.x.min(o.max.x), self.max.y.min(o.max.y)),
        })
    }

    /// Smallest rectangle containing both.
    #[inline]
    pub fn union(&self, o: &Rect) -> Rect {
        Rect {
            min: Point::new(self.min.x.min(o.min.x), self.min.y.min(o.min.y)),
            max: Point::new(self.max.x.max(o.max.x), self.max.y.max(o.max.y)),
        }
    }

    /// Smallest rectangle containing `self` and `p`.
    #[inline]
    pub fn expand_to(&self, p: Point) -> Rect {
        self.union(&Rect::from_point(p))
    }

    /// Grows (or, for negative `d`, shrinks) every side by `d`.
    #[inline]
    pub fn inflate(&self, d: Coord) -> Rect {
        Rect::new(Point::new(self.min.x - d, self.min.y - d), Point::new(self.max.x + d, self.max.y + d))
    }

    /// Chebyshev-style gap between two rectangles along each axis (0 when overlapping).
    #[inline]
    pub fn gap_xy(&self, o: &Rect) -> (Coord, Coord) {
        let dx = (o.min.x - self.max.x).max(self.min.x - o.max.x).max(0);
        let dy = (o.min.y - self.max.y).max(self.min.y - o.max.y).max(0);
        (dx, dy)
    }

    /// Corners in counter-clockwise order starting at `min`.
    #[inline]
    pub fn corners(&self) -> [Point; 4] {
        [self.min, Point::new(self.max.x, self.min.y), self.max, Point::new(self.min.x, self.max.y)]
    }

    /// Conversion into an `rstar` envelope.
    #[inline]
    pub fn to_aabb(&self) -> rstar::AABB<[Coord; 2]> {
        rstar::AABB::from_corners([self.min.x, self.min.y], [self.max.x, self.max.y])
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn basic_ops() {
        let r = Rect::new(Point::new(10, 10), Point::new(-10, -5));
        assert_eq!(r.min, Point::new(-10, -5));
        assert_eq!(r.width(), 20);
        assert_eq!(r.height(), 15);
        assert!(r.contains(Point::new(10, 10)));
        assert!(!r.contains(Point::new(11, 10)));
        let s = Rect::new(Point::new(10, 10), Point::new(20, 20));
        assert!(r.intersects(&s), "touching rectangles intersect");
        assert_eq!(r.intersection(&s), Some(Rect::from_point(Point::new(10, 10))));
        assert_eq!(r.union(&s), Rect::new(Point::new(-10, -5), Point::new(20, 20)));
        let far = Rect::new(Point::new(30, 40), Point::new(31, 41));
        assert!(!r.intersects(&far));
        assert_eq!(r.gap_xy(&far), (20, 30));
        assert_eq!(r.inflate(5).width(), 30);
    }

    #[test]
    fn bbox_of_points() {
        assert_eq!(Rect::from_points(std::iter::empty()), None);
        let r = Rect::from_points([Point::new(1, 5), Point::new(-3, 2), Point::new(4, -1)]).unwrap();
        assert_eq!(r, Rect::new(Point::new(-3, -1), Point::new(4, 5)));
    }
}
