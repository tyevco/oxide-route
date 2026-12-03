//! Integer points / vectors and octilinear directions.

use std::ops::{Add, AddAssign, Mul, Neg, Sub, SubAssign};

use serde::{Deserialize, Serialize};

use crate::units::Coord;

/// A 2-D point (or vector) in nanometers. The y axis points **up** (Specctra convention).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub struct Point {
    /// X coordinate in nm.
    pub x: Coord,
    /// Y coordinate in nm (up is positive).
    pub y: Coord,
}

impl Point {
    /// The origin `(0, 0)`.
    pub const ORIGIN: Point = Point { x: 0, y: 0 };

    /// Creates a new point.
    #[inline]
    pub const fn new(x: Coord, y: Coord) -> Self {
        Self { x, y }
    }

    /// Exact dot product (as `i128`).
    #[inline]
    pub fn dot(self, o: Point) -> i128 {
        self.x as i128 * o.x as i128 + self.y as i128 * o.y as i128
    }

    /// Exact z-component of the cross product `self × o` (as `i128`).
    #[inline]
    pub fn cross(self, o: Point) -> i128 {
        self.x as i128 * o.y as i128 - self.y as i128 * o.x as i128
    }

    /// Exact squared length.
    #[inline]
    pub fn norm2(self) -> i128 {
        self.dot(self)
    }

    /// Exact squared distance to `o`.
    #[inline]
    pub fn dist2(self, o: Point) -> i128 {
        (o - self).norm2()
    }

    /// Euclidean distance to `o` (approximate, `f64`).
    #[inline]
    pub fn dist(self, o: Point) -> f64 {
        ((o.x - self.x) as f64).hypot((o.y - self.y) as f64)
    }

    /// Euclidean length of this vector (approximate, `f64`).
    #[inline]
    pub fn length(self) -> f64 {
        (self.x as f64).hypot(self.y as f64)
    }

    /// Rotates the vector by +90° (counter-clockwise).
    #[inline]
    pub fn rot90(self) -> Self {
        Point::new(-self.y, self.x)
    }

    /// Integer midpoint (rounded toward negative infinity).
    #[inline]
    pub fn midpoint(self, o: Point) -> Point {
        Point::new(
            self.x.div_euclid(2) + o.x.div_euclid(2) + (self.x.rem_euclid(2) + o.x.rem_euclid(2)) / 2,
            self.y.div_euclid(2) + o.y.div_euclid(2) + (self.y.rem_euclid(2) + o.y.rem_euclid(2)) / 2,
        )
    }

    /// Returns a vector with the same direction and the given length, rounded to the
    /// nearest nanometer. Returns the zero vector for a zero input.
    pub fn with_length(self, len: Coord) -> Point {
        let l = self.length();
        if l == 0.0 {
            return Point::ORIGIN;
        }
        let k = len as f64 / l;
        Point::new((self.x as f64 * k).round() as Coord, (self.y as f64 * k).round() as Coord)
    }

    /// `(x, y)` in millimeters, for display.
    #[inline]
    pub fn to_mm(self) -> (f64, f64) {
        (crate::units::to_mm(self.x), crate::units::to_mm(self.y))
    }
}

impl Add for Point {
    type Output = Point;
    #[inline]
    fn add(self, o: Point) -> Point {
        Point::new(self.x + o.x, self.y + o.y)
    }
}

impl AddAssign for Point {
    #[inline]
    fn add_assign(&mut self, o: Point) {
        self.x += o.x;
        self.y += o.y;
    }
}

impl Sub for Point {
    type Output = Point;
    #[inline]
    fn sub(self, o: Point) -> Point {
        Point::new(self.x - o.x, self.y - o.y)
    }
}

impl SubAssign for Point {
    #[inline]
    fn sub_assign(&mut self, o: Point) {
        self.x -= o.x;
        self.y -= o.y;
    }
}

impl Neg for Point {
    type Output = Point;
    #[inline]
    fn neg(self) -> Point {
        Point::new(-self.x, -self.y)
    }
}

impl Mul<Coord> for Point {
    type Output = Point;
    #[inline]
    fn mul(self, k: Coord) -> Point {
        Point::new(self.x * k, self.y * k)
    }
}

/// Exact orientation test: `> 0` if `a → b → c` turns counter-clockwise, `< 0` if clockwise,
/// `0` if collinear.
#[inline]
pub fn orient(a: Point, b: Point, c: Point) -> i128 {
    (b - a).cross(c - a)
}

/// One of the eight octilinear (45°-multiple) directions, counter-clockwise from east.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub enum Dir8 {
    /// 0°
    E = 0,
    /// 45°
    NE = 1,
    /// 90°
    N = 2,
    /// 135°
    NW = 3,
    /// 180°
    W = 4,
    /// 225°
    SW = 5,
    /// 270°
    S = 6,
    /// 315°
    SE = 7,
}

impl Dir8 {
    /// All directions in counter-clockwise order starting at east.
    pub const ALL: [Dir8; 8] = [Dir8::E, Dir8::NE, Dir8::N, Dir8::NW, Dir8::W, Dir8::SW, Dir8::S, Dir8::SE];

    /// The direction with the given index (taken modulo 8).
    #[inline]
    pub fn from_index(i: i32) -> Dir8 {
        Self::ALL[i.rem_euclid(8) as usize]
    }

    /// Index 0..8 (counter-clockwise from east).
    #[inline]
    pub fn index(self) -> i32 {
        self as i32
    }

    /// The (non-normalized) integer step vector: axis directions have length 1, diagonals
    /// have components ±1.
    #[inline]
    pub fn step(self) -> Point {
        const S: [(i64, i64); 8] = [(1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0), (-1, -1), (0, -1), (1, -1)];
        let (x, y) = S[self as usize];
        Point::new(x, y)
    }

    /// Exact direction of a non-zero octilinear vector, `None` otherwise.
    pub fn of(v: Point) -> Option<Dir8> {
        let (sx, sy) = (v.x.signum(), v.y.signum());
        if v == Point::ORIGIN {
            return None;
        }
        if v.x != 0 && v.y != 0 && v.x.abs() != v.y.abs() {
            return None;
        }
        Self::ALL.into_iter().find(|d| d.step() == Point::new(sx, sy))
    }

    /// Rotates by `steps` × 45° counter-clockwise (negative = clockwise).
    #[inline]
    pub fn rotate(self, steps: i32) -> Dir8 {
        Self::from_index(self.index() + steps)
    }

    /// The opposite direction.
    #[inline]
    pub fn opposite(self) -> Dir8 {
        self.rotate(4)
    }

    /// `true` for the four 45° diagonals.
    #[inline]
    pub fn is_diagonal(self) -> bool {
        self.index() % 2 == 1
    }

    /// Smallest number of 45° steps between two directions (0..=4).
    #[inline]
    pub fn turn_steps(self, other: Dir8) -> u8 {
        let d = (other.index() - self.index()).rem_euclid(8);
        d.min(8 - d) as u8
    }

    /// Angle in degrees (0, 45, …, 315).
    #[inline]
    pub fn angle_deg(self) -> u32 {
        self as u32 * 45
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn products_are_exact_for_large_coordinates() {
        let a = Point::new(1 << 30, -(1 << 30));
        let b = Point::new(-(1 << 30), -(1 << 30));
        // 2^60 + 2^60 would overflow nothing in i128.
        assert_eq!(a.dot(b), -(1i128 << 60) + (1i128 << 60));
        assert_eq!(a.cross(b), -(1i128 << 61));
        assert_eq!((a - b).norm2(), 1i128 << 62);
    }

    #[test]
    fn orientation_signs() {
        let o = Point::ORIGIN;
        assert!(orient(o, Point::new(10, 0), Point::new(10, 10)) > 0);
        assert!(orient(o, Point::new(10, 0), Point::new(10, -10)) < 0);
        assert_eq!(orient(o, Point::new(10, 10), Point::new(-5, -5)), 0);
    }

    #[test]
    fn midpoint_rounds_consistently() {
        assert_eq!(Point::new(0, 0).midpoint(Point::new(3, -3)), Point::new(1, -2));
        assert_eq!(Point::new(-1, 1).midpoint(Point::new(1, -1)), Point::ORIGIN);
        let big = Point::new(i64::MAX - 1, i64::MAX - 1);
        assert_eq!(big.midpoint(big), big);
    }

    #[test]
    fn dir8_round_trip() {
        for d in Dir8::ALL {
            assert_eq!(Dir8::of(d.step() * 1234), Some(d));
            assert_eq!(d.opposite().opposite(), d);
            assert_eq!(d.turn_steps(d.rotate(3)), 3);
            assert_eq!(d.turn_steps(d.rotate(-3)), 3);
            assert_eq!(d.turn_steps(d.opposite()), 4);
        }
        assert_eq!(Dir8::of(Point::new(3, 5)), None);
        assert_eq!(Dir8::of(Point::ORIGIN), None);
        assert!(Dir8::NE.is_diagonal() && !Dir8::N.is_diagonal());
        assert_eq!(Dir8::SW.angle_deg(), 225);
    }

    #[test]
    fn with_length_scales() {
        assert_eq!(Point::new(3, 4).with_length(10), Point::new(6, 8));
        assert_eq!(Point::ORIGIN.with_length(10), Point::ORIGIN);
    }
}
