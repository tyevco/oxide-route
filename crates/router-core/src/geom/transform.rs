//! Rigid placement transforms (mirror → rotate → translate).

use serde::{Deserialize, Serialize};

use super::Point;
use crate::units::Coord;

/// A placement transform applied as: optional mirror about the local y axis (x ↦ −x, used
/// for components on the back side), then counter-clockwise rotation, then translation.
///
/// Rotation is stored in integer millidegrees. Multiples of 90° are applied exactly;
/// other angles go through `f64` trigonometry and round to the nearest nanometer.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct Transform {
    /// Translation applied last.
    pub offset: Point,
    /// Counter-clockwise rotation in millidegrees.
    pub rotation_mdeg: i32,
    /// Mirror x before rotating.
    pub mirror_x: bool,
}

impl Transform {
    /// The identity transform.
    pub const IDENTITY: Transform = Transform { offset: Point::ORIGIN, rotation_mdeg: 0, mirror_x: false };

    /// Creates a transform.
    pub fn new(offset: Point, rotation_mdeg: i32, mirror_x: bool) -> Self {
        Transform { offset, rotation_mdeg: rotation_mdeg.rem_euclid(360_000), mirror_x }
    }

    /// Pure translation.
    pub fn translate(offset: Point) -> Self {
        Transform { offset, ..Self::IDENTITY }
    }

    /// Applies the transform to a point.
    #[inline]
    pub fn apply(&self, p: Point) -> Point {
        self.apply_vector(p) + self.offset
    }

    /// Applies mirror + rotation only (no translation), e.g. to direction vectors.
    #[inline]
    pub fn apply_vector(&self, p: Point) -> Point {
        let x = if self.mirror_x { -p.x } else { p.x };
        rotate(Point::new(x, p.y), self.rotation_mdeg)
    }

    /// `true` when the rotation is a multiple of 90° (the transform is exact).
    #[inline]
    pub fn is_exact(&self) -> bool {
        self.rotation_mdeg.rem_euclid(90_000) == 0
    }
}

/// Rotates `p` counter-clockwise about the origin by `mdeg` millidegrees.
pub fn rotate(p: Point, mdeg: i32) -> Point {
    match mdeg.rem_euclid(360_000) {
        0 => p,
        90_000 => Point::new(-p.y, p.x),
        180_000 => Point::new(-p.x, -p.y),
        270_000 => Point::new(p.y, -p.x),
        m => {
            let (s, c) = (m as f64 / 1000.0).to_radians().sin_cos();
            let (x, y) = (p.x as f64, p.y as f64);
            Point::new((x * c - y * s).round() as Coord, (x * s + y * c).round() as Coord)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn right_angle_rotations_are_exact() {
        let p = Point::new(3, 1);
        assert_eq!(rotate(p, 90_000), Point::new(-1, 3));
        assert_eq!(rotate(p, 180_000), Point::new(-3, -1));
        assert_eq!(rotate(p, -90_000), Point::new(1, -3));
        assert_eq!(rotate(p, 450_000), Point::new(-1, 3));
    }

    #[test]
    fn arbitrary_rotation_rounds() {
        let p = Point::new(1_000_000, 0);
        let r = rotate(p, 45_000);
        assert_eq!(r, Point::new(707_107, 707_107));
    }

    #[test]
    fn mirror_then_rotate_then_translate() {
        let t = Transform::new(Point::new(100, 200), 90_000, true);
        // (3, 1) -> mirror (-3, 1) -> rot90 (-1, -3) -> +offset.
        assert_eq!(t.apply(Point::new(3, 1)), Point::new(99, 197));
        assert!(t.is_exact());
        assert!(!Transform::new(Point::ORIGIN, 30_000, false).is_exact());
        assert_eq!(Transform::new(Point::ORIGIN, -90_000, false).rotation_mdeg, 270_000);
    }
}
