//! Fixed-point length units.
//!
//! Every coordinate and length inside oxide-route is an [`Coord`] (`i64`) number of
//! **nanometers**. External units (mm, µm, mil, Specctra resolution units) are converted
//! exactly once, at ingestion, and never again — this keeps 45°/90° geometry free of
//! floating-point drift.

/// A length or coordinate in nanometers.
pub type Coord = i64;

/// One nanometer.
pub const NM: Coord = 1;
/// One micrometer in nanometers.
pub const UM: Coord = 1_000;
/// One millimeter in nanometers.
pub const MM: Coord = 1_000_000;
/// One mil (1/1000 inch) in nanometers.
pub const MIL: Coord = 25_400;
/// One inch in nanometers.
pub const INCH: Coord = 25_400_000;

/// Largest supported absolute coordinate (2^30 nm ≈ 1.07 m).
///
/// The exact geometric predicates evaluate squared distances and cross products in `i128`.
/// Keeping every coordinate within `±MAX_COORD` (so every coordinate *difference* fits in
/// 2^31) guarantees those products never overflow.
pub const MAX_COORD: Coord = 1 << 30;

/// Converts millimeters to nanometers, rounding to the nearest nanometer.
#[inline]
pub fn mm(v: f64) -> Coord {
    (v * MM as f64).round() as Coord
}

/// Converts micrometers to nanometers, rounding to the nearest nanometer.
#[inline]
pub fn um(v: f64) -> Coord {
    (v * UM as f64).round() as Coord
}

/// Converts mils to nanometers, rounding to the nearest nanometer.
#[inline]
pub fn mil(v: f64) -> Coord {
    (v * MIL as f64).round() as Coord
}

/// Converts nanometers to millimeters (for display / reporting only).
#[inline]
pub fn to_mm(c: Coord) -> f64 {
    c as f64 / MM as f64
}

/// Converts nanometers to micrometers (for display / reporting only).
#[inline]
pub fn to_um(c: Coord) -> f64 {
    c as f64 / UM as f64
}

/// Returns `true` when `c` is inside the supported coordinate range.
#[inline]
pub fn in_range(c: Coord) -> bool {
    (-MAX_COORD..=MAX_COORD).contains(&c)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn conversions_round_trip() {
        assert_eq!(mm(0.8), 800_000);
        assert_eq!(um(150.0), 150_000);
        assert_eq!(mil(3.0), 76_200);
        assert_eq!(mm(1.27), 1_270_000);
        assert!((to_mm(mm(12.345_678)) - 12.345_678).abs() < 1e-9);
        assert_eq!(INCH, 1000 * MIL);
    }

    #[test]
    fn range_check() {
        assert!(in_range(MAX_COORD));
        assert!(!in_range(MAX_COORD + 1));
        assert!(in_range(-MAX_COORD));
    }
}
