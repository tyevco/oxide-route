//! Exact Specctra unit handling.
//!
//! DSN coordinates are decimal numbers in the file's `(unit …)`; SES coordinates are
//! integers counted in the session's `(resolution …)` steps. Both are converted to `i64`
//! nanometers with exact rational arithmetic (no `f64`), rounding half away from zero.

use std::fmt;

use router_core::units::Coord;

/// A Specctra length unit.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum DsnUnit {
    /// Inch (25.4 mm).
    Inch,
    /// Thousandth of an inch.
    Mil,
    /// Centimetre.
    Cm,
    /// Millimetre.
    Mm,
    /// Micrometre.
    Um,
}

impl DsnUnit {
    /// Parses a unit keyword (case-insensitive).
    pub fn parse(s: &str) -> Option<Self> {
        Some(match s.to_ascii_lowercase().as_str() {
            "inch" => DsnUnit::Inch,
            "mil" => DsnUnit::Mil,
            "cm" => DsnUnit::Cm,
            "mm" => DsnUnit::Mm,
            "um" => DsnUnit::Um,
            _ => return None,
        })
    }

    /// Nanometers per unit.
    pub const fn nm(self) -> i64 {
        match self {
            DsnUnit::Inch => 25_400_000,
            DsnUnit::Mil => 25_400,
            DsnUnit::Cm => 10_000_000,
            DsnUnit::Mm => 1_000_000,
            DsnUnit::Um => 1_000,
        }
    }

    /// Keyword as written in DSN / SES files.
    pub const fn as_str(self) -> &'static str {
        match self {
            DsnUnit::Inch => "inch",
            DsnUnit::Mil => "mil",
            DsnUnit::Cm => "cm",
            DsnUnit::Mm => "mm",
            DsnUnit::Um => "um",
        }
    }
}

impl fmt::Display for DsnUnit {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.as_str())
    }
}

/// `(resolution UNIT N)`: `N` steps per `UNIT`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct Resolution {
    /// Base unit.
    pub unit: DsnUnit,
    /// Steps per unit (> 0).
    pub per_unit: i64,
}

impl Resolution {
    /// KiCad's export default, `(resolution um 10)` (0.1 µm steps).
    pub const KICAD: Resolution = Resolution { unit: DsnUnit::Um, per_unit: 10 };

    /// Converts a step count to nanometers (rounded).
    pub fn to_nm(self, counts: i64) -> Coord {
        div_round(counts as i128 * self.unit.nm() as i128, self.per_unit as i128) as Coord
    }

    /// Converts nanometers to the nearest step count.
    pub fn to_counts(self, nm: Coord) -> i64 {
        div_round(nm as i128 * self.per_unit as i128, self.unit.nm() as i128) as i64
    }

    /// `true` if `nm` lies exactly on the resolution grid.
    pub fn is_exact(self, nm: Coord) -> bool {
        (nm as i128 * self.per_unit as i128) % self.unit.nm() as i128 == 0
    }

    /// Nanometers per step, if that is an integer.
    pub fn nm_per_count(self) -> Option<Coord> {
        (self.unit.nm() % self.per_unit == 0).then(|| self.unit.nm() / self.per_unit)
    }
}

impl fmt::Display for Resolution {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{} {}", self.unit, self.per_unit)
    }
}

/// Integer division rounding half away from zero. `den` must be positive.
pub(crate) fn div_round(num: i128, den: i128) -> i128 {
    debug_assert!(den > 0);
    let q = num / den;
    let r = num % den;
    if 2 * r.abs() >= den { q + num.signum() } else { q }
}

/// Parses a decimal number (`-12`, `0.5`, `.25`, `1e3`, `-2.5E-1`) exactly and returns
/// `round(value · num / den)`. Returns `None` on malformed input or overflow.
pub fn parse_scaled(s: &str, num: i64, den: i64) -> Option<i64> {
    let (neg, body) = match s.as_bytes().first()? {
        b'-' => (true, &s[1..]),
        b'+' => (false, &s[1..]),
        _ => (false, s),
    };
    let (mantissa_str, exp) = match body.find(['e', 'E']) {
        Some(i) => (&body[..i], body[i + 1..].parse::<i32>().ok()?),
        None => (body, 0),
    };
    let (int_part, frac_part) = mantissa_str.split_once('.').unwrap_or((mantissa_str, ""));
    if int_part.is_empty() && frac_part.is_empty() {
        return None;
    }
    if !int_part.bytes().chain(frac_part.bytes()).all(|b| b.is_ascii_digit()) {
        return None;
    }
    let digits = format!("{int_part}{frac_part}");
    let digits = digits.trim_start_matches('0');
    if digits.len() > 30 {
        return None;
    }
    let mut m: i128 = if digits.is_empty() { 0 } else { digits.parse().ok()? };
    if neg {
        m = -m;
    }
    let exp10 = exp.checked_sub(i32::try_from(frac_part.len()).ok()?)?;
    let mut n = m.checked_mul(num as i128)?;
    let mut d = den as i128;
    if exp10 >= 0 {
        n = n.checked_mul(10i128.checked_pow(exp10 as u32)?)?;
    } else {
        d = d.checked_mul(10i128.checked_pow(exp10.unsigned_abs())?)?;
    }
    i64::try_from(div_round(n, d)).ok()
}

/// Formats `value / den` as a short exact decimal when possible (`90`, `45.5`, `0.125`),
/// falling back to six decimals.
pub fn format_ratio(value: i64, den: i64) -> String {
    debug_assert!(den > 0);
    let neg = value < 0;
    let v = value.unsigned_abs() as u128;
    let d = den as u128;
    let int = v / d;
    let mut rem = v % d;
    let mut s = format!("{}{int}", if neg && v != 0 { "-" } else { "" });
    if rem != 0 {
        s.push('.');
        for _ in 0..6 {
            rem *= 10;
            s.push(char::from(b'0' + (rem / d) as u8));
            rem %= d;
            if rem == 0 {
                break;
            }
        }
    }
    s
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn decimal_parsing_is_exact() {
        let um = DsnUnit::Um.nm();
        assert_eq!(parse_scaled("-6000", um, 1), Some(-6_000_000));
        assert_eq!(parse_scaled("200.1", um, 1), Some(200_100));
        assert_eq!(parse_scaled(".25", um, 1), Some(250));
        assert_eq!(parse_scaled("+1e3", um, 1), Some(1_000_000));
        assert_eq!(parse_scaled("-2.5E-1", um, 1), Some(-250));
        assert_eq!(parse_scaled("0.0004", um, 1), Some(0)); // 0.4 nm rounds to 0
        assert_eq!(parse_scaled("0.0005", um, 1), Some(1)); // half away from zero
        assert_eq!(parse_scaled("-0.0005", um, 1), Some(-1));
        assert_eq!(parse_scaled("3.937", DsnUnit::Mil.nm(), 1), Some(100_000)); // 99 999.8 nm
        assert_eq!(parse_scaled("90.5", 1000, 1), Some(90_500)); // degrees → millidegrees
        for bad in ["", "-", ".", "1.2.3", "abc", "1e", "1x", "--1", "1e99999"] {
            assert_eq!(parse_scaled(bad, um, 1), None, "{bad}");
        }
    }

    #[test]
    fn resolution_round_trip() {
        let r = Resolution::KICAD;
        assert_eq!(r.to_nm(1_500_000), 150_000_000);
        assert_eq!(r.to_counts(150_000_000), 1_500_000);
        assert_eq!(r.to_counts(149), 1); // 1.49 steps
        assert_eq!(r.to_counts(-150), -2); // -1.5 steps, half away from zero
        assert!(r.is_exact(300) && !r.is_exact(350));
        assert_eq!(r.nm_per_count(), Some(100));
        let mil = Resolution { unit: DsnUnit::Mil, per_unit: 1000 };
        assert_eq!(mil.to_nm(1), 25); // 25.4 nm
        assert_eq!(mil.nm_per_count(), None);
        assert_eq!(mil.to_counts(25_400), 1000);
        assert_eq!(parse_scaled("15", DsnUnit::Um.nm(), 10), Some(1_500));
    }

    #[test]
    fn ratio_formatting() {
        assert_eq!(format_ratio(90_000, 1000), "90");
        assert_eq!(format_ratio(45_500, 1000), "45.5");
        assert_eq!(format_ratio(-125, 1000), "-0.125");
        assert_eq!(format_ratio(0, 1000), "0");
        assert_eq!(format_ratio(1, 3), "0.333333");
    }
}
