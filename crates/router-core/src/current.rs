//! Current-carrying width of a trace (IPC-2221).
//!
//! IPC-2221's conductor-sizing relation fits a trace's temperature rise to its current and
//! cross-section: `I = k · ΔT^0.44 · A^0.725`, with `I` in amperes, `ΔT` in °C above
//! ambient, `A` in square mils, `k = 0.048` for outer layers and `0.024` for inner ones
//! (buried in dielectric, a trace sheds heat about half as well). IPC-2152 replaced it with
//! measured charts that credit nearby planes and board thickness; those charts are not
//! public formulas, and IPC-2221 is the conservative side of them (it asks for wider
//! traces), so a width sized here is safe where IPC-2152 would also allow it. The relation
//! is fitted for currents up to about 35 A, outer widths up to about 10 mm and rises of
//! 10–100 °C.

use crate::layer::{LayerId, Stackup};
use crate::units::Coord;

/// Temperature rise assumed when a class gives none (°C), a common design choice.
pub const DEFAULT_RISE_C: f64 = 10.0;

/// nm per mil.
const NM_PER_MIL: f64 = 25_400.0;

fn k(external: bool) -> f64 {
    if external { 0.048 } else { 0.024 }
}

/// Width (nm) a trace of copper thickness `copper` (nm) needs to carry `amps` with a rise
/// of `rise_c` °C, rounded up to a micrometre. `external`: an outer layer.
pub fn width_for_current(amps: f64, rise_c: f64, copper: Coord, external: bool) -> Coord {
    if amps <= 0.0 || copper <= 0 {
        return 0;
    }
    let rise = rise_c.max(0.1);
    let area_mil2 = (amps / (k(external) * rise.powf(0.44))).powf(1.0 / 0.725);
    let width_mil = area_mil2 / (copper as f64 / NM_PER_MIL);
    let nm = width_mil * NM_PER_MIL;
    ((nm / 1000.0).ceil() as Coord) * 1000
}

/// Current (A) a trace `width` × `copper` (nm) carries at a rise of `rise_c` °C.
pub fn current_for_width(width: Coord, copper: Coord, rise_c: f64, external: bool) -> f64 {
    if width <= 0 || copper <= 0 {
        return 0.0;
    }
    let area_mil2 = (width as f64 / NM_PER_MIL) * (copper as f64 / NM_PER_MIL);
    k(external) * rise_c.max(0.0).powf(0.44) * area_mil2.powf(0.725)
}

/// Current (A) a via barrel of `drill` (nm) plated `plating` (nm) thick carries at a rise
/// of `rise_c` °C: the barrel is a copper tube of cross-section π·t·(d + t), rated with the
/// inner-layer constant (it runs through the board; Sierra Circuits via guide p 40).
pub fn via_current(drill: Coord, plating: Coord, rise_c: f64) -> f64 {
    if drill <= 0 || plating <= 0 {
        return 0.0;
    }
    let (d, t) = (drill as f64 / NM_PER_MIL, plating as f64 / NM_PER_MIL);
    let area_mil2 = std::f64::consts::PI * t * (d + t);
    k(false) * rise_c.max(0.0).powf(0.44) * area_mil2.powf(0.725)
}

/// Width (nm) for `amps` on `layer` of `stackup` (its copper thickness, 35 µm when not
/// given; outer for the first and last layer).
pub fn layer_width_for_current(stackup: &Stackup, layer: LayerId, amps: f64, rise_c: f64) -> Coord {
    let copper = stackup.layer(layer).copper_thickness.unwrap_or(crate::impedance::DEFAULT_COPPER);
    let external = layer.idx() == 0 || layer.idx() + 1 == stackup.len();
    width_for_current(amps, rise_c, copper, external)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_small_via_carries_about_an_ampere() {
        // 0.3 mm drill, 25 µm plating, 10 °C: about 0.95 A (the usual "1 A per via").
        let i = via_current(300_000, 25_000, 10.0);
        assert!((i - 0.95).abs() < 0.03, "{i}");
        // A thicker barrel carries more; no plating, nothing.
        assert!(via_current(300_000, 35_000, 10.0) > i);
        assert_eq!(via_current(300_000, 0, 10.0), 0.0);
    }

    #[test]
    fn ipc2221_widths() {
        // 1 A, 10 °C, 1 oz (35 µm): ≈ 11.8 mil outside, ≈ 30.8 mil inside.
        let ext = width_for_current(1.0, 10.0, 35_000, true);
        let int = width_for_current(1.0, 10.0, 35_000, false);
        assert!((ext - 300_000).abs() <= 3_000, "{ext}");
        assert!((int - 781_000).abs() <= 6_000, "{int}");
        // Round trip, and the inverse is monotonic.
        assert!((current_for_width(ext, 35_000, 10.0, true) - 1.0).abs() < 0.01);
        assert!(current_for_width(2 * ext, 35_000, 10.0, true) > 1.5);
        // Thicker copper or a larger allowed rise: narrower.
        assert!(width_for_current(1.0, 10.0, 70_000, true) < ext / 2 + 1_000);
        assert!(width_for_current(1.0, 30.0, 35_000, true) < ext);
        assert_eq!(width_for_current(0.0, 10.0, 35_000, true), 0);
    }

    /// IPC-2152 reference points (Bogatin, *Practical Guide to Prototype Breadboard and PCB
    /// Design* pp 129–133: a calculator implementing IPC-2152, 1 oz outer copper, 40 °C
    /// rise, and his bench tests, which found IPC-2152 conservative): a 6 mil trace carries
    /// about 1 A, a 20 mil trace about 3 A, a 13 mil through-hole via about 3 A. IPC-2221
    /// lands within a fifth of the traces' widths. Its via rating, with the inner-layer
    /// constant for a barrel buried in the board, is lower: about 0.6 of IPC-2152's.
    #[test]
    fn ipc2221_against_ipc2152_reference_points() {
        let mil = |m: f64| (m * NM_PER_MIL) as Coord;
        for (amps, mils) in [(1.0, 6.0), (3.0, 20.0)] {
            let w = width_for_current(amps, 40.0, 35_000, true) as f64;
            let r = w / mil(mils) as f64;
            assert!((0.8..1.2).contains(&r), "{amps} A: {w} nm against {mils} mil ({r:.2})");
        }
        let via = via_current(mil(13.0), 25_000, 40.0);
        assert!((0.5..0.7).contains(&(via / 3.2)), "13 mil via: {via:.2} A against 3.2 A");
    }
}
