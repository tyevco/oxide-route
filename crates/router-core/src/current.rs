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
//!
//! Via barrels are rated from IPC-2152's universal chart by default: a barrel is heat-sunk
//! by the traces it joins and runs cooler than an equal-area trace, so IPC-2221's inner
//! constant (about 0.55× IPC-2152) is kept only as a selectable, conservative model
//! (`ViaCurrentModel`).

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

/// How a via barrel's current capacity is rated.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ViaCurrentModel {
    /// IPC-2152's universal chart for the barrel's cross-section, without modifiers (the
    /// copper and board-thickness modifiers roughly cancel at 1 oz / 1.6 mm, and the
    /// barrel is heat-sunk by its traces, so the free-air chart bounds its rise).
    #[default]
    Ipc2152,
    /// IPC-2221's inner-layer relation (conservative: about 0.55× IPC-2152).
    Ipc2221Inner,
}

/// IPC-2152 universal chart (Fig 5-2) as fitted by G. Hunter (mbedded.ninja, CC BY 4.0):
/// current (A) of a conductor of `area_mil2` square mils at a rise of `rise_c` °C, or
/// `None` outside the fit's range (1–100 °C, up to 26 A).
pub fn ipc2152_universal_current(area_mil2: f64, rise_c: f64) -> Option<f64> {
    if !(1.0..=100.0).contains(&rise_c) || area_mil2 <= 0.0 {
        return None;
    }
    let i = 0.089_710_902_134
        * rise_c.powf(0.393_792_538_98)
        * area_mil2.powf(0.503_820_536_98 * rise_c.powf(0.038_495_772_461));
    (i <= 26.0).then_some(i)
}

/// Inverse of `ipc2152_universal_current`: square mils for `amps` at `rise_c` °C.
pub fn ipc2152_universal_area(amps: f64, rise_c: f64) -> Option<f64> {
    if !(1.0..=100.0).contains(&rise_c) || amps <= 0.0 || amps > 26.0 {
        return None;
    }
    Some(
        (amps / (0.089_710_902_134 * rise_c.powf(0.393_792_538_98)))
            .powf(1.0 / (0.503_820_536_98 * rise_c.powf(0.038_495_772_461))),
    )
}

/// Current (A) a via barrel of `drill` (nm) plated `plating` (nm) thick carries at a rise
/// of `rise_c` °C under the default model (`ViaCurrentModel::Ipc2152`).
pub fn via_current(drill: Coord, plating: Coord, rise_c: f64) -> f64 {
    via_current_by(ViaCurrentModel::default(), drill, plating, rise_c)
}

/// Current (A) a via barrel carries under `model`: the barrel is a copper tube of
/// cross-section π·t·(d + t). Outside IPC-2152's fitted range the IPC-2221 inner rating
/// is used.
pub fn via_current_by(model: ViaCurrentModel, drill: Coord, plating: Coord, rise_c: f64) -> f64 {
    if drill <= 0 || plating <= 0 {
        return 0.0;
    }
    let (d, t) = (drill as f64 / NM_PER_MIL, plating as f64 / NM_PER_MIL);
    let area_mil2 = std::f64::consts::PI * t * (d + t);
    let inner = || k(false) * rise_c.max(0.0).powf(0.44) * area_mil2.powf(0.725);
    match model {
        ViaCurrentModel::Ipc2152 => ipc2152_universal_current(area_mil2, rise_c).unwrap_or_else(inner),
        ViaCurrentModel::Ipc2221Inner => inner(),
    }
}

/// Width (nm) for `amps` on `layer` of `stackup` (its copper thickness, 35 µm when not
/// given; outer for the first and last layer), by IPC-2221.
pub fn layer_width_for_current(stackup: &Stackup, layer: LayerId, amps: f64, rise_c: f64) -> Coord {
    layer_width_by(stackup, layer, amps, rise_c, &Sizing::default())
}

/// How trace widths are sized for a current (sidecar `[board] current_model`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CurrentModel {
    /// IPC-2221's relation (outer and inner constants), the conservative default.
    #[default]
    Ipc2221,
    /// IPC-2152's universal chart with its copper, board-thickness, plane and substrate
    /// modifiers (`ipc2152_area`); IPC-2221 wherever an input is outside the charts.
    Ipc2152,
    /// IPC-2152's conservative chart: IPC-2221's inner relation on every layer (used for
    /// boards smaller than the charts' 3 × 3 in test boards).
    Ipc2221Internal,
}

/// Current-sizing settings: the model, the substrate's thermal conductivity and an area
/// derating (≥ 1).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sizing {
    /// Model.
    pub model: CurrentModel,
    /// Substrate thermal conductivity (W/m·K), for IPC-2152.
    pub substrate_k: f64,
    /// Cross-section multiplier (≥ 1) applied under every model.
    pub derate: f64,
}

impl Default for Sizing {
    fn default() -> Self {
        Sizing { model: CurrentModel::Ipc2221, substrate_k: DEFAULT_SUBSTRATE_K, derate: 1.0 }
    }
}

/// FR-4's through-plane thermal conductivity (W/m·K), IPC-2152's reference.
pub const DEFAULT_SUBSTRATE_K: f64 = 0.20;

/// Width (nm) for `amps` on `layer` under `sizing`, rounded up to a micrometre.
pub fn layer_width_by(stackup: &Stackup, layer: LayerId, amps: f64, rise_c: f64, sizing: &Sizing) -> Coord {
    if amps <= 0.0 {
        return 0;
    }
    let copper = stackup.layer(layer).copper_thickness.unwrap_or(crate::impedance::DEFAULT_COPPER);
    let external = layer.idx() == 0 || layer.idx() + 1 == stackup.len();
    let derate = sizing.derate.max(1.0);
    let ipc2221 = |external: bool| {
        (width_for_current(amps, rise_c, copper, external) as f64 * derate / 1000.0).ceil() as Coord * 1000
    };
    match sizing.model {
        CurrentModel::Ipc2221 => ipc2221(external),
        CurrentModel::Ipc2221Internal => ipc2221(false),
        CurrentModel::Ipc2152 => {
            let z = stackup.layer_z(layer);
            let plane = stackup.return_planes(layer).into_iter().map(|p| (stackup.layer_z(p) - z).abs()).min();
            let inputs = Ipc2152Inputs { board: stackup.board_thickness(), plane, substrate_k: sizing.substrate_k };
            match ipc2152_area(amps, rise_c, copper, &inputs) {
                Some(area_mil2) => {
                    let width_mil = area_mil2 * derate / (copper as f64 / NM_PER_MIL);
                    ((width_mil * NM_PER_MIL / 1000.0).ceil() as Coord) * 1000
                }
                None => ipc2221(external),
            }
        }
    }
}

/// What IPC-2152's modifiers depend on besides the conductor: board thickness (nm), the
/// distance to the nearest plane (nm, `None`: no plane) and the substrate's thermal
/// conductivity (W/m·K).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ipc2152Inputs {
    /// Board thickness (nm).
    pub board: Coord,
    /// Distance to the nearest plane (nm).
    pub plane: Option<Coord>,
    /// Substrate thermal conductivity (W/m·K).
    pub substrate_k: f64,
}

/// IPC-2152 copper-weight modifier, Σ c[i][j] · I^i · w^j with I in A and w in oz (G.
/// Hunter's fit to the charts, mbedded.ninja, CC BY 4.0); 1 at 3 oz by definition.
const CU_MOD: [[f64; 4]; 6] = [
    [0.98453567795, -0.22281787548, 0.20061423196, -0.041541116264],
    [-0.01657194921, 0.00017520059279, -0.0050615234096, 0.002281483634],
    [0.00088711317661, 0.0013631745743, -0.0002237330971, -0.00010974218613],
    [-6.6729255031e-6, -0.00014976736827, 5.8082340133e-5, -2.4728159584e-6],
    [-7.9576264561e-7, 5.5788354958e-6, -2.4912026388e-6, 2.4000295954e-7],
    [1.6619678738e-8, -7.1122635445e-8, 3.3800191741e-8, -3.9797591878e-9],
];

/// nm of copper per oz/ft².
const NM_PER_OZ: f64 = 34_800.0;

/// IPC-2152's modifiers for a conductor of `copper` (nm) carrying `amps`: (copper, board
/// thickness, plane, substrate), each clamped toward the conservative side, or `None`
/// where an input lies outside the charts on the side a clamp could not make safe
/// (copper outside 0.5–3 oz, a board under 0.72 mm, a substrate under 0.18 W/m·K).
pub fn ipc2152_modifiers(amps: f64, copper: Coord, inputs: &Ipc2152Inputs) -> Option<(f64, f64, f64, f64)> {
    let oz = copper as f64 / NM_PER_OZ;
    if !(0.5..=3.0).contains(&oz) || inputs.board < 720_000 || inputs.substrate_k < 0.18 {
        return None;
    }
    let cu = (0..6)
        .flat_map(|i| (0..4).map(move |j| (i, j)))
        .map(|(i, j)| CU_MOD[i][j] * amps.powi(i as i32) * oz.powi(j as i32))
        .sum::<f64>();
    // A thicker board spreads heat better: past the chart, its edge (more area).
    let board_mil = inputs.board.min(2_360_000) as f64 / NM_PER_MIL;
    let board = 24.929_779_905 * board_mil.powf(-0.755_019_979_29);
    // A nearer plane sinks heat: no credit beyond 2.4 mm, and none nearer than 0.144 mm.
    let plane = match inputs.plane {
        Some(d) if d <= 2_400_000 => {
            let mil = d.max(144_000) as f64 / NM_PER_MIL;
            (0.003_129_866_291_1 * mil + 0.404_508_838_23).min(1.0)
        }
        _ => 1.0,
    };
    // Conductivity in BTU/(h·ft·°F) (1 W/(m·K) = 0.5778).
    let k = inputs.substrate_k.min(0.34) / 1.730_735;
    let substrate = -1.421_014_816_7 * k + 1.195_817_413_4;
    Some((cu, board, plane, substrate))
}

/// IPC-2152 cross-section (mil²) for `amps` at a rise of `rise_c` °C in `copper` (nm) of
/// a board described by `inputs`: the universal chart's area times every modifier, or
/// `None` outside the charts (then IPC-2221 applies).
pub fn ipc2152_area(amps: f64, rise_c: f64, copper: Coord, inputs: &Ipc2152Inputs) -> Option<f64> {
    let (cu, board, plane, substrate) = ipc2152_modifiers(amps, copper, inputs)?;
    Some(ipc2152_universal_area(amps, rise_c)? * cu * board * plane * substrate)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_small_via_carries_about_an_ampere() {
        // 0.3 mm drill, 25 µm plating, 10 °C: about 1.68 A from IPC-2152's chart; the
        // IPC-2221 inner model keeps the old 0.95 A (the usual "1 A per via").
        let i = via_current(300_000, 25_000, 10.0);
        assert!((i - 1.68).abs() < 0.05, "{i}");
        let old = via_current_by(ViaCurrentModel::Ipc2221Inner, 300_000, 25_000, 10.0);
        assert!((old - 0.95).abs() < 0.03, "{old}");
        // The chart's fit and its inverse agree.
        let a = ipc2152_universal_area(2.0, 20.0).unwrap();
        assert!((ipc2152_universal_current(a, 20.0).unwrap() - 2.0).abs() < 1e-9);
        assert_eq!(ipc2152_universal_current(40.0, 150.0), None);
        // A thicker barrel carries more; no plating, nothing.
        assert!(via_current(300_000, 35_000, 10.0) > i);
        assert_eq!(via_current(300_000, 0, 10.0), 0.0);
    }

    /// J. Olson's worked example read off the IPC-2152 charts (10 A, 20 °C, 1 oz, plane at
    /// 20 mil, 62 mil board): universal area ≈ 520 mil², copper 0.84, plane 0.47, board
    /// 1.08, about 224 mil² in all.
    #[test]
    fn ipc2152_against_olsons_example() {
        let mil = |m: f64| (m * NM_PER_MIL) as Coord;
        let inputs = Ipc2152Inputs { board: mil(62.0), plane: Some(mil(20.0)), substrate_k: 0.20 };
        let a = ipc2152_universal_area(10.0, 20.0).unwrap();
        assert!((a - 520.0).abs() < 10.0, "{a}");
        let (cu, board, plane, k) = ipc2152_modifiers(10.0, 34_800, &inputs).unwrap();
        assert!((cu - 0.84).abs() < 0.01 && (plane - 0.47).abs() < 0.01, "{cu} {plane}");
        assert!((board - 1.08).abs() < 0.04, "{board}");
        assert!((k - 1.0).abs() < 0.05, "{k}");
        let area = ipc2152_area(10.0, 20.0, 34_800, &inputs).unwrap();
        assert!((area - 224.0).abs() < 10.0, "{area}");
        // Clamps: no plane credit past 2.4 mm; a thin board, odd copper or a poor
        // substrate falls back (None) to IPC-2221.
        let far = Ipc2152Inputs { plane: Some(3_000_000), ..inputs };
        assert_eq!(ipc2152_modifiers(10.0, 34_800, &far).unwrap().2, 1.0);
        assert!(ipc2152_modifiers(10.0, 34_800, &Ipc2152Inputs { board: 500_000, ..inputs }).is_none());
        assert!(ipc2152_modifiers(10.0, 10_000, &inputs).is_none());
        assert!(ipc2152_modifiers(10.0, 34_800, &Ipc2152Inputs { substrate_k: 0.1, ..inputs }).is_none());
    }

    #[test]
    fn layer_widths_by_model() {
        use crate::layer::Layer;
        let um = 1_000;
        let st = Stackup::new(vec![
            Layer::signal("F.Cu").with_thickness_below(200 * um),
            Layer::plane("In1.Cu", Some("GND")).with_thickness_below(1_000 * um),
            Layer::signal("In2.Cu").with_thickness_below(200 * um),
            Layer::signal("B.Cu"),
        ]);
        let (inner, outer) = (LayerId(2), LayerId(0));
        let by = |model, derate| layer_width_by(&st, inner, 3.0, 10.0, &Sizing { model, derate, ..Sizing::default() });
        let w2221 = by(CurrentModel::Ipc2221, 1.0);
        let w2152 = by(CurrentModel::Ipc2152, 1.0);
        // IPC-2152 credits the board and the plane: an inner trace comes out narrower.
        assert!(w2152 < w2221, "{w2152} vs {w2221}");
        // Derating widens under either model.
        assert!(by(CurrentModel::Ipc2152, 1.5) > w2152 * 14 / 10);
        assert!(by(CurrentModel::Ipc2221, 1.5) > w2221 * 14 / 10);
        // The conservative chart sizes an outer trace as an inner one.
        let outer_by = |model| layer_width_by(&st, outer, 3.0, 10.0, &Sizing { model, ..Sizing::default() });
        assert_eq!(outer_by(CurrentModel::Ipc2221Internal), w2221);
        assert!(outer_by(CurrentModel::Ipc2221) < w2221);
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
    /// lands within a fifth of the traces' widths. The via is rated from IPC-2152's chart
    /// (IPC-2221's inner constant gives only about 0.6 of it).
    #[test]
    fn ipc2221_against_ipc2152_reference_points() {
        let mil = |m: f64| (m * NM_PER_MIL) as Coord;
        for (amps, mils) in [(1.0, 6.0), (3.0, 20.0)] {
            let w = width_for_current(amps, 40.0, 35_000, true) as f64;
            let r = w / mil(mils) as f64;
            assert!((0.8..1.2).contains(&r), "{amps} A: {w} nm against {mils} mil ({r:.2})");
        }
        let via = via_current(mil(13.0), 25_000, 40.0);
        assert!((0.9..1.2).contains(&(via / 3.2)), "13 mil via: {via:.2} A against 3.2 A");
        let old = via_current_by(ViaCurrentModel::Ipc2221Inner, mil(13.0), 25_000, 40.0);
        assert!((0.5..0.7).contains(&(old / 3.2)), "13 mil via (IPC-2221 inner): {old:.2} A");
    }
}
