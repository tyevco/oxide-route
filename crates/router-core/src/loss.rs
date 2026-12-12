//! Transmission-line loss estimates for loss budgets.
//!
//! Bogatin's closed-form estimates (*Signal and Power Integrity Simplified*, 3rd ed., §9):
//! conductor (skin-effect) loss about 36 / (w·Z0) · √f dB per inch (w in mils, f in GHz,
//! smooth copper), and dielectric loss about 2.3 · f · Df · √Dk dB per inch, independent of
//! the geometry. Typical channels lose 0.1–0.2 dB/inch/GHz; about 10 dB at the Nyquist
//! frequency is what an unequalised receiver tolerates (p 486). These are budget numbers,
//! not a field solution: surface roughness can add about a third to the conductor loss, and
//! microstrip loses a little less in the dielectric than the effective Dk suggests.

use crate::layer::{LayerId, Stackup};
use crate::units::Coord;

/// Loss tangent assumed where the stackup gives none (FR4).
pub const DEFAULT_DF: f64 = 0.02;
/// Characteristic impedance assumed for a class without an impedance target (Ω).
pub const DEFAULT_Z0: f64 = 50.0;

/// Frequency at which a dielectric's εr is quoted when the stackup does not say (GHz).
pub const DEFAULT_DK_FREQUENCY_GHZ: f64 = 1.0;

/// Knee frequency (GHz) of an edge of rise time `rise_ps` (10–90 %): 0.35 / t_r, the
/// highest frequency that matters to it (Bogatin, *SI/PI Simplified* §2).
pub fn knee_ghz(rise_ps: f64) -> f64 {
    350.0 / rise_ps
}

/// Dielectric constant at `f_ghz` of a material quoted at `dk0` at `f0_ghz` with loss
/// tangent `df`. A causal dielectric's Dk falls with the log of frequency at a rate set by
/// its Df, so one Dk / Df pair fixes it at every frequency (Bogatin, *SI/PI Simplified*
/// pp 188–189); for a loss tangent flat over the band (the wideband Debye model) the slope
/// is 2/π · Df per natural-log unit of frequency: `dk0 · (1 − 2/π · Df · ln(f / f0))`.
pub fn dk_at(dk0: f64, df: f64, f0_ghz: f64, f_ghz: f64) -> f64 {
    if !(f_ghz > 0.0 && f0_ghz > 0.0) {
        return dk0;
    }
    (dk0 * (1.0 - 2.0 / std::f64::consts::PI * df * (f_ghz / f0_ghz).ln())).max(1.0)
}

/// Conductor loss (dB per mm) of a `width` trace of impedance `z0` at `f_ghz`.
pub fn conductor_db_per_mm(width: Coord, z0: f64, f_ghz: f64) -> f64 {
    let w_mil = width.max(1) as f64 / 25_400.0;
    36.0 / (w_mil * z0) * f_ghz.max(0.0).sqrt() / 25.4
}

/// Dielectric loss (dB per mm) at `f_ghz` for loss tangent `df` and dielectric constant `dk`.
pub fn dielectric_db_per_mm(df: f64, dk: f64, f_ghz: f64) -> f64 {
    2.3 * f_ghz.max(0.0) * df * dk.max(1.0).sqrt() / 25.4
}

/// Total loss (dB per mm) of a `width` trace of impedance `z0` on `layer` at `f_ghz`.
pub fn db_per_mm(stackup: &Stackup, layer: LayerId, width: Coord, z0: f64, f_ghz: f64) -> f64 {
    let dk = stackup.layer(layer).effective_dk();
    conductor_db_per_mm(width, z0, f_ghz) + dielectric_db_per_mm(stackup.loss_tangent(layer), dk, f_ghz)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dk_falls_with_the_log_of_frequency() {
        // FR4 (Dk 4.3, Df 0.02 at 1 GHz): about 1.3 % lower per decade.
        let at10 = dk_at(4.3, 0.02, 1.0, 10.0);
        assert!((at10 - 4.3 * (1.0 - 0.02 * 2.0 / std::f64::consts::PI * 10f64.ln())).abs() < 1e-12);
        assert!((4.3 - at10 - 0.126).abs() < 0.001, "{at10}");
        assert!(dk_at(4.3, 0.02, 1.0, 0.1) > 4.3);
        assert_eq!(dk_at(4.3, 0.0, 1.0, 10.0), 4.3);
        assert_eq!(dk_at(4.3, 0.02, 1.0, 1.0), 4.3);
        // A stackup moved to another frequency; quoted there already, it stays.
        let mut st =
            crate::layer::Stackup::new(vec![crate::layer::Layer::signal("F.Cu"), crate::layer::Layer::signal("B.Cu")]);
        st.layer_mut(LayerId(0)).dielectric_er = Some(4.3);
        let hi = st.at_frequency(10.0);
        assert!((hi.layer(LayerId(0)).dielectric_er.unwrap() - at10).abs() < 1e-12);
        assert_eq!(hi.at_frequency(10.0).layer(LayerId(0)).dielectric_er, hi.layer(LayerId(0)).dielectric_er);
        st.set_dk_frequency_ghz(Some(10.0));
        assert_eq!(st.at_frequency(10.0).layer(LayerId(0)).dielectric_er, Some(4.3));
        // A 100 ps edge has its knee at 3.5 GHz.
        assert!((knee_ghz(100.0) - 3.5).abs() < 1e-12);
    }

    #[test]
    fn bogatins_worked_examples() {
        // 10 mil, 50 Ω, 1 GHz: about 0.07 dB/inch from the conductor.
        let c = conductor_db_per_mm(254_000, 50.0, 1.0) * 25.4;
        assert!((c - 0.072).abs() < 0.002, "{c}");
        // FR4 (Dk 4.3, Df 0.02) at 1 GHz: about 0.1 dB/inch from the dielectric.
        let d = dielectric_db_per_mm(0.02, 4.3, 1.0) * 25.4;
        assert!((d - 0.095).abs() < 0.002, "{d}");
        // Conductor loss grows with √f, dielectric loss with f.
        assert!((conductor_db_per_mm(254_000, 50.0, 4.0) / conductor_db_per_mm(254_000, 50.0, 1.0) - 2.0).abs() < 1e-9);
        assert!((dielectric_db_per_mm(0.02, 4.3, 4.0) / dielectric_db_per_mm(0.02, 4.3, 1.0) - 4.0).abs() < 1e-9);
    }
}
