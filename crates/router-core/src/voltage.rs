//! Voltage-dependent conductor spacing (IPC-2221B, Table 6-1).
//!
//! Two conductors at different potentials need a minimum spacing that grows with the
//! voltage between them and depends on where they are: inside the board (laminate between
//! them), or on an outer layer, bare or coated, at sea level or above 3050 m (thinner air
//! breaks down sooner). The table rows are peak voltage (DC or AC peak); above 500 V the
//! spacing grows linearly per volt. Component leads (the table's A6 / A7 columns) are
//! not modelled: pads are treated as conductors of the board.
//!
//! Source of the values: IPC-2221B Table 6-1, as reproduced in the Sierra Circuits *PCB
//! Trace and Space Handbook* (pp. 20–21). Creepage over surfaces for mains-connected
//! products (IEC 62368-1) is a separate, product-safety requirement and is not checked.

use serde::{Deserialize, Serialize};

use crate::units::Coord;

/// What covers the outer layers (picks the table column for external conductors).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Coating {
    /// Bare board or solder mask only (B2, or B3 above 3050 m).
    #[default]
    None,
    /// A permanent polymer coating over the bare board (B4).
    Polymer,
    /// Conformal coating over the assembled board (A5).
    Conformal,
}

/// Board environment for voltage spacing.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct VoltageEnvironment {
    /// Coating of the outer layers.
    #[serde(default)]
    pub coating: Coating,
    /// Operated above 3050 m (10 000 ft): bare outer conductors use the B3 column.
    #[serde(default)]
    pub above_3050_m: bool,
}

/// Upper end of each voltage row (V), and the spacings (µm) for B1 (internal), B2 (external
/// bare, ≤ 3050 m), B3 (external bare, > 3050 m), B4 (polymer coated), A5 (conformal).
const ROWS: [(f64, [u32; 5]); 9] = [
    (15.0, [50, 100, 100, 50, 130]),
    (30.0, [50, 100, 100, 50, 130]),
    (50.0, [100, 600, 600, 130, 130]),
    (100.0, [100, 600, 1_500, 130, 130]),
    (150.0, [200, 600, 3_200, 400, 400]),
    (170.0, [200, 1_250, 3_200, 400, 400]),
    (250.0, [200, 1_250, 6_400, 400, 400]),
    (300.0, [200, 1_250, 12_500, 400, 400]),
    (500.0, [250, 2_500, 12_500, 800, 800]),
];

/// Above 500 V: spacing per volt (µm / V) for the same columns.
const PER_VOLT: [f64; 5] = [2.5, 5.0, 25.0, 3.05, 3.05];

/// Minimum spacing (nm) between conductors `volts` apart (peak), inside the board
/// (`external = false`) or on an outer layer in `env`.
pub fn spacing(volts: f64, external: bool, env: VoltageEnvironment) -> Coord {
    let v = volts.abs();
    if v.is_nan() || v == 0.0 {
        return 0;
    }
    let col = match (external, env.coating, env.above_3050_m) {
        (false, ..) => 0,
        (true, Coating::None, false) => 1,
        (true, Coating::None, true) => 2,
        (true, Coating::Polymer, _) => 3,
        (true, Coating::Conformal, _) => 4,
    };
    let um = match ROWS.iter().find(|(top, _)| v <= *top) {
        Some((_, row)) => row[col] as f64,
        None => v * PER_VOLT[col],
    };
    (um * 1_000.0).round() as Coord
}

#[cfg(test)]
mod tests {
    use super::*;

    const BARE: VoltageEnvironment = VoltageEnvironment { coating: Coating::None, above_3050_m: false };

    #[test]
    fn rows_and_columns() {
        assert_eq!(spacing(0.0, true, BARE), 0);
        assert_eq!(spacing(3.3, false, BARE), 50_000);
        assert_eq!(spacing(3.3, true, BARE), 100_000);
        // 48 V: 0.1 mm inside, 0.6 mm on a bare outer layer, 0.13 mm coated.
        assert_eq!(spacing(48.0, false, BARE), 100_000);
        assert_eq!(spacing(48.0, true, BARE), 600_000);
        assert_eq!(spacing(48.0, true, VoltageEnvironment { coating: Coating::Polymer, ..BARE }), 130_000);
        // Altitude only matters for bare outer conductors.
        let high = VoltageEnvironment { above_3050_m: true, ..BARE };
        assert_eq!(spacing(100.0, true, high), 1_500_000);
        assert_eq!(spacing(100.0, false, high), 100_000);
        // Mains peak (325 V): 0.25 mm inside, 2.5 mm outside.
        assert_eq!(spacing(325.0, false, BARE), 250_000);
        assert_eq!(spacing(325.0, true, BARE), 2_500_000);
        // Above 500 V: per volt.
        assert_eq!(spacing(1_000.0, true, BARE), 5_000_000);
        assert_eq!(spacing(-1_000.0, false, BARE), 2_500_000);
    }
}
