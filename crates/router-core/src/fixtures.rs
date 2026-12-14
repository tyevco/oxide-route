//! Deterministic synthetic test boards.
//!
//! * [`bga_ddr_fixture`] — a 6-layer board with a 16×16, 0.8 mm-pitch SoC BGA (depopulated
//!   4×4 centre, three missing corner balls, power/ground core rings, scattered GND stitching
//!   balls and NC balls), a DDR4 ×16 FBGA-96 DRAM wired to the SoC's east quadrant
//!   (byte lanes, DQS/CLK differential pairs, address/command), three 1.27 mm through-hole
//!   headers carrying the remaining I/O (incl. a `USB_D+`/`USB_D-` pair), two decoupling caps
//!   on the back side under the BGA, and four mounting-hole keepouts. Stackup and net classes
//!   mirror `tests/fixtures/constraints.toml`.
//! * [`primitives_showcase`] — a small 4-layer board exercising every shape kind, front and
//!   back placement, arbitrary rotation, blind/through vias, a keepout and one deliberate
//!   clearance violation.
//!
//! The generators are pure functions of their spec, so boards (and SVG renders of them) are
//! bit-for-bit reproducible.

use std::cmp::Reverse;

use crate::board::*;
use crate::geom::{Point, Polygon, Rect, Shape};
use crate::ids::{ComponentId, NetClassId, PadId, PadstackId};
use crate::layer::{Layer, LayerId, LayerSet, Stackup};
use crate::rules::{LayerRule, ManufacturingLimits, NeckDown, NetClass, Rules};
use crate::units::{Coord, MM, UM, mm};

/// JEDEC ball-row letters (I, O, Q, S, X, Z are skipped).
pub const JEDEC_ROW_LETTERS: &[u8] = b"ABCDEFGHJKLMNPRTUVWY";

/// JEDEC row name for a 0-based row index: `A`…`Y`, then `AA`…`AY`, `BA`, …
pub fn jedec_row_name(idx: usize) -> String {
    let n = JEDEC_ROW_LETTERS.len();
    if idx < n {
        (JEDEC_ROW_LETTERS[idx] as char).to_string()
    } else {
        format!("{}{}", jedec_row_name(idx / n - 1), JEDEC_ROW_LETTERS[idx % n] as char)
    }
}

/// Parameters of the synthetic SoC BGA.
#[derive(Clone, Debug, PartialEq)]
pub struct BgaFixtureSpec {
    /// Ball rows.
    pub rows: usize,
    /// Ball columns.
    pub cols: usize,
    /// Ball pitch (nm).
    pub pitch: Coord,
    /// Ball land diameter (nm).
    pub ball_diameter: Coord,
    /// Side length (in balls) of the depopulated square centre; 0 for a full array.
    pub center_depop: usize,
    /// Remove the three non-A1 corner balls.
    pub depopulate_corners: bool,
}

impl Default for BgaFixtureSpec {
    fn default() -> Self {
        BgaFixtureSpec {
            rows: 16,
            cols: 16,
            pitch: 800 * UM,
            ball_diameter: 400 * UM,
            center_depop: 4,
            depopulate_corners: true,
        }
    }
}

/// Escape quadrant of a ball (triangular partition by the array diagonals).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum Quadrant {
    /// Top (towards +y).
    North,
    /// Right (towards +x).
    East,
    /// Bottom.
    South,
    /// Left.
    West,
}

/// Electrical role assigned to a fixture ball.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum BallRole {
    /// Ground ball.
    Ground,
    /// Supply ball (net name).
    Power(&'static str),
    /// Present but not connected.
    NoConnect,
    /// Signal ball.
    Signal,
}

/// Ground-truth description of one SoC ball (what a BGA analyzer should rediscover).
#[derive(Clone, Debug, PartialEq)]
pub struct FixtureBall {
    /// Pad id on the board.
    pub pad: PadId,
    /// 0-based row (0 = row `A`, top).
    pub row: usize,
    /// 0-based column (0 = column `1`, left).
    pub col: usize,
    /// Ball name (`A1`).
    pub name: String,
    /// Concentric ring (0 = perimeter).
    pub ring: usize,
    /// Escape quadrant.
    pub quadrant: Quadrant,
    /// Electrical role.
    pub role: BallRole,
}

/// A generated BGA/DDR board plus ground truth.
#[derive(Clone, Debug)]
pub struct BgaFixture {
    /// The board.
    pub board: Board,
    /// SoC BGA component (`U1`).
    pub soc: ComponentId,
    /// DDR4 DRAM component (`U2`).
    pub dram: ComponentId,
    /// Every populated SoC ball, row-major.
    pub balls: Vec<FixtureBall>,
    /// The spec the board was generated from.
    pub spec: BgaFixtureSpec,
}

/// Ring index of a grid position.
pub fn grid_ring(row: usize, col: usize, rows: usize, cols: usize) -> usize {
    row.min(col).min(rows - 1 - row).min(cols - 1 - col)
}

/// Triangular quadrant of a grid position, with pinwheel tie-breaking on the diagonals so
/// the partition is rotationally symmetric.
pub fn grid_quadrant(row: usize, col: usize, rows: usize, cols: usize) -> Quadrant {
    let dx = 2 * col as i64 - (cols as i64 - 1);
    let dy = (rows as i64 - 1) - 2 * row as i64;
    match dy.abs().cmp(&dx.abs()) {
        std::cmp::Ordering::Greater => {
            if dy > 0 {
                Quadrant::North
            } else {
                Quadrant::South
            }
        }
        std::cmp::Ordering::Less => {
            if dx > 0 {
                Quadrant::East
            } else {
                Quadrant::West
            }
        }
        std::cmp::Ordering::Equal => match (dx >= 0, dy >= 0) {
            (true, true) => Quadrant::North,
            (false, true) => Quadrant::West,
            (false, false) => Quadrant::South,
            (true, false) => Quadrant::East,
        },
    }
}

/// The 6-layer stackup of `tests/fixtures/constraints.toml`.
pub fn ddr_stackup() -> Stackup {
    let gnd = LayerId(1);
    let vdd = LayerId(4);
    Stackup::new(vec![
        // F.Cu–In1.Cu is the sidecar's 0.1 mm prepreg (a laser microvia layer); the other
        // dielectrics share the rest of the 1.6 mm.
        Layer::signal("F.Cu").with_dk(3.15).with_reference(gnd).with_thickness_below(100 * UM),
        Layer::plane("In1.Cu", Some("GND")),
        Layer::signal("In2.Cu").with_dk(4.20).with_reference(gnd),
        Layer::signal("In3.Cu").with_dk(4.20).with_reference(vdd),
        Layer::plane("In4.Cu", Some("VDD_DDR")),
        Layer::signal("B.Cu").with_dk(3.15).with_reference(vdd),
    ])
}

/// Net-class ids created by [`ddr_rules`].
#[derive(Clone, Copy, Debug)]
pub struct DdrClasses {
    /// `DEFAULT`.
    pub default: NetClassId,
    /// `DDR_SE_50OHM`.
    pub se: NetClassId,
    /// `DDR_DIFF_85OHM`.
    pub diff: NetClassId,
}

/// The layer-aware net classes and fab limits of `tests/fixtures/constraints.toml`.
pub fn ddr_rules() -> (Rules, DdrClasses) {
    let (f, in2, in3, b) = (LayerId(0), LayerId(2), LayerId(3), LayerId(5));
    let mut default = NetClass::new("DEFAULT", LayerRule::new(120 * UM, 120 * UM))
        .with_layer_rule(f, LayerRule::new(120 * UM, 120 * UM))
        .with_layer_rule(in2, LayerRule::new(100 * UM, 100 * UM))
        .with_layer_rule(in3, LayerRule::new(100 * UM, 100 * UM))
        .with_layer_rule(b, LayerRule::new(120 * UM, 120 * UM));
    default.max_vias = Some(4);
    let mut rules = Rules::new(default);
    let mut se = NetClass::new("DDR_SE_50OHM", LayerRule::new(135 * UM, 150 * UM))
        .with_layer_rule(f, LayerRule::new(135 * UM, 150 * UM))
        .with_layer_rule(in2, LayerRule::new(95 * UM, 140 * UM))
        .with_layer_rule(in3, LayerRule::new(95 * UM, 140 * UM))
        .with_layer_rule(b, LayerRule::new(135 * UM, 150 * UM));
    // Router vias per connection (escape vias are the fanout's). The dense full board needs
    // four on a few single-ended nets and up to six on a pair leg whose crossed ends hop a
    // layer; tighter limits hold (`max_vias` is hard) at the cost of delay matching.
    se.max_vias = Some(4);
    se.require_stitching_via_radius = Some(1_500 * UM);
    let mut diff = NetClass::new("DDR_DIFF_85OHM", LayerRule::diff(110 * UM, 115 * UM, 200 * UM))
        .with_layer_rule(f, LayerRule::diff(110 * UM, 115 * UM, 200 * UM))
        .with_layer_rule(in2, LayerRule::diff(85 * UM, 100 * UM, 180 * UM))
        .with_layer_rule(in3, LayerRule::diff(85 * UM, 100 * UM, 180 * UM))
        .with_layer_rule(b, LayerRule::diff(110 * UM, 115 * UM, 200 * UM));
    diff.max_vias = Some(6);
    diff.max_uncoupled_length = Some(1_200 * UM);
    diff.intra_pair_skew_tolerance_ps = Some(0.5);
    let classes = DdrClasses { default: rules.default_class(), se: rules.add_class(se), diff: rules.add_class(diff) };
    rules.limits = ManufacturingLimits {
        min_trace_width: 75 * UM,
        min_clearance: 75 * UM,
        min_via_drill: 150 * UM,
        min_via_pad: 300 * UM,
        enforce_obtuse_pad_exit: true,
        ..ManufacturingLimits::default()
    };
    rules.neckdown = Some(NeckDown { trace_width: 65 * UM, clearance: 65 * UM });
    rules.edge_clearance = 300 * UM;
    (rules, classes)
}

const DDR_DATA_LOW: [&str; 9] =
    ["DDR_DQ0", "DDR_DQ1", "DDR_DQ2", "DDR_DQ3", "DDR_DQ4", "DDR_DQ5", "DDR_DQ6", "DDR_DQ7", "DDR_DM0"];
const DDR_DATA_HIGH: [&str; 9] =
    ["DDR_DQ8", "DDR_DQ9", "DDR_DQ10", "DDR_DQ11", "DDR_DQ12", "DDR_DQ13", "DDR_DQ14", "DDR_DQ15", "DDR_DM1"];
const DDR_ADDR_CMD: [&str; 22] = [
    "DDR_A0",
    "DDR_A1",
    "DDR_A2",
    "DDR_A3",
    "DDR_A4",
    "DDR_A5",
    "DDR_A6",
    "DDR_A7",
    "DDR_A8",
    "DDR_A9",
    "DDR_A10",
    "DDR_A11",
    "DDR_A12",
    "DDR_BA0",
    "DDR_BA1",
    "DDR_CAS_N",
    "DDR_RAS_N",
    "DDR_WE_N",
    "DDR_CS0_N",
    "DDR_CKE0",
    "DDR_ODT0",
    "DDR_RESET_N",
];
/// `(pair name, P net, N net, DRAM row, DRAM first column)`.
const DDR_PAIRS: [(&str, &str, &str, usize, usize); 3] = [
    ("DDR_DQS0", "DDR_DQS0_P", "DDR_DQS0_N", 2, 1),
    ("DDR_DQS1", "DDR_DQS1_P", "DDR_DQS1_N", 2, 6),
    ("DDR_CLK0", "DDR_CLK0_P", "DDR_CLK0_N", 10, 1),
];

/// DDR4 ×16 FBGA-96 style pin-out: 16 rows × 9 columns at 0.8 mm, columns 4–6 depopulated.
/// Returns `(row, col, net)` for every ball (`None` = NC).
fn dram_pinout() -> Vec<(usize, usize, Option<&'static str>)> {
    let mut out = Vec::new();
    let mut low = DDR_DATA_LOW.iter();
    let mut high = DDR_DATA_HIGH.iter();
    let mut cmd = DDR_ADDR_CMD.iter();
    for r in 0..16 {
        for c in [0usize, 1, 2, 6, 7, 8] {
            let net: Option<&'static str> = if c == 0 || c == 8 {
                Some(if r % 2 == 0 { "VDD_DDR" } else { "GND" })
            } else if (c == 1 || c == 7) && r % 4 == 3 {
                Some("GND")
            } else if (c == 2 || c == 6) && r % 4 == 1 {
                Some("VDD_DDR")
            } else if let Some(&(_, p, n, _, pc)) = DDR_PAIRS.iter().find(|p| p.3 == r && (p.4 == c || p.4 + 1 == c)) {
                Some(if c == pc { p } else { n })
            } else if r < 8 && c <= 2 {
                low.next().copied()
            } else if r < 8 {
                high.next().copied()
            } else {
                cmd.next().copied()
            };
            out.push((r, c, net));
        }
    }
    debug_assert!(low.next().is_none() && high.next().is_none() && cmd.next().is_none());
    out
}

struct Lib {
    ball: PadstackId,
    dram: PadstackId,
    via: PadstackId,
    pth_round: PadstackId,
    pth_square: PadstackId,
    cap: PadstackId,
}

fn add_library(b: &mut Board, spec: &BgaFixtureSpec) -> Lib {
    let all = b.stackup().all();
    let f = b.stackup().top();
    Lib {
        ball: b.add_padstack(Padstack::smd(
            format!("Pad_BGA_{}um", spec.ball_diameter / UM),
            f,
            Shape::circle(Point::ORIGIN, spec.ball_diameter / 2),
        )),
        dram: b.add_padstack(Padstack::smd(
            "Pad_DRAM_Oct360um",
            f,
            Shape::polygon(Polygon::chamfered_rect(&Rect::from_center(Point::ORIGIN, 180 * UM, 180 * UM), 60 * UM)),
        )),
        via: b.add_padstack(Padstack::through(
            "Via[0-5]_300:150_um",
            all,
            Shape::circle(Point::ORIGIN, 150 * UM),
            150 * UM,
        )),
        pth_round: b.add_padstack(Padstack::through(
            "PTH_Round_900:600_um",
            all,
            Shape::circle(Point::ORIGIN, 450 * UM),
            600 * UM,
        )),
        pth_square: b.add_padstack(Padstack::through(
            "PTH_Square_900:600_um",
            all,
            Shape::rect(Rect::from_center(Point::ORIGIN, 450 * UM, 450 * UM)),
            600 * UM,
        )),
        cap: b.add_padstack(Padstack::smd(
            "SMD_Rect_560x620_um",
            f,
            Shape::rect(Rect::from_center(Point::ORIGIN, 280 * UM, 310 * UM)),
        )),
    }
}

fn pin(name: impl Into<String>, padstack: PadstackId, x: Coord, y: Coord) -> FootprintPin {
    FootprintPin { name: name.into(), padstack, offset: Point::new(x, y), rotation_mdeg: 0 }
}

fn header_footprint(lib: &Lib, columns: usize) -> Footprint {
    const PITCH: Coord = 1_270 * UM;
    let pins = (0..2 * columns)
        .map(|k| {
            let col = (k / 2) as Coord;
            // Odd pins (row A) at -y so they face the BGA for an unrotated north header.
            let y = if k % 2 == 0 { -PITCH / 2 } else { PITCH / 2 };
            let x = (2 * col - (columns as Coord - 1)) * PITCH / 2;
            pin((k + 1).to_string(), if k == 0 { lib.pth_square } else { lib.pth_round }, x, y)
        })
        .collect();
    let half_x = (columns as Coord - 1) * PITCH / 2 + 950 * UM;
    let half_y = PITCH / 2 + 950 * UM;
    Footprint {
        name: format!("PinHeader_2x{columns:02}_P1.27mm"),
        pins,
        courtyard: Some(Polygon::from_rect(&Rect::from_center(Point::ORIGIN, half_x, half_y))),
    }
}

/// Builds the synthetic BGA + DDR4 board with ground truth.
///
/// # Panics
/// If the spec describes an array smaller than 6×6 or a centre hole leaving fewer than
/// three populated rings.
pub fn bga_ddr_fixture(spec: &BgaFixtureSpec) -> BgaFixture {
    let (rows, cols) = (spec.rows, spec.cols);
    assert!(rows >= 6 && cols >= 6, "BGA fixture needs at least 6x6 balls");
    assert!(spec.center_depop + 6 <= rows.min(cols), "centre hole too large");

    // ---------------------------------------------------------------- ball roles
    let d0 = (rows - spec.center_depop) / 2;
    let e0 = (cols - spec.center_depop) / 2;
    let populated = |r: usize, c: usize| {
        let in_hole = spec.center_depop > 0
            && (d0..d0 + spec.center_depop).contains(&r)
            && (e0..e0 + spec.center_depop).contains(&c);
        let corner = spec.depopulate_corners
            && ((r == 0 && c == cols - 1) || (r == rows - 1 && c == 0) || (r == rows - 1 && c == cols - 1));
        !in_hole && !corner
    };
    let grid: Vec<(usize, usize)> =
        (0..rows).flat_map(|r| (0..cols).map(move |c| (r, c))).filter(|&(r, c)| populated(r, c)).collect();
    let ring_max = grid.iter().map(|&(r, c)| grid_ring(r, c, rows, cols)).max().unwrap_or(0);
    let nc_spots = [(1, 0), (0, cols - 2), (rows - 2, cols - 1), (rows - 1, 1)];
    let role_of = |r: usize, c: usize| -> BallRole {
        let ring = grid_ring(r, c, rows, cols);
        if ring == ring_max {
            if (r + c) % 2 == 0 { BallRole::Power("VDD_CORE") } else { BallRole::Ground }
        } else if ring + 1 == ring_max && ring_max >= 3 {
            if (r + c) % 2 == 0 {
                BallRole::Ground
            } else if c >= cols / 2 {
                BallRole::Power("VDD_DDR")
            } else {
                BallRole::Power("VCC_IO")
            }
        } else if nc_spots.contains(&(r, c)) {
            BallRole::NoConnect
        } else if ring >= 1 && (r + 2 * c) % 7 == 0 {
            BallRole::Ground
        } else {
            BallRole::Signal
        }
    };
    let roles: Vec<BallRole> = grid.iter().map(|&(r, c)| role_of(r, c)).collect();
    let quads: Vec<Quadrant> = grid.iter().map(|&(r, c)| grid_quadrant(r, c, rows, cols)).collect();

    // ---------------------------------------------------------------- DDR assignment
    let dram = dram_pinout();
    let mut dram_sig: Vec<(usize, usize, &'static str)> = dram
        .iter()
        .filter_map(|&(r, c, n)| n.filter(|n| !matches!(*n, "GND" | "VDD_DDR")).map(|n| (r, c, n)))
        .collect();
    // DRAM order: top to bottom, left to right.
    dram_sig.sort_by_key(|&(r, c, _)| (r, c));
    let ddr_count = dram_sig.len();

    let signals: Vec<usize> = (0..grid.len()).filter(|&i| roles[i] == BallRole::Signal).collect();
    let mut ddr_balls = signals.clone();
    ddr_balls.sort_by_key(|&i| {
        let (r, c) = grid[i];
        (quads[i] != Quadrant::East, Reverse(c), (2 * r as i64 - (rows as i64 - 1)).abs(), r)
    });
    ddr_balls.truncate(ddr_count);
    assert_eq!(ddr_balls.len(), ddr_count, "not enough signal balls for the DDR interface");
    // SoC order: top to bottom, outer column first.
    ddr_balls.sort_by_key(|&i| (grid[i].0, Reverse(grid[i].1)));
    let mut net_of: Vec<Option<String>> = vec![None; grid.len()];
    for (k, &i) in ddr_balls.iter().enumerate() {
        net_of[i] = Some(dram_sig[k].2.to_owned());
    }
    // Make every DDR differential pair land on adjacent SoC balls.
    let index_of = |r: usize, c: usize| grid.iter().position(|&g| g == (r, c));
    let mut locked: Vec<usize> = Vec::new();
    for &(_, p, n, _, _) in &DDR_PAIRS {
        let pi = (0..grid.len()).find(|&i| net_of[i].as_deref() == Some(p)).expect("P ball");
        let ni = (0..grid.len()).find(|&i| net_of[i].as_deref() == Some(n)).expect("N ball");
        let (r, c) = grid[pi];
        let neighbours =
            [(r as i64, c as i64 + 1), (r as i64, c as i64 - 1), (r as i64 + 1, c as i64), (r as i64 - 1, c as i64)];
        let target = neighbours
            .iter()
            .filter(|&&(rr, cc)| rr >= 0 && cc >= 0)
            .filter_map(|&(rr, cc)| index_of(rr as usize, cc as usize))
            .find(|&j| j == ni || (ddr_balls.contains(&j) && !locked.contains(&j)));
        if let Some(j) = target {
            net_of.swap(j, ni);
            locked.extend([pi, j]);
        }
    }

    // ---------------------------------------------------------------- headers
    let mut sides: [(Quadrant, Vec<usize>); 3] =
        [(Quadrant::North, Vec::new()), (Quadrant::West, Vec::new()), (Quadrant::South, Vec::new())];
    for &i in &signals {
        if net_of[i].is_some() {
            continue;
        }
        let q = match quads[i] {
            Quadrant::East => {
                if 2 * grid[i].0 < rows {
                    Quadrant::North
                } else {
                    Quadrant::South
                }
            }
            q => q,
        };
        sides.iter_mut().find(|(sq, _)| *sq == q).expect("side").1.push(i);
    }
    for (q, list) in sides.iter_mut() {
        let ring = |i: usize| grid_ring(grid[i].0, grid[i].1, rows, cols);
        match q {
            // Header pin order follows the board axis the header runs along.
            Quadrant::North => list.sort_by_key(|&i| (grid[i].1, ring(i))),
            Quadrant::West => list.sort_by_key(|&i| (Reverse(grid[i].0), ring(i))),
            _ => list.sort_by_key(|&i| (Reverse(grid[i].1), ring(i))),
        }
        let tag = match q {
            Quadrant::North => 'N',
            Quadrant::West => 'W',
            _ => 'S',
        };
        for (k, &i) in list.iter().enumerate() {
            net_of[i] = Some(format!("IO_{tag}{k:02}"));
        }
    }
    // USB pair on two adjacent ring-0 north balls closest to the centre column.
    {
        let north = &mut sides[0].1;
        let mid = (cols as i64 - 1) / 2;
        let cand = north
            .iter()
            .copied()
            .filter(|&i| grid[i].0 == 0)
            .filter(|&i| north.iter().any(|&j| grid[j] == (0, grid[i].1 + 1)))
            .min_by_key(|&i| (grid[i].1 as i64 - mid).abs());
        if let Some(pi) = cand {
            let ni = north.iter().copied().find(|&j| grid[j] == (0, grid[pi].1 + 1)).expect("neighbour");
            net_of[pi] = Some("USB_D+".into());
            net_of[ni] = Some("USB_D-".into());
            // Header pins: N directly after P, P on an odd pin (same header column).
            north.retain(|&j| j != ni);
            let mut at = north.iter().position(|&j| j == pi).expect("P in list");
            if at % 2 == 1 {
                north.swap(at, at - 1);
                at -= 1;
            }
            north.insert(at + 1, ni);
        }
    }
    let header_cols = sides.iter().map(|(_, l)| l.len().div_ceil(2)).max().unwrap_or(1).max(2);

    // ---------------------------------------------------------------- geometry & placement
    let pitch = spec.pitch;
    let half_span = (rows.max(cols) as Coord - 1) * pitch / 2;
    let bga_half = half_span + spec.ball_diameter / 2 + 800 * UM;
    let header_half_len = (header_cols as Coord - 1) * 1_270 * UM / 2 + 950 * UM;
    let round_up = |v: Coord| (v + MM - 1) / MM * MM;
    // Headers must clear the BGA and each other's ends at the corners.
    let header_off = round_up((bga_half + 10 * MM).max(header_half_len + 2 * MM));
    let dram_off = round_up(bga_half + 13 * MM);
    // Component courtyard extents relative to U1 (to size the board).
    let rects = [
        Rect::from_center(Point::ORIGIN, bga_half, bga_half),
        Rect::from_center(Point::new(dram_off, 0), 4 * MM, 7 * MM),
        Rect::from_center(Point::new(0, header_off), header_half_len, 1_585 * UM),
        Rect::from_center(Point::new(0, -header_off), header_half_len, 1_585 * UM),
        Rect::from_center(Point::new(-header_off, 0), 1_585 * UM, header_half_len),
    ];
    let extent = rects.iter().skip(1).fold(rects[0], |a, r| a.union(r));
    let margin = 7 * MM;
    let w = round_up(extent.width() + 2 * margin);
    let h = round_up(extent.height() + 2 * margin);
    let origin = Point::new(
        round_up(margin - extent.min.x + (w - extent.width() - 2 * margin) / 2),
        round_up(margin - extent.min.y + (h - extent.height() - 2 * margin) / 2),
    );
    let outline = Polygon::chamfered_rect(&Rect::new(Point::ORIGIN, Point::new(w, h)), 2 * MM);

    let (rules, classes) = ddr_rules();
    let mut b = Board::new(format!("synthetic_bga{}_ddr4", rows * cols), ddr_stackup(), rules, outline);
    let lib = add_library(&mut b, spec);
    b.rules.class_mut(classes.default).via_padstack = Some(lib.via);
    b.rules.class_mut(classes.se).via_padstack = Some(lib.via);
    b.rules.class_mut(classes.diff).via_padstack = Some(lib.via);

    // Footprints.
    let bga_fp = b.add_footprint(Footprint {
        name: format!("BGA{}_{}x{}_P{:.2}mm", rows * cols, rows, cols, pitch as f64 / MM as f64),
        pins: grid
            .iter()
            .map(|&(r, c)| {
                let x = (2 * c as Coord - (cols as Coord - 1)) * pitch / 2;
                let y = ((rows as Coord - 1) - 2 * r as Coord) * pitch / 2;
                pin(format!("{}{}", jedec_row_name(r), c + 1), lib.ball, x, y)
            })
            .collect(),
        courtyard: Some(Polygon::from_rect(&Rect::from_center(Point::ORIGIN, bga_half, bga_half))),
    });
    let dram_fp = b.add_footprint(Footprint {
        name: "DDR4_x16_FBGA96_P0.8mm".into(),
        pins: dram
            .iter()
            .map(|&(r, c, _)| {
                let x = (2 * c as Coord - 8) * 400 * UM;
                let y = (15 - 2 * r as Coord) * 400 * UM;
                pin(format!("{}{}", jedec_row_name(r), c + 1), lib.dram, x, y)
            })
            .collect(),
        courtyard: Some(Polygon::from_rect(&Rect::from_center(Point::ORIGIN, 4 * MM, 7 * MM))),
    });
    let hdr_fp = b.add_footprint(header_footprint(&lib, header_cols));
    let cap_fp = b.add_footprint(Footprint {
        name: "C_0402".into(),
        pins: vec![pin("1", lib.cap, -480 * UM, 0), pin("2", lib.cap, 480 * UM, 0)],
        courtyard: Some(Polygon::from_rect(&Rect::from_center(Point::ORIGIN, mm(1.0), mm(0.56)))),
    });

    let at = |x: Coord, y: Coord| origin + Point::new(x, y);
    let soc = b.place_component("U1", bga_fp, Placement::front(at(0, 0), 0)).expect("U1");
    let dram_c = b.place_component("U2", dram_fp, Placement::front(at(dram_off, 0), 0)).expect("U2");
    let j1 = b.place_component("J1", hdr_fp, Placement::front(at(0, header_off), 0)).expect("J1");
    let j2 = b.place_component("J2", hdr_fp, Placement::front(at(-header_off, 0), 90_000)).expect("J2");
    let j3 = b.place_component("J3", hdr_fp, Placement::front(at(0, -header_off), 180_000)).expect("J3");
    let c1 = b.place_component("C1", cap_fp, Placement::back(at(0, mm(0.55)), 0)).expect("C1");
    let c2 = b.place_component("C2", cap_fp, Placement::back(at(0, -mm(0.55)), 0)).expect("C2");
    b.set_component_part_number(soc, "SOC_DDR_CTRL");
    b.set_component_part_number(dram_c, "DDR4_DRAM");
    b.set_component_neckdown(soc, true);
    b.set_component_neckdown(dram_c, true);

    // Mounting holes.
    for (x, y) in [(1, 1), (-1, 1), (-1, -1), (1, -1)] {
        let cx = if x > 0 { w - mm(3.5) } else { mm(3.5) };
        let cy = if y > 0 { h - mm(3.5) } else { mm(3.5) };
        b.add_keepout(Keepout {
            name: Some(format!("MH{}", b.keepouts().count() + 1)),
            shape: Shape::circle(Point::new(cx, cy), mm(3.0)),
            layers: b.stackup().all(),
            kind: KeepoutKind::All,
            holes: Vec::new(),
            net: None,
        })
        .expect("keepout");
    }

    // ---------------------------------------------------------------- nets
    let connect = |b: &mut Board, pad: PadId, name: &str, class: NetClassId| {
        let net = match b.net_by_name(name) {
            Some(n) => n,
            None => b.add_net(name, Some(class)).expect("new net"),
        };
        b.connect_pad(pad, net).expect("netlist is consistent");
    };
    for name in ["GND", "VDD_CORE", "VDD_DDR", "VCC_IO"] {
        b.add_net(name, Some(classes.default)).expect("power net");
    }
    let class_for = |name: &str| {
        if !name.starts_with("DDR_") {
            classes.default
        } else if name.starts_with("DDR_DQS") || name.starts_with("DDR_CLK") {
            classes.diff
        } else {
            classes.se
        }
    };
    // DRAM first so DDR nets are created in DRAM pin order.
    let dram_pads = b.component(dram_c).pads.clone();
    for (k, &(_, _, net)) in dram.iter().enumerate() {
        if let Some(n) = net {
            connect(&mut b, dram_pads[k], n, class_for(n));
        }
    }
    let soc_pads = b.component(soc).pads.clone();
    let mut balls = Vec::with_capacity(grid.len());
    for (i, &(r, c)) in grid.iter().enumerate() {
        let net: Option<String> = match roles[i] {
            BallRole::Ground => Some("GND".into()),
            BallRole::Power(n) => Some(n.into()),
            BallRole::NoConnect => None,
            BallRole::Signal => net_of[i].clone(),
        };
        if let Some(n) = &net {
            connect(&mut b, soc_pads[i], n, class_for(n));
        }
        balls.push(FixtureBall {
            pad: soc_pads[i],
            row: r,
            col: c,
            name: format!("{}{}", jedec_row_name(r), c + 1),
            ring: grid_ring(r, c, rows, cols),
            quadrant: quads[i],
            role: roles[i],
        });
    }
    for (comp, (_, list)) in [j1, j2, j3].into_iter().zip(sides.iter()) {
        let pads = b.component(comp).pads.clone();
        for (k, &i) in list.iter().enumerate() {
            let n = net_of[i].clone().expect("side ball has a net");
            connect(&mut b, pads[k], &n, classes.default);
        }
    }
    for comp in [c1, c2] {
        let pads = b.component(comp).pads.clone();
        connect(&mut b, pads[0], "VDD_CORE", classes.default);
        connect(&mut b, pads[1], "GND", classes.default);
    }

    // ---------------------------------------------------------------- high-speed metadata
    for &(name, p, n, _, _) in &DDR_PAIRS {
        let (p, n) = (b.net_by_name(p).expect("P net"), b.net_by_name(n).expect("N net"));
        b.add_diff_pair(name, p, n, Some(classes.diff)).expect("diff pair");
    }
    b.infer_diff_pairs();
    let ids = |b: &Board, names: &[&str]| names.iter().filter_map(|n| b.net_by_name(n)).collect::<Vec<_>>();
    let groups = [
        ("DDR_BYTE_LANE_0", "DDR_DQS0_P", &DDR_DATA_LOW[..], 5.0),
        ("DDR_BYTE_LANE_1", "DDR_DQS1_P", &DDR_DATA_HIGH[..], 5.0),
        ("DDR_ADDR_CMD", "DDR_CLK0_P", &DDR_ADDR_CMD[..], 15.0),
    ];
    for (name, reference, nets, tol) in groups {
        let mg = MatchGroup {
            name: name.into(),
            reference: b.net_by_name(reference),
            nets: ids(&b, nets),
            tolerance_ps: tol,
            meander_gap_multiplier: 3.0,
            by_length: false,
        };
        b.match_groups.push(mg);
    }

    BgaFixture { board: b, soc, dram: dram_c, balls, spec: spec.clone() }
}

/// Convenience wrapper returning only the board of [`bga_ddr_fixture`].
pub fn bga_ddr_board(spec: &BgaFixtureSpec) -> Board {
    bga_ddr_fixture(spec).board
}

/// A small 4-layer board exercising every primitive the renderer and DRC must handle,
/// including exactly one deliberate clearance violation (net `D` passing 0.15 mm from a
/// net `C` pad where 0.2 mm is required).
pub fn primitives_showcase() -> Board {
    let stackup = Stackup::kicad_signal(4);
    let mut rules = Rules::new(NetClass::new("DEFAULT", LayerRule::new(200 * UM, 200 * UM)));
    rules.edge_clearance = 250 * UM;
    let outline = Polygon::chamfered_rect(&Rect::new(Point::ORIGIN, Point::new(24 * MM, 16 * MM)), MM);
    let mut b = Board::new("primitives_showcase", stackup, rules, outline);
    let (f, in1, in2, bot) = (LayerId(0), LayerId(1), LayerId(2), LayerId(3));
    let all = LayerSet::all(4);
    let o = Point::ORIGIN;
    let ps = [
        b.add_padstack(Padstack::smd("Circle_1000um", f, Shape::circle(o, 500 * UM))),
        b.add_padstack(Padstack::smd("Rect_1200x800um", f, Shape::rect(Rect::from_center(o, 600 * UM, 400 * UM)))),
        b.add_padstack(Padstack::smd(
            "RoundRect_1400x900um_r250",
            f,
            Shape::rounded_rect(Rect::from_center(o, 700 * UM, 450 * UM), 250 * UM),
        )),
        b.add_padstack(Padstack::smd(
            "Oval_1600x700um",
            f,
            Shape::oval(Point::new(-450 * UM, 0), Point::new(450 * UM, 0), 700 * UM),
        )),
        b.add_padstack(Padstack::smd(
            "Octagon_1200um",
            f,
            Shape::polygon(Polygon::chamfered_rect(&Rect::from_center(o, 600 * UM, 600 * UM), 175 * UM)),
        )),
        b.add_padstack(Padstack::through("PTH_1200:700um", all, Shape::circle(o, 600 * UM), 700 * UM)),
    ];
    // Mechanically drilled, also where it is used as a one-dielectric blind via.
    let mut via_ps = Padstack::through("Via_600:300um", all, Shape::circle(o, 300 * UM), 300 * UM);
    via_ps.laser = Some(false);
    let via = b.add_padstack(via_ps);
    let sot_pad = b.add_padstack(Padstack::smd(
        "Poly_D_Shape",
        f,
        Shape::polygon(Polygon::new(vec![
            Point::new(-300 * UM, -350 * UM),
            Point::new(300 * UM, -350 * UM),
            Point::new(300 * UM, 150 * UM),
            Point::new(0, 350 * UM),
            Point::new(-300 * UM, 150 * UM),
        ])),
    ));
    let fp = b.add_footprint(Footprint {
        name: "SHOWCASE_6PAD".into(),
        pins: (0..6).map(|k| pin((k + 1).to_string(), ps[k], (2 * k as Coord - 5) * MM, 0)).collect(),
        courtyard: Some(Polygon::from_rect(&Rect::from_center(o, mm(6.3), mm(1.0)))),
    });
    let sot = b.add_footprint(Footprint {
        name: "SOT23_POLY".into(),
        pins: vec![
            pin("1", sot_pad, -950 * UM, -1_000 * UM),
            pin("2", sot_pad, 950 * UM, -1_000 * UM),
            pin("3", sot_pad, 0, 1_000 * UM),
        ],
        courtyard: Some(Polygon::from_rect(&Rect::from_center(o, mm(1.7), mm(1.7)))),
    });
    b.place_component("U1", fp, Placement::front(Point::new(12 * MM, 12 * MM), 0)).expect("U1");
    b.place_component("U2", fp, Placement::back(Point::new(12 * MM, 4 * MM), 0)).expect("U2");
    b.place_component("U3", sot, Placement::front(Point::new(mm(20.5), mm(12.5)), 30_000)).expect("U3");

    let mut nets = std::collections::HashMap::new();
    for (pinno, name) in [("1", "A"), ("2", "B"), ("3", "C"), ("4", "D"), ("6", "GND")] {
        let n = b.add_net(name, None).expect("net");
        nets.insert(name, n);
        for r in ["U1", "U2"] {
            let pad = b.pad_by_pin(r, pinno).expect("pad");
            b.connect_pad(pad, n).expect("connect");
        }
    }
    let w = 200 * UM;
    let p = |x: f64, y: f64| Point::new(mm(x), mm(y));
    let track = |b: &mut Board, net: &str, layer: LayerId, pts: &[Point]| {
        for s in pts.windows(2) {
            b.add_track(nets[net], layer, s[0], s[1], w, FixedState::Unfixed).expect("track");
        }
    };
    // Net A: F.Cu down from U1-1, through-via, B.Cu across to U2-1 (mirrored to x = 17).
    track(&mut b, "A", f, &[p(7.0, 12.0), p(7.0, 9.0), p(8.0, 8.0)]);
    track(&mut b, "A", bot, &[p(8.0, 8.0), p(16.0, 8.0), p(17.0, 7.0), p(17.0, 4.0)]);
    // Net B: F.Cu stub, In1 route, B.Cu stub.
    track(&mut b, "B", f, &[p(9.0, 12.0), p(9.0, 10.5)]);
    track(&mut b, "B", in1, &[p(9.0, 10.5), p(10.0, 9.5), p(14.0, 9.5), p(15.0, 8.5), p(15.0, 5.5)]);
    track(&mut b, "B", bot, &[p(15.0, 5.5), p(15.0, 4.0)]);
    // Net C: F.Cu stub, In2 route, blind via In2→B.Cu, B.Cu stub.
    track(&mut b, "C", f, &[p(11.0, 12.0), p(11.0, 13.5)]);
    track(&mut b, "C", in2, &[p(11.0, 13.5), p(11.0, 7.0), p(12.5, 5.5)]);
    track(&mut b, "C", bot, &[p(12.5, 5.5), p(13.0, 5.0), p(13.0, 4.0)]);
    // Net D: deliberate clearance violation under the U1-3 rounded-rect pad (net C).
    track(&mut b, "D", f, &[p(13.0, 12.0), p(13.0, 11.3), p(10.5, 11.3)]);
    for (net, at, span) in [
        ("A", p(8.0, 8.0), None),
        ("B", p(9.0, 10.5), None),
        ("B", p(15.0, 5.5), None),
        ("C", p(11.0, 13.5), Some((f, in2))),
        ("C", p(12.5, 5.5), Some((in2, bot))),
    ] {
        b.add_via(nets[net], at, via, span, FixedState::Unfixed).expect("via");
    }
    b.add_keepout(Keepout {
        name: Some("KO_DEMO".into()),
        shape: Shape::polygon(Polygon::new(vec![
            p(19.0, 6.0),
            p(22.5, 6.0),
            p(22.5, 9.0),
            p(20.75, 10.0),
            p(19.0, 9.0),
        ])),
        layers: all,
        kind: KeepoutKind::All,
        holes: Vec::new(),
        net: None,
    })
    .expect("keepout");
    b
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::connectivity::ratsnest;
    use crate::drc::{self, ViolationKind};

    #[test]
    fn jedec_names() {
        let names: Vec<String> = (0..16).map(jedec_row_name).collect();
        assert_eq!(names.concat(), "ABCDEFGHJKLMNPRT");
        assert_eq!(jedec_row_name(19), "Y");
        assert_eq!(jedec_row_name(20), "AA");
        assert_eq!(jedec_row_name(39), "AY");
        assert_eq!(jedec_row_name(40), "BA");
    }

    #[test]
    fn quadrants_are_balanced_and_symmetric() {
        let mut count = std::collections::HashMap::new();
        for r in 0..16 {
            for c in 0..16 {
                *count.entry(grid_quadrant(r, c, 16, 16)).or_insert(0) += 1;
            }
        }
        assert!(count.values().all(|&n| n == 64), "{count:?}");
        // 90° rotation maps North → West.
        assert_eq!(grid_quadrant(0, 7, 16, 16), Quadrant::North);
        assert_eq!(grid_quadrant(8, 0, 16, 16), Quadrant::West);
        assert_eq!(grid_quadrant(0, 0, 16, 16), Quadrant::West);
        assert_eq!(grid_quadrant(0, 15, 16, 16), Quadrant::North);
    }

    #[test]
    fn bga_fixture_ground_truth() {
        let fx = bga_ddr_fixture(&BgaFixtureSpec::default());
        let b = &fx.board;
        // 256 grid sites - 16 centre - 3 corners.
        assert_eq!(fx.balls.len(), 237);
        assert_eq!(b.component(fx.soc).pads.len(), 237);
        assert!(b.pad_by_pin("U1", "A1").is_some());
        for gone in ["A16", "T1", "T16", "G7", "H8", "J9", "K10"] {
            assert!(b.pad_by_pin("U1", gone).is_none(), "{gone} should be depopulated");
        }
        assert_eq!(fx.balls.iter().map(|x| x.ring).max(), Some(5));
        let count = |f: &dyn Fn(&FixtureBall) -> bool| fx.balls.iter().filter(|x| f(x)).count();
        assert_eq!(count(&|x| x.role == BallRole::NoConnect), 4);
        assert_eq!(count(&|x| x.ring >= 4 && x.role == BallRole::Signal), 0, "core rings are power");
        // DRAM: 96 balls, 46 DDR signals mapped 1:1 onto SoC balls.
        assert_eq!(b.component(fx.dram).pads.len(), 96);
        let ddr_nets: Vec<_> = b.nets().filter(|(_, n)| n.name.starts_with("DDR_")).collect();
        assert_eq!(ddr_nets.len(), 46);
        for (_, n) in &ddr_nets {
            let refs: Vec<String> = n.pads.iter().map(|&p| b.pad_label(p)).collect();
            assert_eq!(n.pads.len(), 2, "{} -> {refs:?}", n.name);
            assert!(refs[0].starts_with("U2-") && refs[1].starts_with("U1-"), "{refs:?}");
        }
        // Differential pairs sit on adjacent balls on both packages.
        assert_eq!(b.diff_pairs().count(), 4);
        for (_, dp) in b.diff_pairs() {
            for comp in ["U1", "U2"] {
                let pick =
                    |net| b.net(net).pads.iter().map(|&p| b.pad(p)).find(|p| b.component(p.component).refdes == comp);
                let (Some(pp), Some(pn)) = (pick(dp.p), pick(dp.n)) else {
                    assert_eq!(dp.name, "USB_D", "only the USB pair leaves via a header");
                    continue;
                };
                let d = pp.position.dist(pn.position);
                assert!((d - 800_000.0).abs() < 1.0, "{} on {comp}: {d}", dp.name);
            }
        }
        // USB pair lands on two pins of the same header column.
        let usb_p = b.net_by_name("USB_D+").unwrap();
        let usb_n = b.net_by_name("USB_D-").unwrap();
        let hdr_pin = |n| {
            b.net(n)
                .pads
                .iter()
                .map(|&p| b.pad(p))
                .find(|p| b.component(p.component).refdes == "J1")
                .map(|p| p.pin.parse::<usize>().unwrap())
                .unwrap()
        };
        let (pp, pn) = (hdr_pin(usb_p), hdr_pin(usb_n));
        assert_eq!((pp % 2, pn), (1, pp + 1));
        // Every non-NC SoC ball is connected; every routable net has >= 2 pads.
        assert_eq!(count(&|x| b.pad(x.pad).net.is_none()), 4);
        let rn = ratsnest(b);
        assert_eq!(rn.routable_nets, b.nets().filter(|(_, n)| n.pads.len() >= 2).count());
        assert!(b.nets().all(|(_, n)| n.pads.len() >= 2), "no single-pad nets");
        assert_eq!(b.match_groups.len(), 3);
        assert_eq!(b.match_groups[2].nets.len(), 22);
        let se = b.rules.class_by_name("DDR_SE_50OHM").unwrap();
        let diff = b.rules.class_by_name("DDR_DIFF_85OHM").unwrap();
        assert_eq!(b.net(b.net_by_name("DDR_DQ3").unwrap()).class, se);
        assert_eq!(b.net(b.net_by_name("DDR_CS0_N").unwrap()).class, se);
        assert_eq!(b.net(b.net_by_name("DDR_DQS1_N").unwrap()).class, diff);
        assert_eq!(b.net(b.net_by_name("DDR_CLK0_P").unwrap()).class, diff);
        // Bottom-side caps were flipped to B.Cu.
        let c1 = b.pad(b.pad_by_pin("C1", "1").unwrap());
        assert_eq!(c1.layers, LayerSet::single(LayerId(5)));
    }

    #[test]
    fn bga_fixture_is_drc_clean_and_deterministic() {
        let a = bga_ddr_board(&BgaFixtureSpec::default());
        let report = drc::check(&a);
        assert!(report.is_clean(), "{:#?}", &report.violations[..report.violations.len().min(5)]);
        let b = bga_ddr_board(&BgaFixtureSpec::default());
        let la: Vec<_> = a.pads().map(|(_, p)| (p.position, p.net.map(|n| a.net(n).name.clone()))).collect();
        let lb: Vec<_> = b.pads().map(|(_, p)| (p.position, p.net.map(|n| b.net(n).name.clone()))).collect();
        assert_eq!(la, lb);
    }

    #[test]
    fn other_bga_specs_build() {
        for spec in [
            BgaFixtureSpec {
                rows: 20,
                cols: 20,
                pitch: MM,
                ball_diameter: 500 * UM,
                center_depop: 6,
                depopulate_corners: false,
            },
            BgaFixtureSpec { rows: 14, cols: 14, center_depop: 0, ..BgaFixtureSpec::default() },
        ] {
            let fx = bga_ddr_fixture(&spec);
            assert!(drc::check(&fx.board).is_clean(), "{spec:?}");
        }
    }

    #[test]
    fn showcase_has_exactly_the_deliberate_violation() {
        let b = primitives_showcase();
        let r = drc::check(&b);
        assert_eq!(r.violations.len(), 1, "{:#?}", r.violations);
        let v = &r.violations[0];
        assert_eq!(v.kind, ViolationKind::Clearance);
        assert_eq!(v.required, 200 * UM);
        assert!((v.actual - 150_000.0).abs() < 1.0, "{}", v.actual);
        assert_eq!(b.via_count(), 5);
        assert_eq!(b.stats().components, 3);
    }
}
