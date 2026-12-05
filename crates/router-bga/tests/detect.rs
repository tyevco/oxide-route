//! BGA detection against ground truth: the synthetic fixture, the DSN fixture, the quirk
//! files and hand-built rotated / mirrored / dual-pitch arrays.

use std::collections::HashMap;
use std::path::PathBuf;

use router_bga::detect::{CellRect, Corner};
use router_bga::{BallRole, DetectOptions, Side, detect_bgas};
use router_core::board::{Footprint, FootprintPin, Padstack, Placement};
use router_core::fixtures::{self, BgaFixtureSpec, Quadrant};
use router_core::rules::{LayerRule, NetClass, Rules};
use router_core::units::{MM, UM};
use router_core::{Board, LayerId, Point, Polygon, Rect, Shape, Stackup};
use router_dsn::{LoadOptions, read_dsn_file};

fn dsn(name: &str) -> Board {
    let p = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../tests/fixtures").join(name);
    read_dsn_file(p, &LoadOptions::default()).unwrap().board
}

#[test]
fn synthetic_fixture_matches_ground_truth() {
    let fx = fixtures::bga_ddr_fixture(&BgaFixtureSpec::default());
    let det = detect_bgas(&fx.board, &DetectOptions::default());
    let refs: Vec<&str> = det.arrays.iter().map(|a| a.refdes.as_str()).collect();
    assert_eq!(refs, ["U1", "U2"], "the FBGA96 DRAM is an area array too; rejected: {:?}", det.rejected);
    let u1 = &det.arrays[0];
    assert_eq!((u1.rows, u1.cols, u1.pitch_x, u1.pitch_y), (16, 16, 800 * UM, 800 * UM));
    assert_eq!(u1.balls.len(), 237);
    assert_eq!(u1.holes, [CellRect { r0: 6, c0: 6, r1: 9, c1: 9 }]);
    assert_eq!(u1.missing_corners, [Corner::TopRight, Corner::BottomLeft, Corner::BottomRight]);
    assert_eq!(u1.missing.len(), 16 + 3);
    assert_eq!(u1.ring_histogram(), [57, 52, 44, 36, 28, 20]);
    assert_eq!(u1.ball_size, 400 * UM);
    let naming = u1.naming.as_ref().unwrap();
    assert_eq!((naming.matched, naming.mismatches.len()), (237, 0));

    let truth: HashMap<_, _> = fx.balls.iter().map(|b| (b.pad, b)).collect();
    for b in &u1.balls {
        let t = truth[&b.pad];
        assert_eq!((b.row, b.col, b.ring), (t.row, t.col, t.ring), "{}", b.name);
        let side = match t.quadrant {
            Quadrant::North => Side::North,
            Quadrant::East => Side::East,
            Quadrant::South => Side::South,
            Quadrant::West => Side::West,
        };
        assert_eq!(b.side, side, "{}", b.name);
        let role = match t.role {
            fixtures::BallRole::Ground => BallRole::Ground,
            fixtures::BallRole::Power(_) => BallRole::Power,
            fixtures::BallRole::NoConnect => BallRole::NoConnect,
            fixtures::BallRole::Signal => BallRole::Signal,
        };
        assert_eq!(b.role, role, "{}", b.name);
        assert_eq!(b.position, fx.board.pad(b.pad).position);
    }
    // Lattice points land on ball centres (even) and interstitial sites (odd).
    let a1 = u1.ball_at(0, 0).unwrap();
    assert_eq!(u1.lattice(0, 0), a1.position);
    assert_eq!(u1.lattice(1, 1), a1.position + Point::new(400 * UM, -400 * UM));
    assert_eq!(u1.axis_sides(), (Side::East, Side::South));

    let u2 = &det.arrays[1];
    assert_eq!((u2.rows, u2.cols, u2.balls.len()), (16, 9, 96));
    assert!(u2.holes.is_empty(), "the depopulated DRAM columns open to the outside");
}

#[test]
fn dsn_fixture_and_quirks() {
    let b = dsn("bga_ddr_fixture.dsn");
    let det = detect_bgas(&b, &DetectOptions::default());
    assert_eq!(det.arrays.len(), 1);
    let u1 = &det.arrays[0];
    assert_eq!((u1.refdes.as_str(), u1.rows, u1.cols, u1.balls.len()), ("U1", 16, 16, 240));
    assert_eq!(u1.holes, [CellRect { r0: 6, c0: 6, r1: 9, c1: 9 }]);
    assert!(u1.missing_corners.is_empty());
    assert!(u1.naming.as_ref().unwrap().mismatches.is_empty());
    assert_eq!(det.rejected.len(), 1);
    assert_eq!(det.rejected[0].refdes, "U2");
    assert!(det.rejected[0].reason.contains("8 × 2 grid"), "{}", det.rejected[0].reason);

    // Misplaced ball: detected, and the name/position disagreement is reported.
    let b = dsn("quirks/misplaced_ball.dsn");
    let det = detect_bgas(&b, &DetectOptions::default());
    let a = &det.arrays[0];
    assert_eq!((a.rows, a.cols, a.balls.len()), (4, 4, 15));
    let m = &a.naming.as_ref().unwrap().mismatches;
    assert_eq!(m.len(), 1);
    assert_eq!((m[0].name.as_str(), m[0].expected.as_str()), ("C4", "D4"));

    // Sparse field of the original fixture: rejected, not mistaken for a 16×16 array.
    let b = dsn("quirks/sparse_bga.dsn");
    let det = detect_bgas(&b, &DetectOptions::default());
    assert!(det.arrays.is_empty());
    assert!(det.rejected[0].reason.contains("too sparse"), "{}", det.rejected[0].reason);
    assert!(det.rejected[0].reason.contains("16 × 16"), "{}", det.rejected[0].reason);
}

/// A board with one `rows × cols` array at the given pitches, placed as requested.
fn board_with_array(rows: usize, cols: usize, px: i64, py: i64, placement: Placement) -> Board {
    let rules = Rules::new(NetClass::new("default", LayerRule::new(100 * UM, 100 * UM)));
    let outline = Polygon::from_rect(&Rect::new(Point::new(-30 * MM, -30 * MM), Point::new(30 * MM, 30 * MM)));
    let mut b = Board::new("t", Stackup::kicad_signal(4), rules, outline);
    let ps = b.add_padstack(Padstack::smd("ball", LayerId(0), Shape::circle(Point::ORIGIN, 150 * UM)));
    let mut pins = Vec::new();
    for r in 0..rows {
        for c in 0..cols {
            let x = c as i64 * px - (cols as i64 - 1) * px / 2;
            let y = (rows as i64 - 1) * py / 2 - r as i64 * py;
            pins.push(FootprintPin {
                name: format!("{}{}", fixtures::jedec_row_name(r), c + 1),
                padstack: ps,
                offset: Point::new(x, y),
                rotation_mdeg: 0,
            });
        }
    }
    let fp = b.add_footprint(Footprint { name: "BGA".into(), pins, courtyard: None });
    b.place_component("U9", fp, placement).unwrap();
    b
}

#[test]
fn rotation_and_mirroring_map_quadrants_to_the_board() {
    let at = Point::new(MM, 2 * MM);
    // Rotated 90° CCW: the local top row faces west, the local right column faces north.
    let b = board_with_array(6, 6, MM, MM, Placement::front(at, 90_000));
    let a = &detect_bgas(&b, &DetectOptions::default()).arrays[0];
    assert_eq!(a.ball_at(0, 2).unwrap().side, Side::West);
    assert_eq!(a.ball_at(2, 5).unwrap().side, Side::North);
    assert_eq!(a.axis_sides(), (Side::North, Side::East));
    assert_eq!(a.lattice(0, 0), a.ball_at(0, 0).unwrap().position);
    assert!(a.axis_aligned());

    // Back side: mirrored, so the local right column faces west; balls sit on the bottom layer.
    let b = board_with_array(6, 6, MM, MM, Placement::back(at, 0));
    let a = &detect_bgas(&b, &DetectOptions::default()).arrays[0];
    assert_eq!(a.surface, LayerId(3));
    assert_eq!(a.ball_at(2, 5).unwrap().side, Side::West);
    assert_eq!(a.ball_at(0, 2).unwrap().side, Side::North);
    assert_eq!(a.lattice(2, 4), a.ball_at(2, 1).unwrap().position);
}

#[test]
fn dual_pitch_and_non_arrays() {
    let b = board_with_array(5, 6, MM, 800 * UM, Placement::front(Point::ORIGIN, 0));
    let a = &detect_bgas(&b, &DetectOptions::default()).arrays[0];
    assert_eq!((a.rows, a.cols, a.pitch_x, a.pitch_y), (5, 6, MM, 800 * UM));
    assert_eq!(a.lattice(3, 1), a.ball_at(0, 1).unwrap().position + Point::new(500 * UM, -400 * UM));

    // A 2-row connector and a coarse-pitch field are not area arrays.
    let b = board_with_array(2, 20, 500 * UM, 500 * UM, Placement::front(Point::ORIGIN, 0));
    let det = detect_bgas(&b, &DetectOptions::default());
    assert!(det.arrays.is_empty() && det.rejected[0].reason.contains("2 × 20"), "{:?}", det.rejected);
    let b = board_with_array(5, 5, 2_540 * UM, 2_540 * UM, Placement::front(Point::ORIGIN, 0));
    let det = detect_bgas(&b, &DetectOptions::default());
    assert!(det.rejected[0].reason.contains("exceeds"), "{:?}", det.rejected);
}
