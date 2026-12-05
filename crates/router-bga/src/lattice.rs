//! Choosing the routing lattice for a board with BGAs.
//!
//! Phase 3 routes on a uniform lattice. Escape terminals sit on each array's half-pitch
//! grid, so a lattice that does not line up with it reaches every terminal through a
//! dogleg, and at fine pitch the doglegs of neighbouring terminals collide (a 0.2 mm
//! lattice routes 0.8 and 0.4 mm arrays cleanly but not 0.65 or 0.5 mm ones). The lattice
//! is therefore aligned to the finest array: its pitch is the largest that divides that
//! array's half pitch and is at most the requested pitch, and one node sits on its ball
//! grid. Coarser arrays elsewhere on the board keep using doglegs, which have room there.

use router_core::geom::Point;
use router_core::units::Coord;

use crate::detect::BgaArray;

/// [`routing_lattice`] for the arrays [`crate::detect_bgas`] finds on `board` with default
/// options.
pub fn board_lattice(board: &router_core::Board, max_pitch: Coord, snap: Coord) -> Option<(Coord, Point)> {
    routing_lattice(&crate::detect_bgas(board, &crate::DetectOptions::default()).arrays, max_pitch, snap)
}

/// Routing lattice `(pitch, origin node)` for `arrays`, at most `max_pitch` and a multiple
/// of `snap` (the design's resolution). `None` when there is no axis-aligned array, or no
/// such pitch divides the finest one's half pitch in both directions (then keep the
/// default lattice).
pub fn routing_lattice(arrays: &[BgaArray], max_pitch: Coord, snap: Coord) -> Option<(Coord, Point)> {
    let snap = snap.max(1);
    let a = arrays.iter().filter(|a| a.axis_aligned()).min_by_key(|a| (a.pitch_x.min(a.pitch_y), a.refdes.clone()))?;
    let (hx, hy) = (a.pitch_x / 2, a.pitch_y / 2);
    if hx <= 0 || hy <= 0 || a.pitch_x % 2 != 0 || a.pitch_y % 2 != 0 {
        return None;
    }
    let half = hx.min(hy);
    // Largest divisor of the half pitch that is at most `max_pitch`, a multiple of `snap`,
    // and divides the other direction's half pitch too.
    let pitch = (1..=half / snap)
        .map(|k| half / k)
        .find(|&g| half % g == 0 && g <= max_pitch && g % snap == 0 && hx % g == 0 && hy % g == 0)?;
    let origin = a.lattice(0, 0);
    (origin.x % snap == 0 && origin.y % snap == 0).then_some((pitch, origin))
}
