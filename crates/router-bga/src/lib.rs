//! # router-bga
//!
//! BGA topology and escape routing for oxide-route (Milestone 3, pipeline phases 1–2):
//!
//! ```no_run
//! # let mut board = router_core::fixtures::bga_ddr_board(&Default::default());
//! use router_bga::{DetectOptions, FanoutOptions, detect_bgas, fanout};
//! let det = detect_bgas(&board, &DetectOptions::default());
//! for f in fanout(&mut board, &det.arrays, &FanoutOptions::default()) {
//!     println!("{}: {:?}", f.refdes, f.stats(&board));
//! }
//! ```
//!
//!
//! * [`mod@detect`] — area-array detection on footprint-local grids (dual pitch, depopulated
//!   centres, missing corners), concentric rings, escape quadrants and ball roles, plus a
//!   JEDEC name/position consistency check.
//! * [`mod@fanout`] — power/ground plane drops, dog-bone or via-in-pad microvias and
//!   octilinear escape traces, all `EscapeLocked`, with per-ball terminals for Phase 3.
//! * [`mcmf`] — the min-cost max-flow solver used for via-site and layer assignment.

#![forbid(unsafe_code)]

pub mod detect;
mod escape;
pub mod fanout;
pub mod lattice;
pub mod mcmf;

pub use detect::{BallRole, BgaArray, DetectOptions, Detection, Side, detect_bgas};
pub use fanout::{ArrayFanout, BallEscape, EscapeKind, FanoutOptions, FanoutStats, FanoutStyle, Terminal, fanout};
pub use lattice::{board_lattice, routing_lattice};
