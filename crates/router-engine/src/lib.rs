//! # router-engine
//!
//! Phases 3 and 4 of the oxide-route pipeline.
//!
//! * Milestone 4: a PathFinder negotiated-congestion router over a multi-layer octilinear
//!   lattice, with coupled differential-pair ribbons, per-layer impedance rules,
//!   propagation-delay-weighted costs, GND stitching vias and pin-to-pin phase-matching
//!   bumps ([`route_board`]).
//! * Milestone 5: octilinear push-and-shove ([`shove_track`], also used to repair residual
//!   conflicts after the last PathFinder pass), the picosecond delay model with via-barrel
//!   spans ([`net_delays`]), serpentine length matching of match groups
//!   ([`tune_match_groups`]) and 45° mitring / redundant-via removal ([`optimize`]).

#![forbid(unsafe_code)]

mod access;
mod astar;
mod delay;
mod elongate;
mod fx;
mod grid;
mod guide;
mod optimize;
mod pair;
mod pathfinder;
mod shove;
mod soft;
mod stitch;
mod tune;
mod via_array;

pub use delay::{NetDelay, WindowNet, WindowReport, length_windows, net_delay, net_delays};
pub use elongate::DetourReport;
pub use optimize::{OptimizeReport, optimize};
pub use pathfinder::{ConnReport, IterationReport, PairReport, RouteOptions, RouteReport, route_board};
pub use tune::{GroupTune, NetTune, TuneOptions, TuneReport, WindowTune, tune_length_windows, tune_match_groups};

/// Shoves track `id` towards `side` (an integer step perpendicular to it) by at least
/// `need` nm, recursively pushing other nets' unfixed tracks up to `depth` levels. Applied
/// only if it succeeds (all moved copper clearance-clean); returns whether it did.
pub fn shove_track(
    board: &mut router_core::Board,
    id: router_core::ids::TrackId,
    side: router_core::Point,
    need: router_core::units::Coord,
    depth: usize,
    snap: router_core::units::Coord,
) -> bool {
    shove::try_shove(board, id, side, need, depth, snap)
}
