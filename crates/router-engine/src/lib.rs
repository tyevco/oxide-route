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
mod branches;
mod capacity;
mod clean;
mod delay;
mod elongate;
mod fx;
mod grid;
mod guide;
mod held;
mod optimize;
mod overlaps;
mod own_pour;
mod pair;
mod pair_anchors;
mod pair_limits;
mod pathfinder;
mod pour_edges;
mod pours;
mod prefs;
mod respan;
mod scope;
mod shove;
mod skew;
mod slivers;
mod soft;
mod stitch;
mod thermals;
mod tune;
mod via_array;
mod widen;
mod wrap;

pub use clean::{clean_held, clean_reroute, keep_via_budgets, leave_pours};
pub use delay::{NetDelay, WindowNet, WindowReport, length_windows, net_delay, net_delays};
pub use elongate::DetourReport;
pub use optimize::{OptimizeReport, optimize, optimize_on};
pub use overlaps::merge_overlaps;
pub use own_pour::remove_own_pour_tracks;
pub use pair_limits::{PairLimitsReport, PairReroute, meet_pair_limits};
pub use pathfinder::{
    ConnReport, IterationReport, PairReport, RouteOptions, RouteReport, budget_reroute, chain_reroute, cleanup_reroute,
    route_board,
};
pub use pour_edges::{EdgeVias, Role, clear_pour_edges};
pub use scope::{keeps_shape, reshape_plain};
pub use skew::{PairRedraw, PairSkewFix, SkewReport, match_skew_rules};
pub use slivers::{Kept, Slivers, cover_slivers};
pub use thermals::{relieve_settled, relieve_starved_thermals, stub_starved_thermals};

/// Unlocked copper of the nets a run does not route, locked for the run
/// ([`hold_other_nets`]) so routing, shove, optimiser and tuner leave it exactly as it is.
#[derive(Debug, Default)]
#[must_use = "release the held copper before writing the board"]
pub struct Held {
    tracks: Vec<router_core::ids::TrackId>,
    vias: Vec<router_core::ids::ViaId>,
}

/// Locks (`UserFixed`) every `Unfixed` track and via whose net is not in `nets`: when a run
/// routes only some nets, the rest of the board's copper is the design's to keep, and no
/// stage may move, reshape, re-angle or delete it. [`Held::release`] unlocks it again.
pub fn hold_other_nets(board: &mut router_core::Board, nets: &[router_core::ids::NetId]) -> Held {
    use router_core::board::FixedState;
    let tracks: Vec<_> = board
        .tracks()
        .filter(|(_, t)| t.fixed == FixedState::Unfixed && !nets.contains(&t.net))
        .map(|(id, _)| id)
        .collect();
    let vias: Vec<_> = board
        .vias()
        .filter(|(_, v)| v.fixed == FixedState::Unfixed && !nets.contains(&v.net))
        .map(|(id, _)| id)
        .collect();
    for &t in &tracks {
        board.set_track_fixed(t, FixedState::UserFixed);
    }
    for &v in &vias {
        board.set_via_fixed(v, FixedState::UserFixed);
    }
    Held { tracks, vias }
}

impl Held {
    /// How many items are held.
    pub fn len(&self) -> usize {
        self.tracks.len() + self.vias.len()
    }

    /// Whether nothing is held.
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// Unlocks the held copper (as it was before [`hold_other_nets`]).
    pub fn release(self, board: &mut router_core::Board) {
        self.set(board, router_core::board::FixedState::Unfixed);
    }

    /// Runs `f` with the held copper unlocked, then locks what is left of it again.
    pub fn unlocked<T>(&self, board: &mut router_core::Board, f: impl FnOnce(&mut router_core::Board) -> T) -> T {
        self.set(board, router_core::board::FixedState::Unfixed);
        let out = f(board);
        self.set(board, router_core::board::FixedState::UserFixed);
        out
    }

    fn set(&self, board: &mut router_core::Board, state: router_core::board::FixedState) {
        self.set_where(board, state, |_| true);
    }

    /// Sets the state of what is left of the held copper of the nets `pick` takes.
    fn set_where(
        &self,
        board: &mut router_core::Board,
        state: router_core::board::FixedState,
        pick: impl Fn(router_core::ids::NetId) -> bool,
    ) {
        for &t in &self.tracks {
            if board.get_track(t).is_some_and(|t| pick(t.net)) {
                board.set_track_fixed(t, state);
            }
        }
        for &v in &self.vias {
            if board.get_via(v).is_some_and(|v| pick(v.net)) {
                board.set_via_fixed(v, state);
            }
        }
    }
}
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

/// The warnings a stage's "no kind may grow" judge goes by: all but `TraceInPour`, which
/// [`leave_pours`] works off at the very end. A stage that held back for it would give up
/// what it is there for (a pair's skew, a starved pad) for a trace that moves later anyway.
pub(crate) fn judged(r: &router_core::drc::DrcReport) -> impl Iterator<Item = &router_core::drc::Violation> {
    r.warnings.iter().filter(|v| v.kind != router_core::drc::ViolationKind::TraceInPour)
}
