//! # router-engine (Milestones 4–5 — not yet implemented)
//!
//! Planned responsibilities:
//! * Coupled differential-pair ribbon A* (centre-line state with octilinear heading and
//!   accumulated intra-pair skew).
//! * Via-cost-aware, layer-biased octilinear A* with PathFinder negotiated congestion.
//! * Octilinear push-and-shove of `Unfixed` tracks.
//! * Propagation-delay (ps) match-group tuning with serpentine meanders (leg gap ≥ 3× width).

#![forbid(unsafe_code)]
