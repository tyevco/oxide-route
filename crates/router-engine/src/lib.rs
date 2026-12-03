//! # router-engine
//!
//! Phase 3 of the oxide-route pipeline (Milestone 4): a PathFinder negotiated-congestion
//! router over a multi-layer octilinear lattice, with coupled differential-pair ribbons,
//! per-layer impedance rules, propagation-delay-weighted costs, GND stitching vias and
//! phase-matching bumps. Push-and-shove and serpentine tuning follow in Milestone 5.

#![forbid(unsafe_code)]

mod access;
mod astar;
mod fx;
mod grid;
mod pair;
mod pathfinder;
mod soft;
mod stitch;

pub use pathfinder::{ConnReport, IterationReport, PairReport, RouteOptions, RouteReport, route_board};
