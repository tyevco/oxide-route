//! # router-core
//!
//! Foundation of the oxide-route PCB autorouter:
//!
//! * [`units`] — `i64` nanometer fixed-point lengths.
//! * [`geom`] — exact integer geometry. Every copper primitive is a [`geom::Shape`]: a point,
//!   segment or polygon core Minkowski-inflated by a radius, so clearance tests reduce to one
//!   exact `i128` distance predicate.
//! * [`layer`] — copper stackup with per-layer effective Dk (propagation delay in ps).
//! * [`rules`] — layer-aware net classes: `(NetClass, LayerId) -> {width, clearance, gap}`.
//! * [`board`] — flat `slotmap` arenas for nets, padstacks, footprints, components, pads,
//!   tracks, vias, keepouts, differential pairs and match groups.
//! * [`spatial`] — per-layer `rstar` R*-tree kept in sync with the board.
//! * [`drc`] — parallel exact design-rule checker.
//! * [`connectivity`] — copper islands and ratsnest.
//! * [`fixtures`] — deterministic synthetic test boards (16×16 BGA + DDR4, primitives).

#![forbid(unsafe_code)]

pub mod board;
pub mod connectivity;
pub mod current;
pub mod drc;
pub mod fill;
pub mod fixtures;
pub mod geom;
pub mod ids;
pub mod impedance;
pub mod item_rule;
pub mod layer;
pub mod loss;
pub mod memo;
pub mod nfp;
pub mod pieces;
pub mod reference;
pub mod rules;
mod shared;
pub mod spatial;
pub mod units;
pub mod voltage;

pub use board::{Board, BoardError, FixedState, NetKind};
pub use geom::{Point, Polygon, Rect, Segment, Shape};
pub use ids::*;
pub use layer::{LayerId, LayerSet, Stackup};
pub use units::Coord;
