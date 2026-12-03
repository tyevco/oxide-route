//! # router-bga (Milestone 3 — not yet implemented)
//!
//! Planned responsibilities:
//! * Area-array detection from nearest-neighbour graphs of SMD pads (≥ 4×4, pitch ≤ 1.27 mm),
//!   tolerant of depopulated centres, missing corners and dual pitch.
//! * Ring (0 = perimeter) and N/S/E/W quadrant classification.
//! * Power/ground plane drops before signal escape.
//! * Dog-bone / VIPPO microvia synthesis with obtuse (≥ 135°) pad exits.
//! * Min-cost max-flow escape solver over BGA channel capacities; results locked as
//!   `FixedState::EscapeLocked`.

#![forbid(unsafe_code)]
