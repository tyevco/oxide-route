//! # router-cli
//!
//! Headless front-end of oxide-route: the `oxide-route` binary, JSON run summaries and the
//! standalone SVG board renderer used for visual verification of every routing phase.

#![forbid(unsafe_code)]

pub mod bench;
pub mod plan;
pub mod report;
pub mod svg;
