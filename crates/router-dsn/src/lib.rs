//! # router-dsn (Milestone 2 — not yet implemented)
//!
//! Specctra `.dsn` parser and `.ses` serializer plus the `constraints.toml` sidecar loader.
//!
//! Planned responsibilities:
//! * Arena-allocated S-expression lexer/parser (`winnow`), converting every coordinate to
//!   `i64` nanometers at ingestion while remembering the input `(resolution …)` / `(unit …)`
//!   so `.ses` output uses the same unit multiplier and orientation.
//! * Circle / rect / polygon / path pad shapes, padstacks, images, placement, network,
//!   classes, keepouts and existing wiring → [`router_core::Board`].
//! * `.ses` writer that declares every synthesized via padstack in `(library_out …)`.
//! * `constraints.toml` loader (stackup Dk, layer-aware net classes, diff pairs, match
//!   groups, BGA fanout options).

#![forbid(unsafe_code)]
