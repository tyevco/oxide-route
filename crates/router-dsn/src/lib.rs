//! # router-dsn
//!
//! Specctra `.dsn` parser, `.ses` session writer / reader and the `constraints.toml`
//! sidecar loader for oxide-route.
//!
//! ```text
//!  .dsn ──sexpr::parse──► tree ──parse_dsn──► Design ──load_board──► Board + DsnContext
//!                                                                     │
//!  constraints.toml ──Constraints::from_file──► Constraints::apply ───┤
//!  .ses ──parse_ses──► Session ──apply_session────────────────────────┤
//!                                                                     ▼
//!                                              write_ses(board, &context) ──► .ses
//! ```
//!
//! * **Exact units.** Coordinates are decimal strings converted to `i64` nanometers with
//!   rational arithmetic ([`units::parse_scaled`]); `.ses` output reuses the input
//!   `(resolution …)` and orientation ([`DsnContext`]).
//! * **KiCad quirks.** Polygon and path pad shapes, `(string_quote ")`, quoted pin
//!   references (`"J 1"-"Pad 1"`), refdes / pin names containing `-`, `power` layers as
//!   planes, via drills recovered from `Via[0-5]_300:150_um` names, and every via padstack
//!   used — including synthesised blind/buried spans — declared in `(library_out …)`.
//! * **Strict by default.** A pad listed in two nets, an unknown pin or a duplicate net is
//!   an error with a `line:col` location; [`LoadOptions::lenient`] downgrades them to
//!   [`Diagnostic`]s and keeps the first assignment.
//!
//! ```no_run
//! use router_dsn::{Constraints, LoadOptions, SesOptions, read_dsn_file, write_ses};
//!
//! let mut lb = read_dsn_file("board.dsn", &LoadOptions::default())?;
//! let applied = Constraints::from_file("constraints.toml")?.apply(&mut lb.board);
//! for w in lb.warnings.iter().chain(&applied.warnings) {
//!     eprintln!("warning: {w}");
//! }
//! // … route …
//! let ses = write_ses(&lb.board, &lb.context, &SesOptions::default());
//! std::fs::write("board.ses", ses.text)?;
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```

#![forbid(unsafe_code)]

pub mod constraints;
mod dsn;
pub mod error;
pub mod kicad;
pub mod kicad_dru;
mod load;
pub mod model;
mod reader;
pub mod ses;
pub mod sexpr;
pub mod units;

pub use constraints::{AppliedConstraints, Constraints};
pub use dsn::parse_dsn;
pub use error::{Diagnostic, DsnError, Loc};
pub use kicad::{
    KicadBoard, KicadContext, KicadOptions, KicadWrite, read_kicad, read_kicad_file, read_kicad_with_rules, write_kicad,
};
pub use load::{
    COURTYARD_MARGIN, DsnContext, LoadOptions, LoadedBoard, kicad_via_drill, layer_set, load_board, read_dsn,
    read_dsn_file,
};
pub use model::Design;
pub use ses::{
    ApplyOptions, SesOptions, SesOutput, Session, SessionStats, apply_session, parse_ses, read_ses_file, write_ses,
};
pub use units::{DsnUnit, Resolution};
