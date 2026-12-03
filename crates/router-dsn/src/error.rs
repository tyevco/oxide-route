//! Errors and diagnostics.

use std::fmt;
use std::path::PathBuf;

use crate::sexpr::SyntaxError;

/// 1-based source location.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct Loc {
    /// Line.
    pub line: usize,
    /// Column (characters).
    pub col: usize,
}

impl fmt::Display for Loc {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}:{}", self.line, self.col)
    }
}

/// A fatal error while reading a DSN / SES / constraints file.
#[derive(Debug, thiserror::Error)]
pub enum DsnError {
    /// Malformed s-expression.
    #[error("syntax error at {0}")]
    Syntax(#[from] SyntaxError),
    /// Well-formed but semantically invalid input.
    #[error("{loc}: {message}")]
    Invalid {
        /// Location.
        loc: Loc,
        /// Explanation.
        message: String,
    },
    /// A pad listed in two different nets.
    #[error(
        "{loc}: netlist short: pad {pad} is already in net `{existing}` and is also listed in net `{requested}` \
         (lenient mode keeps the first net)"
    )]
    NetlistShort {
        /// Location of the second listing.
        loc: Loc,
        /// `REFDES-PIN`.
        pad: String,
        /// Net the pad was first assigned to.
        existing: String,
        /// Net that listed it again.
        requested: String,
    },
    /// Invalid `constraints.toml`.
    #[error("invalid constraints: {0}")]
    Constraints(String),
    /// File could not be read.
    #[error("cannot read {path}: {source}")]
    Io {
        /// Path.
        path: PathBuf,
        /// Cause.
        #[source]
        source: std::io::Error,
    },
}

impl DsnError {
    /// Shorthand for [`DsnError::Invalid`].
    pub fn invalid(loc: Loc, message: impl Into<String>) -> Self {
        DsnError::Invalid { loc, message: message.into() }
    }
}

/// A non-fatal finding (unknown net in a class, approximated pad shape, …).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Diagnostic {
    /// Source location, when known.
    pub loc: Option<Loc>,
    /// Explanation.
    pub message: String,
}

impl Diagnostic {
    /// Diagnostic at a location.
    pub fn at(loc: Loc, message: impl Into<String>) -> Self {
        Diagnostic { loc: Some(loc), message: message.into() }
    }

    /// Diagnostic without a location.
    pub fn new(message: impl Into<String>) -> Self {
        Diagnostic { loc: None, message: message.into() }
    }
}

impl fmt::Display for Diagnostic {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self.loc {
            Some(loc) => write!(f, "{loc}: {}", self.message),
            None => f.write_str(&self.message),
        }
    }
}
