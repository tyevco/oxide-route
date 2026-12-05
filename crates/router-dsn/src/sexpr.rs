//! Specctra s-expression reader (`winnow`).
//!
//! Produces a zero-copy tree of [`Node`]s borrowing from the input text. Specctra-specific
//! lexing rules handled here:
//!
//! * `(string_quote ")` — the argument is the quote character itself (a bare `"`), and it
//!   changes the quote character used for the rest of the file.
//! * Quoted tokens may contain spaces (`space_in_quoted_tokens on`, which KiCad always
//!   emits) and have no escape sequences.
//! * `;` at the start of a token begins a comment that runs to the end of the line
//!   (not Specctra-standard, but hand-written fixtures use it).
//!
//! Every node carries a byte [`Span`] so later stages can report `line:col` locations.

use std::fmt;

use winnow::ascii::{multispace1, till_line_ending};
use winnow::combinator::{alt, cut_err, eof, opt, preceded, repeat, terminated};
use winnow::error::{StrContext, StrContextValue};
use winnow::prelude::*;
use winnow::stream::{LocatingSlice, Stateful};
use winnow::token::{take, take_till, take_while};

/// Parser input: the text plus the current quote character.
type Input<'a> = Stateful<LocatingSlice<&'a str>, char>;

/// Byte range of a node in the source text.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub struct Span {
    /// Start offset (inclusive).
    pub start: usize,
    /// End offset (exclusive).
    pub end: usize,
}

impl From<std::ops::Range<usize>> for Span {
    fn from(r: std::ops::Range<usize>) -> Self {
        Span { start: r.start, end: r.end }
    }
}

/// A token: a bare word / number or a quoted string (quotes stripped).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Atom<'a> {
    /// Token text without quotes.
    pub text: &'a str,
    /// Whether the token was quoted.
    pub quoted: bool,
    /// Source location.
    pub span: Span,
}

/// A parenthesised list. By convention its first item is an unquoted keyword (the head).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct List<'a> {
    /// All items, including the head.
    pub items: Vec<Node<'a>>,
    /// Source location (from `(` to `)`).
    pub span: Span,
}

/// An s-expression node.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Node<'a> {
    /// A token.
    Atom(Atom<'a>),
    /// A nested list.
    List(List<'a>),
}

impl<'a> Node<'a> {
    /// The atom, if this node is one.
    pub fn as_atom(&self) -> Option<&Atom<'a>> {
        match self {
            Node::Atom(a) => Some(a),
            Node::List(_) => None,
        }
    }

    /// The list, if this node is one.
    pub fn as_list(&self) -> Option<&List<'a>> {
        match self {
            Node::List(l) => Some(l),
            Node::Atom(_) => None,
        }
    }

    /// Source location.
    pub fn span(&self) -> Span {
        match self {
            Node::Atom(a) => a.span,
            Node::List(l) => l.span,
        }
    }
}

impl<'a> List<'a> {
    /// The keyword at the head of the list (`""` for an empty list or a list starting with
    /// a nested list).
    pub fn head(&self) -> &'a str {
        match self.items.first() {
            Some(Node::Atom(a)) => a.text,
            _ => "",
        }
    }

    /// Everything after the head.
    pub fn args(&self) -> &[Node<'a>] {
        self.items.get(1..).unwrap_or(&[])
    }

    /// Atom arguments, in order (nested lists skipped).
    pub fn atoms(&self) -> impl Iterator<Item = &Atom<'a>> {
        self.args().iter().filter_map(Node::as_atom)
    }

    /// The `i`-th atom argument.
    pub fn atom(&self, i: usize) -> Option<&Atom<'a>> {
        self.atoms().nth(i)
    }

    /// Nested list arguments, in order.
    pub fn lists(&self) -> impl Iterator<Item = &List<'a>> {
        self.args().iter().filter_map(Node::as_list)
    }

    /// Nested lists whose head is `name`.
    pub fn children<'s>(&'s self, name: &'s str) -> impl Iterator<Item = &'s List<'a>> + 's {
        self.lists().filter(move |l| l.head() == name)
    }

    /// First nested list whose head is `name`.
    pub fn child(&self, name: &str) -> Option<&List<'a>> {
        self.lists().find(|l| l.head() == name)
    }
}

/// A syntax error with its location.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SyntaxError {
    /// Byte offset of the error.
    pub offset: usize,
    /// 1-based line.
    pub line: usize,
    /// 1-based column (in characters).
    pub col: usize,
    /// What went wrong.
    pub message: String,
}

impl fmt::Display for SyntaxError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}:{}: {}", self.line, self.col, self.message)
    }
}

impl std::error::Error for SyntaxError {}

/// Converts byte offsets into 1-based `(line, column)` pairs.
#[derive(Clone, Debug)]
pub struct LineIndex<'a> {
    src: &'a str,
    line_starts: Vec<usize>,
}

impl<'a> LineIndex<'a> {
    /// Indexes `src`.
    pub fn new(src: &'a str) -> Self {
        let mut line_starts = vec![0];
        line_starts.extend(src.match_indices('\n').map(|(i, _)| i + 1));
        LineIndex { src, line_starts }
    }

    /// 1-based line and column (in characters) of a byte offset.
    pub fn line_col(&self, offset: usize) -> (usize, usize) {
        let offset = offset.min(self.src.len());
        let line = self.line_starts.partition_point(|&s| s <= offset);
        let start = self.line_starts[line - 1];
        let col = self.src.get(start..offset).map_or(offset - start, |s| s.chars().count()) + 1;
        (line, col)
    }
}

fn skip_ws(i: &mut Input<'_>) -> ModalResult<()> {
    repeat(0.., alt((multispace1.void(), (';', till_line_ending).void()))).parse_next(i)
}

fn is_delimiter(c: char, quote: char) -> bool {
    c.is_whitespace() || c == '(' || c == ')' || c == quote
}

fn bare<'a>(i: &mut Input<'a>) -> ModalResult<&'a str> {
    let q = i.state;
    take_while(1.., move |c: char| !is_delimiter(c, q)).parse_next(i)
}

fn quoted<'a>(i: &mut Input<'a>) -> ModalResult<&'a str> {
    let q = i.state;
    preceded(
        q,
        cut_err(terminated(take_till(0.., q), q))
            .context(StrContext::Expected(StrContextValue::Description("closing quote"))),
    )
    .parse_next(i)
}

fn atom<'a>(i: &mut Input<'a>) -> ModalResult<Atom<'a>> {
    alt((quoted.map(|t| (t, true)), bare.map(|t| (t, false))))
        .with_span()
        .map(|((text, quoted), r)| Atom { text, quoted, span: r.into() })
        .parse_next(i)
}

fn is_string_quote_head(items: &[Node<'_>]) -> bool {
    matches!(items, [Node::Atom(Atom { text: "string_quote", quoted: false, .. })])
}

fn list_items<'a>(i: &mut Input<'a>) -> ModalResult<Vec<Node<'a>>> {
    '('.parse_next(i)?;
    let mut items = Vec::new();
    loop {
        skip_ws(i)?;
        if opt(')').parse_next(i)?.is_some() {
            return Ok(items);
        }
        if is_string_quote_head(&items) {
            // `(string_quote ")`: the argument is the new quote character itself.
            let (text, r) = cut_err(take(1usize).verify(|s: &str| s.chars().all(|c| !c.is_whitespace() && c != '(')))
                .context(StrContext::Expected(StrContextValue::Description("quote character")))
                .with_span()
                .parse_next(i)?;
            if let Some(c) = text.chars().next() {
                i.state = c;
            }
            items.push(Node::Atom(Atom { text, quoted: false, span: r.into() }));
            continue;
        }
        let n = cut_err(node).context(StrContext::Expected(StrContextValue::CharLiteral(')'))).parse_next(i)?;
        items.push(n);
    }
}

fn list<'a>(i: &mut Input<'a>) -> ModalResult<List<'a>> {
    list_items.with_span().map(|(items, r)| List { items, span: r.into() }).parse_next(i)
}

fn node<'a>(i: &mut Input<'a>) -> ModalResult<Node<'a>> {
    alt((list.map(Node::List), atom.map(Node::Atom))).parse_next(i)
}

/// Parses a complete document consisting of exactly one top-level list (a leading UTF-8
/// byte-order mark is ignored).
pub fn parse(src: &str) -> Result<List<'_>, SyntaxError> {
    let body = src.strip_prefix('\u{feff}').unwrap_or(src);
    let bom = src.len() - body.len();
    let input = Stateful { input: LocatingSlice::new(body), state: '"' };
    let mut doc = (
        skip_ws,
        cut_err(list).context(StrContext::Expected(StrContextValue::CharLiteral('('))),
        skip_ws,
        cut_err(eof)
            .context(StrContext::Expected(StrContextValue::Description("end of input after the top-level list"))),
    )
        .map(|(_, l, _, _)| l);
    doc.parse(input).map(|l| shift(l, bom)).map_err(|e| {
        let offset = e.offset() + bom;
        let (line, col) = LineIndex::new(src).line_col(offset);
        let mut message = e.inner().to_string();
        if message.is_empty() {
            message = "invalid syntax".to_owned();
        }
        SyntaxError { offset, line, col, message }
    })
}

/// Re-bases spans when a BOM was stripped.
fn shift(mut l: List<'_>, by: usize) -> List<'_> {
    fn go(l: &mut List<'_>, by: usize) {
        l.span.start += by;
        l.span.end += by;
        for n in &mut l.items {
            match n {
                Node::Atom(a) => {
                    a.span.start += by;
                    a.span.end += by;
                }
                Node::List(c) => go(c, by),
            }
        }
    }
    if by > 0 {
        go(&mut l, by);
    }
    l
}

#[cfg(test)]
mod tests {
    use super::*;

    fn texts<'a>(l: &'a List<'_>) -> Vec<&'a str> {
        l.atoms().map(|a| a.text).collect()
    }

    #[test]
    fn nested_lists_atoms_and_quotes() {
        let src = r#"(pcb "my board.dsn" (layer F.Cu (type signal)) (pins U1-A1 "J 1"-2))"#;
        let doc = parse(src).unwrap();
        assert_eq!(doc.head(), "pcb");
        assert_eq!(doc.atom(0).unwrap().text, "my board.dsn");
        assert!(doc.atom(0).unwrap().quoted);
        let layer = doc.child("layer").unwrap();
        assert_eq!(texts(layer), ["F.Cu"]);
        assert_eq!(layer.child("type").unwrap().atom(0).unwrap().text, "signal");
        // A quoted token directly followed by a bare one splits into two atoms.
        let pins = doc.child("pins").unwrap();
        assert_eq!(texts(pins), ["U1-A1", "J 1", "-2"]);
        // Spans point back into the source.
        let a = layer.atom(0).unwrap();
        assert_eq!(&src[a.span.start..a.span.end], "F.Cu");
        assert_eq!(&src[layer.span.start..layer.span.end], "(layer F.Cu (type signal))");
    }

    #[test]
    fn string_quote_changes_quote_character() {
        let src = "(pcb x (parser (string_quote \") (space_in_quoted_tokens on)) (net \"A B\"))";
        let doc = parse(src).unwrap();
        let parser = doc.child("parser").unwrap();
        assert_eq!(parser.child("string_quote").unwrap().atom(0).unwrap().text, "\"");
        assert_eq!(doc.child("net").unwrap().atom(0).unwrap().text, "A B");

        let src = "(pcb x (parser (string_quote ')) (net 'A \"B'))";
        let doc = parse(src).unwrap();
        assert_eq!(doc.child("net").unwrap().atom(0).unwrap().text, "A \"B");
    }

    #[test]
    fn comments_and_whitespace() {
        let src = "\u{feff}; leading comment\n(pcb ; trailing\n  (unit um) ; x\n  (a;b)\n)\n";
        let doc = parse(src).unwrap();
        assert_eq!(doc.child("unit").unwrap().atom(0).unwrap().text, "um");
        // `;` inside a token is not a comment.
        assert_eq!(doc.lists().nth(1).unwrap().head(), "a;b");
        let unit = doc.child("unit").unwrap();
        assert_eq!(&src[unit.span.start..unit.span.end], "(unit um)");
    }

    #[test]
    fn errors_report_line_and_column() {
        let e = parse("(pcb\n  (layer F.Cu\n").unwrap_err();
        assert_eq!(e.line, 3, "{e}");
        assert!(e.message.contains(')'), "{e}");

        let e = parse("(pcb (net \"unterminated))").unwrap_err();
        assert!(e.message.contains("closing quote"), "{e}");

        let e = parse("(pcb) (extra)").unwrap_err();
        assert!(e.message.contains("end of input"), "{e}");
        assert_eq!((e.line, e.col), (1, 7));

        assert!(parse("").is_err());
        assert!(parse("pcb").is_err());
    }

    #[test]
    fn line_index() {
        let idx = LineIndex::new("ab\nµd\n\nx");
        assert_eq!(idx.line_col(0), (1, 1));
        assert_eq!(idx.line_col(3), (2, 1));
        assert_eq!(idx.line_col(5), (2, 2)); // after the 2-byte µ
        assert_eq!(idx.line_col(7), (3, 1));
        assert_eq!(idx.line_col(8), (4, 1));
    }
}
