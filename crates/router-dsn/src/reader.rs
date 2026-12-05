//! Shared helpers for walking DSN / SES s-expression trees: locations, exact number
//! conversion and the shape / wire / via grammar common to both formats.

use router_core::board::FixedState;
use router_core::geom::Point;
use router_core::units::{Coord, MAX_COORD};

use crate::error::{DsnError, Loc};
use crate::model::{LayerShape, ShapeSpec, ViaSpec, WireSpec};
use crate::sexpr::{Atom, LineIndex, List, Span};
use crate::units::parse_scaled;

/// Converts tokens of one file into typed values. Coordinates are scaled by `num / den`
/// nanometers per file unit (`unit.nm() / 1` for DSN, `unit.nm() / per_unit` for SES).
pub(crate) struct Reader<'s> {
    idx: LineIndex<'s>,
    num: i64,
    den: i64,
}

pub(crate) type Res<T> = Result<T, DsnError>;

impl<'s> Reader<'s> {
    pub(crate) fn new(src: &'s str, num: i64, den: i64) -> Self {
        Reader { idx: LineIndex::new(src), num, den }
    }

    /// Changes the coordinate scale (after `(unit …)` / `(resolution …)` is known).
    pub(crate) fn set_scale(&mut self, num: i64, den: i64) {
        self.num = num;
        self.den = den;
    }

    pub(crate) fn loc(&self, span: Span) -> Loc {
        let (line, col) = self.idx.line_col(span.start);
        Loc { line, col }
    }

    pub(crate) fn err(&self, span: Span, msg: impl Into<String>) -> DsnError {
        DsnError::invalid(self.loc(span), msg)
    }

    /// The `i`-th atom argument of `l`, or an error naming `what`.
    pub(crate) fn atom<'a, 'b>(&self, l: &'b List<'a>, i: usize, what: &str) -> Res<&'b Atom<'a>> {
        l.atom(i).ok_or_else(|| self.err(l.span, format!("`({} …)` is missing its {what}", l.head())))
    }

    /// Text of the `i`-th atom argument.
    pub(crate) fn text(&self, l: &List<'_>, i: usize, what: &str) -> Res<String> {
        Ok(self.atom(l, i, what)?.text.to_owned())
    }

    /// A coordinate in the file's unit → nanometers (range-checked).
    pub(crate) fn coord(&self, a: &Atom<'_>) -> Res<Coord> {
        let v = parse_scaled(a.text, self.num, self.den)
            .ok_or_else(|| self.err(a.span, format!("expected a number, found `{}`", a.text)))?;
        if v.abs() > MAX_COORD {
            return Err(self.err(a.span, format!("coordinate `{}` is outside the supported ±1.07 m range", a.text)));
        }
        Ok(v)
    }

    /// A non-negative length.
    pub(crate) fn length(&self, a: &Atom<'_>) -> Res<Coord> {
        let v = self.coord(a)?;
        if v < 0 {
            return Err(self.err(a.span, format!("expected a non-negative length, found `{}`", a.text)));
        }
        Ok(v)
    }

    /// An integer.
    pub(crate) fn int(&self, a: &Atom<'_>) -> Res<i64> {
        a.text.parse().map_err(|_| self.err(a.span, format!("expected an integer, found `{}`", a.text)))
    }

    /// Degrees → millidegrees, normalised to `0..360_000`.
    pub(crate) fn angle(&self, a: &Atom<'_>) -> Res<i32> {
        let v = parse_scaled(a.text, 1000, 1)
            .ok_or_else(|| self.err(a.span, format!("expected an angle in degrees, found `{}`", a.text)))?;
        Ok(v.rem_euclid(360_000) as i32)
    }

    /// Pairs of coordinates.
    pub(crate) fn points(&self, l: &List<'_>, atoms: &[&Atom<'_>]) -> Res<Vec<Point>> {
        if atoms.len() % 2 != 0 {
            return Err(self.err(l.span, format!("`({} …)` has an odd number of coordinates", l.head())));
        }
        atoms.chunks(2).map(|xy| Ok(Point::new(self.coord(xy[0])?, self.coord(xy[1])?))).collect()
    }

    /// Parses a shape list (`circle`, `rect`, `polygon`, `path`, `polyline_path`).
    pub(crate) fn shape(&self, l: &List<'_>) -> Res<LayerShape> {
        let atoms: Vec<&Atom<'_>> = l.atoms().collect();
        let layer = self.text(l, 0, "layer")?;
        let loc = self.loc(l.span);
        let shape = match l.head() {
            "circle" => {
                let diameter = self.length(self.atom(l, 1, "diameter")?)?;
                let center = match atoms.get(2..4) {
                    Some([x, y]) => Point::new(self.coord(x)?, self.coord(y)?),
                    _ => Point::ORIGIN,
                };
                ShapeSpec::Circle { diameter, center }
            }
            "rect" => {
                let pts = self.points(l, atoms.get(1..).unwrap_or(&[]))?;
                let [a, b] = pts[..] else {
                    return Err(self.err(l.span, "`(rect LAYER X1 Y1 X2 Y2)` needs exactly two corners"));
                };
                ShapeSpec::Rect { a, b }
            }
            "polygon" => {
                let aperture = self.length(self.atom(l, 1, "aperture width")?)?;
                let points = self.points(l, atoms.get(2..).unwrap_or(&[]))?;
                if points.is_empty() {
                    return Err(self.err(l.span, "polygon without vertices"));
                }
                ShapeSpec::Polygon { aperture, points }
            }
            "path" | "polyline_path" => {
                let width = self.length(self.atom(l, 1, "width")?)?;
                let points = self.points(l, atoms.get(2..).unwrap_or(&[]))?;
                if points.is_empty() {
                    return Err(self.err(l.span, "path without vertices"));
                }
                ShapeSpec::Path { width, points }
            }
            other => return Err(self.err(l.span, format!("unsupported shape `{other}`"))),
        };
        Ok(LayerShape { layer, shape, loc })
    }

    /// The first nested shape list of `l` (e.g. inside `(boundary …)` or `(shape …)`).
    pub(crate) fn find_shape(&self, l: &List<'_>) -> Res<LayerShape> {
        let s = l.lists().find(|c| is_shape_keyword(c.head())).ok_or_else(|| {
            match l.lists().find(|c| matches!(c.head(), "qarc" | "arc")) {
                Some(arc) => self.err(arc.span, format!("`{}` shapes are not supported", arc.head())),
                None => self.err(l.span, format!("`({} …)` contains no shape", l.head())),
            }
        })?;
        self.shape(s)
    }

    /// `(wire SHAPE (net N) (type T))`.
    pub(crate) fn wire(&self, l: &List<'_>) -> Res<WireSpec> {
        let shape = self.find_shape(l)?;
        if !matches!(shape.shape, ShapeSpec::Path { .. }) {
            return Err(self.err(l.span, "only `(path …)` wires are supported"));
        }
        Ok(WireSpec { shape, net: self.net_of(l)?, fixed: wire_type(l), loc: self.loc(l.span) })
    }

    /// `(via PADSTACK X Y (net N) (type T))`.
    pub(crate) fn via(&self, l: &List<'_>) -> Res<ViaSpec> {
        let padstack = self.text(l, 0, "padstack")?;
        let position = Point::new(self.coord(self.atom(l, 1, "x")?)?, self.coord(self.atom(l, 2, "y")?)?);
        Ok(ViaSpec { padstack, position, net: self.net_of(l)?, fixed: wire_type(l), loc: self.loc(l.span) })
    }

    fn net_of(&self, l: &List<'_>) -> Res<Option<String>> {
        l.child("net").map(|n| self.text(n, 0, "net name")).transpose()
    }
}

pub(crate) fn is_shape_keyword(head: &str) -> bool {
    matches!(head, "circle" | "rect" | "polygon" | "path" | "polyline_path")
}

/// `(type protect|fix|shove_fixed)` → user-fixed; anything else (or absent) → unfixed.
fn wire_type(l: &List<'_>) -> FixedState {
    match l.child("type").and_then(|t| t.atom(0)).map(|a| a.text) {
        Some("protect" | "fix" | "shove_fixed") => FixedState::UserFixed,
        _ => FixedState::Unfixed,
    }
}

/// Reports `on` / `off` switches (`(attach on)`).
pub(crate) fn switch_on(l: Option<&List<'_>>) -> bool {
    l.and_then(|l| l.atom(0)).is_some_and(|a| a.text.eq_ignore_ascii_case("on"))
}
