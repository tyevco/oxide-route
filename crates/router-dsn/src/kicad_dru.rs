//! KiCad custom design rules (`.kicad_dru`): the constraints oxide-route routes by.
//!
//! A rules file is a list of `(rule "name" (layer …) (condition "…") (constraint …) …)`.
//! KiCad's condition language is a small expression language over the two items being
//! checked; this reader takes `&&` / `||` / parentheses over these terms about item `A`:
//!
//! | Condition term | Selects |
//! |---|---|
//! | `A.inDiffPair('GLOB')` | nets of a differential pair whose name matches |
//! | `AB.isCoupledDiffPair()` | nets of any differential pair |
//! | `A.NetName == 'GLOB'` | nets whose name matches |
//! | `A.NetClass == 'NAME'`, `A.hasNetclass('NAME')` | nets of that class |
//! | `A.memberOfFootprint('REF')`, `A.Type == 'Pad'`, `A.Pad_Number == 'N'` | pads |
//! | `A.intersectsCourtyard('REF')`, `A.insideCourtyard('REF')` (also `…Front…` / `…Back…`) | copper in that component's courtyard |
//! | `A.intersectsArea('NAME')`, `A.insideArea('NAME')` | copper in that rule area |
//! | `A.Type != 'Zone'` | copper other than pours (all the router places) |
//!
//! Of the constraints, these are applied:
//!
//! | Constraint | Becomes |
//! |---|---|
//! | `diff_pair_gap (min/opt/max)` | the pair's coupled gap, moved into the range |
//! | `diff_pair_uncoupled (max)` | `max_uncoupled_length` (half of it per end) |
//! | `skew (max) (within_diff_pairs)` | `intra_pair_skew_tolerance_ps` |
//! | `skew (max)` | a [`MatchGroup`] over the selected nets |
//! | `length (min/max)` | a [`LengthWindow`] |
//! | `track_width (min/opt/max)` | the nets' trace width, moved into the range |
//! | `clearance (min)` | the nets' clearance; on pads, a clearance ring ([`Keepout::net`]) |
//! | `via_diameter (min)`, `hole_size (min)` (board-wide or `A.Type == 'Via'`) | the fab via minimums; class vias below them are enlarged |
//!
//! A `track_width` / `clearance` rule over courtyards or rule areas (alone or with
//! `A.Type == 'Track'` / `A.Type != 'Zone'`) makes those components neck-down courtyards
//! and those areas neck-down areas: inside them tracks take the rule's width (`opt`, else
//! `min`) and, if it gives one, its clearance (one neck-down rule per board, the narrowest
//! wins). An area clearance above every class clearance is not a neck-down: it stays
//! unenforced, and loud.
//!
//! `(layer outer)`, `(layer inner)` and `(layer "X.Cu")` limit a rule to those layers.
//! Pair constraints land in a class derived from the pair's own (`DiffPair::class`), so
//! the nets keep their class for everything else; width and clearance land in a class
//! derived from the net's. Later rules override earlier ones, as in KiCad. Anything else
//! (other conditions, other constraints) is reported as a warning and left alone: reading
//! rules never fails. A clearance rule that is not understood and asks for more than the
//! design's class clearances is flagged loudly (`UNENFORCED CLEARANCE`), since routing
//! without it may be unsafe.

use std::collections::{BTreeMap, HashMap};

use router_core::Board;
use router_core::board::{Keepout, KeepoutKind, LengthWindow, MatchGroup, NeckRegion, SkewRule};
use router_core::ids::{DiffPairId, NetClassId, NetId, PadId};
use router_core::layer::LayerKind;
use router_core::rules::NetClass;
use router_core::units::Coord;
use router_core::{LayerId, LayerSet};

use crate::constraints::glob_match;
use crate::error::Diagnostic;
use crate::sexpr::{self, List};
use crate::units::parse_scaled;
use router_core::item_rule::{ItemCond, ItemKind, PairRule};

/// Which items a rule applies to (one term of a condition, or `All` of several).
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Selector {
    /// Nets of a differential pair whose name matches the glob.
    InDiffPair(String),
    /// Nets whose name matches the glob.
    NetName(String),
    /// Nets of the class.
    NetClass(String),
    /// Pads of the component whose reference matches the glob.
    Footprint(String),
    /// Pads (`A.Type == 'Pad'`).
    Pad,
    /// Pads whose number matches the glob.
    PadNumber(String),
    /// `!B.memberOfFootprint('REF')`: the other item is not part of that component. Only
    /// with pad terms, where it changes nothing (a clearance ring never constrains pads).
    ExceptFootprint(String),
    /// `A.Type == 'Track'`: width rules are about tracks anyway.
    Track,
    /// `AB.isCoupledDiffPair()`: the two legs of one pair. Selects pair nets, but a
    /// clearance under it is between the legs (the pair gap), never to other copper.
    CoupledPair,
    /// Copper in the courtyard of the component whose reference matches the glob
    /// (`A.intersectsCourtyard('REF')`, `A.insideCourtyard('REF')`).
    Courtyard(String),
    /// Copper in the rule area whose name matches the glob (`A.intersectsArea('NAME')`).
    Area(String),
    /// `A.Type != 'Zone'`: everything the router places (pours are not obstacles).
    NotZone,
    /// `A.Type == 'Zone'`: a pour. Its clearance shapes the pour raster only.
    Zone,
    /// `B.memberOfFootprint('REF')`: the other item is part of that component.
    OtherFootprint(String),
    /// `B.Type == 'Pad'`.
    OtherPad,
    /// `A.Parent == B.Parent`: both items belong to one footprint.
    SameParent,
    /// `A.NetName != 'GLOB'`: nets whose name does not match.
    NetNameNot(String),
    /// `B.hasNetclass('C')` / `B.NetClass == 'C'`: the other item's net is of that class
    /// (pour rules only).
    OtherClass(String),
    /// A condition on one item of the pair (`side`), for rules that test both items.
    Item(Side, ItemSpec),
    /// `B.NetName != 'NAME'`: the other item is not on that net (with pad terms, a hole
    /// ring that net may enter; `''` is copper without a net, which routing never places).
    OtherNetNot(String),
    /// No condition: everything.
    Any,
    /// Every one of these (`&&`).
    All(Vec<Selector>),
}

impl Selector {
    /// `true` if the term is about pads rather than nets.
    fn is_pad_term(&self) -> bool {
        match self {
            Selector::Footprint(_) | Selector::Pad | Selector::PadNumber(_) | Selector::ExceptFootprint(_) => true,
            Selector::All(v) => v.iter().any(Selector::is_pad_term),
            _ => false,
        }
    }

    /// `true` if the term is about courtyards: courtyard selectors, with `A.Type == 'Track'`
    /// at most.
    fn is_courtyard_term(&self) -> bool {
        match self {
            Selector::Courtyard(_) | Selector::Area(_) => true,
            Selector::All(v) => {
                v.iter().any(|s| matches!(s, Selector::Courtyard(_) | Selector::Area(_)))
                    && v.iter().all(|s| {
                        matches!(s, Selector::Courtyard(_) | Selector::Area(_) | Selector::Track | Selector::NotZone)
                    })
            }
            _ => false,
        }
    }

    /// `true` if a courtyard or rule-area selector is part of the term.
    fn has_courtyard(&self) -> bool {
        match self {
            Selector::Courtyard(_) | Selector::Area(_) => true,
            Selector::All(v) => v.iter().any(Selector::has_courtyard),
            _ => false,
        }
    }

    /// `true` if the term pairs `A` with an item of its own part (`B.memberOfFootprint` of
    /// the same footprint, or `A.Parent == B.Parent`).
    fn is_same_part(&self) -> bool {
        match self {
            Selector::SameParent => true,
            Selector::All(v) => {
                v.contains(&Selector::SameParent)
                    || v.iter().any(|a| {
                        matches!(a, Selector::Footprint(f) if v.iter().any(|b| matches!(b, Selector::OtherFootprint(g) if g == f)))
                    })
            }
            _ => false,
        }
    }

    /// `true` if `AB.isCoupledDiffPair()` is part of the term.
    fn is_coupled(&self) -> bool {
        match self {
            Selector::CoupledPair => true,
            Selector::All(v) => v.iter().any(Selector::is_coupled),
            _ => false,
        }
    }
}

/// Layers a rule is limited to (`(layer …)`).
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum LayerScope {
    /// `(layer outer)`: the top and bottom copper.
    Outer,
    /// `(layer inner)`: every copper layer but those.
    Inner,
    /// `(layer "X.Cu")`.
    Named(String),
}

/// A `min` / `opt` / `max` triple (nm).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub struct Range {
    /// `(min …)`.
    pub min: Option<Coord>,
    /// `(opt …)`.
    pub opt: Option<Coord>,
    /// `(max …)`.
    pub max: Option<Coord>,
}

impl Range {
    /// `cur` moved into the range (`opt` first if there is one).
    fn fit(self, cur: Option<Coord>) -> Option<Coord> {
        let g = self.opt.or(cur).or(self.min)?;
        let g = self.min.map_or(g, |m| g.max(m));
        Some(self.max.map_or(g, |m| g.min(m)))
    }
}

/// A constraint oxide-route applies.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Constraint {
    /// Gap between the coupled legs of a pair.
    DiffPairGap(Range),
    /// Longest uncoupled length of a pair.
    DiffPairUncoupled(Coord),
    /// Largest length difference; `within_diff_pairs` limits it to a pair's two legs.
    Skew {
        /// The limit (nm).
        max: Coord,
        /// Between the legs of each pair, not across the selected nets.
        within_diff_pairs: bool,
    },
    /// Routed length.
    Length(Range),
    /// Track width.
    TrackWidth(Range),
    /// Copper clearance (`min`).
    Clearance(Coord),
    /// Hole wall to other copper (`min`); on footprints / pads a ring around their holes.
    HoleClearance(Coord),
    /// Gap between hole walls (`min`; board-wide rules only).
    HoleToHole(Coord),
    /// Copper to board edge (`min`; board-wide rules only).
    EdgeClearance(Coord),
    /// Via pad diameter (`min`; board-wide or `A.Type == 'Via'` rules only).
    ViaDiameter(Coord),
    /// Drilled hole size (`min`; board-wide or `A.Type == 'Via'` rules only): the vias'
    /// drill (pads are the designer's).
    HoleSize(Coord),
}

/// One rule, as far as it was understood.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Rule {
    /// Rule name.
    pub name: String,
    /// Items it selects (any of).
    pub selectors: Vec<Selector>,
    /// Constraints to apply.
    pub constraints: Vec<Constraint>,
    /// Layers it is limited to (`None`: every layer).
    pub layer: Option<LayerScope>,
}

/// A clearance rule whose condition was not understood.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct UnappliedClearance {
    /// Rule name.
    pub name: String,
    /// The clearance it asks for (nm).
    pub min: Coord,
    /// Its condition.
    pub condition: String,
}

/// A parsed rules file.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct CustomRules {
    /// Rules with at least one applicable constraint, in file order.
    pub rules: Vec<Rule>,
    /// Clearance rules that could not be applied (checked against the design's class
    /// clearances when the rules are applied).
    pub unapplied_clearances: Vec<UnappliedClearance>,
    /// What was skipped, and why.
    pub warnings: Vec<Diagnostic>,
}

fn warn(out: &mut Vec<Diagnostic>, message: String) {
    out.push(Diagnostic { loc: None, message });
}

/// A length with a unit suffix (`0.305mm`, `12mil`, `0.1in`, `50um`; bare numbers are mm).
fn length(text: &str) -> Option<Coord> {
    let t = text.trim();
    let (num, per_unit) = if let Some(n) = t.strip_suffix("mm") {
        (n, 1_000_000)
    } else if let Some(n) = t.strip_suffix("um") {
        (n, 1_000)
    } else if let Some(n) = t.strip_suffix("mil") {
        (n, 25_400)
    } else if let Some(n) = t.strip_suffix("in").or_else(|| t.strip_suffix('"')) {
        (n, 25_400_000)
    } else {
        (t, 1_000_000)
    };
    parse_scaled(num.trim(), per_unit, 1)
}

fn range(c: &List<'_>) -> Range {
    let get = |k: &str| c.child(k).and_then(|l| l.atom(0)).and_then(|a| length(a.text));
    Range { min: get("min"), opt: get("opt"), max: get("max") }
}

/// The quoted argument of `name('…')`.
fn call_arg<'t>(term: &'t str, name: &str) -> Option<&'t str> {
    let rest = term.strip_prefix(name)?.trim_start().strip_prefix('(')?.trim_end().strip_suffix(')')?;
    rest.trim().strip_prefix('\'')?.strip_suffix('\'')
}

/// The quoted right-hand side of `name == '…'`.
fn eq_arg<'t>(term: &'t str, name: &str) -> Option<&'t str> {
    let rest = term.strip_prefix(name)?.trim_start().strip_prefix("==")?;
    rest.trim().strip_prefix('\'')?.strip_suffix('\'')
}

/// `NAME != 'X'` → `X`.
fn ne_arg<'t>(term: &'t str, name: &str) -> Option<&'t str> {
    let rest = term.strip_prefix(name)?.trim_start().strip_prefix("!=")?.trim();
    rest.strip_prefix('\'')?.strip_suffix('\'')
}

/// Which item of the pair a term is about.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Side {
    /// `A.*`.
    A,
    /// `B.*`.
    B,
}

/// An item condition before names are resolved (`router_core::item_rule::ItemCond`).
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ItemSpec {
    /// `X.Type == 'K'`.
    Kind(ItemKind),
    /// `X.Type != 'K'`.
    NotKind(ItemKind),
    /// `X.Pad_Type == 'SMD'`.
    Smd,
    /// `X.Pad_Number == 'GLOB'`.
    PadNumber(String),
    /// `X.Pad_Number != 'GLOB'`.
    NotPadNumber(String),
    /// `X.memberOfFootprint('GLOB')`.
    Footprint(String),
    /// `X.enclosedByArea('GLOB')`.
    Enclosed(String),
    /// `X.intersectsArea('GLOB')`.
    Intersects(String),
    /// `X.NetName == 'GLOB'`.
    NetName(String),
}

fn kind_named(s: &str) -> Option<ItemKind> {
    [("track", ItemKind::Track), ("via", ItemKind::Via), ("pad", ItemKind::Pad), ("zone", ItemKind::Zone)]
        .into_iter()
        .find(|(n, _)| s.eq_ignore_ascii_case(n))
        .map(|(_, k)| k)
}

/// Terms only rules over both items use (`A.Type == 'Via'`, `B.Type == 'Track'`,
/// `X.Pad_Type`, `X.Pad_Number !=`, `X.enclosedByArea`, `B.intersectsArea`, …).
fn item_term(t: &str) -> Option<Selector> {
    let own = |g: &str| g.to_owned();
    for (x, side) in [("A", Side::A), ("B", Side::B)] {
        let f = |name: &str| format!("{x}.{name}");
        let item = |spec| Some(Selector::Item(side, spec));
        if let Some(k) = eq_arg(t, &f("Type")).and_then(kind_named) {
            // `A.Type == 'Track' | 'Pad' | 'Zone'` and `B.Type == 'Pad'` keep their own terms.
            let legacy = match side {
                Side::A => k != ItemKind::Via,
                Side::B => k == ItemKind::Pad,
            };
            if !legacy {
                return item(ItemSpec::Kind(k));
            }
        }
        if let Some(k) = ne_arg(t, &f("Type")).and_then(kind_named) {
            if !(side == Side::A && k == ItemKind::Zone) {
                return item(ItemSpec::NotKind(k));
            }
        }
        if eq_arg(t, &f("Pad_Type")).is_some_and(|v| v.eq_ignore_ascii_case("smd")) {
            return item(ItemSpec::Smd);
        }
        if let Some(g) = ne_arg(t, &f("Pad_Number")) {
            return item(ItemSpec::NotPadNumber(own(g)));
        }
        if let Some(g) = call_arg(t, &f("enclosedByArea")) {
            return item(ItemSpec::Enclosed(own(g)));
        }
        if side == Side::B {
            if let Some(g) = eq_arg(t, "B.Pad_Number") {
                return item(ItemSpec::PadNumber(own(g)));
            }
            if let Some(g) = call_arg(t, "B.intersectsArea") {
                return item(ItemSpec::Intersects(own(g)));
            }
            if let Some(g) = call_arg(t, "B.insideArea") {
                return item(ItemSpec::Enclosed(own(g)));
            }
            if let Some(g) = eq_arg(t, "B.NetName") {
                return item(ItemSpec::NetName(own(g)));
            }
        }
    }
    None
}

/// One condition term, or `None` if it is not one this reader knows.
fn term(t: &str) -> Option<Selector> {
    let compact: String = t.chars().filter(|c| !c.is_whitespace()).collect();
    if compact == "AB.isCoupledDiffPair()" || compact == "A.isCoupledDiffPair()" {
        return Some(Selector::CoupledPair);
    }
    if let Some(s) = item_term(t) {
        return Some(s);
    }
    let own = |g: &str| g.to_owned();
    if let Some(rest) = t.strip_prefix('!') {
        return call_arg(rest.trim_start(), "B.memberOfFootprint").map(|g| Selector::ExceptFootprint(own(g)));
    }
    if eq_arg(t, "A.Type").is_some_and(|ty| ty.eq_ignore_ascii_case("track")) {
        return Some(Selector::Track);
    }
    if eq_arg(t, "A.Type").is_some_and(|ty| ty.eq_ignore_ascii_case("zone")) {
        return Some(Selector::Zone);
    }
    if eq_arg(t, "B.Type").is_some_and(|ty| ty.eq_ignore_ascii_case("pad")) {
        return Some(Selector::OtherPad);
    }
    if t.chars().filter(|c| !c.is_whitespace()).collect::<String>() == "A.Parent==B.Parent" {
        return Some(Selector::SameParent);
    }
    if let Some(g) = call_arg(t, "B.memberOfFootprint") {
        return Some(Selector::OtherFootprint(own(g)));
    }
    if let Some(g) = ne_arg(t, "B.NetName") {
        return Some(Selector::OtherNetNot(own(g)));
    }
    if let Some(g) = ne_arg(t, "A.NetName") {
        return Some(Selector::NetNameNot(own(g)));
    }
    if let Some(g) = call_arg(t, "B.hasNetclass").or_else(|| eq_arg(t, "B.NetClass")) {
        return Some(Selector::OtherClass(own(g)));
    }
    if ne_arg(t, "A.Type").is_some_and(|ty| ty.eq_ignore_ascii_case("zone")) {
        return Some(Selector::NotZone);
    }
    if let Some(g) = call_arg(t, "A.intersectsArea").or_else(|| call_arg(t, "A.insideArea")) {
        return Some(Selector::Area(own(g)));
    }
    call_arg(t, "A.inDiffPair")
        .map(|g| Selector::InDiffPair(own(g)))
        .or_else(|| eq_arg(t, "A.NetName").map(|g| Selector::NetName(own(g))))
        .or_else(|| eq_arg(t, "A.NetClass").map(|g| Selector::NetClass(own(g))))
        .or_else(|| call_arg(t, "A.hasNetclass").map(|g| Selector::NetClass(own(g))))
        .or_else(|| call_arg(t, "A.memberOfFootprint").map(|g| Selector::Footprint(own(g))))
        .or_else(|| eq_arg(t, "A.Type").filter(|ty| ty.eq_ignore_ascii_case("pad")).map(|_| Selector::Pad))
        .or_else(|| eq_arg(t, "A.Pad_Number").map(|g| Selector::PadNumber(own(g))))
        .or_else(|| {
            [
                "A.intersectsCourtyard",
                "A.insideCourtyard",
                "A.intersectsFrontCourtyard",
                "A.insideFrontCourtyard",
                "A.intersectsBackCourtyard",
                "A.insideBackCourtyard",
            ]
            .iter()
            .find_map(|f| call_arg(t, f))
            .map(|g| Selector::Courtyard(own(g)))
        })
}

/// A condition, in disjunctive normal form: any of (all of terms).
type Dnf = Vec<Vec<Selector>>;

/// Largest DNF expansion kept (`(a || b) && (c || d) && …` grows as a product).
const MAX_DNF: usize = 256;

/// A tiny recursive-descent parser for `||`, `&&` and parentheses over terms.
struct CondParser<'s> {
    s: &'s str,
    i: usize,
}

impl<'s> CondParser<'s> {
    fn rest(&self) -> &'s str {
        &self.s[self.i..]
    }

    fn skip_ws(&mut self) {
        let r = self.rest();
        self.i += r.len() - r.trim_start().len();
    }

    fn eat(&mut self, tok: &str) -> bool {
        self.skip_ws();
        if self.rest().starts_with(tok) {
            self.i += tok.len();
            true
        } else {
            false
        }
    }

    fn or(&mut self) -> Option<Dnf> {
        let mut out = self.and()?;
        while self.eat("||") {
            out.extend(self.and()?);
            if out.len() > MAX_DNF {
                return None;
            }
        }
        Some(out)
    }

    fn and(&mut self) -> Option<Dnf> {
        let mut out = self.atom()?;
        while self.eat("&&") {
            let rhs = self.atom()?;
            if out.len() * rhs.len() > MAX_DNF {
                return None;
            }
            out = out
                .iter()
                .flat_map(|l| rhs.iter().map(move |r| l.iter().chain(r).cloned().collect::<Vec<_>>()))
                .collect();
        }
        Some(out)
    }

    fn atom(&mut self) -> Option<Dnf> {
        if self.eat("(") {
            let e = self.or()?;
            return self.eat(")").then_some(e);
        }
        self.skip_ws();
        // A term runs to the next top-level `&&` / `||` or an unmatched `)`.
        let r = self.rest();
        let (mut depth, mut quoted, mut end) = (0usize, false, r.len());
        for (k, c) in r.char_indices() {
            match c {
                '\'' => quoted = !quoted,
                _ if quoted => {}
                '(' => depth += 1,
                ')' if depth == 0 => {
                    end = k;
                    break;
                }
                ')' => depth -= 1,
                '&' | '|' if depth == 0 && (r[k..].starts_with("&&") || r[k..].starts_with("||")) => {
                    end = k;
                    break;
                }
                _ => {}
            }
        }
        let t = term(r[..end].trim())?;
        self.i += end;
        Some(vec![vec![t]])
    }
}

/// The selectors of a condition, or `None` if it says anything this reader does not know.
fn selectors(condition: &str) -> Option<Vec<Selector>> {
    let mut p = CondParser { s: condition, i: 0 };
    let dnf = p.or()?;
    p.skip_ws();
    if !p.rest().is_empty() {
        return None;
    }
    Some(
        dnf.into_iter()
            .map(|mut conj| if conj.len() == 1 { conj.pop().expect("one term") } else { Selector::All(conj) })
            .collect(),
    )
}

/// Parses `.kicad_dru` text. A file that is not a list of s-expressions yields one warning
/// and no rules.
pub fn parse_custom_rules(src: &str) -> CustomRules {
    let mut out = CustomRules::default();
    // Comment lines start with `#`; the file is a sequence of top-level lists.
    let body: String =
        src.lines().map(|l| if l.trim_start().starts_with('#') { "" } else { l }).collect::<Vec<_>>().join("\n");
    let wrapped = format!("(kicad_dru\n{body}\n)");
    let root = match sexpr::parse_kicad(&wrapped) {
        Ok(r) => r,
        Err(e) => {
            warn(&mut out.warnings, format!("cannot parse .kicad_dru ({e}): custom rules ignored"));
            return out;
        }
    };
    for rule in root.children("rule") {
        let name = rule.atom(0).map_or("?", |a| a.text).to_owned();
        let mut constraints = Vec::new();
        let mut skipped: Vec<&str> = Vec::new();
        for c in rule.children("constraint") {
            let kind = c.atom(0).map_or("", |a| a.text);
            let r = range(c);
            let parsed = match kind {
                "diff_pair_gap" if r != Range::default() => Some(Constraint::DiffPairGap(r)),
                "diff_pair_uncoupled" => r.max.map(Constraint::DiffPairUncoupled),
                "skew" => r.max.map(|max| Constraint::Skew {
                    max,
                    within_diff_pairs: c.lists().any(|l| l.head() == "within_diff_pairs"),
                }),
                "length" if r != Range::default() => Some(Constraint::Length(r)),
                "track_width" if r != Range::default() => Some(Constraint::TrackWidth(r)),
                "clearance" => r.min.map(Constraint::Clearance),
                "hole_to_hole" => r.min.map(Constraint::HoleToHole),
                "hole_clearance" => r.min.map(Constraint::HoleClearance),
                "edge_clearance" => r.min.map(Constraint::EdgeClearance),
                "via_diameter" => r.min.map(Constraint::ViaDiameter),
                "hole_size" => r.min.map(Constraint::HoleSize),
                _ => None,
            };
            match parsed {
                Some(p) => constraints.push(p),
                None => skipped.push(kind),
            }
        }
        if !skipped.is_empty() {
            warn(
                &mut out.warnings,
                format!("custom rule `{name}`: constraint(s) {} not applied (not supported)", skipped.join(", ")),
            );
        }
        if constraints.is_empty() {
            continue;
        }
        let layer = rule.child("layer").and_then(|l| l.atom(0)).map(|a| match a.text {
            "outer" => LayerScope::Outer,
            "inner" => LayerScope::Inner,
            other => LayerScope::Named(other.to_owned()),
        });
        let condition = rule.child("condition").and_then(|c| c.atom(0)).map(|a| a.text);
        // Via size rules on every via read like board-wide ones.
        let vias_only = condition.is_some_and(|c| c.replace(' ', "").replace('"', "'") == "A.Type=='Via'");
        if vias_only && constraints.iter().all(|c| matches!(c, Constraint::ViaDiameter(_) | Constraint::HoleSize(_))) {
            out.rules.push(Rule { name, selectors: vec![Selector::Any], constraints, layer });
            continue;
        }
        match condition.map(selectors) {
            Some(Some(selectors)) => out.rules.push(Rule { name, selectors, constraints, layer }),
            Some(None) => {
                for c in &constraints {
                    if let Constraint::Clearance(min) = *c {
                        out.unapplied_clearances.push(UnappliedClearance {
                            name: name.clone(),
                            min,
                            condition: condition.unwrap_or_default().to_owned(),
                        });
                    }
                }
                warn(&mut out.warnings, format!("custom rule `{name}`: condition not understood, rule not applied"));
            }
            // KiCad applies a rule without a condition to everything.
            None => out.rules.push(Rule { name, selectors: vec![Selector::Any], constraints, layer }),
        }
    }
    out
}

/// Per-layer constraints, keyed by layer index (`None`: the class default too).
type PerLayer<T> = BTreeMap<Option<u8>, T>;

/// Pair limits collected from the rules that select a pair.
#[derive(Clone, Debug, Default, PartialEq, Eq, Hash)]
struct PairLimits {
    gap: PerLayer<Range>,
    legs: Option<Coord>,
    uncoupled: Option<Coord>,
    skew: Option<Coord>,
}

/// Net limits collected from the rules that select a net.
#[derive(Clone, Debug, Default, PartialEq, Eq, Hash)]
struct NetLimits {
    width: PerLayer<Range>,
    clearance: PerLayer<Coord>,
}

/// A copy of `base` under a free `<stem>+rules[k]` name (stem: `base` without any
/// `+rules…` suffix), edited by `edit`; `base` itself if the edit changes nothing.
fn derive_class(board: &mut Board, base: NetClassId, edit: impl FnOnce(&mut NetClass)) -> NetClassId {
    let mut class = board.rules.class(base).clone();
    edit(&mut class);
    if &class == board.rules.class(base) {
        return base;
    }
    let stem = format!("{}+rules", class.name.split("+rules").next().unwrap_or(&class.name));
    class.name = (1..)
        .map(|k| if k == 1 { stem.clone() } else { format!("{stem}{k}") })
        .find(|n| board.rules.class_by_name(n).is_none())
        .expect("a free class name");
    board.rules.add_class(class)
}

/// Writes per-layer values into `class` with `set(rule, value)` on layers `0..n_layers`.
/// The `None` key is the class default: it also goes to layers that already have their
/// own rule; keyed layers (scoped rules) then win where both exist.
fn set_per_layer<T: Copy>(
    class: &mut NetClass,
    values: &PerLayer<T>,
    n_layers: usize,
    set: impl Fn(&mut router_core::rules::LayerRule, T),
) {
    if let Some(&v) = values.get(&None) {
        set(&mut class.default_rule, v);
        for l in (0..n_layers).map(|l| LayerId(l as u8)) {
            if let Some(mut r) = class.layer_override(l) {
                set(&mut r, v);
                class.set_layer_rule(l, r);
            }
        }
    }
    for (&l, &v) in values {
        let Some(l) = l else { continue };
        let mut r = class.rule(LayerId(l));
        set(&mut r, v);
        class.set_layer_rule(LayerId(l), r);
    }
}

/// One term as a condition on one item of the pair, names resolved against `board`;
/// `None` for terms a two-item rule cannot use.
fn item_cond(board: &Board, t: &Selector) -> Option<(Side, ItemCond)> {
    let comps = |g: &str| board.components().filter(|(_, c)| glob_match(g, &c.refdes)).map(|(id, _)| id).collect();
    let nets = |g: &str| board.nets().filter(|(_, n)| glob_match(g, &n.name)).map(|(id, _)| id).collect();
    let class_nets =
        |c: &str| board.nets().filter(|(_, n)| board.rules.class(n.class).name == c).map(|(id, _)| id).collect();
    Some(match t {
        Selector::Item(side, spec) => (
            *side,
            match spec {
                ItemSpec::Kind(k) => ItemCond::Kind(*k),
                ItemSpec::NotKind(k) => ItemCond::NotKind(*k),
                ItemSpec::Smd => ItemCond::SmdPad,
                ItemSpec::PadNumber(g) => ItemCond::PadNumber(g.clone()),
                ItemSpec::NotPadNumber(g) => ItemCond::NotPadNumber(g.clone()),
                ItemSpec::Footprint(g) => ItemCond::Footprint(comps(g)),
                ItemSpec::Enclosed(g) => ItemCond::EnclosedBy(g.clone()),
                ItemSpec::Intersects(g) => ItemCond::Intersects(g.clone()),
                ItemSpec::NetName(g) => ItemCond::Nets(nets(g)),
            },
        ),
        Selector::Pad => (Side::A, ItemCond::Kind(ItemKind::Pad)),
        Selector::Track => (Side::A, ItemCond::Kind(ItemKind::Track)),
        Selector::Zone => (Side::A, ItemCond::Kind(ItemKind::Zone)),
        Selector::NotZone => (Side::A, ItemCond::NotKind(ItemKind::Zone)),
        Selector::Footprint(g) => (Side::A, ItemCond::Footprint(comps(g))),
        Selector::PadNumber(g) => (Side::A, ItemCond::PadNumber(g.clone())),
        Selector::Area(g) => (Side::A, ItemCond::Intersects(g.clone())),
        Selector::NetName(g) => (Side::A, ItemCond::Nets(nets(g))),
        Selector::NetNameNot(g) => (Side::A, ItemCond::NotNets(nets(g))),
        Selector::NetClass(c) => (Side::A, ItemCond::Nets(class_nets(c))),
        Selector::OtherFootprint(g) => (Side::B, ItemCond::Footprint(comps(g))),
        Selector::OtherPad => (Side::B, ItemCond::Kind(ItemKind::Pad)),
        Selector::OtherNetNot(g) => (Side::B, ItemCond::NotNets(nets(g))),
        Selector::OtherClass(c) => (Side::B, ItemCond::Nets(class_nets(c))),
        _ => return None,
    })
}

/// Largest inferred width on any layer, as a multiple of the outer width (an inner layer
/// of the same copper needs about 2.6 times; past this the current belongs in a pour).
const INFERRED_WIDTH_CAP: Coord = 3;

/// Applies the rules to `board` (differential pairs are inferred from net names first, as
/// KiCad does). Returns what could not be applied.
pub fn apply_custom_rules(board: &mut Board, rules: &CustomRules) -> Vec<Diagnostic> {
    apply_custom_rules_with(board, rules, false)
}

/// [`apply_custom_rules`]; with `infer_current`, a net whose width rules cover only the
/// outer layers gets the current its outer width carries (IPC-2221, the layer's copper,
/// `current::DEFAULT_RISE_C`), so every other routable layer is drawn wide enough too.
///
/// Each rule is applied by the function for its kind (same-part pad spacing, pours, rules
/// over two items, courtyards and rule areas, pads, nets); widths, clearances and pair
/// limits are collected and become derived classes once every rule is read.
pub fn apply_custom_rules_with(board: &mut Board, rules: &CustomRules, infer_current: bool) -> Vec<Diagnostic> {
    let mut warnings = Vec::new();
    let class_max = board.rules.max_clearance();
    warn_unapplied_clearances(rules, class_max, &mut warnings);
    if rules.rules.is_empty() {
        return warnings;
    }
    board.infer_diff_pairs();
    let signal: Vec<LayerId> = {
        let st = board.stackup();
        st.ids().filter(|&l| st.layer(l).kind == LayerKind::Signal).collect()
    };
    let fastest = signal.iter().map(|&l| board.stackup().layer(l).ps_per_mm()).fold(f64::INFINITY, f64::min);
    let env = Facts { n_layers: board.stackup().len(), signal, class_max, fastest };
    let design = Design::new(board);
    let mut acc = Collected::default();
    for rule in &rules.rules {
        let Some((scope, keys)) = rule_scope(board, rule, env.n_layers, &mut warnings) else { continue };
        if rule.mentions(&|s| matches!(s, Selector::SameParent)) {
            apply_same_part_rule(board, rule, scope, &mut warnings);
        } else if rule.mentions(&|s| matches!(s, Selector::Zone)) {
            apply_pour_rule(board, rule, scope, &design, &mut warnings);
        } else if rule.mentions(&|s| matches!(s, Selector::Item(..))) {
            apply_item_pair_rule(board, rule, scope, &mut warnings);
        } else if rule.selectors.iter().any(Selector::has_courtyard) {
            apply_courtyard_rule(board, rule, scope, &env, &mut warnings);
        } else if rule.selectors.iter().any(Selector::is_pad_term) {
            apply_pad_rule(board, rule, scope, &design, &mut acc, &mut warnings);
        } else {
            apply_net_rule(board, rule, &keys, &design, &env, &mut acc, &mut warnings);
        }
    }
    derive_net_classes(board, &acc, &env, infer_current, &mut warnings);
    derive_pair_classes(board, &acc, &env, &mut warnings);
    add_pad_rings(board, acc.rings, &mut warnings);
    extend_pour_classes(board);
    warnings
}

/// Net names and classes as the design gives them: rules select on these, not on the
/// classes derived from them.
struct Design {
    nets: Vec<NetId>,
    info: HashMap<NetId, (String, String)>,
}

impl Design {
    fn new(board: &Board) -> Design {
        let info: HashMap<NetId, (String, String)> =
            board.nets().map(|(id, n)| (id, (n.name.clone(), board.rules.class(n.class).name.clone()))).collect();
        Design { nets: board.nets().map(|(id, _)| id).collect(), info }
    }

    /// Whether net `id` meets selector `s`.
    fn net_match(&self, board: &Board, s: &Selector, id: NetId) -> bool {
        fn go(board: &Board, s: &Selector, id: NetId, name: &str, class: &str) -> bool {
            match s {
                Selector::InDiffPair(g) => board.diff_pair_of(id).is_some() && glob_match(g, name),
                Selector::NetName(g) => glob_match(g, name),
                Selector::NetNameNot(g) => !glob_match(g, name),
                Selector::NetClass(c) => c == class,
                Selector::CoupledPair => board.diff_pair_of(id).is_some(),
                Selector::Track | Selector::NotZone | Selector::Any => true,
                Selector::All(v) => v.iter().all(|s| go(board, s, id, name, class)),
                Selector::Courtyard(_)
                | Selector::Area(_)
                | Selector::Zone
                | Selector::OtherFootprint(_)
                | Selector::OtherPad
                | Selector::SameParent
                | Selector::OtherNetNot(_)
                | Selector::OtherClass(_)
                | Selector::Item(..) => false,
                Selector::Footprint(_) | Selector::Pad | Selector::PadNumber(_) | Selector::ExceptFootprint(_) => false,
            }
        }
        let (name, class) = &self.info[&id];
        go(board, s, id, name, class)
    }

    /// Whether pad `pad` meets selector `s` (net terms are asked of its net).
    fn pad_match(&self, board: &Board, s: &Selector, pad: PadId) -> bool {
        fn go(board: &Board, s: &Selector, pad: PadId, net: &dyn Fn(&Selector) -> bool) -> bool {
            let p = board.pad(pad);
            match s {
                Selector::Footprint(g) => glob_match(g, &board.component(p.component).refdes),
                Selector::Pad => true,
                Selector::PadNumber(g) => glob_match(g, &p.pin),
                Selector::ExceptFootprint(_) | Selector::NotZone | Selector::Any | Selector::OtherNetNot(_) => true,
                // `A.NetName == ''`: a pad without a net.
                Selector::NetName(g) if g.is_empty() => p.net.is_none(),
                Selector::Track
                | Selector::Courtyard(_)
                | Selector::Area(_)
                | Selector::Zone
                | Selector::OtherFootprint(_)
                | Selector::OtherPad
                | Selector::SameParent => false,
                Selector::All(v) => v.iter().all(|s| go(board, s, pad, net)),
                other => net(other),
            }
        }
        let net = board.pad(pad).net;
        go(board, s, pad, &|t| net.is_some_and(|n| self.net_match(board, t, n)))
    }
}

/// A plain hole of footprint `refdes` (KiCad selects it as an NPTH pad).
fn hole_match(s: &Selector, refdes: &str) -> bool {
    match s {
        Selector::Footprint(g) => glob_match(g, refdes),
        // A plain hole has no net.
        Selector::Pad | Selector::NotZone | Selector::Any | Selector::OtherNetNot(_) => true,
        Selector::NetName(g) => g.is_empty(),
        Selector::ExceptFootprint(g) => !glob_match(g, refdes),
        Selector::All(v) => v.iter().all(|t| hole_match(t, refdes)),
        _ => false,
    }
}

/// What the rules collect for the classes derived once every rule is read.
#[derive(Default)]
struct Collected {
    pairs: HashMap<DiffPairId, PairLimits>,
    pair_order: Vec<DiffPairId>,
    nets: HashMap<NetId, NetLimits>,
    net_order: Vec<NetId>,
    /// Pad clearance rings: (pad, layer) → (clearance, rule).
    rings: BTreeMap<(PadId, u8), (Coord, String)>,
}

impl Collected {
    /// Pair `p`'s limits (in first-seen order).
    fn pair(&mut self, p: DiffPairId) -> &mut PairLimits {
        if !self.pair_order.contains(&p) {
            self.pair_order.push(p);
        }
        self.pairs.entry(p).or_default()
    }

    /// Net `n`'s limits (in first-seen order).
    fn net(&mut self, n: NetId) -> &mut NetLimits {
        if !self.net_order.contains(&n) {
            self.net_order.push(n);
        }
        self.nets.entry(n).or_default()
    }
}

/// Board facts every rule reads.
struct Facts {
    n_layers: usize,
    signal: Vec<LayerId>,
    /// The largest class clearance before any rule applied.
    class_max: Coord,
    /// ps/mm of the fastest signal layer (infinite with none).
    fastest: f64,
}

impl Rule {
    /// Whether a term of the rule, or of one of its conjunctions, meets `f`.
    fn mentions(&self, f: &dyn Fn(&Selector) -> bool) -> bool {
        self.selectors.iter().any(|s| f(s) || matches!(s, Selector::All(v) if v.iter().any(f)))
    }
}

/// Clearance rules not understood: loud when they ask for more than any class gives.
fn warn_unapplied_clearances(rules: &CustomRules, class_max: Coord, warnings: &mut Vec<Diagnostic>) {
    for u in &rules.unapplied_clearances {
        if u.min > class_max {
            warn(
                warnings,
                format!(
                    "UNENFORCED CLEARANCE: custom rule `{}` asks for {} mm (more than any net class's {} mm) \
                 under a condition not understood ({}); the router will not keep it",
                    u.name,
                    u.min as f64 / 1e6,
                    class_max as f64 / 1e6,
                    u.condition
                ),
            );
        }
    }
}

/// The layers `rule` is limited to (`None`: all) and the per-layer keys it writes;
/// `None` (with a warning) when its layer is not understood.
fn rule_scope(
    board: &Board,
    rule: &Rule,
    n_layers: usize,
    warnings: &mut Vec<Diagnostic>,
) -> Option<(Option<LayerSet>, Vec<Option<u8>>)> {
    let st = board.stackup();
    let scope: Option<LayerSet> = match &rule.layer {
        None => None,
        Some(LayerScope::Outer) => Some(LayerSet::single(st.top()).union(LayerSet::single(st.bottom()))),
        Some(LayerScope::Inner) => {
            let mut s = st.all();
            s.remove(st.top());
            s.remove(st.bottom());
            Some(s)
        }
        Some(LayerScope::Named(n)) => match st.by_name(n) {
            Some(l) => Some(LayerSet::single(l)),
            None => {
                warn(warnings, format!("custom rule `{}`: layer `{n}` not understood, rule not applied", rule.name));
                return None;
            }
        },
    };
    let keys: Vec<Option<u8>> = match scope {
        None => vec![None],
        Some(s) => s.iter().filter(|l| l.idx() < n_layers).map(|l| Some(l.0)).collect(),
    };
    Some((scope, keys))
}

/// Rules between pads of one footprint: the land pattern's own spacing (DRC only).
fn apply_same_part_rule(board: &mut Board, rule: &Rule, scope: Option<LayerSet>, warnings: &mut Vec<Diagnostic>) {
    let simple = rule.selectors.iter().all(|s| match s {
        Selector::All(v) => v.iter().all(|t| matches!(t, Selector::Pad | Selector::OtherPad | Selector::SameParent)),
        _ => matches!(s, Selector::SameParent),
    });
    match rule.constraints.iter().find_map(|c| if let Constraint::Clearance(v) = *c { Some(v) } else { None }) {
        Some(v) if simple && scope.is_none() => board.rules.same_part_pad_clearance = Some(v),
        _ => warn(warnings, format!("custom rule `{}`: condition not understood, rule not applied", rule.name)),
    }
}

/// Rules on pours: the clearance a pour keeps (connectivity raster only; pours are never
/// obstacles).
fn apply_pour_rule(
    board: &mut Board,
    rule: &Rule,
    scope: Option<LayerSet>,
    design: &Design,
    warnings: &mut Vec<Diagnostic>,
) {
    let Some(cl) = rule.constraints.iter().find_map(|c| if let Constraint::Clearance(v) = *c { Some(v) } else { None })
    else {
        warn(warnings, format!("custom rule `{}`: only clearance applies to pours", rule.name));
        return;
    };
    for conj in &rule.selectors {
        let terms: Vec<&Selector> = match conj {
            Selector::All(v) => v.iter().collect(),
            t => vec![t],
        };
        let mut zone_nets: Option<Vec<NetId>> = None;
        let mut comps: Option<Vec<router_core::ids::ComponentId>> = None;
        let mut item_classes: Option<Vec<NetClassId>> = None;
        let mut other: Vec<ItemCond> = Vec::new();
        let mut ok = terms.iter().any(|t| matches!(t, Selector::Zone));
        for t in &terms {
            match t {
                Selector::Zone => {}
                // Conditions on the item the pour keeps away from.
                Selector::Item(Side::B, _) | Selector::OtherPad => match item_cond(board, t) {
                    Some((_, c)) => other.push(c),
                    None => ok = false,
                },
                Selector::OtherClass(c) => {
                    let ids: Vec<NetClassId> =
                        board.rules.classes().filter(|(_, k)| &k.name == c).map(|(id, _)| id).collect();
                    if ids.is_empty() {
                        warn(warnings, format!("custom rule `{}`: no net class `{c}`", rule.name));
                    }
                    item_classes.get_or_insert_with(Vec::new).extend(ids);
                }
                Selector::NetName(_) | Selector::NetNameNot(_) | Selector::NetClass(_) => {
                    let ids: Vec<NetId> =
                        design.nets.iter().copied().filter(|&id| design.net_match(board, t, id)).collect();
                    zone_nets =
                        Some(zone_nets.map_or(ids.clone(), |n| n.into_iter().filter(|x| ids.contains(x)).collect()));
                }
                Selector::OtherFootprint(g) => {
                    let ids: Vec<_> =
                        board.components().filter(|(_, c)| glob_match(g, &c.refdes)).map(|(id, _)| id).collect();
                    comps = Some(ids);
                }
                _ => ok = false,
            }
        }
        if !ok {
            warn(warnings, format!("custom rule `{}`: condition not understood, rule not applied", rule.name));
            continue;
        }
        board.rules.pour_clearances.push(router_core::rules::PourClearance {
            zone_nets,
            components: comps,
            layers: scope,
            item_classes,
            item_conds: (!other.is_empty()).then(|| vec![other]),
            clearance: cl,
        });
    }
}

/// Rules over both items (`B.Type`, `X.enclosedByArea`, `X.Pad_Type`, …): a pair rule DRC
/// applies (the router keeps the class clearances).
fn apply_item_pair_rule(board: &mut Board, rule: &Rule, scope: Option<LayerSet>, warnings: &mut Vec<Diagnostic>) {
    let Some(cl) = rule.constraints.iter().find_map(|c| if let Constraint::Clearance(v) = *c { Some(v) } else { None })
    else {
        warn(warnings, format!("custom rule `{}`: only clearance applies between two items", rule.name));
        return;
    };
    let alternatives: Option<Vec<(Vec<ItemCond>, Vec<ItemCond>)>> = rule
        .selectors
        .iter()
        .map(|conj| {
            let terms: Vec<&Selector> = match conj {
                Selector::All(v) => v.iter().collect(),
                t => vec![t],
            };
            let (mut a, mut b) = (Vec::new(), Vec::new());
            for t in terms {
                match item_cond(board, t)? {
                    (Side::A, c) => a.push(c),
                    (Side::B, c) => b.push(c),
                }
            }
            Some((a, b))
        })
        .collect();
    let Some(alternatives) = alternatives else {
        warn(warnings, format!("custom rule `{}`: condition not understood, rule not applied", rule.name));
        return;
    };
    if rule.constraints.len() > 1 {
        warn(warnings, format!("custom rule `{}`: only clearance applies between two items", rule.name));
    }
    let widest = board.rules.classes().map(|(_, c)| c.max_clearance()).max().unwrap_or(0);
    if cl > widest {
        warn(
            warnings,
            format!(
                "UNENFORCED CLEARANCE: custom rule `{}` asks {:.3} mm between two items; DRC checks it, the router does not keep it",
                rule.name,
                cl as f64 / 1e6
            ),
        );
    }
    board.rules.pair_rules.push(PairRule { name: rule.name.clone(), layers: scope, alternatives, clearance: cl });
}

/// Courtyard / rule-area rules: neck-down regions.
fn apply_courtyard_rule(
    board: &mut Board,
    rule: &Rule,
    scope: Option<LayerSet>,
    env: &Facts,
    warnings: &mut Vec<Diagnostic>,
) {
    if !rule.selectors.iter().all(Selector::is_courtyard_term) {
        warn(
            warnings,
            format!("custom rule `{}`: courtyards mixed with other conditions, rule not applied", rule.name),
        );
        return;
    }
    fn globs<'a>(s: &'a Selector, cy: &mut Vec<&'a str>, ar: &mut Vec<&'a str>) {
        match s {
            Selector::Courtyard(g) => cy.push(g),
            Selector::Area(g) => ar.push(g),
            Selector::All(v) => v.iter().for_each(|s| globs(s, cy, ar)),
            _ => {}
        }
    }
    let (mut pats, mut area_pats) = (Vec::new(), Vec::new());
    rule.selectors.iter().for_each(|s| globs(s, &mut pats, &mut area_pats));
    let comps: Vec<_> = board
        .components()
        .filter(|(_, c)| c.courtyard.is_some() && pats.iter().any(|g| glob_match(g, &c.refdes)))
        .map(|(id, _)| id)
        .collect();
    let areas: Vec<router_core::Polygon> = board
        .rule_areas
        .iter()
        .filter(|a| area_pats.iter().any(|g| glob_match(g, &a.name)))
        .map(|a| a.outline.clone())
        .collect();
    if !area_pats.is_empty() {
        // An area clearance above every class's is an isolation rule, not a neck-down.
        let wide = rule.constraints.iter().any(|c| matches!(*c, Constraint::Clearance(cl) if cl > env.class_max));
        if wide {
            warn(
                warnings,
                format!(
                    "UNENFORCED CLEARANCE: custom rule `{}` asks for more than any net class's {} mm \
                     in a rule area; the router will not keep it",
                    rule.name,
                    env.class_max as f64 / 1e6
                ),
            );
            return;
        }
    }
    if comps.is_empty() && areas.is_empty() {
        warn(warnings, format!("custom rule `{}` selects no component with a courtyard and no rule area", rule.name));
        return;
    }
    // This rule's own values: a width-only rule relaxes no clearance and a
    // clearance-only rule narrows nothing.
    let (mut width, mut clearance) = (None::<Coord>, None::<Coord>);
    for c in &rule.constraints {
        match *c {
            Constraint::TrackWidth(r) => {
                if let Some(w) = r.opt.or(r.min) {
                    width = Some(width.map_or(w, |e| e.min(w)));
                }
            }
            Constraint::Clearance(cl) => clearance = Some(clearance.map_or(cl, |e| e.min(cl))),
            _ => warn(
                warnings,
                format!("custom rule `{}`: only track_width and clearance apply in courtyards", rule.name),
            ),
        }
    }
    if width.is_none() && clearance.is_none() {
        return;
    }
    let outlines =
        comps.iter().filter_map(|&id| board.component(id).courtyard.clone()).chain(areas).collect::<Vec<_>>();
    for outline in outlines {
        let region = NeckRegion { name: rule.name.clone(), outline, width, clearance, layers: scope };
        if !board.neck_regions.contains(&region) {
            board.neck_regions.push(region);
        }
    }
}

/// Pad rules: hole clearance rings go on the board at once; clearance rings around the
/// selected pads are collected (made at the end, against the derived classes).
fn apply_pad_rule(
    board: &mut Board,
    rule: &Rule,
    scope: Option<LayerSet>,
    design: &Design,
    acc: &mut Collected,
    warnings: &mut Vec<Diagnostic>,
) {
    if !rule.selectors.iter().all(Selector::is_pad_term) {
        warn(warnings, format!("custom rule `{}`: mixes pad and net conditions, rule not applied", rule.name));
        return;
    }
    let pads: Vec<PadId> = board
        .pads()
        .map(|(id, _)| id)
        .filter(|&id| rule.selectors.iter().any(|s| design.pad_match(board, s, id)))
        .collect();
    let holes: Vec<usize> = (0..board.plain_holes.len())
        .filter(|&k| rule.selectors.iter().any(|s| hole_match(s, &board.plain_holes[k].refdes)))
        .collect();
    // Between pads of one part (`B` of the same footprint, or the same parent): a
    // relaxation of what DRC already exempts there.
    let same_part = rule.selectors.iter().all(Selector::is_same_part);
    if rule.constraints.iter().all(|c| matches!(c, Constraint::HoleClearance(_))) && same_part {
        return;
    }
    if pads.is_empty() && holes.is_empty() {
        warn(warnings, format!("custom rule `{}` selects no pad", rule.name));
        return;
    }
    for c in &rule.constraints {
        match *c {
            Constraint::HoleClearance(min) => add_hole_rings(board, rule, scope, min, &pads, &holes, warnings),
            Constraint::Clearance(min) => {
                for &p in &pads {
                    for l in board.pad(p).layers.iter() {
                        if scope.is_none_or(|s| s.contains(l)) {
                            acc.rings.insert((p, l.0), (min, rule.name.clone()));
                        }
                    }
                }
            }
            _ => warn(warnings, format!("custom rule `{}`: only clearance is applied to pads", rule.name)),
        }
    }
}

/// A hole clearance of `min` around the drilled `pads` and plain `holes`: a ring keepout
/// per hole that only its own net (or the one the rule excludes) may enter.
fn add_hole_rings(
    board: &mut Board,
    rule: &Rule,
    scope: Option<LayerSet>,
    min: Coord,
    pads: &[PadId],
    holes: &[usize],
    warnings: &mut Vec<Diagnostic>,
) {
    if min <= board.rules.limits.min_hole_clearance {
        return;
    }
    let all = board.stackup().all();
    let on = |set: LayerSet| -> LayerSet {
        let mut out = LayerSet::EMPTY;
        for l in set.iter().filter(|&l| scope.is_none_or(|s| s.contains(l))) {
            out.insert(l);
        }
        out
    };
    // `B.NetName != 'X'`: net X may enter the ring (one net at most; with
    // more, none is exempt, the safe side).
    fn exempt_names(s: &Selector, out: &mut Vec<String>) {
        match s {
            Selector::OtherNetNot(g) if !g.is_empty() => out.push(g.clone()),
            Selector::All(v) => v.iter().for_each(|t| exempt_names(t, out)),
            _ => {}
        }
    }
    let mut names = Vec::new();
    rule.selectors.iter().for_each(|t| exempt_names(t, &mut names));
    names.sort();
    names.dedup();
    let exempt = match names.as_slice() {
        [] => None,
        [one] => {
            let id = board.net_by_name(one);
            if id.is_none() {
                warn(warnings, format!("custom rule `{}`: no net `{one}`", rule.name));
            }
            id
        }
        _ => {
            warn(warnings, format!("custom rule `{}`: only one excluded net is honoured; none is exempt", rule.name));
            None
        }
    };
    let mut rings_here = Vec::new();
    for &p in pads {
        let pad = board.pad(p);
        let Some(d) = pad.drill.filter(|&d| d > 0) else { continue };
        let name = format!("{}: {}-{}", rule.name, board.component(pad.component).refdes, pad.pin);
        rings_here.push((name, pad.position, d, on(pad.layers), pad.net.or(exempt)));
    }
    for &k in holes {
        let h = &board.plain_holes[k];
        rings_here.push((format!("{}: {} hole", rule.name, h.refdes), h.at, h.drill, on(all), exempt));
    }
    for (name, at, drill, layers, net) in rings_here.into_iter().filter(|r| !r.3.is_empty()) {
        let k = Keepout {
            name: Some(name),
            shape: router_core::Shape::circle(at, drill / 2 + min),
            layers,
            kind: KeepoutKind::All,
            holes: Vec::new(),
            net,
        };
        if let Err(e) = board.add_keepout(k) {
            warn(warnings, format!("custom rule `{}`: {e}", rule.name));
        }
    }
}

/// Net rules: board-wide hole / edge / via limits, match groups and length windows go on
/// the board at once; widths, clearances and pair limits are collected into `acc`.
fn apply_net_rule(
    board: &mut Board,
    rule: &Rule,
    keys: &[Option<u8>],
    design: &Design,
    env: &Facts,
    acc: &mut Collected,
    warnings: &mut Vec<Diagnostic>,
) {
    let hit: Vec<NetId> = design
        .nets
        .iter()
        .copied()
        .filter(|&id| rule.selectors.iter().any(|s| design.net_match(board, s, id)))
        .collect();
    if hit.is_empty() {
        warn(warnings, format!("custom rule `{}` selects no net", rule.name));
        return;
    }
    let mut pairs: Vec<DiffPairId> = hit.iter().filter_map(|&n| board.diff_pair_of(n)).collect();
    pairs.dedup();
    let sel = NetSel { hit: &hit, pairs: &pairs, keys };
    for c in &rule.constraints {
        if !board_limit(board, rule, c, &pairs, acc, warnings) {
            net_constraint(board, rule, c, &sel, env, acc, warnings);
        }
    }
}

/// The nets a net rule selected, their pairs and the layer keys it applies to.
struct NetSel<'a> {
    hit: &'a [NetId],
    pairs: &'a [DiffPairId],
    keys: &'a [Option<u8>],
}

/// A constraint of a net rule that is not per net: a pair's leg-to-leg clearance
/// (`AB.isCoupledDiffPair()`), a board-wide clearance (left to the classes), and the
/// board-wide hole / edge / via limits, which raise the board's limits at once. `false`:
/// a per-net constraint, for [`net_constraint`].
fn board_limit(
    board: &mut Board,
    rule: &Rule,
    c: &Constraint,
    pairs: &[DiffPairId],
    acc: &mut Collected,
    warnings: &mut Vec<Diagnostic>,
) -> bool {
    let board_wide = rule.selectors == [Selector::Any];
    let coupled = rule.selectors.iter().any(Selector::is_coupled);
    match *c {
        // A clearance between the legs of one pair (`NetClass::diff_pair_clearance`);
        // it must not lower the pair nets' clearance to everything else.
        Constraint::Clearance(c) if coupled => {
            for &p in pairs {
                acc.pair(p).legs = Some(c);
            }
            true
        }
        // Board-wide clearance is the project's minimum and the classes'.
        Constraint::Clearance(_) if board_wide => {
            warn(warnings, format!("custom rule `{}`: board-wide clearance not applied (classes rule)", rule.name));
            true
        }
        Constraint::HoleToHole(v)
        | Constraint::EdgeClearance(v)
        | Constraint::ViaDiameter(v)
        | Constraint::HoleSize(v)
            if !board_wide || rule.layer.is_some() =>
        {
            let _ = v;
            warn(warnings, format!("custom rule `{}`: only board-wide hole / edge rules are applied", rule.name));
            true
        }
        Constraint::HoleToHole(v) => {
            let lim = &mut board.rules.limits;
            lim.min_hole_to_hole = lim.min_hole_to_hole.max(v);
            true
        }
        Constraint::EdgeClearance(v) => {
            board.rules.edge_clearance = board.rules.edge_clearance.max(v);
            true
        }
        // KiCad checks every via against these, microvias included.
        Constraint::ViaDiameter(v) => {
            let lim = &mut board.rules.limits;
            lim.min_via_pad = lim.min_via_pad.max(v);
            lim.min_microvia_pad = lim.min_microvia_pad.max(v);
            true
        }
        Constraint::HoleSize(v) => {
            let lim = &mut board.rules.limits;
            lim.min_via_drill = lim.min_via_drill.max(v);
            lim.min_microvia_drill = lim.min_microvia_drill.max(v);
            true
        }
        _ => false,
    }
}

/// A per-net constraint of a net rule: pair gap / uncoupled length / skew into the pairs'
/// limits, cross-net skew as a match group, length as a window, width and clearance into
/// the nets' limits (collected in `acc`, per layer key).
fn net_constraint(
    board: &mut Board,
    rule: &Rule,
    c: &Constraint,
    sel: &NetSel<'_>,
    env: &Facts,
    acc: &mut Collected,
    warnings: &mut Vec<Diagnostic>,
) {
    let (hit, pairs, keys) = (sel.hit, sel.pairs, sel.keys);
    let mut on_pairs = |f: &dyn Fn(&mut PairLimits)| {
        if pairs.is_empty() {
            warn(warnings, format!("custom rule `{}`: no differential pair among its nets", rule.name));
        }
        for &p in pairs {
            f(acc.pair(p));
        }
    };
    // What KiCad's DRC checks: a net's last matching skew rule, nothing earlier.
    if let Constraint::Skew { max, within_diff_pairs } = *c {
        for r in &mut board.skew_rules {
            r.nets.retain(|n| !hit.contains(n));
        }
        board.skew_rules.retain(|r| !r.nets.is_empty());
        if !hit.is_empty() {
            board.skew_rules.push(SkewRule { name: rule.name.clone(), nets: hit.to_vec(), max, within_diff_pairs });
        }
    }
    match *c {
        Constraint::DiffPairGap(r) => on_pairs(&|l| {
            for &k in keys {
                l.gap.insert(k, r);
            }
        }),
        Constraint::DiffPairUncoupled(max) => on_pairs(&|l| l.uncoupled = Some(max)),
        Constraint::Skew { max, within_diff_pairs: true } => on_pairs(&|l| l.skew = Some(max)),
        Constraint::Skew { max, within_diff_pairs: false } => {
            // KiCad's cross-net skew is a match group; a length on the fastest layer
            // is the tightest reading of it as a delay.
            if !env.fastest.is_finite() {
                return;
            }
            board.match_groups.retain(|g| g.name != rule.name);
            board.match_groups.push(MatchGroup {
                name: rule.name.clone(),
                reference: None,
                nets: hit.to_vec(),
                tolerance_ps: max as f64 / 1e6 * env.fastest,
                meander_gap_multiplier: 3.0,
                by_length: true,
            });
        }
        Constraint::Length(r) => {
            if rule.layer.is_some() {
                warn(warnings, format!("custom rule `{}`: length is per net, layer ignored", rule.name));
            }
            // A later rule replaces an earlier window on the same nets.
            for w in &mut board.length_windows {
                w.nets.retain(|n| !hit.contains(n));
            }
            board.length_windows.retain(|w| !w.nets.is_empty());
            board.length_windows.push(LengthWindow {
                name: rule.name.clone(),
                nets: hit.to_vec(),
                min: r.min,
                max: r.max,
            });
        }
        Constraint::TrackWidth(r) => {
            for &n in hit {
                let l = acc.net(n);
                for &k in keys {
                    l.width.insert(k, r);
                }
            }
        }
        Constraint::Clearance(c) => {
            for &n in hit {
                let l = acc.net(n);
                for &k in keys {
                    l.clearance.insert(k, c);
                }
            }
        }
        Constraint::HoleToHole(_)
        | Constraint::EdgeClearance(_)
        | Constraint::ViaDiameter(_)
        | Constraint::HoleSize(_) => unreachable!("handled above"),
        Constraint::HoleClearance(_) => {
            warn(warnings, format!("custom rule `{}`: hole clearance applies to pads / footprints only", rule.name))
        }
    }
}

/// What current inference reads, fixed while classes are derived.
struct CurrentFacts {
    infer: bool,
    st: router_core::layer::Stackup,
    fab: router_core::rules::ManufacturingLimits,
    routable: Vec<LayerId>,
}

/// Width / clearance: one derived class per (base class, limits); pairs then derive
/// from the nets' new class.
fn derive_net_classes(
    board: &mut Board,
    acc: &Collected,
    env: &Facts,
    infer_current: bool,
    warnings: &mut Vec<Diagnostic>,
) {
    let mut derived: HashMap<(NetClassId, NetLimits), NetClassId> = HashMap::new();
    let st = board.stackup().clone();
    let cf =
        CurrentFacts { infer: infer_current, fab: board.rules.limits, routable: st.routable().iter().collect(), st };
    for &net in &acc.net_order {
        let lim = acc.nets[&net].clone();
        let base = board.net(net).class;
        let inferred = inferred_widths(board, net, base, &lim, &cf, warnings);
        let id = match derived.get(&(base, lim.clone())) {
            Some(&id) => id,
            None => {
                let id = derive_class(board, base, |class| net_class(class, &lim, &inferred, env.n_layers));
                derived.insert((base, lim), id);
                id
            }
        };
        board.set_net_class(net, id);
    }
}

/// Widths for the current an outer-only width rule implies (with current inference on):
/// none unless the net's width rules ask for widths on the outer layers only.
fn inferred_widths(
    board: &Board,
    net: NetId,
    base: NetClassId,
    lim: &NetLimits,
    cf: &CurrentFacts,
    warnings: &mut Vec<Diagnostic>,
) -> Vec<(LayerId, Coord)> {
    let (st, fab, routable) = (&cf.st, &cf.fab, cf.routable.as_slice());
    let last = st.len().saturating_sub(1) as u8;
    // The current an outer-only width rule implies (it says nothing about inner layers).
    // Only rules that ask for a width (`opt`) count; a bare `min` is a fab floor.
    let asks: Vec<_> = lim.width.iter().filter(|(_, w)| w.opt.is_some()).collect();
    let outer_only = !asks.is_empty()
        && asks.iter().all(|(k, _)| matches!(k, Some(l) if *l == 0 || *l == last))
        && routable.iter().any(|l| l.0 != 0 && l.0 != last);
    let amps = (cf.infer && outer_only && board.rules.class(base).current_a.is_none())
        .then(|| {
            asks.iter()
                .filter_map(|&(k, w)| {
                    let l = LayerId(k.expect("scoped"));
                    let copper = st.layer(l).copper_thickness.unwrap_or(router_core::impedance::DEFAULT_COPPER);
                    let w = w.opt.or(w.min)?;
                    Some(router_core::current::current_for_width(w, copper, router_core::current::DEFAULT_RISE_C, true))
                })
                .fold(0.0f64, f64::max)
        })
        .filter(|&a| a > 0.0);
    // Widths for that current on every routable layer (IPC-2221, drawn for the etch
    // tolerance), at most `INFERRED_WIDTH_CAP` times the outer width. Only the drawn
    // widths change: a connection that does not fit falls back to the declared minimum
    // (`NetClass::narrow_width`), and no current is claimed for DRC or via arrays.
    let mut inferred: Vec<(LayerId, Coord)> = Vec::new();
    if let Some(a) = amps {
        let mut probe = board.rules.class(base).clone();
        probe.current_a = Some(a);
        let outer = routable
            .iter()
            .filter(|l| l.0 == 0 || l.0 == last)
            .map(|&l| probe.current_width(st, l, fab))
            .max()
            .unwrap_or(0);
        let mut capped = Vec::new();
        for &l in routable {
            let need = probe.current_width(st, l, fab);
            let w = need.min(INFERRED_WIDTH_CAP * outer);
            if w < need {
                capped.push(st.layer(l).name.clone());
            }
            inferred.push((l, w));
        }
        let mm = |v: Coord| v as f64 / 1e6;
        let widths: Vec<String> =
            inferred.iter().map(|&(l, w)| format!("{} {:.2} mm", st.layer(l).name, mm(w))).collect();
        let mut msg = format!(
            "net `{}`: inferred {a:.2} A from its outer width; drawn {}",
            board.net(net).name,
            widths.join(", ")
        );
        if !capped.is_empty() {
            msg += &format!(" (capped at {INFERRED_WIDTH_CAP}x the outer width on {})", capped.join(", "));
        }
        warn(warnings, msg);
    }
    inferred
}

/// Writes a net's limits (and inferred widths) into its (copied) class.
fn net_class(class: &mut NetClass, lim: &NetLimits, inferred: &[(LayerId, Coord)], n_layers: usize) {
    for &(l, w) in inferred {
        let mut r = class.rule(l);
        if r.trace_width < w {
            r.trace_width = w;
            class.set_layer_rule(l, r);
        }
    }
    set_per_layer(class, &lim.width, n_layers, |r, w: Range| {
        r.trace_width = w.fit(Some(r.trace_width)).unwrap_or(r.trace_width);
    });
    // With an `opt` above it, a rule's `min` is how narrow the router may go
    // where `opt` does not fit (a wide power net through a pin field); DRC
    // enforces it (never above a layer's own width). A `min` alone is a
    // floor the width is already raised to.
    let asks: Vec<_> =
        lim.width.iter().filter(|(_, w)| w.opt.is_some_and(|o| Some(o) > w.min) && w.min.is_some()).collect();
    if let Some(m) = asks.iter().filter_map(|(_, w)| w.min).min() {
        class.min_trace_width = Some(m);
        // Scoped rules declare it on their layers only.
        if asks.iter().all(|(k, _)| k.is_some()) {
            let mut ls = LayerSet::EMPTY;
            asks.iter().filter_map(|(k, _)| **k).for_each(|l| ls.insert(LayerId(l)));
            class.min_trace_width_layers = Some(ls);
        }
    }
    set_per_layer(class, &lim.clearance, n_layers, |r, c| r.clearance = c);
}

/// Pair limits: one derived class per (base class, limits).
fn derive_pair_classes(board: &mut Board, acc: &Collected, env: &Facts, warnings: &mut Vec<Diagnostic>) {
    let mut derived: HashMap<(NetClassId, PairLimits), NetClassId> = HashMap::new();
    for &pair in &acc.pair_order {
        let lim = acc.pairs[&pair].clone();
        let d = board.diff_pair(pair);
        let (base, pair_name) = (d.class.unwrap_or(board.net(d.p).class), d.name.clone());
        let id = match derived.get(&(base, lim.clone())) {
            Some(&id) => id,
            None => {
                let id = derive_class(board, base, |class| pair_class(class, &lim, env));
                derived.insert((base, lim), id);
                id
            }
        };
        let class = board.rules.class(id);
        if env.signal.iter().all(|&l| class.rule(l).diff_pair_gap.is_none()) {
            warn(warnings, format!("pair `{pair_name}`: custom rules give it no gap, it routes uncoupled"));
        }
        board.set_diff_pair_class(pair, Some(id));
    }
}

/// Writes a pair's limits into its (copied) class.
fn pair_class(class: &mut NetClass, lim: &PairLimits, env: &Facts) {
    // Unscoped gaps go on every signal layer and the default; scoped ones on
    // their layers only (an outer rule must not set the inner gap).
    for (&l, r) in &lim.gap {
        let l = l.map(LayerId);
        class.pair_gap_limits.retain(|e| e.0 != l);
        class.pair_gap_limits.push((l, r.min, r.max));
    }
    if let Some(&r) = lim.gap.get(&None) {
        for &l in &env.signal {
            let mut lr = class.rule(l);
            if lr.diff_pair_gap != r.fit(lr.diff_pair_gap) {
                lr.diff_pair_gap = r.fit(lr.diff_pair_gap);
                class.set_layer_rule(l, lr);
            }
        }
        class.default_rule.diff_pair_gap = r.fit(class.default_rule.diff_pair_gap);
    }
    for (&l, &r) in &lim.gap {
        let Some(l) = l else { continue };
        let mut lr = class.rule(LayerId(l));
        lr.diff_pair_gap = r.fit(lr.diff_pair_gap);
        class.set_layer_rule(LayerId(l), lr);
    }
    if let Some(c) = lim.legs {
        class.diff_pair_clearance = Some(c);
    }
    // KiCad limits the pair's whole uncoupled length; ours is per end.
    if let Some(u) = lim.uncoupled {
        class.max_uncoupled_length = Some(class.max_uncoupled_length.map_or(u / 2, |m| m.min(u / 2)));
    }
    // A length on the fastest layer is the tightest reading of it as a delay.
    if let Some(s) = lim.skew {
        class.intra_pair_skew_nm = Some(class.intra_pair_skew_nm.map_or(s, |t| t.min(s)));
    }
    if let Some(s) = lim.skew.filter(|_| env.fastest.is_finite()) {
        let ps = s as f64 / 1e6 * env.fastest;
        class.intra_pair_skew_tolerance_ps = Some(class.intra_pair_skew_tolerance_ps.map_or(ps, |t| t.min(ps)));
    }
}

/// Pad clearance rings: a keepout around the pad that only its own net may enter.
fn add_pad_rings(board: &mut Board, rings: BTreeMap<(PadId, u8), (Coord, String)>, warnings: &mut Vec<Diagnostic>) {
    for ((pad, l), (min, name)) in rings {
        let layer = LayerId(l);
        let p = board.pad(pad);
        let Some(shape) = p.shape_on(layer).cloned() else { continue };
        let class_clearance = board.rules.class(board.class_of(p.net)).rule(layer).clearance;
        if min <= class_clearance {
            continue;
        }
        let ring = router_core::Shape { core: shape.core, inflate: shape.inflate + min };
        let (net, pin, refdes) = (p.net, p.pin.clone(), board.component(p.component).refdes.clone());
        let k = Keepout {
            name: Some(format!("{name}: {refdes}-{pin}")),
            shape: ring,
            layers: LayerSet::single(layer),
            kind: KeepoutKind::All,
            holes: Vec::new(),
            net,
        };
        if let Err(e) = board.add_keepout(k) {
            warn(warnings, format!("custom rule `{name}`: {refdes}-{pin}: {e}"));
        }
    }
}

/// A class named in a pour rule covers the classes derived from it.
fn extend_pour_classes(board: &mut Board) {
    let stems: Vec<(NetClassId, String)> =
        board.rules.classes().map(|(id, c)| (id, c.name.split("+rules").next().unwrap_or("").to_owned())).collect();
    let names: HashMap<NetClassId, String> = board.rules.classes().map(|(id, c)| (id, c.name.clone())).collect();
    for r in &mut board.rules.pour_clearances {
        if let Some(cs) = &mut r.item_classes {
            let base: Vec<String> = cs.iter().map(|id| names[id].clone()).collect();
            for (id, stem) in &stems {
                if base.contains(stem) && !cs.contains(id) {
                    cs.push(*id);
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use router_core::units::{MM, UM};

    const SRC: &str = r#"(version 1)
# Pairs.
(rule "CK: pair"
	(condition "A.inDiffPair('/top/CK_*')")
	(constraint diff_pair_gap (min 0.305mm) (max 2.44mm))
	(constraint diff_pair_uncoupled (max 48mm))
	(constraint skew (max 0.05mm) (within_diff_pairs)))
(rule "lanes"
	(condition "A.NetName == '/top/CK_P' || A.NetName == '/top/CK_N' || A.NetClass == 'HS'")
	(constraint length (min 72.7mm) (max 3400mil)))
(rule "hv"
	(condition "A.NetClass == 'HV' && B.NetClass != 'HV'")
	(constraint clearance (min 1.5mm)))
(rule "thin"
	(condition "A.hasNetclass('HS')")
	(constraint track_width (min 0.1mm))
	(constraint length (max 1in)))
"#;

    #[test]
    fn parses_net_selectors_and_supported_constraints() {
        let r = parse_custom_rules(SRC);
        assert_eq!(r.rules.len(), 3);
        assert_eq!(r.rules[0].name, "CK: pair");
        assert_eq!(r.rules[0].selectors, [Selector::InDiffPair("/top/CK_*".into())]);
        assert_eq!(
            r.rules[0].constraints,
            [
                Constraint::DiffPairGap(Range { min: Some(305 * UM), opt: None, max: Some(2_440 * UM) }),
                Constraint::DiffPairUncoupled(48 * MM),
                Constraint::Skew { max: 50 * UM, within_diff_pairs: true },
            ]
        );
        assert_eq!(
            r.rules[1].selectors,
            [
                Selector::NetName("/top/CK_P".into()),
                Selector::NetName("/top/CK_N".into()),
                Selector::NetClass("HS".into())
            ]
        );
        // Exact units: 3400 mil = 86.36 mm.
        assert_eq!(
            r.rules[1].constraints,
            [Constraint::Length(Range { min: Some(72_700 * UM), opt: None, max: Some(86_360 * UM) })]
        );
        assert_eq!(
            r.rules[2].constraints,
            [
                Constraint::TrackWidth(Range { min: Some(100 * UM), opt: None, max: None }),
                Constraint::Length(Range { min: None, opt: None, max: Some(25_400 * UM) })
            ]
        );
        // The clearance rule about B is reported and remembered, not applied.
        let text: Vec<&str> = r.warnings.iter().map(|w| w.message.as_str()).collect();
        assert!(text.iter().any(|w| w.contains("`hv`") && w.contains("not understood")), "{text:?}");
        assert_eq!(r.unapplied_clearances.len(), 1);
        assert_eq!((r.unapplied_clearances[0].name.as_str(), r.unapplied_clearances[0].min), ("hv", 1_500 * UM));
    }

    #[test]
    fn conditions_with_and_or_and_parentheses() {
        let sel = |c: &str| selectors(c);
        assert_eq!(
            sel("A.hasNetclass('HS100') && A.inDiffPair('*')"),
            Some(vec![Selector::All(vec![Selector::NetClass("HS100".into()), Selector::InDiffPair("*".into())])])
        );
        assert_eq!(sel("AB.isCoupledDiffPair()"), Some(vec![Selector::CoupledPair]));
        assert_eq!(
            sel("A.memberOfFootprint('J1') && !B.memberOfFootprint('J1')"),
            Some(vec![Selector::All(vec![Selector::Footprint("J1".into()), Selector::ExceptFootprint("J1".into())])])
        );
        assert_eq!(
            sel("A.Type == 'Track' && A.NetName == 'V'"),
            Some(vec![Selector::All(vec![Selector::Track, Selector::NetName("V".into())])])
        );
        assert_eq!(sel("!A.NetName == 'X'"), None);
        // `a && (b || c)` expands to `a && b || a && c`.
        assert_eq!(
            sel("A.memberOfFootprint('J1') && A.Type == 'Pad' && (A.Pad_Number == '11' || A.Pad_Number == '12')"),
            Some(vec![
                Selector::All(vec![Selector::Footprint("J1".into()), Selector::Pad, Selector::PadNumber("11".into())]),
                Selector::All(vec![Selector::Footprint("J1".into()), Selector::Pad, Selector::PadNumber("12".into())]),
            ])
        );
        // Anything about B, or not understood, rejects the whole condition.
        assert_eq!(sel("A.NetClass == 'HV' && B.NetClass != 'HV'"), None);
        assert_eq!(sel("A.intersectsCourtyard('U9')"), Some(vec![Selector::Courtyard("U9".into())]));
        assert_eq!(sel("A.intersectsCourtyardOf('U9')"), None);
        assert_eq!(sel("(A.NetName == 'X'"), None);
        assert_eq!(sel("A.NetName == 'X' ||"), None);
    }

    fn hs_board() -> (Board, NetClassId, [NetId; 4]) {
        use router_core::rules::{LayerRule, NetClass, Rules};
        use router_core::{Point, Polygon, Rect, Stackup};
        let mut rules = Rules::new(NetClass::new("Default", LayerRule::new(200 * UM, 200 * UM)));
        let hs = rules.add_class(NetClass::new("HS", LayerRule::diff(125 * UM, 200 * UM, 150 * UM)));
        let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(20 * MM, 20 * MM)));
        let mut b = Board::new("t", Stackup::kicad_signal(4), rules, outline);
        let p = b.add_net("CK_P", Some(hs)).unwrap();
        let n = b.add_net("CK_N", Some(hs)).unwrap();
        let d0 = b.add_net("D0", Some(hs)).unwrap();
        let x = b.add_net("X", None).unwrap();
        (b, hs, [p, n, d0, x])
    }

    #[test]
    fn an_outer_width_rule_implies_a_current_for_the_inner_layers() {
        let src = r#"(version 1)
(rule "fab" (constraint track_width (min 0.09mm)))
(rule "X 3A" (layer outer) (condition "A.Type == 'Track' && A.NetName == 'X'") (constraint track_width (min 0.4mm) (opt 1.5mm)))
"#;
        let custom = parse_custom_rules(src);
        let (mut plain, _, [_, _, _, x]) = hs_board();
        apply_custom_rules(&mut plain, &custom);
        let (mut b, _, _) = hs_board();
        let w = apply_custom_rules_with(&mut b, &custom, true);
        let (top, inner) = (LayerId(0), LayerId(1));
        let (cp, c) = (plain.rules.class(plain.class_of(Some(x))), b.rules.class(b.class_of(Some(x))));
        // Off: the inner layer keeps the class width. On: wide enough for the outer width's
        // current (inner copper runs hotter, so wider than the outer 1.5 mm), at most 3x.
        assert_eq!(cp.rule(inner).trace_width, 200 * UM);
        assert!(c.rule(top).trace_width >= 1500 * UM);
        let wi = c.rule(inner).trace_width;
        assert!(wi > 1500 * UM && wi <= 3 * c.rule(top).trace_width, "{wi}");
        // Only drawn widths: no current is claimed, and a connection that does not fit
        // falls back to the declared minimum.
        assert_eq!(c.current_a, None);
        assert_eq!(c.narrow_width(b.stackup(), inner, &b.rules.limits), 400 * UM);
        assert!(w.iter().any(|w| w.message.contains("inferred")), "{w:?}");
    }

    #[test]
    fn pour_and_same_part_pad_rules_are_read() {
        let src = r#"(version 1)
(rule "pad to pad" (condition "A.Type == 'Pad' && B.Type == 'Pad' && A.Parent == B.Parent") (constraint clearance (min 0.09mm)))
(rule "webs" (layer inner) (condition "A.Type == 'Zone' && A.NetName == 'X'") (constraint clearance (min 0.09mm)))
(rule "pin web" (condition "A.Type == 'Zone' && B.memberOfFootprint('U4')") (constraint clearance (min 0.1mm)))
(rule "hs gap" (layer outer) (condition "A.Type == 'Zone' && A.NetName != 'D0' && B.hasNetclass('HS')") (constraint clearance (min 0.4mm)))
"#;
        let (mut b, hs, [p, _, d0, x]) = hs_board();
        let w = apply_custom_rules(&mut b, &parse_custom_rules(src));
        assert!(!w.iter().any(|w| w.message.contains("not understood")), "{w:?}");
        assert_eq!(b.rules.same_part_pad_clearance, Some(90 * UM));
        let pc = &b.rules.pour_clearances;
        assert_eq!(pc.len(), 3);
        assert_eq!((pc[0].zone_nets.clone(), pc[0].clearance), (Some(vec![x]), 90 * UM));
        assert!(pc[0].layers.is_some_and(|ls| !ls.contains(b.stackup().top())), "inner only");
        assert_eq!((pc[1].zone_nets.clone(), pc[1].components.clone()), (None, Some(vec![])));
        // Pours of every net but D0 keep 0.4 mm from HS copper on the outer layers.
        let zn = pc[2].zone_nets.clone().unwrap();
        assert!(zn.contains(&x) && zn.contains(&p) && !zn.contains(&d0), "{zn:?}");
        assert_eq!((pc[2].item_classes.clone(), pc[2].clearance), (Some(vec![hs]), 400 * UM));
    }

    #[test]
    fn hole_clearance_rules_ring_the_holes_of_their_footprints() {
        use router_core::board::PlainHole;
        use router_core::{Point, Shape};
        let (mut b, _, _) = hs_board();
        b.rules.limits.min_hole_clearance = 250 * UM;
        b.plain_holes.push(PlainHole { refdes: "H5".into(), at: Point::new(5 * MM, 5 * MM), drill: 3200 * UM });
        b.plain_holes.push(PlainHole { refdes: "H6".into(), at: Point::new(15 * MM, 5 * MM), drill: 3200 * UM });
        let src = r#"(version 1)
(rule "hole ring" (layer outer) (condition "A.memberOfFootprint('H5')") (constraint hole_clearance (min 1.9mm)))
(rule "own pegs" (condition "A.memberOfFootprint('SW1') && B.memberOfFootprint('SW1')") (constraint hole_clearance (min 0mm)))
"#;
        let before = b.keepouts().count();
        let w = apply_custom_rules(&mut b, &parse_custom_rules(src));
        assert!(w.is_empty(), "{w:?}");
        let rings: Vec<_> = b.keepouts().skip(before).map(|(_, k)| k.clone()).collect();
        assert_eq!(rings.len(), 1);
        assert_eq!(rings[0].shape, Shape::circle(Point::new(5 * MM, 5 * MM), 1600 * UM + 1900 * UM));
        assert_eq!(rings[0].net, None);
        // Outer layers only.
        let st = b.stackup();
        assert!(rings[0].layers.contains(st.top()) && rings[0].layers.contains(st.bottom()));
        assert_eq!(rings[0].layers.iter().count(), 2);
    }

    #[test]
    fn a_hole_ring_for_no_net_pads_exempts_the_excluded_net() {
        use router_core::Point;
        use router_core::board::PlainHole;
        let (mut b, _, [_, _, _, x]) = hs_board();
        for (r, cx) in [("H5", 5), ("H6", 15)] {
            b.plain_holes.push(PlainHole { refdes: r.into(), at: Point::new(cx * MM, 5 * MM), drill: 3200 * UM });
        }
        let src = r#"(version 1)
(rule "ring" (layer outer)
  (condition "A.Type == 'Pad' && A.NetName == '' && (A.memberOfFootprint('H5') || A.memberOfFootprint('H6')) && B.NetName != 'X' && B.NetName != ''")
  (constraint hole_clearance (min 1.9mm)))
"#;
        let before = b.keepouts().count();
        let w = apply_custom_rules(&mut b, &parse_custom_rules(src));
        assert!(w.is_empty(), "{w:?}");
        let rings: Vec<_> = b.keepouts().skip(before).map(|(_, k)| k.clone()).collect();
        assert_eq!(rings.len(), 2);
        assert!(rings.iter().all(|k| k.net == Some(x)), "{rings:?}");
    }

    #[test]
    fn pin_field_rules_over_both_items_become_pair_rules() {
        use router_core::board::{Footprint, FootprintPin, Padstack, Placement, RuleArea};
        use router_core::item_rule::{ItemKind, ItemView};
        use router_core::{Point, Polygon, Rect, Shape};
        let (mut b, _, [p, n, _, _]) = hs_board();
        let ps = b.add_padstack(Padstack::smd("p", LayerId(0), Shape::circle(Point::ORIGIN, 150 * UM)));
        let fp = b.add_footprint(Footprint {
            name: "CONN".into(),
            pins: vec![
                FootprintPin { name: "1".into(), padstack: ps, offset: Point::ORIGIN, rotation_mdeg: 0 },
                FootprintPin { name: "MP".into(), padstack: ps, offset: Point::new(2 * MM, 0), rotation_mdeg: 0 },
            ],
            courtyard: None,
        });
        b.place_component("U9", fp, Placement::front(Point::new(5 * MM, 5 * MM), 0)).unwrap();
        b.rule_areas.push(RuleArea {
            name: "FIELD_U9".into(),
            outline: Polygon::from_rect(&Rect::new(Point::new(3 * MM, 3 * MM), Point::new(9 * MM, 7 * MM))),
        });
        let src = r#"(version 1)
(rule "pads" (layer F.Cu) (condition "A.Type == 'Pad' && A.Pad_Type == 'SMD' && A.Pad_Number != 'MP' && (A.memberOfFootprint('U9')) && B.Type == 'Track'")
  (constraint clearance (min 0.09mm)))
(rule "vias" (condition "A.Type == 'Via' && B.Type == 'Via' && (A.enclosedByArea('FIELD_U9') && B.enclosedByArea('FIELD_U9'))")
  (constraint clearance (min 0.09mm)))
(rule "webs" (condition "A.Type == 'Zone' && A.NetName == 'X' && ((B.Type == 'Via' && B.enclosedByArea('FIELD_U9')) || (B.Type == 'Pad' && B.memberOfFootprint('U9') && B.Pad_Number != 'MP'))")
  (constraint clearance (min 0.1mm)))
"#;
        let w = apply_custom_rules(&mut b, &parse_custom_rules(src));
        assert!(!w.iter().any(|w| w.message.contains("not understood")), "{w:?}");
        assert_eq!(b.rules.pair_rules.len(), 2);
        assert_eq!(b.rules.pour_clearances.len(), 2, "one per alternative");
        let (top, inner) = (LayerId(0), LayerId(1));
        let pad = |pin| b.pad_by_pin("U9", pin).unwrap();
        let shape = |pin| b.pad(pad(pin)).shape_on(top).unwrap().clone();
        let (s1, smp) = (shape("1"), shape("MP"));
        let track = Shape::track(Point::new(5 * MM, 5300 * UM), Point::new(8 * MM, 5300 * UM), 100 * UM);
        let pv = |pin, s| ItemView { kind: ItemKind::Pad, net: None, pad: Some(pad(pin)), shape: s };
        let tv = ItemView { kind: ItemKind::Track, net: Some(p), pad: None, shape: &track };
        // Either order; only the numbered SMD pad; only on F.Cu.
        assert_eq!(b.pair_rule_clearance(top, &pv("1", &s1), &tv), Some(90 * UM));
        assert_eq!(b.pair_rule_clearance(top, &tv, &pv("1", &s1)), Some(90 * UM));
        assert_eq!(b.pair_rule_clearance(top, &pv("MP", &smp), &tv), None);
        assert_eq!(b.pair_rule_clearance(inner, &pv("1", &s1), &tv), None);
        // Vias: both enclosed by the field.
        let (vin, vin2, vout) = (
            Shape::circle(Point::new(4 * MM, 4 * MM), 200 * UM),
            Shape::circle(Point::new(4500 * UM, 4 * MM), 200 * UM),
            Shape::circle(Point::new(4 * MM, 8 * MM), 200 * UM),
        );
        let vv = |s| ItemView { kind: ItemKind::Via, net: Some(n), pad: None, shape: s };
        assert_eq!(b.pair_rule_clearance(inner, &vv(&vin), &vv(&vin2)), Some(90 * UM));
        assert_eq!(b.pair_rule_clearance(inner, &vv(&vin), &vv(&vout)), None);
    }

    #[test]
    fn courtyard_width_rules_become_neck_down_regions() {
        use router_core::board::{Footprint, FootprintPin, Padstack, Placement};
        use router_core::{Point, Polygon, Rect, Shape};
        let (mut b, _, _) = hs_board();
        let ps = b.add_padstack(Padstack::smd("p", LayerId(0), Shape::circle(Point::ORIGIN, 200 * UM)));
        let fp = b.add_footprint(Footprint {
            name: "SOT".into(),
            pins: vec![FootprintPin { name: "1".into(), padstack: ps, offset: Point::ORIGIN, rotation_mdeg: 0 }],
            courtyard: Some(Polygon::from_rect(&Rect::from_center(Point::ORIGIN, MM, MM))),
        });
        for (r, x) in [("U21", 5), ("R211", 10), ("U9", 15)] {
            b.place_component(r, fp, Placement::front(Point::new(x * MM, 5 * MM), 0)).unwrap();
        }
        let src = r#"(version 1)
(rule "sense" (layer outer) (condition "A.Type == 'Track' && (A.intersectsCourtyard('U21') || A.intersectsCourtyard('R211'))")
  (constraint track_width (min 0.15mm) (opt 0.2mm)))
(rule "mixed" (condition "A.NetName == 'X' && A.intersectsCourtyard('U9')") (constraint track_width (opt 0.1mm)))
"#;
        let w = apply_custom_rules(&mut b, &parse_custom_rules(src));
        assert!(w.iter().any(|w| w.message.contains("`mixed`")), "{w:?}");
        let (u21, r211, u9) = (Point::new(5 * MM, 5 * MM), Point::new(10 * MM, 5 * MM), Point::new(15 * MM, 5 * MM));
        let top = b.stackup().top();
        assert_eq!(b.neck_width(top, u21, u21), Some(200 * UM));
        assert_eq!(b.neck_width(top, r211, r211), Some(200 * UM));
        assert_eq!(b.neck_clearance(top, u21, u21), None, "no clearance given: none relaxed");
        let inner = b.stackup().ids().find(|&l| l != top && l != b.stackup().bottom());
        if let Some(l) = inner {
            assert_eq!(b.neck_width(l, u21, u21), None, "(layer outer): inner layers keep their widths");
        }
        assert!(!b.in_neckdown_region(u9), "U9's rule was not applied");
        assert!(b.rules.neckdown.is_none(), "custom rules make regions, not the board-wide rule");
    }

    #[test]
    fn rule_area_clearances_become_neck_down_areas() {
        use router_core::board::RuleArea;
        use router_core::{Point, Polygon, Rect};
        let (mut b, _, _) = hs_board();
        let fan = Polygon::from_rect(&Rect::from_center(Point::new(5 * MM, 5 * MM), 2 * MM, 2 * MM));
        b.rule_areas.push(RuleArea { name: "FAN".into(), outline: fan });
        let src = r#"(version 1)
(rule "fanout" (condition "A.Type != 'Zone' && (A.intersectsArea('FAN') || A.intersectsCourtyard('J9'))")
  (constraint clearance (min 0.09mm)))
(rule "iso" (condition "A.intersectsArea('FAN')") (constraint clearance (min 2.0mm)))
"#;
        let w = apply_custom_rules(&mut b, &parse_custom_rules(src));
        let c = Point::new(5 * MM, 5 * MM);
        assert_eq!(b.neck_clearance(LayerId(0), c, c), Some(90 * UM), "{w:?}");
        // No width in the rule: no track is narrowed.
        assert_eq!(b.neck_width(LayerId(0), c, c), None);
        assert!(b.in_neckdown_region(c));
        assert!(!b.in_neckdown_region(Point::new(8 * MM, 5 * MM)));
        // An isolation clearance in an area is not a neck-down: it stays unenforced, loudly.
        assert!(w.iter().any(|w| w.message.starts_with("UNENFORCED CLEARANCE: custom rule `iso`")), "{w:?}");
    }

    #[test]
    fn a_track_width_min_is_the_width_the_router_may_fall_back_to() {
        let src = r#"(version 1)
(rule "X power" (layer outer) (condition "A.NetName == 'X'") (constraint track_width (min 0.25mm) (opt 3.6mm)))
"#;
        let (mut b, _, [_, _, _, x]) = hs_board();
        apply_custom_rules(&mut b, &parse_custom_rules(src));
        let c = b.rules.class(b.net(x).class);
        assert_eq!((c.rule(LayerId(0)).trace_width, c.min_trace_width), (3600 * UM, Some(250 * UM)));
        // An outer rule's minimum is not enforced on inner layers.
        let ls = c.min_trace_width_layers.expect("scoped");
        assert!(ls.contains(LayerId(0)) && !ls.contains(LayerId(1)));
        let lim = b.rules.limits;
        assert_eq!(c.narrow_width(b.stackup(), LayerId(0), &lim), 250 * UM);
        assert_eq!(c.required_width(LayerId(0), false, &lim), 250 * UM, "DRC holds the minimum");
        // Inner layers keep the class width (200 µm) and DRC holds only the fab minimum
        // there (the rule is outer only).
        assert_eq!(c.rule(LayerId(1)).trace_width, 200 * UM);
        assert_eq!(c.required_width(LayerId(1), false, &lim), lim.min_trace_width);
        assert_eq!(c.narrow_width(b.stackup(), LayerId(1), &lim), 200 * UM);
    }

    #[test]
    fn layer_scoped_rules_touch_only_their_layers() {
        // A common idiom: a class-wide pair gap, then an outer-layer one.
        let src = r#"(version 1)
(rule "HS pair" (condition "A.hasNetclass('HS') && A.inDiffPair('*')")
	(constraint diff_pair_gap (opt 0.22mm)) (constraint skew (max 0.13mm) (within_diff_pairs)))
(rule "HS outer" (layer outer) (condition "A.hasNetclass('HS') && A.inDiffPair('*')")
	(constraint diff_pair_gap (opt 0.18mm)))
(rule "HS outer width" (layer outer) (condition "A.hasNetclass('HS')")
	(constraint track_width (opt 0.11mm)))
(rule "In2 only" (layer "In2.Cu") (condition "A.NetName == 'X'") (constraint clearance (min 0.3mm)))
(rule "bad layer" (layer "In9.Cu") (condition "A.NetName == 'X'") (constraint clearance (min 0.3mm)))
"#;
        let (mut b, hs, [p, _, d0, x]) = hs_board();
        let warnings = apply_custom_rules(&mut b, &parse_custom_rules(src));
        assert!(warnings.iter().any(|w| w.message.contains("`bad layer`")), "{warnings:?}");
        let (top, in1, in2, bot) = (LayerId(0), LayerId(1), LayerId(2), LayerId(3));
        let pair = b.rules.class(b.diff_pair(b.diff_pair_of(p).unwrap()).class.unwrap());
        assert_eq!(pair.rule(top).diff_pair_gap, Some(180 * UM));
        assert_eq!(pair.rule(bot).diff_pair_gap, Some(180 * UM));
        assert_eq!(pair.rule(in1).diff_pair_gap, Some(220 * UM), "an outer rule leaves the inner gap alone");
        assert_eq!(pair.rule(in2).diff_pair_gap, Some(220 * UM));
        assert!(pair.intra_pair_skew_tolerance_ps.is_some(), "the `&&` pair rule is applied");
        // Outer width on the HS nets, pairs included; inner width unchanged.
        let c = b.rules.class(b.net(d0).class);
        assert_eq!((c.rule(top).trace_width, c.rule(in1).trace_width), (110 * UM, 125 * UM));
        assert_eq!(pair.rule(top).trace_width, 110 * UM);
        assert_eq!(b.rules.class(hs).rule(top).trace_width, 125 * UM, "the base class is untouched");
        // Clearance on one layer only.
        let c = b.rules.class(b.net(x).class);
        assert_eq!((c.rule(in2).clearance, c.rule(in1).clearance), (300 * UM, 200 * UM));
        // Derived names stay `<base>+rules[k]`.
        assert!(b.rules.classes().all(|(_, c)| !c.name.contains("+rules+rules")));
    }

    #[test]
    fn sidecar_class_rules_reach_classes_derived_from_the_dru() {
        let src = r#"(rule "HS pair" (condition "A.hasNetclass('HS') && A.inDiffPair('*')")
	(constraint diff_pair_gap (opt 0.18mm)))"#;
        let (mut b, _, [p, ..]) = hs_board();
        apply_custom_rules(&mut b, &parse_custom_rules(src));
        let toml = "[net_classes.HS.layers.\"In2.Cu\"]\ndiff_pair_gap_nm = 222000\n";
        crate::Constraints::from_toml(toml).unwrap().apply(&mut b);
        let pair = b.rules.class(b.diff_pair(b.diff_pair_of(p).unwrap()).class.unwrap());
        assert_eq!(pair.name, "HS+rules");
        assert_eq!(pair.rule(LayerId(2)).diff_pair_gap, Some(222 * UM), "the sidecar wins on its layer");
        assert_eq!(pair.rule(LayerId(1)).diff_pair_gap, Some(180 * UM));
    }

    #[test]
    fn cross_net_skew_is_a_match_group_and_big_unknown_clearances_are_loud() {
        let src = r#"(version 1)
(rule "lanes" (condition "A.NetName == 'CK_*' || A.NetName == 'D0'") (constraint skew (max 0.5mm)))
(rule "iso" (condition "A.intersectsArea('LINE')") (constraint clearance (min 2.0mm)))
(rule "tiny" (condition "A.intersectsArea('FAN')") (constraint clearance (min 0.09mm)))
"#;
        let (mut b, _, [p, n, d0, _]) = hs_board();
        let warnings = apply_custom_rules(&mut b, &parse_custom_rules(src));
        let g = &b.match_groups[0];
        assert_eq!((g.name.as_str(), g.nets.as_slice()), ("lanes", &[p, n, d0][..]));
        let fastest = b.stackup().ids().map(|l| b.stackup().layer(l).ps_per_mm()).fold(f64::INFINITY, f64::min);
        assert!((g.tolerance_ps - 0.5 * fastest).abs() < 1e-9);
        let loud: Vec<_> = warnings.iter().filter(|w| w.message.starts_with("UNENFORCED CLEARANCE")).collect();
        assert_eq!(loud.len(), 1, "{warnings:?}");
        assert!(loud[0].message.contains("`iso`"));
    }

    #[test]
    fn a_nets_last_skew_rule_is_the_one_kicad_checks() {
        // KiCad's DRC checks a net against its last matching skew rule only: the group
        // rule takes CK_P / CK_N from the pair rule before it, so their pair limit is not
        // checked (it still phase-matches the pair, in mm).
        let src = r#"(version 1)
(rule "pairs" (condition "A.inDiffPair('*')") (constraint skew (max 0.1mm) (within_diff_pairs)))
(rule "lanes" (condition "A.NetName == 'CK_*' || A.NetName == 'D0'") (constraint skew (max 0.5mm)))
"#;
        let (mut b, _, [p, n, d0, _]) = hs_board();
        apply_custom_rules(&mut b, &parse_custom_rules(src));
        assert_eq!(b.skew_rules.len(), 1, "{:?}", b.skew_rules);
        let r = &b.skew_rules[0];
        assert_eq!(
            (r.name.as_str(), r.nets.as_slice(), r.max, r.within_diff_pairs),
            ("lanes", &[p, n, d0][..], 500 * UM, false)
        );
        let pair = b.diff_pair(b.diff_pair_of(p).expect("pair"));
        assert_eq!(b.rules.class(pair.class.expect("derived")).intra_pair_skew_nm, Some(100 * UM));
        // The other way round both rules keep their nets.
        let src = r#"(version 1)
(rule "lanes" (condition "A.NetName == 'D0'") (constraint skew (max 0.5mm)))
(rule "pairs" (condition "A.inDiffPair('*')") (constraint skew (max 0.1mm) (within_diff_pairs)))
"#;
        let (mut b, _, _) = hs_board();
        apply_custom_rules(&mut b, &parse_custom_rules(src));
        let got: Vec<(&str, usize, bool)> =
            b.skew_rules.iter().map(|r| (r.name.as_str(), r.nets.len(), r.within_diff_pairs)).collect();
        assert_eq!(got, [("lanes", 1, false), ("pairs", 2, true)]);
    }

    #[test]
    fn pair_rules_become_a_derived_class_and_lengths_a_window() {
        use router_core::rules::{LayerRule, NetClass, Rules};
        use router_core::{LayerId, Point, Polygon, Rect, Stackup};

        let mut rules = Rules::new(NetClass::new("Default", LayerRule::new(200 * UM, 200 * UM)));
        let hs = rules.add_class(NetClass::new("HS", LayerRule::diff(125 * UM, 200 * UM, 150 * UM)));
        let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(20 * MM, 20 * MM)));
        let mut b = Board::new("t", Stackup::kicad_signal(4), rules, outline);
        let p = b.add_net("/top/CK_P", Some(hs)).unwrap();
        let n = b.add_net("/top/CK_N", Some(hs)).unwrap();
        let d0 = b.add_net("/top/D0", Some(hs)).unwrap();
        let other = b.add_net("/top/X", None).unwrap();

        let warnings = apply_custom_rules(&mut b, &parse_custom_rules(SRC));
        // Only the `hv` clearance (about B, not understood) is flagged, loudly.
        assert_eq!(warnings.len(), 1, "{warnings:?}");
        assert!(warnings[0].message.starts_with("UNENFORCED CLEARANCE: custom rule `hv`"));

        // The pair was inferred from the names and follows a class derived from its own.
        let pair = b.diff_pair(b.diff_pair_of(p).expect("pair inferred"));
        let class = b.rules.class(pair.class.expect("derived class"));
        assert_eq!(class.name, "HS+rules");
        assert_eq!(class.rule(LayerId(0)).diff_pair_gap, Some(305 * UM), "raised to the rule's minimum");
        assert_eq!(class.rule(LayerId(0)).trace_width, 125 * UM);
        assert_eq!(class.max_uncoupled_length, Some(24 * MM), "half the pair's total per end");
        let fastest = b.stackup().ids().map(|l| b.stackup().layer(l).ps_per_mm()).fold(f64::INFINITY, f64::min);
        assert!((class.intra_pair_skew_tolerance_ps.unwrap() - 0.05 * fastest).abs() < 1e-9);
        // The nets keep their class; the base class is untouched.
        assert_eq!(b.net(p).class, hs);
        assert_eq!(b.rules.class(hs).rule(LayerId(0)).diff_pair_gap, Some(200 * UM));
        assert_eq!(b.rules.class(hs).max_uncoupled_length, None);

        // `thin` comes after `lanes` and selects the same nets (class HS): its window
        // replaces the earlier one, as a later KiCad rule overrides an earlier one.
        assert_eq!(b.length_windows.len(), 1);
        let w = &b.length_windows[0];
        assert_eq!((w.name.as_str(), w.min, w.max), ("thin", None, Some(25_400 * UM)));
        assert_eq!(w.nets, [p, n, d0]);
        assert!(!w.nets.contains(&other));
    }

    #[test]
    fn garbage_is_a_warning_not_an_error() {
        let r = parse_custom_rules("(rule \"x\" (constraint length (min 1mm))");
        assert!(r.rules.is_empty());
        assert!(r.warnings[0].message.contains("cannot parse .kicad_dru"));
    }

    #[test]
    fn via_size_rules_raise_the_fab_minimums() {
        let src = r#"(version 1)
(rule "Minimum via diameter" (constraint via_diameter (min 0.45mm)))
(rule "Via hole" (condition "A.Type == 'Via'") (constraint hole_size (min 0.3mm) (max 6.3mm)))
(rule "BGA vias" (condition "A.NetClass == 'HS'") (constraint via_diameter (min 0.6mm)))
"#;
        let r = parse_custom_rules(src);
        assert!(r.warnings.is_empty(), "{:?}", r.warnings);
        let (mut b, ..) = hs_board();
        let warnings = apply_custom_rules(&mut b, &r);
        assert_eq!((b.rules.limits.min_via_pad, b.rules.limits.min_via_drill), (450 * UM, 300 * UM));
        assert_eq!((b.rules.limits.min_microvia_pad, b.rules.limits.min_microvia_drill), (450 * UM, 300 * UM));
        // A via rule on some nets only is reported, not applied.
        assert!(warnings.iter().any(|w| w.message.contains("`BGA vias`")), "{warnings:?}");
    }

    #[test]
    fn board_wide_rules_and_coupled_pair_clearance() {
        // Fab minimums without a condition, and a coupled-gap rule.
        let src = r#"(version 1)
(rule "JLC track" (constraint track_width (min 0.09mm)))
(rule "JLC hole to hole" (constraint hole_to_hole (min 0.25mm)))
(rule "JLC edge" (constraint edge_clearance (min 0.3mm)))
(rule "everything" (constraint clearance (min 0.05mm)))
(rule "diff pair coupled gap" (condition "AB.isCoupledDiffPair()") (constraint clearance (min 0.09mm)))
(rule "V" (layer outer) (condition "A.Type == 'Track' && A.NetName == 'X'") (constraint track_width (min 0.4mm) (opt 1.5mm)))
"#;
        let r = parse_custom_rules(src);
        assert_eq!(r.rules[0].selectors, [Selector::Any]);
        let (mut b, hs, [p, _, d0, x]) = hs_board();
        let warnings = apply_custom_rules(&mut b, &r);
        assert_eq!(b.rules.limits.min_hole_to_hole, 250 * UM);
        assert_eq!(b.rules.edge_clearance, 300 * UM);
        assert!(warnings.iter().any(|w| w.message.contains("`everything`")), "{warnings:?}");
        // The coupled-gap clearance is between the legs only: the pair nets' clearance to
        // other copper stays the class's.
        let pair = b.diff_pair_of(p).unwrap();
        assert_eq!(b.rules.class(b.diff_pair(pair).class.unwrap()).diff_pair_clearance, Some(90 * UM));
        let n = b.diff_pair(pair).n;
        assert_eq!(b.required_clearance(LayerId(1), Some(p), Some(n)), 90 * UM);
        assert_eq!(b.required_clearance(LayerId(1), Some(p), Some(d0)), 150 * UM);
        assert_eq!(b.rules.class(b.net(p).class).rule(LayerId(0)).clearance, 150 * UM, "HS class clearance kept");
        // Widths already above the board-wide minimum keep their class.
        assert_eq!(b.net(d0).class, hs);
        let c = b.rules.class(b.net(x).class);
        assert_eq!((c.rule(LayerId(0)).trace_width, c.rule(LayerId(1)).trace_width), (1_500 * UM, 200 * UM));
    }
}
