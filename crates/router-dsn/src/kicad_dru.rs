//! KiCad custom design rules (`.kicad_dru`): the constraints oxide-route routes by.
//!
//! A rules file is a list of `(rule "name" (condition "…") (constraint …) …)`. KiCad's
//! condition language is a small expression language over the two items being checked;
//! this reader takes the forms that select *nets* and nothing else:
//!
//! | Condition term | Selects |
//! |---|---|
//! | `A.inDiffPair('GLOB')` | nets of a differential pair whose name matches |
//! | `A.NetName == 'GLOB'` | nets whose name matches |
//! | `A.NetClass == 'NAME'`, `A.hasNetclass('NAME')` | nets of that class |
//!
//! joined with `||`. Of the constraints, these are applied:
//!
//! | Constraint | Becomes |
//! |---|---|
//! | `diff_pair_gap (min/opt/max)` | the pair's coupled gap, moved into the range |
//! | `diff_pair_uncoupled (max)` | `max_uncoupled_length` (half of it per end) |
//! | `skew (max) (within_diff_pairs)` | `intra_pair_skew_tolerance_ps` |
//! | `length (min/max)` | a [`LengthWindow`] |
//!
//! Pair constraints land in a class derived from the pair's own (`DiffPair::class`), so
//! the nets keep their class for everything else. Later rules override earlier ones, as in
//! KiCad. Anything else (other conditions, other constraints) is reported as a warning
//! and left alone: reading rules never fails.

use std::collections::HashMap;

use router_core::Board;
use router_core::board::LengthWindow;
use router_core::ids::{DiffPairId, NetClassId, NetId};
use router_core::layer::LayerKind;
use router_core::units::Coord;

use crate::constraints::glob_match;
use crate::error::Diagnostic;
use crate::sexpr::{self, List};
use crate::units::parse_scaled;

/// Which nets a rule applies to.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Selector {
    /// Nets of a differential pair whose name matches the glob.
    InDiffPair(String),
    /// Nets whose name matches the glob.
    NetName(String),
    /// Nets of the class.
    NetClass(String),
}

/// A `min` / `opt` / `max` triple (nm).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Range {
    /// `(min …)`.
    pub min: Option<Coord>,
    /// `(opt …)`.
    pub opt: Option<Coord>,
    /// `(max …)`.
    pub max: Option<Coord>,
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
}

/// One rule, as far as it was understood.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Rule {
    /// Rule name.
    pub name: String,
    /// Nets it selects (any of).
    pub selectors: Vec<Selector>,
    /// Constraints to apply.
    pub constraints: Vec<Constraint>,
}

/// A parsed rules file.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct CustomRules {
    /// Rules with at least one applicable constraint, in file order.
    pub rules: Vec<Rule>,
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

/// The net selectors of a condition, or `None` if it says anything else.
fn selectors(condition: &str) -> Option<Vec<Selector>> {
    if condition.contains("&&") {
        return None;
    }
    condition
        .split("||")
        .map(|term| {
            let mut t = term.trim();
            while let Some(inner) = t.strip_prefix('(').and_then(|x| x.strip_suffix(')')) {
                t = inner.trim();
            }
            call_arg(t, "A.inDiffPair")
                .map(|g| Selector::InDiffPair(g.to_owned()))
                .or_else(|| eq_arg(t, "A.NetName").map(|g| Selector::NetName(g.to_owned())))
                .or_else(|| eq_arg(t, "A.NetClass").map(|g| Selector::NetClass(g.to_owned())))
                .or_else(|| call_arg(t, "A.hasNetclass").map(|g| Selector::NetClass(g.to_owned())))
        })
        .collect()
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
        let condition = rule.child("condition").and_then(|c| c.atom(0)).map(|a| a.text);
        match condition.map(selectors) {
            Some(Some(selectors)) => out.rules.push(Rule { name, selectors, constraints }),
            Some(None) => warn(
                &mut out.warnings,
                format!(
                    "custom rule `{name}`: condition not understood, rule not applied (only net selectors joined by ||)"
                ),
            ),
            None => warn(&mut out.warnings, format!("custom rule `{name}`: no condition, rule not applied")),
        }
    }
    out
}

/// Pair limits collected from the rules that select a pair.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
struct PairLimits {
    gap: (Option<Coord>, Option<Coord>, Option<Coord>),
    uncoupled: Option<Coord>,
    skew: Option<Coord>,
}

/// Applies the rules to `board` (differential pairs are inferred from net names first, as
/// KiCad does). Returns what could not be applied.
pub fn apply_custom_rules(board: &mut Board, rules: &CustomRules) -> Vec<Diagnostic> {
    let mut warnings = Vec::new();
    if rules.rules.is_empty() {
        return warnings;
    }
    board.infer_diff_pairs();
    let nets: Vec<(NetId, String, String)> =
        board.nets().map(|(id, n)| (id, n.name.clone(), board.rules.class(n.class).name.clone())).collect();
    let selected = |board: &Board, rule: &Rule| -> Vec<NetId> {
        nets.iter()
            .filter(|(id, name, class)| {
                rule.selectors.iter().any(|s| match s {
                    Selector::InDiffPair(g) => board.diff_pair_of(*id).is_some() && glob_match(g, name),
                    Selector::NetName(g) => glob_match(g, name),
                    Selector::NetClass(c) => c == class,
                })
            })
            .map(|(id, _, _)| *id)
            .collect()
    };
    let mut limits: HashMap<DiffPairId, PairLimits> = HashMap::new();
    let mut order: Vec<DiffPairId> = Vec::new();
    for rule in &rules.rules {
        let hit = selected(board, rule);
        if hit.is_empty() {
            warn(&mut warnings, format!("custom rule `{}` selects no net", rule.name));
            continue;
        }
        let mut pairs: Vec<DiffPairId> = hit.iter().filter_map(|&n| board.diff_pair_of(n)).collect();
        pairs.dedup();
        for c in &rule.constraints {
            let mut on_pairs = |f: &dyn Fn(&mut PairLimits)| {
                if pairs.is_empty() {
                    warn(&mut warnings, format!("custom rule `{}`: no differential pair among its nets", rule.name));
                }
                for &p in &pairs {
                    if !order.contains(&p) {
                        order.push(p);
                    }
                    f(limits.entry(p).or_default());
                }
            };
            match *c {
                Constraint::DiffPairGap(r) => on_pairs(&|l| l.gap = (r.min, r.opt, r.max)),
                Constraint::DiffPairUncoupled(max) => on_pairs(&|l| l.uncoupled = Some(max)),
                Constraint::Skew { max, within_diff_pairs: true } => on_pairs(&|l| l.skew = Some(max)),
                Constraint::Skew { within_diff_pairs: false, .. } => warn(
                    &mut warnings,
                    format!("custom rule `{}`: skew across nets not applied (only within_diff_pairs)", rule.name),
                ),
                Constraint::Length(r) => {
                    // A later rule replaces an earlier window on the same nets.
                    for w in &mut board.length_windows {
                        w.nets.retain(|n| !hit.contains(n));
                    }
                    board.length_windows.retain(|w| !w.nets.is_empty());
                    board.length_windows.push(LengthWindow {
                        name: rule.name.clone(),
                        nets: hit.clone(),
                        min: r.min,
                        max: r.max,
                    });
                }
            }
        }
    }

    // One derived class per (base class, limits).
    let signal: Vec<_> = {
        let st = board.stackup();
        st.ids().filter(|&l| st.layer(l).kind == LayerKind::Signal).collect()
    };
    let fastest = signal.iter().map(|&l| board.stackup().layer(l).ps_per_mm()).fold(f64::INFINITY, f64::min);
    let mut derived: HashMap<(NetClassId, PairLimits), NetClassId> = HashMap::new();
    for pair in order {
        let lim = limits[&pair];
        let d = board.diff_pair(pair);
        let (base, pair_name) = (d.class.unwrap_or(board.net(d.p).class), d.name.clone());
        let id = match derived.get(&(base, lim)) {
            Some(&id) => id,
            None => {
                let mut class = board.rules.class(base).clone();
                let stem = format!("{}+rules", class.name);
                class.name = (1..)
                    .map(|k| if k == 1 { stem.clone() } else { format!("{stem}{k}") })
                    .find(|n| board.rules.class_by_name(n).is_none())
                    .expect("a free class name");
                let (min, opt, max) = lim.gap;
                let fit = |gap: Option<Coord>| -> Option<Coord> {
                    let g = opt.or(gap).or(min)?;
                    let g = min.map_or(g, |m| g.max(m));
                    Some(max.map_or(g, |m| g.min(m)))
                };
                if lim.gap != (None, None, None) {
                    for &l in &signal {
                        let mut r = class.rule(l);
                        if r.diff_pair_gap != fit(r.diff_pair_gap) {
                            r.diff_pair_gap = fit(r.diff_pair_gap);
                            class.set_layer_rule(l, r);
                        }
                    }
                    class.default_rule.diff_pair_gap = fit(class.default_rule.diff_pair_gap);
                }
                // KiCad limits the pair's whole uncoupled length; ours is per end.
                if let Some(u) = lim.uncoupled {
                    class.max_uncoupled_length = Some(class.max_uncoupled_length.map_or(u / 2, |m| m.min(u / 2)));
                }
                // A length on the fastest layer is the tightest reading of it as a delay.
                if let Some(s) = lim.skew.filter(|_| fastest.is_finite()) {
                    let ps = s as f64 / 1e6 * fastest;
                    class.intra_pair_skew_tolerance_ps =
                        Some(class.intra_pair_skew_tolerance_ps.map_or(ps, |t| t.min(ps)));
                }
                let id = board.rules.add_class(class);
                derived.insert((base, lim), id);
                id
            }
        };
        if board.rules.class(id).default_rule.diff_pair_gap.is_none() {
            warn(&mut warnings, format!("pair `{pair_name}`: custom rules give it no gap, it routes uncoupled"));
        }
        board.set_diff_pair_class(pair, Some(id));
    }
    warnings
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
            [Constraint::Length(Range { min: None, opt: None, max: Some(25_400 * UM) })]
        );
        // The clearance rule and the track width are reported, not applied.
        let text: Vec<&str> = r.warnings.iter().map(|w| w.message.as_str()).collect();
        assert!(text.iter().any(|w| w.contains("`hv`") && w.contains("clearance")), "{text:?}");
        assert!(text.iter().any(|w| w.contains("`thin`") && w.contains("track_width")), "{text:?}");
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
        assert!(warnings.is_empty(), "{warnings:?}");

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
        let r = parse_custom_rules("(version 1)\n(rule \"x\" (constraint length (min 1mm)))");
        assert!(r.rules.is_empty());
        assert!(r.warnings[0].message.contains("no condition"));
    }
}
