//! Two-item rule conditions (KiCad custom rules that test both items of a pair, `A.*` and
//! `B.*`): what an item is (type, pad kind and number, footprint, net) and where it lies
//! (enclosed by or intersecting a named rule area). Names are resolved when the rules
//! are loaded; pad numbers and area names are matched here.

use serde::{Deserialize, Serialize};

use crate::geom::Shape;
use crate::ids::{ComponentId, NetId, PadId};
use crate::layer::LayerSet;
use crate::units::Coord;

/// Glob match with `*` (any run) and `?` (one character).
pub fn glob_match(pattern: &str, text: &str) -> bool {
    // Without wildcards the match below is equality; on ASCII a char is a byte. Neither
    // shortcut changes the answer, they only spare the allocations on hot paths (pour
    // rules are matched per item per raster).
    if !pattern.contains(['*', '?']) {
        return pattern == text;
    }
    if pattern.is_ascii() && text.is_ascii() {
        return glob_slices(pattern.as_bytes(), text.as_bytes(), b'*', b'?');
    }
    let p: Vec<char> = pattern.chars().collect();
    let t: Vec<char> = text.chars().collect();
    glob_slices(&p, &t, '*', '?')
}

/// [`glob_match`] over symbols, `star` matching any run and `one` any single symbol.
fn glob_slices<T: PartialEq + Copy>(p: &[T], t: &[T], star_sym: T, one: T) -> bool {
    let (mut pi, mut ti) = (0, 0);
    let mut star: Option<(usize, usize)> = None;
    while ti < t.len() {
        if pi < p.len() && (p[pi] == one || p[pi] == t[ti]) {
            pi += 1;
            ti += 1;
        } else if pi < p.len() && p[pi] == star_sym {
            star = Some((pi, ti));
            pi += 1;
        } else if let Some((sp, st)) = star {
            pi = sp + 1;
            ti = st + 1;
            star = Some((sp, st + 1));
        } else {
            return false;
        }
    }
    p[pi..].iter().all(|&c| c == star_sym)
}

/// Kind of a copper item, as KiCad's `A.Type` names it.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum ItemKind {
    /// `'Track'`.
    Track,
    /// `'Via'`.
    Via,
    /// `'Pad'`.
    Pad,
    /// `'Zone'`.
    Zone,
}

/// One condition on one item.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum ItemCond {
    /// `X.Type == 'K'`.
    Kind(ItemKind),
    /// `X.Type != 'K'`.
    NotKind(ItemKind),
    /// `X.Pad_Type == 'SMD'`: a pad without a drill.
    SmdPad,
    /// `X.Pad_Number == 'GLOB'` (pads only).
    PadNumber(String),
    /// `X.Pad_Number != 'GLOB'` (true for items that are not pads).
    NotPadNumber(String),
    /// `X.memberOfFootprint('REF')`: a pad of one of these parts.
    Footprint(Vec<ComponentId>),
    /// `X.enclosedByArea('GLOB')` / `insideArea`: the whole item inside a rule area of
    /// that name.
    EnclosedBy(String),
    /// `X.intersectsArea('GLOB')`: the item touches a rule area of that name.
    Intersects(String),
    /// On one of these nets.
    Nets(Vec<NetId>),
    /// On none of these nets (copper without a net counts as not on them).
    NotNets(Vec<NetId>),
}

/// What a condition sees of an item: placed copper, or a router probe.
#[derive(Clone, Copy, Debug)]
pub struct ItemView<'a> {
    /// Kind.
    pub kind: ItemKind,
    /// Net.
    pub net: Option<NetId>,
    /// The pad, for pads.
    pub pad: Option<PadId>,
    /// Copper on the layer being checked.
    pub shape: &'a Shape,
}

/// A clearance between two items that meet one alternative's conditions, either way round
/// (KiCad tests `A` / `B` conditions both ways); the last matching rule wins.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PairRule {
    /// Rule name, for reports.
    pub name: String,
    /// Layers (`None`: every layer).
    pub layers: Option<LayerSet>,
    /// Any of: (conditions on one item, conditions on the other).
    pub alternatives: Vec<(Vec<ItemCond>, Vec<ItemCond>)>,
    /// The clearance (nm).
    pub clearance: Coord,
}

#[cfg(test)]
mod tests {
    use super::glob_match;

    /// The shortcuts (no wildcard; ASCII) answer as the general match does.
    #[test]
    fn glob_shortcuts_agree() {
        for (p, t, want) in [
            ("B1", "B1", true),
            ("B1", "B12", false),
            ("", "", true),
            ("", "x", false),
            ("A?", "A7", true),
            ("*_N", "CLK_N", true),
            ("a*b*c", "a__b__b_c", true),
            ("a*b*c", "a__b__b_d", false),
            ("Ω*", "Ωmega", true),
            ("?mega", "Ωmega", true),
            ("Ωmega", "Ωmega", true),
            ("Ω?", "Ω", false),
        ] {
            assert_eq!(glob_match(p, t), want, "{p} {t}");
        }
    }
}
