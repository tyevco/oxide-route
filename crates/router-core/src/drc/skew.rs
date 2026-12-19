//! KiCad's `skew` rule: lengths as KiCad's DRC measures them, and the
//! `skew_out_of_range` check over [`Board::skew_rules`].
//!
//! KiCad (10) measures a net for its matched-length DRC as the length of its tracks plus
//! each via's barrel between the outermost layers the net's copper uses at it (a via
//! joining one layer counts nothing), copper centre to centre. Runs into pads are not
//! clipped at the pad's edge: on a designed board whose legs end one on a through-hole
//! pad's anchor and one off it, KiCad passes a pair that clipping would fail. A skew rule
//! then compares every net of the rule (or the two legs of each pair, with
//! `within_diff_pairs`) with the longest and reports each net shorter by more than `max`.

use std::collections::{HashMap, HashSet};

use super::*;
use crate::ids::NetId;

/// Where a net's skew warning points: an item of it, its layer and a position.
type Anchor = (ItemRef, Option<LayerId>, Point);

/// Lengths (nm) of the given nets in KiCad's model (module docs). Nets without copper
/// measure 0.
pub fn kicad_lengths(board: &Board, nets: &[NetId]) -> HashMap<NetId, f64> {
    let want: HashSet<NetId> = nets.iter().copied().collect();
    let mut out: HashMap<NetId, f64> = nets.iter().map(|&n| (n, 0.0)).collect();
    // Layers touched per (net, point).
    let mut touch: HashMap<(NetId, Point), Vec<LayerId>> = HashMap::new();
    for (_, t) in board.tracks() {
        if !want.contains(&t.net) {
            continue;
        }
        *out.get_mut(&t.net).expect("wanted") += (t.seg.b - t.seg.a).length();
        for p in [t.seg.a, t.seg.b] {
            touch.entry((t.net, p)).or_default().push(t.layer);
        }
    }
    // Via barrels between the outermost layers used at each via.
    let st = board.stackup();
    for (_, v) in board.vias() {
        if !want.contains(&v.net) {
            continue;
        }
        let mut used: Vec<LayerId> = touch.get(&(v.net, v.position)).cloned().unwrap_or_default();
        for &p in &board.net(v.net).pads {
            let pad = board.pad(p);
            used.extend(pad.shapes.iter().filter(|(_, s)| s.contains_point(v.position)).map(|(l, _)| *l));
        }
        let (Some(first), Some(last)) = (v.layers.first(), v.layers.last()) else { continue };
        let (lo, hi) = used.iter().fold((u8::MAX, u8::MIN), |(lo, hi), l| (lo.min(l.0), hi.max(l.0)));
        let (lo, hi) = (lo.max(first.0), hi.min(last.0));
        if lo < hi {
            *out.get_mut(&v.net).expect("wanted") += (st.layer_z(LayerId(hi)) - st.layer_z(LayerId(lo))).abs() as f64;
        }
    }
    out
}

/// KiCad's `skew_out_of_range` from the board's own skew rules ([`Board::skew_rules`]):
/// each net of a rule (each leg of a pair, with `within_diff_pairs`) shorter than the
/// longest by more than the rule's `max`, in KiCad's length model ([`kicad_lengths`]).
/// Nets without copper take no part, as in KiCad.
pub fn skew_out_of_range(board: &Board) -> Vec<Violation> {
    let mut out = Vec::new();
    for rule in &board.skew_rules {
        let len = kicad_lengths(board, &rule.nets);
        let item = |net: NetId| {
            board
                .tracks()
                .find(|(_, t)| t.net == net)
                .map(|(id, t)| (ItemRef::Track(id), Some(t.layer), t.seg.a))
                .or_else(|| {
                    board.vias().find(|(_, v)| v.net == net).map(|(id, v)| (ItemRef::Via(id), None, v.position))
                })
        };
        let sets: Vec<Vec<NetId>> = if rule.within_diff_pairs {
            board
                .diff_pairs()
                .filter(|(_, d)| rule.nets.contains(&d.p) && rule.nets.contains(&d.n))
                .map(|(_, d)| vec![d.p, d.n])
                .collect()
        } else {
            vec![rule.nets.clone()]
        };
        for set in sets {
            let set: Vec<(NetId, Anchor)> = set.into_iter().filter_map(|n| item(n).map(|i| (n, i))).collect();
            let Some(&(longest, _)) = set.iter().max_by(|a, b| len[&a.0].total_cmp(&len[&b.0])) else { continue };
            for &(net, (a, layer, location)) in &set {
                let skew = len[&longest] - len[&net];
                if skew <= rule.max as f64 {
                    continue;
                }
                out.push(Violation {
                    kind: ViolationKind::SkewOutOfRange,
                    layer,
                    a,
                    b: None,
                    location,
                    required: rule.max,
                    actual: skew / 1e6,
                    message: format!(
                        "skew out of range: {} {:.3} mm is {:.3} mm shorter than {} ({:.3} mm; rule `{}` max {:.3} mm{})",
                        board.net(net).name,
                        len[&net] / 1e6,
                        skew / 1e6,
                        board.net(longest).name,
                        len[&longest] / 1e6,
                        rule.name,
                        rule.max as f64 / 1e6,
                        if rule.within_diff_pairs { ", within pairs" } else { "" },
                    ),
                });
            }
        }
    }
    out
}
