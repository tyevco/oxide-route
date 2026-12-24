//! KiCad's `skew` rule: lengths as KiCad's DRC measures them, and the
//! `skew_out_of_range` check over [`Board::skew_rules`].
//!
//! KiCad (10) measures a net for its matched-length DRC as the length of its tracks plus
//! each via's barrel between the outermost layers the net's copper uses at it (a via
//! joining one layer counts nothing; an outer copper layer counts in full, an inner one to
//! its middle). Copper counts centre to centre, but where a run of tracks on one layer ends
//! on the centre of a pad or via, what it does inside that copper counts as the straight
//! way from the centre to where it first leaves it: a breakout that winds inside its own
//! via is shorter than its tracks. An end off a pad's centre is not touched, nor a run
//! passing through a pad or via. (All measured with `kicad-cli` on small boards.) A skew rule
//! then compares every net of the rule (or the two legs of each pair, with
//! `within_diff_pairs`) with the longest and reports each net shorter by more than `max`.

use std::collections::HashMap;

use super::*;
use crate::board::{Track, Via};
use crate::ids::NetId;

/// Where a net's skew warning points: an item of it, its layer and a position.
type Anchor = (ItemRef, Option<LayerId>, Point);

/// Lengths (nm) of the given nets in KiCad's model (module docs). Nets without copper
/// measure 0.
pub fn kicad_lengths(board: &Board, nets: &[NetId]) -> HashMap<NetId, f64> {
    let mut of: HashMap<NetId, NetCopper<'_>> = nets.iter().map(|&n| (n, NetCopper::default())).collect();
    for (_, t) in board.tracks() {
        if let Some(c) = of.get_mut(&t.net) {
            c.tracks.push(t);
        }
    }
    for (_, v) in board.vias() {
        if let Some(c) = of.get_mut(&v.net) {
            c.vias.push(v);
        }
    }
    of.into_iter().map(|(n, c)| (n, c.copper(board, n) + c.barrels(board, n))).collect()
}

/// A net's tracks and vias.
#[derive(Default)]
struct NetCopper<'a> {
    tracks: Vec<&'a Track>,
    vias: Vec<&'a Via>,
}

impl NetCopper<'_> {
    /// Tracks centre to centre, but for the way out of the pads and vias a run of tracks
    /// ends on, which counts straight.
    fn copper(&self, board: &Board, net: NetId) -> f64 {
        let mut at: HashMap<(LayerId, Point), Vec<usize>> = HashMap::new();
        for (k, t) in self.tracks.iter().enumerate() {
            at.entry((t.layer, t.seg.a)).or_default().push(k);
            at.entry((t.layer, t.seg.b)).or_default().push(k);
        }
        let other = |k: usize, p: Point| {
            let s = self.tracks[k].seg;
            if s.a == p { s.b } else { s.a }
        };
        let mut done = vec![false; self.tracks.len()];
        let mut sum = 0.0;
        for k0 in 0..self.tracks.len() {
            let (l, seg) = (self.tracks[k0].layer, self.tracks[k0].seg);
            // The run of tracks is walked once, from one of its ends.
            let end = |p: Point| at[&(l, p)].len() != 2;
            let Some(first) = [seg.a, seg.b].into_iter().find(|&p| end(p)).filter(|_| !done[k0]) else { continue };
            let (mut line, mut k) = (vec![first], k0);
            loop {
                done[k] = true;
                let q = other(k, line[line.len() - 1]);
                line.push(q);
                match at[&(l, q)][..] {
                    [i, j] if done[i] != done[j] => k = if done[i] { j } else { i },
                    _ => break,
                }
            }
            for _ in 0..2 {
                if at[&(l, line[0])].len() == 1
                    && let Some(shape) = self.landing(board, net, l, line[0])
                {
                    leave_straight(&mut line, shape);
                }
                line.reverse();
            }
            sum += line.windows(2).map(|w| (w[1] - w[0]).length()).sum::<f64>();
        }
        // Closed loops.
        sum + self.tracks.iter().zip(&done).filter(|x| !x.1).map(|(t, _)| (t.seg.b - t.seg.a).length()).sum::<f64>()
    }

    /// The copper on `l` of the pad of the net centred on `p`, else of its via there.
    fn landing<'b>(&'b self, board: &'b Board, net: NetId, l: LayerId, p: Point) -> Option<&'b Shape> {
        let pads = board.net(net).pads.iter().map(|&x| board.pad(x)).filter(|x| x.position == p);
        let vias = self.vias.iter().filter(|v| v.position == p);
        pads.filter_map(|x| x.shape_on(l)).next().or_else(|| vias.filter_map(|v| v.shape_on(l)).next())
    }

    /// Via barrels between the outermost layers used at each via: an outer copper layer is
    /// passed in full, an inner one to its middle.
    fn barrels(&self, board: &Board, net: NetId) -> f64 {
        let st = board.stackup();
        let half = |l: LayerId| {
            let outer = l.idx() == 0 || l.idx() + 1 == st.len();
            if outer { st.layer(l).copper_thickness.unwrap_or(0) / 2 } else { 0 }
        };
        let barrel = |v: &&Via| {
            let on = |t: &&&Track| t.seg.a == v.position || t.seg.b == v.position;
            let mut used: Vec<LayerId> = self.tracks.iter().filter(on).map(|t| t.layer).collect();
            for &p in &board.net(net).pads {
                let pad = board.pad(p);
                used.extend(pad.shapes.iter().filter(|(_, s)| s.contains_point(v.position)).map(|(l, _)| *l));
            }
            let (Some(first), Some(last)) = (v.layers.first(), v.layers.last()) else { return 0.0 };
            let (lo, hi) = used.iter().fold((u8::MAX, u8::MIN), |(lo, hi), l| (lo.min(l.0), hi.max(l.0)));
            let (lo, hi) = (LayerId(lo.max(first.0)), LayerId(hi.min(last.0)));
            if lo < hi { ((st.layer_z(hi) - st.layer_z(lo)).abs() + half(lo) + half(hi)) as f64 } else { 0.0 }
        };
        self.vias.iter().map(barrel).sum()
    }
}

/// Replaces what `line` does inside `shape`, which it starts in the middle of, by the
/// straight way to where it first leaves it. A line that never leaves stays as it is.
fn leave_straight(line: &mut Vec<Point>, shape: &Shape) {
    let Some(k) = line.iter().position(|&p| !shape.contains_point(p)).filter(|&k| k > 0) else { return };
    let (mut inside, mut out) = (line[k - 1], line[k]);
    while (out.x - inside.x).abs().max((out.y - inside.y).abs()) > 1 {
        let m = inside.midpoint(out);
        if shape.contains_point(m) {
            inside = m;
        } else {
            out = m;
        }
    }
    line.splice(1..k, [inside]);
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
