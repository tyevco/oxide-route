//! KiCad's `skew` rules met on the finished board.
//!
//! A design's `.kicad_dru` `skew` rules are a pass / fail of KiCad's own DRC
//! (`drc::skew_out_of_range` mirrors it over [`Board::skew_rules`]): each net is held to
//! its last matching rule only, in KiCad's length model (`drc::kicad_lengths`). Pairs are
//! phase matched as they are routed, but the stages after routing (optimiser, tuner) still
//! change leg lengths, and lane groups are matched only by the tuner. This stage runs
//! last and only where a rule still fails:
//!
//! 1. each pair whose rule is `within_diff_pairs` and whose legs differ by more than the
//!    rule's `max` gets phase bumps on its shorter leg beside the partner
//!    (`pair::phase_bumps`), serpentines for what they leave (a clone, kept only if the
//!    pair's skew shrinks and no rule's excess grows);
//! 2. each lane group (a `by_length` match group, named after its rule) whose rule fails
//!    is tuned on a clone ([`crate::tune_match_groups`]), kept only if its rule's excess
//!    shrinks and no other rule's grows; pairs are then re-checked as in 1.
//!
//! Neither step may take a pair within its `diff_pair_uncoupled` limit (KiCad's too, DRC
//! `PairUncoupled`) past it: a serpentine on one leg is uncoupled, and every coupled
//! bump's turns cost coupled length (about 3.3 pair pitches a bump; the tuner takes such
//! bumps back itself). A pair already past it fails that rule however long its uncoupled
//! stretch is, so lengthening it changes no rule's outcome there.
//!
//! Excess is what a rule's nets fall short of `longest − max` by, summed (nm). Only
//! `Unfixed` copper is lengthened, so held copper never moves; where every rule passes
//! nothing is touched.

use router_core::Board;
use router_core::LayerId;
use router_core::board::SkewRule;
use router_core::drc::kicad_lengths;
use router_core::ids::NetId;
use router_core::units::MM;

use crate::tune::{GroupTune, TuneOptions, length_dk, lengthen, tune_match_groups};

/// A pair whose legs were matched to its KiCad `within_diff_pairs` rule.
#[derive(Clone, Debug, PartialEq)]
pub struct PairSkewFix {
    /// Rule name.
    pub rule: String,
    /// Pair name.
    pub pair: String,
    /// Leg length difference before and after (mm, KiCad's length model).
    pub before_mm: f64,
    pub after_mm: f64,
    /// Meander cycles inserted.
    pub meanders: usize,
}

/// Result of [`match_skew_rules`].
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SkewReport {
    /// Pairs re-phased.
    pub pairs: Vec<PairSkewFix>,
    /// Lane groups tuned (kept results only).
    pub groups: Vec<GroupTune>,
    /// Nets outside their rule before and after the stage.
    pub failing_before: usize,
    pub failing_after: usize,
}

/// Per-net shortfall (nm) past a rule's `max`: for a group, against its longest net; for
/// `within_diff_pairs`, each pair's shorter leg against the longer.
fn rule_shortfalls(board: &Board, rule: &SkewRule) -> Vec<(NetId, f64)> {
    let len = kicad_lengths(board, &rule.nets);
    let has_copper = |n: &NetId| board.tracks().any(|(_, t)| t.net == *n) || board.vias().any(|(_, v)| v.net == *n);
    let sets: Vec<Vec<NetId>> = if rule.within_diff_pairs {
        board
            .diff_pairs()
            .filter(|(_, d)| rule.nets.contains(&d.p) && rule.nets.contains(&d.n))
            .map(|(_, d)| vec![d.p, d.n])
            .collect()
    } else {
        vec![rule.nets.clone()]
    };
    let mut out = Vec::new();
    for set in sets {
        let set: Vec<NetId> = set.into_iter().filter(has_copper).collect();
        let longest = set.iter().map(|n| len[n]).fold(f64::MIN, f64::max);
        for n in set {
            let over = longest - len[&n] - rule.max as f64;
            if over > 0.0 {
                out.push((n, over));
            }
        }
    }
    out
}

/// Excess of every rule (nm, summed over its nets), in `board.skew_rules` order.
fn excesses(board: &Board) -> Vec<f64> {
    board.skew_rules.iter().map(|r| rule_shortfalls(board, r).iter().map(|x| x.1).sum()).collect()
}

/// Which pairs are past their whole-pair uncoupled limit (KiCad's `diff_pair_uncoupled`,
/// DRC `PairUncoupled`), in `board.diff_pairs()` order.
fn uncoupled_over(board: &Board) -> Vec<bool> {
    board
        .diff_pairs()
        .map(|(_, d)| {
            let class = board.rules.class(d.class.unwrap_or(board.net(d.p).class));
            class
                .max_uncoupled_length
                .is_some_and(|m| router_core::drc::uncoupled_length(board, d.p, d.n).0 > (2 * m) as f64 + 500.0)
        })
        .collect()
}

/// `true` if no pair within its uncoupled limit in `before` is past it in `after`.
fn none_uncoupled(before: &[bool], after: &[bool]) -> bool {
    before.iter().zip(after).all(|(b, a)| *b || !*a)
}

/// Nets outside their rule, over every rule.
fn failing(board: &Board) -> usize {
    board.skew_rules.iter().map(|r| rule_shortfalls(board, r).len()).sum()
}

/// `true` if no rule's excess in `after` exceeds its excess in `before` (0.5 µm slack).
fn none_worse(before: &[f64], after: &[f64]) -> bool {
    before.iter().zip(after).all(|(b, a)| *a <= *b + 500.0)
}

/// Re-phases every pair outside its `within_diff_pairs` rule (module docs, step 1).
fn rephase_pairs(board: &mut Board, snap: router_core::units::Coord, report: &mut SkewReport) {
    for ri in 0..board.skew_rules.len() {
        let rule = board.skew_rules[ri].clone();
        if !rule.within_diff_pairs {
            continue;
        }
        let pairs: Vec<(String, NetId, NetId)> = board
            .diff_pairs()
            .filter(|(_, d)| rule.nets.contains(&d.p) && rule.nets.contains(&d.n))
            .map(|(_, d)| (d.name.clone(), d.p, d.n))
            .collect();
        for (name, p, n) in pairs {
            let skew = |b: &Board| {
                let l = kicad_lengths(b, &[p, n]);
                l[&p] - l[&n]
            };
            let s0 = skew(board);
            if s0.abs() <= rule.max as f64 {
                continue;
            }
            let (short, long) = if s0 < 0.0 { (p, n) } else { (n, p) };
            let (before, unc) = (excesses(board), uncoupled_over(board));
            let mut trial = board.clone();
            // Lengths as delays at one velocity everywhere (as phase matching does).
            let real = trial.stackup().clone();
            *trial.stackup_mut() = real.uniform(length_dk(&real));
            let rate = trial.stackup().layer(LayerId(0)).ps_per_mm() / MM as f64;
            // Phase bumps beside the partner first (the legs stay coupled across them),
            // serpentines on the shorter leg for what they leave.
            let need = s0.abs() * rate;
            let (bumps, added) = crate::pair::phase_bumps(&mut trial, short, long, need, snap);
            let (_, more) = if need - added > rule.max as f64 * rate / 2.0 {
                lengthen(&mut trial, short, need - added, snap)
            } else {
                (0.0, 0)
            };
            let cycles = bumps + more;
            *trial.stackup_mut() = real;
            let s1 = skew(&trial);
            if cycles > 0
                && s1.abs() < s0.abs()
                && none_worse(&before, &excesses(&trial))
                && none_uncoupled(&unc, &uncoupled_over(&trial))
            {
                *board = trial;
                report.pairs.push(PairSkewFix {
                    rule: rule.name.clone(),
                    pair: name,
                    before_mm: s0 / MM as f64,
                    after_mm: s1 / MM as f64,
                    meanders: cycles,
                });
            }
        }
    }
}

/// Meets the board's KiCad skew rules where they still fail (module docs). `groups`
/// also tunes failing lane groups. Boards without skew rules, or whose rules all pass,
/// are left untouched.
pub fn match_skew_rules(board: &mut Board, opts: &TuneOptions, groups: bool) -> SkewReport {
    let mut report = SkewReport { failing_before: failing(board), ..SkewReport::default() };
    if report.failing_before == 0 {
        return report;
    }
    let snap = opts.snap.max(1);
    rephase_pairs(board, snap, &mut report);
    if groups {
        for ri in 0..board.skew_rules.len() {
            let rule = board.skew_rules[ri].clone();
            let is_group = board.match_groups.iter().any(|g| g.name == rule.name && g.by_length);
            if rule.within_diff_pairs || !is_group || rule_shortfalls(board, &rule).is_empty() {
                continue;
            }
            let (before, unc) = (excesses(board), uncoupled_over(board));
            let mut trial = board.clone();
            let o = TuneOptions { groups: Some(vec![rule.name.clone()]), ..opts.clone() };
            let tuned = tune_match_groups(&mut trial, &o);
            let after = excesses(&trial);
            // A real gain only (beyond the 0.5 µm slack `none_worse` grants): a tuner
            // pass that merely re-splits tracks changes copper for nothing.
            if after[ri] < before[ri] - 500.0
                && none_worse(&before, &after)
                && none_uncoupled(&unc, &uncoupled_over(&trial))
            {
                *board = trial;
                report.groups.extend(tuned.groups);
            }
        }
        rephase_pairs(board, snap, &mut report);
    }
    report.failing_after = failing(board);
    report
}

#[cfg(test)]
mod tests {
    use super::*;
    use router_core::board::MatchGroup;
    use router_core::rules::{LayerRule, NetClass, Rules};
    use router_core::{FixedState, Point, Polygon, Rect, Stackup};

    fn board() -> Board {
        let rules = Rules::new(NetClass::new("default", LayerRule::diff(100_000, 200_000, 100_000)));
        let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(40 * MM, 40 * MM)));
        Board::new("t", Stackup::kicad_signal(2), rules, outline)
    }

    fn track(b: &mut Board, net: NetId, y: i64, x0: i64, x1: i64) {
        b.add_track(net, LayerId(0), Point::new(x0, y), Point::new(x1, y), 100_000, FixedState::Unfixed).unwrap();
    }

    #[test]
    fn a_pair_outside_its_rule_is_rephased_on_its_shorter_leg() {
        let mut b = board();
        let (p, n) = (b.add_net("D_P", None).unwrap(), b.add_net("D_N", None).unwrap());
        b.add_diff_pair("D", p, n, None).unwrap();
        track(&mut b, p, 20 * MM, 5 * MM, 35 * MM);
        track(&mut b, n, 20 * MM + 300_000, 5 * MM, 34 * MM);
        b.skew_rules.push(SkewRule { name: "intra".into(), nets: vec![p, n], max: 100_000, within_diff_pairs: true });
        assert_eq!(failing(&b), 1);
        let r = match_skew_rules(&mut b, &TuneOptions { snap: 1000, ..TuneOptions::default() }, true);
        assert_eq!((r.failing_before, r.failing_after), (1, 0), "{r:?}");
        assert_eq!(r.pairs.len(), 1);
        let l = kicad_lengths(&b, &[p, n]);
        assert!((l[&p] - l[&n]).abs() <= 100_000.0, "{l:?}");
        // P is untouched: only the shorter leg was lengthened.
        assert_eq!(l[&p], 30.0 * MM as f64);
        // By phase bumps away from P, at most twice the pair's gap high, so the legs stay
        // coupled across them.
        let top = b.tracks().filter(|(_, t)| t.net == n).map(|(_, t)| t.seg.a.y.max(t.seg.b.y)).max().unwrap();
        assert!(top > 20 * MM + 300_000 && top <= 20 * MM + 300_000 + 400_000, "{top}");
    }

    #[test]
    fn a_failing_lane_group_is_tuned_and_a_passing_board_is_untouched() {
        let mut b = board();
        let (x, y) = (b.add_net("A", None).unwrap(), b.add_net("B", None).unwrap());
        track(&mut b, x, 10 * MM, 5 * MM, 35 * MM);
        track(&mut b, y, 30 * MM, 5 * MM, 31 * MM);
        let fastest = b.stackup().layer(LayerId(0)).ps_per_mm();
        b.match_groups.push(MatchGroup {
            name: "lanes".into(),
            reference: None,
            nets: vec![x, y],
            tolerance_ps: 0.5 * fastest,
            meander_gap_multiplier: 3.0,
            by_length: true,
        });
        b.skew_rules.push(SkewRule { name: "lanes".into(), nets: vec![x, y], max: 500_000, within_diff_pairs: false });
        let opts = TuneOptions { snap: 1000, ..TuneOptions::default() };
        let tracks = b.tracks().count();
        // Without `groups` the lane group is left alone.
        let r = match_skew_rules(&mut b, &opts, false);
        assert_eq!((r.failing_before, r.failing_after, b.tracks().count()), (1, 1, tracks));
        let r = match_skew_rules(&mut b, &opts, true);
        assert_eq!((r.failing_before, r.failing_after), (1, 0), "{r:?}");
        assert_eq!(r.groups.len(), 1);
        // Every rule passes now: nothing more is done.
        let tracks = b.tracks().count();
        let r = match_skew_rules(&mut b, &opts, true);
        assert_eq!((r.failing_before, r.groups.len(), b.tracks().count()), (0, 0, tracks));
    }
}
