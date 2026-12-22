//! KiCad's `skew` rules met on the finished board.
//!
//! A design's `.kicad_dru` `skew` rules are a pass / fail of KiCad's own DRC
//! (`drc::skew_out_of_range` mirrors it over [`Board::skew_rules`]): each net is held to
//! its last matching rule only, in KiCad's length model (`drc::kicad_lengths`). Pairs are
//! phase matched as they are routed, but the stages after routing (optimiser, tuner) still
//! change leg lengths, and lane groups are matched only by the tuner. This stage runs
//! last and only where a rule still fails or a pair is past its uncoupled limit:
//!
//! 0. the pairs of each failing lane group, then every other pair past its
//!    `diff_pair_uncoupled` limit, are redrawn with fewer turns ([`crate::respan`]) and
//!    phase matched again, and the lane group is tuned, which now has coupled length to
//!    spend and straight runs to bump. On a clone, kept only if a rule's excess or the
//!    pairs' uncoupled excess shrinks and no rule's excess, no pour's islands and no
//!    `drc::check` kind (against the board the stage was given) gets worse. Only pairs
//!    matched in length (`length_held`): one matched in delay (sidecar) or held in a
//!    length window stays as it is;
//! 1. each pair whose rule is `within_diff_pairs` and whose legs differ by more than the
//!    rule's `max` gets phase bumps on its shorter leg beside the partner
//!    (`pair::phase_bumps`), serpentines for what they leave (a clone, kept only if the
//!    pair's skew shrinks and no rule's excess grows);
//! 2. each lane group (a `by_length` match group, named after its rule) whose rule fails
//!    is tuned on a clone ([`crate::tune_match_groups`]), kept only if its rule's excess
//!    shrinks and no other rule's grows; pairs are then re-checked as in 1.
//!
//! No step may take a pair within its `diff_pair_uncoupled` limit (KiCad's too, DRC
//! `PairUncoupled`) past it: a serpentine on one leg is uncoupled, and every coupled
//! bump's turns cost coupled length (about 3.3 pair pitches a bump; the tuner takes such
//! bumps back itself). A pair already past it fails that rule however long its uncoupled
//! stretch is, so lengthening it changes no rule's outcome there.
//!
//! Excess is what a rule's nets fall short of `longest − max` by, summed (nm). Only
//! `Unfixed` copper is redrawn or lengthened, so held copper never moves; where every rule
//! passes and every pair is within its uncoupled limit nothing is touched.

use std::collections::{BTreeMap, BTreeSet};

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

/// A pair redrawn with fewer turns ([`crate::respan`]).
#[derive(Clone, Debug, PartialEq)]
pub struct PairRedraw {
    /// Pair name.
    pub pair: String,
    /// Corners removed from its legs (phase bumps included).
    pub corners: usize,
    /// Uncoupled length before and after (mm, KiCad's measure), group tuning included.
    pub uncoupled_before_mm: f64,
    pub uncoupled_after_mm: f64,
}

/// Result of [`match_skew_rules`].
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SkewReport {
    /// Pairs redrawn with fewer turns (kept results only).
    pub redrawn: Vec<PairRedraw>,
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

/// How closely (nm) a pair held to a KiCad length skew must match its legs: a quarter of
/// its lane group's limit or its class's pair limit, the tighter (as routing phase matches
/// it). `None` for a pair matched in delay (a sidecar tolerance or match group, or no
/// rule) and for one with an absolute length window, which a shorter route could leave.
fn length_held(board: &Board, p: NetId, n: NetId) -> Option<f64> {
    let class =
        board.rules.class(board.diff_pair_of(p).and_then(|d| board.diff_pair(d).class).unwrap_or(board.net(p).class));
    if class.intra_pair_skew_tolerance_ps.is_some() && class.intra_pair_skew_nm.is_none() {
        return None;
    }
    let timed = board.match_groups.iter().filter(|g| !g.by_length).flat_map(|g| g.nets.iter().chain(&g.reference));
    if timed.chain(board.length_windows.iter().flat_map(|w| &w.nets)).any(|x| *x == p || *x == n) {
        return None;
    }
    let group =
        [p, n].iter().filter_map(|&x| board.skew_rule_of(x).filter(|r| !r.within_diff_pairs).map(|r| r.max / 4)).min();
    group.into_iter().chain(class.intra_pair_skew_nm).min().map(|m| m as f64)
}

/// Violation and warning counts by kind.
fn kinds(r: &router_core::drc::DrcReport) -> BTreeMap<String, usize> {
    let mut m = BTreeMap::new();
    for v in r.violations.iter().chain(&r.warnings) {
        *m.entry(format!("{:?}", v.kind)).or_default() += 1;
    }
    m
}

/// Redraws `pairs` with fewer turns ([`crate::respan::straighten_pair`]) and matches their
/// legs again, on a clone; tunes `group`; and keeps it all only if a rule's excess or the
/// pairs' uncoupled excess shrinks and nothing gets worse (module docs, step 0).
fn redraw(
    board: &mut Board,
    pairs: &[(NetId, NetId)],
    group: Option<&SkewRule>,
    opts: &TuneOptions,
    base: &mut Option<BTreeMap<String, usize>>,
    report: &mut SkewReport,
) -> bool {
    let snap = opts.snap.max(1);
    let mut trial = board.clone();
    let mut moved: Vec<(NetId, NetId, usize)> = Vec::new();
    for &(p, n) in pairs {
        let Some(max) = length_held(board, p, n) else { continue };
        let mut one = trial.clone();
        let corners = crate::respan::straighten_pair(&mut one, p, n, snap);
        if corners == 0 {
            continue;
        }
        let was = kicad_lengths(&trial, &[p, n]);
        let (_, left) = crate::respan::rephase(&mut one, p, n, snap);
        let unc = |b: &Board| router_core::drc::uncoupled_length(b, p, n).0;
        if left.abs() <= max.max((was[&p] - was[&n]).abs()) && unc(&one) < unc(&trial) {
            trial = one;
            moved.push((p, n, corners));
        }
    }
    if moved.is_empty() {
        return false;
    }
    let mut tuned = None;
    if let Some(rule) = group {
        let o = TuneOptions { groups: Some(vec![rule.name.clone()]), ..opts.clone() };
        tuned = Some(tune_match_groups(&mut trial, &o));
    }
    let (before, after) = (excesses(board), excesses(&trial));
    let over = |b: &Board| -> f64 { pairs.iter().map(|&(p, n)| uncoupled_excess(b, p, n)).sum() };
    let (over0, over1) = (over(board), over(&trial));
    let gain = after.iter().sum::<f64>() < before.iter().sum::<f64>() - 500.0 || over1 < over0 - 500.0;
    if !gain || !none_worse(&before, &after) || !none_uncoupled(&uncoupled_over(board), &uncoupled_over(&trial)) {
        tracing::debug!(phase = "skew", ?before, ?after, over0, over1, "redraw: no gain");
        return false;
    }
    let base = base.get_or_insert_with(|| kinds(&router_core::drc::check(board)));
    let check = router_core::drc::check(&trial);
    let mut now = kinds(&check);
    // Room a pair leaves can let plain neighbours run straighter than they do: the
    // optimiser's passes on those.
    if now.get("ExtraBends") > base.get("ExtraBends") {
        let nets: BTreeSet<NetId> = check
            .warnings
            .iter()
            .filter(|v| v.kind == router_core::drc::ViolationKind::ExtraBends)
            .filter_map(|v| trial.item_net(v.a))
            .collect();
        let nets: Vec<NetId> = nets.into_iter().collect();
        crate::optimize::optimize_on(&mut trial, Some(&nets), snap, None);
        now = kinds(&router_core::drc::check(&trial));
    }
    let worse: Vec<String> = now
        .iter()
        .filter(|(k, c)| **c > base.get(*k).copied().unwrap_or(0))
        .map(|(k, c)| format!("{k} {}->{c}", base.get(k).copied().unwrap_or(0)))
        .collect();
    if !worse.is_empty() {
        tracing::debug!(phase = "skew", worse = %worse.join(", "), "redraw: a DRC kind grew");
        return false;
    }
    if !connected(board, &trial) || !none_worse(&before, &excesses(&trial)) {
        tracing::debug!(phase = "skew", "redraw: a net or a pour cut apart");
        return false;
    }
    for (p, n, corners) in moved {
        let unc = |b: &Board| router_core::drc::uncoupled_length(b, p, n).0 / MM as f64;
        report.redrawn.push(PairRedraw {
            pair: board.diff_pair(board.diff_pair_of(p).expect("a pair")).name.clone(),
            corners,
            uncoupled_before_mm: unc(board),
            uncoupled_after_mm: unc(&trial),
        });
    }
    report.groups.extend(tuned.into_iter().flat_map(|t| t.groups));
    *board = trial;
    true
}

/// `true` if no net whose copper differs, and no net with zones, makes more islands on
/// `after` than on `before`, pours included.
fn connected(before: &Board, after: &Board) -> bool {
    let mut nets: BTreeSet<NetId> = after.zones().map(|(_, z)| z.net).collect();
    nets.extend(after.tracks().filter(|(id, _)| before.get_track(*id).is_none()).map(|(_, t)| t.net));
    nets.extend(before.tracks().filter(|(id, _)| after.get_track(*id).is_none()).map(|(_, t)| t.net));
    nets.into_iter().all(|n| crate::optimize::islands_of(after, n) <= crate::optimize::islands_of(before, n))
}

/// How far (nm) a pair is past its whole-pair uncoupled limit.
fn uncoupled_excess(board: &Board, p: NetId, n: NetId) -> f64 {
    let class = board.diff_pair_of(p).and_then(|d| board.diff_pair(d).class).unwrap_or(board.net(p).class);
    let Some(m) = board.rules.class(class).max_uncoupled_length else { return 0.0 };
    (router_core::drc::uncoupled_length(board, p, n).0 - (2 * m) as f64).max(0.0)
}

/// Meets the board's KiCad skew rules where they still fail (module docs). `groups`
/// also tunes failing lane groups. Boards without skew rules, or whose rules all pass
/// with every pair within its uncoupled limit, are left untouched.
pub fn match_skew_rules(board: &mut Board, opts: &TuneOptions, groups: bool) -> SkewReport {
    let mut report = SkewReport { failing_before: failing(board), ..SkewReport::default() };
    let snap = opts.snap.max(1);
    let is_group = |board: &Board, r: &SkewRule| {
        !r.within_diff_pairs && board.match_groups.iter().any(|g| g.name == r.name && g.by_length)
    };
    let mut base = None;
    let mut done: Vec<NetId> = Vec::new();
    if groups {
        for rule in board.skew_rules.clone() {
            if is_group(board, &rule) && !rule_shortfalls(board, &rule).is_empty() {
                let pairs: Vec<(NetId, NetId)> =
                    board.diff_pairs().map(|(_, d)| (d.p, d.n)).filter(|x| rule.nets.contains(&x.0)).collect();
                if redraw(board, &pairs, Some(&rule), opts, &mut base, &mut report) {
                    done.extend(pairs.iter().map(|x| x.0));
                }
            }
        }
    }
    let over: Vec<(NetId, NetId)> = board
        .diff_pairs()
        .map(|(_, d)| (d.p, d.n))
        .zip(uncoupled_over(board))
        .filter(|x| x.1 && !done.contains(&x.0.0))
        .map(|x| x.0)
        .collect();
    for (p, n) in over {
        let rule = board.skew_rule_of(p).filter(|r| groups && is_group(board, r)).cloned();
        redraw(board, &[(p, n)], rule.as_ref(), opts, &mut base, &mut report);
    }
    if failing(board) == 0 {
        return report;
    }
    rephase_pairs(board, snap, &mut report);
    if groups {
        for ri in 0..board.skew_rules.len() {
            let rule = board.skew_rules[ri].clone();
            if !is_group(board, &rule) || rule_shortfalls(board, &rule).is_empty() {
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

    /// A pair whose staircase of turns has used up its uncoupled budget cannot take the
    /// bump its lane group needs until it is redrawn; held copper is never redrawn.
    #[test]
    fn a_short_staircase_lane_is_redrawn_and_then_tuned() {
        let build = |fixed: FixedState| {
            let mut b = board();
            let nets: Vec<NetId> = ["A_P", "A_N", "B_P", "B_N"].iter().map(|n| b.add_net(*n, None).unwrap()).collect();
            let class = b.net(nets[0]).class;
            let c = b.rules.class_mut(class);
            c.max_uncoupled_length = Some(1_300_000);
            c.intra_pair_skew_nm = Some(150_000);
            b.add_diff_pair("A", nets[0], nets[1], None).unwrap();
            b.add_diff_pair("B", nets[2], nets[3], None).unwrap();
            // A: eight steps of a staircase; B: straight and 3 mm longer.
            for (k, (dx, dy)) in [(0, 0), (124_300, -300_000)].into_iter().enumerate() {
                let mut at = Point::new(3 * MM, 10 * MM + dy);
                for i in 0..8 {
                    let q = Point::new(3 * MM + dx + (i + 1) * 2 * MM + i * MM / 2, at.y);
                    b.add_track(nets[k], LayerId(0), at, q, 100_000, fixed).unwrap();
                    at = q + Point::new(MM / 2, MM / 2);
                    b.add_track(nets[k], LayerId(0), q, at, 100_000, fixed).unwrap();
                }
                b.add_track(nets[k], LayerId(0), at, Point::new(25 * MM, at.y), 100_000, fixed).unwrap();
                track(&mut b, nets[2 + k], 30 * MM + dy, 3 * MM, 29_600_000);
            }
            let fastest = b.stackup().layer(LayerId(0)).ps_per_mm();
            b.match_groups.push(MatchGroup {
                name: "lanes".into(),
                reference: None,
                nets: nets.clone(),
                tolerance_ps: 0.7 * fastest,
                meander_gap_multiplier: 3.0,
                by_length: true,
            });
            b.skew_rules.push(SkewRule { name: "lanes".into(), nets, max: 700_000, within_diff_pairs: false });
            b
        };
        let opts = TuneOptions { snap: 100, ..TuneOptions::default() };
        let mut b = build(FixedState::Unfixed);
        assert!(router_core::drc::check(&b).is_clean());
        // The tuner alone has no budget for the bump.
        let mut alone = b.clone();
        tune_match_groups(&mut alone, &TuneOptions { groups: Some(vec!["lanes".into()]), ..opts.clone() });
        assert_eq!(failing(&alone), 2);
        let r = match_skew_rules(&mut b, &opts, true);
        assert_eq!((r.failing_before, r.failing_after), (2, 0), "{r:?}");
        assert_eq!(r.redrawn.len(), 1);
        assert!(!uncoupled_over(&b).contains(&true));
        assert!(router_core::drc::check(&b).is_clean());
        // A sidecar delay group's members are matched in delay: never redrawn.
        let mut timed = build(FixedState::Unfixed);
        let group = MatchGroup { name: "timed".into(), by_length: false, ..timed.match_groups[0].clone() };
        timed.match_groups.push(group);
        assert!(match_skew_rules(&mut timed, &opts, true).redrawn.is_empty());
        let mut held = build(FixedState::UserFixed);
        let before: Vec<_> = held.tracks().filter(|(_, t)| t.seg.a.y < 20 * MM).map(|(_, t)| t.clone()).collect();
        let r = match_skew_rules(&mut held, &opts, true);
        assert!(r.redrawn.is_empty());
        let after: Vec<_> = held.tracks().filter(|(_, t)| t.seg.a.y < 20 * MM).map(|(_, t)| t.clone()).collect();
        assert_eq!(before, after);
    }
}
