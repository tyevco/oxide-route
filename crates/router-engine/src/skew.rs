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
//!    length window stays as it is. A redraw that leaves its group outside the rule or
//!    adds a DRC item is tried again with one pair at a time redrawn another way (between
//!    the places its legs run side by side, with its ends at vias and pads drawn anew too,
//!    or not at all). Only where nets still fall short may the tuner take pairs that were
//!    past their uncoupled limit to begin with past it again, and only if that brings more
//!    nets inside the rule than pairs past their limit;
//! 1. each pair whose rule is `within_diff_pairs` and whose legs differ by more than the
//!    rule's `max` gets phase bumps on its shorter leg beside the partner
//!    (`pair::phase_bumps`), serpentines for what they leave (a clone, kept only if the
//!    pair's skew shrinks and no rule's excess grows);
//! 2. each lane group (a `by_length` match group, named after its rule) whose rule fails
//!    is tuned on a clone ([`crate::tune_match_groups`]), kept only if its rule's excess
//!    shrinks and no other rule's grows; pairs are then re-checked as in 1;
//! 3. where pairs were redrawn, the coupled length that freed goes on strict tees left at
//!    the pairs' vias and pads (`clear_ends`): the legs leave them straight and turn
//!    outside their copper, kept only with every limit, rule and DRC kind no worse.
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

use rayon::prelude::*;
use router_core::Board;
use router_core::LayerId;
use router_core::board::SkewRule;
use router_core::drc::kicad_lengths;
use router_core::ids::NetId;
use router_core::units::{Coord, MM};

use crate::tune::{GroupTune, TuneOptions, length_dk, lengthen, tune_match_groups, tune_match_groups_spending};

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
    /// Strict tees taken from the ends of pairs with the coupled length redraws freed.
    pub tees_cleared: usize,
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
pub(crate) fn excesses(board: &Board) -> Vec<f64> {
    board.skew_rules.iter().map(|r| rule_shortfalls(board, r).iter().map(|x| x.1).sum()).collect()
}

/// Which pairs are past their whole-pair uncoupled limit (KiCad's `diff_pair_uncoupled`,
/// DRC `PairUncoupled`), in `board.diff_pairs()` order.
pub(crate) fn uncoupled_over(board: &Board) -> Vec<bool> {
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
pub(crate) fn none_uncoupled(before: &[bool], after: &[bool]) -> bool {
    before.iter().zip(after).all(|(b, a)| *b || !*a)
}

/// Nets outside their rule, over every rule.
fn failing(board: &Board) -> usize {
    board.skew_rules.iter().map(|r| rule_shortfalls(board, r).len()).sum()
}

/// `true` if no rule's excess in `after` exceeds its excess in `before` (0.5 µm slack).
pub(crate) fn none_worse(before: &[f64], after: &[f64]) -> bool {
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
            let (bumps, added) = crate::pair::phase_bumps(&mut trial, short, long, need, None, snap);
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
pub(crate) fn length_held(board: &Board, p: NetId, n: NetId) -> Option<f64> {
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
    for v in r.violations.iter().chain(crate::judged(r)) {
        *m.entry(format!("{:?}", v.kind)).or_default() += 1;
    }
    m
}

/// The board a stage was given, as `drc::check` sees it: counts by kind, and its messages.
pub(crate) struct Baseline {
    kinds: BTreeMap<String, usize>,
    messages: BTreeSet<String>,
}

impl Baseline {
    pub(crate) fn of(board: &Board) -> Self {
        let r = router_core::drc::judge(board);
        let messages = r.violations.iter().chain(&r.warnings).map(|v| v.message.clone()).collect();
        Baseline { kinds: kinds(&r), messages }
    }

    /// The items of kinds `now` has more of that were not there before.
    pub(crate) fn worse<'a>(&self, now: &'a router_core::drc::DrcReport) -> Vec<&'a router_core::drc::Violation> {
        let grown = kinds(now);
        let more = |k: &str| grown.get(k).copied().unwrap_or(0) > self.kinds.get(k).copied().unwrap_or(0);
        let all = now.violations.iter().chain(&now.warnings);
        all.filter(|v| more(&format!("{:?}", v.kind)) && !self.messages.contains(&v.message)).collect()
    }

    pub(crate) fn grew(&self, now: &router_core::drc::DrcReport) -> bool {
        kinds(now).iter().any(|(k, c)| *c > self.kinds.get(k).copied().unwrap_or(0))
    }
}

/// How a pair is redrawn: not at all, between the places its legs run side by side, or
/// with the ends at its vias and pads drawn anew too (`respan::straighten_pair`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Way {
    Keep,
    Between,
    Anew,
}

/// Lower is better: past a limit or rule it kept before, rules' excess (nm), pairs' excess
/// over their uncoupled limits (nm), strict tees, uncoupled length (nm).
type Score = (bool, i64, i64, usize, i64);

/// A redrawn pair, lower is better: a `LayerSkew` warning it did not have, excess over its
/// uncoupled limit (nm), strict tees, uncoupled length (nm).
type Rank = (bool, i64, usize, i64);

/// One way to redraw a set of pairs and tune their group, and what comes of it.
struct Attempt {
    ways: Vec<Way>,
    board: Board,
    /// Corners taken from each pair.
    corners: Vec<usize>,
    tuned: Option<crate::tune::TuneReport>,
    score: Score,
}

pub(crate) fn pair_tees(board: &Board, p: NetId, n: NetId) -> usize {
    [p, n].iter().map(|&x| router_core::drc::layout::net_strict_tees(board, x).len()).sum()
}

/// What `redraw` works on: the board as it stands, its pairs, the rule of their lane group
/// and its excesses and uncoupled pairs.
struct Redraw<'a> {
    board: &'a Board,
    pairs: &'a [(NetId, NetId)],
    group: Option<&'a SkewRule>,
    opts: &'a TuneOptions,
    before: Vec<f64>,
    uncoupled: Vec<bool>,
}

impl Redraw<'_> {
    /// `pair` redrawn `way` and phase matched on a clone of `board`: the board, the corners
    /// taken and its rank. `None` where nothing can be redrawn or the pair would be worse
    /// matched or less coupled.
    fn one(&self, board: &Board, (p, n): (NetId, NetId), way: Way) -> Option<(Board, usize, Rank)> {
        let snap = self.opts.snap.max(1);
        let max = length_held(board, p, n).filter(|_| way != Way::Keep)?;
        let mut plain = board.clone();
        let corners = crate::respan::straighten_pair(&mut plain, p, n, snap, way == Way::Anew);
        if corners == 0 {
            return None;
        }
        let was = kicad_lengths(board, &[p, n]);
        let most = max.max((was[&p] - was[&n]).abs());
        let unc = |b: &Board| router_core::drc::uncoupled_length(b, p, n).0;
        let pair = board.diff_pair_of(p);
        let uneven = |b: &Board| !router_core::drc::layer_skews_of(b, pair).is_empty();
        let even = !uneven(board);
        let rank = |b: &Board| (even && uneven(b), uncoupled_excess(b, p, n) as i64, pair_tees(b, p, n), unc(b) as i64);
        let had = rank(board);
        let done = |mut one: Board| {
            let (_, left) = crate::respan::rephase(&mut one, p, n, snap);
            let now = rank(&one);
            (left.abs() <= most && now.3 < had.3).then_some((one, corners, now))
        };
        // Matched between the pins only, and layer by layer where that leaves a layer the
        // pair had balanced uneven.
        let first = done(plain.clone());
        if first.as_ref().is_some_and(|x| !x.2.0) || !even {
            return first.filter(|x| x.2 < had);
        }
        crate::respan::balance_layers(&mut plain, p, n, snap);
        first.into_iter().chain(done(plain)).filter(|x| x.2 < had).min_by_key(|x| x.2)
    }

    /// The pairs redrawn in order, `None` in the way that leaves each nearest its uncoupled
    /// limit, then with the fewest strict tees; then the group tuned. With `spend`, pairs
    /// past their uncoupled limit to begin with may go on past it for that.
    fn attempt(&self, ways: &[Option<Way>], spend: bool) -> Attempt {
        let mut board = self.board.clone();
        let mut took = vec![Way::Keep; self.pairs.len()];
        let mut corners = vec![0; self.pairs.len()];
        // Again while one pair's redraw gives another room.
        for _ in 0..REDRAW_PASSES {
            let mut moved = false;
            for (k, (&pair, &way)) in self.pairs.iter().zip(ways).enumerate() {
                let tries = match way {
                    Some(w) => vec![w],
                    None => vec![Way::Anew, Way::Between],
                };
                let best = tries
                    .into_iter()
                    .filter_map(|w| self.one(&board, pair, w).map(|x| (w, x)))
                    .min_by_key(|(_, x)| x.2);
                if let Some((w, (b, c, _))) = best {
                    took[k] = w;
                    corners[k] += c;
                    board = b;
                    moved = true;
                }
            }
            if !moved {
                break;
            }
        }
        let Some(rule) = self.group else { return self.judged(board, took, corners, None) };
        let o = TuneOptions { groups: Some(vec![rule.name.clone()]), ..self.opts.clone() };
        let was_over = |p: NetId| self.board.diff_pairs().zip(&self.uncoupled).any(|((_, d), o)| *o && d.p == p);
        let free: Vec<NetId> = self.pairs.iter().map(|x| x.0).filter(|&p| spend && was_over(p)).collect();
        let tuned = tune_match_groups_spending(&mut board, &o, &free);
        self.judged(board, took, corners, Some(tuned))
    }

    /// Nets of the group outside its rule.
    fn short(&self, a: &Attempt) -> usize {
        self.group.map_or(0, |r| rule_shortfalls(&a.board, r).len())
    }

    /// The best attempt from `ways`. Where nets stay outside the group's rule, coupled
    /// length is spent on it last: only where that brings more nets inside the rule than
    /// pairs past their uncoupled limit.
    fn best(&self, ways: &[Option<Way>], banned: &BTreeSet<(usize, u8)>) -> Attempt {
        let held = self.improve(self.attempt(ways, false), banned, false);
        let over = |b: &Board| uncoupled_over(b).into_iter().filter(|x| *x).count();
        if self.short(&held) == 0 || over(self.board) == 0 {
            return held;
        }
        let same: Vec<Option<Way>> = held.ways.iter().map(|&w| Some(w)).collect();
        let free = self.improve(self.attempt(&same, true), banned, true);
        let broken = |a: &Attempt| (a.score.0, self.short(a) + over(&a.board));
        if broken(&free) < broken(&held) { free } else { held }
    }

    fn judged(
        &self,
        board: Board,
        ways: Vec<Way>,
        corners: Vec<usize>,
        tuned: Option<crate::tune::TuneReport>,
    ) -> Attempt {
        let after = excesses(&board);
        let bad = !none_worse(&self.before, &after) || !none_uncoupled(&self.uncoupled, &uncoupled_over(&board));
        let sum = |f: &dyn Fn(NetId, NetId) -> f64| self.pairs.iter().map(|&(p, n)| f(p, n)).sum::<f64>() as i64;
        let score = (
            bad,
            after.iter().sum::<f64>() as i64,
            sum(&|p, n| uncoupled_excess(&board, p, n)),
            self.pairs.iter().map(|&(p, n)| pair_tees(&board, p, n)).sum(),
            sum(&|p, n| router_core::drc::uncoupled_length(&board, p, n).0),
        );
        Attempt { ways, board, corners, tuned, score }
    }

    /// `best` with one pair at a time redrawn another way, the best such change first, as
    /// long as nets of the group stay outside its rule and the change helps them.
    fn improve(&self, mut best: Attempt, banned: &BTreeSet<(usize, u8)>, spend: bool) -> Attempt {
        for _ in 0..self.pairs.len() {
            if self.short(&best) == 0 {
                break;
            }
            let tries: Vec<Vec<Option<Way>>> = (0..self.pairs.len())
                .flat_map(|k| [Way::Keep, Way::Between, Way::Anew].map(|w| (k, w)))
                .filter(|&(k, w)| w != best.ways[k] && !banned.contains(&(k, w as u8)))
                .map(|(k, w)| best.ways.iter().enumerate().map(|(i, &v)| Some(if i == k { w } else { v })).collect())
                .collect();
            let found = tries.par_iter().map(|w| self.attempt(w, spend)).collect::<Vec<_>>();
            match found.into_iter().min_by_key(|a| a.score) {
                Some(a) if (a.score.0, a.score.1 + 500) < (best.score.0, best.score.1) => best = a,
                _ => break,
            }
        }
        best
    }

    /// The pairs new DRC items `worse` belong to: by net, else the redrawn or tuned one
    /// nearest to the item.
    fn culprits(&self, b: &Board, worse: &[&router_core::drc::Violation]) -> BTreeSet<usize> {
        let of = |net: Option<NetId>| self.pairs.iter().position(|&(p, n)| net == Some(p) || net == Some(n));
        let near = |at: router_core::Point| {
            let moved = b.tracks().filter(|(id, _)| self.board.get_track(*id).is_none());
            let far = |t: &router_core::board::Track| {
                let c = t.seg.a.midpoint(t.seg.b);
                (c.dist(at) - t.seg.a.dist(t.seg.b) / 2.0) as i64
            };
            moved.filter_map(|(_, t)| of(Some(t.net)).map(|k| (far(t), k))).min().map(|x| x.1)
        };
        worse
            .iter()
            .filter_map(|v| {
                of(b.item_net(v.a)).or_else(|| v.b.and_then(|x| of(b.item_net(x)))).or_else(|| near(v.location))
            })
            .collect()
    }
}

/// Redraws `pairs` with fewer turns and matches their legs again, on a clone; tunes
/// `group`; and keeps it all only if a rule's excess or the pairs' uncoupled excess
/// shrinks and nothing gets worse (module docs, step 0). A pair whose redraw leaves the
/// group outside its rule, or adds a DRC item, is redrawn another way or not at all.
fn redraw(
    board: &mut Board,
    pairs: &[(NetId, NetId)],
    group: Option<&SkewRule>,
    opts: &TuneOptions,
    base: &mut Option<Baseline>,
    report: &mut SkewReport,
) -> bool {
    let snap = opts.snap.max(1);
    let cx = Redraw { board, pairs, group, opts, before: excesses(board), uncoupled: uncoupled_over(board) };
    let over0: f64 = pairs.iter().map(|&(p, n)| uncoupled_excess(board, p, n)).sum();
    let had = cx.before.iter().sum::<f64>();
    let gains = |a: &Attempt| {
        !a.score.0
            && a.corners.iter().any(|&c| c > 0)
            && ((a.score.1 as f64) < had - 500.0 || (a.score.2 as f64) < over0 - 500.0)
    };
    let mut banned: BTreeSet<(usize, u8)> = BTreeSet::new();
    let mut ways: Vec<Option<Way>> = vec![None; pairs.len()];
    let mut kept = None;
    for _ in 0..DRC_ROUNDS {
        let t = cx.best(&ways, &banned);
        tracing::debug!(phase = "skew", group = ?group.map(|g| &g.name), ways = ?t.ways, score = ?t.score, had, over0, "redraw");
        if !gains(&t) {
            return false;
        }
        let mut t = t;
        let base = base.get_or_insert_with(|| Baseline::of(board));
        let mut check = router_core::drc::judge(&t.board);
        // Room a pair leaves can let plain neighbours run straighter than they do: the
        // optimiser's passes on those.
        let bends = |k: &BTreeMap<String, usize>| k.get("ExtraBends").copied();
        if bends(&kinds(&check)) > bends(&base.kinds) {
            let nets: BTreeSet<NetId> = check
                .warnings
                .iter()
                .filter(|v| v.kind == router_core::drc::ViolationKind::ExtraBends)
                .filter_map(|v| t.board.item_net(v.a))
                .collect();
            let nets: Vec<NetId> = nets.into_iter().collect();
            crate::optimize::optimize_on(&mut t.board, Some(&nets), snap, None);
            check = router_core::drc::judge(&t.board);
        }
        if !base.grew(&check) {
            kept = Some(t);
            break;
        }
        let worse = base.worse(&check);
        let culprits = cx.culprits(&t.board, &worse);
        tracing::debug!(
            phase = "skew",
            worse = ?worse.iter().map(|v| &v.message).collect::<Vec<_>>(),
            ?culprits,
            "redraw: a DRC kind grew"
        );
        // Those pairs another way; when none is left to try, the redraw is given up.
        ways = t.ways.iter().map(|&w| Some(w)).collect();
        if culprits.is_empty() {
            return false;
        }
        for k in culprits {
            banned.insert((k, t.ways[k] as u8));
            let left = [Way::Anew, Way::Between, Way::Keep].into_iter().filter(|&w| !banned.contains(&(k, w as u8)));
            let tries: Vec<Attempt> = left
                .map(|w| {
                    let mut x = ways.clone();
                    x[k] = Some(w);
                    cx.attempt(&x, false)
                })
                .filter(|a| !banned.contains(&(k, a.ways[k] as u8)))
                .collect();
            let Some(best) = tries.into_iter().min_by_key(|a| a.score) else { return false };
            ways[k] = Some(best.ways[k]);
        }
    }
    let Some(Attempt { board: trial, corners, tuned, .. }) = kept else { return false };
    if !connected(board, &trial) || !none_worse(&cx.before, &excesses(&trial)) {
        tracing::debug!(phase = "skew", "redraw: a net or a pour cut apart");
        return false;
    }
    for (&(p, n), corners) in pairs.iter().zip(corners).filter(|x| x.1 > 0) {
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

/// Pair `p` / `n` of `board` redrawn with fewer turns and phase matched again
/// ([`crate::respan`]) in whichever way leaves it coupled the most, `None` where it is
/// coupled no more after it.
pub(crate) fn redrawn_pair(board: &Board, p: NetId, n: NetId, snap: Coord) -> Option<Board> {
    let opts = TuneOptions { snap, ..TuneOptions::default() };
    let cx = Redraw { board, pairs: &[(p, n)], group: None, opts: &opts, before: Vec::new(), uncoupled: Vec::new() };
    let mut best: Option<Board> = None;
    for _ in 0..REDRAW_PASSES {
        let now = best.as_ref().unwrap_or(board);
        let found = [Way::Anew, Way::Between].into_iter().filter_map(|w| cx.one(now, (p, n), w)).min_by_key(|x| x.2);
        let Some((b, ..)) = found else { break };
        best = Some(b);
    }
    best
}

/// Draws pair `p` / `n`'s ends anew out of the vias and pads where it still has strict
/// tees, one via pair after the other, each kept only if tees go with the pair no less
/// within its uncoupled limit, phase matched again, and no skew rule further out.
pub(crate) fn clear_ends(board: &Board, p: NetId, n: NetId, snap: Coord) -> Option<Board> {
    let max = length_held(board, p, n)?;
    let mut best: Option<Board> = None;
    let runs = crate::respan::runs(board, p, n);
    for via in 0..=runs {
        let now = best.as_ref().unwrap_or(board);
        let tees = pair_tees(now, p, n);
        if tees == 0 {
            break;
        }
        let (was, over) = (excesses(now), uncoupled_excess(now, p, n));
        let l = kicad_lengths(now, &[p, n]);
        let most = max.max((l[&p] - l[&n]).abs());
        let pair = board.diff_pair_of(p);
        let uneven = |b: &Board| router_core::drc::layer_skews_of(b, pair).len();
        let into = |b: &Board| (via > 0).then(|| crate::respan::renew_end(b, p, n, via - 1, false, snap)).flatten();
        let out = |b: &Board| (via < runs).then(|| crate::respan::renew_end(b, p, n, via, true, snap)).flatten();
        let one = into(now);
        let both = one.as_ref().and_then(&out);
        let ok = |mut b: Board| {
            if pair_tees(&b, p, n) >= tees {
                return None;
            }
            let (_, left) = crate::respan::rephase(&mut b, p, n, snap);
            let good = left.abs() <= most
                && pair_tees(&b, p, n) < tees
                && uncoupled_excess(&b, p, n) <= over
                && uneven(&b) <= uneven(now)
                && none_worse(&was, &excesses(&b));
            good.then_some(b)
        };
        let found = [out(now), one, both].into_iter().flatten().find_map(ok);
        if found.is_some() {
            best = found;
        }
    }
    best
}

/// [`clear_ends`] over every pair with strict tees, kept only without a DRC item more of
/// any kind: the pairs one belongs to are left as they were. Returns the tees cleared.
fn clear_pair_ends(board: &mut Board, opts: &TuneOptions, base: &Baseline) -> usize {
    let snap = opts.snap.max(1);
    let all: Vec<(NetId, NetId)> =
        board.diff_pairs().map(|(_, d)| (d.p, d.n)).filter(|&(p, n)| pair_tees(board, p, n) > 0).collect();
    let mut skip: BTreeSet<usize> = BTreeSet::new();
    for _ in 0..DRC_ROUNDS {
        let mut trial = board.clone();
        let mut moved: Vec<(NetId, NetId)> = Vec::new();
        for (_, &(p, n)) in all.iter().enumerate().filter(|(k, _)| !skip.contains(k)) {
            if let Some(b) = clear_ends(&trial, p, n, snap) {
                trial = b;
                moved.push((p, n));
            }
        }
        if moved.is_empty() {
            return 0;
        }
        let check = router_core::drc::judge(&trial);
        if !base.grew(&check) && connected(board, &trial) {
            let count = |b: &Board| all.iter().map(|&(p, n)| pair_tees(b, p, n)).sum::<usize>();
            let cleared = count(board).saturating_sub(count(&trial));
            *board = trial;
            return cleared;
        }
        let worse = base.worse(&check);
        tracing::debug!(phase = "skew", worse = ?worse.iter().map(|v| &v.message).collect::<Vec<_>>(), "pair ends: a DRC kind grew");
        let cx = Redraw { board, pairs: &moved, group: None, opts, before: Vec::new(), uncoupled: Vec::new() };
        let culprits = cx.culprits(&trial, &worse);
        if culprits.is_empty() {
            return 0;
        }
        skip.extend(culprits.into_iter().filter_map(|k| all.iter().position(|x| *x == moved[k])));
    }
    0
}

/// Rounds of redrawing the pairs of a set one after the other.
const REDRAW_PASSES: usize = 3;
/// How often a redraw that adds a DRC item is tried again without what added it.
const DRC_ROUNDS: usize = 5;

/// `true` if no net whose copper differs, and no net with zones, makes more islands on
/// `after` than on `before`, pours included.
pub(crate) fn connected(before: &Board, after: &Board) -> bool {
    let mut nets: BTreeSet<NetId> = after.zones().map(|(_, z)| z.net).collect();
    nets.extend(after.tracks().filter(|(id, _)| before.get_track(*id).is_none()).map(|(_, t)| t.net));
    nets.extend(before.tracks().filter(|(id, _)| after.get_track(*id).is_none()).map(|(_, t)| t.net));
    nets.into_iter().all(|n| crate::optimize::islands_of(after, n) <= crate::optimize::islands_of(before, n))
}

/// How far (nm) a pair is past its whole-pair uncoupled limit.
pub(crate) fn uncoupled_excess(board: &Board, p: NetId, n: NetId) -> f64 {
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
    if failing(board) > 0 {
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
    }
    // The coupled length the redraws freed lets more turns leave the vias' and pads' copper.
    if !report.redrawn.is_empty() {
        report.tees_cleared = clear_pair_ends(board, opts, &Baseline::of(board));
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

    /// Two legs through a pair of vias whose turns lie in the vias' copper are drawn anew
    /// out of them with the pair no less coupled; held legs are left alone.
    #[test]
    fn pair_ends_leave_their_vias_straight_and_held_copper_stays() {
        let build = |fixed: FixedState| {
            let mut b = board();
            let shape = router_core::Shape::circle(Point::ORIGIN, 225_000);
            let all = b.stackup().all();
            let ps = b.add_padstack(router_core::board::Padstack::through("v", all, shape, 200_000));
            let (p, n) = (b.add_net("D_P", None).unwrap(), b.add_net("D_N", None).unwrap());
            let class = b.net(p).class;
            let c = b.rules.class_mut(class);
            c.max_uncoupled_length = Some(5 * MM);
            c.intra_pair_skew_nm = Some(150_000);
            c.diff_pair_clearance = Some(100_000);
            b.add_diff_pair("D", p, n, None).unwrap();
            // Vias 560 µm apart, legs 300 µm: the 130 µm steps end inside the vias.
            for (net, s) in [(p, 1), (n, -1)] {
                let q = |x: i64, off: i64| Point::new(x, 20 * MM + s * off);
                let mut lay = |l: u8, v: &[Point]| {
                    for w in v.windows(2) {
                        b.add_track(net, LayerId(l), w[0], w[1], 100_000, fixed).unwrap();
                    }
                };
                lay(0, &[q(5 * MM, 150_000), q(20 * MM - 130_000, 150_000), q(20 * MM, 280_000)]);
                lay(1, &[q(20 * MM, 280_000), q(20 * MM + 130_000, 150_000), q(35 * MM, 150_000)]);
                b.add_via(net, q(20 * MM, 280_000), ps, None, fixed).unwrap();
            }
            (b, p, n)
        };
        let opts = TuneOptions { snap: 100, ..TuneOptions::default() };
        let (mut b, p, n) = build(FixedState::Unfixed);
        assert_eq!(pair_tees(&b, p, n), 2);
        let base = Baseline::of(&b);
        let unc = |b: &Board| router_core::drc::uncoupled_length(b, p, n).0;
        let was = unc(&b);
        assert_eq!(clear_pair_ends(&mut b, &opts, &base), 2);
        assert!(unc(&b) <= was);
        assert_eq!(pair_tees(&b, p, n), 0);
        assert!(router_core::drc::check(&b).is_clean());
        assert!(!Baseline::of(&b).kinds.iter().any(|(k, c)| *c > base.kinds.get(k).copied().unwrap_or(0)));
        let l = kicad_lengths(&b, &[p, n]);
        assert!((l[&p] - l[&n]).abs() <= 150_000.0, "{l:?}");
        // Held copper stays as it is.
        let (mut b, ..) = build(FixedState::UserFixed);
        let base = Baseline::of(&b);
        assert_eq!(clear_pair_ends(&mut b, &opts, &base), 0);
    }
}
