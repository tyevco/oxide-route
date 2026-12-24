//! Pairs past a KiCad pair limit routed again on the settled board.
//!
//! While the board negotiates, a coupled pair takes whatever layer changes and turns get it
//! past its neighbours, and every one of them costs coupled length in KiCad's measure
//! (`drc::uncoupled_length`: a pair via about 1 mm, a turn about 0.8 pair pitches).
//! [`crate::respan`] takes turns out of such a route but keeps its layers and its corridor,
//! so a pair with four to eight layer changes stays past `diff_pair_uncoupled`, and a lane
//! whose corridor has no room for meanders stays short of its group. This stage gives those
//! pairs another route:
//!
//! 1. a *unit* is every pair of a lane group whose `skew` rule fails, or one pair past its
//!    uncoupled limit or its `within_diff_pairs` rule. Its router copper comes off, and so,
//!    into the soft index, does that of every plain signal net ([`may_move`]): crossing one
//!    costs a price, everything else is a hard obstacle;
//! 2. the unit's pairs are searched as ribbons ([`crate::pair::ribbon_via`]) with their
//!    uncoupled copper priced ([`crate::astar::Tune::uncoupled_price`]: breakouts, turns,
//!    pair vias), under each price of a round ([`PRICES`], [`GROUP_ROUNDS`]): a pair alone
//!    from every layer, no longer than its lane group allows; a group's pairs one after the
//!    other, from the layer that costs least. The first of the [`SWEEPS`] over the units
//!    moves no other net for a pair alone ([`ALONE`]), so one pair's hard way does not take
//!    another's easy one. Each candidate is finished as the router finishes a pair
//!    (joins cleaned, turns out of its vias, phase matched), redrawn with fewer turns and
//!    its lane group tuned;
//! 3. the candidates that bring the unit nearer its limits are tried best first (at most
//!    [`MAX_JUDGED`] a round): the plain nets in the way (at most [`MAX_MOVED`]) are routed
//!    again round the new pair and optimised, its layer changes get the ground vias their
//!    class asks for, and the board is kept only if nothing is worse ([`Judge`]): no
//!    connection, return via, skew rule, uncoupled limit, pour, `drc::check` kind or width.
//!
//! Only `Unfixed` copper moves, and only of pairs matched in length
//! ([`crate::skew::length_held`]): held pairs, pairs matched in delay or held in a length
//! window stay as they are, and a board whose pairs meet their limits is not touched.

use std::collections::{BTreeMap, BTreeSet};

use rayon::prelude::*;
use router_core::connectivity::items_by_net;
use router_core::drc::ViolationKind;
use router_core::ids::{NetId, PadId, TrackId};
use router_core::units::{Coord, MM};
use router_core::{Board, FixedState, LayerId, Point};

use crate::astar::{Congestion, Env, Path, Seg};
use crate::grid::Grid;
use crate::pair::{PairJob, PairRoute};
use crate::pathfinder::{Job, JobRoute, RouteOptions, clashing_nets, commit, ripup_movable, strip_unfixed};
use crate::skew::{Baseline, connected, excesses, none_uncoupled, none_worse, uncoupled_excess, uncoupled_over};
use crate::soft::{SoftIndex, SoftItem};
use crate::tune::{TuneOptions, tune_match_groups};

/// What a search pays.
#[derive(Clone, Copy, Debug)]
struct Price {
    /// Per length of uncoupled copper (`Tune::uncoupled_price`).
    uncoupled: f64,
    /// Present factor for crossing a plain net: high moves few nets, low takes the
    /// straightest way.
    present: f64,
    /// A move over another net's pour, in times its length.
    ground: f64,
    /// A via against the run's price.
    via: f64,
}

const fn price(uncoupled: f64, present: f64, ground: f64, via: f64) -> Price {
    Price { uncoupled, present, ground, via }
}

/// Prices a pair alone is searched under when plain nets may move. One round: on a dense board
/// two more, with refused candidates' places priced, met no limit the first had not.
const PRICES: &[Price] = &[
    price(3.0, 4.0, 1.0, 1.0),
    price(8.0, 4.0, 1.0, 1.0),
    price(8.0, 1.0, 1.0, 1.0),
    price(8.0, 0.3, 1.0, 1.0),
    price(8.0, 4.0, 4.0, 1.0),
    price(8.0, 1.0, 4.0, 1.0),
];
/// The same where nothing else may move, for up to [`ALONE_ROUNDS`]: the places where refused
/// candidates hurt a pour cost more in the next, which there is only if there are such places.
const ALONE: &[Price] = &[price(3.0, 1.0, 1.0, 1.0), price(8.0, 1.0, 1.0, 1.0), price(8.0, 1.0, 4.0, 1.0)];
const ALONE_ROUNDS: usize = 3;
/// The same for the pairs of a lane group, each round with every pair first once, the others
/// after it in the order given or, with `true`, in reverse.
const GROUP_ROUNDS: [(&[Price], bool); 4] = [
    (&[price(8.0, 4.0, 4.0, 1.0)], false),
    (&[price(8.0, 4.0, 4.0, 1.0)], true),
    (&[price(8.0, 4.0, 1.0, 1.0)], false),
    (&[price(8.0, 4.0, 1.0, 1.0)], true),
];
/// Most plain nets routed again round a pair's new route.
const MAX_MOVED: usize = 6;
/// Most candidates of a round judged on the whole board: without a fault of their pairs' own,
/// and with one.
const MAX_JUDGED: usize = 4;
const MAX_FAULTY: usize = 2;
/// Of those, how many have the nets in their way routed every way of [`SETTLE`].
const MAX_SETTLED: usize = 1;
/// Most candidates that only come nearer the limits judged for a unit.
const MAX_NEARER: usize = 2;
/// Passes over the units outside a limit: the first keeps only routes that move nothing else,
/// so that one unit's hard way does not take another's easy one.
const SWEEPS: usize = 2;
/// How the nets in the way are routed again, tried in turn: the price of a via against the
/// run's, and whether planes, thermal spokes and pour edges are spared at a price.
const SETTLE: [(f64, bool); 4] = [(1.0, true), (2.0, true), (1.0, false), (2.0, false)];
/// How far (nm) from a square turn the 45° ones that replace it may start and end.
const EASE: [Coord; 6] = [50_000, 100_000, 200_000, 300_000, 500_000, 800_000];
/// How near (nm) to a pair's track a pour's fault is that track's doing.
const CUT_REACH: f64 = 1_000_000.0;
/// Copper a moved net may gain: this fraction of its length, plus [`EXTRA_NM`].
const EXTRA_FRAC: f64 = 0.5;
const EXTRA_NM: f64 = 2_000_000.0;
/// Least gain (nm) over a rule or limit that counts as one.
const GAIN_NM: f64 = 500.0;

/// Pairs routed again together.
#[derive(Clone, Debug, PartialEq)]
pub struct PairReroute {
    /// Pair names.
    pub pairs: Vec<String>,
    /// Uncoupled length of each before and after (mm, KiCad's measure).
    pub uncoupled_mm: Vec<(f64, f64)>,
    /// Plain nets routed again to make room.
    pub moved: Vec<String>,
}

/// Result of [`meet_pair_limits`].
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PairLimitsReport {
    pub rerouted: Vec<PairReroute>,
    /// Units left outside a limit, with the reason.
    pub left: Vec<(Vec<String>, String)>,
    /// Pairs past their uncoupled limit before and after the stage.
    pub over_before: usize,
    pub over_after: usize,
    /// How far the skew rules were missed before and after the stage (mm, summed).
    pub skew_before_mm: f64,
    pub skew_after_mm: f64,
}

type Pair = (NetId, NetId);

/// A plain low-speed signal of the run this stage may route again.
fn may_move(board: &Board, opts: &RouteOptions, net: NetId) -> bool {
    use router_core::drc::layout;
    ripup_movable(board, opts, net)
        && crate::access::daisy_chainable(board, net)
        && !layout::high_speed(board, net)
        && !layout::tuned(board, net)
        && !board.tracks().any(|(_, t)| t.net == net && t.fixed == FixedState::UserFixed)
}

/// A pair this stage may route again: in the run, router copper only (escapes stay), no
/// copper areas, matched in length.
fn free_pair(board: &Board, opts: &RouteOptions, (p, n): Pair) -> bool {
    let held = |f: FixedState| !matches!(f, FixedState::Unfixed | FixedState::EscapeLocked);
    let own = |x: NetId| x == p || x == n;
    [p, n].iter().all(|x| opts.nets.as_ref().is_none_or(|v| v.contains(x)) && board.areas_of(*x).is_empty())
        && !board.tracks().any(|(_, t)| own(t.net) && held(t.fixed))
        && !board.vias().any(|(_, v)| own(v.net) && held(v.fixed))
        && board.tracks().any(|(_, t)| own(t.net) && t.fixed == FixedState::Unfixed)
        && crate::skew::length_held(board, p, n).is_some()
}

fn name(board: &Board, (p, _): Pair) -> String {
    board.diff_pair_of(p).map_or_else(|| board.net(p).name.clone(), |d| board.diff_pair(d).name.clone())
}

/// Pairs routed together, and the lane group tuned after them.
#[derive(Clone, Debug, PartialEq)]
struct Unit {
    pairs: Vec<Pair>,
    /// Name of the lane group's rule (and match group).
    group: Option<String>,
}

impl Unit {
    /// How far (nm, summed) its pairs miss their uncoupled limits and `skew` rules.
    fn miss(&self, board: &Board) -> f64 {
        let over: f64 = self.pairs.iter().map(|&(p, n)| uncoupled_excess(board, p, n)).sum();
        let own = |r: &router_core::board::SkewRule| self.pairs.iter().any(|x| r.nets.contains(&x.0));
        let rules = board.skew_rules.iter().zip(excesses(board)).filter(|(r, _)| own(r));
        over + rules.map(|x| x.1).sum::<f64>()
    }
}

/// A unit's new routes on the board without the plain nets they cross.
struct Candidate {
    board: Board,
    blockers: BTreeSet<NetId>,
    /// How far the unit still misses its limits (nm, [`Unit::miss`]).
    miss: f64,
    rank: Rank,
}

/// Lower is better: rules' excess and pairs' excess over their uncoupled limits (in
/// [`RANK_NM`]), review faults the pairs did not have, nets to move, strict tees, uncoupled
/// length (nm).
type Rank = (i64, i64, usize, usize, usize, i64);
/// Excesses closer than this rank as equal.
const RANK_NM: f64 = 10_000.0;
/// The warning checks on pairs that a candidate is counted by before anything else moves.
const PAIR_CHECKS: [&str; 5] =
    ["acute_angles", "pair_via_counts", "pair_breakout_lengths", "pair_breakout_asymmetry", "layer_skews"];

/// Review faults of the pairs of `nets` by kind: what the judge will count of them.
fn faults(board: &Board, nets: &BTreeSet<NetId>) -> BTreeMap<String, usize> {
    use router_core::drc::layout;
    let mut out = BTreeMap::new();
    let mut count = |v: &router_core::drc::Violation| *out.entry(format!("{:?}", v.kind)).or_insert(0) += 1;
    for v in &router_core::drc::judge_part(board, &PAIR_CHECKS).warnings {
        if board.item_net(v.a).is_some_and(|x| nets.contains(&x)) {
            count(v);
        }
    }
    for &x in nets {
        layout::net_review_rules(board, x).iter().for_each(&mut count);
    }
    out
}

/// The board one unit is searched on.
struct Room<'a> {
    opts: &'a RouteOptions,
    tune: &'a TuneOptions,
    grid: &'a Grid,
    /// Without the unit's router copper.
    without: Board,
    /// Without the movable plain nets' too; theirs is in `soft`.
    free: Board,
    soft: SoftIndex,
    masks: crate::guide::Masks,
    refmap: router_core::reference::ReferenceMap,
    spokes: router_core::drc::SpokeGuard,
    pours: router_core::pieces::PourPieces,
    /// Pads the copper taken off ended on (empty: any may be joined).
    ends: BTreeSet<PadId>,
    /// Where refused candidates took too much from a pour.
    cuts: crate::prefs::PourCuts,
}

impl<'a> Room<'a> {
    fn new(
        board: &Board,
        unit: &Unit,
        opts: &'a RouteOptions,
        tune: &'a TuneOptions,
        grid: &'a Grid,
        moves: bool,
    ) -> Self {
        let own: BTreeSet<NetId> = unit.pairs.iter().flat_map(|&(p, n)| [p, n]).collect();
        let mut without = board.clone();
        let ends = match unit.pairs[..] {
            [(p, n)] => strip_long(&mut without, p, n),
            _ => {
                strip_unfixed(&mut without, &own);
                BTreeSet::new()
            }
        };
        let movable: BTreeSet<NetId> =
            board.nets().map(|(id, _)| id).filter(|x| moves && !own.contains(x) && may_move(board, opts, *x)).collect();
        let mut free = without.clone();
        strip_unfixed(&mut free, &movable);
        let mut soft = empty_index(board);
        for (k, &x) in movable.iter().enumerate() {
            let gone = without.tracks().filter(|(id, t)| t.net == x && free.get_track(*id).is_none());
            let segs = gone.map(|(_, t)| Seg { layer: t.layer, a: t.seg.a, b: t.seg.b, width: t.width }).collect();
            crate::pathfinder::register(board, &mut soft, k, x, &Path { segs, vias: Vec::new() });
            for (_, v) in without.vias().filter(|(id, v)| v.net == x && free.get_via(*id).is_none()) {
                for (l, shape) in &v.shapes {
                    soft.insert(SoftItem { net: x, conn: k, layer: *l, shape: shape.clone(), drill: v.drill });
                }
            }
        }
        let masks = crate::guide::Masks::new(&free);
        let refmap = router_core::reference::ReferenceMap::new(&free);
        let (spokes, pours) =
            (router_core::drc::SpokeGuard::new(&without), router_core::pieces::PourPieces::new(&without));
        Room { opts, tune, grid, without, free, soft, masks, refmap, spokes, pours, ends, cuts: Default::default() }
    }

    /// Routes `pair` on `free` (the room's, with earlier pairs of the unit laid) as ribbons
    /// ending on each layer: the routes of all its segments, cheapest first. A segment past
    /// the first (a branched pair) takes its cheapest route.
    fn routes(&self, free: &Board, (p, n): Pair, price: Price, cap: Option<f64>) -> Vec<Vec<(PairJob, PairRoute)>> {
        let by_net = items_by_net(free);
        let conns = [p, n]
            .into_iter()
            .flat_map(|x| {
                let items = by_net.get(x).map_or(&[][..], |v| &v[..]);
                crate::access::net_connections(free, x, items, false, false, true, false)
            })
            .collect();
        let (mut jobs, singles, _) = crate::pair::pair_jobs(free, conns);
        if jobs.is_empty() || !singles.is_empty() {
            return Vec::new();
        }
        for job in &mut jobs {
            for ends in [&mut job.p.src, &mut job.p.dst, &mut job.n.src, &mut job.n.dst] {
                let at = |a: &crate::access::Access| {
                    self.ends.iter().any(|&k| free.pad(k).shapes.iter().any(|(_, s)| s.contains_point(a.point)))
                };
                if ends.iter().any(at) {
                    ends.retain(at);
                }
            }
        }
        // The longest segment first: it makes the pair's limits.
        jobs.sort_by(|a, b| b.p.est.total_cmp(&a.p.est));
        let cong = Congestion { history: Default::default(), pf: price.present };
        let mut tune = crate::pathfinder::tune(self.opts);
        tune.uncoupled_price = price.uncoupled;
        tune.via_cost *= price.via;
        let search = |board: &Board, job: &PairJob, cap: Option<f64>| -> Vec<PairRoute> {
            let as_job = Job::Pair(job.clone());
            let mut env = Env::new(board, self.grid, &self.soft, &cong, tune);
            env.masks = Some(&self.masks);
            env.refmap = Some(&self.refmap);
            env.prefs.for_job(board, &as_job);
            env.prefs.spokes = Some(&self.spokes);
            env.prefs.ground = (price.ground > 1.0).then_some((&self.pours, price.ground));
            if price.ground > 1.0 {
                env.prefs.price_supply_pours(board, &env.layers, job.p.net, price.ground);
            }
            env.prefs.cuts = (!self.cuts.is_empty()).then_some(&self.cuts);
            let layers = env.layers.clone();
            let mut found: Vec<PairRoute> =
                layers.iter().filter_map(|&l| crate::pair::ribbon_via(&env, job, l, &[], cap, true)).collect();
            found.sort_by(|a, b| a.cost.total_cmp(&b.cost));
            found
        };
        let (first, rest) = jobs.split_first().expect("jobs");
        let mut out = Vec::new();
        for r in search(free, first, cap) {
            let mut board = free.clone();
            let mut all = vec![(first.clone(), r)];
            commit(&mut board, [&JobRoute::Pair(all[0].1.clone())]);
            let done = rest.iter().all(|job| {
                let Some(r) = search(&board, job, None).into_iter().next() else { return false };
                commit(&mut board, [&JobRoute::Pair(r.clone())]);
                all.push((job.clone(), r));
                true
            });
            if done {
                out.push(all);
            }
        }
        out
    }

    /// The movable nets whose copper the routes of `nets` on `trial` clash with.
    fn blockers(&self, trial: &Board, nets: &[NetId], own: &BTreeSet<NetId>) -> BTreeSet<NetId> {
        nets.iter().flat_map(|&x| clashing_nets(&self.without, trial, x)).filter(|x| !own.contains(x)).collect()
    }

    /// Lays `routes` of one pair on `board`, the way `route_board` ends a pair: joins
    /// cleaned, via counts balanced, turns out of its vias, phase matched; then redrawn
    /// with fewer turns.
    fn lay(&self, board: &mut Board, (p, n): Pair, routes: &[(PairJob, PairRoute)], redraw: bool) {
        let soft = empty_index(board);
        let cong = Congestion { history: Default::default(), pf: self.opts.present_factor };
        let bare = board.clone();
        let env = Env::new(&bare, self.grid, &soft, &cong, crate::pathfinder::tune(self.opts));
        let jobs: Vec<Job> = routes.iter().map(|x| Job::Pair(x.0.clone())).collect();
        let mut laid: Vec<Option<JobRoute>> = Vec::new();
        for (job, r) in routes {
            let mut r = r.clone();
            crate::pair::clean_route(&env, &mut r, true);
            crate::pair::balance_route(&env, job, &mut r);
            laid.push(Some(JobRoute::Pair(r)));
        }
        crate::pathfinder::clear_pair_anchors(&env, &jobs, &mut laid, self.opts);
        commit(board, laid.iter().flatten());
        for (k, (job, _)) in routes.iter().enumerate() {
            // Skew is pin to pin: matched once, on the last segment.
            let phase_match = self.opts.phase_match && k + 1 == routes.len();
            let o = RouteOptions { phase_match, ..self.opts.clone() };
            crate::pair::finish_pair(board, job, laid[k].as_ref(), None, &o);
        }
        // The optimiser's mitres, as the pair had them.
        crate::optimize::optimize_on(board, Some(&[p, n]), self.opts.snap.max(1), None);
        if [p, n].iter().filter(|&&x| ease_corners(board, x, self.opts.snap.max(1))).count() > 0
            && self.opts.phase_match
        {
            crate::respan::rephase(board, p, n, self.opts.snap.max(1));
        }
        if let Some(b) =
            redraw.then_some(()).and_then(|_| crate::skew::redrawn_pair(board, p, n, self.opts.snap.max(1)))
        {
            *board = b;
        }
    }
}

/// Takes the pair's router copper off: of a branched pair whose segments meet at pads only,
/// the longest segment of each leg (the short ones, between the pads of a connector, are not
/// what takes it past its limit).
fn strip_long(board: &mut Board, p: NetId, n: NetId) -> BTreeSet<PadId> {
    let mut ends = BTreeSet::new();
    for x in [p, n] {
        let pads: Vec<_> = board.net(x).pads.iter().map(|&k| board.pad(k)).collect();
        let on_pad =
            |at: Point, l: LayerId| pads.iter().any(|k| k.shapes.iter().any(|(m, s)| *m == l && s.contains_point(at)));
        let tracks: Vec<_> = board.tracks().filter(|(_, t)| t.net == x && t.fixed == FixedState::Unfixed).collect();
        let vias: Vec<_> = board.vias().filter(|(_, v)| v.net == x && v.fixed == FixedState::Unfixed).collect();
        // Pieces of copper that meet off the pads.
        let mut piece: Vec<usize> = (0..tracks.len() + vias.len()).collect();
        let mut join = |a: usize, b: usize| {
            let (from, to) = (piece[a], piece[b]);
            piece.iter_mut().filter(|k| **k == from).for_each(|k| *k = to);
        };
        for (i, (_, t)) in tracks.iter().enumerate() {
            for (j, (_, v)) in vias.iter().enumerate() {
                if v.shapes.iter().any(|(l, _)| *l == t.layer) && t.seg.contains_point(v.position) {
                    join(i, tracks.len() + j);
                }
            }
            for (j, (_, o)) in tracks.iter().enumerate().skip(i + 1).filter(|(_, (_, o))| o.layer == t.layer) {
                let ends = [(t.seg.a, o.seg), (t.seg.b, o.seg), (o.seg.a, t.seg), (o.seg.b, t.seg)];
                if ends.iter().any(|&(e, seg)| seg.contains_point(e) && !on_pad(e, t.layer)) {
                    join(i, j);
                }
            }
        }
        let mut length = BTreeMap::new();
        for (i, (_, t)) in tracks.iter().enumerate() {
            *length.entry(piece[i]).or_insert(0.0) += t.seg.a.dist(t.seg.b);
        }
        let Some((&long, _)) = length.iter().max_by(|a, b| a.1.total_cmp(b.1)) else { continue };
        // The pads that piece ended on: another pad of the island would double its copper.
        let runs: Vec<_> = tracks.iter().enumerate().filter(|(i, _)| piece[*i] == long).map(|(_, t)| t.1).collect();
        ends.extend(board.net(x).pads.iter().copied().filter(|&k| {
            let on = |l: LayerId, at: Point| board.pad(k).shapes.iter().any(|(m, s)| *m == l && s.contains_point(at));
            runs.iter().any(|t| on(t.layer, t.seg.a) || on(t.layer, t.seg.b))
        }));
        let gone: Vec<_> = tracks.iter().enumerate().filter(|(i, _)| piece[*i] == long).map(|(_, t)| t.0).collect();
        let vias: Vec<_> =
            vias.iter().enumerate().filter(|(j, _)| piece[tracks.len() + j] == long).map(|(_, v)| v.0).collect();
        for id in gone {
            board.remove_track(id);
        }
        for id in vias {
            board.remove_via(id);
        }
    }
    ends
}

/// Replaces square turns of `net` by two of 45°: where a leg turns back out of its ribbon by
/// a step of a few µm, the mitres find no room on that step. Whether anything changed.
fn ease_corners(board: &mut Board, net: NetId, snap: Coord) -> bool {
    use router_core::drc::layout;
    let corners = |b: &Board| -> Vec<Point> {
        let all = layout::net_review_rules(b, net);
        all.iter().filter(|v| v.kind == ViolationKind::Corner90).map(|v| v.location).collect()
    };
    let mut changed = false;
    for at in corners(board) {
        let Some((c, k)) = layout::net_chains(board, net).into_iter().find_map(|c| {
            c.pts.iter().position(|&p| p == at).filter(|&k| k > 0 && k + 1 < c.pts.len()).map(|k| (c, k))
        }) else {
            continue;
        };
        let on = |v: Coord| (v + snap / 2).div_euclid(snap) * snap;
        // Where the chain is `d` (the longer coordinate difference) before or after the corner.
        let back = |pts: &[Point], mut d: Coord| -> Option<(usize, Point)> {
            for (i, w) in pts.windows(2).enumerate() {
                let v = w[1] - w[0];
                let run = v.x.abs().max(v.y.abs());
                if d <= run {
                    return Some((i, Point::new(on(w[0].x + v.x * d / run.max(1)), on(w[0].y + v.y * d / run.max(1)))));
                }
                d -= run;
            }
            None
        };
        let before: Vec<Point> = c.pts[..=k].iter().rev().copied().collect();
        let mut found: Option<(f64, Vec<Point>, std::ops::Range<usize>)> = None;
        for (d, e) in EASE.iter().flat_map(|&d| EASE.map(|e| (d, e))) {
            let (Some((i, a)), Some((j, b))) = (back(&before, d), back(&c.pts[k..], e)) else { continue };
            // The tracks from where `a` is to where `b` is: of one width, and nothing but turns.
            let own = k - i - 1..k + j + 1;
            let width = board.track(c.tracks[k]).width;
            let plain = |&t: &TrackId| {
                let x = board.track(t);
                x.fixed == FixedState::Unfixed && x.width == width && !board.meander_tracks.contains(&t)
            };
            if !c.tracks[own.clone()].iter().all(plain) {
                continue;
            }
            let (v, m) = (b - a, (b.x - a.x).abs().min((b.y - a.y).abs()));
            let diagonal = Point::new(v.x.signum() * m, v.y.signum() * m);
            for mid in [a + diagonal, b - diagonal] {
                let mut pts = vec![c.pts[own.start], a, mid, b, c.pts[own.end]];
                pts.dedup();
                let gentle = pts.windows(3).all(|w| {
                    let (u, v) = (w[1] - w[0], w[2] - w[1]);
                    let dot = u.x as f64 * v.x as f64 + u.y as f64 * v.y as f64;
                    dot >= 0.7 * w[0].dist(w[1]) * w[1].dist(w[2])
                });
                let cost = (d + e) as f64 + a.dist(mid) + mid.dist(b);
                if gentle
                    && found.as_ref().is_none_or(|f| cost < f.0)
                    && layout::route_legal(board, net, c.layer, width, &c.tracks[own.clone()], &pts)
                {
                    found = Some((cost, pts, own.clone()));
                }
            }
        }
        if let Some((_, pts, own)) = found {
            let width = board.track(c.tracks[k]).width;
            for &t in &c.tracks[own] {
                board.remove_track(t);
            }
            for w in pts.windows(2) {
                let _ = board.add_track(net, c.layer, w[0], w[1], width, FixedState::Unfixed);
            }
            changed = true;
        }
    }
    changed
}

fn empty_index(board: &Board) -> SoftIndex {
    let limits = &board.rules.limits;
    SoftIndex::new(board.stackup().len(), board.rules.max_clearance().max(limits.min_hole_clearance))
}

/// The longest a pair may be for its lane group (nm, KiCad's length model): the longest
/// other net's length plus the rule's `max`.
fn length_cap(board: &Board, (p, n): Pair) -> Option<f64> {
    let rule = board.skew_rule_of(p).filter(|r| !r.within_diff_pairs)?;
    let len = router_core::drc::kicad_lengths(board, &rule.nets);
    let longest = rule.nets.iter().filter(|x| ![p, n].contains(x)).map(|x| len[x]).max_by(f64::total_cmp)?;
    (longest > 0.0).then_some(longest + rule.max as f64)
}

/// The unit's candidates, best first (module docs, step 2). A group's pairs are taken in
/// reverse with `back`.
fn candidates(board: &Board, unit: &Unit, room: &Room<'_>, prices: &[Price], back: bool) -> Vec<Candidate> {
    let own: BTreeSet<NetId> = unit.pairs.iter().flat_map(|&(p, n)| [p, n]).collect();
    let opts = room.opts;
    let (was, missed, excess) = (faults(board, &own), unit.miss(board), excesses(board));
    let finish = |routed: &[(Pair, Vec<(PairJob, PairRoute)>)], redraw: bool| -> Option<Candidate> {
        let mut raw = room.free.clone();
        commit(
            &mut raw,
            routed.iter().flat_map(|x| &x.1).map(|x| JobRoute::Pair(x.1.clone())).collect::<Vec<_>>().iter(),
        );
        let nets: Vec<NetId> = own.iter().copied().collect();
        let mut blockers = room.blockers(&raw, &nets, &own);
        if blockers.len() > MAX_MOVED || !blockers.iter().all(|&x| may_move(board, opts, x)) {
            return None;
        }
        let mut b = room.without.clone();
        strip_unfixed(&mut b, &blockers);
        for (pair, routes) in routed {
            room.lay(&mut b, *pair, routes, redraw);
        }
        if let Some(g) = &unit.group {
            let tune = TuneOptions { groups: Some(vec![g.clone()]), ..room.tune.clone() };
            tune_match_groups(&mut b, &tune);
        }
        for &(p, n) in &unit.pairs {
            if let Some(x) = crate::skew::clear_ends(&b, p, n, opts.snap.max(1)) {
                b = x;
            }
        }
        // What finishing moved may reach a net the routes did not.
        blockers.extend(room.blockers(&b, &nets, &own));
        let worse = |&(p, n): &Pair| uncoupled_excess(&b, p, n) > uncoupled_excess(board, p, n) + GAIN_NM;
        let miss = unit.miss(&b);
        if miss > missed - GAIN_NM || !none_worse(&excess, &excesses(&b)) || unit.pairs.iter().any(worse) {
            return None;
        }
        let sum = |f: &dyn Fn(Pair) -> f64| unit.pairs.iter().map(|&x| f(x)).sum::<f64>();
        let tees = |b: &Board| unit.pairs.iter().map(|&(p, n)| crate::skew::pair_tees(b, p, n)).sum::<usize>();
        let more = faults(&b, &own).into_iter().map(|(k, c)| c.saturating_sub(was.get(&k).copied().unwrap_or(0)));
        let rank = (
            (excesses(&b).iter().sum::<f64>() / RANK_NM) as i64,
            (sum(&|(p, n)| uncoupled_excess(&b, p, n)) / RANK_NM) as i64,
            more.sum::<usize>() + tees(&b).saturating_sub(tees(board)),
            blockers.len(),
            tees(&b),
            sum(&|(p, n)| router_core::drc::uncoupled_length(&b, p, n).0) as i64,
        );
        Some(Candidate { board: b, blockers, miss, rank })
    };
    let mut found: Vec<Candidate> = if let [pair] = unit.pairs[..] {
        let cap = length_cap(board, pair);
        let tries: Vec<_> = prices.par_iter().map(|&x| room.routes(&room.free, pair, x, cap)).collect();
        let tries: Vec<_> = tries.into_iter().flatten().collect();
        let tries: Vec<_> =
            tries.into_iter().flat_map(|r| [true, false].map(|redraw| (vec![(pair, r.clone())], redraw))).collect();
        tries.into_par_iter().filter_map(|(r, redraw)| finish(&r, redraw)).collect()
    } else {
        // Each pair first in turn, the others after it one way round.
        let (k, step) = (unit.pairs.len(), if back { unit.pairs.len() - 1 } else { 1 });
        let turn = |a: usize| (0..k).map(|i| unit.pairs[(a + i * step) % k]).collect::<Vec<Pair>>();
        let orders: Vec<Vec<Pair>> = (0..k).map(turn).collect();
        let tries: Vec<_> = prices.iter().flat_map(|&x| orders.iter().map(move |o| (x, o))).collect();
        let routed = tries.into_par_iter().filter_map(|(x, order)| {
            let mut free = room.free.clone();
            let mut all = Vec::new();
            for &pair in order {
                let r = room.routes(&free, pair, x, None).into_iter().next()?;
                commit(&mut free, r.iter().map(|x| JobRoute::Pair(x.1.clone())).collect::<Vec<_>>().iter());
                all.push((pair, r));
            }
            Some([true, false].into_iter().filter_map(|redraw| finish(&all, redraw)).collect::<Vec<_>>())
        });
        routed.flatten_iter().collect()
    };
    found.sort_by_key(|c| c.rank);
    // Different prices often find one route.
    found.dedup_by(|a, b| a.rank == b.rank && a.blockers == b.blockers);
    found
}

/// Why a reroute is not kept.
struct Refusal {
    why: String,
    /// The moved net that found no way as wide and short as it had.
    stuck: Option<NetId>,
    /// Where the pair's own copper took too much from a pour: another route may leave the
    /// place alone.
    places: Vec<(LayerId, Point)>,
}

impl Refusal {
    fn new(why: impl Into<String>) -> Option<Self> {
        Some(Refusal { why: why.into(), stuck: None, places: Vec::new() })
    }
}

/// What a kept reroute is held to: the board as the unit found it.
struct Judge<'a> {
    board: &'a Board,
    base: &'a Baseline,
    opts: &'a RouteOptions,
    open: usize,
    /// `TraceInPour` warnings of the unit's pairs: no later stage works those off.
    in_pours: usize,
    excess: Vec<f64>,
    over: Vec<bool>,
}

impl Judge<'_> {
    /// Nets of the run whose copper may be straightened beside a pair that left.
    fn may(&self, net: NetId) -> bool {
        self.opts.nets.as_ref().is_none_or(|v| v.contains(&net)) && self.board.diff_pair_of(net).is_none()
    }

    /// Why `trial`, with the pairs of `unit` and the nets of `moved` routed again, is not
    /// kept; `None` if it is.
    fn why(&self, trial: &mut Board, unit: &Unit, moved: &BTreeSet<NetId>) -> Option<Refusal> {
        let board = self.board;
        let after = excesses(trial);
        let unc = |b: &Board| unit.pairs.iter().map(|&(p, n)| uncoupled_excess(b, p, n)).sum::<f64>();
        let sum = |v: &[f64]| v.iter().sum::<f64>();
        let worse_pair = |&(p, n): &Pair| uncoupled_excess(trial, p, n) > uncoupled_excess(board, p, n) + GAIN_NM;
        if !none_worse(&self.excess, &after) {
            return Refusal::new("a skew rule further out");
        }
        if !none_uncoupled(&self.over, &uncoupled_over(trial)) || unit.pairs.iter().any(worse_pair) {
            return Refusal::new("a pair further past its uncoupled limit");
        }
        if sum(&after) > sum(&self.excess) - GAIN_NM && unc(trial) > unc(board) - GAIN_NM {
            return Refusal::new("no nearer a limit");
        }
        let copper = |b: &Board, x: NetId| -> f64 {
            b.tracks().filter(|(_, t)| t.net == x).map(|(_, t)| t.seg.a.dist(t.seg.b)).sum()
        };
        let width = |b: &Board, x: NetId| b.tracks().filter(|(_, t)| t.net == x).map(|(_, t)| t.width).min();
        for &x in moved {
            if width(trial, x) < width(board, x) {
                return Some(Refusal {
                    why: format!("{} would be thinner", board.net(x).name),
                    stuck: Some(x),
                    places: Vec::new(),
                });
            }
            if copper(trial, x) > (1.0 + EXTRA_FRAC) * copper(board, x) + EXTRA_NM {
                return Some(Refusal {
                    why: format!("{} would be too long", board.net(x).name),
                    stuck: Some(x),
                    places: Vec::new(),
                });
            }
        }
        if router_core::connectivity::ratsnest(trial).airwires.len() > self.open || !connected(board, trial) {
            return Refusal::new("a net or a pour cut apart");
        }
        let mut check = router_core::drc::judge(trial);
        // Room the old copper leaves can let plain neighbours run straighter than they do:
        // the optimiser's passes on those.
        if self.base.grew(&check) {
            let bent = self.base.worse(&check).into_iter().filter(|v| v.kind == ViolationKind::ExtraBends);
            let nets: BTreeSet<NetId> = bent.filter_map(|v| trial.item_net(v.a)).filter(|&x| self.may(x)).collect();
            let nets: Vec<NetId> = nets.into_iter().collect();
            if !nets.is_empty() {
                optimize(trial, &nets, self.opts);
                if !connected(board, trial) {
                    return Refusal::new("a net or a pour cut apart");
                }
                check = router_core::drc::judge(trial);
            }
        }
        if self.base.grew(&check) {
            // Per kind that grew, one of its new items.
            let kinds: BTreeMap<String, String> =
                self.base.worse(&check).iter().map(|v| (format!("{:?}", v.kind), v.message.clone())).collect();
            let worse: Vec<String> = kinds.into_values().collect();
            let own = |x: NetId| unit.pairs.iter().any(|&(p, n)| x == p || x == n);
            let near = |v: &&router_core::drc::Violation| {
                let on = |t: &router_core::board::Track| {
                    own(t.net) && t.fixed == FixedState::Unfixed && Some(t.layer) == v.layer
                };
                trial.tracks().any(|(_, t)| on(t) && t.seg.dist_to_point(v.location) < CUT_REACH)
            };
            let pour = [ViolationKind::PourSliver, ViolationKind::StarvedThermal, ViolationKind::PourEdgeWrap];
            let places = self.base.worse(&check).into_iter().filter(|v| pour.contains(&v.kind)).filter(near);
            let places: Vec<_> = places.filter_map(|v| Some((v.layer?, v.location))).collect();
            return Some(Refusal { why: format!("DRC: {}", worse.join("; ")), stuck: None, places });
        }
        if in_pours(trial, unit, &check.warnings) > self.in_pours {
            let why = "one more trace in a supply pour".to_owned();
            return Some(Refusal { why, stuck: None, places: runs_in_pours(trial, unit, &check.warnings) });
        }
        None
    }
}

/// How many of `found` are the unit's pairs running through supply pours.
fn in_pours(board: &Board, unit: &Unit, found: &[router_core::drc::Violation]) -> usize {
    let own = |x: NetId| unit.pairs.iter().any(|&(p, n)| x == p || x == n);
    let of = found.iter().filter(|v| v.kind == ViolationKind::TraceInPour);
    of.filter(|v| board.item_net(v.a).is_some_and(own)).count()
}

/// Points along the unit's pairs where `found` has them running through a supply pour, close
/// enough together for [`PourCuts`](crate::prefs::PourCuts) to price the whole run.
fn runs_in_pours(board: &Board, unit: &Unit, found: &[router_core::drc::Violation]) -> Vec<(LayerId, Point)> {
    const STEP: f64 = 400_000.0;
    let own = |x: NetId| unit.pairs.iter().any(|&(p, n)| x == p || x == n);
    let layers: BTreeSet<LayerId> = found
        .iter()
        .filter(|v| v.kind == ViolationKind::TraceInPour && board.item_net(v.a).is_some_and(own))
        .filter_map(|v| v.layer)
        .collect();
    let areas = board.copper_areas();
    let supply = |x: NetId| board.net(x).kind != router_core::board::NetKind::Ground;
    let mut out = Vec::new();
    for (_, t) in board.tracks().filter(|(_, t)| own(t.net) && layers.contains(&t.layer)) {
        let n = (t.seg.a.dist(t.seg.b) / STEP).ceil().max(1.0) as i64;
        let points =
            (0..=n).map(|k| t.seg.a + Point::new((t.seg.b.x - t.seg.a.x) * k / n, (t.seg.b.y - t.seg.a.y) * k / n));
        out.extend(
            points
                .filter(|&p| {
                    areas.iter().any(|a| {
                        a.zone.is_some() && a.layer == t.layer && a.net != t.net && supply(a.net) && a.contains(p)
                    })
                })
                .map(|p| (t.layer, p)),
        );
    }
    out
}

/// Gives the new layer changes of the unit's pairs the ground vias their return current
/// needs, as `route_board` does (`stitch`); how many layer changes of theirs have none.
fn stitch(board: &mut Board, unit: &Unit, opts: &RouteOptions, grid: &Grid) -> usize {
    let nets: Vec<NetId> = unit.pairs.iter().flat_map(|&(p, n)| [p, n]).collect();
    if opts.stitching_vias {
        crate::stitch::stitch(board, grid, &nets, opts.stitch_radius, opts.stitch_all).1
    } else {
        0
    }
}

/// Routes the plain nets of `moved` again round the unit's new pairs and optimises them.
fn settle(board: &mut Board, moved: &BTreeSet<NetId>, opts: &RouteOptions, (via_cost, careful): (f64, bool)) {
    if moved.is_empty() {
        return;
    }
    let nets: Vec<NetId> = moved.iter().copied().collect();
    let sub = RouteOptions {
        nets: Some(nets.clone()),
        remove_existing: true,
        delay_detours: false,
        pour_repairs: 0,
        decap_drops: false,
        cleanup: false,
        daisy_chains: false,
        plan_daisy: true,
        via_budgets: true,
        via_budget_cap: true,
        via_cost_mm: via_cost * opts.via_cost_mm,
        price_spokes: careful,
        wrap_vias: careful,
        ..opts.clone()
    };
    // Vias of a few nets on a settled board: plane integrity costs no pair its place here.
    let antipad_price = std::mem::replace(&mut board.rules.limits.antipad_price, careful.then_some(true));
    crate::pathfinder::route_board_unsealed(board, &sub);
    board.rules.limits.antipad_price = antipad_price;
    optimize(board, &nets, opts);
}

fn optimize(board: &mut Board, nets: &[NetId], opts: &RouteOptions) {
    crate::optimize::optimize_on(board, Some(nets), opts.snap.max(1), Some((opts.pitch, opts.grid_origin)));
}

/// The units that miss a limit now: failing lane groups, then single pairs.
fn units(board: &Board, opts: &RouteOptions, groups: bool) -> Vec<Unit> {
    let mut out: Vec<Unit> = Vec::new();
    let over = excesses(board);
    let is_group = |name: &str| groups && board.match_groups.iter().any(|g| g.by_length && g.name == name);
    let pairs: Vec<Pair> = board.diff_pairs().map(|(_, d)| (d.p, d.n)).collect();
    for (rule, _) in board.skew_rules.iter().zip(&over).filter(|x| *x.1 > 0.0 && !x.0.within_diff_pairs) {
        let of: Vec<Pair> = pairs.iter().copied().filter(|x| rule.nets.contains(&x.0)).collect();
        let whole = rule.nets.len() == 2 * of.len() && of.iter().all(|&x| free_pair(board, opts, x));
        if of.len() > 1 && whole && is_group(&rule.name) {
            out.push(Unit { pairs: of, group: Some(rule.name.clone()) });
        }
    }
    let skewed = |&(p, n): &Pair| {
        let l = router_core::drc::kicad_lengths(board, &[p, n]);
        board.skew_rule_of(p).is_some_and(|r| r.within_diff_pairs && (l[&p] - l[&n]).abs() > r.max as f64)
    };
    for pair in pairs {
        if (uncoupled_excess(board, pair.0, pair.1) > GAIN_NM || skewed(&pair)) && free_pair(board, opts, pair) {
            let rule = board.skew_rule_of(pair.0).filter(|r| !r.within_diff_pairs && is_group(&r.name));
            out.push(Unit { pairs: vec![pair], group: rule.map(|r| r.name.clone()) });
        }
    }
    out
}

/// Routes `unit` again on a copy of `board`: that and the plain nets moved for it, or why
/// nothing is kept (module docs, steps 2 and 3). The first
/// sweep moves no other net for a pair alone.
fn reroute(
    board: &Board,
    unit: &Unit,
    opts: &RouteOptions,
    tune: &TuneOptions,
    grid: &Grid,
    sweep: usize,
) -> Result<(Board, BTreeSet<NetId>), String> {
    let base = Baseline::of(board);
    let judge = Judge {
        board,
        base: &base,
        opts,
        open: router_core::connectivity::ratsnest(board).airwires.len(),
        in_pours: in_pours(board, unit, &router_core::drc::traces_in_pours(board)),
        excess: excesses(board),
        over: uncoupled_over(board),
    };
    let unstitched = stitch(&mut board.clone(), unit, opts, grid);
    let mut why = "no other route".to_owned();
    let alone = sweep == 0 && unit.pairs.len() == 1;
    let mut room = Room::new(board, unit, opts, tune, grid, !alone);
    let mut seen: BTreeSet<(Rank, BTreeSet<NetId>)> = BTreeSet::new();
    let mut nearer: Vec<Candidate> = Vec::new();
    // Nets that found no way round an earlier candidate as wide and short as they were: not
    // moved for another.
    let mut stuck: BTreeSet<NetId> = BTreeSet::new();
    let mut try_one = |c: &Candidate, way: (f64, bool), cuts: &mut crate::prefs::PourCuts| -> Option<Board> {
        if !c.blockers.is_disjoint(&stuck) {
            return None;
        }
        let mut b = c.board.clone();
        if stitch(&mut b, unit, opts, grid) > unstitched {
            why = "a layer change without its return via".to_owned();
            return None;
        }
        settle(&mut b, &c.blockers, opts, way);
        router_core::drc::seal_vias_in_pads(&mut b, |id, _| board.get_via(id).is_none());
        let refused = judge.why(&mut b, unit, &c.blockers);
        tracing::debug!(target: "pair_limits", rank = ?c.rank, why = refused.as_ref().map(|x| &x.why), "candidate");
        let Some(refused) = refused else { return Some(b) };
        why = refused.why;
        stuck.extend(refused.stuck);
        for (layer, at) in refused.places {
            cuts.add(&[(layer, vec![at])]);
        }
        None
    };
    let mut cuts = 0;
    let rounds: Vec<(&[Price], bool)> = match (alone, unit.pairs.len()) {
        (true, _) => vec![(ALONE, false); ALONE_ROUNDS],
        (false, 1) => vec![(PRICES, false)],
        // Two pairs have but one order round.
        (false, n) => GROUP_ROUNDS.into_iter().filter(|r| n > 2 || !r.1).collect(),
    };
    for (k, (prices, back)) in rounds.into_iter().enumerate() {
        // The same prices find other routes only where the last round learnt of a place.
        if alone && k > 0 && std::mem::replace(&mut cuts, room.cuts.count()) == room.cuts.count() {
            break;
        }
        let mut found = candidates(board, unit, &room, prices, back);
        found.retain(|c| seen.insert((c.rank, c.blockers.clone())));
        tracing::debug!(target: "pair_limits", round = k, candidates = found.len(), "searched");
        let (meet, near): (Vec<_>, Vec<_>) = found.into_iter().partition(|c| c.miss < GAIN_NM);
        nearer.extend(near);
        // Those whose pairs have no fault of their own; then the others; then the first again
        // with the nets in the way routed otherwise.
        let (sound, faulty): (Vec<_>, Vec<_>) = meet.iter().partition(|c| c.rank.2 == 0);
        let first = sound.iter().take(MAX_JUDGED).chain(faulty.iter().take(MAX_FAULTY)).map(|c| (*c, SETTLE[0]));
        let again = sound.iter().filter(|c| !c.blockers.is_empty()).take(MAX_SETTLED);
        let again = again.flat_map(|c| SETTLE[1..].iter().map(move |&way| (*c, way)));
        for (c, way) in first.chain(again) {
            if let Some(b) = try_one(c, way, &mut room.cuts) {
                return Ok((b, c.blockers.clone()));
            }
        }
    }
    // None meets the limits: the one that comes nearest.
    if !alone {
        nearer.sort_by_key(|c| c.rank);
        for c in nearer.iter().take(MAX_NEARER) {
            if let Some(b) = try_one(c, SETTLE[0], &mut room.cuts) {
                return Ok((b, c.blockers.clone()));
            }
        }
    }
    Err(why)
}

/// Routes the pairs past a KiCad pair limit again on the settled board (module docs);
/// lane groups, tuned as `tune` says, only with `groups`.
pub fn meet_pair_limits(board: &mut Board, opts: &RouteOptions, tune: &TuneOptions, groups: bool) -> PairLimitsReport {
    let over = |b: &Board| uncoupled_over(b).into_iter().filter(|x| *x).count();
    let skew = |b: &Board| excesses(b).iter().fold(0.0, |a, x| a + x) / MM as f64;
    let mut report =
        PairLimitsReport { over_before: over(board), skew_before_mm: skew(board), ..PairLimitsReport::default() };
    let grid = Grid::aligned(board.outline().bbox(), opts.pitch, opts.grid_origin);
    for sweep in 0..SWEEPS {
        report.left.clear();
        let mut done: Vec<Unit> = Vec::new();
        let kept = report.rerouted.len();
        // The units change as pairs move: a lane group that passes now may leave no pair over.
        while let Some(unit) = units(board, opts, groups).into_iter().find(|u| !done.contains(u)) {
            done.push(unit.clone());
            let names: Vec<String> = unit.pairs.iter().map(|&x| name(board, x)).collect();
            let t0 = std::time::Instant::now();
            let found = reroute(board, &unit, opts, tune, &grid, sweep);
            let elapsed_ms = t0.elapsed().as_millis() as u64;
            match found {
                Err(why) => {
                    if sweep > 0 {
                        tracing::info!(target: "pair_limits", pairs = ?names, elapsed_ms, why, "left");
                    }
                    report.left.push((names, why));
                }
                Ok((b, moved)) => {
                    let unc = |b: &Board, (p, n): Pair| router_core::drc::uncoupled_length(b, p, n).0 / MM as f64;
                    let r = PairReroute {
                        pairs: names,
                        uncoupled_mm: unit.pairs.iter().map(|&x| (unc(board, x), unc(&b, x))).collect(),
                        moved: moved.iter().map(|&x| board.net(x).name.clone()).collect(),
                    };
                    tracing::info!(target: "pair_limits", pairs = ?r.pairs, uncoupled_mm = ?r.uncoupled_mm, moved = ?r.moved, elapsed_ms, "routed again");
                    report.rerouted.push(r);
                    *board = b;
                }
            }
        }
        // What was left once has another board to be searched on only if something moved.
        if report.left.is_empty() || (sweep > 0 && report.rerouted.len() == kept) {
            break;
        }
    }
    report.over_after = over(board);
    report.skew_after_mm = skew(board);
    report
}

#[cfg(test)]
mod tests {
    use super::*;
    use router_core::board::{Footprint, FootprintPin, Padstack, Placement};
    use router_core::rules::{LayerRule, NetClass, Rules};
    use router_core::{Polygon, Rect, Shape, Stackup};

    fn board() -> Board {
        let rules = Rules::new(NetClass::new("default", LayerRule::diff(100_000, 100_000, 100_000)));
        let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(40 * MM, 40 * MM)));
        Board::new("t", Stackup::kicad_signal(2), rules, outline)
    }

    fn lay(b: &mut Board, net: NetId, pts: &[(Coord, Coord)]) {
        for w in pts.windows(2) {
            let at = |p: (Coord, Coord)| Point::new(p.0, p.1);
            b.add_track(net, LayerId(0), at(w[0]), at(w[1]), 100_000, FixedState::Unfixed).unwrap();
        }
    }

    /// A leg back out of its ribbon by a 20 µm step: too short for a mitre, so the turn is
    /// cut from further back.
    #[test]
    fn a_square_turn_on_a_tiny_step_is_eased() {
        let mut b = board();
        let net = b.add_net("D_P", None).unwrap();
        let (k, s) = (5 * MM, 20_000);
        lay(&mut b, net, &[(MM, MM), (k, k), (k - s, k + s), (k - 400_000, k + s), (k - 800_000, k + s + 400_000)]);
        let square = |b: &Board| {
            let all = router_core::drc::layout::net_review_rules(b, net);
            all.iter().filter(|v| v.kind == ViolationKind::Corner90).count()
        };
        assert_eq!(square(&b), 1);
        assert!(ease_corners(&mut b, net, 1_000));
        assert_eq!(square(&b), 0);
        assert!(router_core::drc::acute_angles(&b).is_empty());
        // Its ends stay, in one piece.
        let c = &router_core::drc::layout::net_chains(&b, net)[..];
        assert_eq!(c.len(), 1);
        let ends = BTreeSet::from([c[0].pts[0], *c[0].pts.last().unwrap()]);
        assert_eq!(ends, BTreeSet::from([Point::new(MM, MM), Point::new(k - 800_000, k + s + 400_000)]));
        // Locked copper is left as it is.
        let ids: Vec<_> = b.tracks().map(|(id, _)| id).collect();
        ids.into_iter().for_each(|id| {
            b.remove_track(id);
        });
        for w in [[(MM, MM), (k, k)], [(k, k), (k - s, k + s)], [(k - s, k + s), (k - 400_000, k + s)]] {
            let at = |p: (Coord, Coord)| Point::new(p.0, p.1);
            b.add_track(net, LayerId(0), at(w[0]), at(w[1]), 100_000, FixedState::UserFixed).unwrap();
        }
        assert!(!ease_corners(&mut b, net, 1_000));
    }

    /// Of a pair through a third pair of pads only the long segment comes off, and the pads
    /// it ended on are where the new one ends.
    #[test]
    fn a_branched_pair_loses_only_its_long_segment() {
        let mut b = board();
        let ps = b.add_padstack(Padstack::smd("p", LayerId(0), Shape::circle(Point::ORIGIN, 100_000)));
        let (p, n) = (b.add_net("D_P", None).unwrap(), b.add_net("D_N", None).unwrap());
        b.add_diff_pair("D", p, n, None).unwrap();
        let fp = b.add_footprint(Footprint {
            name: "f".into(),
            pins: vec![FootprintPin { name: "1".into(), padstack: ps, offset: Point::ORIGIN, rotation_mdeg: 0 }],
            courtyard: None,
        });
        let mut far = BTreeSet::new();
        for (net, y) in [(p, 10 * MM), (n, 11 * MM)] {
            for x in [2 * MM, 4 * MM, 30 * MM] {
                let at = Placement::front(Point::new(x, y), 0);
                let c = b.place_component(format!("{x}{y}"), fp, at).unwrap();
                let pad = b.component(c).pads[0];
                b.connect_pad(pad, net).unwrap();
                if x > 2 * MM {
                    far.insert(pad);
                }
            }
            lay(&mut b, net, &[(2 * MM, y), (4 * MM, y), (20 * MM, y), (30 * MM, y)]);
        }
        assert_eq!(strip_long(&mut b, p, n), far);
        let left: Vec<_> = b.tracks().map(|(_, t)| t.seg.a.x.max(t.seg.b.x)).collect();
        assert_eq!(left, [4 * MM, 4 * MM]);
    }
}
