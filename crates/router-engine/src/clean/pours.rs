//! Traces in other nets' supply pours, routed again round them on the finished board.
//!
//! Negotiation prices nothing for a trace's way through a rail's pour: pours are areas, not
//! obstacles, and `pours_whole` only sees a pour that falls into islands. Where one hurts the
//! pour (`router_core::drc::traces_in_pours`), [`leave_pours`] takes the runs that lie in it
//! off, one at a time, then the whole net, and routes them again by the clean search with
//! moves over supply pours priced. The router's own search, free of the clean shapes the
//! optimiser can still give a route, tries the whole net too.
//!
//! The room a net leaves for is mostly a ground pour's on another layer. That pour stays
//! joined through the planes whatever crosses it, so its pieces are judged by themselves
//! ([`Whole`]): none may be cut into two substantial parts, nor may the pour or its largest
//! piece get materially smaller than it was as the pass began. Where a route would, it is
//! searched again with the places it cut priced, and once with ground copper priced too.

use router_core::board::NetKind;
use router_core::drc::{PourTrace, pour_traces};

use super::*;
use crate::optimize::optimize_on;
use crate::pathfinder::route_board_unsealed;

/// Prices of the clean searches: vias, and moves over supply pours.
const WAYS: [Price; 3] = [
    Price { via_mm: 2.0, pours: 3.0, ground: 1.0 },
    Price { via_mm: 1.0, pours: 10.0, ground: 1.0 },
    Price { via_mm: 5.0, pours: 10.0, ground: 1.0 },
];
/// Prices of the searches made again where routes cut a pour apart, those places dearer.
const CUT_WAYS: [Price; 3] = [WAYS[0], WAYS[2], Price { via_mm: 2.0, pours: 5.0, ground: 2.0 }];
/// The router's own searches of the whole net: the price of a move over a supply pour, a
/// via's in mm, and whether the net's via budget is searched within.
const PLAIN_WAYS: [(f64, f64, bool); 3] = [(3.0, 0.8, false), (10.0, 4.0, false), (10.0, 4.0, true)];
/// Rounds over the nets still flagged: one that leaves makes room for another.
const ROUNDS: usize = 2;
/// Trials of one attempt judged by a whole-board DRC run, the best first.
const JUDGED_EACH: usize = 6;
/// Whole-board DRC runs the pass may spend.
const MAX_JUDGED: usize = 150;
/// Runs of one net in a row routed again.
const MAX_RUNS: usize = 4;
/// What a reroute has to take out of supply pours (nm, and as a fraction of what the net
/// has in them), unless it squeezes them less.
const GAIN: (f64, f64) = (1_000_000.0, 0.1);

/// What `net` does to other nets' supply pours: its length (nm) in them, and the width
/// (nm) their necks lack by it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Harm {
    run: f64,
    lack: f64,
}

impl Harm {
    pub(super) fn of(board: &Board, net: NetId) -> Harm {
        Harm::sum(&pour_traces(board), net)
    }

    fn sum(traces: &[PourTrace], net: NetId) -> Harm {
        traces.iter().filter(|t| t.net == net).fold(Harm { run: 0.0, lack: 0.0 }, |h, t| Harm {
            run: h.run + t.run,
            lack: h.lack + t.neck.map_or(0.0, |n| (n.needed.min(n.without) - n.width) as f64),
        })
    }

    /// Whether `self` is enough less than `was` to route a net again for.
    pub(super) fn better_than(self, was: Harm) -> bool {
        let gain = GAIN.0.max(GAIN.1 * was.run);
        self.run <= was.run && self.lack <= was.lack && (self.run <= was.run - gain || self.lack < was.lack)
    }
}

/// The widths pours are judged whole at besides the fab's: `fill` keeps ways as narrow as the
/// fab's minimum track, the EDA tool none under a zone's `min_thickness`, and a pad left behind
/// such a way is open there. At that width the raster loses ways up to a cell wider, so half
/// of it is asked too. Each width has a memo of its own, as a memo's results are for one set of
/// rules.
pub(super) struct Thin(Vec<ThinAt>);

/// One such width.
struct ThinAt {
    width: Coord,
    memo: router_core::memo::Handle,
    /// Islands of the nets asked about on the board as it stands.
    had: std::sync::Mutex<BTreeMap<NetId, usize>>,
}

impl Thin {
    pub(super) fn of(board: &Board) -> Thin {
        let most = board.zones().filter_map(|(_, z)| z.min_thickness).max().unwrap_or(0);
        let widths = [most, most / 2].into_iter().filter(|&w| w > board.rules.limits.min_trace_width);
        let at = |width| ThinAt { width, memo: router_core::memo::Handle::fresh(), had: Default::default() };
        Thin(widths.map(at).collect())
    }

    /// Whether `trial` (`net` routed again on `board`) leaves every other net's pours in no
    /// more islands at each width.
    pub(super) fn whole(&self, board: &Board, trial: &Board, net: NetId) -> bool {
        self.0.par_iter().all(|at| {
            let thin = |b: &Board| {
                let mut b = b.clone();
                b.rules.limits.min_trace_width = at.width;
                b
            };
            let (before, after) = (thin(board), thin(trial));
            let mut had = at.had.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
            let had = |n: NetId| *had.entry(n).or_insert_with(|| islands_of(&before, n));
            at.memo.enter(|| pours_whole_as(had, &after, net))
        })
    }

    /// The board is another now.
    pub(crate) fn moved(&mut self) {
        for at in &mut self.0 {
            at.had = Default::default();
        }
    }
}

/// A part of a pour smaller than this (mm²) is no loss when it comes off: slivers and the room
/// between pads.
const SUBSTANTIAL: f64 = 10.0;
/// The same as a share of a pour's largest piece, for small pours.
const SUBSTANTIAL_SHARE: f64 = 0.1;
/// What all kept reroutes together may take off a pour's largest piece, and off its copper:
/// this share ...
const LOSS: f64 = 0.02;
/// ... or this much (mm²), the larger (a trace beside a small pour takes a corner of it) ...
const LOSS_MM2: f64 = 4.0;
/// ... but never more than this share.
const LOSS_MOST: f64 = 0.1;

/// Copper (mm²) on both sides of new copper for that place to count as cut apart, to price it.
const CUT_SIDE: f64 = 0.5;

/// Judges every pour, ground's too, by the pieces the EDA tool's refill leaves it in
/// (`router_core::pieces`), against those of the board as the pass began, so what the kept
/// reroutes do together counts: none may fall into two substantial parts, nor its largest
/// piece or its copper as a whole get materially smaller. Islands (`pours_whole`) do not see
/// that: the parts of an outer ground pour stay joined through the planes by their vias,
/// however a trace cuts it up.
pub(crate) struct Whole {
    start: PourPieces,
    pub(crate) now: PourPieces,
}

impl Whole {
    pub(crate) fn of(board: &Board) -> Whole {
        let start = PourPieces::new(board);
        Whole { now: start.clone(), start }
    }

    /// Whether every pour of `trial`, a changed copy of `board` (which stands as last given to
    /// [`Whole::moved`]), is as whole as when the pass began.
    pub(super) fn kept(&self, board: &Board, trial: &Board) -> bool {
        self.broken(&self.now.moved(board, trial)).is_empty()
    }

    /// The pours of `trial`, a changed copy of `board`, if they are as whole ([`Whole::kept`]).
    pub(crate) fn after(&self, board: &Board, trial: &Board) -> Option<PourPieces> {
        Some(self.now.moved(board, trial)).filter(|p| self.broken(p).is_empty())
    }

    /// The zones (by their place in `PourPieces::zones`) that `pours` leaves less whole.
    fn broken(&self, pours: &PourPieces) -> Vec<usize> {
        let least = |was: f64| was - (LOSS * was).max(LOSS_MM2).min(LOSS_MOST * was);
        let zones = self.start.zones().zip(pours.zones()).enumerate();
        zones
            .filter(|(n, (was, now))| {
                now.area(0) < least(was.area(0))
                    || now.total() < least(was.total())
                    || self.start.splits(pours, *n, SUBSTANTIAL.min(SUBSTANTIAL_SHARE * was.area(0)))
            })
            .map(|(n, _)| n)
            .collect()
    }

    /// Where `trial`, a changed copy of `board`, cuts pours apart that it leaves less whole than
    /// when the pass began (none: it leaves them whole).
    pub(super) fn cuts(&self, board: &Board, trial: &Board, bare: &PourPieces) -> Option<Vec<(LayerId, Vec<Point>)>> {
        let after = self.now.moved(board, trial);
        let broken = self.broken(&after);
        (!broken.is_empty()).then(|| bare.cuts(&after, |z| broken.contains(&z), CUT_SIDE))
    }

    /// Where `trial`, a changed copy of `board`, cuts any pour apart.
    pub(super) fn all_cuts(&self, board: &Board, trial: &Board, bare: &PourPieces) -> Vec<(LayerId, Vec<Point>)> {
        bare.cuts(&self.now.moved(board, trial), |_| true, CUT_SIDE)
    }

    /// Takes `trial` for `board`.
    pub(crate) fn moved(&mut self, board: &Board, trial: &Board) {
        self.now = self.now.moved(board, trial);
    }
}

/// Track ends of `net` in one of its vias off the centre.
pub(super) fn off_centre(board: &Board, net: NetId) -> usize {
    let vias: Vec<_> = board.vias().filter(|(_, v)| v.net == net).map(|(_, v)| v).collect();
    let off = |l: LayerId, p: Point| {
        vias.iter().any(|v| v.position != p && v.shape_on(l).is_some_and(|s| s.contains_point(p)))
    };
    let tracks = board.tracks().filter(|(_, t)| t.net == net).map(|(_, t)| t);
    tracks.flat_map(|t| [(t.layer, t.seg.a), (t.layer, t.seg.b)]).filter(|&(l, p)| off(l, p)).count()
}

/// Whether `net` still hurts a supply pour.
fn hurts(board: &Board, net: NetId) -> bool {
    pour_traces(board).iter().any(|t| t.net == net && t.hurts())
}

/// Where the traces of `net` that hurt supply pours on `trial` run, on whose layers, if they hurt
/// them materially more than on `board`: `TraceInPour` is counted once per net and zone, however
/// far the trace runs there.
pub(super) fn hurts_more(board: &Board, trial: &Board, net: NetId) -> Option<Vec<(LayerId, Point)>> {
    let of =
        |b: &Board| -> Vec<PourTrace> { pour_traces(b).into_iter().filter(|t| t.net == net && t.hurts()).collect() };
    let now = of(trial);
    if now.is_empty() {
        return None;
    }
    let (was, is) = (Harm::sum(&of(board), net), Harm::sum(&now, net));
    let more = is.run > was.run + GAIN.0.max(GAIN.1 * was.run) || is.lack > was.lack;
    more.then(|| {
        let mut at = Vec::new();
        for (l, points) in super::budget::copper_at(trial, net) {
            let zones = now.iter().filter(|t| t.layer == l).map(|t| trial.zone(t.zone));
            let zones: Vec<&Zone> = zones.collect();
            at.extend(points.into_iter().filter(|p| zones.iter().any(|z| z.outline.contains(*p))).map(|p| (l, p)));
        }
        at
    })
}

/// Nets with a trace that hurts a supply pour and that may be routed again, the most first.
fn flagged(board: &Board, opts: &RouteOptions) -> Vec<NetId> {
    let traces = pour_traces(board);
    let nets: BTreeSet<NetId> = traces.iter().filter(|t| t.hurts()).map(|t| t.net).collect();
    let mut nets: Vec<(Harm, NetId)> = nets
        .into_iter()
        .filter(|&n| opts.nets.as_ref().is_none_or(|s| s.contains(&n)) && movable(board, n))
        .map(|n| (Harm::sum(&traces, n), n))
        .collect();
    nets.sort_by(|(a, m), (b, n)| {
        (b.run + b.lack).total_cmp(&(a.run + a.lack)).then_with(|| board.net(*m).name.cmp(&board.net(*n).name))
    });
    nets.into_iter().map(|x| x.1).collect()
}

/// Copies of `board` without one of `net`'s runs that lie in a supply pour each, the longest
/// there first, then without all its router copper; with the length (nm) taken off.
fn bare(board: &Board, net: NetId) -> Vec<(f64, Board)> {
    let zones: Vec<&Zone> =
        board.zones().map(|(_, z)| z).filter(|z| z.net != net && board.net(z.net).kind != NetKind::Ground).collect();
    let within = |t: TrackId| {
        let t = board.track(t);
        let on: Vec<&Zone> = zones.iter().copied().filter(|z| z.layer == t.layer).collect();
        crate::astar::over_zones(&on, t.seg.a, t.seg.b).0
    };
    let groups = link_groups(board, net);
    let mut runs: Vec<(f64, usize)> = groups
        .iter()
        .enumerate()
        .map(|(k, g)| (g.iter().map(|&t| within(t)).sum::<f64>(), k))
        .filter(|&(l, _)| l > 0.0 && groups.len() > 1)
        .collect();
    runs.sort_by(|a, b| b.0.total_cmp(&a.0).then(a.1.cmp(&b.1)));
    runs.truncate(MAX_RUNS);
    let mut out: Vec<Board> = runs.into_iter().map(|(_, k)| without_link(board, net, &groups[k])).collect();
    let mut all = board.clone();
    strip_unfixed(&mut all, &BTreeSet::from([net]));
    out.push(all);
    out.into_iter().map(|b| (copper_len(board, net) - copper_len(&b, net), b)).collect()
}

/// `net` routed again whole by the router's own search at the prices `way`
/// ([`PLAIN_WAYS`]), and optimised. `Err`: how many vias more than it may have it came to,
/// where that is too many to optimise (0: it did not route).
fn plain(board: &Board, net: NetId, way: (f64, f64, bool), opts: &RouteOptions) -> Result<Board, usize> {
    let (price, via_mm, cap) = way;
    let mut b = board.clone();
    let sub = RouteOptions {
        nets: Some(vec![net]),
        remove_existing: true,
        delay_detours: false,
        pour_repairs: 0,
        decap_drops: false,
        cleanup: false,
        thermal_relief: false,
        via_budgets: cap,
        via_budget_cap: cap,
        via_cost_mm: via_mm,
        supply_pour_price: price,
        ..opts.clone()
    };
    if !route_board_unsealed(&mut b, &sub).failed.is_empty() {
        return Err(0);
    }
    // The optimiser takes off a via at most here and there: one far past the budget is not
    // worth its time.
    let vias = b.vias().filter(|(_, v)| v.net == net).count();
    let over = via_limit(board, net).map_or(0, |k| vias.saturating_sub(k));
    if over > 1 {
        return Err(over);
    }
    optimize_on(&mut b, Some(&[net]), opts.snap.max(1), Some((opts.pitch, opts.grid_origin)));
    Ok(b)
}

/// `net` routed again whole each of the [`PLAIN_WAYS`].
fn plains(board: &Board, net: NetId, opts: &RouteOptions) -> Vec<Board> {
    let memo = router_core::memo::handle();
    let at = |way| memo.enter(|| plain(board, net, way, opts));
    let [cheap, dear, capped] = PLAIN_WAYS;
    let (a, (b, c)) = rayon::join(
        || at(cheap),
        || {
            let b = at(dear);
            // Counting vias is slow. It finds much the same where the route is within the
            // budget anyway, and hardly ever a way where that is far over it.
            let more = match &b {
                Ok(b) => !within_vias(board, b, net),
                Err(over) => *over == 0,
            };
            let c = more.then(|| at(capped));
            (b, c)
        },
    );
    [Some(a), Some(b), c].into_iter().flatten().flatten().collect()
}

/// `b` with the vias of `net` it has over `board` filled and capped where they are in a pad, as
/// the router leaves its own (`drc::seal_vias_in_pads`).
fn sealed(board: &Board, mut b: Board, net: NetId) -> Board {
    let had: BTreeSet<ViaId> = board.vias().map(|(id, _)| id).collect();
    router_core::drc::seal_vias_in_pads(&mut b, |id, v| v.net == net && !had.contains(&id));
    b
}

/// The boards `make` gives at `prices`, in their order. The first is asked alone, for the
/// others to search on what it found out.
fn found_at(prices: &[Price], make: impl Fn(Price) -> Option<Board> + Sync) -> Vec<Board> {
    make(prices[0]).into_iter().chain(at_prices(&prices[1..], make).into_iter().flatten()).collect()
}

/// What the trials of one net are measured against.
struct Before<'a> {
    board: &'a Board,
    net: NetId,
    harm: Harm,
    vias: BTreeSet<ViaId>,
}

impl Before<'_> {
    /// Of `found` (the net routed again, `len` nm of it taken off before) those worth judging,
    /// with what they cost and where they cut pours apart (`bare`: the pours without the
    /// copper taken off).
    #[allow(clippy::type_complexity)]
    fn screen(
        &self,
        found: Vec<Board>,
        len: f64,
        (whole, bare): (&Whole, &PourPieces),
    ) -> Vec<(f64, Board, Option<Vec<(LayerId, Vec<Point>)>>)> {
        let (board, net) = (self.board, self.net);
        let trials: Vec<Board> = found
            .into_iter()
            .map(|b| sealed(board, b, net))
            .filter(|b| affordable(board, b, net, len) && within_vias(board, b, net))
            .collect();
        let memo = router_core::memo::handle();
        let found: Vec<_> = trials
            .par_iter()
            .map(|b| {
                memo.enter(|| {
                    let now = Harm::of(b, net);
                    now.better_than(self.harm).then(|| (now, whole.cuts(board, b, bare)))
                })
            })
            .collect();
        let in_pads = |b: &Board| {
            let new = |id: ViaId, v: &router_core::board::Via| v.net == net && !self.vias.contains(&id);
            b.vias().filter(|(id, v)| new(*id, v) && b.via_filled_and_capped(v)).count() as f64
        };
        trials
            .into_iter()
            .zip(found)
            .filter_map(|(b, f)| f.map(|f| (b, f)))
            // Length in pours counts twice: once laid, once in the way; a via in a pad, which
            // is filled and capped, as one via more.
            .map(|(b, (now, cuts))| {
                (cost(board, &b, net) + 2.0 * now.run + 10.0 * now.lack + in_pads(&b) * VIA_NM, b, cuts)
            })
            .collect()
    }
}

/// The ways found to route `net` again on `bare`, a copy of `was.board` without `len` nm of
/// its copper (`all`: without any it may move): those worth judging, the best first.
fn trials(was: &Before<'_>, (len, bare): (f64, Board), all: bool, ctx: &Ctx, pours: &Whole) -> Vec<Board> {
    let (board, net) = (was.board, was.net);
    let open = pours.now.moved(board, &bare);
    let seen = &mut HashSet::new();
    let islands = pieces(&bare, net);
    let clean = || {
        let mut out: Vec<(f64, Board)> = Vec::new();
        let mut ctx = Ctx { pours: Some(open.clone()), ..ctx.clone() };
        if !(2..=MAX_ISLANDS).contains(&islands.len()) {
            return out;
        }
        // The shortest order only: on a real board no other ever led to a change kept.
        let Some(order) = orders(&bare, &islands).into_iter().next() else { return out };
        for ways in [&WAYS[..], &CUT_WAYS[..]] {
            let grounds = Grounds::default();
            let found = found_at(ways, |price| {
                let mut b = bare.clone();
                chain(&mut b, net, &islands, &order, price, &ctx, &grounds).map(|()| b)
            });
            let mut cut = false;
            for (cost, b, cuts) in was.screen(found, len, (pours, &open)) {
                match cuts {
                    None => out.push((cost, b)),
                    Some(at) => {
                        cut = true;
                        ctx.cuts.add(&at);
                    }
                }
            }
            if !cut {
                break;
            }
        }
        out
    };
    let whole = || {
        let found = if all { plains(board, net, &ctx.opts) } else { Vec::new() };
        let found = was.screen(found, len, (pours, &open));
        found.into_iter().filter(|t| t.2.is_none()).map(|t| (t.0, t.1)).collect::<Vec<_>>()
    };
    let memo = router_core::memo::handle();
    let (mut out, more) = rayon::join(|| memo.enter(clean), || memo.enter(whole));
    out.extend(more);
    out.retain(|(_, b)| seen.insert(laid(b, net)));
    out.sort_by(|a, b| a.0.total_cmp(&b.0));
    out.into_iter().map(|t| t.1).collect()
}

/// Tries to route `net` out of the supply pours, a run at a time, then whole; `true` if a
/// change was kept.
fn attempt(board: &mut Board, net: NetId, ctx: &Ctx, judge: &mut Judge) -> bool {
    let Goal::Pours(.., pours) = &judge.goal else { return false };
    let was = Before { board, net, harm: Harm::of(board, net), vias: board.vias().map(|(id, _)| id).collect() };
    let bares = bare(board, net);
    let last = bares.len() - 1;
    // Searched together, though the first change kept makes the rest vain: few are kept.
    let memo = router_core::memo::handle();
    let found: Vec<Vec<Board>> = bares
        .into_par_iter()
        .enumerate()
        .map(|(k, bare)| memo.enter(|| trials(&was, bare, k == last, ctx, pours)))
        .collect();
    let spent = judge.judged;
    for (k, found) in found.into_iter().enumerate() {
        for b in found {
            if judge.judged >= spent + JUDGED_EACH * (k + 1) {
                break;
            }
            if judge.keeps(board, b, net) {
                return true;
            }
        }
    }
    false
}

/// Routes each plain net of the run that hurts another net's supply pour
/// (`drc::traces_in_pours`) again round the pours, its other copper and every other net's as
/// they are (see the module): the runs lying in a pour one at a time, then the whole net.
/// Plain nets beside the copper it leaves are straightened with it where they may now run
/// with fewer bends.
/// Only nets [`clean_reroute`] may move as signals (no pairs, match-group members, length
/// windows, nets with copper areas or a delay or return path to keep); held and locked copper
/// stays. Each change is kept only if the net runs less in supply pours or squeezes them
/// less, and neither more, on [`clean_reroute`]'s terms: as connected, as wide, no more strict
/// tees or jogs, no more vias unless within its budget, at most half the copper taken off
/// (plus 2 mm) added, no other net's pour, ground's included, cut into substantial parts or
/// materially smaller than when the pass began (all changes together), and no DRC violation
/// or warning kind above what the board had then. Returns the changes kept.
pub fn leave_pours(board: &mut Board, opts: &RouteOptions) -> usize {
    // Its judges check many copies of the board; no pad, zone or rule moves.
    router_core::memo::with_memo(|| leave(board, opts))
}

fn leave(board: &mut Board, opts: &RouteOptions) -> usize {
    if !board.partitions.is_empty() || flagged(board, opts).is_empty() {
        return 0;
    }
    let ctx = Ctx { supply_only: true, ..Ctx::new(board, opts.pitch, opts.grid_origin, opts.clone()) };
    let mut judge = Judge::new(board, opts.snap);
    judge.goal = Goal::Pours(judge.cur.clone(), Thin::of(board), Whole::of(board));
    judge.most = MAX_JUDGED;
    let mut done = 0;
    // Nets with no way that came as far as a DRC run (none within the via budget, or with
    // enough less in pours): another net's leaving seldom gives them one.
    let mut hopeless = BTreeSet::new();
    // Changes kept when a net was last tried in vain: until there is another, it would be again.
    let mut vain: BTreeMap<NetId, usize> = BTreeMap::new();
    for round in 0..ROUNDS {
        let mut kept = 0;
        for net in flagged(board, opts).into_iter().filter(|n| !hopeless.contains(n)).collect::<Vec<_>>() {
            if vain.get(&net) == Some(&(done + kept)) {
                continue;
            }
            let t0 = std::time::Instant::now();
            let was = Harm::of(board, net);
            let before = judge.judged;
            let mut n = 0;
            while n < MAX_RUNS && hurts(board, net) {
                if !attempt(board, net, &ctx, &mut judge) {
                    vain.insert(net, done + kept + n);
                    break;
                }
                n += 1;
            }
            if judge.judged == before {
                hopeless.insert(net);
            }
            kept += n;
            let now = Harm::of(board, net);
            tracing::debug!(
                target: "leave_pours",
                round,
                net = %board.net(net).name,
                was_mm = was.run / 1e6,
                now_mm = now.run / 1e6,
                was_lack_mm = was.lack / 1e6,
                now_lack_mm = now.lack / 1e6,
                kept = n,
                judged = judge.judged,
                ms = t0.elapsed().as_secs_f64() * 1e3,
                "supply pour reroute"
            );
        }
        done += kept;
        if kept == 0 {
            break;
        }
    }
    done
}

#[cfg(test)]
mod tests {
    use router_core::board::{Footprint, FootprintPin, Padstack, Placement};
    use router_core::rules::{LayerRule, NetClass, Rules};
    use router_core::units::UM;
    use router_core::{Polygon, Rect, Shape, Stackup};

    use super::*;
    use crate::pathfinder::pours_whole;

    fn mm(x: f64, y: f64) -> Point {
        Point::new((x * 1e6).round() as i64, (y * 1e6).round() as i64)
    }

    const TOP: LayerId = LayerId(0);

    /// A ground pour of 0.25 mm minimum width with a pad in a pocket of another net's
    /// tracks, whose way out is `gap` mm wide between the voids.
    fn pocket(gap: f64) -> (Board, NetId) {
        let rules = Rules::new(NetClass::new("default", LayerRule::new(150 * UM, 150 * UM)));
        let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, mm(20.0, 20.0)));
        let mut b = Board::new("t", Stackup::kicad_signal(2), rules, outline);
        let gnd = b.add_net("GND", None).unwrap();
        let s = b.add_net("S", None).unwrap();
        b.add_zone(Zone {
            name: None,
            net: gnd,
            layer: TOP,
            outline: Polygon::from_rect(&Rect::new(mm(1.0, 1.0), mm(19.0, 19.0))),
            priority: 0,
            holes: vec![],
            thermal: None,
            hatched: false,
            clearance: None,
            min_thickness: Some(250 * UM),
            remove_islands: None,
        })
        .unwrap();
        let ps = b.add_padstack(Padstack::smd("p", TOP, Shape::circle(Point::ORIGIN, 300 * UM)));
        let fp = b.add_footprint(Footprint {
            name: "P".into(),
            pins: vec![FootprintPin { name: "1".into(), padstack: ps, offset: Point::ORIGIN, rotation_mdeg: 0 }],
            courtyard: None,
        });
        for (name, at) in [("IN", mm(10.0, 10.0)), ("OUT", mm(3.0, 3.0))] {
            let c = b.place_component(name, fp, Placement::front(at, 0)).unwrap();
            let p = b.component(c).pads[0];
            b.connect_pad(p, gnd).unwrap();
        }
        // Round the pad but for the way out through the right side.
        let up = 10.0 + (gap + 0.45) / 2.0;
        let down = 10.0 - (gap + 0.45) / 2.0;
        for w in [(12.0, up), (12.0, 12.0), (8.0, 12.0), (8.0, 8.0), (12.0, 8.0), (12.0, down)].windows(2) {
            let (p, q) = (mm(w[0].0, w[0].1), mm(w[1].0, w[1].1));
            b.add_track(s, TOP, p, q, 150 * UM, FixedState::Unfixed).unwrap();
        }
        (b, s)
    }

    /// A way as wide as the fab's minimum track but narrower than the zone's joins a pad only
    /// in the model.
    #[test]
    fn a_pad_behind_a_way_under_the_zones_minimum_width_is_cut_off() {
        let (wide, s) = pocket(1.0);
        let (narrow, _) = pocket(0.22);
        let mut thin = Thin::of(&wide);
        assert_eq!(thin.0.iter().map(|t| t.width).collect::<Vec<_>>(), [250 * UM, 125 * UM]);
        assert!(pours_whole(&wide, &narrow, s), "the fab could");
        assert!(!thin.whole(&wide, &narrow, s));
        assert!(thin.whole(&wide, &wide, s));
        thin.moved();
        assert!(thin.whole(&narrow, &wide, s));
    }

    #[test]
    fn track_ends_off_a_vias_centre_are_counted() {
        let (mut b, s) = pocket(1.0);
        let ps =
            b.add_padstack(Padstack::through("v", b.stackup().all(), Shape::circle(Point::ORIGIN, 300 * UM), 300 * UM));
        b.add_via(s, mm(12.0, 12.0), ps, None, FixedState::Unfixed).unwrap();
        assert_eq!(off_centre(&b, s), 0);
        b.add_track(s, TOP, mm(12.1, 12.0), mm(14.0, 12.0), 150 * UM, FixedState::Unfixed).unwrap();
        assert_eq!(off_centre(&b, s), 1);
    }

    /// One warning per net and pour is no licence to run further in it.
    #[test]
    fn a_trace_further_through_a_supply_pour_hurts_it_more() {
        let board = |ways: &[(f64, f64)]| {
            let (mut b, s) = pocket(1.0);
            let old: Vec<_> = b.tracks().map(|(id, _)| id).collect();
            old.into_iter().for_each(|id| {
                b.remove_track(id);
            });
            let rail = b.add_net("VCC3V3", None).unwrap();
            let zone = Zone { net: rail, layer: LayerId(1), ..b.zones().next().unwrap().1.clone() };
            b.add_zone(zone).unwrap();
            let round = Shape::circle(Point::ORIGIN, 300 * UM);
            let ps = b.add_padstack(Padstack::through("v", b.stackup().all(), round, 300 * UM));
            for y in [2.0, 18.0] {
                b.add_via(rail, mm(10.0, y), ps, None, FixedState::UserFixed).unwrap();
            }
            for &(x, y) in ways {
                b.add_track(s, LayerId(1), mm(x, y), mm(17.0, y), 150 * UM, FixedState::Unfixed).unwrap();
            }
            let warnings = router_core::drc::traces_in_pours(&b).len();
            (b, s, warnings)
        };
        let (short, s, n) = board(&[(5.0, 5.0)]);
        let (long, _, m) = board(&[(5.0, 5.0), (8.0, 8.0)]);
        assert_eq!((n, m), (1, 1), "the check counts both alike");
        assert!(hurts_more(&short, &short, s).is_none());
        assert!(hurts_more(&long, &short, s).is_none());
        let at = hurts_more(&short, &long, s).expect("9 mm more");
        assert!(at.iter().all(|a| a.0 == LayerId(1)) && at.iter().any(|a| a.1.y == mm(0.0, 8.0).y));
        // Too short to hurt the pour, a trace may cross it.
        let (none, _, _) = board(&[]);
        let (across, _, k) = board(&[(14.0, 5.0)]);
        assert_eq!(k, 0);
        assert!(hurts_more(&none, &across, s).is_none());
    }

    /// A ground pour of 18 × 18 mm on the bottom, joined to one on top at its four corners, and
    /// a signal net.
    fn grounds() -> (Board, NetId) {
        let (mut b, s) = pocket(1.0);
        let old: Vec<_> = b.tracks().map(|(id, _)| id).collect();
        old.into_iter().for_each(|id| {
            b.remove_track(id);
        });
        let top = b.zones().next().unwrap().1.clone();
        let gnd = top.net;
        b.add_zone(Zone { layer: LayerId(1), ..top }).unwrap();
        let ps =
            b.add_padstack(Padstack::through("v", b.stackup().all(), Shape::circle(Point::ORIGIN, 300 * UM), 300 * UM));
        for (x, y) in [(2.0, 2.0), (18.0, 2.0), (2.0, 18.0), (18.0, 18.0)] {
            b.add_via(gnd, mm(x, y), ps, None, FixedState::UserFixed).unwrap();
        }
        (b, s)
    }

    fn with(b: &Board, net: NetId, (x, y): (f64, f64), (u, v): (f64, f64)) -> Board {
        let mut b = b.clone();
        b.add_track(net, LayerId(1), mm(x, y), mm(u, v), 150 * UM, FixedState::Unfixed).unwrap();
        b
    }

    /// Halves of a pour are a loss although the layer above joins them; a corner is none.
    #[test]
    fn a_pour_cut_apart_is_not_whole_but_a_sliver_is_no_loss() {
        let (b, s) = grounds();
        let whole = Whole::of(&b);
        let halves = with(&b, s, (10.0, 0.5), (10.0, 19.5));
        assert!(pours_whole(&b, &halves, s), "joined through the vias");
        assert!(!whole.kept(&b, &halves));
        let bare = PourPieces::new(&b);
        let cuts = whole.cuts(&b, &halves, &bare).unwrap();
        assert!(
            cuts.iter().all(|(l, at)| *l == LayerId(1) && at.iter().all(|p| (p.x - mm(10.0, 0.0).x).abs() < 1_000_000))
        );
        assert!(!cuts.is_empty());
        // A strip of the edge, held by nothing.
        let corner = with(&b, s, (17.0, 7.0), (19.5, 9.5));
        let corner = with(&corner, s, (19.5, 9.5), (19.4, 9.5));
        assert!(whole.kept(&b, &corner));
        assert!(whole.cuts(&b, &corner, &bare).is_none());
    }

    /// Slots none of which is a loss are one together.
    #[test]
    fn what_kept_reroutes_take_is_added_up() {
        let (start, s) = grounds();
        let mut whole = Whole::of(&start);
        let mut b = start.clone();
        let mut taken = 0;
        for k in 0..10 {
            let y = 5.0 + k as f64;
            let slot = |b: &Board| with(b, s, (7.0, y), (13.0, y));
            assert!(Whole::of(&start).kept(&start, &slot(&start)), "one slot alone");
            let next = slot(&b);
            if !whole.kept(&b, &next) {
                break;
            }
            whole.moved(&b, &next);
            b = next;
            taken += 1;
        }
        assert!((1..5).contains(&taken), "{taken}");
    }
}
