//! Traces in other nets' supply pours, routed again round them on the finished board.
//!
//! Negotiation prices nothing for a trace's way through a rail's pour: pours are areas, not
//! obstacles, and `pours_whole` only sees a pour that falls into islands. Where one hurts the
//! pour (`router_core::drc::traces_in_pours`), [`leave_pours`] takes the runs that lie in it
//! off, one at a time, then the whole net, and routes them again by the clean search with
//! moves over supply pours priced. The router's own search, free of the clean shapes the
//! optimiser can still give a route, tries the whole net too.

use router_core::board::NetKind;
use router_core::drc::{PourTrace, pour_traces};

use super::*;
use crate::optimize::optimize_on;
use crate::pathfinder::{pours_whole, route_board_unsealed};

/// Prices of the clean searches: vias, and moves over supply pours.
const WAYS: [Price; 6] = [
    Price { via_mm: 2.0, pours: 3.0 },
    Price { via_mm: 5.0, pours: 3.0 },
    Price { via_mm: 1.0, pours: 10.0 },
    Price { via_mm: 5.0, pours: 10.0 },
    Price { via_mm: 12.0, pours: 10.0 },
    Price { via_mm: 12.0, pours: 40.0 },
];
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
pub(super) struct Thin(Vec<(Coord, router_core::memo::Handle)>);

impl Thin {
    fn of(board: &Board) -> Thin {
        let most = board.zones().filter_map(|(_, z)| z.min_thickness).max().unwrap_or(0);
        let widths = [most, most / 2].into_iter().filter(|&w| w > board.rules.limits.min_trace_width);
        Thin(widths.map(|w| (w, router_core::memo::Handle::fresh())).collect())
    }

    /// Whether `trial` (`net` routed again on `board`) leaves every other net's pours in no
    /// more islands at each width.
    pub(super) fn whole(&self, board: &Board, trial: &Board, net: NetId) -> bool {
        let at = |b: &Board, w: Coord| {
            let mut b = b.clone();
            b.rules.limits.min_trace_width = w;
            b
        };
        self.0.iter().all(|(w, memo)| memo.enter(|| pours_whole(&at(board, *w), &at(trial, *w), net)))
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

/// `net` routed again whole by the router's own search, and optimised.
fn plain(board: &Board, net: NetId, (price, via_mm, cap): (f64, f64, bool), opts: &RouteOptions) -> Option<Board> {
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
        return None;
    }
    // The optimiser takes off a via at most here and there: one far past the budget is not
    // worth its time.
    let count = |b: &Board| b.vias().filter(|(_, v)| v.net == net).count();
    if via_limit(board, net).is_some_and(|k| count(&b) > k + 1) {
        return None;
    }
    optimize_on(&mut b, Some(&[net]), opts.snap.max(1), Some((opts.pitch, opts.grid_origin)));
    Some(b)
}

/// `b` with the vias of `net` it has over `board` filled and capped where they are in a pad, as
/// the router leaves its own (`drc::seal_vias_in_pads`).
fn sealed(board: &Board, mut b: Board, net: NetId) -> Board {
    let had: BTreeSet<ViaId> = board.vias().map(|(id, _)| id).collect();
    router_core::drc::seal_vias_in_pads(&mut b, |id, v| v.net == net && !had.contains(&id));
    b
}

/// Tries to route `net` out of the supply pours, a run at a time, then whole; `true` if a
/// change was kept.
fn attempt(board: &mut Board, net: NetId, ctx: &Ctx, judge: &mut Judge) -> bool {
    let was = Harm::of(board, net);
    let had: BTreeSet<ViaId> = board.vias().map(|(id, _)| id).collect();
    let bares = bare(board, net);
    let whole = bares.len() - 1;
    let spent = judge.judged;
    for (k, (len, bare)) in bares.into_iter().enumerate() {
        let mut found: Vec<Board> = Vec::new();
        let islands = pieces(&bare, net);
        if (2..=MAX_ISLANDS).contains(&islands.len()) {
            for o in orders(&bare, &islands) {
                let grounds = Grounds::default();
                found.extend(up_to_none(&WAYS, |price| {
                    let mut b = bare.clone();
                    chain(&mut b, net, &islands, &o, price, ctx, &grounds).map(|()| b)
                }));
            }
        }
        if k == whole {
            let base: &Board = board;
            let memo = router_core::memo::handle();
            let more: Vec<Option<Board>> =
                PLAIN_WAYS.par_iter().map(|&w| memo.enter(|| plain(base, net, w, &ctx.opts))).collect();
            found.extend(more.into_iter().flatten());
        }
        let mut seen: HashSet<Vec<Laid>> = HashSet::new();
        let mut trials: Vec<Board> = found
            .into_iter()
            .map(|b| sealed(board, b, net))
            .filter(|b| seen.insert(laid(b, net)) && affordable(board, b, net, len) && within_vias(board, b, net))
            .collect();
        let memo = router_core::memo::handle();
        let harm: Vec<Harm> = trials.par_iter().map(|b| memo.enter(|| Harm::of(b, net))).collect();
        let in_pads = |b: &Board| {
            b.vias().filter(|(id, v)| v.net == net && b.via_filled_and_capped(v) && !had.contains(id)).count() as f64
        };
        let mut trials: Vec<(f64, Board)> = trials
            .drain(..)
            .zip(harm)
            .filter(|(_, now)| now.better_than(was))
            // Length in pours counts twice: once laid, once in the way; a via in a pad, which
            // is filled and capped, as one via more.
            .map(|(b, now)| (cost(board, &b, net) + 2.0 * now.run + 10.0 * now.lack + in_pads(&b) * VIA_NM, b))
            .collect();
        trials.sort_by(|a, b| a.0.total_cmp(&b.0));
        for (_, b) in trials {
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
/// Only nets [`clean_reroute`] may move as signals (no pairs, match-group members, length
/// windows, nets with copper areas or a delay or return path to keep); held and locked copper
/// stays. Each change is kept only if the net runs less in supply pours or squeezes them
/// less, and neither more, on [`clean_reroute`]'s terms: as connected, as wide, no more strict
/// tees or jogs, no more vias unless within its budget, at most half the copper taken off
/// (plus 2 mm) added, no other net's pour cut into more pieces and no DRC violation or
/// warning kind above what the board had when the pass began. Returns the changes kept.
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
    judge.goal = Goal::Pours(judge.cur.clone(), Thin::of(board));
    judge.most = MAX_JUDGED;
    let mut done = 0;
    // Nets with no way that came as far as a DRC run (none within the via budget, or with
    // enough less in pours): another net's leaving seldom gives them one.
    let mut hopeless = BTreeSet::new();
    for round in 0..ROUNDS {
        let mut kept = 0;
        for net in flagged(board, opts).into_iter().filter(|n| !hopeless.contains(n)).collect::<Vec<_>>() {
            let t0 = std::time::Instant::now();
            let was = Harm::of(board, net);
            let before = judge.judged;
            let mut n = 0;
            while n < MAX_RUNS && hurts(board, net) && attempt(board, net, &ctx, &mut judge) {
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
        let thin = Thin::of(&wide);
        assert_eq!(thin.0.iter().map(|t| t.0).collect::<Vec<_>>(), [250 * UM, 125 * UM]);
        assert!(pours_whole(&wide, &narrow, s), "the fab could");
        assert!(!thin.whole(&wide, &narrow, s));
        assert!(thin.whole(&wide, &wide, s) && thin.whole(&narrow, &wide, s));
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
}
