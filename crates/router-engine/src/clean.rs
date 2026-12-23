//! Leftover strict tees and jogs, routed again clean on the settled board.
//!
//! The pipeline runs it last (`router_pipeline::CleanJoins`), on the finished board.
//!
//! The negotiation's searches do not see the shape of a join: a diagonal finished by one
//! lattice step into a via puts three track ends on it (`StrictTee`), and an offset of a
//! step or two between parallel runs is a jog (`Jogs`). The optimiser's local passes
//! (`optimize::trim_anchor_stubs`, `optimize::dejog`) take most of them, each with one
//! end of the piece it reshapes fixed. What is left needs a via and the runs on its
//! layers to move together: [`clean_reroute`] takes that copper off and routes it again
//! alone by a search ([`search`]) in which the shapes the rules ask for are part of the state:
//!
//! - 45° turns only, none inside a pad or via of the net, nor within the pad of a via the
//!   path drops or is about to drop (hard: no third track end on an anchor);
//! - two opposite turns under 0.5 mm apart (a jog) cost [`JOG_COST`] of track.
//!
//! The smallest change comes first: the piece of a run round the fault, cut on either
//! side where its track goes straight on, then the whole run between two anchors or the
//! whole net as one open chain of its islands where that costs little. Then a piece that
//! ran to an end of its run is led to another anchor of the net instead (its fault is a
//! third end there), or into its pad off the centre ([`Phase::Ends`]), least copper first,
//! then whole runs at the full bound: no way may add more than half the piece it replaces
//! plus 2 mm ([`affordable`]). Supplies may branch at pads and vias, so only their tees
//! elsewhere are faults: [`stars`] moves those onto an anchor. Other copper stays where it
//! is (moving other nets aside was tried: it never gained a net on a real board).
//! Everything is transactional, judged on the whole board's DRC.

use std::cmp::Reverse;
use std::collections::{BTreeMap, BTreeSet, BinaryHeap, HashSet};

use router_core::board::Zone;
use router_core::connectivity::copper_islands;
use router_core::drc::{ViolationKind as K, layout};
use router_core::ids::{ItemRef, NetId, PadstackId, TrackId, ViaId};
use router_core::units::{Coord, MM};
use router_core::{Board, FixedState, LayerId, LayerSet, Point, Shape};

use crate::access::{Access, Conn, chain_order, daisy_chainable, island_access, pin_necks};
use crate::astar::{ANTIPAD_COST, Avoid, Congestion, Env, F, HOLE_NECK_COST, Path, Seg, ViaAt, merge};
use crate::branches::clip_outside;
use crate::fx::FxMap;
use crate::grid::{DIRS, Grid, dir_of, doglegs, octile, turn};
use crate::optimize::{copper_islands_of, islands_of, merge_straight};
use crate::pathfinder::{Job, JobRoute, RouteOptions, commit, pours_whole, strip_unfixed, tune};
use crate::soft::SoftIndex;

mod stars;

/// What a jog costs the search, as track length (nm).
const JOG_COST: f64 = 4.0 * MM as f64;
/// What a 45° turn costs, in lattice pitches: a bend is only worth a step saved.
const TURN_COST: f64 = 1.0;
/// Resolution of the length since the last turn kept in the search state (nm).
const RUN_UNIT: Coord = 50_000;
/// Units of [`RUN_UNIT`] after which a run is long enough for anything (`JOG_SHORT`).
const RUN_CAP: u8 = (layout::JOG_SHORT / RUN_UNIT) as u8;
/// Widest reach (lattice steps) of the ways from an off-lattice pad onto the lattice.
const LANDING_MAX: i64 = 8;
/// Chain orders tried per net.
const ORDERS: usize = 4;
/// Nets with more islands than this keep their routes.
const MAX_ISLANDS: usize = 10;
/// More for moves nearer the edge than fabs like, over the router's own price.
const EDGE_SCALE: f64 = 4.0;
/// How far (nm) either side of a fault the pieces of its link routed again reach, smallest
/// first; then the whole link, then the whole net.
const REACHES: [Coord; 3] = [MM, 3 * MM, 8 * MM];
/// Copper a clean route may add for each length of the piece it replaces, plus
/// [`PIECE_NM`]: a shape fault is worth a step aside, not a way round the board.
const PIECE_FRAC: f64 = 0.5;
/// See [`PIECE_FRAC`].
const PIECE_NM: f64 = 2_000_000.0;
/// Copper a net's clean routes may add, each: this fraction of the net's, plus [`EXTRA_NM`].
const EXTRA_FRAC: f64 = 0.5;
/// See [`EXTRA_FRAC`].
const EXTRA_NM: f64 = 2_000_000.0;
/// How far (nm) from where a run ended other anchors of its net are tried as its end.
const ENDS_REACH: Coord = 12 * MM;
/// The most such anchors tried at once.
const MAX_ENDS: usize = 8;
/// What entering a pad off its centre costs, as track (nm).
const OFF_CENTRE: f64 = 0.5 * MM as f64;
/// What a via more costs a candidate in the order they are judged in, as track (nm).
const VIA_NM: f64 = 3.0 * MM as f64;
/// Whole-board DRC runs the pass may spend.
const MAX_JUDGED: usize = 150;

/// Where a clean search starts or ends.
#[derive(Clone, Debug)]
enum End {
    /// A pad, or existing copper's end or via, and what ending there costs over the way.
    Anchor(Access, f64),
    /// A track of the net cut at lattice node `at`, its route heading `dir` there (from the
    /// search's start to its end); the kept part is long enough to turn at the cut.
    Cut { at: Point, layer: LayerId, dir: usize },
}

impl End {
    fn point(&self) -> Point {
        match self {
            End::Anchor(a, _) => a.point,
            End::Cut { at, .. } => *at,
        }
    }
}

fn step_of(dir: usize, pitch: Coord) -> Point {
    Point::new(DIRS[dir].0 * pitch, DIRS[dir].1 * pitch)
}

/// What the searches charge, so that a board the first way leaves a warning on gets others.
#[derive(Clone, Copy)]
struct Price {
    /// A via, in mm of track.
    via_mm: f64,
    /// Track over other nets' pours, in times its length.
    pours: f64,
}

/// Prices for a piece between its own ends, and for whole links.
const PRICES: [Price; 4] = [
    Price { via_mm: 1.0, pours: 2.0 },
    Price { via_mm: 4.0, pours: 2.0 },
    Price { via_mm: 2.0, pours: 8.0 },
    Price { via_mm: 12.0, pours: 4.0 },
];
/// Prices for a piece between other ends: more of them, for more ways to choose from.
const END_PRICES: [Price; 7] = [
    PRICES[0],
    PRICES[1],
    PRICES[2],
    PRICES[3],
    Price { via_mm: 4.0, pours: 32.0 },
    Price { via_mm: 2.0, pours: 1.0 },
    Price { via_mm: 8.0, pours: 1.0 },
];

/// What precedes a run in the search: how the last turn (or stop) bounds the next one.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
enum Last {
    /// The run left a pad (or an existing anchor): no turn yet.
    Pad,
    /// The run left a via the path dropped: no turn yet.
    Via,
    /// Turned left / right by 45° at the run's start.
    Left,
    Right,
}

/// (i, j, layer index, heading (8: none), run since the last turn or stop, its start).
type State = (i64, i64, usize, usize, u8, Last);

enum Step {
    Start(Vec<Point>),
    Move,
    Via(PadstackId),
}

/// Length `len` (nm) in [`RUN_UNIT`]s, capped.
fn run_of(len: f64) -> u8 {
    ((len / RUN_UNIT as f64) as u64).min(RUN_CAP as u64) as u8
}

/// The turn from heading `dir` to `d` after a run of `run` that began with `last`:
/// `None` if not allowed (over 45°, or inside the via the run left), else the new run's
/// start and whether the run just ended is a jog. `via_run`: runs up to this end inside
/// a via's pad.
fn turned(dir: usize, d: usize, run: u8, last: Last, via_run: u8) -> Option<(Last, bool)> {
    if dir == 8 || d == dir {
        return Some((last, false));
    }
    if turn(dir, d) > 1 || (last == Last::Via && run <= via_run) {
        return None;
    }
    let next = if (dir + 1) % 8 == d { Last::Left } else { Last::Right };
    let jog = run < RUN_CAP && matches!((last, next), (Last::Left, Last::Right) | (Last::Right, Last::Left));
    Some((next, jog))
}

/// A run's bounds once they no longer matter: past [`RUN_CAP`] anything may follow, and a
/// run from a pad only has to leave a via's pad before a via.
fn settle(run: u8, last: Last, via_run: u8) -> (u8, Last) {
    if run >= RUN_CAP || (last == Last::Pad && run > via_run) { (RUN_CAP, Last::Pad) } else { (run, last) }
}

/// The copper of `net`'s own pads and vias, where a route may not turn.
struct Anchors {
    shapes: Vec<(LayerId, Shape)>,
}

impl Anchors {
    fn of(board: &Board, net: NetId) -> Self {
        let mut shapes: Vec<(LayerId, Shape)> = Vec::new();
        for &pd in &board.net(net).pads {
            shapes.extend(board.pad(pd).shapes.iter().cloned());
        }
        for (_, v) in board.vias().filter(|(_, v)| v.net == net) {
            shapes.extend(v.shapes.iter().cloned());
        }
        Anchors { shapes }
    }

    fn cover(&self, l: LayerId, p: Point) -> bool {
        self.shapes.iter().any(|(sl, s)| *sl == l && s.contains_point(p))
    }

    fn cover_any(&self, p: Point) -> bool {
        self.shapes.iter().any(|(_, s)| s.contains_point(p))
    }

    /// Half the larger side of the anchor copper over `p` (0 if none).
    fn reach(&self, p: Point) -> Coord {
        let half = |s: &Shape| s.bbox().width().max(s.bbox().height()) / 2;
        self.shapes.iter().filter(|(_, s)| s.contains_point(p)).map(|(_, s)| half(s)).max().unwrap_or(0)
    }
}

/// Ways from access point `p` onto the lattice on routable layer `li`: the node, the
/// points from `p` to it and their cost. Straight or with one 45° turn outside the pad.
fn landings(env: &Env<'_>, net: NetId, li: usize, p: Point, anchors: &Anchors) -> Vec<((i64, i64), Vec<Point>, f64)> {
    let layer = env.layers[li];
    if let Some(n) = env.grid.node_at(p) {
        return vec![(n, vec![p], 0.0)];
    }
    let r = (anchors.reach(p) / env.grid.pitch + 2).min(LANDING_MAX);
    let mut out = Vec::new();
    for (i, j) in env.grid.near(p, r) {
        for poly in doglegs(p, env.grid.pt(i, j)) {
            if poly.len() == 3 && anchors.cover(layer, poly[1]) {
                continue;
            }
            let cost: Option<f64> = poly
                .windows(2)
                .map(|w| {
                    env.seg_eval(net, layer, w[0], w[1], 0).map(|(_, ov)| env.move_cost(li, w[0], w[1], ov, (i, j)))
                })
                .sum();
            if let Some(c) = cost {
                let turns = poly.len().saturating_sub(2) as f64 * TURN_COST * env.grid.pitch as f64;
                out.push(((i, j), poly, c + turns));
            }
        }
    }
    out
}

/// One clean search (see the module docs) from `src` to `dst`, committed copper hard,
/// tentative copper priced by `env.cong.pf`.
fn search(env: &Env<'_>, net: NetId, src: &[End], dst: &[End]) -> Option<Path> {
    let (board, grid) = (env.board, env.grid);
    let anchors = Anchors::of(board, net);
    let pitch = grid.pitch as f64;
    let via_ps = env.via_padstack(net);
    let via_r = via_ps.map_or(0, |ps| {
        board.padstack(ps).shapes.iter().map(|(_, s)| s.bbox().width().max(s.bbox().height()) / 2).max().unwrap_or(0)
    });
    // A run of at most this many units may end inside a via's pad.
    let via_run = (via_r / RUN_UNIT) as u8;
    let max_stub = board.rules.class(board.net(net).class).max_via_stub;
    let stub_ok = |ps: PadstackId, a: LayerId, b: LayerId| {
        max_stub.is_none_or(|m| {
            let used: LayerSet = [a, b].into_iter().collect();
            board.stackup().via_stub(board.padstack(ps).layers(), used) <= m
        })
    };
    // Goal nodes: the way from the node into the access point, and its cost.
    type Ways = Vec<(Vec<Point>, f64)>;
    let mut goals: FxMap<(i64, i64, usize), Ways> = FxMap::default();
    for t in dst {
        let (t, extra) = match t {
            End::Anchor(a, extra) => (a, *extra),
            End::Cut { at, layer, dir } => {
                // On along the kept track, its first step laid again.
                if let (Some(li), Some((i, j))) = (env.layer_index(*layer), grid.node_at(*at)) {
                    let way = vec![*at, *at + step_of(*dir, grid.pitch)];
                    goals.entry((i, j, li)).or_default().push((way, 0.0));
                }
                continue;
            }
        };
        for li in t.layers.iter().filter_map(|l| env.layer_index(l)) {
            for ((i, j), mut poly, c) in landings(env, net, li, t.point, &anchors) {
                poly.reverse();
                goals.entry((i, j, li)).or_default().push((poly, c + extra));
            }
        }
    }
    if goals.is_empty() {
        return None;
    }
    let targets: Vec<Point> = dst.iter().map(End::point).collect();
    let min_delay = env.delay.iter().copied().fold(f64::INFINITY, f64::min);
    let h =
        |p: Point| targets.iter().map(|&t| octile(p, t)).fold(f64::INFINITY, f64::min) * min_delay * env.tune.weight;

    let mut g: FxMap<State, f64> = FxMap::default();
    let mut parent: FxMap<State, (Option<State>, Step)> = FxMap::default();
    let mut heap = BinaryHeap::new();
    let mut tick = 0u64;
    for s in src {
        let (s, extra) = match s {
            End::Anchor(a, extra) => (a, *extra),
            End::Cut { at, layer, dir } => {
                if let (Some(li), Some((i, j))) = (env.layer_index(*layer), grid.node_at(*at)) {
                    let st = (i, j, li, *dir, RUN_CAP, Last::Pad);
                    g.insert(st, 0.0);
                    parent.insert(st, (None, Step::Start(vec![*at])));
                    tick += 1;
                    heap.push(Reverse((F(h(*at)), tick, st)));
                }
                continue;
            }
        };
        for li in s.layers.iter().filter_map(|l| env.layer_index(l)) {
            for ((i, j), poly, c) in landings(env, net, li, s.point, &anchors) {
                let c = c + extra;
                let n = poly.len();
                let (dir, run, last) = if n < 2 {
                    (8, 0, Last::Pad)
                } else {
                    let d = dir_of(poly[n - 1] - poly[n - 2]).unwrap_or(8);
                    let run = run_of(poly[n - 1].dist(poly[n - 2]));
                    let last = match (n, dir_of(poly[1] - poly[0])) {
                        (3, Some(d0)) if (d0 + 1) % 8 == d => Last::Left,
                        (3, _) => Last::Right,
                        _ => Last::Pad,
                    };
                    let (run, last) = settle(run, last, via_run);
                    (d, run, last)
                };
                let st = (i, j, li, dir, run, last);
                if g.get(&st).is_none_or(|&old| c < old) {
                    g.insert(st, c);
                    parent.insert(st, (None, Step::Start(poly)));
                    tick += 1;
                    heap.push(Reverse((F(c + h(grid.pt(i, j))), tick, st)));
                }
            }
        }
    }
    // Finished states with their way in: returned once nothing cheaper is left.
    let mut done: Option<(f64, State, Vec<Point>)> = None;
    let mut cache: FxMap<(i64, i64, usize, usize), Option<f64>> = FxMap::default();
    let mut via_cache: FxMap<(i64, i64), Option<f64>> = FxMap::default();
    let mut inside: FxMap<(i64, i64, usize), bool> = FxMap::default();
    let mut expanded = 0usize;
    while let Some(Reverse((F(f), _, st))) = heap.pop() {
        if done.as_ref().is_some_and(|d| d.0 <= f) {
            break;
        }
        let gc = g[&st];
        let (i, j, li, dir, run, last) = st;
        let here = grid.pt(i, j);
        if f > gc + h(here) + 1e-6 {
            continue; // stale
        }
        // As cheap with a run long enough for anything: that state does all this one can.
        if dir < 8
            && (run, last) != (RUN_CAP, Last::Pad)
            && g.get(&(i, j, li, dir, RUN_CAP, Last::Pad)).is_some_and(|&o| o <= gc)
        {
            continue;
        }
        expanded += 1;
        if expanded > env.tune.budget {
            break;
        }
        let on_anchor = *inside.entry((i, j, li)).or_insert_with(|| anchors.cover(env.layers[li], here));
        for (poly, c) in goals.get(&(i, j, li)).into_iter().flatten() {
            let mut cost = gc + c;
            // Straight on from a via the path dropped, its end leaves that via's pad: it
            // would be a third track end there.
            if last == Last::Via
                && run_of((run as Coord * RUN_UNIT) as f64 + poly[0].dist(*poly.last().expect("way"))) <= via_run
            {
                continue;
            }
            if poly.len() >= 2 {
                let Some(d) = dir_of(poly[1] - poly[0]) else { continue };
                let Some((l2, jog)) = turned(dir, d, run, last, via_run) else { continue };
                if d != dir && dir < 8 && on_anchor {
                    continue;
                }
                cost += if jog { JOG_COST } else { 0.0 };
                if d != dir && dir < 8 {
                    cost += TURN_COST * pitch;
                }
                if poly.len() == 3 {
                    let len = poly[0].dist(poly[1]);
                    let r2 = if d == dir { run_of(len + (run as Coord * RUN_UNIT) as f64) } else { run_of(len) };
                    let Some(d2) = dir_of(poly[2] - poly[1]) else { continue };
                    let Some((_, jog)) = turned(d, d2, r2, l2, via_run) else { continue };
                    cost += if jog { JOG_COST } else { 0.0 };
                }
            }
            if done.as_ref().is_none_or(|d| cost < d.0) {
                done = Some((cost, st, poly.clone()));
            }
        }
        for (d, &(di, dj)) in DIRS.iter().enumerate() {
            let Some((next, jog)) = turned(dir, d, run, last, via_run) else { continue };
            let bends = dir < 8 && d != dir;
            if bends && on_anchor {
                continue;
            }
            let (ni, nj) = (i + di, j + dj);
            if !grid.contains(ni, nj) {
                continue;
            }
            let there = grid.pt(ni, nj);
            let Some(cost) = *cache.entry((i, j, li, d)).or_insert_with(|| {
                let ov = env.seg_eval(net, env.layers[li], here, there, 0)?.1;
                let c = env.move_cost(li, here, there, ov, (i, j));
                // Near the edge of what fabs like: a last resort here, where nothing
                // else is gained by it.
                let fab = env.prefs.fab_edge[li];
                Some(if fab > 0 && !board.edge_ok(there, fab) { c * EDGE_SCALE } else { c })
            }) else {
                continue;
            };
            let len = here.dist(there);
            let run = if bends { run_of(len) } else { run_of(len + (run as Coord * RUN_UNIT) as f64) };
            let mut ng = gc + cost;
            if bends {
                ng += TURN_COST * pitch;
            }
            if jog {
                ng += JOG_COST;
            }
            let (run, next) = settle(run, next, via_run);
            let ns = (ni, nj, li, d, run, next);
            if g.get(&ns).is_none_or(|&old| ng < old - 1e-9) {
                g.insert(ns, ng);
                parent.insert(ns, (Some(st), Step::Move));
                tick += 1;
                heap.push(Reverse((F(ng + h(there)), tick, ns)));
            }
        }
        // A layer change: the run into it ends (and began) outside its pad.
        let Some(ps) = via_ps.filter(|_| dir < 8 && run > via_run) else { continue };
        if last == Last::Via && run < RUN_CAP {
            continue;
        }
        let span = board.padstack(ps).layers();
        if !span.contains(env.layers[li]) {
            continue;
        }
        let cost = *via_cache.entry((i, j)).or_insert_with(|| {
            if anchors.cover_any(here) {
                return None;
            }
            let ov = env.via_eval(net, ps, here)?;
            let mut c = 1.0 + env.cong.pf * ov as f64 + ANTIPAD_COST * env.antipad_crowding(net, ps, here) as f64;
            if env.hole_binds(ps, here) {
                c += HOLE_NECK_COST;
            }
            Some(c * env.tune.via_cost)
        });
        let Some(cost) = cost else { continue };
        for (lj, &layer) in env.layers.iter().enumerate() {
            if lj == li || !span.contains(layer) || !stub_ok(ps, env.layers[li], layer) {
                continue;
            }
            let ns = (i, j, lj, 8, 0, Last::Via);
            let ng = gc + cost;
            if g.get(&ns).is_none_or(|&old| ng < old - 1e-9) {
                g.insert(ns, ng);
                parent.insert(ns, (Some(st), Step::Via(ps)));
                tick += 1;
                heap.push(Reverse((F(ng + h(here)), tick, ns)));
            }
        }
    }
    tracing::trace!(
        target: "clean_reroute",
        net = %board.net(net).name,
        from = ?src.iter().map(|e| board.at_mm(e.point()).to_string()).collect::<Vec<_>>(),
        to = ?dst.iter().map(|e| board.at_mm(e.point()).to_string()).collect::<Vec<_>>(),
        expanded,
        found = done.is_some(),
        "search"
    );
    let (_, last, tail) = done?;
    let path = build(env, net, last, &parent, tail);
    (!path.hole_clash(board)).then_some(path)
}

/// The path ending in `last` and then along `tail`.
fn build(
    env: &Env<'_>,
    net: NetId,
    last: State,
    parent: &FxMap<State, (Option<State>, Step)>,
    tail: Vec<Point>,
) -> Path {
    let mut states = vec![last];
    while let Some(p) = parent[states.last().expect("state")].0 {
        states.push(p);
    }
    states.reverse();
    let mut vias = Vec::new();
    let mut runs: Vec<(usize, Vec<Point>)> = Vec::new();
    for st in &states {
        let p = env.grid.pt(st.0, st.1);
        match &parent[st].1 {
            Step::Start(poly) => runs.push((st.2, poly.clone())),
            Step::Move => runs.last_mut().expect("run").1.push(p),
            Step::Via(ps) => {
                vias.push(ViaAt { at: p, padstack: *ps });
                runs.push((st.2, vec![p]));
            }
        }
    }
    runs.last_mut().expect("run").1.extend(tail.into_iter().skip(1));
    let mut segs = Vec::new();
    for (li, pts) in runs {
        let layer = env.layers[li];
        for w in pts.windows(2).filter(|w| w[0] != w[1]) {
            segs.push(Seg { layer, a: w[0], b: w[1], width: env.width(net, layer, w[0], w[1]) });
        }
    }
    Path { segs: merge(env, net, segs), vias }
}

/// Track ends (and, for a pad, vias) of `net` on the anchor over `p`, as `StrictTee`
/// counts them.
fn ends_at(board: &Board, net: NetId, p: Point) -> usize {
    let ends = |l: LayerId, sh: &Shape| -> usize {
        board
            .tracks()
            .filter(|(_, t)| t.net == net && t.layer == l && t.seg.a != t.seg.b)
            .map(|(_, t)| usize::from(sh.contains_point(t.seg.a)) + usize::from(sh.contains_point(t.seg.b)))
            .sum()
    };
    let mut most = 0;
    for &pd in &board.net(net).pads {
        let shapes: Vec<_> = board.pad(pd).shapes.iter().filter(|(_, s)| s.contains_point(p)).collect();
        if !shapes.is_empty() {
            let vias = board
                .vias()
                .filter(|(_, v)| v.net == net && shapes.iter().any(|(_, s)| s.contains_point(v.position)))
                .count();
            most = most.max(vias + shapes.iter().map(|(l, s)| ends(*l, s)).sum::<usize>());
        }
    }
    for (_, v) in board.vias().filter(|(_, v)| v.net == net && v.position == p) {
        most = most.max(v.shapes.iter().map(|(l, s)| ends(*l, s)).sum());
    }
    most
}

/// What the searches share.
struct Ctx {
    grid: Grid,
    /// No tentative copper.
    empty: SoftIndex,
    opts: RouteOptions,
}

/// Copper of `net` a link between `src` and `dst` keeps clear of (`Env::avoid`): all but
/// round the ends.
fn own_copper(board: &Board, net: NetId, ends: &[Point], anchors: &Anchors) -> (Vec<Avoid>, Vec<(LayerId, Coord)>) {
    let class = board.rules.class(board.net(net).class);
    let layers: Vec<LayerId> = board.stackup().routable().iter().collect();
    let gaps: Vec<(LayerId, Coord)> = layers.iter().map(|&l| (l, class.rule(l).clearance)).collect();
    let mut avoid: Vec<Avoid> = Vec::new();
    for &(l, gap) in &gaps {
        let width = class.rule(l).trace_width.max(board.rules.limits.min_trace_width);
        let discs: Vec<(Point, f64)> =
            ends.iter().map(|&p| (p, (anchors.reach(p) + gap + width + 10_000) as f64)).collect();
        for (_, t) in board.tracks().filter(|(_, t)| t.net == net && t.layer == l) {
            for (a, b) in clip_outside(t.seg.a, t.seg.b, &discs) {
                avoid.push((l, Shape::track(a, b, t.width), None));
            }
        }
        for (_, v) in board.vias().filter(|(_, v)| v.net == net) {
            if ends.contains(&v.position) {
                continue;
            }
            if let Some(sh) = v.shape_on(l) {
                avoid.push((l, sh.clone(), v.drill));
            }
        }
        for &pd in &board.net(net).pads {
            if let Some(sh) = board.pad(pd).shape_on(l)
                && !ends.iter().any(|&p| sh.contains_point(p))
            {
                avoid.push((l, sh.clone(), None));
            }
        }
    }
    (avoid, gaps)
}

/// Joins `src` to `dst` on `board` by a clean search and commits it. `None` if there is no way.
fn connect(board: &mut Board, net: NetId, (src, dst): (&[End], &[End]), price: Price, ctx: &Ctx) -> Option<()> {
    let zones: Vec<Vec<&Zone>> = board
        .stackup()
        .routable()
        .iter()
        .map(|l| board.zones().map(|(_, z)| z).filter(|z| z.net != net && z.layer == l).collect())
        .collect();
    let points: Vec<Point> = src.iter().chain(dst).map(End::point).collect();
    let access = |e: &[End]| -> Vec<Access> {
        e.iter().filter_map(|e| if let End::Anchor(a, _) = e { Some(a.clone()) } else { None }).collect()
    };
    let (from, to) = (access(src), access(dst));
    let anchors = Anchors::of(board, net);
    let (avoid, gaps) = own_copper(board, net, &points, &anchors);
    let necks = pin_necks(board, net, &from.iter().chain(&to).collect::<Vec<_>>());
    let job = Job::Single(Conn { net, src: from, dst: to, est: 0.0 });
    let class = board.rules.class(board.net(net).class);
    let lim = board.rules.limits;
    let narrowable = board
        .stackup()
        .routable()
        .iter()
        .any(|l| class.narrow_width(board.stackup(), l, &lim) < class.rule(l).trace_width.max(lim.min_trace_width));
    let mut tn = tune(&ctx.opts);
    tn.via_cost = price.via_mm * MM as f64;
    tn.weight = 1.5;
    tn.budget = tn.budget.saturating_mul(2);
    let cong = Congestion { history: Default::default(), pf: 1.0 };
    let path = [false, true].into_iter().filter(|&n| !n || narrowable).find_map(|narrow| {
        let mut env = Env::new(board, &ctx.grid, &ctx.empty, &cong, tn);
        env.bias = vec![crate::astar::Bias::None; env.layers.len()];
        env.avoid = avoid.clone();
        env.avoid_gaps = gaps.clone();
        env.pin_necks = necks.clone();
        env.narrow = narrow;
        env.prefs.for_job(board, &job);
        env.prefs.budget_pours = Some((zones.clone(), price.pours));
        search(&env, net, src, dst)
    })?;
    if class.max_vias.is_some_and(|m| path.vias.len() > m as usize) {
        return None;
    }
    if supply(board, net) {
        // As searched: the commit's tidy would split a supply's wide tracks where they meet.
        for s in &path.segs {
            board.add_track(net, s.layer, s.a, s.b, s.width, FixedState::Unfixed).ok()?;
        }
        for v in &path.vias {
            board.add_via(net, v.at, v.padstack, None, FixedState::Unfixed).ok()?;
        }
    } else {
        commit(board, [&JobRoute::Single(net, path)]);
    }
    Some(())
}

/// Joins `islands` of `net` on `board` as an open chain in `order` by clean searches.
fn chain(
    board: &mut Board,
    net: NetId,
    islands: &[Vec<ItemRef>],
    order: &[usize],
    price: Price,
    ctx: &Ctx,
) -> Option<()> {
    for w in order.windows(2) {
        // Each anchor is entered and left once: ends already taken are not offered.
        let open = |k: usize| -> Vec<End> {
            let all = island_access(board, &islands[k]);
            let free: Vec<Access> = all.iter().filter(|a| ends_at(board, net, a.point) < 2).cloned().collect();
            (if free.is_empty() { all } else { free }).into_iter().map(|a| End::Anchor(a, 0.0)).collect()
        };
        let (src, dst) = (open(w[0]), open(w[1]));
        connect(board, net, (&src, &dst), price, ctx)?;
    }
    Some(())
}

/// A piece of a net's router copper between two of its anchors, as one run of tracks.
struct Link {
    /// (track, from, to), in order.
    path: Vec<(TrackId, Point, Point)>,
}

impl Link {
    /// Length before each track, and the whole.
    fn offsets(&self) -> Vec<f64> {
        let mut out = vec![0.0];
        for (_, a, b) in &self.path {
            out.push(out[out.len() - 1] + a.dist(*b));
        }
        out
    }
    fn reversed(&self) -> Link {
        Link { path: self.path.iter().rev().map(|&(t, a, b)| (t, b, a)).collect() }
    }
}

/// The groups of `net`'s router tracks that join without passing through a pad or a fork:
/// each a run between two of its anchors (pads, forks, held copper, free ends).
fn link_groups(board: &Board, net: NetId) -> Vec<Vec<TrackId>> {
    let mut left: Vec<TrackId> =
        board.tracks().filter(|(_, t)| t.net == net && t.fixed == FixedState::Unfixed).map(|(id, _)| id).collect();
    let mut out = Vec::new();
    while let Some(t) = left.pop() {
        let mut group = vec![t];
        let mut k = 0;
        while k < group.len() {
            let s = board.track(group[k]).seg;
            for p in [s.a, s.b] {
                if let Some(n) = goes_on(board, net, group[k], p)
                    && let Some(i) = left.iter().position(|&o| o == n)
                {
                    group.push(left.swap_remove(i));
                }
            }
            k += 1;
        }
        group.sort();
        out.push(group);
    }
    out.sort();
    out
}

/// The one router track `from` goes on in at its end `p`: nothing else of the net ends there.
fn goes_on(board: &Board, net: NetId, from: TrackId, p: Point) -> Option<TrackId> {
    let l = board.track(from).layer;
    let mut others = board.tracks().filter(|(id, t)| {
        *id != from && t.net == net && (t.seg.a == p || t.seg.b == p) && meets(board, net, l, t.layer, p)
    });
    match (others.next(), others.next()) {
        (Some((id, t)), None) if t.fixed == FixedState::Unfixed => Some(id),
        _ => None,
    }
}

/// Whether tracks of `net` on `l` and `m` ending at `p` join there as one link: on one
/// layer off the pads, or through a router via.
fn meets(board: &Board, net: NetId, l: LayerId, m: LayerId, p: Point) -> bool {
    let pad = board.net(net).pads.iter().any(|&pd| board.pad(pd).shape_on(l).is_some_and(|s| s.contains_point(p)));
    let via = || {
        board.vias().any(|(_, v)| {
            v.net == net
                && v.position == p
                && v.fixed == FixedState::Unfixed
                && v.layers.contains(l)
                && v.layers.contains(m)
        })
    };
    l == m && !pad || via()
}

/// `group` as one run of tracks, if it is one (no fork, no loop).
fn link_of(board: &Board, net: NetId, group: &[TrackId]) -> Option<Link> {
    let next = |from: TrackId, p: Point| goes_on(board, net, from, p).filter(|t| group.contains(t));
    let (first, start) = group.iter().find_map(|&t| {
        let s = board.track(t).seg;
        [s.a, s.b].into_iter().find(|&p| next(t, p).is_none()).map(|p| (t, p))
    })?;
    let mut path = Vec::new();
    let (mut t, mut p) = (first, start);
    loop {
        let s = board.track(t).seg;
        let q = if s.a == p { s.b } else { s.a };
        path.push((t, p, q));
        match next(t, q) {
            None => break,
            Some(n) if path.len() < group.len() => (t, p) = (n, q),
            Some(_) => return None,
        }
    }
    (path.len() == group.len()).then_some(Link { path })
}

/// A piece of a net's copper taken off a board, and the ends to join again.
struct Window {
    remove: Vec<TrackId>,
    vias: Vec<ViaId>,
    keep: Vec<(TrackId, Point, Point)>,
    src: Vec<End>,
    dst: Vec<End>,
    /// Where the piece ran to an end of its link (not a cut): the point, at either side.
    tips: [Option<Point>; 2],
    /// Length of the piece.
    len: f64,
}

impl Window {
    /// The part of `link` within `reach` of offset `s`, cut where
    /// a track runs on for long enough past a lattice node, else at the link's end.
    fn of(board: &Board, net: NetId, link: &Link, s: f64, reach: Coord, grid: &Grid) -> Option<Self> {
        let off = link.offsets();
        let total = off[off.len() - 1];
        let back = link.reversed();
        let (e1, s1, k1) = Self::end(board, net, link, s + reach as f64, grid)?;
        let (e0, s0, k0) = Self::end(board, net, &back, total - s + reach as f64, grid)?;
        let from = total - s0;
        if s1 <= from {
            return None;
        }
        let e0 = e0
            .into_iter()
            .map(|e| match e {
                End::Cut { at, layer, dir } => End::Cut { at, layer, dir: (dir + 4) % 8 },
                e => e,
            })
            .collect();
        let mut keep = Vec::new();
        if let Some((t, at, far)) = k0 {
            keep.push((t, far, at));
        }
        if let Some((t, at, far)) = k1 {
            // Its first step is the search's to lay (the goal's heading).
            let d = dir_of(far - at)?;
            keep.push((t, at + step_of(d, grid.pitch), far));
        }
        let remove = link
            .path
            .iter()
            .enumerate()
            .filter(|(k, _)| off[*k] < s1 && off[*k + 1] > from)
            .map(|(_, x)| x.0)
            .collect::<Vec<_>>();
        // Tracks widened for their current keep their width: the search lays the class's.
        let class = board.rules.class(board.net(net).class);
        if remove.iter().any(|&t| board.track(t).width > class.rule(board.track(t).layer).trace_width) {
            return None;
        }
        let inner: Vec<Point> = (1..link.path.len())
            .filter(|&k| off[k] > from && off[k] < s1)
            .map(|k| link.path[k].1)
            .chain((from == 0.0).then_some(link.path[0].1))
            .chain((s1 == total).then_some(link.path[link.path.len() - 1].2))
            .collect();
        let vias = board
            .vias()
            .filter(|(_, v)| {
                v.net == net
                    && v.fixed == FixedState::Unfixed
                    && inner.contains(&v.position)
                    && !shared_via(board, net, v.position, |t| link.path.iter().any(|x| x.0 == t))
            })
            .map(|(id, _)| id)
            .collect();
        let tips = [k0.is_none().then_some(link.path[0].1), k1.is_none().then_some(link.path[link.path.len() - 1].2)];
        Some(Window { remove, vias, keep, src: e0, dst: e1, tips, len: s1 - from })
    }

    /// The end at or after offset `s`: its ways in, its offset and the kept part of a cut
    /// track (track, cut, far end).
    #[allow(clippy::type_complexity)]
    fn end(
        board: &Board,
        net: NetId,
        link: &Link,
        s: f64,
        grid: &Grid,
    ) -> Option<(Vec<End>, f64, Option<(TrackId, Point, Point)>)> {
        let off = link.offsets();
        let keep = (layout::JOG_SHORT + 2 * grid.pitch) as f64;
        for (k, &(t, a, b)) in link.path.iter().enumerate() {
            if off[k + 1] < s + keep {
                continue;
            }
            let tr = board.track(t);
            let Some(d) = dir_of(b - a) else { continue };
            // The first lattice node on the track, then every one after it.
            let Some((i, j)) = grid.near(a, 1).into_iter().find(|&(i, j)| {
                let p = grid.pt(i, j);
                p == a || (dir_of(p - a) == Some(d) && link_contains(a, b, p))
            }) else {
                continue;
            };
            let mut p = grid.pt(i, j);
            while link_contains(a, b, p) && p.dist(b) >= keep {
                let at = off[k] + a.dist(p);
                if at >= s && p != a {
                    return Some((vec![End::Cut { at: p, layer: tr.layer, dir: d }], at, Some((t, p, b))));
                }
                p += step_of(d, grid.pitch);
            }
        }
        let &(t, _, p) = link.path.last()?;
        let l = board.track(t).layer;
        let pads = board
            .net(net)
            .pads
            .iter()
            .copied()
            .filter(|&pd| board.pad(pd).shape_on(l).is_some_and(|s| s.contains_point(p)));
        let vias = board
            .vias()
            .filter(|(_, v)| {
                v.net == net
                    && v.position == p
                    && (v.fixed != FixedState::Unfixed
                        || shared_via(board, net, p, |t| link.path.iter().any(|x| x.0 == t)))
            })
            .map(|(id, _)| ItemRef::Via(id));
        // None (a fork, say) leaves the end to [`Window::ends`].
        let item: Vec<ItemRef> = pads.map(ItemRef::Pad).chain(vias).take(1).collect();
        let ends = island_access(board, &item).into_iter().map(|a| End::Anchor(a, 0.0)).collect();
        Some((ends, off[off.len() - 1], None))
    }

    /// Takes the piece off `board`.
    fn open(&self, board: &mut Board) {
        let keep: Vec<_> = self
            .keep
            .iter()
            .filter_map(|&(t, a, b)| board.get_track(t).map(|x| (x.net, x.layer, a, b, x.width)))
            .collect();
        for &t in &self.remove {
            board.remove_track(t);
        }
        for &v in &self.vias {
            board.remove_via(v);
        }
        for (net, l, a, b, w) in keep {
            let _ = board.add_track(net, l, a, b, w, FixedState::Unfixed);
        }
    }
}

/// Whether a track of `net` not `own` ends at `p` (a via there is not the link's alone).
fn shared_via(board: &Board, net: NetId, p: Point, own: impl Fn(TrackId) -> bool) -> bool {
    board.tracks().any(|(id, t)| t.net == net && (t.seg.a == p || t.seg.b == p) && !own(id))
}

fn link_contains(a: Point, b: Point, p: Point) -> bool {
    router_core::Segment::new(a, b).contains_point(p)
}

/// Ways into the piece of `net`'s copper on `board` at `tip`, where a removed run ended:
/// its anchors within [`ENDS_REACH`], nearest first, and in its pads the lattice nodes off
/// their centres. On a signal net only anchors with a track end to spare.
fn ends_near(board: &Board, net: NetId, tip: Point, grid: &Grid) -> Vec<End> {
    let covers = |it: &ItemRef| match *it {
        ItemRef::Pad(p) => board.pad(p).shapes.iter().any(|(_, s)| s.contains_point(tip)),
        ItemRef::Via(v) => board.via(v).shapes.iter().any(|(_, s)| s.contains_point(tip)),
        ItemRef::Track(t) => [board.track(t).seg.a, board.track(t).seg.b].contains(&tip),
        _ => false,
    };
    let Some(piece) = pieces(board, net).into_iter().find(|p| p.iter().any(covers)) else { return Vec::new() };
    let star = layout::strict_power(board, net);
    let mut ways: Vec<Access> = island_access(board, &piece);
    ways.retain(|a| a.point.dist(tip) <= ENDS_REACH as f64 && (star || ends_at(board, net, a.point) < 2));
    ways.sort_by_key(|a| (a.point.dist(tip) as Coord, a.point.x, a.point.y));
    ways.truncate(MAX_ENDS);
    let mut out = Vec::new();
    for a in ways {
        for &pd in board.net(net).pads.iter().filter(|&&pd| board.pad(pd).position == a.point) {
            for (l, s) in &board.pad(pd).shapes {
                let bb = s.bbox();
                let half =
                    board.rules.class(board.net(net).class).rule(*l).trace_width.min(bb.width()).min(bb.height()) / 4;
                let r = bb.width().max(bb.height()) / 2 / grid.pitch + 1;
                for (i, j) in grid.near(a.point, r) {
                    let p = grid.pt(i, j);
                    let inside = [(-1, 0), (1, 0), (0, -1), (0, 1)]
                        .iter()
                        .all(|&(x, y)| s.contains_point(Point::new(p.x + x * half, p.y + y * half)));
                    if p != a.point && inside && a.layers.contains(*l) {
                        out.push(End::Anchor(Access::at(p, LayerSet::single(*l), false), OFF_CENTRE));
                    }
                }
            }
        }
        out.push(End::Anchor(a, 0.0));
    }
    out
}

/// `net`'s pads and copper on `board`, in pieces.
fn pieces(board: &Board, net: NetId) -> Vec<Vec<ItemRef>> {
    let items: Vec<ItemRef> = board
        .net(net)
        .pads
        .iter()
        .map(|&pd| ItemRef::Pad(pd))
        .chain(board.tracks().filter(|(_, t)| t.net == net).map(|(id, _)| ItemRef::Track(id)))
        .chain(board.vias().filter(|(_, v)| v.net == net).map(|(id, _)| ItemRef::Via(id)))
        .collect();
    copper_islands(board, &items)
}

/// Orders to chain `islands` in: the shortest, then the ones a swap of two or a move of
/// one island makes of it, shortest first.
fn orders(board: &Board, islands: &[Vec<ItemRef>]) -> Vec<Vec<usize>> {
    let pts: Vec<Vec<Point>> =
        islands.iter().map(|i| island_access(board, i).into_iter().map(|a| a.point).collect()).collect();
    let d: Vec<Vec<f64>> = pts
        .iter()
        .map(|a| {
            pts.iter()
                .map(|b| a.iter().flat_map(|&p| b.iter().map(move |&q| octile(p, q))).fold(f64::INFINITY, f64::min))
                .collect()
        })
        .collect();
    let best = chain_order(&d);
    let len = |o: &[usize]| o.windows(2).map(|w| d[w[0]][w[1]]).sum::<f64>();
    let mut all: Vec<Vec<usize>> = Vec::new();
    for i in 0..best.len() {
        for j in 0..best.len() {
            let mut swap = best.clone();
            swap.swap(i, j);
            let mut moved = best.clone();
            let x = moved.remove(i);
            moved.insert(j, x);
            all.extend([swap, moved]);
        }
    }
    // An order and its reverse are one chain.
    for o in &mut all {
        if o.first() > o.last() {
            o.reverse();
        }
    }
    all.sort_by(|a, b| len(a).total_cmp(&len(b)).then_with(|| a.cmp(b)));
    all.dedup();
    all.truncate(ORDERS);
    all
}

/// `StrictTee` weight (track ends past two per anchor, ten per free tee) and jogs of
/// `net`, and whether it is flagged for either.
fn faults(board: &Board, net: NetId) -> (usize, usize) {
    let tees = layout::net_strict_tees(board, net)
        .iter()
        .map(|v| if v.message.contains("anchor:") { (v.actual as usize).saturating_sub(2) } else { 10 })
        .sum();
    let jogs = layout::net_jogs(board, net).iter().map(|v| (v.actual as usize).saturating_sub(layout::MAX_JOGS)).sum();
    (tees, jogs)
}

/// Whole-board DRC, by kind (errors apart).
fn kinds(b: &Board) -> BTreeMap<(bool, K), usize> {
    let r = router_core::drc::check(b);
    let mut out = BTreeMap::new();
    for (e, v) in r.violations.iter().map(|v| (true, v)).chain(r.warnings.iter().map(|v| (false, v))) {
        *out.entry((e, v.kind)).or_insert(0) += 1;
    }
    out
}

fn copper_len(b: &Board, net: NetId) -> f64 {
    b.tracks().filter(|(_, t)| t.net == net && t.fixed == FixedState::Unfixed).map(|(_, t)| t.seg.length()).sum()
}

/// Mean width (nm) `net`'s tracks are short of their class width by, over their length:
/// up where a net narrowed at one tight place is laid narrow for more of its way.
fn width_short(b: &Board, net: NetId) -> f64 {
    let class = b.rules.class(b.net(net).class);
    let (mut short, mut len) = (0.0, 0.0);
    for (_, t) in b.tracks().filter(|(_, t)| t.net == net) {
        let l = t.seg.length();
        short += l * (class.rule(t.layer).trace_width - t.width).max(0) as f64;
        len += l;
    }
    if len > 0.0 { short / len } else { 0.0 }
}

/// A net this pass may route again: a plain daisy-chainable signal, no delay or return
/// path to keep, with router copper. (Supply nets were tried: their jogs left on a real
/// board sit where pours, thermals and shared drops allow no other way.)
fn movable(board: &Board, net: NetId) -> bool {
    !layout::high_speed(board, net)
        && !layout::tuned(board, net)
        && daisy_chainable(board, net)
        && board.tracks().any(|(_, t)| t.net == net && t.fixed == FixedState::Unfixed)
}

/// A supply net whose tees off its pads and vias this pass may move onto one.
fn supply(board: &Board, net: NetId) -> bool {
    layout::strict_power(board, net)
        && !layout::high_speed(board, net)
        && !layout::tuned(board, net)
        && board.tracks().any(|(_, t)| t.net == net && t.fixed == FixedState::Unfixed)
}

/// `true` if `name` names a converter's switch node: a word of its last path element is
/// `SW`, `SWN` or `LX`, numbered or not. (A push button's `SW1` too, which costs little.)
fn switch_node(name: &str) -> bool {
    let name = name.to_ascii_uppercase();
    let base = name.rsplit('/').next().unwrap_or(&name);
    base.split(|c: char| !c.is_ascii_alphanumeric())
        .any(|w| matches!(w.trim_end_matches(|c: char| c.is_ascii_digit()), "SW" | "SWN" | "LX"))
}

/// The most copper (nm) a clean route of `net` may have in place of `was`. A switch node
/// radiates with its size, which no DRC kind measures, so it never grows (1 µm for the
/// lengths of snapped diagonals).
fn longest(board: &Board, net: NetId, was: f64) -> f64 {
    if switch_node(&board.net(net).name) { was + 1_000.0 } else { (1.0 + EXTRA_FRAC) * was + EXTRA_NM }
}

/// Offsets along `link` of `net`'s faults: `StrictTee` anchors and free tees, and jogs.
fn fault_offsets(board: &Board, net: NetId, link: &Link, phase: Phase, rail: bool) -> Vec<f64> {
    // On a supply, a piece keeps its ends for a jog and gets another for a tee.
    let (for_tees, for_jogs) = (!rail || phase == Phase::Ends, !rail || phase == Phase::Windows);
    let tees: Vec<Point> =
        layout::net_strict_tees(board, net).iter().filter(|_| for_tees).map(|v| v.location).collect();
    let off = link.offsets();
    let mut out = Vec::new();
    let ends = link.path.iter().enumerate().flat_map(|(k, &(t, a, b))| [(off[k], t, a), (off[k + 1], t, b)]);
    for (s, t, p) in ends {
        let l = board.track(t).layer;
        let pad = |q: Point| {
            board.net(net).pads.iter().any(|&pd| {
                board.pad(pd).position == q && board.pad(pd).shape_on(l).is_some_and(|s| s.contains_point(p))
            })
        };
        if tees.iter().any(|&q| q == p || pad(q)) {
            out.push(s);
        }
    }
    // Jogs, layer by layer (a via ends a chain).
    let mut k = 0;
    while for_jogs && k < link.path.len() {
        let l = board.track(link.path[k].0).layer;
        let mut pts = vec![link.path[k].1];
        let first = k;
        while k < link.path.len() && board.track(link.path[k].0).layer == l {
            pts.push(link.path[k].2);
            k += 1;
        }
        let merged = layout::merged_polyline(&pts, &|_| false);
        for (i, len) in layout::jogs_of(&merged) {
            if let Some(v) = pts.iter().position(|&p| p == merged[i]) {
                out.push(off[first + v] + len / 2.0);
            }
        }
    }
    out.sort_by(f64::total_cmp);
    out.dedup_by(|a, b| *a - *b < 1_000.0);
    out
}

/// Routes the faulty pieces of each movable net of `nets` still flagged `StrictTee` or
/// `Jogs` again, clean (see the module docs), on the lattice (`pitch`, `origin`). Returns
/// the changes kept.
pub fn clean_reroute(board: &mut Board, nets: &[NetId], snap: Coord, pitch: Coord, origin: Point) -> usize {
    // Its judges check many copies of the board; no pad, zone or rule moves.
    router_core::memo::with_memo(|| reroute(board, nets, snap, pitch, origin))
}

fn reroute(board: &mut Board, nets: &[NetId], snap: Coord, pitch: Coord, origin: Point) -> usize {
    if !board.partitions.is_empty() {
        return 0;
    }
    let mut flagged: Vec<(NetId, (usize, usize))> = nets
        .iter()
        .copied()
        .filter(|&n| movable(board, n) || supply(board, n))
        .map(|n| (n, faults(board, n)))
        .filter(|(_, f)| *f != (0, 0))
        .collect();
    if flagged.is_empty() {
        return 0;
    }
    flagged.sort_by_key(|&(n, f)| (f, board.net(n).name.clone()));
    let reach = board.rules.max_clearance().max(board.rules.limits.min_hole_clearance);
    let ctx = Ctx {
        grid: Grid::aligned(board.outline().bbox(), pitch, origin),
        empty: SoftIndex::new(board.stackup().len(), reach),
        opts: RouteOptions { pitch, grid_origin: origin, snap, ..RouteOptions::default() },
    };
    let mut judge =
        Judge { refused: Default::default(), cur: kinds(board), judged: 0, snap: snap.max(1), in_series: false };
    let mut done = 0;
    // Supplies last: a signal has fewer ways out of its fault.
    let (rails, signals): (Vec<NetId>, Vec<NetId>) = flagged.iter().map(|f| f.0).partition(|&n| supply(board, n));
    let phases = [Phase::Windows, Phase::Short, Phase::Ends, Phase::Links];
    let turns = phases.map(|p| (p, &signals)).into_iter().chain([(phases[0], &rails), (phases[2], &rails)]);
    for (phase, nets) in turns {
        for &net in nets {
            let was = faults(board, net);
            if was == (0, 0) {
                continue;
            }
            let t0 = std::time::Instant::now();
            let mut kept = 0;
            if phase == Phase::Windows && supply(board, net) {
                kept += stars::star(board, net, &mut judge);
            }
            // One change at a time: each leaves the net's links anew.
            while faults(board, net) != (0, 0) && attempt(board, net, phase, &ctx, &mut judge) {
                kept += 1;
            }
            done += kept;
            tracing::debug!(
                target: "clean_reroute",
                net = %board.net(net).name,
                ?phase,
                was = ?was,
                now = ?faults(board, net),
                kept,
                judged = judge.judged,
                ms = t0.elapsed().as_secs_f64() * 1e3,
                "clean reroute"
            );
        }
    }
    done
}

/// What [`clean_reroute`] tries, over every flagged net in turn, smallest change first.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Phase {
    /// The piece of a link round a fault, the rest of the board as it stands.
    Windows,
    /// The same pieces, ended at another anchor of the net near where they ended.
    Ends,
    /// Whole links, then the whole net as one open chain.
    Links,
    /// The same, where they add [`PIECE_NM`] at most: before [`Phase::Ends`], since a run
    /// laid again whole also loses the vias and detours it does not need.
    Short,
}

/// Tries to rid `net` of a fault, from the smallest change to the whole net; `true` if
/// one was kept.
fn attempt(board: &mut Board, net: NetId, phase: Phase, ctx: &Ctx, judge: &mut Judge) -> bool {
    let groups = link_groups(board, net);
    let rail = supply(board, net);
    let links: Vec<Link> = groups.iter().filter_map(|g| link_of(board, net, g)).collect();
    let spots: Vec<(usize, f64)> = links
        .iter()
        .enumerate()
        .flat_map(|(k, l)| fault_offsets(board, net, l, phase, rail).into_iter().map(move |s| (k, s)))
        .collect();
    // Neighbouring faults and reaches past the link's ends give the same piece again.
    let mut tried: HashSet<(Vec<TrackId>, Vec<Point>)> = HashSet::new();
    let mut found: Vec<(f64, Board)> = Vec::new();
    for reach in REACHES.into_iter().filter(|_| !matches!(phase, Phase::Short | Phase::Links)) {
        for &(k, s) in &spots {
            let Some(w) = Window::of(board, net, &links[k], s, reach, &ctx.grid) else { continue };
            let cuts = w.keep.iter().flat_map(|k| [k.1, k.2]).collect();
            if !tried.insert((w.remove.clone(), cuts)) {
                continue;
            }
            let mut bare = board.clone();
            w.open(&mut bare);
            if phase == Phase::Windows {
                if w.src.is_empty() || w.dst.is_empty() {
                    continue;
                }
                for price in PRICES {
                    let mut b = bare.clone();
                    if connect(&mut b, net, (&w.src, &w.dst), price, ctx).is_some()
                        && affordable(board, &b, net, w.len)
                        && judge.keeps(board, b, net)
                    {
                        return true;
                    }
                }
                continue;
            }
            if w.tips == [None, None] {
                continue;
            }
            let side =
                |tip: Option<Point>, cut: &Vec<End>| tip.map_or(cut.clone(), |t| ends_near(&bare, net, t, &ctx.grid));
            let (src, dst) = (side(w.tips[0], &w.src), side(w.tips[1], &w.dst));
            if src.is_empty() || dst.is_empty() {
                continue;
            }
            for price in END_PRICES {
                let mut b = bare.clone();
                if connect(&mut b, net, (&src, &dst), price, ctx).is_none() {
                    break;
                }
                if affordable(board, &b, net, w.len) {
                    found.push((cost(board, &b, net), b));
                }
            }
        }
    }
    if matches!(phase, Phase::Short | Phase::Links) {
        // Whole links, one at a time, then the whole net.
        for bare in bare_boards(board, net, &groups) {
            let islands = pieces(&bare, net);
            if islands.len() < 2 || islands.len() > MAX_ISLANDS {
                continue;
            }
            let len = if phase == Phase::Links { copper_len(board, net) - copper_len(&bare, net) } else { 0.0 };
            for o in orders(&bare, &islands) {
                for price in PRICES {
                    let mut b = bare.clone();
                    if chain(&mut b, net, &islands, &o, price, ctx).is_none() {
                        break;
                    }
                    if affordable(board, &b, net, len) {
                        found.push((cost(board, &b, net), b));
                    }
                }
            }
        }
    }
    // The least copper and vias first.
    found.sort_by(|a, b| a.0.total_cmp(&b.0));
    found.into_iter().any(|(_, b)| judge.keeps(board, b, net))
}

/// Copper (nm) `trial` adds to `net`, a via counted as [`VIA_NM`].
fn cost(board: &Board, trial: &Board, net: NetId) -> f64 {
    let vias = |b: &Board| b.vias().filter(|(_, v)| v.net == net).count() as f64;
    copper_len(trial, net) - copper_len(board, net) + VIA_NM * (vias(trial) - vias(board))
}

/// Whether `trial` adds no more copper to `net` than a shape fault is worth, given the
/// length (nm) of the piece routed again.
fn affordable(board: &Board, trial: &Board, net: NetId, piece: f64) -> bool {
    let added = copper_len(trial, net) - copper_len(board, net);
    let vias = |b: &Board| b.vias().filter(|(_, v)| v.net == net).count();
    // Nor does a via budget bound a supply, nor its class width what its copper must carry.
    let rail = supply(board, net);
    let ok = (!rail || (vias(trial) <= vias(board) + 1 && stars::carries(board, trial, net)))
        && added <= PIECE_FRAC * piece + PIECE_NM;
    if !ok {
        tracing::trace!(target: "clean_reroute", net = %board.net(net).name, added, piece, "too long");
    }
    ok
}

/// Copies of `board` without one of `net`'s links that holds a fault each, fewest faults
/// left first, then without all its router copper.
fn bare_boards(board: &Board, net: NetId, groups: &[Vec<TrackId>]) -> Vec<Board> {
    let was = faults(board, net);
    let mut out: Vec<((usize, usize), Board)> = Vec::new();
    for group in groups.iter().filter(|_| groups.len() > 1) {
        let ends: Vec<Point> = group.iter().flat_map(|&t| [board.track(t).seg.a, board.track(t).seg.b]).collect();
        let mut b = board.clone();
        for &t in group {
            b.remove_track(t);
        }
        for (v, _) in board
            .vias()
            .filter(|(_, v)| v.net == net && v.fixed == FixedState::Unfixed && ends.contains(&v.position))
            .filter(|(_, v)| !shared_via(board, net, v.position, |t| group.contains(&t)))
        {
            b.remove_via(v);
        }
        let left = faults(&b, net);
        if left < was {
            out.push((left, b));
        }
    }
    out.sort_by_key(|x| x.0);
    let mut all = board.clone();
    strip_unfixed(&mut all, &BTreeSet::from([net]));
    out.into_iter().map(|x| x.1).chain([all]).collect()
}

/// `net` and the movable nets beside the copper `trial` took off it, which may run
/// straighter now.
fn beside(board: &Board, trial: &Board, net: NetId) -> Vec<NetId> {
    let mut out = vec![net];
    for (_, t) in board.tracks().filter(|(id, t)| t.net == net && trial.get_track(*id).is_none()) {
        let near = router_core::Rect::new(t.seg.a, t.seg.b).inflate(MM);
        for it in board.query_rect(t.layer, near) {
            if let ItemRef::Track(o) = it
                && board.track(o).fixed == FixedState::Unfixed
                && !out.contains(&board.track(o).net)
                && movable(board, board.track(o).net)
            {
                out.push(board.track(o).net);
            }
        }
    }
    out.sort();
    out
}

/// A track or via as laid: (first layer, ends, width or last layer).
type Laid = (LayerId, Point, Point, Coord);

/// The router copper of `net`, in order.
fn laid(board: &Board, net: NetId) -> Vec<Laid> {
    let mut out: Vec<Laid> = board
        .tracks()
        .filter(|(_, t)| t.net == net && t.fixed == FixedState::Unfixed)
        .map(|(_, t)| {
            let (a, b) = (t.seg.a, t.seg.b);
            if (a.x, a.y) <= (b.x, b.y) { (t.layer, a, b, t.width) } else { (t.layer, b, a, t.width) }
        })
        .chain(board.vias().filter(|(_, v)| v.net == net && v.fixed == FixedState::Unfixed).map(|(_, v)| {
            let (first, last) = (v.layers.iter().next(), v.layers.iter().last());
            (first.unwrap_or(LayerId(0)), v.position, v.position, last.map_or(0, |l| l.idx() as Coord))
        }))
        .collect();
    out.sort_by_key(|&(l, a, b, w)| (l, a.x, a.y, b.x, b.y, w));
    out
}

/// Judges the changes: the whole board's DRC by kind as it stands, and the runs spent.
struct Judge {
    cur: BTreeMap<(bool, K), usize>,
    judged: usize,
    /// Trials refused already on the board as it stands (two prices often give one route).
    refused: HashSet<(NetId, Vec<Laid>)>,
    snap: Coord,
    /// The trials keep every anchor joined as wide as it was ([`stars::carries`]): the
    /// net's mean width may go down.
    in_series: bool,
}

impl Judge {
    /// Takes `trial` (`net` routed again) for `board` if it is better; bends the search
    /// left are straightened first.
    fn keeps(&mut self, board: &mut Board, mut trial: Board, net: NetId) -> bool {
        // A cut track and the run that goes on from it are one piece again: a joint left
        // on a via's pad would count as an end there.
        merge_straight(&mut trial, net);
        let key = (net, laid(&trial, net));
        if self.refused.contains(&key) {
            return false;
        }
        let mut found = self.check(board, &trial, net);
        if matches!(&found, Err(Refused::Kinds(up)) if up.contains(&K::ExtraBends)) && !supply(board, net) && {
            let nets = beside(board, &trial, net);
            crate::optimize::straighten(&mut trial, &nets, self.snap) > 0
        } {
            found = self.check(board, &trial, net);
        }
        match found {
            Ok(next) => {
                self.cur = next;
                self.refused.clear();
                *board = trial;
                true
            }
            Err(why) => {
                tracing::trace!(target: "clean_reroute", net = %board.net(net).name, ?why, "refused");
                self.refused.insert(key);
                false
            }
        }
    }

    /// The board's DRC kinds with `trial`, if it has fewer of `net`'s faults and nothing is
    /// worse; the cheap checks first.
    fn check(&mut self, board: &Board, trial: &Board, net: NetId) -> Result<BTreeMap<(bool, K), usize>, Refused> {
        let (was, now) = (faults(board, net), faults(trial, net));
        if now.0 > was.0 || now.1 > was.1 || now == was {
            return Err(Refused::Faults(now));
        }
        if copper_len(trial, net) > longest(board, net, copper_len(board, net)) {
            return Err(Refused::Copper);
        }
        let thinnest = |b: &Board| b.tracks().filter(|(_, t)| t.net == net).map(|(_, t)| t.width).min();
        if thinnest(trial) < thinnest(board)
            || (!self.in_series && width_short(trial, net) > width_short(board, net) + 1.0)
        {
            return Err(Refused::Thinner);
        }
        let vias = |b: &Board| b.vias().filter(|(_, v)| v.net == net).count();
        let limit = match board.rules.class(board.net(net).class).max_vias {
            // Counted per connection: a net under such a limit gets none more.
            Some(_) => Some(0),
            None => layout::via_budget(board, net),
        };
        if limit.is_some_and(|k| vias(trial) > k.max(vias(board))) {
            return Err(Refused::Vias);
        }
        let edge = router_core::drc::fab_edge_clearances(trial).len();
        if edge > self.cur.get(&(false, K::FabEdgeClearance)).copied().unwrap_or(0) {
            return Err(Refused::Edge);
        }
        if islands_of(trial, net) > islands_of(board, net)
            || copper_islands_of(trial, net) > copper_islands_of(board, net)
        {
            return Err(Refused::Connection);
        }
        if !pours_whole(board, trial, net) {
            return Err(Refused::Pour);
        }
        if self.judged >= MAX_JUDGED {
            return Err(Refused::Spent);
        }
        self.judged += 1;
        let next = kinds(trial);
        let up: Vec<K> =
            next.iter().filter(|(k, n)| **n > self.cur.get(k).copied().unwrap_or(0)).map(|(k, _)| k.1).collect();
        if up.is_empty() { Ok(next) } else { Err(Refused::Kinds(up)) }
    }
}

/// Why a trial is not taken.
#[derive(Debug)]
enum Refused {
    /// The net's faults (as [`faults`] counts them) are not down, or one kind is up.
    #[allow(dead_code)] // read by the trace log
    Faults((usize, usize)),
    Copper,
    Thinner,
    Vias,
    Edge,
    Connection,
    Pour,
    /// DRC kinds up on the board.
    Kinds(Vec<K>),
    /// [`MAX_JUDGED`] reached.
    Spent,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn switch_nodes_are_told_by_name() {
        for n in ["/power/U2_SW", "SW", "SW1", "BUCK_LX2", "/a/3V3-SWN"] {
            assert!(switch_node(n), "{n}");
        }
        for n in ["/SW/ENABLE", "SWDIO", "SWCLK", "FLEX", "HWSW_EN", "Net-(U1-FB)"] {
            assert!(!switch_node(n), "{n}");
        }
    }

    #[test]
    fn a_switch_node_never_grows() {
        let mut b = router_core::fixtures::bga_ddr_board(&Default::default());
        let (sw, sig) = (b.add_net("U2_SW", None).unwrap(), b.add_net("SIG", None).unwrap());
        assert!(longest(&b, sw, 10e6) < 10.01e6);
        assert_eq!(longest(&b, sig, 10e6), 17e6);
    }

    /// What a fault is worth follows the piece replaced, not the net's length.
    #[test]
    fn a_long_net_buys_no_long_detour() {
        let mut b = router_core::fixtures::bga_ddr_board(&Default::default());
        let sig = b.add_net("SIG", None).unwrap();
        let l = LayerId(0);
        let at = |x: Coord| Point::new(x * MM, 0);
        b.add_track(sig, l, at(-40), at(40), 100_000, FixedState::Unfixed).unwrap();
        let mut trial = b.clone();
        trial.add_track(sig, l, at(0), at(6), 100_000, FixedState::Unfixed).unwrap();
        assert!(!affordable(&b, &trial, sig, 7e6));
        assert!(affordable(&b, &trial, sig, 9e6));
    }
}
