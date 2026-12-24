//! Plain signal nets still over their via budget on the finished board, searched again with
//! the budget as a hard limit ([`keep_via_budgets`]): alone, or on request with the plain nets
//! in their way moved.

use std::cell::Cell;
use std::collections::VecDeque;

use super::pours::{Thin, Whole, hurts_more, off_centre};
use super::*;
use crate::pathfinder::{BUDGET_VIA_LENGTH, register};

/// What a clean search that counts its vias goes by.
pub(super) struct Bounds<'a> {
    /// Vias it may place.
    pub room: u8,
    /// What is left to the end it goes to.
    pub to: Left<'a>,
    /// Pads and vias it starts from.
    pub from: Vec<(LayerId, Shape)>,
    /// Expansions left for the net the search is for.
    pub left: &'a Cell<usize>,
    /// Copper of the net's own laid since the shared [`Ground`] was asked, and the gap to it.
    pub late: Vec<(LayerId, Shape, Coord)>,
    /// The net's surface-mount pads: a hole drilled into one would have to be filled and capped.
    pub pads: Vec<Shape>,
}

impl Bounds<'_> {
    /// Whether a via of `ps` at `p` keeps clear of the net's own copper, and its hole out of
    /// its pads.
    pub(super) fn clear_of(&self, env: &Env<'_>, ps: PadstackId, p: Point) -> bool {
        let ps = env.board.padstack(ps);
        let hole = ps.drill.map(|d| Shape::circle(p, d / 2));
        if hole.is_some_and(|h| self.pads.iter().any(|s| !s.clearance_ok(&h, 0))) {
            return false;
        }
        ps.shapes.iter().all(|(l, s)| {
            let shape = s.translated(p);
            self.late.iter().all(|(m, o, gap)| m != l || shape.clearance_ok(o, *gap))
        })
    }
}

/// What is left from each lattice slot to one end over the moves and via sites that fixed
/// copper leaves: the fewest vias (no path from a slot can have fewer, so a search that counts
/// vias leaves out what cannot end within its bounds).
struct Rest {
    /// Per lattice point and layer index ([`u8::MAX`]: no way within [`MOST_VIAS`]).
    vias: Vec<u8>,
    layers: usize,
    columns: i64,
    origin: (i64, i64),
}

impl Rest {
    /// To the slots `ends` of `net`.
    fn to(env: &Env<'_>, net: NetId, ends: &[(i64, i64, usize)], ground: &Ground) -> Rest {
        let g = env.grid;
        let nl = env.layers.len();
        let (nx, ny) = ((g.i1 - g.i0 + 1).max(0), (g.j1 - g.j0 + 1).max(0));
        let slots = (nx * ny) as usize * nl;
        let mut out = Rest { vias: vec![u8::MAX; slots], layers: nl, columns: nx, origin: (g.i0, g.j0) };
        let legal = Legal::new(env, net, ground);
        let changes: Vec<Vec<usize>> = (0..nl).map(|li| legal.changes(li)).collect();
        let mut level = ends.to_vec();
        for &(i, j, li) in ends {
            let s = out.slot(i, j, li);
            out.vias[s] = 0;
        }
        for vias in 0..=MOST_VIAS {
            let mut k = 0;
            while k < level.len() {
                let (i, j, li) = level[k];
                k += 1;
                for (d, &(di, dj)) in DIRS.iter().enumerate() {
                    if g.contains(i + di, j + dj)
                        && out.vias(i + di, j + dj, li) > vias
                        && let Some(at) = legal.step(i, j, li, d)
                    {
                        let s = out.slot(at.0, at.1, li);
                        out.vias[s] = vias;
                        level.push(at);
                    }
                }
            }
            if vias == MOST_VIAS {
                break;
            }
            let mut next = Vec::new();
            for &(i, j, li) in &level {
                for &lj in &changes[li] {
                    let s = out.slot(i, j, lj);
                    if out.vias[s] > vias + 1 && legal.site(i, j) {
                        out.vias[s] = vias + 1;
                        next.push((i, j, lj));
                    }
                }
            }
            level = next;
        }
        out
    }

    /// The least cost from each slot to the slots `ends` with at most one via more than
    /// `before` was worked out for (`None`: no via), at `env`'s prices and with nothing
    /// tentative in the way.
    fn costs(
        &self,
        env: &Env<'_>,
        net: NetId,
        ends: &[(i64, i64, usize)],
        ground: &Ground,
        before: Option<&[f32]>,
    ) -> Vec<f32> {
        let g = env.grid;
        let nl = env.layers.len();
        let legal = Legal::new(env, net, ground);
        let mut out = before.map_or_else(|| vec![f32::INFINITY; self.vias.len()], <[f32]>::to_vec);
        // What a unit of length into a slot costs (0: not asked yet).
        let mut rate = vec![0f32; self.vias.len()];
        let lens = [0, 1].map(|d| Point::ORIGIN.dist(step_of(d, g.pitch)));
        let mut open: BinaryHeap<Reverse<(u64, i64, i64, usize)>> = BinaryHeap::new();
        match before {
            None => {
                for &(i, j, li) in ends {
                    out[self.slot(i, j, li)] = 0.0;
                    open.push(Reverse((0, i, j, li)));
                }
            }
            Some(before) => {
                let changes: Vec<Vec<usize>> = (0..nl).map(|li| legal.changes(li)).collect();
                for (i, j) in (g.j0..=g.j1).flat_map(|j| (g.i0..=g.i1).map(move |i| (i, j))) {
                    let at = |li: usize| before[self.slot(i, j, li)];
                    if (0..nl).all(|li| at(li).is_infinite()) || !legal.site(i, j) {
                        continue;
                    }
                    for li in 0..nl {
                        let on = changes[li].iter().map(|&lj| at(lj)).fold(f32::INFINITY, f32::min);
                        let c = on + env.tune.via_cost as f32;
                        if c < at(li) {
                            out[self.slot(i, j, li)] = c;
                            open.push(Reverse((c as u64, i, j, li)));
                        }
                    }
                }
            }
        }
        while let Some(Reverse((c, i, j, li))) = open.pop() {
            let from = self.slot(i, j, li);
            if c > out[from] as u64 {
                continue;
            }
            if rate[from] == 0.0 {
                let (a, b) = (g.pt(i - 1, j), g.pt(i, j));
                rate[from] = (env.move_cost(li, a, b, 0, (i, j)) / lens[0]) as f32;
            }
            for d in 0..8 {
                if let Some((ni, nj, _)) = legal.step(i, j, li, d) {
                    let s = self.slot(ni, nj, li);
                    let c = (c as f64 + lens[d % 2] * f64::from(rate[from])) as f32;
                    if c < out[s] {
                        out[s] = c;
                        open.push(Reverse((c as u64, ni, nj, li)));
                    }
                }
            }
        }
        out
    }

    fn slot(&self, i: i64, j: i64, li: usize) -> usize {
        ((j - self.origin.1) * self.columns + (i - self.origin.0)) as usize * self.layers + li
    }

    /// The fewest vias from lattice point `(i, j)` on layer index `li`.
    fn vias(&self, i: i64, j: i64, li: usize) -> u8 {
        self.vias[self.slot(i, j, li)]
    }
}

/// What is left to one end: the least cost by how many vias may still be placed.
pub(super) struct Left<'a> {
    rest: &'a Rest,
    costs: Vec<&'a [f32]>,
}

impl Left<'_> {
    /// The least cost from lattice point `(i, j)` on layer index `li` with no more than
    /// `vias` (infinite: there is no way).
    pub(super) fn cost(&self, i: i64, j: i64, li: usize, vias: usize) -> f64 {
        f64::from(self.costs[vias.min(self.costs.len() - 1)][self.rest.slot(i, j, li)])
    }
}

/// The moves and via sites of `net` that fixed copper leaves, remembered in `ground`.
struct Legal<'a, 'b> {
    env: &'a Env<'b>,
    net: NetId,
    ps: Option<PadstackId>,
    ground: &'a Ground,
}

impl<'a, 'b> Legal<'a, 'b> {
    fn new(env: &'a Env<'b>, net: NetId, ground: &'a Ground) -> Self {
        Legal { env, net, ps: env.via_padstack(net), ground }
    }

    fn cell(&self, i: i64, j: i64) -> usize {
        let g = self.env.grid;
        ((j - g.j0) * (g.i1 - g.i0 + 1) + (i - g.i0)) as usize
    }

    /// The layers a via leads to from layer index `li`.
    fn changes(&self, li: usize) -> Vec<usize> {
        let env = self.env;
        let span = self.ps.map(|ps| env.board.padstack(ps).layers()).filter(|s| s.contains(env.layers[li]));
        let to = |lj: &usize| *lj != li && span.is_some_and(|s| s.contains(env.layers[*lj]));
        (0..env.layers.len()).filter(to).collect()
    }

    /// Where the move `d` from a slot leads, if it is legal there.
    fn step(&self, i: i64, j: i64, li: usize, d: usize) -> Option<(i64, i64, usize)> {
        let (env, nl) = (self.env, self.env.layers.len());
        let (ni, nj) = (i + DIRS[d].0, j + DIRS[d].1);
        if !env.grid.contains(ni, nj) {
            return None;
        }
        // The same copper as the move back, which may have been judged.
        let ok = self.ground.move_ok(self.cell(i, j) * nl + li, d, || {
            self.ground.move_ok(self.cell(ni, nj) * nl + li, (d + 4) % 8, || {
                env.seg_eval(self.net, env.layers[li], env.grid.pt(i, j), env.grid.pt(ni, nj), 0).is_some()
            })
        });
        ok.then_some((ni, nj, li))
    }

    fn site(&self, i: i64, j: i64) -> bool {
        let judge = || self.env.via_eval(self.net, self.ps?, self.env.grid.pt(i, j)).map(|_| 1.0);
        self.ground.via(self.cell(i, j), judge).is_some()
    }
}

/// Where the ways from `ends` come onto the lattice.
fn slots(env: &Env<'_>, net: NetId, ends: &[Access]) -> Vec<(i64, i64, usize)> {
    let anchors = Anchors::of(env.board, net);
    let mut out = Vec::new();
    for a in ends.iter().filter(|a| a.area.is_none()) {
        for li in a.layers.iter().filter_map(|l| env.layer_index(l)) {
            out.extend(landings(env, net, li, a.point, &anchors, Some(&[])).into_iter().map(|((i, j), ..)| (i, j, li)));
        }
    }
    out.sort_unstable();
    out.dedup();
    out
}

/// Soft-index connections per net.
const CONNS: usize = 16;

fn over(board: &Board, net: NetId) -> usize {
    layout::via_budget(board, net).map_or(0, |k| vias_of(board, net).saturating_sub(k))
}

fn vias_of(board: &Board, net: NetId) -> usize {
    board.vias().filter(|(_, v)| v.net == net).count()
}

fn may_move(board: &Board, opts: &RouteOptions, net: NetId) -> bool {
    opts.nets.as_ref().is_none_or(|s| s.contains(&net))
        && layout::via_budget(board, net).is_some()
        && movable(board, net)
        && (over(board, net) > 0 || !switch_node(&board.net(net).name))
}

/// One net's ends and how few vias join them on the fixed copper.
struct Plan {
    islands: Vec<Vec<ItemRef>>,
    /// Where each island is come to on the lattice, and what is left to there.
    slots: Vec<Vec<(i64, i64, usize)>>,
    rest: Vec<Rest>,
    /// Per island, set of prices and number of vias, up to [`MOST_VIAS`] (`Rest::costs`).
    costs: Vec<[[OnceLock<Vec<f32>>; MOST_VIAS as usize + 1]; PRICES_OF_POURS.len()]>,
    /// Vias between each two islands ([`u8::MAX`]: no way).
    least: Vec<Vec<u8>>,
    /// Orders to join the islands in, as one chain: fewest vias first, then shortest.
    orders: Vec<(usize, f64, Vec<usize>)>,
    /// The part of the lattice it is searched on.
    grid: Grid,
    ground: Ground,
}

/// One negotiation of whole nets round a target.
struct Field<'a> {
    /// The board without the movable nets' router copper.
    fixed: &'a Board,
    ctx: &'a Ctx,
    guard: &'a router_core::drc::SpokeGuard,
    plans: &'a Plans,
    soft: SoftIndex,
    index: Vec<NetId>,
}

/// What each movable net's searches share, worked out as a net is first routed. It rests on
/// the copper that does not move, so it holds however the movable nets change.
type Plans = BTreeMap<NetId, OnceLock<Plan>>;

/// How far round its pads a net is searched (nm, and as a fraction of their extent).
const WINDOW: (Coord, f64) = (6_000_000, 0.25);

/// How one negotiation goes about it.
struct Way {
    /// What crossing tentative copper costs at first, how that grows a step, and what each
    /// clash adds where it is.
    pf: f64,
    grow: f64,
    hist: f64,
    /// Nets it may move.
    most: usize,
    /// Which of the orders that fit, by length.
    order: usize,
    /// Which of [`PRICES_OF_POURS`].
    price: usize,
}

/// One go at a net.
struct Try<'a> {
    way: &'a Way,
    /// Where goes before were refused, priced.
    cuts: &'a PourCuts,
    /// Expansions left for the net the go is for.
    left: &'a Cell<usize>,
}

/// With every other net where it is: crossing prices do not matter, the order of the islands
/// does.
const ALONE: [Way; 6] = [alone(0, 0), alone(0, 1), alone(1, 0), alone(0, 2), alone(1, 1), alone(2, 0)];

const fn alone(order: usize, price: usize) -> Way {
    Way { pf: 1.0, grow: 1.0, hist: 0.0, most: 1, order, price }
}

/// With nets in its way moved.
const WAYS: [Way; 3] = [
    Way { pf: 32.0, grow: 1.3, hist: 4.0, most: 4, order: 0, price: 0 },
    Way { pf: 8.0, grow: 1.4, hist: 2.0, most: 6, order: 0, price: 0 },
    Way { pf: 100.0, grow: 1.4, hist: 2.0, most: 4, order: 1, price: 0 },
];
/// What the searches charge for other nets' pours.
const PRICES_OF_POURS: [Price; 3] = [
    Price { via_mm: VIA_MM, pours: 4.0, ground: 1.5 },
    Price { via_mm: VIA_MM, pours: 12.0, ground: 3.0 },
    Price { via_mm: VIA_MM, pours: 1.5, ground: 1.0 },
];
/// How often one way is tried again with what refused it priced.
const AGAIN: usize = 6;
/// Refusals for the same fault in the same place after which a net is left.
const SHOWN: usize = 4;
/// Ways that take too much copper after which a net is left.
const LONGER: usize = 2;

/// How much dearer (nm of track) than it was first come to a node is still gone on from.
pub(super) const DEARER: f64 = MM as f64;
/// The price of a via, in mm of track.
const VIA_MM: f64 = 2.0;
const STEPS: usize = 25;
const MOST_VIAS: u8 = 4;
/// Expansions of one search, in times the router's.
const EFFORT: usize = 8;

/// Every order of `n` things, each once with its reverse.
fn orders_of(n: usize) -> Vec<Vec<usize>> {
    let mut out = vec![vec![]];
    for _ in 0..n {
        out = out
            .into_iter()
            .flat_map(|o| (0..n).filter(|k| !o.contains(k)).map(|k| [&o[..], &[k]].concat()).collect::<Vec<_>>())
            .collect();
    }
    out.retain(|o| o.first() < o.last());
    out
}

impl<'a> Field<'a> {
    fn new(
        board: &Board,
        fixed: &'a Board,
        nets: &BTreeSet<NetId>,
        ctx: &'a Ctx,
        guard: &'a router_core::drc::SpokeGuard,
        plans: &'a Plans,
    ) -> Self {
        let mut start: BTreeMap<NetId, Path> = nets.iter().map(|&n| (n, Path::default())).collect();
        for (_, t) in board.tracks().filter(|(_, t)| t.fixed == FixedState::Unfixed) {
            if let Some(p) = start.get_mut(&t.net) {
                p.segs.push(Seg { layer: t.layer, a: t.seg.a, b: t.seg.b, width: t.width });
            }
        }
        for (_, v) in board.vias().filter(|(_, v)| v.fixed == FixedState::Unfixed) {
            if let Some(p) = start.get_mut(&v.net) {
                p.vias.push(ViaAt { at: v.position, padstack: v.padstack });
            }
        }
        let mut soft = ctx.empty.clone();
        let index: Vec<NetId> = nets.iter().copied().collect();
        for (k, n) in index.iter().enumerate() {
            register(fixed, &mut soft, k * CONNS, *n, &start[n]);
        }
        Field { fixed, ctx, guard, plans, soft, index }
    }

    /// The lattice round `points`.
    fn window(&self, points: &[Point]) -> Grid {
        let g = &self.ctx.grid;
        let span = |of: fn(&Point) -> Coord| {
            (points.iter().map(of).min().unwrap_or(0), points.iter().map(of).max().unwrap_or(0))
        };
        let ((x0, x1), (y0, y1)) = (span(|p| p.x), span(|p| p.y));
        let pad = WINDOW.0 + (WINDOW.1 * (x1 - x0).max(y1 - y0) as f64) as Coord;
        let ((i0, j0), (i1, j1)) =
            (g.nearest(Point::new(x0 - pad, y0 - pad)), g.nearest(Point::new(x1 + pad, y1 + pad)));
        Grid { i0: i0.max(g.i0), j0: j0.max(g.j0), i1: i1.min(g.i1), j1: j1.min(g.j1), ..g.clone() }
    }

    fn at(&self, net: NetId) -> usize {
        self.index.binary_search(&net).expect("a movable net") * CONNS
    }

    fn env<'b>(
        &'b self,
        board: &'b Board,
        grid: &'b Grid,
        soft: &'b SoftIndex,
        cong: &'b Congestion,
        net: NetId,
        ends: &[Access],
    ) -> Env<'b> {
        let mut tn = tune(&self.ctx.opts);
        tn.via_cost = VIA_MM * MM as f64;
        tn.weight = 1.05;
        tn.budget *= EFFORT;
        let mut env = Env::new(board, grid, soft, cong, tn);
        env.bias = vec![crate::astar::Bias::None; env.layers.len()];
        env.prefs.for_job(board, &Job::Single(Conn { net, src: vec![], dst: vec![], est: 0.0 }));
        env.pin_necks = pin_necks(board, net, &ends.iter().collect::<Vec<_>>());
        env
    }

    fn plan(&self, net: NetId) -> &Plan {
        self.plans[&net].get_or_init(|| {
            let islands = pieces(self.fixed, net);
            let access: Vec<Vec<Access>> = islands.iter().map(|i| island_access(self.fixed, i)).collect();
            let cong = Congestion { history: Default::default(), pf: 1.0 };
            let points: Vec<Point> = access.iter().flatten().map(|a| a.point).collect();
            let grid = self.window(&points);
            let env = self.env(self.fixed, &grid, &self.ctx.empty, &cong, net, &access.concat());
            let n = access.len();
            let ground = Ground::new(&grid, env.layers.len());
            let few = n <= 7;
            let from: Vec<_> = access.iter().map(|a| slots(&env, net, a)).collect();
            let rest: Vec<Rest> = from.iter().filter(|_| few).map(|s| Rest::to(&env, net, s, &ground)).collect();
            let least: Vec<Vec<u8>> = from
                .iter()
                .map(|s| {
                    rest.iter().map(|f| s.iter().map(|&(i, j, li)| f.vias(i, j, li)).min().unwrap_or(u8::MAX)).collect()
                })
                .collect();
            let far = |i: usize, j: usize| -> f64 {
                access[i]
                    .iter()
                    .flat_map(|a| access[j].iter().map(move |b| octile(a.point, b.point)))
                    .fold(f64::INFINITY, f64::min)
            };
            let far: Vec<Vec<f64>> = (0..n).map(|i| (0..n).map(|j| far(i, j)).collect()).collect();
            let mut orders: Vec<_> = if few && n > 1 { orders_of(n) } else { Vec::new() }
                .into_iter()
                .map(|o| {
                    let v: usize = o.windows(2).map(|w| least[w[0]][w[1]] as usize).sum();
                    let l: f64 = o.windows(2).map(|w| far[w[0]][w[1]]).sum();
                    (v, l, o)
                })
                .collect();
            orders.sort_by(|a, b| a.0.cmp(&b.0).then(a.1.total_cmp(&b.1)));
            orders.truncate(200);
            drop(env);
            let costs = rest.iter().map(|_| Default::default()).collect();
            Plan { islands, slots: from, rest, costs, least, orders, grid, ground }
        })
    }

    /// `net` with at most `room` vias, everything else in `soft` priced.
    fn route(
        &self,
        soft: &mut SoftIndex,
        cong: &Congestion,
        net: NetId,
        room: usize,
        &Try { way, cuts, left }: &Try<'_>,
    ) -> Result<Vec<Path>, String> {
        let plan = self.plan(net);
        let id = self.at(net);
        (0..CONNS).for_each(|k| soft.remove_conn(id + k));
        let price = PRICES_OF_POURS[way.price];
        let mut fits: Vec<_> = plan.orders.iter().filter(|o| o.0 <= room).collect();
        fits.sort_by(|a, b| a.1.total_cmp(&b.1));
        let Some((least, _, order)) = fits.get(way.order.min(fits.len().saturating_sub(1))) else {
            return Err(format!("needs {:?} vias, {} islands", plan.orders.first().map(|o| o.0), plan.islands.len()));
        };
        let mut slack = room - least;
        let mut paths = Vec::new();
        let mut scratch = self.fixed.clone();
        for (k, w) in order.windows(2).enumerate() {
            let (i, j) = (w[0], w[1]);
            let m = plan.least[i][j] as usize;
            let open = |k: usize| -> Vec<Access> {
                let all = island_access(&scratch, &plan.islands[k]);
                let free: Vec<Access> = all.iter().filter(|a| ends_at(&scratch, net, a.point) < 2).cloned().collect();
                if free.is_empty() { all } else { free }
            };
            let (src, dst) = (open(i), open(j));
            let ends: Vec<Access> = src.iter().chain(&dst).cloned().collect();
            let points: Vec<Point> = ends.iter().map(|a| a.point).collect();
            let (late, gaps) = own_copper(&scratch, net, &points, &Anchors::of(&scratch, net));
            let gap = |l: LayerId| gaps.iter().find(|g| g.0 == l).map_or(0, |g| g.1);
            let mut env = self.env(&scratch, &plan.grid, soft, cong, net, &ends);
            let zones: Vec<Vec<&Zone>> = env
                .layers
                .iter()
                .map(|&l| {
                    self.fixed
                        .zones()
                        .map(|(_, z)| z)
                        .filter(|z| {
                            z.layer == l
                                && z.net != net
                                && self.fixed.net(z.net).kind != router_core::board::NetKind::Ground
                        })
                        .collect()
                })
                .collect();
            env.prefs.budget_pours = Some((zones, price.pours));
            env.prefs.ground = self.ctx.pours.as_ref().filter(|_| price.ground > 1.0).map(|p| (p, price.ground));
            env.prefs.spokes = Some(self.guard);
            let mut costs: Vec<&[f32]> = Vec::new();
            for level in &plan.costs[j][way.price][..=(m + slack).min(MOST_VIAS as usize)] {
                let before = costs.last().copied();
                let (rest, ends) = (&plan.rest[j], &plan.slots[j]);
                costs.push(level.get_or_init(|| rest.costs(&env, net, ends, &plan.ground, before)));
            }
            env.prefs.cuts = Some(cuts);
            let on = |s: &Shape, ends: &[Access]| ends.iter().any(|a| s.contains_point(a.point));
            let of = Anchors::of(&scratch, net).shapes.into_iter();
            let from = of.filter(|(_, s)| on(s, &src) && !on(s, &dst)).collect();
            let smd = self.fixed.net(net).pads.iter().map(|&p| self.fixed.pad(p)).filter(|p| p.drill.is_none());
            let bounds = Bounds {
                pads: smd.flat_map(|p| p.shapes.iter().map(|(_, s)| s.clone())).collect(),
                from,
                room: (m + slack) as u8,
                to: Left { rest: &plan.rest[j], costs },
                left,
                late: late.into_iter().map(|(l, s, _)| (l, s, gap(l))).collect(),
            };
            let end = |a: Vec<Access>| -> Vec<End> { a.into_iter().map(|a| End::Anchor(a, 0.0)).collect() };
            let p = search(&env, net, &end(src), &end(dst), &plan.ground, Some(&bounds))
                .ok_or_else(|| format!("link {k} least {m} slack {slack}"))?;
            slack -= p.vias.len().saturating_sub(m).min(slack);
            register(self.fixed, soft, id + k, net, &p);
            commit(&mut scratch, [&JobRoute::Single(net, p.clone())]);
            paths.push(p);
        }
        Ok(paths)
    }

    /// Nets in the way of what `net` has in `soft`; where, is bumped in `cong`.
    fn clashes(&self, soft: &SoftIndex, cong: &mut Congestion, net: NetId, hist: f64) -> BTreeSet<NetId> {
        let mut out = BTreeSet::new();
        let routable: Vec<LayerId> = self.fixed.stackup().routable().iter().collect();
        for (_, it) in soft.items().filter(|(_, it)| it.net == net) {
            let mut hit = false;
            for (_, o) in soft.conflicts(self.fixed, &it.shape, it.layer, net) {
                out.insert(o.net);
                hit = true;
            }
            if let Some(d) = it.drill {
                for (_, o) in soft.hole_copper(self.fixed, it.anchor(), d, it.layer, net) {
                    out.insert(o.net);
                    hit = true;
                }
            }
            if hit && let Some(li) = routable.iter().position(|&l| l == it.layer) {
                let (a, b) = match &it.shape.core {
                    router_core::geom::Core::Segment(s) => (s.a, s.b),
                    c => (c.anchor(), c.anchor()),
                };
                cong.bump(&self.ctx.grid, li, a, b, hist);
            }
        }
        out
    }

    /// `net` within its budget and the nets it displaces round it.
    fn negotiate(&self, board: &Board, net: NetId, by: &Try<'_>) -> Result<Found, NoWay> {
        let way = by.way;
        let mut soft = self.soft.clone();
        let mut cong = Congestion { history: Default::default(), pf: way.pf };
        let mut queue = VecDeque::from([net]);
        let mut done: BTreeMap<NetId, Vec<Path>> = BTreeMap::new();
        let mut touched = BTreeSet::from([net]);
        let name = |n: NetId| board.net(n).name.clone();
        for step in 0.. {
            let Some(n) = queue.pop_front() else { return Ok(done) };
            if step == STEPS {
                return Err(NoWay { why: format!("no end after {STEPS} steps, {} nets", touched.len()), net: None });
            }
            let budget = layout::via_budget(board, n).expect("a budget");
            let room = if n == net { budget } else { budget.max(vias_of(board, n)) };
            let paths = self.route(&mut soft, &cong, n, room, by).map_err(|e| {
                let why = format!("{} has no way with {room} vias: {e} (step {step}, {} nets)", name(n), touched.len());
                NoWay { why, net: Some(n) }
            })?;
            done.insert(n, paths);
            for o in self.clashes(&soft, &mut cong, n, way.hist) {
                touched.insert(o);
                if !queue.contains(&o) {
                    queue.push_back(o);
                }
            }
            if touched.len() > way.most {
                return Err(NoWay { why: format!("more than {} nets in the way (step {step})", way.most), net: None });
            }
            cong.pf *= way.grow;
        }
        unreachable!()
    }
}

/// Why a negotiation ended without a way.
struct NoWay {
    why: String,
    /// The net without one: the net itself, whatever else moves, or one it displaced.
    net: Option<NetId>,
}

/// What a change of several nets is judged against.
struct Terms {
    /// Starved thermal pads get stubs.
    stubs: bool,
    start: Kinds,
    thin: Thin,
    whole: Whole,
}

impl Terms {
    /// Where `trial` cuts pours apart: those it leaves less whole, or any.
    fn cuts(&self, board: &Board, trial: &Board, nets: &BTreeSet<NetId>) -> Vec<(LayerId, Vec<Point>)> {
        let mut bare = board.clone();
        strip_unfixed(&mut bare, nets);
        let bare = self.whole.now.moved(board, &bare);
        self.whole.cuts(board, trial, &bare).unwrap_or_else(|| self.whole.all_cuts(board, trial, &bare))
    }

    /// After `board` was taken: a thermal pad it relieved leaves no room to starve another.
    fn settle(&mut self, board: &Board) {
        let k = (false, K::StarvedThermal);
        if let Some(start) = self.start.get_mut(&k) {
            *start = (*start).min(kinds(board).get(&k).copied().unwrap_or(0));
        }
    }

    /// Why `trial`, `board` with `nets` routed again, is not taken (`Ok`: it is).
    fn judge(&self, board: &Board, trial: &Board, target: NetId, nets: &BTreeSet<NetId>) -> Result<(), Refused> {
        let name = |n: NetId| &board.net(n).name;
        let len = |b: &Board| nets.iter().map(|&n| copper_len(b, n)).sum::<f64>();
        let vias = |b: &Board| nets.iter().map(|&n| vias_of(b, n)).sum::<usize>();
        if over(trial, target) >= over(board, target) {
            return Err("not fewer vias".into());
        }
        for &n in nets {
            if over(trial, n) > over(board, n) {
                return Err(format!("{} further over its budget", name(n)).into());
            }
            if islands_of(trial, n) > islands_of(board, n) || copper_islands_of(trial, n) > copper_islands_of(board, n)
            {
                return Err(format!("{} less connected", name(n)).into());
            }
            if thinnest(trial, n) < thinnest(board, n) || width_short(trial, n) > width_short(board, n) + 1.0 {
                return Err(format!("{} thinner", name(n)).into());
            }
            if off_centre(trial, n) > off_centre(board, n) {
                return Err(format!("{} off a via's centre", name(n)).into());
            }
            if switch_node(name(n)) && copper_len(trial, n) > longest(board, n, copper_len(board, n)) {
                return Err(format!("{} longer", name(n)).into());
            }
        }
        let saved = vias(board).saturating_sub(vias(trial));
        let own = copper_len(board, target);
        if len(trial)
            > 1.1 * (len(board) - own) + (1.0 + PIECE_FRAC) * own + PIECE_NM + BUDGET_VIA_LENGTH * saved as f64
        {
            let why = format!("too much copper {:.1} -> {:.1}, {saved} vias saved", len(board) / 1e6, len(trial) / 1e6);
            return Err(Refused { why, long: true, starved: false, at: Vec::new() });
        }
        if let Some(&n) = nets.iter().find(|&&n| !pours_whole_as(|z| islands_of(board, z), trial, n)) {
            return Err(format!("{} cuts a pour", name(n)).into());
        }
        if !self.whole.kept(board, trial) {
            return Err("a pour in parts".into());
        }
        // A thermal pad's last spoke onto copper that leads on: the EDA tool counts none into
        // a piece the pad alone joins, whatever else joins the pad.
        let at = self.whole.now.cut_off(board, &self.whole.now.moved(board, trial), trial);
        if !at.is_empty() {
            let why = format!("{} thermal pads on spokes that lead nowhere", at.len());
            return Err(Refused { why, long: false, starved: false, at });
        }
        // `leave_pours` has been: nothing takes a trace out of a supply pour after this.
        for &n in nets {
            if let Some(at) = hurts_more(board, trial, n) {
                let why = format!("{} further through a supply pour", name(n));
                let at = at.into_iter().map(|(l, p)| (l, vec![p])).collect();
                return Err(Refused { why, long: false, starved: false, at });
            }
        }
        let report = router_core::drc::judge(trial);
        let now = kinds_of(&report);
        let up = |k: &(bool, K)| now[k] > self.start.get(k).copied().unwrap_or(0);
        let up: BTreeSet<(bool, K)> = now.keys().filter(|k| up(k)).copied().collect();
        if !up.is_empty() {
            let had = router_core::drc::judge(board);
            let all = |r: &router_core::drc::DrcReport| -> Vec<(bool, K, Option<LayerId>, Point)> {
                let each = |e: bool, v: &router_core::drc::Violation| (e, v.kind, v.layer, v.location);
                r.violations.iter().map(|v| each(true, v)).chain(r.warnings.iter().map(|v| each(false, v))).collect()
            };
            let had = all(&had);
            let new = all(&report).into_iter().filter(|v| up.contains(&(v.0, v.1)) && !had.contains(v));
            for v in report.violations.iter().chain(&report.warnings) {
                if up.iter().any(|k| k.1 == v.kind) && !had.iter().any(|h| h.1 == v.kind && h.3 == v.location) {
                    tracing::trace!(target: "via_budget", at = %board.at_mm(v.location), "{:?}: {}", v.kind, v.message);
                }
            }
            let layers: Vec<LayerId> = board.stackup().routable().iter().collect();
            let at = new.flat_map(|(_, _, l, p)| {
                let on = l.map_or(layers.clone(), |l| vec![l]);
                on.into_iter().map(move |l| (l, vec![p]))
            });
            let why = up.iter().map(|k| format!("{:?}+{}", k.1, now[k] - self.start.get(k).copied().unwrap_or(0)));
            return Err(Refused {
                why: why.collect::<Vec<_>>().join(" "),
                long: false,
                starved: up.iter().all(|k| k.1 == K::StarvedThermal),
                at: at.collect(),
            });
        }
        if let Some(&n) = nets.iter().find(|&&n| !self.thin.whole(board, trial, n)) {
            return Err(format!("{} cuts a thin pour", name(n)).into());
        }
        Ok(())
    }
}

/// Why a change is not taken, and where that shows, for the next searches to price.
struct Refused {
    why: String,
    /// It takes too much copper.
    long: bool,
    /// It only starves thermal pads.
    starved: bool,
    at: Vec<(LayerId, Vec<Point>)>,
}

impl From<String> for Refused {
    fn from(why: String) -> Self {
        Refused { why, long: false, starved: false, at: Vec::new() }
    }
}

impl From<&str> for Refused {
    fn from(why: &str) -> Self {
        why.to_string().into()
    }
}

/// `board` with the nets of `found` routed as it says, straightened with those beside them.
fn laid_out(board: &Board, found: &BTreeMap<NetId, Vec<Path>>, snap: Coord) -> Board {
    let mut b = board.clone();
    strip_unfixed(&mut b, &found.keys().copied().collect());
    for (&n, paths) in found {
        let jobs: Vec<JobRoute> = paths.iter().map(|p| JobRoute::Single(n, p.clone())).collect();
        commit(&mut b, jobs.iter());
        merge_straight(&mut b, n);
    }
    let nets: BTreeSet<NetId> = found.keys().flat_map(|&n| beside(board, &b, n)).collect();
    crate::optimize::straighten_off_pads(&mut b, &nets.into_iter().collect::<Vec<_>>(), snap);
    b
}

/// Expansions the searches for one net may take in each round over the nets still over their
/// budget: little first, as most of what works does at once and makes room for the others.
const ROUNDS: [usize; 2] = [1_000_000, 3_000_000];
/// Nets tried at once, each on the board as it stands.
const TOGETHER: usize = 8;
/// Expansions a net may take in the round that moves other nets (`RouteOptions::budget_ripup`).
const MOVING: usize = 3_000_000;

/// A change that brings a net within its budget: the nets it routes again.
type Found = BTreeMap<NetId, Vec<Path>>;

/// A change and the board with it laid out.
type Change = (Found, Board);

/// Routes plain signal nets of the finished board still over their via budget (DRC
/// `ViaBudget`) again within it; returns how many it did that for.
///
/// Each is searched as one chain of its islands with no more vias than its budget allows, by
/// the clean search (no tee or jog of its own making) led by what every lattice node still
/// needs to the goal, in vias and cost. A way is kept only where nothing on the board gets
/// worse ([`Terms::judge`]); where a refusal shows is priced and the net searched again. The
/// nets are tried at once, each on the board as it stands, and taken in order, judged again
/// once another was taken; a second round
/// follows, as each makes room.
///
/// With `RouteOptions::budget_ripup` a last round also moves plain nets in the way: their
/// copper is crossed at a price, and those crossed are routed again round it, none with more
/// vias than it has or may have, until nothing clashes; the change is judged as a whole.
///
/// `stubs`: a thermal pad a change starves gets a stub onto its pour
/// ([`crate::stub_starved_thermals`]) before the change is judged.
pub fn keep_via_budgets(board: &mut Board, opts: &RouteOptions, stubs: bool) -> usize {
    router_core::memo::with_memo(|| keep(board, opts, stubs))
}

fn keep(board: &mut Board, opts: &RouteOptions, stubs: bool) -> usize {
    let nets: BTreeSet<NetId> = board.nets().map(|(id, _)| id).filter(|&n| may_move(board, opts, n)).collect();
    let over_now = |b: &Board| -> Vec<NetId> { nets.iter().copied().filter(|&n| over(b, n) > 0).collect() };
    if !board.partitions.is_empty() || over_now(board).is_empty() {
        return 0;
    }
    let mut ctx = Ctx::new(board, opts.pitch, opts.grid_origin, opts.clone());
    ctx.pours = Some(PourPieces::new(board));
    let guard = router_core::drc::SpokeGuard::new(board);
    let mut terms = Terms { stubs, start: kinds(board), thin: Thin::of(board), whole: Whole::of(board) };
    let snap = opts.snap.max(1);
    let mut done = 0;
    // What each net was last searched with (the changes kept before, the allowance): the same
    // again finds the same.
    let mut last: BTreeMap<NetId, (usize, usize)> = BTreeMap::new();
    for allowance in ROUNDS {
        let mut todo = over_now(board);
        todo.retain(|&n| last.insert(n, (done, allowance)).is_none_or(|(k, a)| k < done || a < allowance));
        let before = done;
        for some in todo.chunks(TOGETHER) {
            let memo = router_core::memo::handle();
            let alone = |&net: &NetId| memo.enter(|| alone_within(board, net, &ctx, &guard, &terms, (allowance, snap)));
            let found: Vec<Option<Change>> = some.par_iter().map(alone).collect();
            done += take(board, some, found, &mut terms, snap);
        }
        tracing::debug!(target: "via_budget", kept = done - before, tried = todo.len(), left = over_now(board).len(), "round done");
    }
    if opts.budget_ripup {
        let mut fixed = board.clone();
        strip_unfixed(&mut fixed, &nets);
        let plans: Plans = nets.iter().map(|&n| (n, OnceLock::new())).collect();
        for some in over_now(board).chunks(TOGETHER) {
            let field = Field::new(board, &fixed, &nets, &ctx, &guard, &plans);
            let memo = router_core::memo::handle();
            let moving = |&net: &NetId| memo.enter(|| tries(&field, &WAYS, board, net, &terms, (MOVING, snap)));
            let found: Vec<Option<Change>> = some.par_iter().map(moving).collect();
            tracing::debug!(target: "via_budget", "moving");
            done += take(board, some, found, &mut terms, snap);
        }
    }
    done
}

/// Takes what was `found` for `nets`, each on the board as it stood: the first as it was
/// judged, the others judged again on what those before left. Returns how many are kept.
fn take(board: &mut Board, nets: &[NetId], found: Vec<Option<Change>>, terms: &mut Terms, snap: Coord) -> usize {
    let mut kept = 0;
    for (&net, found) in nets.iter().zip(found) {
        let Some((found, trial)) = found.filter(|_| over(board, net) > 0) else { continue };
        let (trial, no) = if kept > 0 { settled(board, &found, net, terms, snap) } else { (trial, None) };
        tracing::debug!(
            target: "via_budget",
            net = %board.net(net).name,
            was = vias_of(board, net),
            now = vias_of(&trial, net),
            nets = found.len(),
            kept = no.is_none(),
            "within its via budget"
        );
        if no.is_none() {
            terms.thin.moved();
            terms.whole.moved(board, &trial);
            terms.settle(&trial);
            *board = trial;
            kept += 1;
        }
    }
    kept
}

/// A way to bring `net` within its budget that is worth keeping with every other net where
/// it is.
fn alone_within(
    board: &Board,
    net: NetId,
    ctx: &Ctx,
    guard: &router_core::drc::SpokeGuard,
    terms: &Terms,
    limits: (usize, Coord),
) -> Option<Change> {
    let mut bare = board.clone();
    let only = BTreeSet::from([net]);
    strip_unfixed(&mut bare, &only);
    let plans: Plans = BTreeMap::from([(net, OnceLock::new())]);
    tries(&Field::new(&bare, &bare, &only, ctx, guard, &plans), &ALONE, board, net, terms, limits)
}

/// `board` with `found` laid out, and why it is not taken (`None`: it is). Where all that is
/// wrong with it is a starved thermal pad, the pad gets a stub onto its pour, as in the
/// thermals stage, where the pour still has copper there once poured again.
fn settled(board: &Board, found: &Found, net: NetId, terms: &Terms, snap: Coord) -> (Board, Option<Refused>) {
    let mut trial = laid_out(board, found, snap);
    let set: BTreeSet<NetId> = found.keys().copied().collect();
    let mut no = terms.judge(board, &trial, net, &set).err();
    let bare = trial.clone();
    if terms.stubs
        && no.as_ref().is_some_and(|r| r.starved)
        && crate::thermals::stub_starved_thermals(&mut trial, snap) > 0
    {
        let pours = terms.whole.now.moved(board, &trial);
        let lands = |t: &router_core::board::Track| {
            [t.seg.a, t.seg.b].iter().any(|&e| pours.covers(t.layer, e, |n| n == t.net))
        };
        let mut stubs = trial.tracks().filter(|(id, t)| bare.get_track(*id) != Some(*t));
        if stubs.all(|(_, t)| lands(t)) {
            no = terms.judge(board, &trial, net, &set).err();
        }
    }
    (trial, no)
}

/// Where the movable copper of `net` runs, a point every half millimetre.
pub(super) fn copper_at(board: &Board, net: NetId) -> Vec<(LayerId, Vec<Point>)> {
    let tracks = board.tracks().map(|(_, t)| t).filter(|t| t.net == net && t.fixed == FixedState::Unfixed);
    tracks
        .map(|t| {
            let (a, b) = (t.seg.a, t.seg.b);
            let n = (a.dist(b) / 500_000.0).ceil().max(1.0) as Coord;
            (t.layer, (0..=n).map(|k| Point::new(a.x + (b.x - a.x) * k / n, a.y + (b.y - a.y) * k / n)).collect())
        })
        .collect()
}

/// The first of `ways` in `field` to bring `net` within its budget that is worth keeping.
fn tries(
    field: &Field<'_>,
    ways: &[Way],
    board: &Board,
    net: NetId,
    terms: &Terms,
    (allowance, snap): (usize, Coord),
) -> Option<Change> {
    let mut cuts = PourCuts::default();
    let left = Cell::new(allowance);
    let t0 = std::time::Instant::now();
    let budget = layout::via_budget(board, net)?;
    let least = field.plan(net).orders.first().map(|o| o.0);
    let log = |k: usize, why: &str| {
        tracing::debug!(
            target: "via_budget",
            net = %board.net(net).name,
            vias = vias_of(board, net),
            budget,
            ?least,
            alone = field.index.len() == 1,
            way = k,
            expanded = (allowance - left.get()) / 1000,
            ms = t0.elapsed().as_millis() as u64,
            "{why}"
        );
    };
    if least.is_none_or(|l| l > budget) {
        log(0, "no way with so few vias past what does not move");
        return None;
    }
    // Where each refusal showed: what shows again and again no route changes.
    let mut shown: BTreeMap<(LayerId, Point), usize> = BTreeMap::new();
    // Crossing prices at which the net alone has no way.
    let mut closed = f64::INFINITY;
    let mut longer = 0;
    for (k, way) in ways.iter().enumerate() {
        if way.pf >= closed {
            continue;
        }
        for _ in 0..AGAIN {
            if left.get() == 0 {
                return None;
            }
            let found = match field.negotiate(board, net, &Try { way, cuts: &cuts, left: &left }) {
                Ok(found) => found,
                Err(no) => {
                    log(k, &no.why);
                    // A net without a way out: the next search keeps off it.
                    if let Some(n) = no.net.filter(|&n| n != net) {
                        cuts.add(&copper_at(board, n));
                        continue;
                    }
                    if no.net.is_some() && cuts.is_empty() && field.index.len() > 1 {
                        closed = closed.min(way.pf);
                    }
                    cuts = PourCuts::default();
                    break;
                }
            };
            let set: BTreeSet<NetId> = found.keys().copied().collect();
            let (trial, no) = settled(board, &found, net, terms, snap);
            let Some(mut no) = no else {
                log(k, &format!("{} nets: kept", set.len()));
                return Some((found, trial));
            };
            log(k, &format!("{} nets: {}", set.len(), no.why));
            if no.long {
                // With more priced it only gets longer; other orders and prices seldom help.
                longer += 1;
                if longer == LONGER {
                    return None;
                }
                break;
            }
            for (l, p) in no.at.iter().flat_map(|(l, p)| p.iter().map(|p| (*l, *p))) {
                *shown.entry((l, p)).or_insert(0) += 1;
            }
            if shown.values().any(|&n| n >= SHOWN) {
                return None;
            }
            if no.at.is_empty() {
                no.at = terms.cuts(board, &trial, &set);
            }
            if no.at.is_empty() {
                break;
            }
            cuts.add(&no.at);
        }
    }
    None
}
