//! Soft routing preferences: what a planar move costs beyond its length, congestion and
//! reference plane.
//!
//! A preference never forbids a move (that is a clearance, checked by the probes); it makes
//! a move dearer where a designer would rather not go, so the search takes another way when
//! there is one. Each preference is one cost term in [`TERMS`]: a function of the search
//! environment and the move that returns its multiplier when it applies. The terms are
//! multiplied in table order, so the order is part of the result (the bench compares
//! costs exactly).
//!
//! A preference priced per crossing rather than per length (a flat price, whatever the
//! move's length) is a [`SURCHARGES`] entry instead: added to the move's cost after the
//! multipliers.
//!
//! To add a preference: put its per-job settings in [`Preferences`] (filled in by
//! [`Preferences::for_job`]), write a term function, and append it to [`TERMS`] (or
//! [`SURCHARGES`]).

use router_core::ids::NetId;
use router_core::units::Coord;
use router_core::{Board, LayerId, Point, Polygon};

use crate::astar::Env;
use crate::grid::edge_ok;
use crate::pathfinder::Job;

/// Price of crossing between sections of a split ground off its bridges (nm of track):
/// a detour up to this long to reach a bridge is preferred.
pub(crate) const BRIDGE_COST: f64 = 50_000_000.0;
/// Extra cost per unit length of a move ending inside its class's edge margin; also the
/// price of the other placement preferences (sections, flex bends, decoupling drops).
pub(crate) const EDGE_COST: f64 = 4.0;
/// Extra cost per unit length of a move running beside another net's track within the
/// class's crosstalk gap.
pub(crate) const PARALLEL_COST: f64 = 4.0;
/// Extra cost per unit length of an axis-aligned move for a pair bounded by the fibre
/// weave: above √2 − 1, so a 45° zig-zag beats a straight run along the weave.
pub(crate) const WEAVE_COST: f64 = 1.0;
/// How far from square to a flex bend's fold line a move may run (1°, as `drc::flex_bends`).
pub(crate) const BEND_SQUARE: f64 = std::f64::consts::PI / 180.0;

/// A cost term: the multiplier a planar move `a → b` on routable layer index `li` pays
/// for one preference, or `None` where the preference does not apply.
type Term = fn(&Env<'_>, usize, Point, Point) -> Option<f64>;

/// Every preference, in the order its multiplier is applied.
const TERMS: &[Term] = &[
    edge,
    section,
    flex_stagger,
    decap,
    flex_bend,
    crosstalk,
    weave,
    held_pour,
    budget_pour,
    ground_pour,
    pour_cut,
    thermal_spoke,
];

/// A flat price added to a planar move `a → b` of length `len` (nm) on routable layer
/// index `li` (0 where the preference does not apply).
type Surcharge = fn(&Env<'_>, usize, Point, Point, f64) -> f64;

/// Every flat-priced preference, in the order its price is added.
const SURCHARGES: &[Surcharge] = &[bridge_crossing];

/// What a move where one route tried before cut a pour apart costs more, in times its length;
/// as much again for each further one.
const CUT_COST: f64 = 8.0;
/// Side of the squares [`PourCuts`] counts in (nm).
const CUT_SQUARE: Coord = 500_000;

/// The places where routes a pass tried would have cut a pour apart, in squares of
/// [`CUT_SQUARE`] and those round them: how many did in each.
#[derive(Clone, Debug, Default)]
pub(crate) struct PourCuts(crate::fx::FxMap<(LayerId, i64, i64), u32>);

impl PourCuts {
    pub fn is_empty(&self) -> bool {
        self.0.is_empty()
    }

    /// How much has been added: grows with every cut.
    pub fn count(&self) -> u32 {
        self.0.values().sum()
    }

    fn at(l: LayerId, p: Point) -> (LayerId, i64, i64) {
        (l, p.x.div_euclid(CUT_SQUARE), p.y.div_euclid(CUT_SQUARE))
    }

    /// Adds one route's cuts, the points of each on its layer.
    pub fn add(&mut self, cuts: &[(LayerId, Vec<Point>)]) {
        let mut squares = std::collections::BTreeSet::new();
        for (l, points) in cuts {
            for &p in points {
                let (l, i, j) = PourCuts::at(*l, p);
                squares.extend((-1..=1).flat_map(|x| (-1..=1).map(move |y| (l, i + x, j + y))));
            }
        }
        for s in squares {
            *self.0.entry(s).or_insert(0) += 1;
        }
    }
}

/// The settings the preferences read: board-wide ones from [`Preferences::new`], per-job
/// ones from [`Preferences::for_job`]. Defaults price nothing.
#[derive(Clone, Default)]
pub(crate) struct Preferences<'a> {
    /// The class's `edge_margin` (0: none): moves ending closer to the board edge cost more.
    pub edge_margin: Coord,
    /// Per routable layer: the distance from the edge (to a track's centre) inside which
    /// a track keeps the design's edge clearance but not the fab's recommended one
    /// (`drc::fab_edge_clearances`); 0 where the design's already holds it. Priced like
    /// the edge margin, a preference. Vias are not priced: on a crowded board that cost
    /// connections. All 0 on boards with match groups or length windows, like `planes`
    /// (a USB board lost a connection and a coupled pair).
    pub fab_edge: Vec<Coord>,
    /// Mixed-signal sections (`Board::partitions`): moves ending outside every `home`
    /// section (when there are any) or inside an `away` one cost more.
    pub sections: Sections<'a>,
    /// Flex bend areas whose fold line an octilinear move can cross square: (outline,
    /// angle of the crossing direction in radians, modulo π). Moves inside one in any
    /// other direction cost more (Sierra Circuits, *Flex Design Guide* pp 14–15).
    pub bends: Vec<(&'a Polygon, f64)>,
    /// Crosstalk: the job's nets and, per routable layer, the layers a move there couples
    /// to with the lateral gap (nm, edge to edge) within which another net's parallel
    /// track makes it cost more: its own layer at the rule's gap, and adjacent routable
    /// layers with no plane between (broadside) at what the separation leaves of it
    /// (`drc::parallel_rule`; Bogatin, *SI/PI Simplified* pp 516–518).
    pub parallel: Option<Coupling>,
    /// Fibre weave: the job is a pair whose class bounds straight runs along the glass
    /// weave (`max_weave_run`, unless the fab rotates the artwork): moves along an axis
    /// cost more, so long runs zig-zag at 45° across warp and fill alike (TI, *High-Speed
    /// Interface Layout Guidelines* pp 3–5).
    pub weave: bool,
    /// The job's nets when the board has flex bends: inside one, a move over another
    /// net's tentative track on any other layer costs more, so conductors are staggered
    /// rather than stacked (Sierra Circuits, *Flex Design Guide* pp 15, 22).
    pub stagger: Option<[NetId; 2]>,
    /// A decoupling capacitor pad's plane drop: the pad's centre and the capacitor's axis
    /// outward from it. Moves ending off the pad's end (within 45° of the axis, inside
    /// `drc::DECAP_REACH`) cost more, so the drop via lands beside the pad (Ott, *EMC
    /// Engineering* pp 480–481).
    pub decap: Option<(Point, Point)>,
    /// Cells of pours of nets the run holds that routed copper cut off before
    /// ([`crate::held`]): a move covering one costs `POUR_CUT_FACTOR` times its length.
    pub pour_guard: Option<&'a crate::held::PourGuard>,
    /// The via budget's dearer-via search (`astar::route_search`): per routable layer
    /// index, the zones of other nets there, and the multiplier a move over one pays (the
    /// via price's own `BUDGET_VIA_SCALE`), so a via the budget saves is never bought with
    /// a pour crossing priced as it was before vias got dearer.
    pub budget_pours: Option<(Vec<Vec<&'a router_core::board::Zone>>, f64)>,
    /// The pours as they are, and the multiplier a move over a ground pour's copper pays
    /// ([`crate::leave_pours`]): beside other traces, where the pour is gone already, costs
    /// nothing more, so a route that would cut a way through the pour goes along others or
    /// takes a layer without one.
    pub ground: Option<(&'a router_core::pieces::PourPieces, f64)>,
    /// Where routes tried before would have cut a pour apart ([`PourCuts`]).
    pub cuts: Option<&'a PourCuts>,
    /// Thermal spokes pads cannot spare ([`router_core::drc::SpokeGuard`]): a move of
    /// another net than the job's that would take one costs `SPOKE_FACTOR` times its length.
    pub spokes: Option<&'a router_core::drc::SpokeGuard>,
    /// The job's nets (both the same for a single-ended job).
    pub own: Option<[NetId; 2]>,
}

/// A job's nets and, per routable layer, the layers a move there couples to with their
/// lateral crosstalk gaps (`Preferences::parallel`).
pub(crate) type Coupling = ([NetId; 2], Vec<Vec<(LayerId, Coord)>>);

/// The job's mixed-signal sections: where its signals belong, and where they do not.
#[derive(Clone, Default)]
pub(crate) struct Sections<'a> {
    pub home: Vec<&'a Polygon>,
    pub away: Vec<&'a Polygon>,
    /// The job's ends lie in different partitions and the board declares bridges: a move
    /// between partitions off every bridge costs `BRIDGE_COST`.
    pub crosser: bool,
}

impl Sections<'_> {
    /// `true` if `p` is where the job's signals should not be.
    fn stray(&self, p: Point) -> bool {
        (!self.home.is_empty() && !self.home.iter().any(|h| h.contains(p))) || self.away.iter().any(|a| a.contains(p))
    }
}

impl<'a> Preferences<'a> {
    /// The board-wide settings for routable `layers`, with no job's: fab edge clearances
    /// (only when `quiet`: no match groups or length windows) and flex bends.
    pub fn new(board: &'a Board, layers: &[LayerId], quiet: bool) -> Self {
        let st = board.stackup();
        let fab_edge = layers
            .iter()
            .map(|&l| {
                let design = board.edge_clearance(l);
                let fab = if l == st.top() || l == st.bottom() {
                    router_core::rules::FAB_OUTER_EDGE_CLEARANCE
                } else {
                    router_core::rules::FAB_INNER_EDGE_CLEARANCE
                };
                let half = board.rules.class(board.rules.default_class()).rule(l).trace_width / 2;
                if fab > design && quiet { fab + half } else { 0 }
            })
            .collect();
        let bends = board
            .bend_areas
            .iter()
            .filter_map(|b| {
                let perp = ((b.axis_mdeg as f64 / 1000.0 + 90.0).rem_euclid(180.0)).to_radians();
                let step = std::f64::consts::FRAC_PI_4;
                ((perp / step).round() * step - perp).abs().le(&BEND_SQUARE).then_some((&b.outline, perp))
            })
            .collect();
        Preferences { fab_edge, bends, ..Default::default() }
    }

    /// Sets the per-job settings for `job`.
    pub fn for_job(&mut self, board: &'a Board, job: &Job) {
        self.edge_margin = edge_margin(board, job);
        self.sections = sections(board, job);
        self.parallel = parallel(board, job);
        self.weave = weave_bound(board, job);
        self.decap = decap_drop(board, job);
        self.stagger = (!board.bend_areas.is_empty()).then(|| job_nets(job));
        self.own = Some(job_nets(job));
    }

    /// Prices `net`'s moves on routable `layers` over other nets' supply pours (zones of
    /// nets that are not ground) at `scale` times their length.
    pub fn price_supply_pours(&mut self, board: &'a Board, layers: &[LayerId], net: NetId, scale: f64) {
        let supply =
            |z: &router_core::board::Zone| z.net != net && board.net(z.net).kind != router_core::board::NetKind::Ground;
        let on = |l: LayerId| board.zones().map(|(_, z)| z).filter(|z| z.layer == l && supply(z)).collect();
        self.budget_pours = Some((layers.iter().map(|&l| on(l)).collect(), scale));
    }
}

/// The product of every preference's multiplier for the move `a → b` on routable layer
/// index `li` (1 where none applies).
pub(crate) fn factor(env: &Env<'_>, li: usize, a: Point, b: Point) -> f64 {
    let mut f = 1.0;
    for term in TERMS {
        if let Some(x) = term(env, li, a, b) {
            f *= x;
        }
    }
    f
}

/// The sum of every flat-priced preference for the move `a → b` of length `len` on
/// routable layer index `li` (0 where none applies).
pub(crate) fn surcharge(env: &Env<'_>, li: usize, a: Point, b: Point, len: f64) -> f64 {
    SURCHARGES.iter().map(|s| s(env, li, a, b, len)).sum()
}

// ---- Cost terms ----

/// Inside the class's edge margin, or the fab's recommended edge clearance: kept off
/// where there is another way.
fn edge(env: &Env<'_>, li: usize, _a: Point, b: Point) -> Option<f64> {
    let p = &env.prefs;
    let fab = p.fab_edge[li];
    (p.edge_margin > 0 && !edge_ok(env.board, b, p.edge_margin) || fab > 0 && !edge_ok(env.board, b, fab))
        .then_some(1.0 + EDGE_COST)
}

/// Outside its mixed-signal section: priced like the edge margin.
fn section(env: &Env<'_>, _li: usize, _a: Point, b: Point) -> Option<f64> {
    env.prefs.sections.stray(b).then_some(1.0 + EDGE_COST)
}

/// Stacked over another net's track on another layer inside a flex bend.
fn flex_stagger(env: &Env<'_>, li: usize, a: Point, b: Point) -> Option<f64> {
    let own = env.prefs.stagger?;
    if !env.prefs.bends.iter().any(|&(o, _)| o.contains(a) || o.contains(b)) {
        return None;
    }
    let half = env.board.rules.limits.min_trace_width / 2;
    let stacked = env.layers.iter().enumerate().any(|(k, &l)| k != li && env.soft.runs_beside(l, a, b, half, 0, own));
    stacked.then_some(1.0 + EDGE_COST)
}

/// Off the end of a decoupling capacitor's pad, on the way to its plane drop.
fn decap(env: &Env<'_>, _li: usize, _a: Point, b: Point) -> Option<f64> {
    let (c, out) = env.prefs.decap?;
    let d = b - c;
    let (dot, cross) = (out.dot(d) as f64, out.cross(d) as f64);
    let near = d.norm2() <= (router_core::drc::DECAP_REACH as i128).pow(2);
    (near && dot > 0.0 && cross.abs() < dot).then_some(1.0 + EDGE_COST)
}

/// Across a flex bend other than square to the fold line.
fn flex_bend(env: &Env<'_>, _li: usize, a: Point, b: Point) -> Option<f64> {
    env.prefs
        .bends
        .iter()
        .any(|&(o, perp)| {
            (o.contains(a) || o.contains(b)) && {
                let d = b - a;
                let ang = (d.y as f64).atan2(d.x as f64).rem_euclid(std::f64::consts::PI);
                let off = (ang - perp).abs();
                off.min(std::f64::consts::PI - off) > BEND_SQUARE
            }
        })
        .then_some(1.0 + EDGE_COST)
}

/// Beside another net's track within the class's crosstalk gap.
fn crosstalk(env: &Env<'_>, li: usize, a: Point, b: Point) -> Option<f64> {
    let (own, near) = env.prefs.parallel.as_ref()?;
    let half = env.board.rules.limits.min_trace_width / 2;
    near[li]
        .iter()
        .any(|&(l, g)| env.soft.runs_beside(l, a, b, half, g, *own) || env.fixed_beside(l, a, b, half, g, *own))
        .then_some(1.0 + PARALLEL_COST)
}

/// Along the fibre weave (an axis-aligned move) for a pair whose class bounds such runs.
fn weave(env: &Env<'_>, _li: usize, a: Point, b: Point) -> Option<f64> {
    let d = b - a;
    (env.prefs.weave && (d.x == 0 || d.y == 0)).then_some(1.0 + WEAVE_COST)
}

/// Over a held net's pour where routed copper cut it before (`crate::held`): priced per
/// length, so the route goes round, or under on another layer, where it can, and a
/// search that cannot avoid it does not flood the board first (a flat price per move
/// made a 10 mm crossing cost a metre).
fn held_pour(env: &Env<'_>, li: usize, a: Point, b: Point) -> Option<f64> {
    env.prefs.pour_guard.filter(|g| g.hits(env.layers[li], a, b)).map(|_| crate::held::POUR_CUT_FACTOR)
}

/// Over another net's pour in the via budget's dearer-via search (`Preferences::budget_pours`):
/// the share of the move over one pays the via price's scale.
fn budget_pour(env: &Env<'_>, li: usize, a: Point, b: Point) -> Option<f64> {
    let (zones, scale) = env.prefs.budget_pours.as_ref()?;
    let zones = zones.get(li).filter(|z| !z.is_empty())?;
    let (over, len) = crate::astar::over_zones(zones, a, b);
    (over > 0.0).then(|| 1.0 + (scale - 1.0) * over / len.max(1.0))
}

/// Over a ground pour's copper (`Preferences::ground`): by its end and its middle.
fn ground_pour(env: &Env<'_>, li: usize, a: Point, b: Point) -> Option<f64> {
    let (pours, scale) = env.prefs.ground.as_ref()?;
    let ground = |n: NetId| env.board.net(n).kind == router_core::board::NetKind::Ground;
    let on = [a.midpoint(b), b].iter().filter(|&&p| pours.covers(env.layers[li], p, ground)).count();
    (on > 0).then(|| 1.0 + (scale - 1.0) * on as f64 / 2.0)
}

/// Where a route tried before cut a pour apart (`Preferences::cuts`).
fn pour_cut(env: &Env<'_>, li: usize, _a: Point, b: Point) -> Option<f64> {
    let n = *env.prefs.cuts?.0.get(&PourCuts::at(env.layers[li], b))?;
    Some(1.0 + CUT_COST * f64::from(n))
}

/// Across a thermal spoke a pad cannot spare, or into the room its end needs on the pour
/// (`router_core::drc::SpokeGuard`): priced per length like a held pour's cut.
fn thermal_spoke(env: &Env<'_>, li: usize, a: Point, b: Point) -> Option<f64> {
    let g = env.prefs.spokes?;
    let own = env.prefs.own.as_ref().map_or(&[][..], |n| &n[..]);
    g.hits(env.layers[li], a, b, 0, own).then_some(crate::thermals::SPOKE_FACTOR)
}

/// Between sections of a split ground off its bridge: a flat price, so the crossing moves
/// onto the bridge where there is a way, and stays routable where there is not. Sampled
/// along the move as DRC does (`drc::bridge_crossings`), so a diagonal leaving a bridge's
/// corner does not cross just off it.
fn bridge_crossing(env: &Env<'_>, _li: usize, a: Point, b: Point, len: f64) -> f64 {
    let board = env.board;
    if !(env.prefs.sections.crosser && board.partition_set(a) != board.partition_set(b)) {
        return 0.0;
    }
    let n = ((len / 100_000.0).ceil() as i64).clamp(1, 32);
    let d = b - a;
    let at = |k: i64| a + Point::new(d.x * k / n, d.y * k / n);
    let off = (1..=n).any(|k| {
        let (p, q) = (at(k - 1), at(k));
        board.partition_set(p) != board.partition_set(q) && !board.on_bridge(p) && !board.on_bridge(q)
    });
    if off { BRIDGE_COST } else { 0.0 }
}

// ---- Per-job settings ----

/// The edge margin of a job's class (0: none).
fn edge_margin(board: &Board, job: &Job) -> Coord {
    let class = match job {
        Job::Single(c) => board.net(c.net).class,
        Job::Pair(pj) => pj.class,
    };
    board.rules.class(class).edge_margin.unwrap_or(0)
}

/// A job's mixed-signal sections (`drc::partitions`): signal nets of a partition's class
/// belong inside it; other signal nets stay out of every partition. Nets with copper
/// areas and power or ground nets go anywhere.
fn sections<'a>(board: &'a Board, job: &Job) -> Sections<'a> {
    let mut out = Sections::default();
    if board.partitions.is_empty() {
        return out;
    }
    let class = match job {
        Job::Single(c) => {
            let net = board.net(c.net);
            if net.kind != router_core::board::NetKind::Signal || crate::access::is_plane_net(board, c.net) {
                return out;
            }
            net.class
        }
        Job::Pair(pj) => pj.class,
    };
    for p in &board.partitions {
        if p.classes.contains(&class) {
            out.home.push(&p.outline);
        }
    }
    if out.home.is_empty() {
        out.away = board.partitions.iter().map(|p| &p.outline).collect();
    }
    if !board.bridges.is_empty() {
        let conns: Vec<&crate::access::Conn> = match job {
            Job::Single(c) => vec![c],
            Job::Pair(pj) => vec![&pj.p, &pj.n],
        };
        out.crosser = conns.iter().any(|c| {
            let set = |a: &[crate::access::Access]| a.first().map(|x| board.partition_set(x.point));
            set(&c.src) != set(&c.dst)
        });
    }
    out
}

/// A job's crosstalk rule (`drc::parallel_rule`) per routable layer, with its nets: the
/// layers a move couples to and the lateral gap on each (an adjacent routable layer, with
/// no plane between, at what the layers' separation leaves of the gap, as
/// `drc::parallel_runs` measures it). `None` when no layer has a rule.
fn parallel(board: &Board, job: &Job) -> Option<Coupling> {
    let own = job_nets(job);
    let st = board.stackup();
    let routable = st.routable();
    let near: Vec<Vec<(LayerId, Coord)>> = routable
        .iter()
        .map(|l| {
            let Some((_, gap)) = router_core::drc::parallel_rule(board, own[0], l) else { return Vec::new() };
            let mut v = vec![(l, gap)];
            for k in [l.0.checked_sub(1), l.0.checked_add(1)].into_iter().flatten() {
                let m = LayerId(k);
                if (k as usize) < st.len() && routable.contains(m) {
                    let rise = (st.layer_z(m) - st.layer_z(l)).abs() as f64;
                    if rise < gap as f64 {
                        v.push((m, ((gap as f64).powi(2) - rise * rise).sqrt() as Coord));
                    }
                }
            }
            v
        })
        .collect();
    near.iter().any(|v| !v.is_empty()).then_some((own, near))
}

/// A single-ended job from a decoupling capacitor's pad to a copper area: the pad's
/// centre and the capacitor's axis pointing out of it (`Preferences::decap`).
fn decap_drop(board: &Board, job: &Job) -> Option<(Point, Point)> {
    let Job::Single(c) = job else { return None };
    if !c.dst.iter().any(|a| a.area.is_some()) {
        return None;
    }
    let src = c.src.first()?;
    let layer = src.layers.iter().next()?;
    let probe = router_core::Rect::from_center(src.point, 1, 1);
    board.query_rect(layer, probe).find_map(|it| {
        let router_core::ItemRef::Pad(id) = it else { return None };
        let pad = board.pad(id);
        if pad.net != Some(c.net) || !router_core::drc::is_capacitor(board, pad.component) {
            return None;
        }
        let comp = board.component(pad.component);
        let other = comp.pads.iter().find(|&&q| q != id).map(|&q| board.pad(q).position)?;
        (other != pad.position).then(|| (pad.position, pad.position - other))
    })
}

/// The nets a job routes (a single-ended job's net twice).
fn job_nets(job: &Job) -> [NetId; 2] {
    match job {
        Job::Single(c) => [c.net, c.net],
        Job::Pair(pj) => [pj.p.net, pj.n.net],
    }
}

/// `true` if a job is a pair whose class bounds straight runs along the fibre weave
/// (`max_weave_run`) on a board whose fab does not rotate the artwork.
fn weave_bound(board: &Board, job: &Job) -> bool {
    match job {
        Job::Pair(pj) => !board.rules.limits.weave_rotated && board.rules.class(pj.class).max_weave_run.is_some(),
        Job::Single(_) => false,
    }
}
