//! Multi-layer octilinear A* over the routing lattice.
//!
//! States are `(node, layer, incoming direction)`. Planar moves go to the 8 neighbours and
//! may turn by at most 90° (no acute corners); a via move switches layer at a node. Costs:
//!
//! ```text
//! move = length · delay(layer) · bias(layer, dir) · (1 + history) · (1 + pf · overlaps) + turn
//! via  = via_cost · (1 + pf · overlaps) + stitching penalty
//! ```
//!
//! * `delay(layer)` is the layer's ps/mm relative to the fastest layer, so the search
//!   minimises propagation delay rather than raw length;
//! * `bias` makes inner layers prefer alternating horizontal / vertical directions;
//! * `history` and `pf · overlaps` are PathFinder's negotiated-congestion terms, where
//!   `overlaps` counts other nets' tentative copper the move would violate clearance with;
//! * the stitching penalty applies to a via of a class that requires a GND via within
//!   `require_stitching_via_radius` when none is there (return-path integrity).
//!
//! Fixed copper (pads, escapes, keepouts, locked wiring) and the board-edge clearance are
//! hard obstacles. Off-lattice start / end points are joined with two-segment doglegs.

use std::cmp::Reverse;
use std::collections::BinaryHeap;

use router_core::board::{ProbeKind, Zone};
use router_core::ids::{NetId, PadstackId};
use router_core::units::Coord;
use router_core::{Board, LayerId, LayerSet, NetKind, Point, Rect, Shape};

use crate::access::Access;
use crate::fx::FxMap;
use crate::grid::{DIRS, Grid, dir_of, doglegs, edge_ok, octile, turn};
use crate::prefs::Preferences;
use crate::soft::{SoftIndex, SoftItem};

/// Preferred routing direction of a layer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Bias {
    None,
    Horizontal,
    Vertical,
}

/// PathFinder congestion state.
#[derive(Clone, Debug, Default)]
pub(crate) struct Congestion {
    /// Accumulated history cost per (layer index, node).
    pub history: FxMap<(usize, i64, i64), f64>,
    /// Present-overlap factor.
    pub pf: f64,
}

impl Congestion {
    pub fn hist(&self, li: usize, i: i64, j: i64) -> f64 {
        self.history.get(&(li, i, j)).copied().unwrap_or(0.0)
    }

    /// Adds `amount` to every node along `a → b`.
    pub fn bump(&mut self, grid: &Grid, li: usize, a: Point, b: Point, amount: f64) {
        let steps = ((b - a).x.abs().max((b - a).y.abs()) / grid.pitch).max(1);
        for k in 0..=steps {
            let d = (b - a) * k;
            let p = a + Point::new(d.x / steps, d.y / steps);
            let (i, j) = grid.nearest(p);
            *self.history.entry((li, i, j)).or_default() += amount;
        }
    }
}

/// A routed segment.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Seg {
    pub layer: LayerId,
    pub a: Point,
    pub b: Point,
    pub width: Coord,
}

/// A routed via.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct ViaAt {
    pub at: Point,
    pub padstack: PadstackId,
}

/// A routed connection.
#[derive(Clone, Debug, Default, PartialEq)]
pub(crate) struct Path {
    pub segs: Vec<Seg>,
    pub vias: Vec<ViaAt>,
}

impl Path {
    /// A point where the path's copper falls apart (its segments, joined end to end on a
    /// layer and through its vias, form more than one piece), if any: an end of the first
    /// segment outside the piece of segment 0.
    pub fn break_point(&self) -> Option<Point> {
        let n = self.segs.len();
        if n < 2 {
            return None;
        }
        let mut parent: Vec<usize> = (0..n).collect();
        fn find(p: &mut [usize], mut i: usize) -> usize {
            while p[i] != i {
                p[i] = p[p[i]];
                i = p[i];
            }
            i
        }
        let via_at = |q: Point| self.vias.iter().any(|v| v.at == q);
        for i in 0..n {
            for j in i + 1..n {
                let (a, b) = (self.segs[i], self.segs[j]);
                let shared = [a.a, a.b].into_iter().any(|q| q == b.a || q == b.b);
                let joined = shared
                    && (a.layer == b.layer || [a.a, a.b].into_iter().any(|q| (q == b.a || q == b.b) && via_at(q)));
                if joined {
                    let (x, y) = (find(&mut parent, i), find(&mut parent, j));
                    parent[x] = y;
                }
            }
        }
        let root = find(&mut parent, 0);
        (1..n).find(|&i| find(&mut parent, i) != root).map(|i| self.segs[i].a)
    }

    /// Longest via stub along the path (nm): each via's barrel beyond the layers the path's
    /// own segments use at it (`Stackup::via_stub`).
    pub fn max_stub(&self, board: &Board) -> Coord {
        self.vias
            .iter()
            .map(|v| {
                let used: LayerSet = self.segs.iter().filter(|s| s.a == v.at || s.b == v.at).map(|s| s.layer).collect();
                board.stackup().via_stub(board.padstack(v.padstack).layers(), used)
            })
            .max()
            .unwrap_or(0)
    }

    /// `true` if two of the path's vias (not at one point: a via reused) drill overlapping
    /// dielectrics closer than `min_hole_to_hole` between walls, the rule DRC applies
    /// (`Board::hole_conflicts`). One connection is not negotiated against itself, so its
    /// own vias are checked here.
    pub fn hole_clash(&self, board: &Board) -> bool {
        self.clashing_vias(board).is_some()
    }

    /// The first two vias (indices, in path order) that clash as [`Path::hole_clash`] says.
    fn clashing_vias(&self, board: &Board) -> Option<(usize, usize)> {
        let gap = board.rules.limits.min_hole_to_hole;
        let info = |v: &ViaAt| {
            let ps = board.padstack(v.padstack);
            (v.at, ps.drill.unwrap_or(0), ps.layers())
        };
        let vias: Vec<_> = self.vias.iter().map(info).collect();
        for (i, &(p, dp, lp)) in vias.iter().enumerate() {
            for (j, &(q, dq, lq)) in vias.iter().enumerate().skip(i + 1) {
                let (a0, a1, b0, b1) = (lp.first(), lp.last(), lq.first(), lq.last());
                let overlap =
                    matches!((a0, a1, b0, b1), (Some(a0), Some(a1), Some(b0), Some(b1)) if a0.max(b0) < a1.min(b1));
                let need = (dp / 2 + dq / 2 + gap) as i128;
                if dp > 0 && dq > 0 && p != q && overlap && (q - p).norm2() < need * need {
                    return Some((i, j));
                }
            }
        }
        None
    }

    /// Merges vias of the path that clash hole-to-hole where one via can do both jobs: two
    /// vias of one padstack linked by the path's own copper on one layer (a breakout that
    /// drops to a layer, then a ribbon that hops straight on). The second via goes and the
    /// link moves to the layer the second via led to. `None` if a clash remains that cannot
    /// be merged so (other padstacks, no single link, the moved link would not clear).
    pub fn merge_clashing_vias(mut self, env: &Env<'_>, net: NetId) -> Option<Path> {
        let board = env.board;
        while let Some((i, j)) = self.clashing_vias(board) {
            let (a, b) = (self.vias[i], self.vias[j]);
            if a.padstack != b.padstack {
                return None;
            }
            let span = board.padstack(a.padstack).layers();
            let layers_at = |segs: &[Seg], p: Point| -> LayerSet {
                segs.iter().filter(|s| s.a == p || s.b == p).map(|s| s.layer).collect()
            };
            let (la, lb) = (layers_at(&self.segs, a.at), layers_at(&self.segs, b.at));
            // The link: the path's segments on one layer joining the two vias.
            let link = la.iter().filter(|m| lb.contains(*m)).find_map(|m| {
                let mut reached = vec![a.at];
                let mut used: Vec<usize> = Vec::new();
                let mut grew = true;
                while grew && !reached.contains(&b.at) {
                    grew = false;
                    for (k, s) in self.segs.iter().enumerate() {
                        if s.layer != m || used.contains(&k) {
                            continue;
                        }
                        let (ra, rb) = (reached.contains(&s.a), reached.contains(&s.b));
                        if ra != rb {
                            reached.push(if ra { s.b } else { s.a });
                            used.push(k);
                            grew = true;
                        }
                    }
                }
                reached.contains(&b.at).then_some((m, used))
            });
            let (m, used) = link?;
            // The layer the second via leads on to.
            let mut after = lb.iter().filter(|&l| l != m);
            let (Some(t), None) = (after.next(), after.next()) else {
                return None;
            };
            if !span.contains(t) {
                return None;
            }
            for &k in &used {
                let s = self.segs[k];
                let (w, _) = env.seg_eval(net, t, s.a, s.b, 0)?;
                self.segs[k] = Seg { layer: t, width: w, ..s };
            }
            self.vias.remove(j);
        }
        Some(self)
    }
}

/// Search tunables (copied from the router options).
#[derive(Clone, Copy, Debug)]
pub(crate) struct Tune {
    pub via_cost: f64,
    pub stitch_penalty: f64,
    pub weight: f64,
    /// Search budget in expansions, already scaled by `lattice_scale`.
    pub budget: usize,
    /// Expansion budgets were tuned on a 0.2 mm lattice: a finer lattice multiplies them
    /// by (0.2 mm / pitch)² (at least 1), so a search reaches as far in millimetres.
    pub lattice_scale: usize,
    /// Coupled ribbons may change layer mid-route through pair vias.
    pub pair_vias: bool,
    pub landing_radius: i64,
    /// Output grid (nm): computed off-lattice geometry is rounded to multiples of it.
    pub snap: Coord,
    /// Scale of the present-overlap term for this job (< 1 gives it priority).
    pub pf_scale: f64,
    /// Vias pay for plane voids they merge with (`Env::antipad_crowding`, where the board
    /// allows it); off for the second chance of connections given up.
    pub antipad_price: bool,
    /// Ground vias pay for sites a supply pour's edge would wrap (`Env::wraps_pour`).
    pub wrap_vias: bool,
    /// What a ribbon search pays, per length, for copper that will count as uncoupled
    /// (`drc::uncoupled_length`): its breakouts, its turns and its pair vias (0: nothing
    /// beyond their length). See [`crate::pair_limits`].
    pub uncoupled_price: f64,
}

/// Price of each other-net hole a via's plane void would merge with, in vias.
/// Extra via cost (× `via_cost`) where a neck-down clearance is tighter than the hole
/// clearance allows next to a via (`Env::hole_binds`).
pub(crate) const HOLE_NECK_COST: f64 = 2.0;

pub(crate) const ANTIPAD_COST: f64 = 1.0;
/// Extra cost (× `via_cost`) of a ground via inside, or within its radius plus
/// `drc::POUR_EDGE_MARGIN` of, another net's zone outline (`Env::wraps_pour`).
pub(crate) const POUR_WRAP_COST: f64 = 3.0;
/// Largest pad half-width looked for around a via (nm) by the antipad price.
const MAX_ANTIPAD_PAD: Coord = 1_500_000;

/// Everything a search needs, shared across searches.
/// Copper a search keeps clear of: (layer, shape, drill of a via pad centred on the
/// shape), so the search also keeps `min_hole_clearance` from the hole.
pub(crate) type Avoid = (LayerId, Shape, Option<Coord>);

pub(crate) struct Env<'a> {
    pub board: &'a Board,
    pub grid: &'a Grid,
    pub soft: &'a SoftIndex,
    pub cong: &'a Congestion,
    pub tune: Tune,
    /// Routable layers.
    pub layers: Vec<LayerId>,
    /// Relative delay per routable layer (≥ 1).
    pub delay: Vec<f64>,
    pub bias: Vec<Bias>,
    /// Extra tentative copper not (yet) in the soft index (e.g. the other leg of a pair).
    pub extra: Vec<SoftItem>,
    /// Restricts the search to lattice nodes inside this rectangle (pair breakouts).
    pub bounds: Option<Rect>,
    /// Same-net copper this search must keep `avoid_gap` from (earlier legs of a detour).
    pub avoid: Vec<Avoid>,
    pub avoid_gap: Coord,
    /// Per-layer overrides of `avoid_gap` (e.g. a pair's clearance, which follows the
    /// layer's diff-pair gap).
    pub avoid_gaps: Vec<(LayerId, Coord)>,
    /// Leave and enter long pads through their exits (`Access::exits`) even where a node
    /// reaches the pad directly: pair breakouts from side-by-side long pads, where a
    /// landing along a pad's edge leaves the partner no room.
    pub prefer_exits: bool,
    /// `avoid` is another net's copper (a pair partner's), so a new via's drill keeps the
    /// hole clearance from it too; detours avoid their own net's earlier legs, which a
    /// drill may come close to.
    pub avoid_other_net: bool,
    /// A finished coupled candidate is refused if its legs clash with each other
    /// (`pair::legs_clash`); set where nothing negotiates afterwards.
    pub strict_legs: bool,
    /// Heading the route arrives with at a start point lying on a lattice node, so the first
    /// move turns by at most 90° from it (a detour leg continuing the previous one).
    pub start_dir: Option<usize>,
    /// Pin-entry neck-down zones (centre, radius, width): see `access::pin_necks`.
    pub pin_necks: Vec<(Point, Coord, Coord)>,
    /// Whether pair jobs try coupled ribbons (false: straight to the uncoupled fallback).
    pub ribbons: bool,
    /// Coarse masks for search guides, cached for the routing run (see `guide`).
    pub masks: Option<&'a crate::guide::Masks>,
    /// Pair jobs: the layer the last coupled route used, and layers whose ribbon failed
    /// in earlier passes.
    pub ribbon_memory: (Option<LayerId>, LayerSet),
    /// Pair jobs: breakouts verified in earlier searches of this job (see
    /// [`crate::pair::BreakoutCache`]).
    pub breakouts: Option<&'a crate::pair::BreakoutCache>,
    /// Per job (soft-index connection): whether it routes a differential pair.
    pub pair_jobs: Option<&'a [bool]>,
    /// The pair being routed searches under its length window's maximum first.
    pub length_cap: bool,
    /// Route at the class's narrow width (`NetClass::narrow_width`): the connection did not
    /// fit at its full width.
    pub narrow: bool,
    /// Vias this connection already has before this search (earlier legs of a detour):
    /// they count against the class's `max_vias`.
    pub vias_spent: u32,
    /// Ignore the class's `max_vias` (a connection that cannot be routed within it).
    pub via_limit_off: bool,
    /// Vias this connection may still use under its net's via budget
    /// (`router_core::drc::layout::via_budget`, less the vias the net's other copper
    /// holds). Soft: a path over it is searched again with dearer vias (see
    /// [`route_search`]).
    pub via_budget: Option<u32>,
    /// A path still over `via_budget` at the steeper via price is searched again within
    /// it (the cleanup reroute's stricter budget).
    pub via_budget_cap: bool,
    /// Multiplier of the ribbon search budget (the coupling recovery pass searches longer).
    pub ribbon_boost: usize,
    /// Connections at least this long (straight line) use a guide heuristic when `masks`
    /// is set (0: every connection, e.g. a retry after an exhausted search).
    pub guide_span: Coord,
    /// Gaps in the reference planes, for connections that need a continuous return path
    /// (pairs, match groups, impedance-controlled classes): moves over a gap cost more.
    pub refmap: Option<&'a router_core::reference::ReferenceMap>,
    /// Soft preferences: what a move costs beyond length, congestion and reference
    /// plane (see [`crate::prefs`]).
    pub prefs: Preferences<'a>,
    /// Plane layers (`Plane` / `Mixed`) and their nets, for the antipad price of vias;
    /// empty on boards with match groups or length windows.
    planes: Vec<(LayerId, Option<NetId>, Coord)>,
    /// Outlines of the zones of nets other than ground, on any layer (one per distinct
    /// outline), with their boxes: where a ground via's site makes a supply pour's edge
    /// wrap round it (`Env::wraps_pour`); empty unless `Tune::wrap_vias`.
    wrap_zones: std::sync::Arc<Vec<(&'a router_core::Polygon, Rect)>>,
}

impl<'a> Env<'a> {
    pub fn new(board: &'a Board, grid: &'a Grid, soft: &'a SoftIndex, cong: &'a Congestion, tune: Tune) -> Self {
        let st = board.stackup();
        let layers: Vec<LayerId> = st.routable().iter().collect();
        let ps: Vec<f64> = layers.iter().map(|&l| st.layer(l).ps_per_mm()).collect();
        let fastest = ps.iter().copied().fold(f64::INFINITY, f64::min);
        let delay = ps.iter().map(|p| p / fastest).collect();
        // Outer layers unbiased; inner routing layers alternate H / V.
        let mut k = 0;
        let bias = layers
            .iter()
            .map(|&l| {
                if l == st.top() || l == st.bottom() {
                    Bias::None
                } else {
                    k += 1;
                    if k % 2 == 1 { Bias::Horizontal } else { Bias::Vertical }
                }
            })
            .collect();
        // Off on boards with match groups or length windows: moving vias off crowded
        // antipads reshuffles the routes the delay stage, tuner and length repair balance
        // (a DDR address group lost its window, a USB board two connections).
        // Preferences that reshuffle routes stay off where the delay stage, tuner and
        // length repair balance them.
        let quiet = board.match_groups.is_empty() && board.length_windows.is_empty();
        let prefs = Preferences::new(board, &layers, quiet);
        let planes = st
            .ids()
            .filter(|_| board.rules.limits.antipad_price.unwrap_or(quiet) && tune.antipad_price)
            .filter(|&l| st.layer(l).kind != router_core::layer::LayerKind::Signal)
            .map(|l| {
                // Zones on the layer may void wider than the class clearance (their own
                // clearance, `Board::plane_void`): the price takes the layer's largest.
                let zone = board.zones().filter(|(_, z)| z.layer == l).filter_map(|(_, z)| z.clearance).max();
                (l, st.layer(l).plane_net.as_deref().and_then(|n| board.net_by_name(n)), zone.unwrap_or(0))
            })
            .collect();
        let wrap_zones = if tune.wrap_vias { router_core::drc::layout::wrap_outlines(board) } else { Vec::new() };
        Env {
            board,
            grid,
            soft,
            cong,
            tune,
            layers,
            delay,
            bias,
            extra: Vec::new(),
            bounds: None,
            avoid: Vec::new(),
            avoid_gap: 0,
            avoid_gaps: Vec::new(),
            prefer_exits: false,
            avoid_other_net: false,
            strict_legs: false,
            start_dir: None,
            pin_necks: Vec::new(),
            ribbons: true,
            masks: None,
            ribbon_memory: (None, LayerSet::EMPTY),
            breakouts: None,
            pair_jobs: None,
            length_cap: false,
            narrow: false,
            vias_spent: 0,
            via_limit_off: false,
            via_budget: None,
            via_budget_cap: false,
            ribbon_boost: 1,
            guide_span: GUIDE_MIN_SPAN,
            refmap: None,
            prefs,
            planes,
            wrap_zones: std::sync::Arc::new(wrap_zones),
        }
    }

    /// The same environment plus extra tentative copper.
    pub fn with_extra(&self, extra: Vec<SoftItem>) -> Env<'a> {
        Env {
            board: self.board,
            grid: self.grid,
            soft: self.soft,
            cong: self.cong,
            tune: self.tune,
            layers: self.layers.clone(),
            delay: self.delay.clone(),
            bias: self.bias.clone(),
            extra,
            bounds: self.bounds,
            avoid: self.avoid.clone(),
            avoid_gap: self.avoid_gap,
            avoid_gaps: self.avoid_gaps.clone(),
            prefer_exits: self.prefer_exits,
            avoid_other_net: self.avoid_other_net,
            strict_legs: self.strict_legs,
            start_dir: self.start_dir,
            pin_necks: self.pin_necks.clone(),
            ribbons: self.ribbons,
            masks: self.masks,
            ribbon_memory: self.ribbon_memory,
            breakouts: self.breakouts,
            pair_jobs: self.pair_jobs,
            length_cap: self.length_cap,
            narrow: self.narrow,
            vias_spent: self.vias_spent,
            via_limit_off: self.via_limit_off,
            via_budget: self.via_budget,
            via_budget_cap: self.via_budget_cap,
            ribbon_boost: self.ribbon_boost,
            guide_span: self.guide_span,
            refmap: self.refmap,
            prefs: self.prefs.clone(),
            planes: self.planes.clone(),
            wrap_zones: self.wrap_zones.clone(),
        }
    }

    /// `true` when a via of padstack `ps` at `p` of ground net `net` sits inside another
    /// net's zone outline (any layer: the board checker reads every via against every
    /// layer's pours) or within its pad radius plus `drc::POUR_EDGE_MARGIN` of one: the
    /// supply pour's edge would wrap round it (`drc` `PourEdgeWrap`).
    pub(crate) fn wraps_pour(&self, net: NetId, ps: PadstackId, p: Point) -> bool {
        use router_core::drc::layout;
        !self.wrap_zones.is_empty()
            && self.board.net(net).kind == NetKind::Ground
            && layout::wraps_outline(&self.wrap_zones, p, layout::padstack_radius(self.board, ps))
    }

    /// `true` if `shape` on `layer` keeps the avoid gap from the avoided same-net copper.
    /// `true` when a via of padstack `ps` at `p` sits where a neck-down clearance plus its
    /// annular ring is less than `min_hole_clearance` on some layer of its span.
    pub(crate) fn hole_binds(&self, ps: PadstackId, p: Point) -> bool {
        let b = self.board;
        let hc = b.rules.limits.min_hole_clearance;
        let pad = b.padstack(ps);
        let Some(drill) = pad.drill.filter(|_| hc > 0) else { return false };
        if !b.in_neckdown_region(p) {
            return false;
        }
        pad.shapes.iter().any(|(l, s)| {
            let ring = s.bbox().width().min(s.bbox().height()) / 2 - drill / 2;
            b.neck_clearance(*l, p, p).is_some_and(|c| c + ring < hc)
        })
    }

    pub(crate) fn avoid_ok(&self, shape: &Shape, layer: LayerId) -> bool {
        let gap = self.avoid_gaps.iter().find(|(l, _)| *l == layer).map_or(self.avoid_gap, |&(_, g)| g);
        let hc = self.board.rules.limits.min_hole_clearance;
        self.avoid.iter().all(|(l, s, drill)| {
            *l != layer
                || (shape.clearance_ok(s, gap)
                    && drill.is_none_or(|d| {
                        hc <= 0 || shape.clearance_ok(&Shape::circle(crate::soft::shape_anchor(s), d / 2), hc)
                    }))
        })
    }

    /// `true` if a drill of diameter `d` at `p` keeps `min_hole_clearance` from the avoided
    /// copper on `layer` when that is another net's (a new via's own hole, as DRC
    /// `HoleClearance` judges it).
    pub(crate) fn avoid_hole_ok(&self, p: Point, d: Coord, layer: LayerId) -> bool {
        let hc = self.board.rules.limits.min_hole_clearance;
        if hc <= 0 || !self.avoid_other_net {
            return true;
        }
        let hole = Shape::circle(p, d / 2);
        self.avoid.iter().all(|(l, s, _)| *l != layer || hole.clearance_ok(s, hc))
    }

    /// Overlaps of `shape` with other nets' tentative copper (soft index + extra).
    pub fn overlaps(&self, shape: &Shape, layer: LayerId, net: NetId) -> usize {
        let mut n = self.soft.count(self.board, shape, layer, net);
        if !self.extra.is_empty() {
            let anchor = crate::soft::shape_anchor(shape);
            let hc = self.board.rules.limits.min_hole_clearance;
            for it in self.extra.iter().filter(|it| it.layer == layer && it.net != net) {
                let req = self.board.effective_clearance(layer, Some(net), Some(it.net), anchor, it.anchor());
                let hole = |d: Coord| hc > 0 && !shape.clearance_ok(&Shape::circle(it.anchor(), d / 2), hc);
                if !shape.clearance_ok(&it.shape, req) || it.drill.is_some_and(hole) {
                    n += 1;
                }
            }
        }
        n
    }

    pub fn layer_index(&self, l: LayerId) -> Option<usize> {
        self.layers.iter().position(|&x| x == l)
    }

    /// Track width for `net` on `layer` between `a` and `b` (neck-down inside courtyards).
    pub fn width(&self, net: NetId, layer: LayerId, a: Point, b: Point) -> Coord {
        let rules = &self.board.rules;
        let lim = rules.limits;
        let nc = rules.class(self.board.net(net).class);
        let class = if self.narrow {
            nc.narrow_width(self.board.stackup(), layer, &lim)
        } else {
            nc.rule(layer).trace_width.max(lim.min_trace_width)
        };
        let near = |p: Point, c: Point, r: Coord| (p - c).norm2() <= r as i128 * r as i128;
        let pin = self.pin_necks.iter().filter(|&&(c, r, _)| near(a, c, r) && near(b, c, r)).map(|n| n.2).min();
        let class = pin.map_or(class, |w| w.min(class));
        match self.board.neck_width_for(net, layer, a, b) {
            Some(w) => w.min(class),
            None => class,
        }
    }

    fn edge_ok(&self, p: Point, half: Coord, edge: Coord) -> bool {
        let clear = edge + half;
        edge_ok(self.board, p, clear)
    }

    /// `Some((width, overlaps))` if a track `a → b` clears all fixed copper and the edge.
    pub fn seg_eval(&self, net: NetId, layer: LayerId, a: Point, b: Point, extra: Coord) -> Option<(Coord, usize)> {
        let w = self.width(net, layer, a, b);
        let probe = w + extra;
        let edge = self.board.edge_clearance(layer);
        if !self.edge_ok(a, probe / 2, edge) || !self.edge_ok(b, probe / 2, edge) {
            return None;
        }
        let shape = Shape::track(a, b, probe);
        if self.board.has_conflict(&shape, layer, Some(net), ProbeKind::Track) || !self.avoid_ok(&shape, layer) {
            return None;
        }
        Some((w, self.overlaps(&shape, layer, net)))
    }

    /// Via padstack for `net`.
    pub fn via_padstack(&self, net: NetId) -> Option<PadstackId> {
        let rules = &self.board.rules;
        rules.class(self.board.net(net).class).via_padstack.or(rules.class(rules.default_class()).via_padstack)
    }

    /// `Some(overlaps)` if a via of `ps` at `p` clears all fixed copper.
    pub fn via_eval(&self, net: NetId, ps: PadstackId, p: Point) -> Option<usize> {
        let pad = self.board.padstack(ps);
        let r = pad.shapes.iter().map(|(_, s)| s.bbox().width() / 2).max().unwrap_or(0);
        if !self.edge_ok(p, r, self.board.edge_clearance_over(pad.layers())) {
            return None;
        }
        // Holes of any net (own-net vias included) keep their distance: a via on top of
        // or beside another one is a hole-to-hole violation, not free copper.
        if let Some(drill) = pad.drill {
            let span = pad.shapes.iter().fold(LayerSet::EMPTY, |mut s, (l, _)| {
                s.insert(*l);
                s
            });
            if !self.board.hole_conflicts(p, drill, span, None).is_empty() {
                return None;
            }
        }
        let mut soft = 0;
        for (l, s) in &pad.shapes {
            let shape = s.translated(p);
            if self.board.has_conflict(&shape, *l, Some(net), ProbeKind::Via) || !self.avoid_ok(&shape, *l) {
                return None;
            }
            soft += self.overlaps(&shape, *l, net);
            if let Some(d) = pad.drill {
                if !self.board.hole_copper_conflicts(p, d, *l, Some(net)).is_empty() || !self.avoid_hole_ok(p, d, *l) {
                    return None;
                }
                soft += self.soft.hole_clashes(self.board, p, d, *l, net).count();
                // Only copper the pad itself does not already overlap (counted above).
                soft += self
                    .soft
                    .hole_copper(self.board, p, d, *l, net)
                    .filter(|&(id, _)| !self.soft.conflicts(self.board, &shape, *l, net).any(|(c, _)| c == id))
                    .count();
            }
        }
        Some(soft)
    }

    /// `true` if a track already on the board (escapes, locked wiring) of a net other than
    /// `own` runs parallel to `a→b` on `layer`, overlapping it along its length, within
    /// `gap` edge to edge (`half`: half the new track's width).
    pub(crate) fn fixed_beside(
        &self,
        layer: LayerId,
        a: Point,
        b: Point,
        half: Coord,
        gap: Coord,
        own: [NetId; 2],
    ) -> bool {
        // Board tracks are at most a few mm wide: half of one is within a millimetre.
        let reach = gap + half + router_core::units::MM;
        let area =
            Rect::new(Point::new(a.x.min(b.x), a.y.min(b.y)), Point::new(a.x.max(b.x), a.y.max(b.y))).inflate(reach);
        self.board.query_rect(layer, area).any(|it| match it {
            router_core::ItemRef::Track(t) => {
                let t = self.board.track(t);
                !own.contains(&t.net) && crate::soft::beside(a, b, t.seg.a, t.seg.b, half + t.width / 2 + gap)
            }
            _ => false,
        })
    }

    /// `true` if `net` has no delay or impedance to keep: not a pair leg, match-group
    /// member or reference, nor of a class with an impedance target.
    pub fn delay_free(&self, net: NetId) -> bool {
        let b = self.board;
        let class = b.rules.class(b.net(net).class);
        b.diff_pair_of(net).is_none()
            && class.impedance.is_none()
            && class.diff_impedance.is_none()
            && !b.match_groups.iter().any(|g| g.nets.contains(&net) || g.reference == Some(net))
    }

    /// Holes of other nets whose clearance voids in a plane the via `ps` at `p` crosses
    /// would merge with its own or leave less than `min_trace_width` of plane between them
    /// (the rule `drc::antipad_webs` warns about): fixed copper and tentative vias. Nets
    /// the plane carries make no void.
    pub fn antipad_crowding(&self, net: NetId, ps: PadstackId, p: Point) -> usize {
        let b = self.board;
        let pad = b.padstack(ps);
        let web = b.rules.limits.min_trace_width;
        let max_antipad = b.padstacks().filter_map(|(_, p)| p.plane_clearance).max().unwrap_or(0);
        let mut n = 0;
        for &(l, plane, zone) in &self.planes {
            if plane == Some(net) {
                continue;
            }
            let Some(own) = pad
                .shapes
                .iter()
                .find(|(pl, _)| *pl == l)
                .map(|(_, s)| s.bbox().width() / 2)
                .or(pad.drill.map(|d| d / 2))
            else {
                continue;
            };
            let antipad = pad.plane_clearance.unwrap_or(0);
            let void = own + b.required_clearance(l, plane, Some(net)).max(zone).max(antipad);
            let reach = void + web + b.rules.max_clearance().max(zone).max(max_antipad) + MAX_ANTIPAD_PAD;
            let crowds = |q: Point, other: NetId, r: Coord, theirs: Coord| {
                if other == net || Some(other) == plane {
                    return false;
                }
                let need = (void + web + r + b.required_clearance(l, plane, Some(other)).max(zone).max(theirs)) as i128;
                (q - p).norm2() < need * need
            };
            for it in b.query_rect(l, Rect::from_center(p, reach, reach)) {
                let theirs = b.item_antipad(it);
                let (q, other, r) = match it {
                    router_core::ItemRef::Via(v) => {
                        let v = b.via(v);
                        (
                            v.position,
                            Some(v.net),
                            v.shape_on(l).map(|s| s.bbox().width() / 2).or(v.drill.map(|d| d / 2)),
                        )
                    }
                    router_core::ItemRef::Pad(id) => {
                        let pd = b.pad(id);
                        if pd.drill.is_none_or(|d| d == 0) {
                            continue;
                        }
                        (pd.position, pd.net, pd.shape_on(l).map(|s| s.bbox().width() / 2).or(pd.drill.map(|d| d / 2)))
                    }
                    _ => continue,
                };
                if let (Some(other), Some(r)) = (other, r) {
                    n += usize::from(crowds(q, other, r, theirs));
                }
            }
            // Tentative holes are the router's vias: their nets' class via padstacks.
            n += self
                .soft
                .holes_near(l, p, reach)
                .filter(|it| {
                    let theirs = b
                        .rules
                        .class(b.net(it.net).class)
                        .via_padstack
                        .and_then(|v| b.padstack(v).plane_clearance)
                        .unwrap_or(0);
                    crowds(it.anchor(), it.net, it.shape.bbox().width() / 2, theirs)
                })
                .count();
        }
        n
    }

    /// `true` if a GND via lies within `radius` of `p`.
    pub fn gnd_via_near(&self, p: Point, radius: Coord) -> bool {
        let b = self.board;
        let l = b.stackup().top();
        b.query_rect(l, Rect::from_center(p, radius, radius)).any(|it| match it {
            router_core::ItemRef::Via(v) => {
                let v = b.via(v);
                b.net(v.net).kind == NetKind::Ground && (v.position - p).norm2() <= radius as i128 * radius as i128
            }
            _ => false,
        })
    }

    /// Cost of a planar piece.
    pub fn move_cost(&self, li: usize, a: Point, b: Point, overlaps: usize, node: (i64, i64)) -> f64 {
        let len = (b - a).length();
        let bias = match (self.bias[li], dir_of(b - a)) {
            (Bias::Horizontal, Some(0 | 4)) | (Bias::Vertical, Some(2 | 6)) | (Bias::None, _) => 1.0,
            (_, Some(1 | 3 | 5 | 7)) => 1.15,
            _ => 1.5,
        };
        // Over a gap in the reference plane the return current detours: priced per length.
        let gap = self.refmap.map_or(0.0, |m| m.gap_length(self.layers[li], a, b));
        let reference = if len > 0.0 { 1.0 + REF_GAP_COST * gap / len } else { 1.0 };
        // Soft preferences (edge, sections, flex, decoupling, crosstalk, weave), then the
        // flat-priced ones (split-ground bridge crossings).
        let prefs = crate::prefs::factor(self, li, a, b);
        let cross = crate::prefs::surcharge(self, li, a, b, len);
        len * self.delay[li]
            * bias
            * reference
            * prefs
            * (1.0 + self.cong.hist(li, node.0, node.1))
            * (1.0 + self.cong.pf * self.tune.pf_scale * overlaps as f64)
            + cross
    }

    /// Cheapest valid dogleg from `a` to `b` on a layer: (points, cost, overlaps).
    pub fn landing(&self, net: NetId, li: usize, a: Point, b: Point) -> Option<(Vec<Point>, f64)> {
        let layer = self.layers[li];
        let node = self.grid.near(b, 0).first().copied().unwrap_or((0, 0));
        let mut best: Option<(Vec<Point>, f64)> = None;
        for poly in doglegs(a, b) {
            let mut cost = 0.0;
            let mut ok = true;
            for w in poly.windows(2) {
                match self.seg_eval(net, layer, w[0], w[1], 0) {
                    Some((_, ov)) => cost += self.move_cost(li, w[0], w[1], ov, node),
                    None => {
                        ok = false;
                        break;
                    }
                }
            }
            if ok && best.as_ref().is_none_or(|(_, c)| cost < *c) {
                best = Some((poly, cost));
            }
        }
        best
    }

    /// Ways from a long pad to the lattice through its exits (see `Access::exits`): a
    /// straight stub along the pad's axis to just past its end, then a dogleg to a node
    /// near there that does not turn back on the stub. Each as (node, points from the pad
    /// to the node, cost).
    pub fn exit_landings(&self, net: NetId, li: usize, s: &Access) -> Vec<((i64, i64), Vec<Point>, f64)> {
        let layer = self.layers[li];
        let snap = self.tune.snap.max(1);
        let mut out = Vec::new();
        for &(d, dist) in &s.exits {
            let (dx, dy) = DIRS[d];
            let step = if dx != 0 && dy != 0 { (dist as f64 / std::f64::consts::SQRT_2).ceil() as Coord } else { dist };
            let step = (step + snap - 1) / snap * snap;
            let e = s.point + Point::new(dx * step, dy * step);
            let Some((_, ov)) = self.seg_eval(net, layer, s.point, e, 0) else { continue };
            let stub = self.move_cost(li, s.point, e, ov, self.grid.nearest(e));
            for (i, j) in self.grid.near(e, self.tune.landing_radius) {
                let n = self.grid.pt(i, j);
                let (poly, c) = if n == e {
                    (vec![e], 0.0)
                } else {
                    match self.landing(net, li, e, n) {
                        Some(x) => x,
                        None => continue,
                    }
                };
                if poly.len() >= 2 && dir_of(poly[1] - poly[0]).is_none_or(|t| turn(d, t) > 2) {
                    continue;
                }
                let mut pts = vec![s.point];
                // A dogleg that goes straight on from the stub continues it.
                let straight = poly.len() >= 2 && dir_of(poly[1] - poly[0]) == Some(d);
                pts.extend(poly.into_iter().skip(usize::from(straight)));
                out.push(((i, j), pts, stub + c));
            }
        }
        out
    }
}

/// An `f64` priority with a total order (for the A* heaps).
#[derive(Clone, Copy, Debug)]
pub(crate) struct F(pub f64);
impl PartialEq for F {
    fn eq(&self, o: &Self) -> bool {
        self.0.total_cmp(&o.0).is_eq()
    }
}
impl Eq for F {}
impl PartialOrd for F {
    fn partial_cmp(&self, o: &Self) -> Option<std::cmp::Ordering> {
        Some(self.cmp(o))
    }
}
impl Ord for F {
    fn cmp(&self, o: &Self) -> std::cmp::Ordering {
        self.0.total_cmp(&o.0)
    }
}

/// Cleans a pair leg's joins before chamfering (the optimiser never reshapes pair nets):
/// two segments meeting at a point with no via that double back along one line become
/// one, and a corner sharper than 90° is cut by a chord between points on its two
/// segments (each turn then obtuse), as far out as is clear (up to 3 widths, under 45 % of
/// either segment, halved until clear, as `chamfer`). Leaves acute corners it cannot cut.
/// Phase matching finds the ribbon's tracks by the leg's polyline (`ribbon`): a ribbon
/// vertex is never removed, and a cut that shortens a ribbon segment along its own line
/// moves that vertex in `ribbon` too. With `curls`, a leg curling into a via (a hairpin
/// by DRC's measure at a run's via end) is cut short straight into it ([`shortcut_curls`]).
pub(crate) fn clean_joins(env: &Env<'_>, net: NetId, path: Path, ribbon: &mut [Point], curls: bool) -> Path {
    let board = env.board;
    let snap = env.tune.snap.max(1);
    let step = |v: Point| dir_of(v).map(|d| Point::new(DIRS[d].0, DIRS[d].1));
    // The octilinear direction within 0.5° of `v` (DRC's `AngleGrid` tolerance): offset
    // ribbon diagonals are a snap step off exact.
    let near_step = |v: Point| {
        if v == Point::ORIGIN {
            return None;
        }
        let deg = (v.y as f64).atan2(v.x as f64).to_degrees().rem_euclid(360.0);
        let k = (deg / 45.0).round();
        ((deg - k * 45.0).abs() <= router_core::drc::layout::ANGLE_TOLERANCE_DEG).then(|| {
            let (dx, dy) = DIRS.iter().copied().find(|&(x, y)| {
                let a = (y as f64).atan2(x as f64).to_degrees().rem_euclid(360.0);
                ((a - (k * 45.0).rem_euclid(360.0)).abs()) < 1.0
            })?;
            Some(Point::new(dx, dy))
        })?
    };
    let mut segs = path.segs;
    // A via whose copper on the path is all on one layer changes nothing (a drop and a
    // hop back merged into one): it goes, so the joins around it can be cleaned.
    let mut path_vias = path.vias;
    // (Only mid-path: a via at an end joins a terminal on another layer.)
    path_vias.retain(|v| {
        let layers: Vec<LayerId> = segs.iter().filter(|s| s.a == v.at || s.b == v.at).map(|s| s.layer).collect();
        layers.len() < 2 || layers.iter().any(|&l| l != layers[0])
    });
    let vias: Vec<Point> = path_vias.iter().map(|v| v.at).collect();
    let free = |pa: Point, pb: Point, layer: LayerId, width: Coord| {
        pa == pb || {
            let shape = Shape::track(pa, pb, width);
            !board.has_conflict(&shape, layer, Some(net), ProbeKind::Track)
                && env.avoid_ok(&shape, layer)
                && env.overlaps(&shape, layer, net) == 0
                && board.segment_edge_ok(pa, pb, board.edge_clearance(layer) + width / 2)
        }
    };
    // Loops: two segments of the path on one layer, with no via between them, crossing
    // (a breakout overshooting its ribbon's end and the ribbon running back across it, or
    // what a fold leaves). Both are cut at the crossing and the loop between goes; ribbon
    // vertices in it slide to the crossing (the leg keeps its vertex count). The copper
    // left is part of the old; a crossing off the snap grid (offset ribbon diagonals) is
    // rounded onto it, and then the two cut pieces must be clear. Run again after the
    // folds below.
    cut_loops(&mut segs, &vias, ribbon, snap, &free);
    // Off-grid links (a pair via's fan joined straight to a ribbon that turns at once):
    // the segment after the link is met with the segments before it, nearest first (up
    // to two back); the corner where their lines cross replaces the link and the
    // segments between, if it is not acute and the new copper is clear. Ribbon vertices
    // on what goes slide to the corner. Negotiation saw the old link, so this only runs
    // on settled routes.
    // Within 0.5° of 0/45/90° (as DRC's `AngleGrid`): offset ribbon diagonals are a
    // snap step off exact.
    let octilinear = |v: Point| {
        let deg = (v.y as f64).atan2(v.x as f64).to_degrees().rem_euclid(45.0);
        deg.min(45.0 - deg) <= router_core::drc::layout::ANGLE_TOLERANCE_DEG
    };
    let mut i = 1;
    while i + 1 < segs.len() {
        let link = segs[i];
        if link.a == link.b || octilinear(link.b - link.a) {
            i += 1;
            continue;
        }
        let next = segs[i + 1];
        let mut done = false;
        for k in (i.saturating_sub(2)..i).rev() {
            let prev = segs[k];
            let same = segs[k..=i + 1].iter().all(|s| s.layer == link.layer && s.width == link.width)
                && segs[k + 1..=i + 1].iter().all(|s| !vias.contains(&s.a));
            if !same {
                break;
            }
            let (u, v) = (prev.b - prev.a, next.b - next.a);
            if u == Point::ORIGIN || v == Point::ORIGIN || !octilinear(u) || !octilinear(v) {
                continue;
            }
            let den = u.cross(v);
            if den == 0 {
                continue;
            }
            let w = next.a - prev.a;
            let t = w.cross(v) as f64 / den as f64;
            let sn = w.cross(u) as f64 / den as f64;
            if t <= 0.0 || (k + 1 < i && t > 1.0) || sn >= 1.0 {
                continue;
            }
            let r = |x: f64| ((x / snap as f64).round() as Coord) * snap;
            let x = Point::new(prev.a.x + r(u.x as f64 * t), prev.a.y + r(u.y as f64 * t));
            if x == prev.a || x == next.b || (prev.a - x).dot(next.b - x) > 0 {
                continue;
            }
            if !free(prev.a, x, link.layer, link.width) || !free(x, next.b, link.layer, link.width) {
                continue;
            }
            let doomed: Vec<Point> = segs[k..=i].iter().map(|s| s.b).collect();
            for rv in ribbon.iter_mut().filter(|rv| doomed.contains(rv)) {
                *rv = x;
            }
            segs[k].b = x;
            segs[i + 1].a = x;
            segs.drain(k + 1..=i);
            i = k + 1;
            done = true;
            break;
        }
        if !done {
            i += 1;
        }
    }
    // Reversals: a→b then b→c back along the same line is a→c.
    let mut i = 0;
    while i + 1 < segs.len() {
        let (a, b) = (segs[i], segs[i + 1]);
        // Widths may differ (a breakout and its ribbon): what is left lies inside the
        // longer piece, which keeps its width.
        let joint = a.b == b.a && a.layer == b.layer && !vias.contains(&a.b);
        let (ua, ub) = (near_step(a.a - a.b), near_step(b.b - a.b));
        let longer = |a: &Seg, b: &Seg| {
            let len = |s: &Seg| (s.b - s.a).x.abs().max((s.b - s.a).y.abs());
            if len(b) > len(a) { b.width } else { a.width }
        };
        if joint && ua.is_some() && ua == ub && ribbon.contains(&a.b) {
            // At a ribbon vertex: a breakout overshooting the ribbon's end and coming back
            // along the ribbon's segment. The vertex slides back along that segment to the
            // breakout's far end; when the breakout is the longer of the two, the ribbon
            // segment is used up and the vertex lands on the next one (a zero-length ribbon
            // segment: the leg keeps its vertex count).
            let ribbon_seg = |s: &Seg| ribbon.contains(&s.a) && ribbon.contains(&s.b);
            let len = |s: &Seg| (s.b - s.a).x.abs().max((s.b - s.a).y.abs());
            let fold = match (ribbon_seg(&a), ribbon_seg(&b)) {
                (false, true) => Some(if len(&a) < len(&b) { a.a } else { b.b }),
                (true, false) => Some(if len(&b) < len(&a) { b.b } else { a.a }),
                _ => None,
            };
            if let Some(to) = fold {
                if let Some(v) = ribbon.iter_mut().find(|v| **v == a.b) {
                    *v = to;
                }
                segs[i].width = longer(&a, &b);
                segs[i].b = b.b;
                segs.remove(i + 1);
                i = i.saturating_sub(1);
                continue;
            }
            // Otherwise the plain fold below; the vertex goes where the path still is.
            let to = if a.a == b.b { a.a } else { b.b };
            for v in ribbon.iter_mut().filter(|v| **v == a.b) {
                *v = to;
            }
        }
        if joint && ua.is_some() && ua == ub {
            if a.a == b.b {
                segs.drain(i..i + 2);
            } else {
                segs[i].width = longer(&a, &b);
                segs[i].b = b.b;
                segs.remove(i + 1);
            }
            i = i.saturating_sub(1);
            continue;
        }
        i += 1;
    }
    // U-turns: an axis-aligned run, then (after one or two short segments) a run back the
    // other way beside it, at most four widths off its line (a leg overshooting its via
    // and turning back into it: near-overlapping copper, a hairpin). When the return run
    // reaches back past where the outgoing run starts, one 45° step from that start across
    // to the return run replaces the excursion, if it is clear and no corner turns acute.
    // Ribbon vertices on the excursion slide to the new corner (never removed).
    let mut i = 0;
    'uturn: while i + 2 < segs.len() {
        let k = segs[i];
        for j in i + 2..(i + 4).min(segs.len()) {
            let m = segs[j];
            let run = &segs[i..=j];
            let contiguous = run.windows(2).all(|w| w[0].b == w[1].a && w[0].layer == w[1].layer)
                && run.iter().all(|s| s.width == k.width)
                && run[..run.len() - 1].iter().all(|s| !vias.contains(&s.b));
            let (Some(d), Some(dm)) = (step(k.b - k.a), step(m.b - m.a)) else { continue };
            if d.x * d.y != 0 || dm != Point::new(-d.x, -d.y) {
                continue;
            }
            if !contiguous {
                continue;
            }
            // Offset of the return run's line from the outgoing run's, and the side.
            let w = m.a - k.a;
            let off = d.x * w.y - d.y * w.x; // cross(d, w): signed perpendicular distance
            let delta = off.abs();
            if delta == 0 || delta > 4 * k.width {
                continue;
            }
            let n = if off > 0 { Point::new(-d.y, d.x) } else { Point::new(d.y, -d.x) };
            // Where the return run ends, measured along d from the outgoing run's start.
            let along = |p: Point| (p - k.a).dot(d);
            let between: Coord = segs[i + 1..j].iter().map(|s| (s.b - s.a).x.abs().max((s.b - s.a).y.abs())).sum();
            if along(m.b) > -(delta as i128) || between > 2 * delta + 2 * k.width {
                continue;
            }
            let q = k.a + Point::new((n.x - d.x) * delta, (n.y - d.y) * delta);
            // Not acute where the step leaves the segment before the run.
            let before_ok = i.checked_sub(1).is_none_or(|p| {
                let s = segs[p];
                s.b != k.a || s.layer != k.layer || vias.contains(&k.a) || (s.a - k.a).dot(q - k.a) <= 0
            });
            if !before_ok || !free(k.a, q, k.layer, k.width) {
                continue;
            }
            // Ribbon vertices on the excursion slide to the new corner (zero-length ribbon
            // segments: the leg keeps its vertex count).
            let gone: Vec<Point> = segs[i..j].iter().map(|s| s.b).collect();
            for v in ribbon.iter_mut().filter(|v| gone.contains(v)) {
                *v = q;
            }
            segs[i] = Seg { layer: k.layer, a: k.a, b: q, width: k.width };
            segs[i + 1] = Seg { layer: k.layer, a: q, b: m.b, width: k.width };
            segs.drain(i + 2..=j);
            continue 'uturn;
        }
        i += 1;
    }
    cut_loops(&mut segs, &vias, ribbon, snap, &free);
    if curls {
        shortcut_curls(&mut segs, &vias, ribbon, snap, &free);
    }
    // Acute corners: a chord from b + ua·c to b + ub·c.
    let mut i = 0;
    while i + 1 < segs.len() {
        let (a, b) = (segs[i], segs[i + 1]);
        let corner = a.b;
        let (fa, fb) =
            (ribbon.contains(&a.a) && ribbon.contains(&corner), ribbon.contains(&corner) && ribbon.contains(&b.b));
        let joint = a.b == b.a && a.layer == b.layer && a.width == b.width && !vias.contains(&corner) && !(fa && fb);
        let square = |ua: Point, ub: Point| ua.x * ub.x + ua.y * ub.y == 0 && ua.x * ua.y == 0 && ub.x * ub.y == 0;
        if let (true, Some(ua), Some(ub)) = (joint, step(a.a - corner), step(b.b - corner))
            && (ua.x * ub.x + ua.y * ub.y > 0 || square(ua, ub))
            && ua != ub
        {
            let la = (a.a - corner).x.abs().max((a.a - corner).y.abs());
            let lb = (b.b - corner).x.abs().max((b.b - corner).y.abs());
            let clear = |pa: Point, pb: Point| {
                let shape = Shape::track(pa, pb, a.width);
                !board.has_conflict(&shape, a.layer, Some(net), ProbeKind::Track)
                    && env.avoid_ok(&shape, a.layer)
                    && env.overlaps(&shape, a.layer, net) == 0
                    && board.segment_edge_ok(pa, pb, board.edge_clearance(a.layer) + a.width / 2)
            };
            let mut c = (3 * a.width).min(la * 9 / 20).min(lb * 9 / 20) / snap * snap;
            let mut cut = false;
            while c >= (a.width / 2).max(snap) {
                let (pa, pb) = (corner + ua * c, corner + ub * c);
                if clear(pa, pb) {
                    if let Some(v) = ribbon.iter_mut().find(|v| **v == corner) {
                        *v = if fb { pb } else { pa };
                    }
                    segs[i].b = pa;
                    segs[i + 1].a = pb;
                    segs.insert(i + 1, Seg { layer: a.layer, a: pa, b: pb, width: a.width });
                    i += 1;
                    cut = true;
                    break;
                }
                c = c / 2 / snap * snap;
            }
            // Too short to cut: one straight segment from a's start to b's end, if neither
            // of its ends turns sharper than 90° into the segments beyond.
            // Only at 0/45/90°: no any-angle joins.
            if !cut && !square(ua, ub) && a.a != b.b && !ribbon.contains(&corner) && step(b.b - a.a).is_some() {
                let obtuse = |o: Option<&Seg>, at: Point, away: Point| {
                    o.is_none_or(|o| {
                        let joined = o.layer == a.layer && (o.a == at || o.b == at) && !vias.contains(&at);
                        let other = if o.a == at { o.b } else { o.a };
                        !joined || (other - at).dot(away - at) <= 0
                    })
                };
                let before = i.checked_sub(1).map(|k| &segs[k]);
                if obtuse(before, a.a, b.b) && obtuse(segs.get(i + 2), b.b, a.a) && clear(a.a, b.b) {
                    segs[i].b = b.b;
                    segs.remove(i + 1);
                    i = i.saturating_sub(1);
                    continue;
                }
            }
        }
        i += 1;
    }
    Path { segs, vias: path_vias }
}

/// The curl shortcut of [`clean_joins`]: a run of the path on one layer that ends at a
/// via (`vias`) and has a hairpin (`drc::layout::hairpins`, DRC's measure) is cut short
/// into that via: one of its segments is followed on its own line to a point X from which
/// one straight octilinear piece reaches the via, turning by exactly 45° at X (never 90°
/// or acute). The via stays where it is (so hole, stub and via-count limits hold), X is
/// on the snap grid, both pieces must be clear (`free`) and cross nothing of the run
/// before them, the tail must get shorter and the run's hairpins fewer. The segment
/// nearest the via that allows such a cut is used (the least copper changes), with its
/// shortest tail. Runs that start at a via are judged from that end. Ribbon vertices
/// on the copper that goes slide to X (never removed: the leg keeps its vertex count).
fn shortcut_curls(
    segs: &mut Vec<Seg>,
    vias: &[Point],
    ribbon: &mut [Point],
    snap: Coord,
    free: &dyn Fn(Point, Point, LayerId, Coord) -> bool,
) {
    let snap = snap.max(1);
    let mut lo = 0;
    // Each cut removes copper and shortens the run, so this ends; the cap is a guard.
    let mut cuts = 0;
    while lo < segs.len() && cuts < 16 {
        let mut hi = lo + 1;
        while hi < segs.len()
            && segs[hi].a == segs[hi - 1].b
            && segs[hi].layer == segs[lo].layer
            && !vias.contains(&segs[hi].a)
        {
            hi += 1;
        }
        let mut changed = false;
        for reversed in [false, true] {
            let mut run: Vec<Seg> = segs[lo..hi].to_vec();
            if reversed {
                run.reverse();
                for s in &mut run {
                    std::mem::swap(&mut s.a, &mut s.b);
                }
            }
            if let Some((new_run, x, gone)) = curl_cut(&run, vias, snap, free) {
                for v in ribbon.iter_mut().filter(|v| gone.contains(v)) {
                    *v = x;
                }
                let mut new_run = new_run;
                if reversed {
                    new_run.reverse();
                    for s in &mut new_run {
                        std::mem::swap(&mut s.a, &mut s.b);
                    }
                }
                let n = new_run.len();
                segs.splice(lo..hi, new_run);
                hi = lo + n;
                changed = true;
                cuts += 1;
                break;
            }
        }
        if !changed {
            lo = hi;
        }
    }
}

/// One cut of [`shortcut_curls`] on `run` (contiguous, one layer) at its last point: the
/// new run, X, and the vertices that went (inner vertices of the old tail).
fn curl_cut(
    run: &[Seg],
    vias: &[Point],
    snap: Coord,
    free: &dyn Fn(Point, Point, LayerId, Coord) -> bool,
) -> Option<(Vec<Seg>, Point, Vec<Point>)> {
    let last = *run.last()?;
    let stop = last.b;
    if run.len() < 2 || !vias.contains(&stop) {
        return None;
    }
    let pts = |r: &[Seg]| -> Vec<Point> { std::iter::once(r[0].a).chain(r.iter().map(|s| s.b)).collect() };
    let before = router_core::drc::layout::hairpins(&pts(run), |_| false).len();
    if before == 0 {
        return None;
    }
    let len = |a: Point, b: Point| a.dist(b);
    let crosses = |pa: Point, pb: Point, r: &[Seg]| {
        let s = router_core::Segment::new(pa, pb);
        r.iter().any(|o| o.a != o.b && s.intersects(&router_core::Segment::new(o.a, o.b)))
    };
    let mut best: Option<(f64, Vec<Seg>, Point, Vec<Point>)> = None;
    for t in (0..run.len() - 1).rev() {
        if best.is_some() {
            break;
        }
        let seg = run[t];
        let Some(du) = dir_of(seg.b - seg.a).map(|d| Point::new(DIRS[d].0, DIRS[d].1)) else { continue };
        let old_tail: f64 = run[t..].iter().map(|s| len(s.a, s.b)).sum();
        let w = stop - seg.a;
        for &(ex, ey) in &DIRS {
            let e = Point::new(ex, ey);
            let det = du.cross(e);
            // Exactly 45° at X: neither parallel nor square nor acute.
            if det == 0 || du.dot(e) <= 0 {
                continue;
            }
            let (tn, sn) = (w.cross(e), du.cross(w));
            if tn % det != 0 || sn % det != 0 {
                continue;
            }
            let (tau, sigma) = ((tn / det) as Coord, (sn / det) as Coord);
            if tau <= 0 || sigma <= 0 {
                continue;
            }
            let x = seg.a + du * tau;
            if x.x.rem_euclid(snap) != 0 || x.y.rem_euclid(snap) != 0 {
                continue;
            }
            let new_tail = len(seg.a, x) + len(x, stop);
            if new_tail >= old_tail || best.as_ref().is_some_and(|b| new_tail >= b.0) {
                continue;
            }
            // The run before seg t keeps its copper: the new pieces must not cross it.
            if (t > 0 && crosses(seg.a, x, &run[..t - 1])) || crosses(x, stop, &run[..t]) {
                continue;
            }
            let mut new_run: Vec<Seg> = run[..t].to_vec();
            new_run.push(Seg { b: x, ..seg });
            new_run.push(Seg { layer: last.layer, a: x, b: stop, width: last.width });
            if router_core::drc::layout::hairpins(&pts(&new_run), |_| false).len() >= before {
                continue;
            }
            if !free(seg.a, x, seg.layer, seg.width) || !free(x, stop, last.layer, last.width) {
                continue;
            }
            let gone: Vec<Point> = run[t..run.len() - 1].iter().map(|s| s.b).collect();
            best = Some((new_tail, new_run, x, gone));
        }
    }
    best.map(|(_, r, x, g)| (r, x, g))
}

/// The loop cut of [`clean_joins`]: cuts two crossing segments of one layer (no via
/// between) at their crossing and drops the loop between.
fn cut_loops(
    segs: &mut Vec<Seg>,
    vias: &[Point],
    ribbon: &mut [Point],
    snap: Coord,
    free: &dyn Fn(Point, Point, LayerId, Coord) -> bool,
) {
    'cut: loop {
        for i in 0..segs.len() {
            for j in i + 2..segs.len() {
                let (a, b) = (segs[i], segs[j]);
                if segs[i..=j].iter().any(|s| s.layer != a.layer) || segs[i + 1..=j].iter().any(|s| vias.contains(&s.a))
                {
                    break;
                }
                let (u, v) = (a.b - a.a, b.b - b.a);
                let den = u.cross(v);
                if den == 0 {
                    continue;
                }
                let (sa, sb) = (router_core::Segment::new(a.a, a.b), router_core::Segment::new(b.a, b.b));
                if !sa.intersects(&sb) {
                    continue;
                }
                let num = (b.a - a.a).cross(v);
                let (x, y) = (u.x as i128 * num, u.y as i128 * num);
                let exact = x % den == 0 && y % den == 0;
                let r = |q: i128| {
                    let f = q as f64 / den as f64;
                    ((f / snap as f64).round() as Coord) * snap
                };
                let at = if exact {
                    Point::new(a.a.x + (x / den) as Coord, a.a.y + (y / den) as Coord)
                } else {
                    Point::new(a.a.x + r(x), a.a.y + r(y))
                };
                if at == a.a || at == b.b {
                    continue;
                }
                if !exact && (!free(a.a, at, a.layer, a.width) || !free(at, b.b, b.layer, b.width)) {
                    continue;
                }
                let doomed: Vec<Point> = segs[i..j].iter().map(|s| s.b).collect();
                for rv in ribbon.iter_mut() {
                    if doomed.contains(rv) {
                        *rv = at;
                    }
                }
                segs[i].b = at;
                segs[j].a = at;
                segs.drain(i + 1..j);
                continue 'cut;
            }
        }
        break;
    }
}

/// Chamfers the path's 90° corners with 45° cuts, as the post-route optimiser would (up to
/// 3 widths, under 45 % of either segment, halved until clear of fixed copper, the avoid
/// list and other nets' tentative copper), so delays measured on the path (detours, pair
/// phase matching) are the ones it keeps after mitring.
pub(crate) fn chamfer(env: &Env<'_>, net: NetId, path: Path) -> Path {
    let board = env.board;
    let snap = env.tune.snap.max(1);
    let step = |v: Point| dir_of(v).map(|d| Point::new(DIRS[d].0, DIRS[d].1));
    let vias: Vec<Point> = path.vias.iter().map(|v| v.at).collect();
    let mut segs = path.segs;
    let mut i = 0;
    while i + 1 < segs.len() {
        let (a, b) = (segs[i], segs[i + 1]);
        let corner = a.b;
        let right = a.b == b.a && a.layer == b.layer && a.width == b.width && !vias.contains(&corner);
        if let (true, Some(ua), Some(ub)) = (right, step(a.a - corner), step(b.b - corner)) {
            if ua.x * ub.x + ua.y * ub.y == 0 {
                let la = (a.a - corner).x.abs().max((a.a - corner).y.abs());
                let lb = (b.b - corner).x.abs().max((b.b - corner).y.abs());
                let mut c = (3 * a.width).min(la * 9 / 20).min(lb * 9 / 20) / snap * snap;
                while c >= (a.width / 2).max(snap) {
                    let (pa, pb) = (corner + ua * c, corner + ub * c);
                    let shape = Shape::track(pa, pb, a.width);
                    let clear = !board.has_conflict(&shape, a.layer, Some(net), ProbeKind::Track)
                        && env.avoid_ok(&shape, a.layer)
                        && env.overlaps(&shape, a.layer, net) == 0
                        && crate::grid::edge_ok(board, pa, board.edge_clearance(a.layer) + a.width / 2);
                    if clear {
                        segs[i].b = pa;
                        segs[i + 1].a = pb;
                        segs.insert(i + 1, Seg { layer: a.layer, a: pa, b: pb, width: a.width });
                        i += 1;
                        break;
                    }
                    c = c / 2 / snap * snap;
                }
            }
        }
        i += 1;
    }
    Path { segs, vias: path.vias }
}

/// Connections at least this long (straight line) use a guide heuristic by default: never.
/// A guide overestimates near blocked cells, so it can trade path quality for speed; it is
/// switched on (`Env::guide_span = 0`) for jobs whose searches failed from both ends.
pub(crate) const GUIDE_MIN_SPAN: Coord = Coord::MAX;
/// Extra cost per unit length of a move over a gap in its reference plane (a crossing
/// costs as much as this many times its length elsewhere, plus one).
pub(crate) const REF_GAP_COST: f64 = 10.0;

/// Routes `net` from any of `src` to any of `dst`.
pub(crate) fn route(env: &Env<'_>, net: NetId, src: &[Access], dst: &[Access]) -> Option<Path> {
    route_with_cost(env, net, src, dst).map(|(p, _)| p)
}

/// [`route`], also returning the search cost of the path found (length weighted by layer
/// delay and direction bias, congestion and overlap terms, vias).
pub(crate) fn route_with_cost(env: &Env<'_>, net: NetId, src: &[Access], dst: &[Access]) -> Option<(Path, f64)> {
    route_search(env, net, src, dst).ok().filter(|(p, _)| !p.hole_clash(env.board))
}

/// Why a search found no path.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum NoRoute {
    /// The search budget ran out (the outcome depends on congestion, which orders the
    /// search).
    Budget,
    /// Every reachable state was expanded: no path exists whatever the congestion
    /// (congestion only prices moves; it never forbids one).
    Exhausted,
}

/// [`route_with_cost`], telling a budget stop from a proof that no path exists.
///
/// A class's `max_vias` is a hard limit. Counting vias multiplies the search states, so the
/// search runs without counting first and counts only when the path it found has too many
/// vias: wherever the limit does not bind, the result is the unlimited search's. The
/// net's via budget (`Env::via_budget`) is searched for the same way but is soft.
pub(crate) fn route_search(env: &Env<'_>, net: NetId, src: &[Access], dst: &[Access]) -> Result<(Path, f64), NoRoute> {
    let room = env
        .board
        .rules
        .class(env.board.net(net).class)
        .max_vias
        .filter(|_| !env.via_limit_off)
        .map(|m| m.saturating_sub(env.vias_spent).min(u8::MAX as u32) as u8);
    let mut space = Space::default();
    let first = search(env, net, src, dst, None, &mut space, false);
    let found = match (room, &first) {
        (Some(m), Ok((p, _))) if p.vias.len() > m as usize => search(env, net, src, dst, Some(m), &mut space, false),
        _ => first,
    };
    // The net's via budget is soft: a path over it is searched again with vias priced
    // `BUDGET_VIA_SCALE` times higher, kept if it has fewer; with `via_budget_cap`, one
    // still over it is searched again within it (and the class limit). Vias are never
    // saved by running across other nets' pours instead (a supply's pour cut in two is
    // worse than a via): the dearer search prices moves over them by the same scale
    // (`Preferences::budget_pours`), and a path that runs further over them than the
    // first (`over_pours`, past one sample of slack) is refused. The first path is kept
    // when nothing better is found.
    let Some(b) = env.via_budget.map(|b| b.min(u8::MAX as u32) as u8) else { return found };
    let over = |r: &Result<(Path, f64), NoRoute>| r.as_ref().is_ok_and(|(p, _)| p.vias.len() > b as usize);
    if !over(&found) {
        return found;
    }
    let pours =
        |r: &Result<(Path, f64), NoRoute>| r.as_ref().map_or(f64::INFINITY, |(p, _)| over_pours(env.board, net, p));
    let limit = pours(&found) + BUDGET_POUR_SLACK;
    let mut steep = env.with_extra(env.extra.clone());
    steep.tune.via_cost *= BUDGET_VIA_SCALE;
    let zones: Vec<Vec<&Zone>> = steep
        .layers
        .iter()
        .map(|&l| env.board.zones().map(|(_, z)| z).filter(|z| z.net != net && z.layer == l).collect())
        .collect();
    if zones.iter().any(|z| !z.is_empty()) {
        steep.prefs.budget_pours = Some((zones, BUDGET_VIA_SCALE));
    }
    let mut best = found;
    let vias = |r: &Result<(Path, f64), NoRoute>| r.as_ref().map_or(usize::MAX, |(p, _)| p.vias.len());
    let cheaper = search(&steep, net, src, dst, room, &mut space, true);
    if vias(&cheaper) < vias(&best) && pours(&cheaper) <= limit {
        best = cheaper;
    }
    if env.via_budget_cap && over(&best) {
        // Counting vias multiplies the states and the dearer vias weaken the heuristic:
        // the capped search gets a larger expansion budget, or it mostly runs out
        // (`NoRoute::Budget`) before it finds the way within the budget.
        let mut capped_env = steep.with_extra(steep.extra.clone());
        capped_env.tune.budget = capped_env.tune.budget.saturating_mul(CAPPED_BUDGET_SCALE);
        let capped = search(&capped_env, net, src, dst, Some(room.map_or(b, |m| m.min(b))), &mut space, true);
        tracing::trace!(
            target: "via_budget",
            net = %env.board.net(net).name,
            budget = b,
            found = vias(&best),
            capped = ?capped.as_ref().map(|(p, _)| p.vias.len()),
            pours_ok = pours(&capped) <= limit,
            "capped search"
        );
        if capped.is_ok() && pours(&capped) <= limit {
            best = capped;
        }
    }
    best
}

/// Length (nm) of `path` lying over zones of other nets, sampled every
/// [`POUR_SAMPLE`] along each segment.
fn over_pours(board: &Board, net: NetId, path: &Path) -> f64 {
    over_pours_of(board, net, path.segs.iter().map(|s| (s.layer, s.a, s.b)))
}

/// [`over_pours`] of segments (layer, a, b) of `net`.
pub(crate) fn over_pours_of(board: &Board, net: NetId, segs: impl Iterator<Item = (LayerId, Point, Point)>) -> f64 {
    let zones: Vec<_> = board.zones().map(|(_, z)| z).filter(|z| z.net != net).collect();
    if zones.is_empty() {
        return 0.0;
    }
    let mut over = 0.0;
    for (layer, a, b) in segs {
        let on: Vec<&Zone> = zones.iter().copied().filter(|z| z.layer == layer).collect();
        if !on.is_empty() {
            over += over_zones(&on, a, b).0;
        }
    }
    over
}

/// Length (nm) of the segment `a → b` lying inside one of `zones` (outline, not a
/// cut-out), sampled every [`POUR_SAMPLE`], and the segment's length.
pub(crate) fn over_zones(zones: &[&Zone], a: Point, b: Point) -> (f64, f64) {
    let d = b - a;
    let len = ((d.x as f64).powi(2) + (d.y as f64).powi(2)).sqrt();
    let n = ((len / POUR_SAMPLE as f64).ceil() as i64).max(1);
    let step = len / n as f64;
    let mut over = 0.0;
    for k in 0..n {
        let t = (k as f64 + 0.5) / n as f64;
        let p = Point::new(a.x + (d.x as f64 * t) as Coord, a.y + (d.y as f64 * t) as Coord);
        if zones
            .iter()
            .any(|z| z.outline.bbox().contains(p) && z.outline.contains(p) && !z.holes.iter().any(|h| h.contains(p)))
        {
            over += step;
        }
    }
    (over, len)
}

/// Sampling step of [`over_pours`].
const POUR_SAMPLE: Coord = 250_000;
/// Extra length over other nets' pours a path may take to keep its net's via budget:
/// one sample, so sampling a path laid differently over the same pours does not refuse it.
const BUDGET_POUR_SLACK: f64 = POUR_SAMPLE as f64;

/// Expansion budget of the search within a net's via budget (`Env::via_budget_cap`),
/// as a multiple of the connection's own (`Tune::budget`).
pub(crate) const CAPPED_BUDGET_SCALE: usize = 8;

/// How much more a via costs where a connection's path would exceed its net's via
/// budget (`Env::via_budget`).
pub(crate) const BUDGET_VIA_SCALE: f64 = 8.0;

/// One A* search; `via_room`: vias it may still place (`None`: unlimited, not counted).
/// `space` is what this connection's searches share (between the same `src` and `dst`, on
/// the same copper), `steep` whether `env` holds the dearer-via prices.
fn search(
    env: &Env<'_>,
    net: NetId,
    src: &[Access],
    dst: &[Access],
    via_room: Option<u8>,
    space: &mut Space,
    steep: bool,
) -> Result<(Path, f64), NoRoute> {
    let grid = env.grid;
    let r = env.tune.landing_radius;
    let via_ps = env.via_padstack(net);
    let stitch = env.board.rules.class(env.board.net(net).class).require_stitching_via_radius;
    // A via joining layers `a` and `b` must not leave a longer stub than the class allows.
    let max_stub = env.board.rules.class(env.board.net(net).class).max_via_stub;
    let stub_ok = |ps: PadstackId, a: LayerId, b: LayerId| {
        max_stub.is_none_or(|m| {
            let used: LayerSet = [a, b].into_iter().collect();
            env.board.stackup().via_stub(env.board.padstack(ps).layers(), used) <= m
        })
    };

    // Goal nodes: (node, layer) → target access indices.
    let mut goals: FxMap<(i64, i64, usize), Vec<usize>> = FxMap::default();
    // Goal nodes that reach a long pad through one of its exits: (node, layer) → the way
    // from the node into the pad and its cost. Only for a pad no node reaches directly.
    let mut exit_goals: FxMap<(i64, i64, usize), (Vec<Point>, f64)> = FxMap::default();
    for (k, t) in dst.iter().enumerate() {
        if t.area.is_some() {
            continue;
        }
        for l in t.layers.iter() {
            let Some(li) = env.layer_index(l) else { continue };
            let nodes = grid.node_at(t.point).map_or_else(|| grid.near(t.point, r), |n| vec![n]);
            let preferred = env.prefer_exits && !t.exits.is_empty();
            let direct = !preferred
                && (t.exits.is_empty()
                    || grid.node_at(t.point).is_some()
                    || nodes.iter().any(|&(i, j)| env.landing(net, li, grid.pt(i, j), t.point).is_some()));
            if !preferred {
                for (i, j) in nodes {
                    goals.entry((i, j, li)).or_default().push(k);
                }
            }
            if !direct {
                for (n, mut poly, c) in env.exit_landings(net, li, t) {
                    poly.reverse();
                    let e = exit_goals.entry((n.0, n.1, li)).or_insert((Vec::new(), f64::INFINITY));
                    if c < e.1 {
                        *e = (poly, c);
                    }
                }
            }
        }
    }
    // Copper areas the route may end in (zones on routable layers, plane fills via a via).
    let areas: Vec<(&crate::access::AreaTarget, Option<usize>)> = dst
        .iter()
        .filter_map(|t| t.area.as_deref())
        .filter(|a| !a.via_drop || via_ps.is_some())
        .map(|a| (a, env.layer_index(a.layer)))
        .collect();
    if goals.is_empty() && exit_goals.is_empty() && areas.is_empty() {
        return Err(NoRoute::Exhausted);
    }
    let targets: Vec<Point> = dst.iter().filter(|t| t.area.is_none()).map(|t| t.point).collect();
    let min_delay = env.delay.iter().copied().fold(f64::INFINITY, f64::min);
    // Long connections to points are guided around large obstacles and congested pin
    // fields (see `guide`); short ones keep the straight-line heuristic.
    let span = src.iter().flat_map(|s| targets.iter().map(move |&t| octile(s.point, t))).fold(f64::INFINITY, f64::min);
    let field = env.masks.filter(|_| areas.is_empty() && span >= env.guide_span as f64 && span.is_finite()).map(|m| {
        let radius = env.board.rules.class(env.board.net(net).class).rule(env.layers[0]).trace_width / 2;
        let seeds: Vec<(Point, f64)> = targets.iter().map(|&t| (t, 0.0)).collect();
        m.get_any(env.board, &env.layers, radius).field(&seeds, &m.scale_any())
    });
    let h = |p: Point| {
        if let Some(f) = &field {
            return f.at(p) * min_delay * env.tune.weight;
        }
        let to_points = targets.iter().map(|&t| octile(p, t)).fold(f64::INFINITY, f64::min);
        let to_areas = areas
            .iter()
            .map(|(a, _)| {
                let (dx, dy) = a.bound(p);
                octile(Point::ORIGIN, Point::new(dx, dy))
            })
            .fold(f64::INFINITY, f64::min);
        to_points.min(to_areas) * min_delay * env.tune.weight
    };

    // What the search space remembers (shared with this connection's other searches).
    space.price(steep);
    let nl = env.layers.len();
    let is_goal =
        |i: i64, j: i64| (0..nl).any(|li| goals.contains_key(&(i, j, li)) || exit_goals.contains_key(&(i, j, li)));
    let mut tree = Tree::default();
    let mut starts_by: FxMap<u32, Vec<Point>> = FxMap::default();
    let mut heap = BinaryHeap::new();
    let mut tick = 0u64;
    for s in src {
        for l in s.layers.iter() {
            let Some(li) = env.layer_index(l) else { continue };
            let preferred = env.prefer_exits && !s.exits.is_empty();
            let mut starts: Vec<((i64, i64), Vec<Point>, f64)> = match grid.node_at(s.point) {
                _ if preferred => Vec::new(),
                Some(n) => vec![(n, vec![s.point], 0.0)],
                None => grid
                    .near(s.point, r)
                    .into_iter()
                    .filter_map(|(i, j)| {
                        env.landing(net, li, s.point, grid.pt(i, j)).map(|(poly, c)| ((i, j), poly, c))
                    })
                    .collect(),
            };
            if starts.is_empty() {
                starts = env.exit_landings(net, li, s);
            }
            for ((i, j), poly, c) in starts {
                let dir = if poly.len() >= 2 {
                    dir_of(poly[poly.len() - 1] - poly[poly.len() - 2]).unwrap_or(8)
                } else {
                    env.start_dir.unwrap_or(8)
                };
                let n = space.node(grid, i, j, &h, &is_goal);
                let st = tree.state(n * nl + li, dir, 0);
                if tree.relax(st, c, NONE) {
                    starts_by.insert(st, poly);
                    tick += 1;
                    heap.push(Reverse((F(c + space.nodes[n].h), tick, st)));
                }
            }
        }
    }

    let pitch = grid.pitch as f64;
    let turn_pen = [0.0, 0.1 * pitch, 0.6 * pitch];
    // Layers a via joins from each layer: in its span, within the class's stub limit.
    let hops: Vec<Vec<usize>> = (0..nl)
        .map(|li| {
            let Some(ps) = via_ps else { return Vec::new() };
            let span = env.board.padstack(ps).layers();
            (0..nl)
                .filter(|&lj| lj != li && span.contains(env.layers[li]) && span.contains(env.layers[lj]))
                .filter(|&lj| stub_ok(ps, env.layers[li], env.layers[lj]))
                .collect()
        })
        .collect();
    let mut expanded = 0usize;
    // A plane drop priced above a plain via (`Env::wraps_pour`): kept while cheaper ones
    // may still be found, returned once every state left costs at least as much.
    let mut pending: Option<(Path, f64)> = None;
    while let Some(Reverse((_, _, st))) = heap.pop() {
        let gc = tree.g(st);
        if pending.as_ref().is_some_and(|(_, c)| *c <= gc) {
            return Ok(pending.take().expect("pending drop"));
        }
        // A state reached as cheaply with fewer vias was expanded already.
        if tree.dominated(st, gc) {
            continue;
        }
        if tree.expanded(st) {
            // Popped again at the cost it was expanded at: nothing new to do or find, but
            // it counts against the budget like any other.
            expanded += 1;
            if expanded > env.tune.budget {
                return pending.ok_or(NoRoute::Budget);
            }
            continue;
        }
        let (slot, dir, nv) = tree.place(st);
        let (n, li) = (slot / nl, slot % nl);
        let Node { i, j, at: here, goal, .. } = space.nodes[n];
        for &(a, ali) in &areas {
            if !a.contains(here) {
                continue;
            }
            if !a.via_drop && ali == Some(li) {
                return Ok((build(env, net, st, &tree, space, &starts_by, via_ps, vec![here]), gc));
            }
            if a.via_drop && via_room.is_none_or(|m| nv < m) {
                // A via here reaches the plane layer; it must clear everything else.
                if let Some(ps) = via_ps.filter(|&ps| stub_ok(ps, env.layers[li], a.layer)) {
                    let wraps = space.wraps(env, net, ps, n);
                    let c = gc + env.tune.via_cost * if wraps { 1.0 + POUR_WRAP_COST } else { 1.0 };
                    if pending.as_ref().is_none_or(|(_, pc)| c < *pc)
                        && matches!(space.site(env, net, ps, n), ViaSite::Free(0, _))
                    {
                        let mut path = build(env, net, st, &tree, space, &starts_by, via_ps, vec![here]);
                        path.vias.push(ViaAt { at: here, padstack: ps });
                        if !wraps {
                            return Ok((path, c));
                        }
                        pending = Some((path, c));
                    }
                }
            }
        }
        if goal {
            if let Some(ks) = goals.get(&(i, j, li)) {
                let mut best: Option<(Vec<Point>, f64)> = None;
                for &k in ks {
                    let t = dst[k].point;
                    let land = if t == here { Some((vec![here], 0.0)) } else { env.landing(net, li, here, t) };
                    if let Some((poly, c)) = land {
                        if best.as_ref().is_none_or(|(_, bc)| c < *bc) {
                            best = Some((poly, c));
                        }
                    }
                }
                if let Some((poly, c)) = best {
                    return Ok((build(env, net, st, &tree, space, &starts_by, via_ps, poly), gc + c));
                }
            }
            if let Some((poly, c)) = exit_goals.get(&(i, j, li)) {
                return Ok((build(env, net, st, &tree, space, &starts_by, via_ps, poly.clone()), gc + c));
            }
        }
        expanded += 1;
        if expanded > env.tune.budget {
            return pending.ok_or(NoRoute::Budget);
        }
        tree.close(st);
        // Planar moves.
        for d in 0..DIRS.len() {
            let tn = if dir < 8 { turn(dir, d) } else { 0 };
            if tn > 2 {
                continue;
            }
            let Some((to, cost)) = space.step(env, net, n, li, d, &h, &is_goal) else { continue };
            let ng = gc + cost + turn_pen[tn];
            let ns = tree.state(to * nl + li, d, nv);
            if tree.relax(ns, ng, st) {
                tick += 1;
                heap.push(Reverse((F(ng + space.nodes[to].h), tick, ns)));
            }
        }
        // Layer changes.
        if let Some(ps) = via_ps.filter(|_| via_room.is_none_or(|m| nv < m) && !hops[li].is_empty()) {
            let Some(cost) = space.via(env, net, ps, n, stitch) else { continue };
            for &lj in &hops[li] {
                let ns = tree.state(n * nl + lj, 8, if via_room.is_some() { nv + 1 } else { 0 });
                let ng = gc + cost;
                if tree.relax(ns, ng, st) {
                    tick += 1;
                    heap.push(Reverse((F(ng + space.nodes[n].h), tick, ns)));
                }
            }
        }
    }
    pending.ok_or(NoRoute::Exhausted)
}

/// No node, block or parent state.
const NONE: u32 = u32::MAX;
/// No node that way (off the lattice or the search's bounds).
const OUTSIDE: u32 = u32::MAX - 1;

/// A lattice node a connection's searches have come to.
#[derive(Clone, Copy)]
struct Node {
    i: i64,
    j: i64,
    at: Point,
    /// The heuristic from here.
    h: f64,
    /// Some layer of it is a goal node.
    goal: bool,
}

/// What a via at a node meets, whatever vias cost.
#[derive(Clone, Copy)]
enum ViaSite {
    Unknown,
    Blocked,
    /// Tentative copper it overlaps, and the antipads it crowds.
    Free(usize, usize),
}

/// What is remembered of the search space of one connection: everything here depends on
/// the board, the tentative copper and the connection only, so its searches
/// ([`route_search`]: plain, with dearer vias, within the via budget) share it. A search
/// comes to a node in up to 9 directions and at several via counts, and the dearer
/// searches go over the plain one's ground again; the clearance probes and prices of each
/// move are the bulk of a search's work.
///
/// Slot `n · layers + li` is node `n` on routable layer index `li`.
#[derive(Default)]
struct Space {
    index: FxMap<(i64, i64), u32>,
    nodes: Vec<Node>,
    /// Per node: its neighbours ([`NONE`]: not looked up yet).
    next: Vec<[u32; 8]>,
    vias: Vec<ViaSite>,
    /// Per node: `Env::wraps_pour`.
    wrap: Vec<Option<bool>>,
    /// Per slot and direction: overlaps of the move ([`UNSEEN`], [`BLOCKED`]).
    overlaps: Vec<[i32; 8]>,
    /// Per slot and direction: price of the move at the current prices (NaN: not priced).
    cost: Vec<[f64; 8]>,
    /// Per node: price of a via at the current prices (NaN: not priced).
    via_cost: Vec<f64>,
    /// The prices above are the dearer-via search's.
    steep: bool,
}

/// [`Space::overlaps`]: the move has not been probed.
const UNSEEN: i32 = -2;
/// [`Space::overlaps`]: fixed copper or the edge is in the way.
const BLOCKED: i32 = -1;

impl Space {
    /// Sets which prices moves and vias are remembered at (forgetting the others).
    fn price(&mut self, steep: bool) {
        if self.steep != steep {
            self.steep = steep;
            self.cost.fill([f64::NAN; 8]);
            self.via_cost.fill(f64::NAN);
        }
    }

    /// The node `(i, j)`, added if new.
    fn node(
        &mut self,
        grid: &Grid,
        i: i64,
        j: i64,
        h: &dyn Fn(Point) -> f64,
        is_goal: &dyn Fn(i64, i64) -> bool,
    ) -> usize {
        let new = self.nodes.len() as u32;
        let n = *self.index.entry((i, j)).or_insert(new);
        if n == new {
            let at = grid.pt(i, j);
            self.nodes.push(Node { i, j, at, h: h(at), goal: is_goal(i, j) });
            self.next.push([NONE; 8]);
            self.vias.push(ViaSite::Unknown);
            self.wrap.push(None);
            self.via_cost.push(f64::NAN);
        }
        n as usize
    }

    /// The move from node `n` in direction `d` on layer index `li`: the node it leads to
    /// and its price, turns not counted (`None`: blocked).
    #[allow(clippy::too_many_arguments)]
    fn step(
        &mut self,
        env: &Env<'_>,
        net: NetId,
        n: usize,
        li: usize,
        d: usize,
        h: &dyn Fn(Point) -> f64,
        is_goal: &dyn Fn(i64, i64) -> bool,
    ) -> Option<(usize, f64)> {
        let nl = env.layers.len();
        let slot = n * nl + li;
        if self.overlaps.len() <= slot {
            self.overlaps.resize(self.nodes.len() * nl, [UNSEEN; 8]);
            self.cost.resize(self.nodes.len() * nl, [f64::NAN; 8]);
        }
        let mut ov = self.overlaps[slot][d];
        if ov == BLOCKED {
            return None;
        }
        let cost = self.cost[slot][d];
        if !cost.is_nan() {
            return Some((self.next[n][d] as usize, cost));
        }
        let Node { i, j, at: here, .. } = self.nodes[n];
        let (ni, nj) = (i + DIRS[d].0, j + DIRS[d].1);
        if self.next[n][d] == NONE {
            let there = env.grid.pt(ni, nj);
            let inside = env.grid.contains(ni, nj) && env.bounds.is_none_or(|r| r.contains(there));
            self.next[n][d] = if inside { self.node(env.grid, ni, nj, h, is_goal) as u32 } else { OUTSIDE };
        }
        if self.next[n][d] == OUTSIDE {
            self.overlaps[slot][d] = BLOCKED;
            return None;
        }
        let there = env.grid.pt(ni, nj);
        if ov == UNSEEN {
            ov = env.seg_eval(net, env.layers[li], here, there, 0).map_or(BLOCKED, |(_, ov)| ov as i32);
            self.overlaps[slot][d] = ov;
            if ov == BLOCKED {
                return None;
            }
        }
        let cost = env.move_cost(li, here, there, ov as usize, (i, j));
        self.cost[slot][d] = cost;
        Some((self.next[n][d] as usize, cost))
    }

    /// `Env::wraps_pour` of a via of `ps` at node `n`.
    fn wraps(&mut self, env: &Env<'_>, net: NetId, ps: PadstackId, n: usize) -> bool {
        let at = self.nodes[n].at;
        *self.wrap[n].get_or_insert_with(|| env.wraps_pour(net, ps, at))
    }

    /// What a via of `ps` at node `n` meets.
    fn site(&mut self, env: &Env<'_>, net: NetId, ps: PadstackId, n: usize) -> ViaSite {
        if matches!(self.vias[n], ViaSite::Unknown) {
            let here = self.nodes[n].at;
            self.vias[n] = env.via_eval(net, ps, here).map_or(ViaSite::Blocked, |ov| {
                // Return-sensitive jobs (pairs, match groups, impedance classes) keep the
                // routes their delays were matched on.
                ViaSite::Free(ov, if env.delay_free(net) { env.antipad_crowding(net, ps, here) } else { 0 })
            });
        }
        self.vias[n]
    }

    /// The price of a via of `ps` (the net's) at node `n` (`None`: blocked); `stitch`: the
    /// class's stitching radius.
    fn via(&mut self, env: &Env<'_>, net: NetId, ps: PadstackId, n: usize, stitch: Option<Coord>) -> Option<f64> {
        let ViaSite::Free(ov, crowd) = self.site(env, net, ps, n) else { return None };
        if !self.via_cost[n].is_nan() {
            return Some(self.via_cost[n]);
        }
        let here = self.nodes[n].at;
        let span = env.board.padstack(ps).layers();
        let mut cost = env.tune.via_cost * (1.0 + env.cong.pf * env.tune.pf_scale * ov as f64);
        // A via whose plane void merges with another net's slots the plane: kept apart
        // where there is room (Bogatin, *SI/PI Simplified* pp 247–248).
        cost += env.tune.via_cost * ANTIPAD_COST * crowd as f64;
        // Where a neck-down clearance lets copper closer to a via pad than the hole
        // clearance lets it to the drill, a via costs its neighbours more room than
        // the copper rule shows: dropped outside such regions where possible.
        if env.hole_binds(ps, here) {
            cost += env.tune.via_cost * HOLE_NECK_COST;
        }
        // A ground via a supply pour's edge would wrap round (or that stands in the
        // pour): dropped outside the supply's zones where there is room.
        if self.wraps(env, net, ps, n) {
            cost += env.tune.via_cost * POUR_WRAP_COST;
        }
        // Every change is priced as if it changed return plane, also one that keeps a
        // plane (which needs no stitching via, and gets none: see `stitch`): pricing
        // only plane changes made layer hops cheap and the delay stage worse.
        if stitch.is_some_and(|rad| !env.gnd_via_near(here, rad)) {
            cost += env.tune.stitch_penalty;
        }
        // A via pad on a held pour where routed copper cut it before (`crate::held`).
        if let Some(g) = env.prefs.pour_guard
            && span.iter().any(|l| g.hits(l, here, here))
        {
            cost += env.tune.via_cost * crate::held::POUR_CUT_FACTOR;
        }
        // A via pad across a thermal spoke a pad cannot spare (`crate::thermals`).
        if let Some(g) = env.prefs.spokes {
            let own = env.prefs.own.as_ref().map_or(&[][..], |n| &n[..]);
            let stack = env.board.padstack(ps);
            let class = env.board.rules.class(env.board.rules.default_class());
            if span.iter().any(|l| {
                let r = stack.shape_on(l).map_or(0, |sh| sh.bbox().width() / 2);
                g.hits(l, here, here, r - class.rule(l).trace_width / 2, own)
            }) {
                cost += env.tune.via_cost * crate::thermals::SPOKE_FACTOR;
            }
        }
        self.via_cost[n] = cost;
        Some(cost)
    }
}

/// The states a search has reached at one slot of its [`Space`] with one via count: per
/// incoming direction (8: none) the cheapest cost found (NaN: not reached), the state it
/// came from ([`NONE`]: a start) and whether it was expanded at that cost.
struct Block {
    g: [f64; 9],
    parent: [u32; 9],
    slot: u32,
    /// The slot's block of another via count ([`NONE`]: no more).
    next: u32,
    expanded: u16,
    vias: u8,
}

/// The states of one search. A state is `9 · block + incoming direction`; its via count
/// stays 0 unless the search counts vias.
#[derive(Default)]
struct Tree {
    blocks: Vec<Block>,
    /// Per slot: its first block ([`NONE`]: not reached).
    heads: Vec<u32>,
}

impl Tree {
    /// The state of `slot` entered in direction `dir` after `vias` vias.
    fn state(&mut self, slot: usize, dir: usize, vias: u8) -> u32 {
        if self.heads.len() <= slot {
            self.heads.resize((slot + 1).max(2 * self.heads.len()), NONE);
        }
        let mut b = self.heads[slot];
        while b != NONE && self.blocks[b as usize].vias != vias {
            b = self.blocks[b as usize].next;
        }
        if b == NONE {
            b = self.blocks.len() as u32;
            let next = std::mem::replace(&mut self.heads[slot], b);
            self.blocks.push(Block { g: [f64::NAN; 9], parent: [NONE; 9], slot: slot as u32, next, expanded: 0, vias });
        }
        b * 9 + dir as u32
    }

    /// Reaches `st` from `from` at cost `g`; `false` if it was reached as cheaply before.
    fn relax(&mut self, st: u32, g: f64, from: u32) -> bool {
        let (b, d) = (&mut self.blocks[st as usize / 9], st as usize % 9);
        let better = b.g[d].is_nan() || g < b.g[d];
        if better {
            b.g[d] = g;
            b.parent[d] = from;
            b.expanded &= !(1 << d);
        }
        better
    }

    fn g(&self, st: u32) -> f64 {
        self.blocks[st as usize / 9].g[st as usize % 9]
    }

    fn expanded(&self, st: u32) -> bool {
        self.blocks[st as usize / 9].expanded & (1 << (st % 9)) != 0
    }

    /// Marks `st` expanded at its present cost.
    fn close(&mut self, st: u32) {
        self.blocks[st as usize / 9].expanded |= 1 << (st % 9);
    }

    /// (slot, incoming direction, vias) of `st`.
    fn place(&self, st: u32) -> (usize, usize, u8) {
        let b = &self.blocks[st as usize / 9];
        (b.slot as usize, st as usize % 9, b.vias)
    }

    /// `true` if the same slot was entered in `st`'s direction with fewer vias for at
    /// most `g`.
    fn dominated(&self, st: u32, g: f64) -> bool {
        let (d, at) = (st as usize % 9, &self.blocks[st as usize / 9]);
        if at.vias == 0 {
            return false;
        }
        let mut b = self.heads[at.slot as usize];
        while b != NONE {
            let o = &self.blocks[b as usize];
            if o.vias < at.vias && o.g[d] <= g {
                return true;
            }
            b = o.next;
        }
        false
    }
}

/// Reconstructs the path ending in state `last` followed by the landing `tail`; `starts`:
/// the way from the pad to each start state, `via_ps` the padstack layer changes take.
#[allow(clippy::too_many_arguments)]
fn build(
    env: &Env<'_>,
    net: NetId,
    last: u32,
    tree: &Tree,
    space: &Space,
    starts: &FxMap<u32, Vec<Point>>,
    via_ps: Option<PadstackId>,
    tail: Vec<Point>,
) -> Path {
    let nl = env.layers.len();
    // Walk back: collect (layer index, point) sequence with via markers.
    let mut rev: Vec<(usize, Point, Option<PadstackId>)> = Vec::new();
    let mut head: Vec<Point> = Vec::new();
    let mut cur = last;
    while cur != NONE {
        let (slot, dir, _) = tree.place(cur);
        let (n, li) = (slot / nl, slot % nl);
        let prev = tree.blocks[cur as usize / 9].parent[dir];
        let mut via = None;
        if prev == NONE {
            head = starts[&cur].clone();
        } else if tree.place(prev).0 % nl != li {
            via = via_ps;
        }
        rev.push((li, space.nodes[n].at, via));
        cur = prev;
    }
    rev.reverse();
    let start_li = rev.first().map_or(0, |x| x.0);
    let end_li = rev.last().map_or(0, |x| x.0);
    // Polyline per layer run.
    let mut runs: Vec<(usize, Vec<Point>)> = vec![(start_li, head.clone())];
    let mut vias = Vec::new();
    for &(li, p, via) in &rev {
        if let Some(ps) = via {
            vias.push(ViaAt { at: p, padstack: ps });
            runs.push((li, vec![p]));
            continue;
        }
        let run = runs.last_mut().expect("run");
        if run.1.last() != Some(&p) {
            run.1.push(p);
        }
    }
    {
        let run = runs.last_mut().expect("run");
        debug_assert_eq!(run.0, end_li);
        for &p in tail.iter().skip(1) {
            if run.1.last() != Some(&p) {
                run.1.push(p);
            }
        }
    }
    let mut segs = Vec::new();
    for (li, pts) in runs {
        let layer = env.layers[li];
        for w in pts.windows(2) {
            if w[0] != w[1] {
                segs.push(Seg { layer, a: w[0], b: w[1], width: env.width(net, layer, w[0], w[1]) });
            }
        }
    }
    Path { segs: merge(env, net, segs), vias }
}

/// Removes interior points of straight runs.
pub(crate) fn simplify(pts: &[Point]) -> Vec<Point> {
    let mut out: Vec<Point> = Vec::with_capacity(pts.len());
    for &p in pts {
        if out.last() == Some(&p) {
            continue;
        }
        if out.len() >= 2 {
            let (a, b) = (out[out.len() - 2], out[out.len() - 1]);
            if dir_of(b - a).is_some() && dir_of(b - a) == dir_of(p - b) {
                out.pop();
            }
        }
        out.push(p);
    }
    out
}

/// Joins consecutive collinear segments of equal width, but never across a neck-down
/// boundary: the merged segment must keep the width every piece was validated with, and
/// the clearance. Clearance is relaxed inside a neck-down courtyard by the segment's
/// midpoint (`Board::effective_clearance`), so a merged segment whose midpoint leaves the
/// courtyard would need more room than its pieces were checked for.
pub(crate) fn merge(env: &Env<'_>, net: NetId, segs: Vec<Seg>) -> Vec<Seg> {
    let neck = |a: Point, b: Point| env.board.in_neckdown_region(a.midpoint(b));
    let mut out: Vec<Seg> = Vec::with_capacity(segs.len());
    for s in segs {
        if let Some(last) = out.last_mut() {
            let collinear =
                last.b == s.a && dir_of(last.b - last.a).is_some() && dir_of(last.b - last.a) == dir_of(s.b - s.a);
            if collinear
                && last.layer == s.layer
                && last.width == s.width
                && env.width(net, s.layer, last.a, s.b) == s.width
                && neck(last.a, s.b) == neck(last.a, last.b)
                && neck(last.a, s.b) == neck(s.a, s.b)
            {
                last.b = s.b;
                continue;
            }
        }
        out.push(s);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::soft::SoftIndex;
    use router_core::fixtures::{self, BgaFixtureSpec};

    #[test]
    fn clean_joins_folds_reversals_and_cuts_acute_corners() {
        use router_core::{
            Polygon, Rect, Stackup,
            rules::{LayerRule, NetClass, Rules},
            units::{MM, UM},
        };
        let rules = Rules::new(NetClass::new("DEFAULT", LayerRule::new(100 * UM, 100 * UM)));
        let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(20 * MM, 20 * MM)));
        let mut b = Board::new("joins", Stackup::kicad_signal(2), rules, outline);
        let net = b.add_net("D_P", None).unwrap();
        let grid = Grid::aligned(b.outline().bbox(), 200 * UM, Point::ORIGIN);
        let soft = SoftIndex::new(b.stackup().len(), b.rules.max_clearance());
        let cong = Congestion::default();
        let env =
            Env::new(&b, &grid, &soft, &cong, crate::pathfinder::tune(&crate::pathfinder::RouteOptions::default()));
        let p = |x: f64, y: f64| Point::new((x * MM as f64) as Coord, (y * MM as f64) as Coord);
        let seg = |a: Point, c: Point| Seg { layer: LayerId(0), a, b: c, width: 100 * UM };
        // East, doubling back west part of the way, then up-left at 45° to the west run
        // (a 45° corner): the reversal folds and the corner is cut.
        let path = Path {
            segs: vec![seg(p(2.0, 5.0), p(8.0, 5.0)), seg(p(8.0, 5.0), p(6.0, 5.0)), seg(p(6.0, 5.0), p(9.0, 8.0))],
            vias: vec![],
        };
        let out = clean_joins(&env, net, path, &mut [], true);
        assert!(out.break_point().is_none(), "{:?}", out.segs);
        for w in out.segs.windows(2) {
            let (u, v) = (w[0].a - w[0].b, w[1].b - w[1].a);
            assert!(u.dot(v) <= 0, "acute join in {:?}", out.segs);
        }
        assert_eq!(out.segs.first().unwrap().a, p(2.0, 5.0));
        assert_eq!(out.segs.last().unwrap().b, p(9.0, 8.0));
        // A ribbon diagonal a snap step off exact, and a narrower breakout doubling back
        // along it: still a reversal (folded, the wider piece's width kept).
        let off = Point::new(100, 0);
        let path = Path {
            segs: vec![
                seg(p(2.0, 2.0), p(6.0, 6.0) + off),
                Seg { width: 80 * UM, ..seg(p(6.0, 6.0) + off, p(4.0, 4.0)) },
                Seg { width: 80 * UM, ..seg(p(4.0, 4.0), p(4.0, 2.0)) },
            ],
            vias: vec![],
        };
        let out = clean_joins(&env, net, path, &mut [], true);
        assert_eq!(out.segs.len(), 2, "{:?}", out.segs);
        assert_eq!((out.segs[0].b, out.segs[0].width), (p(4.0, 4.0), 100 * UM));
        // A leg coming in at 45°, running down past its via, turning back up beside
        // itself 0.2 mm over and into the via: one 45° step across replaces the U.
        let path = Path {
            segs: vec![
                seg(p(4.0, 4.0), p(5.0, 5.0)),
                seg(p(5.0, 5.0), p(5.0, 6.0)),
                seg(p(5.0, 6.0), p(5.2, 6.0)),
                seg(p(5.2, 6.0), p(5.2, 4.5)),
            ],
            vias: vec![],
        };
        let out = clean_joins(&env, net, path, &mut [], true);
        assert_eq!(out.segs.len(), 3, "{:?}", out.segs);
        assert_eq!(out.segs[1].a, p(5.0, 5.0));
        assert_eq!(out.segs[1].b, p(5.2, 4.8));
        assert_eq!(out.segs.last().unwrap().b, p(5.2, 4.5));
        for w in out.segs.windows(2) {
            assert!((w[0].a - w[0].b).dot(w[1].b - w[1].a) <= 0, "acute join in {:?}", out.segs);
        }
    }

    /// A leg curling into its via (a hairpin by DRC's measure) is cut short into it with a
    /// 45° turn; the ribbon keeps its vertex count (vertices on the curl slide to the cut);
    /// the same from a run that starts at the via; and nothing changes where the cut is
    /// not clear.
    #[test]
    fn clean_joins_cuts_a_curl_into_its_via() {
        use router_core::{
            Polygon, Rect, Stackup,
            board::{FixedState, Padstack},
            rules::{LayerRule, NetClass, Rules},
            units::{MM, UM},
        };
        let rules = Rules::new(NetClass::new("DEFAULT", LayerRule::new(100 * UM, 100 * UM)));
        let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(20 * MM, 20 * MM)));
        let mut b = Board::new("curl", Stackup::kicad_signal(2), rules, outline);
        let net = b.add_net("D_P", None).unwrap();
        let other = b.add_net("X", None).unwrap();
        let all = b.stackup().all();
        let ps = b.add_padstack(Padstack::through("v", all, Shape::circle(Point::ORIGIN, 150 * UM), 100 * UM));
        let p = |x: f64, y: f64| Point::new((x * 1e6).round() as Coord, (y * 1e6).round() as Coord);
        // A leg: the ribbon `rib`, then `tail` on the same layer into the via at its last
        // point, then a hop on the other layer. `reversed`: the same leg the other way.
        let leg = |rib: &[Point], tail: &[Point], reversed: bool| {
            let seg = |l: u8, a: Point, c: Point| Seg { layer: LayerId(l), a, b: c, width: 110 * UM };
            let pts: Vec<Point> = rib.iter().chain(tail).copied().collect();
            let via = *pts.last().unwrap();
            let mut segs: Vec<Seg> = pts.windows(2).map(|w| seg(0, w[0], w[1])).collect();
            segs.push(seg(1, via, via - Point::new(200 * UM, 200 * UM)));
            let mut ribbon = rib.to_vec();
            if reversed {
                segs = segs.iter().rev().map(|s| Seg { a: s.b, b: s.a, ..*s }).collect();
                ribbon.reverse();
            }
            (Path { segs, vias: vec![ViaAt { at: via, padstack: ps }] }, ribbon)
        };
        let top = |p: &Path| -> Vec<Point> {
            let on: Vec<&Seg> = p.segs.iter().filter(|s| s.layer == LayerId(0)).collect();
            std::iter::once(on[0].a).chain(on.iter().map(|s| s.b)).collect()
        };
        let clean = |b: &Board, path: &Path, ribbon: &[Point]| {
            let grid = Grid::aligned(b.outline().bbox(), 200 * UM, Point::ORIGIN);
            let soft = SoftIndex::new(b.stackup().len(), b.rules.max_clearance());
            let cong = Congestion::default();
            let env =
                Env::new(b, &grid, &soft, &cong, crate::pathfinder::tune(&crate::pathfinder::RouteOptions::default()));
            let mut ribbon = ribbon.to_vec();
            let out = clean_joins(&env, net, path.clone(), &mut ribbon, true);
            assert!(out.break_point().is_none(), "{:?}", out.segs);
            assert_eq!(out.vias, path.vias);
            (out, ribbon)
        };
        let joins_obtuse = |pts: &[Point]| pts.windows(3).all(|w| (w[0] - w[1]).dot(w[2] - w[1]) < 0);
        // West along the ribbon, SW, W, NW to its end, then a short east piece and north
        // into the via: 225° of turn within 0.4 mm. The NW segment runs on to X below the
        // via; the ribbon's last vertex slides there.
        let rib_a = [p(16.4, 10.5126), p(8.7534, 10.5126), p(8.3534, 10.1126), p(8.2466, 10.1126), p(8.1592, 10.2)];
        let tail_a = [p(8.2, 10.2), p(8.2, 10.4)];
        let (path, ribbon) = leg(&rib_a, &tail_a, false);
        assert!(!router_core::drc::layout::hairpins(&top(&path), |_| false).is_empty());
        let (out, ribbon) = clean(&b, &path, &ribbon);
        let x = p(8.2, 10.1592);
        assert_eq!(ribbon, [&rib_a[..4], &[x]].concat());
        assert_eq!(top(&out)[3..], [rib_a[3], x, tail_a[1]], "{:?}", out.segs);
        assert!(joins_obtuse(&top(&out)), "{:?}", out.segs);
        assert!(router_core::drc::layout::hairpins(&top(&out), |_| false).is_empty());
        // West, SW, then a breakout curling S, SE, E, NE into the via; judged from either
        // end: the SW ribbon segment runs on to above the via, and its two later vertices
        // slide there.
        let rib_b = [p(17.4, 9.2874), p(10.0466, 9.2874), p(8.3126, 7.5534), p(8.3126, 7.4466)];
        let tail_b = [p(8.4255, 7.3337), p(8.5337, 7.3337), p(8.6, 7.4)];
        let x = p(8.6, 7.8408);
        for reversed in [false, true] {
            let (path, ribbon) = leg(&rib_b, &tail_b, reversed);
            let (out, mut ribbon) = clean(&b, &path, &ribbon);
            let mut pts = top(&out);
            if reversed {
                pts.reverse();
                ribbon.reverse();
            }
            assert_eq!(ribbon, [rib_b[0], rib_b[1], x, x], "reversed {reversed}");
            assert_eq!(pts, [rib_b[0], rib_b[1], x, tail_b[2]], "reversed {reversed}: {:?}", out.segs);
        }
        // Another net's track just below the via: every cut ends there, none is clear.
        b.add_track(other, LayerId(0), p(7.6, 10.3), p(8.9, 10.3), 100 * UM, FixedState::UserFixed).unwrap();
        let (path, ribbon) = leg(&rib_a, &tail_a, false);
        let (out, after) = clean(&b, &path, &ribbon);
        assert_eq!(out.segs, path.segs);
        assert_eq!(after, ribbon);
    }

    /// The antipad price follows `[board] antipad_price` when it is set, and the board's
    /// match groups / length windows otherwise.
    #[test]
    fn antipad_price_follows_the_board_setting() {
        use router_core::board::MatchGroup;
        use router_core::layer::Layer;
        use router_core::{
            Polygon, Rect, Stackup,
            rules::{LayerRule, NetClass, Rules},
            units::{MM, UM},
        };
        let rules = Rules::new(NetClass::new("DEFAULT", LayerRule::new(100 * UM, 100 * UM)));
        let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(20 * MM, 20 * MM)));
        let st = Stackup::new(vec![Layer::signal("F.Cu"), Layer::plane("In1.Cu", Some("GND")), Layer::signal("B.Cu")]);
        let mut b = Board::new("antipad", st, rules, outline);
        let gnd = b.add_net("GND", None).unwrap();
        let grid = Grid::aligned(b.outline().bbox(), 200 * UM, Point::ORIGIN);
        let soft = SoftIndex::new(b.stackup().len(), b.rules.max_clearance());
        let cong = Congestion::default();
        let tune = crate::pathfinder::tune(&crate::pathfinder::RouteOptions::default());
        let priced = |b: &Board| !Env::new(b, &grid, &soft, &cong, tune).planes.is_empty();
        assert!(priced(&b));
        b.match_groups.push(MatchGroup {
            name: "G".into(),
            reference: None,
            nets: vec![gnd],
            tolerance_ps: 5.0,
            meander_gap_multiplier: 3.0,
            by_length: false,
        });
        assert!(!priced(&b));
        b.rules.limits.antipad_price = Some(true);
        assert!(priced(&b));
        b.match_groups.clear();
        b.rules.limits.antipad_price = Some(false);
        assert!(!priced(&b));
    }

    /// What one search remembers of its space never changes what the next one finds: dearer
    /// vias and a via limit give the same path and cost on ground gone over before as on
    /// fresh ground, and the limit holds.
    #[test]
    fn searches_that_share_their_space_find_the_same_paths() {
        let mut fx = fixtures::bga_ddr_fixture(&BgaFixtureSpec::default());
        // A wall on the top layer between the parts: every path has to dive under it.
        let (soc, bb) = (fx.board.component(fx.soc).courtyard.clone().expect("courtyard"), fx.board.outline().bbox());
        let gnd = fx.board.net_by_name("GND").expect("net");
        let pads = fx.board.net(fx.board.net_by_name("DDR_DQ0").expect("net")).pads.clone();
        let far = pads.iter().map(|&p| fx.board.pad(p).position.x).max().expect("pads");
        let x = (soc.bbox().max.x + far) / 2;
        let (lo, hi) = (Point::new(x, bb.min.y), Point::new(x, bb.max.y));
        fx.board.add_track(gnd, LayerId(0), lo, hi, 200_000, router_core::FixedState::UserFixed).expect("track");
        let b = &fx.board;
        let grid = Grid::aligned(b.outline().bbox(), 200 * router_core::units::UM, Point::ORIGIN);
        let soft = SoftIndex::new(b.stackup().len(), b.rules.max_clearance());
        let cong = Congestion::default();
        let env =
            Env::new(b, &grid, &soft, &cong, crate::pathfinder::tune(&crate::pathfinder::RouteOptions::default()));
        let mut steep = env.with_extra(Vec::new());
        steep.tune.via_cost *= BUDGET_VIA_SCALE;
        let (mut found, mut hops) = (0, 0);
        for net in ["DDR_DQ0", "DDR_DQ1", "DDR_DQ2", "DDR_DQ3", "DDR_DQ4", "DDR_DQ5"] {
            let net = b.net_by_name(net).expect("net");
            let end = |p: usize| crate::access::island_access(b, &[router_core::ItemRef::Pad(b.net(net).pads[p])]);
            let (src, dst) = (&end(0), &end(1));
            let mut shared = Space::default();
            let runs = [(&env, None, false), (&steep, None, true), (&steep, Some(2), true), (&env, Some(1), false)];
            for (e, room, dear) in runs {
                let a = search(e, net, src, dst, room, &mut shared, dear);
                let fresh = search(e, net, src, dst, room, &mut Space::default(), dear);
                assert_eq!(a, fresh);
                if let Ok((p, _)) = a {
                    assert!(p.break_point().is_none());
                    assert!(room.is_none_or(|m| p.vias.len() <= m as usize));
                    found += 1;
                    hops += p.vias.len();
                }
            }
        }
        assert!(found > 6 && hops > 0, "{found} paths, {hops} vias");
    }

    /// A merged segment keeps the neck-down status (by midpoint) of both its pieces, so it
    /// never needs more clearance than they were checked with.
    #[test]
    fn merge_keeps_the_neckdown_anchor() {
        let fx = fixtures::bga_ddr_fixture(&BgaFixtureSpec::default());
        let b = &fx.board;
        let cy = b.component(fx.soc).courtyard.clone().expect("courtyard").bbox();
        let grid = Grid::aligned(b.outline().bbox(), 200 * router_core::units::UM, Point::ORIGIN);
        let soft = SoftIndex::new(b.stackup().len(), b.rules.max_clearance());
        let cong = Congestion::default();
        let env =
            Env::new(b, &grid, &soft, &cong, crate::pathfinder::tune(&crate::pathfinder::RouteOptions::default()));
        let net = b.net_by_name("DDR_DQ0").expect("net");
        let (y, x) = (cy.center().y, cy.max.x);
        let mm = |v: f64| (v * 1e6) as Coord;
        let seg = |a: Coord, c: Coord| {
            let (pa, pc) = (Point::new(a, y), Point::new(c, y));
            Seg { layer: LayerId(0), a: pa, b: pc, width: env.width(net, LayerId(0), pa, pc) }
        };
        // First piece's midpoint inside the courtyard, the second's and the joined one's outside.
        let pieces = vec![seg(x - mm(0.6), x + mm(0.2)), seg(x + mm(0.2), x + mm(2.0))];
        assert!(b.in_neckdown_region(pieces[0].a.midpoint(pieces[0].b)));
        assert!(!b.in_neckdown_region(Point::new(x + mm(0.7), y)));
        assert_eq!(merge(&env, net, pieces).len(), 2);
        // Both pieces outside: joined as before.
        let outside = vec![seg(x + mm(1.0), x + mm(2.0)), seg(x + mm(2.0), x + mm(3.0))];
        assert_eq!(merge(&env, net, outside).len(), 1);
    }
}

#[cfg(test)]
mod hole_tests {
    use super::*;
    use router_core::board::Padstack;
    use router_core::rules::{LayerRule, NetClass, Rules};
    use router_core::{Polygon, Rect, Shape, Stackup};

    #[test]
    fn a_paths_own_vias_keep_hole_to_hole() {
        let rules = Rules::new(NetClass::new("d", LayerRule::new(150_000, 150_000)));
        let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(10_000_000, 10_000_000)));
        let mut b = Board::new("t", Stackup::kicad_signal(4), rules, outline);
        b.rules.limits.min_hole_to_hole = 250_000;
        let all = b.stackup().all();
        let through = b.add_padstack(Padstack::through("V", all, Shape::circle(Point::ORIGIN, 225_000), 250_000));
        let via = |x: i64, ps| ViaAt { at: Point::new(x, 0), padstack: ps };
        let path = |v: Vec<ViaAt>| Path { segs: Vec::new(), vias: v };
        // Holes 0.25 mm: centres need 0.5 mm.
        assert!(path(vec![via(0, through), via(400_000, through)]).hole_clash(&b));
        assert!(!path(vec![via(0, through), via(500_000, through)]).hole_clash(&b));
        assert!(!path(vec![via(0, through), via(0, through)]).hole_clash(&b), "one via, used twice");
        // Microvias in different dielectrics (a stack) do not clash.
        let mut l01 = LayerSet::EMPTY;
        l01.insert(LayerId(0));
        l01.insert(LayerId(1));
        let mut l12 = LayerSet::EMPTY;
        l12.insert(LayerId(1));
        l12.insert(LayerId(2));
        let m01 = b.add_padstack(Padstack::through("M01", l01, Shape::circle(Point::ORIGIN, 150_000), 100_000));
        let m12 = b.add_padstack(Padstack::through("M12", l12, Shape::circle(Point::ORIGIN, 150_000), 100_000));
        assert!(!path(vec![via(0, m01), via(100_000, m12)]).hole_clash(&b));
    }

    #[test]
    fn a_drop_then_a_hop_becomes_one_via() {
        let rules = Rules::new(NetClass::new("d", LayerRule::new(150_000, 150_000)));
        let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(10_000_000, 10_000_000)));
        let mut b = Board::new("t", Stackup::kicad_signal(4), rules, outline);
        b.rules.limits.min_hole_to_hole = 250_000;
        let all = b.stackup().all();
        let through = b.add_padstack(Padstack::through("V", all, Shape::circle(Point::ORIGIN, 225_000), 250_000));
        let net = b.add_net("A", None).unwrap();
        let grid = Grid::aligned(b.outline().bbox(), 200_000, Point::ORIGIN);
        let soft = crate::soft::SoftIndex::new(b.stackup().len(), b.rules.max_clearance());
        let cong = Congestion::default();
        let env =
            Env::new(&b, &grid, &soft, &cong, crate::pathfinder::tune(&crate::pathfinder::RouteOptions::default()));
        let pt = |x: i64| Point::new(x, 5_000_000);
        let seg = |l: u8, a: i64, c: i64| Seg { layer: LayerId(l), a: pt(a), b: pt(c), width: 150_000 };
        // F.Cu to a via, 0.3 mm on In1, a second via, on along In2: holes 0.05 mm apart.
        let path = Path {
            segs: vec![seg(0, 2_000_000, 4_000_000), seg(1, 4_000_000, 4_300_000), seg(2, 4_300_000, 7_000_000)],
            vias: vec![ViaAt { at: pt(4_000_000), padstack: through }, ViaAt { at: pt(4_300_000), padstack: through }],
        };
        assert!(path.hole_clash(&b));
        let merged = path.merge_clashing_vias(&env, net).expect("mergeable");
        assert!(!merged.hole_clash(&b));
        assert_eq!(merged.vias.len(), 1);
        // The link now runs on In2, the layer the second via led to.
        assert_eq!(merged.segs[1].layer, LayerId(2));
        assert!(merged.segs.iter().all(|s| s.layer != LayerId(1)));
        // Different padstacks are not merged.
        let mut l01 = LayerSet::EMPTY;
        l01.insert(LayerId(0));
        l01.insert(LayerId(1));
        let blind = b.add_padstack(Padstack::through("B", l01, Shape::circle(Point::ORIGIN, 225_000), 250_000));
        let env =
            Env::new(&b, &grid, &soft, &cong, crate::pathfinder::tune(&crate::pathfinder::RouteOptions::default()));
        let mixed = Path {
            segs: vec![seg(0, 2_000_000, 4_000_000), seg(1, 4_000_000, 4_300_000), seg(2, 4_300_000, 7_000_000)],
            vias: vec![ViaAt { at: pt(4_000_000), padstack: blind }, ViaAt { at: pt(4_300_000), padstack: through }],
        };
        assert!(mixed.merge_clashing_vias(&env, net).is_none());
    }
}
