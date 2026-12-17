//! BGA fanout: plane drops, dog-bones / via-in-pad microvias and escape traces.
//!
//! Per detected array (see `docs/algorithms.md` for the rationale):
//!
//! 1. **Neck-down.** If the rules define a neck-down and the component has a courtyard,
//!    neck-down is enabled for it, so escapes may use the reduced width / clearance inside
//!    the courtyard (exactly what DRC accepts).
//! 2. **Via sites (min-cost flow).** Power / ground balls and signal balls in rings
//!    ≥ `surface_rings` need a via at one of their four interstitial sites. A min-cost
//!    max-flow assigns at most one via per site; power balls get priority and prefer sites
//!    no signal wants, signal balls prefer the two sites on their escape side, fanning away
//!    from the side's centre. Every candidate via and dog-bone is clearance-checked first.
//! 3. **Plane drops first.** Power / ground dog-bones and through vias are placed before
//!    any signal copper. (Via-in-pad mode instead stacks span-limited microvias in the pad
//!    down to the net's plane.)
//! 4. **Surface escapes.** Signal balls in rings 0 … `surface_rings − 1` escape on the
//!    component layer without vias (octilinear A*, ≤ 45° bends); failures fall back to a
//!    dog-bone.
//! 5. **Layer assignment (min-cost flow).** Via escapes are spread over the inner routing
//!    layers, deeper rings to deeper layers, within per-side channel capacities.
//! 6. **Inner escapes.** A* from each via to the outside of the grid on the assigned layer,
//!    falling back to the other layers. A via whose escape cannot be routed is kept and
//!    reported as [`EscapeKind::ViaOnly`].
//!
//! Everything placed is [`FixedState::EscapeLocked`]; the end of each escape is reported as
//! a [`Terminal`] for Phase 3 to route from.

use std::collections::{BTreeMap, HashMap, HashSet};

use router_core::board::{FixedState, Padstack, ProbeKind};
use router_core::geom::{Point, Shape};
use router_core::ids::{ComponentId, NetId, PadId, PadstackId, TrackId, ViaId};
use router_core::layer::LayerKind;
use router_core::units::{Coord, UM};
use router_core::{Board, LayerId};

use crate::detect::{BallRole, BgaArray, Side};
use crate::escape::{Goal, Lattice, Request, Widths, search, segment_clear};
use crate::mcmf::MinCostFlow;

/// How inner balls reach the inner layers.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum FanoutStyle {
    /// Per array, from the geometry and the rules: dog-bones where a via fits at the
    /// interstitial sites, else via-in-pad microvias when the rules allow vias in pads
    /// (see [`choose_style`]).
    #[default]
    Auto,
    /// Short 45° trace to a via at an interstitial site.
    DogBone,
    /// Plated-over via in the pad, as stacked span-limited microvias (fine pitch only).
    ViaInPad,
}

/// Fanout parameters.
#[derive(Clone, Debug, PartialEq)]
pub struct FanoutOptions {
    /// Rings (from the perimeter) that escape on the surface layer without vias.
    pub surface_rings: usize,
    /// Dog-bone or via-in-pad.
    pub style: FanoutStyle,
    /// Via padstack for dog-bones (default: the default class's via).
    pub via_padstack: Option<PadstackId>,
    /// Microvia padstack for via-in-pad (default: synthesised from the ball size).
    pub microvia_padstack: Option<PadstackId>,
    /// Via-in-pad is only used at or below this pitch; coarser arrays use dog-bones.
    pub vippo_max_pitch: Coord,
    /// Enable neck-down on detected arrays when the rules define one.
    pub enable_neckdown: bool,
    /// A* expansion budget per escape.
    pub search_budget: usize,
    /// The lattice `(pitch, a node)` the board will be routed on. An array's perimeter
    /// power vias sit one pitch outside it, between its escape terminals and open ground;
    /// a gap between two of them passes one track, centred on the array's own grid. When
    /// no line of the routing lattice passes that row near an escape (a lattice aligned to
    /// a finer array elsewhere), the escape is continued through it. `None`: never.
    pub routing_lattice: Option<(Coord, Point)>,
}

impl Default for FanoutOptions {
    fn default() -> Self {
        FanoutOptions {
            surface_rings: 2,
            style: FanoutStyle::Auto,
            via_padstack: None,
            microvia_padstack: None,
            vippo_max_pitch: 500 * UM,
            enable_neckdown: true,
            search_budget: 20_000,
            routing_lattice: None,
        }
    }
}

/// Where an escape ends: Phase 3 routes on from here.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Terminal {
    /// End point.
    pub point: Point,
    /// Layer of the last escape segment.
    pub layer: LayerId,
}

/// How a ball was escaped.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum EscapeKind {
    /// Trace on the component layer, no via.
    Surface,
    /// Dog-bone + via, escape trace on `layer`.
    DogBone {
        /// The via.
        via: ViaId,
        /// Escape layer.
        layer: LayerId,
    },
    /// Stacked microvias in the pad, escape trace on `layer`.
    ViaInPad {
        /// The stack, top first.
        vias: Vec<ViaId>,
        /// Escape layer.
        layer: LayerId,
    },
    /// Power / ground ball dropped to its plane.
    PlaneDrop {
        /// The via (or microvia stack).
        vias: Vec<ViaId>,
        /// The plane carrying the net, if any.
        plane: Option<LayerId>,
    },
    /// Via placed but no escape trace could be routed from it.
    ViaOnly {
        /// The via (or stack).
        vias: Vec<ViaId>,
    },
    /// Nothing to escape.
    NoConnect,
    /// Not escaped.
    Failed(String),
}

/// Result for one ball.
#[derive(Clone, Debug, PartialEq)]
pub struct BallEscape {
    /// Pad.
    pub pad: PadId,
    /// Ball name.
    pub name: String,
    /// Net.
    pub net: Option<NetId>,
    /// Ring.
    pub ring: usize,
    /// Escape side.
    pub side: Side,
    /// Role.
    pub role: BallRole,
    /// Outcome.
    pub kind: EscapeKind,
    /// Tracks placed for this ball (dog-bone first, then the escape in path order).
    pub tracks: Vec<TrackId>,
    /// End of the escape.
    pub terminal: Option<Terminal>,
}

/// Counts per outcome.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct FanoutStats {
    /// Surface escapes.
    pub surface: usize,
    /// Dog-bone escapes.
    pub dogbone: usize,
    /// Via-in-pad escapes.
    pub via_in_pad: usize,
    /// Plane drops.
    pub plane_drops: usize,
    /// Vias without an escape trace.
    pub via_only: usize,
    /// Failures.
    pub failed: usize,
    /// No-connect balls.
    pub no_connect: usize,
    /// Escapes ending on each layer (by name).
    pub per_layer: BTreeMap<String, usize>,
    /// Tracks placed.
    pub tracks: usize,
    /// Vias placed.
    pub vias: usize,
}

/// Fanout of one array.
#[derive(Clone, Debug, PartialEq)]
pub struct ArrayFanout {
    /// Component.
    pub component: ComponentId,
    /// Reference designator.
    pub refdes: String,
    /// Per-ball results, in ball order.
    pub escapes: Vec<BallEscape>,
    /// Findings.
    pub diagnostics: Vec<String>,
}

impl ArrayFanout {
    /// Outcome counts.
    pub fn stats(&self, board: &Board) -> FanoutStats {
        let mut s = FanoutStats::default();
        for e in &self.escapes {
            match &e.kind {
                EscapeKind::Surface => s.surface += 1,
                EscapeKind::DogBone { .. } => s.dogbone += 1,
                EscapeKind::ViaInPad { .. } => s.via_in_pad += 1,
                EscapeKind::PlaneDrop { .. } => s.plane_drops += 1,
                EscapeKind::ViaOnly { .. } => s.via_only += 1,
                EscapeKind::NoConnect => s.no_connect += 1,
                EscapeKind::Failed(_) => s.failed += 1,
            }
            if let Some(t) = e.terminal {
                *s.per_layer.entry(board.stackup().layer(t.layer).name.clone()).or_default() += 1;
            }
            s.tracks += e.tracks.len();
            s.vias += match &e.kind {
                EscapeKind::DogBone { .. } => 1,
                EscapeKind::ViaInPad { vias, .. }
                | EscapeKind::PlaneDrop { vias, .. }
                | EscapeKind::ViaOnly { vias } => vias.len(),
                _ => 0,
            };
        }
        s
    }
}

const LOCK: FixedState = FixedState::EscapeLocked;

/// A ball whose via (or microvia stack) is placed and whose escape trace is still to route.
struct ViaEscape {
    /// Ball index.
    ball: usize,
    /// Lattice node the escape starts from.
    start: (i64, i64),
    /// The via or stack.
    vias: Vec<ViaId>,
    /// Exact start point when it is not a lattice point.
    origin: Option<Point>,
}
const DIAG: [(i64, i64); 4] = [(1, -1), (-1, -1), (1, 1), (-1, 1)];

/// A via site: a lattice node (half pitches).
type Site = (i64, i64);

/// A differential pair's second escape should end within this many lattice steps (half
/// pitches) of the first one's end.
const PAIR_RADIUS: i64 = 2;

/// A routed escape.
struct Escaped {
    layer: LayerId,
    tracks: Vec<TrackId>,
    terminal: Option<Terminal>,
    /// End node on the lattice.
    end: (i64, i64),
}

/// Plane layer carrying `net`.
fn plane_layer(board: &Board, net: NetId) -> Option<LayerId> {
    let name = &board.net(net).name;
    let st = board.stackup();
    st.ids().find(|&l| st.layer(l).kind != LayerKind::Signal && st.layer(l).plane_net.as_deref() == Some(name.as_str()))
}

/// `true` if a via of padstack `ps` (layers `span`) at `p` clears everything.
fn via_clear(board: &Board, ps: PadstackId, span: Option<(LayerId, LayerId)>, p: Point, net: NetId) -> bool {
    let drill = board.padstack(ps).drill;
    board.padstack(ps).shapes.iter().all(|(l, s)| {
        let inside = span.is_none_or(|(a, b)| (a.0.min(b.0)..=a.0.max(b.0)).contains(&l.0));
        !inside
            || (board.clearance_conflicts(&s.translated(p), *l, Some(net), ProbeKind::Via).is_empty()
                && drill.is_none_or(|d| board.hole_copper_conflicts(p, d, *l, Some(net)).is_empty()))
    })
}

/// Finds or creates a KiCad-style full-stack microvia padstack sized for `ball` (4/5 of
/// the ball, at most 250 µm, never below the fab's microvia minimums).
fn ensure_microvia(board: &mut Board, ball: Coord) -> PadstackId {
    let lim = board.rules.limits;
    let d = ((ball * 4 / 5).min(250 * UM) / (10 * UM)).max(1) * (10 * UM);
    let d = d.max(lim.min_microvia_pad);
    let drill = (d / 2).max(lim.min_microvia_drill);
    let n = board.stackup().len();
    let name = format!("Via[0-{}]_{}:{}_um", n - 1, d / UM, drill / UM);
    if let Some(id) = board.padstack_by_name(&name) {
        return id;
    }
    let all = board.stackup().all();
    board.add_padstack(Padstack::through(name, all, Shape::circle(Point::ORIGIN, d / 2), drill))
}

/// For each signal ball, the ball carrying the other net of its differential pair, when
/// that ball is in the same array.
fn pair_partners(board: &Board, a: &BgaArray) -> Vec<Option<usize>> {
    let by_net: HashMap<NetId, usize> = a
        .balls
        .iter()
        .enumerate()
        .filter(|(_, b)| b.role == BallRole::Signal)
        .filter_map(|(k, b)| b.net.map(|n| (n, k)))
        .collect();
    a.balls
        .iter()
        .map(|b| {
            let net = b.net.filter(|_| b.role == BallRole::Signal)?;
            let d = board.diff_pair(board.diff_pair_of(net)?);
            let other = if d.p == net { d.n } else { d.p };
            by_net.get(&other).copied()
        })
        .collect()
}

/// Direction from ball `k` to the centroid of its net's pads on other parts (where its
/// connection goes), if there are any.
fn far_end(board: &Board, a: &BgaArray, k: usize) -> Option<Point> {
    let b = &a.balls[k];
    let pads: Vec<Point> = board
        .net(b.net?)
        .pads
        .iter()
        .map(|&p| board.pad(p))
        .filter(|p| p.component != a.component)
        .map(|p| p.position)
        .collect();
    let n = pads.len() as i64;
    (n > 0).then(|| {
        let s = pads.iter().fold(Point::ORIGIN, |acc, &p| acc + p);
        Point::new(s.x / n - b.position.x, s.y / n - b.position.y)
    })
}

/// Lateral distance of a ball from the centre of its escape side, in half pitches.
fn lateral(lat: &Lattice<'_>, a: &BgaArray, row: usize, col: usize, side: Side) -> i64 {
    match lat.towards(side) {
        (0, _) => (2 * col as i64 - (a.cols as i64 - 1)).abs(),
        _ => (2 * row as i64 - (a.rows as i64 - 1)).abs(),
    }
}

struct Ctx<'a> {
    a: &'a BgaArray,
    lat: Lattice<'a>,
    /// `lat` with the outside line moved out past the array's own vias beyond it
    /// (perimeter power balls drop one pitch outside the grid), for escapes the routing
    /// lattice cannot take through that row (see [`FanoutOptions::routing_lattice`]).
    lat_out: Option<Lattice<'a>>,
    surface: LayerId,
    neck: bool,
    opts: &'a FanoutOptions,
    /// Escape side per ball (the detected side, except that both balls of a differential
    /// pair share one).
    sides: Vec<Side>,
    /// The other ball of a differential pair, for balls whose partner is in the array.
    partner: Vec<Option<usize>>,
}

impl Ctx<'_> {
    fn node(&self, k: usize) -> (i64, i64) {
        let b = &self.a.balls[k];
        (2 * b.col as i64, 2 * b.row as i64)
    }

    fn side(&self, k: usize) -> Side {
        self.sides[k]
    }

    /// Lateral distance of ball `k` from the centre of its escape side, in half pitches.
    fn lateral(&self, k: usize) -> i64 {
        let b = &self.a.balls[k];
        lateral(&self.lat, self.a, b.row, b.col, self.side(k))
    }

    /// Lattice steps from ball `k` to the outside line of `side`.
    fn depth(&self, k: usize, side: Side) -> i64 {
        let (i, j) = self.node(k);
        match self.lat.goal_line(side) {
            (true, v) => (i - v).abs(),
            (false, v) => (j - v).abs(),
        }
    }

    /// `order` with each pair partner moved right behind the first ball of its pair, so the
    /// second escape can follow the first.
    fn pairs_together(&self, order: Vec<usize>) -> Vec<usize> {
        let set: HashSet<usize> = order.iter().copied().collect();
        let mut done = HashSet::new();
        let mut out = Vec::with_capacity(order.len());
        for k in order {
            if !done.insert(k) {
                continue;
            }
            out.push(k);
            if let Some(m) = self.partner[k].filter(|m| set.contains(m) && !done.contains(m)) {
                done.insert(m);
                out.push(m);
            }
        }
        out
    }

    /// Re-picks the via sites of differential pairs (both balls in `needs`) so their escapes
    /// can run side by side: both sites outward, one pitch apart across the escape
    /// direction and level along it, dog-bones not crossing. Sites other balls were given
    /// are left alone; a pair keeps its sites when nothing better is free.
    fn pair_sites(
        &self,
        board: &Board,
        needs: &[usize],
        sites: &mut [Option<(i64, i64)>],
        via_ps: PadstackId,
        taken: &HashSet<(i64, i64)>,
    ) {
        let pos: HashMap<usize, usize> = needs.iter().enumerate().map(|(n, &k)| (k, n)).collect();
        for (n, &k) in needs.iter().enumerate() {
            let Some(&nm) = self.partner[k].and_then(|m| pos.get(&m)).filter(|&&nm| nm > n) else { continue };
            let m = needs[nm];
            let (Some(pk), Some(pm)) = (self.a.balls[k].net, self.a.balls[m].net) else { continue };
            let busy: HashSet<(i64, i64)> = sites
                .iter()
                .enumerate()
                .filter(|&(x, _)| x != n && x != nm)
                .filter_map(|(_, s)| *s)
                .chain(taken.iter().copied())
                .collect();
            let (di, dj) = self.lat.towards(self.side(k));
            let candidates = |b: usize, net: NetId| -> Vec<(i64, i64)> {
                let (i, j) = self.node(b);
                let widths = Widths::for_net(board, net, self.surface, self.neck);
                DIAG.iter()
                    .map(|&(si, sj)| (i + si, j + sj))
                    .filter(|&s| self.lat.contains(s.0, s.1) && !busy.contains(&s))
                    .filter(|&s| {
                        let p = self.lat.pt(s.0, s.1);
                        via_clear(board, via_ps, None, p, net)
                            && segment_clear(board, self.surface, net, &widths, self.a.balls[b].position, p)
                    })
                    .collect()
            };
            let clear = board.required_clearance(self.surface, Some(pk), Some(pm));
            let w = |net: NetId| Widths::for_net(board, net, self.surface, self.neck);
            let cost = |sk: (i64, i64), sm: (i64, i64)| -> Option<i64> {
                if sk == sm {
                    return None;
                }
                // The two dog-bones (different nets) must keep the pair clearance.
                let (bk, bm) = (self.a.balls[k].position, self.a.balls[m].position);
                let (ek, em) = (self.lat.pt(sk.0, sk.1), self.lat.pt(sm.0, sm.1));
                let tk = Shape::track(bk, ek, w(pk).of(board, bk, ek));
                let tm = Shape::track(bm, em, w(pm).of(board, bm, em));
                if !tk.clearance_ok(&tm, clear) {
                    return None;
                }
                let (ci, cj) = (self.node(k), self.node(m));
                let out_k = (sk.0 - ci.0) * di + (sk.1 - ci.1) * dj > 0;
                let out_m = (sm.0 - cj.0) * di + (sm.1 - cj.1) * dj > 0;
                let (dx, dy) = (sm.0 - sk.0, sm.1 - sk.1);
                let along = (dx * di + dy * dj).abs();
                let across = (dx * dj - dy * di).abs();
                // One behind the other in the same channel blocks the rear escape.
                let channel = if across == 0 { 20 } else { 3 * (across - 2).abs() };
                Some(8 * i64::from(!out_k) + 8 * i64::from(!out_m) + 2 * along + channel)
            };
            let current = match (sites[n], sites[nm]) {
                (Some(a), Some(b)) => cost(a, b).unwrap_or(i64::MAX),
                _ => i64::MAX,
            };
            let mut best: Option<(i64, Site, Site)> = None;
            for sk in candidates(k, pk) {
                for sm in candidates(m, pm) {
                    if let Some(c) = cost(sk, sm).filter(|&c| best.is_none_or(|(b, _, _)| c < b)) {
                        best = Some((c, sk, sm));
                    }
                }
            }
            if let Some((c, sk, sm)) = best.filter(|&(c, _, _)| c < current) {
                let _ = c;
                sites[n] = Some(sk);
                sites[nm] = Some(sm);
            }
        }
    }

    /// Min-cost-flow assignment of interstitial via sites to `needs` (ball indices).
    /// `surface` lists signal balls that will escape on the surface: the sites their 45°
    /// jog and their straight run to the outside line pass through count as demand, so
    /// power vias avoid them.
    fn assign_sites(
        &self,
        board: &Board,
        needs: &[usize],
        surface: &[usize],
        via_ps: PadstackId,
        taken: &HashSet<(i64, i64)>,
    ) -> Vec<Option<(i64, i64)>> {
        let a = self.a;
        // How many signal balls want each site (as a via site or as part of a surface escape).
        let mut demand: BTreeMap<(i64, i64), i64> = BTreeMap::new();
        for &k in needs.iter().chain(surface) {
            let b = &a.balls[k];
            if b.role != BallRole::Signal {
                continue;
            }
            let (i, j) = self.node(k);
            let (di, dj) = self.lat.towards(self.side(k));
            let escapes_on_surface = surface.contains(&k);
            if escapes_on_surface && b.ring == 0 {
                continue;
            }
            for (si, sj) in DIAG {
                if si * di + sj * dj <= 0 {
                    continue;
                }
                let mut site = (i + si, j + sj);
                *demand.entry(site).or_default() += 1;
                // A surface escape continues straight out through every other lattice point.
                while escapes_on_surface && self.lat.contains(site.0 + 2 * di, site.1 + 2 * dj) {
                    site = (site.0 + 2 * di, site.1 + 2 * dj);
                    *demand.entry(site).or_default() += 1;
                }
            }
        }
        let mut g = MinCostFlow::new(2);
        let (s, t) = (0, 1);
        let mut site_node: BTreeMap<(i64, i64), usize> = BTreeMap::new();
        let mut edges = Vec::new();
        for (n, &k) in needs.iter().enumerate() {
            let b = &a.balls[k];
            let Some(net) = b.net else { continue };
            let bn = g.add_node();
            let power = b.role != BallRole::Signal;
            g.add_edge(s, bn, 1, if power { -1_000 } else { -500 });
            let (i, j) = self.node(k);
            let (di, dj) = self.lat.towards(self.side(k));
            let widths = Widths::for_net(board, net, self.surface, self.neck);
            let fan = {
                let l = self.lateral(k);
                let centre_sign = match (di, dj) {
                    (0, _) => (2 * b.col as i64 - (a.cols as i64 - 1)).signum(),
                    _ => (2 * b.row as i64 - (a.rows as i64 - 1)).signum(),
                };
                if l == 0 { 1 } else { centre_sign }
            };
            // Perimeter power balls may also drop straight out to a via one pitch outside
            // the grid, which blocks no signal escape.
            let outside = (power && b.ring == 0).then_some((2 * di, 2 * dj));
            for (si, sj) in DIAG.into_iter().chain(outside) {
                let site = (i + si, j + sj);
                let straight_out = si == 0 || sj == 0;
                if (!straight_out && !self.lat.contains(site.0, site.1)) || taken.contains(&site) {
                    continue;
                }
                let p = self.lat.pt(site.0, site.1);
                if !via_clear(board, via_ps, None, p, net)
                    || !segment_clear(board, self.surface, net, &widths, b.position, p)
                {
                    continue;
                }
                let outward = si * di + sj * dj > 0;
                let lateral_sign = if di == 0 { si } else { sj };
                let cost = if straight_out {
                    1
                } else if power {
                    let ring_cost = match self.lat.half_ring(site.0, site.1) {
                        r if r < 0 => 6,
                        1 => 4,
                        _ => 0,
                    };
                    (if outward { 3 } else { 0 }) + ring_cost + 8 * demand.get(&site).copied().unwrap_or(0)
                } else if outward {
                    i64::from(lateral_sign != fan)
                } else {
                    8
                };
                let sn = *site_node.entry(site).or_insert_with(|| {
                    let v = g.add_node();
                    g.add_edge(v, t, 1, 0);
                    v
                });
                edges.push((n, site, g.add_edge(bn, sn, 1, cost)));
            }
        }
        g.solve(s, t, i64::MAX);
        let mut out = vec![None; needs.len()];
        for (n, site, e) in edges {
            if g.flow(e) > 0 {
                out[n] = Some(site);
            }
        }
        out
    }

    /// [`Ctx::assign_layers`], then both balls of a differential pair among `entries` on
    /// one layer: the shallower of the two assigned.
    fn assign_layers_paired(&self, entries: &[usize], n_layers: usize) -> Vec<usize> {
        let mut ranks = self.assign_layers(entries, n_layers);
        let at: HashMap<usize, usize> = entries.iter().enumerate().map(|(n, &k)| (k, n)).collect();
        for (n, &k) in entries.iter().enumerate() {
            if let Some(&nm) = self.partner[k].and_then(|m| at.get(&m)) {
                let r = ranks[n].min(ranks[nm]);
                ranks[n] = r;
                ranks[nm] = r;
            }
        }
        ranks
    }

    /// Min-cost-flow layer assignment for via escapes; returns a layer rank per entry.
    fn assign_layers(&self, entries: &[usize], n_layers: usize) -> Vec<usize> {
        let a = self.a;
        let mut g = MinCostFlow::new(2);
        let (s, t) = (0, 1);
        let mut slot: BTreeMap<(usize, Side), usize> = BTreeMap::new();
        let mut edges = Vec::new();
        for (n, &k) in entries.iter().enumerate() {
            let b = &a.balls[k];
            let en = g.add_node();
            g.add_edge(s, en, 1, 0);
            let pref = b.ring.saturating_sub(self.opts.surface_rings) % n_layers;
            let side = self.side(k);
            for rank in 0..n_layers {
                let sn = *slot.entry((rank, side)).or_insert_with(|| {
                    let v = g.add_node();
                    let cap = match self.lat.towards(side) {
                        (0, _) => a.cols,
                        _ => a.rows,
                    };
                    g.add_edge(v, t, cap as i64, 0);
                    v
                });
                let cost = 10 * (rank as i64 - pref as i64).abs() + rank as i64;
                edges.push((n, rank, g.add_edge(en, sn, 1, cost)));
            }
        }
        g.solve(s, t, i64::MAX);
        let mut out: Vec<usize> =
            entries.iter().map(|&k| a.balls[k].ring.saturating_sub(self.opts.surface_rings) % n_layers).collect();
        for (n, rank, e) in edges {
            if g.flow(e) > 0 {
                out[n] = rank;
            }
        }
        out
    }

    /// Adds a routed lattice path as escape tracks; returns the tracks and the terminal.
    fn commit_path(
        &self,
        board: &mut Board,
        net: NetId,
        layer: LayerId,
        path: &[(i64, i64)],
        start: Option<Point>,
    ) -> (Vec<TrackId>, Option<Terminal>) {
        let widths = Widths::for_net(board, net, layer, self.neck);
        let mut pts: Vec<Point> = path.iter().map(|&(i, j)| self.lat.pt(i, j)).collect();
        if let Some(s) = start {
            pts[0] = s;
        }
        let mut tracks = Vec::new();
        for w in pts.windows(2) {
            let width = widths.of(board, w[0], w[1]);
            if let Ok(id) = board.add_track(net, layer, w[0], w[1], width, LOCK) {
                tracks.push(id);
            }
        }
        (tracks, pts.last().map(|&point| Terminal { point, layer }))
    }

    /// Whether the router can get past the array's outside vias from the escape end `end`
    /// (a node on the outside line of `side`): some line of the routing lattice within one
    /// array pitch of it crosses the via row clear of everything (the net can side-step
    /// behind the vias to a gap next to its own). `true` without a routing lattice.
    ///
    /// Stricter tests were tried on the synthetic board at 0.65 and 0.5 mm (a line through
    /// the escape's own gap; two lines for a pair): they continue more escapes, which
    /// narrows the channel between the arrays, and both full boards came out worse.
    fn threadable(&self, board: &Board, req: &Request, end: (i64, i64), side: Side) -> bool {
        let Some((pitch, origin)) = self.opts.routing_lattice.filter(|l| l.0 > 0) else { return true };
        let (di, dj) = self.lat.towards(side);
        let p0 = self.lat.pt(end.0, end.1);
        // One array pitch outwards: the via row is half-way.
        let out = self.lat.pt(end.0 + 2 * di, end.1 + 2 * dj) - p0;
        let reach = out.x.abs().max(out.y.abs());
        let along_x = out.y == 0;
        // Lattice lines parallel to the escape direction, within one pitch of the end.
        let (centre, zero) = if along_x { (p0.y, origin.y) } else { (p0.x, origin.x) };
        let first = (centre - reach - zero).div_euclid(pitch);
        let last = (centre + reach - zero).div_euclid(pitch);
        // Probed the way the router moves: lattice step by lattice step across the via row,
        // from a quarter pitch beyond the outside line (clear of the escape ends on it) to
        // a full pitch beyond. Width and clearance change where a step leaves the courtyard
        // (neck-down), which is where a line off the gap's centre comes too close to a via.
        let (from, to, zero_t) = if along_x {
            (p0.x + out.x / 4, p0.x + out.x, origin.x)
        } else {
            (p0.y + out.y / 4, p0.y + out.y, origin.y)
        };
        let (lo, hi) = (from.min(to), from.max(to));
        let steps: Vec<Coord> = ((lo - zero_t).div_euclid(pitch)..=(hi - zero_t).div_euclid(pitch) + 1)
            .map(|k| zero_t + k * pitch)
            .filter(|t| (lo..=hi).contains(t))
            .collect();
        (first..=last + 1).map(|k| zero + k * pitch).filter(|c| (c - centre).abs() <= reach).any(|c| {
            let at = |t: Coord| if along_x { Point::new(t, c) } else { Point::new(c, t) };
            steps.windows(2).all(|w| segment_clear(board, req.layer, req.net, &req.widths, at(w[0]), at(w[1])))
        })
    }

    /// Routes an escape from lattice node `start` on the given layers (in order). `near` is
    /// the end node of the partner's escape (differential pairs): on each layer the escape
    /// first tries to end beside it, then anywhere on its side, then on any side. Returns
    /// the layer, the tracks, the terminal and the end node.
    fn escape(
        &self,
        board: &mut Board,
        k: usize,
        start: (i64, i64),
        layers: &[LayerId],
        origin: Option<Point>,
        near: Option<(i64, i64)>,
    ) -> Option<Escaped> {
        let b = &self.a.balls[k];
        let net = b.net?;
        let side = self.side(k);
        // Beside the partner: within one pitch along the side's outside line, if the
        // partner ended on that line.
        let beside = |lat: &Lattice<'_>| {
            near.and_then(|(i, j)| match lat.goal_line(side) {
                (true, v) if i == v => Some(Goal::Near { side, along: j, radius: PAIR_RADIUS }),
                (false, v) if j == v => Some(Goal::Near { side, along: i, radius: PAIR_RADIUS }),
                _ => None,
            })
        };
        for &layer in layers {
            let req = Request {
                layer,
                net,
                widths: Widths::for_net(board, net, layer, self.neck),
                budget: self.opts.search_budget,
            };
            let on = |lat: &Lattice<'_>| {
                beside(lat)
                    .and_then(|g| search(board, lat, &req, start, g))
                    .or_else(|| search(board, lat, &req, start, Goal::Side(side)))
            };
            // A partner that ended past the outside vias is followed there. Otherwise the
            // escape ends on the outside line, unless the routing lattice cannot get past
            // the vias from there: then it is continued through them.
            let mut found = self.lat_out.as_ref().filter(|lo| beside(lo).is_some()).and_then(on);
            if found.is_none() {
                found = on(&self.lat);
                if let (Some(lo), Some(end)) = (&self.lat_out, found.as_ref().and_then(|p| p.last().copied())) {
                    if !self.threadable(board, &req, end, side) {
                        found = on(lo).or(found);
                    }
                }
            }
            let found = found.or_else(|| search(board, &self.lat, &req, start, Goal::Any));
            if let Some(path) = found {
                let end = *path.last().expect("non-empty path");
                let (tracks, terminal) = self.commit_path(board, net, layer, &path, origin);
                return Some(Escaped { layer, tracks, terminal, end });
            }
        }
        None
    }
}

/// What an array's geometry leaves room for, from its pitch, ball size and the rules of
/// its signal nets (necked down inside the courtyard when neck-down applies).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Room {
    /// A trace fits between two adjacent balls (so ring 1 can escape on the surface).
    pub channel: bool,
    /// A dog-bone via fits at the interstitial sites: clear of the four balls around it,
    /// with an escape trace's room between it and the via at the neighbouring site (inner
    /// balls escape between the vias of the outer ones).
    pub dogbone: bool,
}

/// [`Room`] of an array, for the via padstack `via_ps` (no via: no dog-bones). It is a
/// conservative estimate for choosing a style; every placement is still checked exactly.
pub fn room(board: &Board, a: &BgaArray, via_ps: Option<PadstackId>, neck: bool) -> Room {
    let pitch = a.pitch_x.min(a.pitch_y) as f64;
    let ball = a.ball_size as f64;
    let Some(anchor) = a.balls.first().map(|b| b.position) else { return Room { channel: true, dogbone: true } };
    let via_r = via_ps.map(|ps| {
        board.padstack(ps).shapes.iter().map(|(_, s)| s.bbox().width().max(s.bbox().height())).max().unwrap_or(0) as f64
            / 2.0
    });
    let mut seen = HashSet::new();
    let mut out = Room { channel: true, dogbone: via_r.is_some() };
    for net in a.balls.iter().filter(|b| b.role == BallRole::Signal).filter_map(|b| b.net) {
        if !seen.insert(board.net(net).class) {
            continue;
        }
        let w = Widths::for_net(board, net, a.surface, neck).of(board, anchor, anchor) as f64;
        let c = board.effective_clearance(a.surface, Some(net), None, anchor, anchor) as f64;
        out.channel &= pitch - ball >= w + 2.0 * c;
        if let Some(r) = via_r {
            let to_ball = pitch * std::f64::consts::FRAC_1_SQRT_2 - ball / 2.0 - r;
            out.dogbone &= to_ball >= c && pitch - 2.0 * r >= w + 2.0 * c;
        }
    }
    out
}

/// The style [`FanoutStyle::Auto`] picks for an array: dog-bones where a via fits between
/// the balls, else via-in-pad microvias when the rules (or the ball padstack) allow vias
/// in pads, else dog-bones anyway (with a diagnostic: many balls will fail).
pub fn choose_style(board: &Board, a: &BgaArray, room: Room) -> (FanoutStyle, Option<String>) {
    if room.dogbone {
        return (FanoutStyle::DogBone, None);
    }
    let pad_ps = board.pad(a.balls[0].pad).padstack;
    let pitch = a.pitch_x.min(a.pitch_y) / UM;
    if board.rules.allow_via_in_pad || board.padstack(pad_ps).allow_via_in_pad {
        (
            FanoutStyle::ViaInPad,
            Some(format!("{}: no room for dog-bone vias at {pitch} µm pitch; using via-in-pad", a.refdes)),
        )
    } else {
        (
            FanoutStyle::DogBone,
            Some(format!(
                "{}: no room for dog-bone vias at {pitch} µm pitch and via-in-pad is not allowed \
                 (allow_via_in_pad); inner balls will fail",
                a.refdes
            )),
        )
    }
}

/// Finds or creates a mechanically drilled (buried) via padstack able to drill `depth` within
/// the fab's aspect ratio: drill at least the fab minimum and `depth / max_aspect_ratio`,
/// pad at least the fab minimum and the drill plus two annular rings.
fn ensure_buried(board: &mut Board, depth: Coord) -> PadstackId {
    let lim = board.rules.limits;
    let step = 10 * UM;
    let up = |v: Coord| (v + step - 1) / step * step;
    let by_aspect = if lim.max_aspect_ratio > 0.0 { (depth as f64 / lim.max_aspect_ratio).ceil() as Coord } else { 0 };
    let drill = up(lim.min_via_drill.max(by_aspect));
    let ring = if lim.min_annular_ring > 0 { lim.min_annular_ring } else { 50 * UM };
    let d = up(lim.min_via_pad.max(drill + 2 * ring));
    let n = board.stackup().len();
    let name = format!("BuriedVia[0-{}]_{}:{}_um", n - 1, d / UM, drill / UM);
    if let Some(id) = board.padstack_by_name(&name) {
        return id;
    }
    let all = board.stackup().all();
    let mut ps = Padstack::through(name, all, Shape::circle(Point::ORIGIN, d / 2), drill);
    ps.laser = Some(false);
    board.add_padstack(ps)
}

/// Places stacked span-limited vias from `from` to `to` at `p`: a microvia (`ps`) per
/// dielectric thin enough for its drill (`max_microvia_aspect_ratio`); consecutive
/// dielectrics too deep for a laser (a core) are drilled as one buried via instead.
fn add_stack(
    board: &mut Board,
    ps: PadstackId,
    p: Point,
    from: LayerId,
    to: LayerId,
    net: NetId,
) -> Option<Vec<ViaId>> {
    let (lo, hi) = (from.0.min(to.0), from.0.max(to.0));
    if lo == hi {
        return Some(Vec::new());
    }
    let st = board.stackup();
    let lim = board.rules.limits;
    let drill = board.padstack(ps).drill.unwrap_or(0);
    let lasered = |l: u8| {
        let depth = st.layer_z(LayerId(l + 1)) - st.layer_z(LayerId(l));
        lim.max_microvia_aspect_ratio <= 0.0
            || drill == 0
            || depth as f64 <= drill as f64 * lim.max_microvia_aspect_ratio
    };
    // (span, padstack): runs of deep dielectrics merge into one buried via.
    let mut plan: Vec<((LayerId, LayerId), Option<Coord>)> = Vec::new();
    for l in lo..hi {
        let span = (LayerId(l), LayerId(l + 1));
        if lasered(l) {
            plan.push((span, None));
            continue;
        }
        let depth = st.layer_z(LayerId(l + 1)) - st.layer_z(LayerId(l));
        match plan.last_mut() {
            Some(((_, b), Some(d))) if b.0 == l => {
                *b = LayerId(l + 1);
                *d += depth;
            }
            _ => plan.push((span, Some(depth))),
        }
    }
    let plan: Vec<((LayerId, LayerId), PadstackId)> =
        plan.into_iter().map(|(sp, deep)| (sp, deep.map_or(ps, |d| ensure_buried(board, d)))).collect();
    if !plan.iter().all(|&(sp, q)| via_clear(board, q, Some(sp), p, net)) {
        return None;
    }
    let mut vias = Vec::new();
    for (sp, q) in plan {
        vias.push(board.add_via(net, p, q, Some(sp), LOCK).ok()?);
    }
    if from.0 > to.0 {
        vias.reverse();
    }
    Some(vias)
}

fn fanout_array(board: &mut Board, a: &BgaArray, opts: &FanoutOptions) -> ArrayFanout {
    let mut p = Progress { out: empty_report(a), via_escapes: Vec::new(), taken: HashSet::new(), ends: HashMap::new() };
    if !a.axis_aligned() {
        p.out.diagnostics.push(format!("{}: rotation is not a multiple of 90°; fanout skipped", a.refdes));
        for e in p.out.escapes.iter_mut().filter(|e| e.role != BallRole::NoConnect) {
            e.kind = EscapeKind::Failed("array not axis-aligned".into());
        }
        return p.out;
    }

    // 1. Neck-down.
    let neck = apply_neckdown(board, a, opts, &mut p.out);
    let surface = a.surface;
    let mut layers: Vec<LayerId> = board.stackup().routable().iter().filter(|&l| l != surface).collect();
    layers.sort_by_key(|l| ((l.0 as i32 - surface.0 as i32).abs(), l.0));
    let via_ps = escape_via(board, opts);
    let (resolved, vippo) = resolve_style(board, a, opts, via_ps, neck, &mut p.out);
    let opts = &resolved;
    let mut ctx = Ctx {
        a,
        lat: Lattice::new(a),
        lat_out: None,
        surface,
        neck,
        opts,
        sides: a.balls.iter().map(|b| b.side).collect(),
        partner: pair_partners(board, a),
    };
    pair_sides(board, &mut ctx);
    let balls = Balls::classify(&ctx);

    // 2–3. Power drops and inner signals' vias.
    if vippo {
        via_in_pad_stacks(board, &ctx, &layers, &balls, &mut p);
    } else if let Some(via_ps) = via_ps {
        dog_bones(board, &ctx, via_ps, &balls, &mut p);
    } else {
        p.out.diagnostics.push(format!("{}: no via padstack; only surface escapes are possible", a.refdes));
        for &k in balls.power.iter().chain(&balls.inner) {
            p.out.escapes[k].kind = EscapeKind::Failed("no via padstack".into());
        }
    }
    fence(&mut ctx, &p.taken);
    let ctx = ctx;

    // 4. Surface escapes; failures fall back to dog-bones (or stacks).
    let fallback = surface_escapes(board, &ctx, &balls.surf, &mut p);
    if !fallback.is_empty() {
        fall_back(board, &ctx, &layers, vippo, via_ps, &fallback, &mut p);
    }
    // 5–6. Layer assignment and inner escapes.
    if !layers.is_empty() && !p.via_escapes.is_empty() {
        inner_escapes(board, &ctx, &layers, vippo, &mut p);
    }
    let mut out = p.out;
    for (k, e) in out.escapes.iter_mut().enumerate() {
        e.side = ctx.side(k);
    }
    let failed =
        out.escapes.iter().filter(|e| matches!(e.kind, EscapeKind::Failed(_) | EscapeKind::ViaOnly { .. })).count();
    if failed > 0 {
        out.diagnostics.push(format!("{}: {failed} ball(s) without a complete escape", a.refdes));
    }
    out
}

/// What the phases of one array's fanout build up.
struct Progress {
    out: ArrayFanout,
    /// Via escapes: (ball, start node, vias, exact start point).
    via_escapes: Vec<ViaEscape>,
    /// Lattice sites holding a dog-bone via.
    taken: HashSet<(i64, i64)>,
    /// End node of each finished escape (a pair's second escape ends beside the first).
    ends: HashMap<usize, (i64, i64)>,
}

/// Every ball not attempted yet (no-connects excepted).
fn empty_report(a: &BgaArray) -> ArrayFanout {
    ArrayFanout {
        component: a.component,
        refdes: a.refdes.clone(),
        escapes: a
            .balls
            .iter()
            .map(|b| BallEscape {
                pad: b.pad,
                name: b.name.clone(),
                net: b.net,
                ring: b.ring,
                side: b.side,
                role: b.role,
                kind: if b.role == BallRole::NoConnect {
                    EscapeKind::NoConnect
                } else {
                    EscapeKind::Failed("not attempted".into())
                },
                tracks: Vec::new(),
                terminal: None,
            })
            .collect(),
        diagnostics: Vec::new(),
    }
}

/// Marks the component a neck-down courtyard when asked (and it has one); whether
/// neck-down rules apply under it.
fn apply_neckdown(board: &mut Board, a: &BgaArray, opts: &FanoutOptions, out: &mut ArrayFanout) -> bool {
    let has_courtyard = board.component(a.component).courtyard.is_some();
    if opts.enable_neckdown && board.rules.neckdown.is_some() {
        if has_courtyard {
            board.set_component_neckdown(a.component, true);
        } else {
            out.diagnostics.push(format!("{}: no courtyard, so neck-down cannot apply", a.refdes));
        }
    }
    board.rules.neckdown.is_some() && has_courtyard && board.component(a.component).neckdown
}

/// The via padstack for escapes: the options', the default class's, else any padstack
/// named like a via.
fn escape_via(board: &Board, opts: &FanoutOptions) -> Option<PadstackId> {
    opts.via_padstack.or(board.rules.class(board.rules.default_class()).via_padstack).or_else(|| {
        board
            .padstacks()
            .find(|(_, p)| p.drill.is_some() && p.layers().count() > 1 && p.name.to_ascii_lowercase().contains("via"))
            .map(|(id, _)| id)
    })
}

/// Style and surface rings from what the geometry leaves room for (with no channel
/// between balls only the perimeter can escape on the surface), and whether the array
/// gets via-in-pad stacks.
fn resolve_style(
    board: &Board,
    a: &BgaArray,
    opts: &FanoutOptions,
    via_ps: Option<PadstackId>,
    neck: bool,
    out: &mut ArrayFanout,
) -> (FanoutOptions, bool) {
    let fits = room(board, a, via_ps, neck);
    let mut resolved = opts.clone();
    if !fits.channel && resolved.surface_rings > 1 {
        out.diagnostics.push(format!(
            "{}: no trace fits between balls at {} µm pitch; only ring 0 escapes on the surface",
            a.refdes,
            a.pitch_x.min(a.pitch_y) / UM
        ));
        resolved.surface_rings = 1;
    }
    let auto = opts.style == FanoutStyle::Auto;
    if auto {
        let (style, note) = choose_style(board, a, fits);
        resolved.style = style;
        out.diagnostics.extend(note);
    }
    let mut vippo = resolved.style == FanoutStyle::ViaInPad;
    // An explicit via-in-pad request is limited to fine pitch; one chosen automatically is
    // already justified by the geometry.
    if vippo && !auto && a.pitch_x.max(a.pitch_y) > resolved.vippo_max_pitch {
        out.diagnostics.push(format!(
            "{}: pitch {} µm is above the via-in-pad limit {} µm; using dog-bones",
            a.refdes,
            a.pitch_x.max(a.pitch_y) / UM,
            resolved.vippo_max_pitch / UM
        ));
        vippo = false;
    }
    if vippo {
        let pad_ps = board.pad(a.balls[0].pad).padstack;
        if !board.rules.allow_via_in_pad && !board.padstack(pad_ps).allow_via_in_pad {
            out.diagnostics.push(format!("{}: via-in-pad is not allowed by the rules; using dog-bones", a.refdes));
            vippo = false;
        }
    }
    (resolved, vippo)
}

/// Both balls of a differential pair escape to one side: of the two balls' sides, the
/// one facing where the pair goes (its pads on other parts), else the one closer for both.
fn pair_sides(board: &Board, ctx: &mut Ctx<'_>) {
    let a = ctx.a;
    for k in 0..a.balls.len() {
        let Some(m) = ctx.partner[k].filter(|&m| m > k) else { continue };
        let (sk, sm) = (ctx.sides[k], ctx.sides[m]);
        if sk != sm {
            // Cosine between the side and the direction to the far end, in percent.
            let facing = |s: Side| {
                far_end(board, a, k).map_or(0, |d| {
                    let (vx, vy) = s.vector();
                    ((vx as f64 * d.x as f64 + vy as f64 * d.y as f64) / (d.x as f64).hypot(d.y as f64) * 100.0) as i64
                })
            };
            let key = |s: Side| (-facing(s), ctx.depth(k, s) + ctx.depth(m, s));
            let s = if key(sm) < key(sk) { sm } else { sk };
            ctx.sides[k] = s;
            ctx.sides[m] = s;
        }
    }
}

/// Balls by how they escape.
struct Balls {
    /// Ground and power: dropped to their plane.
    power: Vec<usize>,
    /// Signals past the surface rings (a pair goes through vias when either ball is).
    inner: Vec<usize>,
    /// Signals escaping on the surface, ring by ring, pairs together.
    surf: Vec<usize>,
}

impl Balls {
    fn classify(ctx: &Ctx<'_>) -> Balls {
        let (a, opts) = (ctx.a, ctx.opts);
        let idx = |pred: &dyn Fn(usize, &crate::detect::Ball) -> bool| -> Vec<usize> {
            a.balls.iter().enumerate().filter(|&(k, b)| pred(k, b)).map(|(k, _)| k).collect()
        };
        // A pair escapes the same way: through vias when either ball is past the surface rings.
        let deep = |k: usize| {
            let ring = |k: usize| a.balls[k].ring;
            ring(k) >= opts.surface_rings || ctx.partner[k].is_some_and(|m| ring(m) >= opts.surface_rings)
        };
        let power = idx(&|_, b| matches!(b.role, BallRole::Ground | BallRole::Power));
        let inner = idx(&|k, b| b.role == BallRole::Signal && deep(k));
        let mut surf = idx(&|k, b| b.role == BallRole::Signal && !deep(k));
        surf.sort_by_key(|&k| {
            let b = &a.balls[k];
            (b.ring, ctx.lateral(k), b.row, b.col)
        });
        Balls { power, inner, surf: ctx.pairs_together(surf) }
    }
}

/// Via-in-pad: power balls get stacked microvias down to their plane (or one layer if
/// there is none); inner signals get layers first, then all stacks, so escapes see every
/// stack.
fn via_in_pad_stacks(board: &mut Board, ctx: &Ctx<'_>, layers: &[LayerId], balls: &Balls, p: &mut Progress) {
    let (a, surface) = (ctx.a, ctx.surface);
    let micro = ctx.opts.microvia_padstack.unwrap_or_else(|| ensure_microvia(board, a.ball_size));
    for &k in &balls.power {
        let b = &a.balls[k];
        let Some(net) = b.net else { continue };
        let plane = plane_layer(board, net);
        let target = plane.unwrap_or_else(|| layers.first().copied().unwrap_or(surface));
        p.out.escapes[k].kind = match add_stack(board, micro, b.position, surface, target, net) {
            Some(vias) => EscapeKind::PlaneDrop { vias, plane },
            None => EscapeKind::Failed("microvia stack blocked".into()),
        };
    }
    let ranks = ctx.assign_layers_paired(&balls.inner, layers.len().max(1));
    for (&k, rank) in balls.inner.iter().zip(ranks) {
        let b = &a.balls[k];
        let (Some(net), Some(&layer)) = (b.net, layers.get(rank)) else { continue };
        match add_stack(board, micro, b.position, surface, layer, net) {
            Some(vias) => p.via_escapes.push(ViaEscape { ball: k, start: ctx.node(k), vias, origin: Some(b.position) }),
            None => p.out.escapes[k].kind = EscapeKind::Failed("microvia stack blocked".into()),
        }
    }
}

/// Dog-bones: via sites for power first, then inner signals (pairs side by side); power
/// vias are plane drops, signal vias start inner escapes.
fn dog_bones(board: &mut Board, ctx: &Ctx<'_>, via_ps: PadstackId, balls: &Balls, p: &mut Progress) {
    let needs: Vec<usize> = balls.power.iter().chain(&balls.inner).copied().collect();
    let mut sites = ctx.assign_sites(board, &needs, &balls.surf, via_ps, &p.taken);
    ctx.pair_sites(board, &needs, &mut sites, via_ps, &p.taken);
    for (&k, site) in needs.iter().zip(sites) {
        let b = &ctx.a.balls[k];
        let Some(net) = b.net else { continue };
        let Some(site) = site else {
            p.out.escapes[k].kind = EscapeKind::Failed("no free via site".into());
            continue;
        };
        let Ok(placed) = dog_bone(board, ctx, k, net, site, via_ps) else {
            p.out.escapes[k].kind = EscapeKind::Failed("via site blocked".into());
            continue;
        };
        let Some((t, v)) = placed else { continue };
        p.taken.insert(site);
        p.out.escapes[k].tracks.push(t);
        if b.role == BallRole::Signal {
            p.via_escapes.push(ViaEscape { ball: k, start: site, vias: vec![v], origin: None });
        } else {
            p.out.escapes[k].kind = EscapeKind::PlaneDrop { vias: vec![v], plane: plane_layer(board, net) };
        }
    }
}

/// Places one dog-bone (pad-to-site track and via) for ball `k`: `Err` if the site or
/// the track to it is blocked, `Ok(None)` if the board refused the copper.
fn dog_bone(
    board: &mut Board,
    ctx: &Ctx<'_>,
    k: usize,
    net: NetId,
    site: (i64, i64),
    via_ps: PadstackId,
) -> Result<Option<(TrackId, ViaId)>, ()> {
    let (b, surface) = (&ctx.a.balls[k], ctx.surface);
    let p = ctx.lat.pt(site.0, site.1);
    let widths = Widths::for_net(board, net, surface, ctx.neck);
    if !via_clear(board, via_ps, None, p, net) || !segment_clear(board, surface, net, &widths, b.position, p) {
        return Err(());
    }
    let w = widths.of(board, b.position, p);
    match (board.add_track(net, surface, b.position, p, w, LOCK), board.add_via(net, p, via_ps, None, LOCK)) {
        (Ok(t), Ok(v)) => Ok(Some((t, v))),
        _ => Ok(None),
    }
}

/// Sides with a via beyond the outside line: escapes there try to end past it.
fn fence(ctx: &mut Ctx<'_>, taken: &HashSet<(i64, i64)>) {
    let fenced: Vec<Side> = Side::ALL
        .into_iter()
        .filter(|&s| {
            let (di, dj) = ctx.lat.towards(s);
            let (axis_i, line) = ctx.lat.goal_line(s);
            taken.iter().any(|&(i, j)| if axis_i { (i - line) * di > 0 } else { (j - line) * dj > 0 })
        })
        .collect();
    if !fenced.is_empty() {
        ctx.lat_out = Some(ctx.lat.extended(&fenced, 2));
    }
}

/// Surface escapes in order (a pair's second ends beside the first); returns the balls
/// that could not escape on the surface.
fn surface_escapes(board: &mut Board, ctx: &Ctx<'_>, surf: &[usize], p: &mut Progress) -> Vec<usize> {
    let mut fallback = Vec::new();
    for &k in surf {
        let near = ctx.partner[k].and_then(|m| p.ends.get(&m).copied());
        match ctx.escape(board, k, ctx.node(k), &[ctx.surface], None, near) {
            Some(e) => {
                p.ends.insert(k, e.end);
                p.out.escapes[k].kind = EscapeKind::Surface;
                p.out.escapes[k].tracks = e.tracks;
                p.out.escapes[k].terminal = e.terminal;
            }
            None => fallback.push(k),
        }
    }
    fallback
}

/// Surface escapes that failed go through a via instead: a dog-bone, or with via-in-pad a
/// microvia stack in the pad down to the inner layer its ring would get.
fn fall_back(
    board: &mut Board,
    ctx: &Ctx<'_>,
    layers: &[LayerId],
    vippo: bool,
    via_ps: Option<PadstackId>,
    fallback: &[usize],
    p: &mut Progress,
) {
    let a = ctx.a;
    match (vippo, via_ps) {
        (false, Some(via_ps)) => {
            let sites = ctx.assign_sites(board, fallback, &[], via_ps, &p.taken);
            for (&k, site) in fallback.iter().zip(sites) {
                let (Some(net), Some(site)) = (a.balls[k].net, site) else {
                    p.out.escapes[k].kind = EscapeKind::Failed("surface escape blocked and no free via site".into());
                    continue;
                };
                match dog_bone(board, ctx, k, net, site, via_ps) {
                    Err(()) => {
                        p.out.escapes[k].kind =
                            EscapeKind::Failed("surface escape blocked and via site blocked".into());
                    }
                    Ok(Some((t, v))) => {
                        p.taken.insert(site);
                        p.out.escapes[k].tracks.push(t);
                        p.via_escapes.push(ViaEscape { ball: k, start: site, vias: vec![v], origin: None });
                    }
                    Ok(None) => {}
                }
            }
        }
        (true, _) => {
            // Then an inner escape like any other stack.
            let micro = ctx.opts.microvia_padstack.unwrap_or_else(|| ensure_microvia(board, a.ball_size));
            let ranks = ctx.assign_layers_paired(fallback, layers.len().max(1));
            for (&k, rank) in fallback.iter().zip(ranks) {
                let b = &a.balls[k];
                let (Some(net), Some(&layer)) = (b.net, layers.get(rank)) else {
                    p.out.escapes[k].kind = EscapeKind::Failed("surface escape blocked".into());
                    continue;
                };
                match add_stack(board, micro, b.position, ctx.surface, layer, net) {
                    Some(vias) => {
                        p.via_escapes.push(ViaEscape { ball: k, start: ctx.node(k), vias, origin: Some(b.position) })
                    }
                    None => {
                        p.out.escapes[k].kind =
                            EscapeKind::Failed("surface escape blocked and microvia stack blocked".into())
                    }
                }
            }
        }
        _ => {
            for &k in fallback {
                p.out.escapes[k].kind = EscapeKind::Failed("surface escape blocked".into());
            }
        }
    }
}

/// Inner escapes from the vias: each gets a preferred layer (by ring; with via-in-pad the
/// layer its stack ends on), tried first, then the others nearest first; a pair's second
/// escape follows the first's layer. An escape that finds no way out ends at its via.
fn inner_escapes(board: &mut Board, ctx: &Ctx<'_>, layers: &[LayerId], vippo: bool, p: &mut Progress) {
    let (a, surface) = (ctx.a, ctx.surface);
    let via_escapes = &p.via_escapes;
    let entries: Vec<usize> = via_escapes.iter().map(|e| e.ball).collect();
    let ranks = if vippo {
        // Stacks already end on their layer; recover the rank from it.
        via_escapes
            .iter()
            .map(|e| {
                let last = e.vias.last().map(|&v| board.via(v).layers.last().unwrap_or(surface)).unwrap_or(surface);
                layers.iter().position(|&l| l == last).unwrap_or(0)
            })
            .collect()
    } else {
        // Both balls of a pair escape on one layer (the shallower of their two).
        ctx.assign_layers_paired(&entries, layers.len())
    };
    let mut by_ball: Vec<usize> = via_escapes.iter().map(|e| e.ball).collect();
    let rank_of: HashMap<usize, usize> = via_escapes.iter().zip(&ranks).map(|(e, &r)| (e.ball, r)).collect();
    by_ball.sort_by_key(|&k| {
        let b = &a.balls[k];
        (rank_of[&k], b.ring, ctx.lateral(k), b.row, b.col)
    });
    let index: HashMap<usize, usize> = via_escapes.iter().enumerate().map(|(n, e)| (e.ball, n)).collect();
    let order: Vec<usize> = ctx.pairs_together(by_ball).into_iter().map(|k| index[&k]).collect();
    // Layer each pair's first escape actually took, so the second follows it.
    let mut escaped_on: HashMap<usize, LayerId> = HashMap::new();
    for n in order {
        let ViaEscape { ball: k, start, ref vias, origin } = p.via_escapes[n];
        let mut try_layers: Vec<LayerId> = Vec::new();
        if vippo {
            // Only layers the stack reaches.
            let deepest = ranks[n];
            try_layers.push(layers[deepest]);
            try_layers.extend(layers[..deepest].iter().rev());
        } else {
            let pref = ranks[n];
            let mut others: Vec<usize> = (0..layers.len()).filter(|&r| r != pref).collect();
            others.sort_by_key(|&r| ((r as i64 - pref as i64).abs(), r));
            try_layers.push(layers[pref]);
            try_layers.extend(others.into_iter().map(|r| layers[r]));
        }
        let partner = ctx.partner[k];
        if let Some(l) = partner.and_then(|m| escaped_on.get(&m).copied()) {
            if let Some(pos) = try_layers.iter().position(|&x| x == l) {
                try_layers.remove(pos);
                try_layers.insert(0, l);
            }
        }
        let near = partner.and_then(|m| p.ends.get(&m).copied());
        let escape = &mut p.out.escapes[k];
        match ctx.escape(board, k, start, &try_layers, origin, near) {
            Some(Escaped { layer, tracks, terminal, end }) => {
                p.ends.insert(k, end);
                escaped_on.insert(k, layer);
                escape.tracks.extend(tracks);
                escape.terminal = terminal;
                escape.kind = if vippo {
                    EscapeKind::ViaInPad { vias: vias.clone(), layer }
                } else {
                    EscapeKind::DogBone { via: vias[0], layer }
                };
            }
            None => {
                escape.kind = EscapeKind::ViaOnly { vias: vias.clone() };
                escape.terminal = vias.last().map(|&v| Terminal {
                    point: board.via(v).position,
                    layer: board.via(v).layers.last().unwrap_or(surface),
                });
            }
        }
    }
}

/// Fans out every array in `arrays` (in order), mutating the board.
pub fn fanout(board: &mut Board, arrays: &[BgaArray], opts: &FanoutOptions) -> Vec<ArrayFanout> {
    let before: std::collections::HashSet<_> = board.vias().map(|(id, _)| id).collect();
    let out = arrays.iter().map(|a| fanout_array(board, a, opts)).collect();
    // A plane drop under a decoupling capacitor on the far side is via-in-pad.
    router_core::drc::seal_vias_in_pads(board, |id, _| !before.contains(&id));
    out
}
