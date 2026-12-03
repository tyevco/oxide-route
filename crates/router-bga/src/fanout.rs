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

use std::collections::{BTreeMap, HashSet};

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
    /// Short 45° trace to a via at an interstitial site.
    #[default]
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
}

impl Default for FanoutOptions {
    fn default() -> Self {
        FanoutOptions {
            surface_rings: 2,
            style: FanoutStyle::DogBone,
            via_padstack: None,
            microvia_padstack: None,
            vippo_max_pitch: 500 * UM,
            enable_neckdown: true,
            search_budget: 20_000,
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

/// Plane layer carrying `net`.
fn plane_layer(board: &Board, net: NetId) -> Option<LayerId> {
    let name = &board.net(net).name;
    let st = board.stackup();
    st.ids().find(|&l| st.layer(l).kind != LayerKind::Signal && st.layer(l).plane_net.as_deref() == Some(name.as_str()))
}

/// `true` if a via of padstack `ps` (layers `span`) at `p` clears everything.
fn via_clear(board: &Board, ps: PadstackId, span: Option<(LayerId, LayerId)>, p: Point, net: NetId) -> bool {
    board.padstack(ps).shapes.iter().all(|(l, s)| {
        let inside = span.is_none_or(|(a, b)| (a.0.min(b.0)..=a.0.max(b.0)).contains(&l.0));
        !inside || board.clearance_conflicts(&s.translated(p), *l, Some(net), ProbeKind::Via).is_empty()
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
    surface: LayerId,
    neck: bool,
    opts: &'a FanoutOptions,
}

impl Ctx<'_> {
    fn node(&self, k: usize) -> (i64, i64) {
        let b = &self.a.balls[k];
        (2 * b.col as i64, 2 * b.row as i64)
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
            let (di, dj) = self.lat.towards(b.side);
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
            let (di, dj) = self.lat.towards(b.side);
            let widths = Widths::for_net(board, net, self.surface, self.neck);
            let fan = {
                let l = lateral(&self.lat, a, b.row, b.col, b.side);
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
            for rank in 0..n_layers {
                let sn = *slot.entry((rank, b.side)).or_insert_with(|| {
                    let v = g.add_node();
                    let cap = match self.lat.towards(b.side) {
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

    /// Routes an escape from lattice node `start` on the given layers (in order).
    fn escape(
        &self,
        board: &mut Board,
        k: usize,
        start: (i64, i64),
        layers: &[LayerId],
        origin: Option<Point>,
    ) -> Option<(LayerId, Vec<TrackId>, Option<Terminal>)> {
        let b = &self.a.balls[k];
        let net = b.net?;
        for &layer in layers {
            let req = Request {
                layer,
                net,
                widths: Widths::for_net(board, net, layer, self.neck),
                budget: self.opts.search_budget,
            };
            let found = search(board, &self.lat, &req, start, Goal::Side(b.side))
                .or_else(|| search(board, &self.lat, &req, start, Goal::Any));
            if let Some(path) = found {
                let (tracks, term) = self.commit_path(board, net, layer, &path, origin);
                return Some((layer, tracks, term));
            }
        }
        None
    }
}

/// Places stacked span-limited vias from `from` to `to` at `p` (one per adjacent layer pair).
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
    let spans: Vec<(LayerId, LayerId)> = (lo..hi).map(|l| (LayerId(l), LayerId(l + 1))).collect();
    if !spans.iter().all(|&sp| via_clear(board, ps, Some(sp), p, net)) {
        return None;
    }
    let mut vias = Vec::new();
    for sp in spans {
        vias.push(board.add_via(net, p, ps, Some(sp), LOCK).ok()?);
    }
    if from.0 > to.0 {
        vias.reverse();
    }
    Some(vias)
}

fn fanout_array(board: &mut Board, a: &BgaArray, opts: &FanoutOptions) -> ArrayFanout {
    let mut out = ArrayFanout {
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
    };
    if !a.axis_aligned() {
        out.diagnostics.push(format!("{}: rotation is not a multiple of 90°; fanout skipped", a.refdes));
        for e in out.escapes.iter_mut().filter(|e| e.role != BallRole::NoConnect) {
            e.kind = EscapeKind::Failed("array not axis-aligned".into());
        }
        return out;
    }

    // 1. Neck-down.
    let has_courtyard = board.component(a.component).courtyard.is_some();
    if opts.enable_neckdown && board.rules.neckdown.is_some() {
        if has_courtyard {
            board.set_component_neckdown(a.component, true);
        } else {
            out.diagnostics.push(format!("{}: no courtyard, so neck-down cannot apply", a.refdes));
        }
    }
    let neck = board.rules.neckdown.is_some() && has_courtyard && board.component(a.component).neckdown;

    let surface = a.surface;
    let mut layers: Vec<LayerId> = board.stackup().routable().iter().filter(|&l| l != surface).collect();
    layers.sort_by_key(|l| ((l.0 as i32 - surface.0 as i32).abs(), l.0));
    let via_ps = opts.via_padstack.or(board.rules.class(board.rules.default_class()).via_padstack).or_else(|| {
        board
            .padstacks()
            .find(|(_, p)| p.drill.is_some() && p.layers().count() > 1 && p.name.to_ascii_lowercase().contains("via"))
            .map(|(id, _)| id)
    });
    let mut vippo = opts.style == FanoutStyle::ViaInPad;
    if vippo && a.pitch_x.max(a.pitch_y) > opts.vippo_max_pitch {
        out.diagnostics.push(format!(
            "{}: pitch {} µm is above the via-in-pad limit {} µm; using dog-bones",
            a.refdes,
            a.pitch_x.max(a.pitch_y) / UM,
            opts.vippo_max_pitch / UM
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
    let ctx = Ctx { a, lat: Lattice::new(a), surface, neck, opts };
    let idx = |pred: &dyn Fn(&crate::detect::Ball) -> bool| -> Vec<usize> {
        a.balls.iter().enumerate().filter(|(_, b)| pred(b)).map(|(k, _)| k).collect()
    };
    let power = idx(&|b| matches!(b.role, BallRole::Ground | BallRole::Power));
    let inner = idx(&|b| b.role == BallRole::Signal && b.ring >= opts.surface_rings);
    let mut surf = idx(&|b| b.role == BallRole::Signal && b.ring < opts.surface_rings);
    surf.sort_by_key(|&k| {
        let b = &a.balls[k];
        (b.ring, lateral(&ctx.lat, a, b.row, b.col, b.side), b.row, b.col)
    });

    // Via escapes: (ball, start node, vias, exact start point).
    let mut via_escapes: Vec<ViaEscape> = Vec::new();
    let mut taken: HashSet<(i64, i64)> = HashSet::new();

    if vippo {
        let micro = opts.microvia_padstack.unwrap_or_else(|| ensure_microvia(board, a.ball_size));
        // 2–3. Power: stacked microvias down to the plane (or one layer if there is none).
        for &k in &power {
            let b = &a.balls[k];
            let Some(net) = b.net else { continue };
            let plane = plane_layer(board, net);
            let target = plane.unwrap_or_else(|| layers.first().copied().unwrap_or(surface));
            out.escapes[k].kind = match add_stack(board, micro, b.position, surface, target, net) {
                Some(vias) => EscapeKind::PlaneDrop { vias, plane },
                None => EscapeKind::Failed("microvia stack blocked".into()),
            };
        }
        // 5. Layers first, then all stacks, so escapes see every stack.
        let ranks = ctx.assign_layers(&inner, layers.len().max(1));
        for (&k, rank) in inner.iter().zip(ranks) {
            let b = &a.balls[k];
            let (Some(net), Some(&layer)) = (b.net, layers.get(rank)) else { continue };
            match add_stack(board, micro, b.position, surface, layer, net) {
                Some(vias) => {
                    via_escapes.push(ViaEscape { ball: k, start: ctx.node(k), vias, origin: Some(b.position) })
                }
                None => out.escapes[k].kind = EscapeKind::Failed("microvia stack blocked".into()),
            }
        }
    } else if let Some(via_ps) = via_ps {
        // 2. Sites for power first, then inner signals.
        let needs: Vec<usize> = power.iter().chain(&inner).copied().collect();
        let sites = ctx.assign_sites(board, &needs, &surf, via_ps, &taken);
        // 3. Plane drops, then signal dog-bones.
        for (&k, site) in needs.iter().zip(sites) {
            let b = &a.balls[k];
            let Some(net) = b.net else { continue };
            let Some(site) = site else {
                out.escapes[k].kind = EscapeKind::Failed("no free via site".into());
                continue;
            };
            let p = ctx.lat.pt(site.0, site.1);
            let widths = Widths::for_net(board, net, surface, neck);
            if !via_clear(board, via_ps, None, p, net) || !segment_clear(board, surface, net, &widths, b.position, p) {
                out.escapes[k].kind = EscapeKind::Failed("via site blocked".into());
                continue;
            }
            let w = widths.of(board, b.position, p);
            let (Ok(t), Ok(v)) =
                (board.add_track(net, surface, b.position, p, w, LOCK), board.add_via(net, p, via_ps, None, LOCK))
            else {
                continue;
            };
            taken.insert(site);
            out.escapes[k].tracks.push(t);
            if b.role == BallRole::Signal {
                via_escapes.push(ViaEscape { ball: k, start: site, vias: vec![v], origin: None });
            } else {
                out.escapes[k].kind = EscapeKind::PlaneDrop { vias: vec![v], plane: plane_layer(board, net) };
            }
        }
    } else {
        out.diagnostics.push(format!("{}: no via padstack; only surface escapes are possible", a.refdes));
        for &k in power.iter().chain(&inner) {
            out.escapes[k].kind = EscapeKind::Failed("no via padstack".into());
        }
    }

    // 4. Surface escapes; failures fall back to dog-bones.
    let mut fallback = Vec::new();
    for &k in &surf {
        match ctx.escape(board, k, ctx.node(k), &[surface], None) {
            Some((_, tracks, terminal)) => {
                out.escapes[k].kind = EscapeKind::Surface;
                out.escapes[k].tracks = tracks;
                out.escapes[k].terminal = terminal;
            }
            None => fallback.push(k),
        }
    }
    if !fallback.is_empty() {
        match (vippo, via_ps) {
            (false, Some(via_ps)) => {
                let sites = ctx.assign_sites(board, &fallback, &[], via_ps, &taken);
                for (&k, site) in fallback.iter().zip(sites) {
                    let b = &a.balls[k];
                    let (Some(net), Some(site)) = (b.net, site) else {
                        out.escapes[k].kind = EscapeKind::Failed("surface escape blocked and no free via site".into());
                        continue;
                    };
                    let p = ctx.lat.pt(site.0, site.1);
                    let widths = Widths::for_net(board, net, surface, neck);
                    if !via_clear(board, via_ps, None, p, net)
                        || !segment_clear(board, surface, net, &widths, b.position, p)
                    {
                        out.escapes[k].kind = EscapeKind::Failed("surface escape blocked and via site blocked".into());
                        continue;
                    }
                    let w = widths.of(board, b.position, p);
                    if let (Ok(t), Ok(v)) = (
                        board.add_track(net, surface, b.position, p, w, LOCK),
                        board.add_via(net, p, via_ps, None, LOCK),
                    ) {
                        taken.insert(site);
                        out.escapes[k].tracks.push(t);
                        via_escapes.push(ViaEscape { ball: k, start: site, vias: vec![v], origin: None });
                    }
                }
            }
            _ => {
                for &k in &fallback {
                    out.escapes[k].kind = EscapeKind::Failed("surface escape blocked".into());
                }
            }
        }
    }

    // 5–6. Layer assignment and inner escapes.
    if !layers.is_empty() && !via_escapes.is_empty() {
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
            ctx.assign_layers(&entries, layers.len())
        };
        let mut order: Vec<usize> = (0..via_escapes.len()).collect();
        order.sort_by_key(|&n| {
            let b = &a.balls[via_escapes[n].ball];
            (ranks[n], b.ring, lateral(&ctx.lat, a, b.row, b.col, b.side), b.row, b.col)
        });
        for n in order {
            let ViaEscape { ball: k, start, ref vias, origin } = via_escapes[n];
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
            match ctx.escape(board, k, start, &try_layers, origin) {
                Some((layer, tracks, terminal)) => {
                    out.escapes[k].tracks.extend(tracks);
                    out.escapes[k].terminal = terminal;
                    out.escapes[k].kind = if vippo {
                        EscapeKind::ViaInPad { vias: vias.clone(), layer }
                    } else {
                        EscapeKind::DogBone { via: vias[0], layer }
                    };
                }
                None => {
                    out.escapes[k].kind = EscapeKind::ViaOnly { vias: vias.clone() };
                    out.escapes[k].terminal = vias.last().map(|&v| Terminal {
                        point: board.via(v).position,
                        layer: board.via(v).layers.last().unwrap_or(surface),
                    });
                }
            }
        }
    }
    let failed =
        out.escapes.iter().filter(|e| matches!(e.kind, EscapeKind::Failed(_) | EscapeKind::ViaOnly { .. })).count();
    if failed > 0 {
        out.diagnostics.push(format!("{}: {failed} ball(s) without a complete escape", a.refdes));
    }
    out
}

/// Fans out every array in `arrays` (in order), mutating the board.
pub fn fanout(board: &mut Board, arrays: &[BgaArray], opts: &FanoutOptions) -> Vec<ArrayFanout> {
    arrays.iter().map(|a| fanout_array(board, a, opts)).collect()
}
