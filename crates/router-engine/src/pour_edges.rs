//! Supply pours whose edge bends round ground vias (`PourEdgeWrap`), on a finished board.
//!
//! Most such vias are stitching the design laid without looking at where its rails end.
//! [`clear_pour_edges`] takes those off that nothing needs, slides the others clear to a legal
//! place near by, and slides ground drops (a via on a stub from a pad) as the optimiser does
//! with the router's own (`wrap`). Vias at a pour's outer edge come before those in mid-pour
//! (`drc::layout::at_pour_edge`).
//!
//! What a ground via may be needed for is asked first ([`Role`]): one that serves a high-speed
//! net's via, a capacitor, the board edge's fence or a pad stays as it is. A free stitching via
//! goes only if every place of the ground pours it tied down has another stitch in the same
//! piece of pour as near as λ/20 stitching asks, and no piece loses its last joint. Every change
//! is kept only if ground stays joined, no pour loses copper or falls apart as the EDA tool
//! refills it (`router_core::pieces`) and no DRC kind of the whole board grows.

use std::collections::{BTreeMap, HashMap, HashSet};

use router_core::board::{FixedState, Via};
use router_core::drc::{self, ViolationKind as K, layout};
use router_core::fill::Fill;
use router_core::geom::segment::Segment;
use router_core::ids::{ItemRef, NetId, ViaId};
use router_core::pieces::{Refilled, refilled};
use router_core::units::Coord;
use router_core::{Board, LayerId, NetKind, Point, Rect, Shape};

use crate::clean::pours::Whole;
use crate::clean::{Kinds, kinds_of};
use crate::optimize::{copper_islands_of, islands_of};
use crate::wrap;

/// Ground vias this near (nm, centres) a high-speed net's via carry its return current; a
/// class's stitching radius where that is wider.
const RETURN_REACH: Coord = 1_600_000;
/// Ground vias this near (nm) a capacitor's ground pad are its own.
const CAP_REACH: Coord = 1_000_000;
/// Ground vias this near (nm) the board's edge are its stitching fence.
const FENCE: Coord = 2_500_000;
/// A ground pad of this area (nm²) or more is a thermal pad: vias in it stay.
const THERMAL_PAD: i128 = 4_000_000_000_000;
/// A moved via keeps this far (nm) from copper of nets that keep their shape: a ground via
/// beside one leg of a pair loads that leg alone.
const PAIR_ROOM: Coord = 500_000;
/// Slides of a free via tried (nm): 0.4 to 2 mm in 0.2 mm steps.
const SLIDES: std::ops::RangeInclusive<Coord> = 2..=10;
const SLIDE_STEP: Coord = 200_000;
/// A stitch moved this far (nm) at most still counts as near for what it was near before: as
/// many stitches, each about where it was.
const NUDGE: Coord = 1_000_000;
/// Ground vias this near (nm) a pad its pour reaches by few spokes stay, and areas without pours
/// keep off it: what fills the room they leave may take a spoke, and a spoke more or less is a
/// matter of micrometres the raster does not see.
const SPOKE_ROOM: Coord = 1_000_000;
/// Sites tried per via where the nearest is refused.
const SITES: usize = 3;
/// Where the pour ties to its stitches are looked at (nm).
const SAMPLE: Coord = 500_000;
/// Copper (mm²) of a pour that may be a matter of the raster.
const RASTER_MM2: f64 = 0.2;
/// Passes over what is left: a move may make room for another.
const ROUNDS: usize = 3;

/// What a ground via is there for, as far as the board tells.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Role {
    /// Nothing but tying the ground pours together.
    Stitching,
    /// The way from a pad to the planes, by a stub or in the pad.
    Drop,
    /// In a thermal pad, or one of several vias in a pad.
    Pad,
    /// More tracks than one end on it, or one that leads elsewhere than to a pad.
    Joint,
    /// Locked in the design.
    Locked,
    /// Near a high-speed net's via.
    Return,
    /// A capacitor's own.
    Capacitor,
    /// In the board edge's fence.
    Fence,
}

/// What [`clear_pour_edges`] did, and what of `PourEdgeWrap` it left: per role of the via, how
/// many at a pour's edge and in mid-pour.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct EdgeVias {
    /// Free stitching vias taken off.
    pub removed: usize,
    /// Free stitching vias moved (each once, however many steps it took).
    pub slid: usize,
    /// Ground drops moved, counted likewise.
    pub drops: usize,
    /// `PourEdgeWrap` before and after: at an edge, in mid-pour.
    pub before: (usize, usize),
    pub after: (usize, usize),
    pub left: BTreeMap<Role, (usize, usize)>,
}

impl EdgeVias {
    /// Vias taken off or moved.
    pub fn changes(&self) -> usize {
        self.removed + self.slid + self.drops
    }
}

/// Clears ground vias off supply pours' edges, then out of supply pours (see the module). Only
/// `Unfixed` ground vias and the stubs of drops move.
pub fn clear_pour_edges(board: &mut Board, snap: Coord) -> EdgeVias {
    router_core::memo::with_memo(|| Pass::new(board, snap.max(1)).run(board))
}

/// A change to one via.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Move {
    Remove(ViaId),
    /// To the nearest place that will do, or the one after so many nearer.
    Slide(ViaId, usize),
    Drop(ViaId, usize),
}

struct Pass {
    snap: Coord,
    grounds: Vec<NetId>,
    /// Ground vias that keep their place, with why (their neighbours do not move).
    roles: HashMap<ViaId, Role>,
    whole: Whole,
    tight: Vec<(NetId, LayerId, Shape)>,
    /// Every via moved, by what stands there now, as it was before its first move: a second one
    /// is measured from there, so steps do not add up to more than one may be.
    homes: HashMap<ViaId, Via>,
    /// Ground's pours on the signal layers, as they are.
    poured: Vec<Refilled>,
    cur: Kinds,
    /// `PourEdgeWrap` at an edge and in mid-pour.
    wraps: (usize, usize),
    islands: Vec<(usize, usize)>,
    /// How far from a stitch a place of a ground pour may be.
    reach: Coord,
    runs: usize,
}

fn islands(b: &Board, nets: &[NetId]) -> Vec<(usize, usize)> {
    nets.iter().map(|&n| (islands_of(b, n), copper_islands_of(b, n))).collect()
}

/// The vias `PourEdgeWrap` names, with whether they stand at the edge of some pour.
fn wrapped(warnings: &[drc::Violation]) -> BTreeMap<ViaId, bool> {
    let mut out = BTreeMap::new();
    for v in warnings.iter().filter(|v| v.kind == K::PourEdgeWrap) {
        if let ItemRef::Via(id) = v.a {
            *out.entry(id).or_insert(false) |= layout::at_pour_edge(v);
        }
    }
    out
}

/// `PourEdgeWrap` at an edge and in mid-pour.
fn count(warnings: &[drc::Violation]) -> (usize, usize) {
    let of = |edge| warnings.iter().filter(|v| v.kind == K::PourEdgeWrap && layout::at_pour_edge(v) == edge).count();
    (of(true), of(false))
}

/// The role of every ground via, the pours aside.
fn roles(board: &Board, grounds: &[NetId]) -> HashMap<ViaId, Role> {
    let vias: Vec<(ViaId, &Via)> = board.vias().filter(|(_, v)| grounds.contains(&v.net)).collect();
    let mut out: HashMap<ViaId, Role> = vias.iter().map(|&(id, v)| (id, bare_role(board, id, v))).collect();
    let mut set = |id: ViaId, role: Role| {
        let r = out.entry(id).or_insert(role);
        // What a via is joined to says more than what it is near, where that keeps it too.
        if matches!(r, Role::Stitching | Role::Drop) {
            *r = role;
        }
    };
    // The board's edge.
    let edges: Vec<Segment> = board.outline().edges().collect();
    for &(id, v) in &vias {
        if edges.iter().any(|e| e.dist_to_point(v.position) < FENCE as f64) {
            set(id, Role::Fence);
        }
    }
    // Vias of nets that keep their shape: those near, and the nearest wherever it is.
    let within = |at: Point, r: Coord| {
        vias.iter().filter(move |(_, v)| (v.position - at).norm2() <= (r as i128).pow(2)).map(|x| x.0)
    };
    for (_, v) in board.vias().filter(|(_, v)| crate::keeps_shape(board, v.net).is_some()) {
        let asked = board.rules.class(board.net(v.net).class).require_stitching_via_radius.unwrap_or(0);
        within(v.position, asked.max(RETURN_REACH)).for_each(|id| set(id, Role::Return));
        if let Some(near) = vias.iter().min_by_key(|(_, g)| (g.position - v.position).norm2()) {
            set(near.0, Role::Return);
        }
    }
    // Capacitors' ground pads: those near, and the nearest within a drop's reach.
    for (_, comp) in board.components().filter(|&(c, _)| drc::is_capacitor(board, c)) {
        for &p in comp.pads.iter().filter(|&&p| board.pad(p).net.is_some_and(|n| grounds.contains(&n))) {
            let pad = board.pad(p);
            let far = |v: &Via| {
                let dot = Shape::circle(v.position, 0);
                pad.shapes.iter().map(|(_, s)| s.gap(&dot)).fold(f64::INFINITY, f64::min)
            };
            vias.iter().filter(|(_, v)| far(v) <= CAP_REACH as f64).for_each(|x| set(x.0, Role::Capacitor));
            let near = vias.iter().map(|&(id, v)| (far(v), id)).min_by(|a, b| a.0.total_cmp(&b.0));
            if let Some((_, id)) = near.filter(|x| x.0 <= drc::DECAP_REACH as f64) {
                set(id, Role::Capacitor);
            }
            drc::pad_drop_vias(board, p).into_iter().for_each(|(id, _)| set(id, Role::Capacitor));
        }
    }
    out
}

/// The shapes of the pads that reach a pour of theirs through at most `spare` spokes or
/// tracks more than they need, by net and layer.
pub(crate) fn tight_pads(board: &Board, spare: usize) -> Vec<(NetId, LayerId, Shape)> {
    let few = |t: &drc::ThermalPad| t.spokes_reached() <= drc::MIN_RESOLVED_SPOKES + spare;
    let pads = drc::thermal_pads(board).into_iter().filter(few);
    pads.filter_map(|t| Some((t.net, t.layer, board.pad(t.pad).shape_on(t.layer)?.clone()))).collect()
}

/// Whether `shape` on `layer` is within [`SPOKE_ROOM`] of a pad of `net` of [`tight_pads`].
pub(crate) fn by_tight_pad(pads: &[(NetId, LayerId, Shape)], net: NetId, layer: LayerId, shape: &Shape) -> bool {
    pads.iter().any(|(n, l, s)| (*n, *l) == (net, layer) && !s.clearance_ok(shape, SPOKE_ROOM))
}

/// The role of a ground via by what it is joined to.
fn bare_role(board: &Board, id: ViaId, v: &Via) -> Role {
    if v.fixed != FixedState::Unfixed {
        return Role::Locked;
    }
    // Pads of ground over or under it, whether it spans their layer or not.
    let dot = Shape::circle(v.position, layout::padstack_radius(board, v.padstack));
    let mut pads = HashSet::new();
    let mut tracks = false;
    for l in board.stackup().all().iter() {
        for it in board.query_rect(l, dot.bbox()) {
            let ours = board.item_net(it) == Some(v.net) && board.item_shape(it, l).is_some_and(|s| s.intersects(&dot));
            match it {
                ItemRef::Pad(p) if ours => {
                    pads.insert(p);
                }
                ItemRef::Track(_) if ours => tracks = true,
                _ => {}
            }
        }
    }
    if pads.is_empty() && !tracks {
        return Role::Stitching;
    }
    let thermal = |p: &router_core::ids::PadId| {
        let inside = |s: &Shape, q: Point| s.contains_point(q);
        board.pad(*p).shapes.iter().any(|(_, s)| {
            let b = s.bbox();
            let others = board.vias().filter(|(o, w)| *o != id && w.net == v.net && inside(s, w.position)).count();
            i128::from(b.width()) * i128::from(b.height()) >= THERMAL_PAD || others > 0
        })
    };
    if pads.iter().any(thermal) {
        return Role::Pad;
    }
    match wrap::drop_of(board, id) {
        Some(_) => Role::Drop,
        None if tracks => Role::Joint,
        None => Role::Pad,
    }
}

impl Pass {
    fn new(board: &Board, snap: Coord) -> Pass {
        let grounds: Vec<NetId> = board.nets().filter(|(_, n)| n.kind == NetKind::Ground).map(|(n, _)| n).collect();
        let report = drc::check(board);
        Pass {
            snap,
            roles: roles(board, &grounds),
            whole: Whole::of(board),
            tight: tight_pads(board, 0),
            homes: HashMap::new(),
            poured: ground_pours(board),
            cur: kinds_of(&report),
            wraps: count(&report.warnings),
            islands: islands(board, &grounds),
            // Two stitches each this near a place are no further apart than asked.
            reach: drc::widest_stitching(board) / 2,
            grounds,
            runs: 0,
        }
    }

    fn run(mut self, board: &mut Board) -> EdgeVias {
        let started = std::time::Instant::now();
        let mut out = EdgeVias { before: self.wraps, ..EdgeVias::default() };
        for round in 0..ROUNDS {
            let mut moves = 0;
            for edge in [true, false] {
                let vias = |b: &Board, role: Role, roles: &HashMap<ViaId, Role>| -> Vec<ViaId> {
                    let all = wrapped(&drc::check(b).warnings).into_iter().filter(|&(_, e)| e == edge);
                    all.map(|x| x.0).filter(|v| roles.get(v) == Some(&role)).collect()
                };
                let free: Vec<Move> = vias(board, Role::Stitching, &self.roles).into_iter().map(Move::Remove).collect();
                let gone = self.settle(board, &free);
                out.removed += gone;
                moves += gone;
                for site in 0..SITES {
                    let left = vias(board, Role::Stitching, &self.roles).into_iter();
                    moves += self.settle(board, &left.map(|v| Move::Slide(v, site)).collect::<Vec<_>>());
                    let left = vias(board, Role::Drop, &self.roles).into_iter();
                    moves += self.settle(board, &left.map(|v| Move::Drop(v, site)).collect::<Vec<_>>());
                }
            }
            let drops = self.homes.keys().filter(|v| self.roles.get(v) == Some(&Role::Drop)).count();
            (out.slid, out.drops) = (self.homes.len() - drops, drops);
            tracing::debug!(target: "pour_edges", round, removed = out.removed, slid = out.slid, drops = out.drops,
                runs = self.runs, "round");
            if moves == 0 {
                break;
            }
        }
        let left = drc::check(board).warnings;
        out.after = count(&left);
        for v in left.iter().filter(|v| v.kind == K::PourEdgeWrap) {
            let ItemRef::Via(id) = v.a else { continue };
            let role = self.roles.get(&id).copied().unwrap_or(Role::Joint);
            let n = out.left.entry(role).or_default();
            *(if layout::at_pour_edge(v) { &mut n.0 } else { &mut n.1 }) += 1;
        }
        tracing::info!(
            phase = "pour_edges",
            removed = out.removed,
            slid = out.slid,
            drops = out.drops,
            before = ?out.before,
            after = ?out.after,
            left = ?out.left,
            judged = self.runs,
            elapsed_ms = started.elapsed().as_secs_f64() * 1e3,
            "ground vias cleared off supply pours (at an edge, in mid-pour)"
        );
        out
    }

    /// Makes the `moves` that hold, all at once if they do, else by halves; how many.
    fn settle(&mut self, board: &mut Board, moves: &[Move]) -> usize {
        // Each on top of those before it, by what needs no DRC.
        let mut trial = board.clone();
        let (mut roles, mut homes) = (self.roles.clone(), self.homes.clone());
        let mut made = Vec::new();
        for &m in moves {
            let was = trial.clone();
            if let Some(new) = self.make(&mut trial, m) {
                let id = via_of(m);
                let home = homes.remove(&id);
                if let Some(new) = new {
                    roles.insert(new, roles[&id]);
                    homes.insert(new, home.unwrap_or_else(|| was.via(id).clone()));
                }
                made.push(m);
            } else {
                trial = was;
            }
        }
        if made.is_empty() {
            return 0;
        }
        match self.judge(board, &trial) {
            Ok((next, wraps)) => {
                (self.cur, self.wraps) = (next, wraps);
                self.islands = islands(&trial, &self.grounds);
                self.whole.moved(board, &trial);
                self.poured = ground_pours(&trial);
                (self.roles, self.homes) = (roles, homes);
                *board = trial;
                made.len()
            }
            Err(why) if made.len() == 1 => {
                tracing::debug!(target: "pour_edges", at = ?board.via(via_of(made[0])).position, change = ?made[0], %why, "refused");
                0
            }
            Err(_) => {
                let (a, b) = made.split_at(made.len() / 2);
                self.settle(board, a) + self.settle(board, b)
            }
        }
    }

    /// `trial`'s DRC kinds and wraps if it has fewer of these than `board` and nothing worse.
    fn judge(&mut self, board: &Board, trial: &Board) -> Result<(Kinds, (usize, usize)), String> {
        let now = islands(trial, &self.grounds);
        if now.iter().zip(&self.islands).any(|(a, b)| a.0 > b.0 || a.1 > b.1) {
            return Err("islands".into());
        }
        let Some(after) = self.whole.after(board, trial) else { return Err("pours".into()) };
        // No more than the raster's doubt off any pour: no small piece may go for its last via.
        if self.whole.now.zones().zip(after.zones()).any(|(a, b)| b.total() < a.total() - RASTER_MM2) {
            return Err("pour lost".into());
        }
        self.runs += 1;
        let report = drc::check(trial);
        let (next, wraps) = (kinds_of(&report), count(&report.warnings));
        let of = |k: &Kinds, x: &(bool, K)| k.get(x).copied().unwrap_or(0);
        let up: Vec<String> = next
            .iter()
            .filter(|(k, n)| **n > of(&self.cur, k))
            .map(|(k, n)| format!("{:?} {} to {n}", k.1, of(&self.cur, k)))
            .collect();
        if !up.is_empty() {
            return Err(up.join(", "));
        }
        // Fewer at an edge, or else fewer in mid-pour; never more in all.
        (wraps < self.wraps).then_some((next, wraps)).ok_or_else(|| "no fewer".into())
    }

    /// Makes `m` on `board` (which is changed only for the better) if what the via ties down
    /// allows: `Some` with the via that took its place, if one did.
    #[allow(clippy::option_option)]
    fn make(&self, board: &mut Board, m: Move) -> Option<Option<ViaId>> {
        let id = via_of(m);
        let v = board.get_via(id)?.clone();
        let dot = Shape::circle(v.position, layout::padstack_radius(board, v.padstack));
        if v.layers.iter().any(|l| by_tight_pad(&self.tight, v.net, l, &dot)) {
            return None;
        }
        let home = self.homes.get(&id).unwrap_or(&v);
        match m {
            Move::Remove(_) => {
                board.remove_via(id);
                self.served(board, home, None).then_some(None)
            }
            Move::Slide(_, skip) => {
                let was = board.clone();
                board.remove_via(id);
                let site = self.site(&was, board, &v, home.position, skip)?;
                let new = wrap::put(board, &v, site)?;
                board.set_via_finish(new, v.finish);
                Some(Some(new))
            }
            Move::Drop(_, skip) => {
                let d = wrap::drop_of(board, id)?;
                let old: HashSet<ViaId> = board.vias().map(|x| x.0).collect();
                let moved = {
                    let stand = self.stand(board);
                    let was = stand(v.position, layout::padstack_radius(board, v.padstack));
                    let near = |p: Point, r: Coord| stand(p, r) < was && self.roomy(board, p, r);
                    wrap::candidate(board, &d, &near, self.snap, skip)?
                };
                *board = moved;
                Some(board.vias().map(|x| x.0).find(|n| !old.contains(n)))
            }
        }
    }

    /// How a ground via of pad radius `r` at a point would stand to the supply pours as they are
    /// now: how many it would be at the edge of, and how many it would touch at all.
    fn stand<'b>(&self, board: &'b Board) -> impl Fn(Point, Coord) -> (usize, usize) + 'b {
        let areas = board.copper_areas();
        let supply = areas.into_iter().filter(|a| a.zone.is_some() && board.net(a.net).kind != NetKind::Ground);
        let fills: Vec<_> = supply.map(|a| (a.outline.bbox(), Fill::shared(board, &a).enclosed())).collect();
        let half = board.rules.limits.min_trace_width / 2;
        move |p, r| {
            let far = r + layout::POUR_EDGE_MARGIN + half;
            let near = fills.iter().filter(|(bb, _)| bb.inflate(far).contains(p)).map(|(_, f)| f.near(p, far));
            near.filter(|n| n.0).fold((0, 0), |(e, n), (_, out)| (e + usize::from(out), n + 1))
        }
    }

    /// Whether `p` keeps [`PAIR_ROOM`] from copper of nets that keep their shape.
    fn roomy(&self, board: &Board, p: Point, r: Coord) -> bool {
        let dot = Shape::circle(p, r);
        let held = |it: ItemRef| board.item_net(it).is_some_and(|n| crate::keeps_shape(board, n).is_some());
        board.stackup().all().iter().all(|l| {
            !board
                .query_rect(l, dot.bbox().inflate(PAIR_ROOM))
                .any(|it| held(it) && board.item_shape(it, l).is_some_and(|s| !s.clearance_ok(&dot, PAIR_ROOM)))
        })
    }

    /// The place nearest `home`, where the free via `v` (taken off `base`) stood at first, that
    /// serves what it did there and stands clearer than it does on `was`, or the one after `skip`
    /// nearer.
    fn site(&self, was: &Board, base: &Board, v: &Via, home: Point, skip: usize) -> Option<Point> {
        let r = layout::padstack_radius(base, v.padstack);
        let stand = self.stand(was);
        let now = stand(v.position, r);
        let to = |d: Coord| d / self.snap * self.snap;
        let sites = SLIDES.flat_map(|k| {
            let d = k * SLIDE_STEP;
            (0..16).map(move |a| {
                let a = std::f64::consts::PI * f64::from(a) / 8.0;
                home + Point::new(to((d as f64 * a.cos()) as Coord), to((d as f64 * a.sin()) as Coord))
            })
        });
        let first = Via { position: home, ..v.clone() };
        let good = |&q: &Point| {
            stand(q, r) < now
                && wrap::fits(base, v, q)
                && v.layers.iter().all(|l| wrap::track_ends(base, v.net, l, q).is_empty())
                && self.roomy(base, q, r)
                && self.served(base, &first, Some(q))
        };
        // Refused places are often beside each other: the next is at least two steps off.
        let mut seen: Vec<Point> = Vec::new();
        for q in sites.filter(good) {
            if seen.iter().any(|s| s.dist(q) < 2.0 * SLIDE_STEP as f64) {
                continue;
            }
            if seen.len() == skip {
                return Some(q);
            }
            seen.push(q);
        }
        None
    }

    /// Whether every place of the ground pours that `v` (not on `now`) tied down has a
    /// stitch within [`Pass::reach`] in its piece of pour yet, one at `moved` counted.
    fn served(&self, now: &Board, v: &Via, moved: Option<Point>) -> bool {
        let near = Rect::from_center(v.position, 4 * self.reach, 4 * self.reach);
        let others: Vec<Point> = stitches(now, v.net).filter(|p| near.contains(*p)).collect();
        let mut pours = self.poured.iter().filter(|z| z.net == v.net && v.layers.contains(z.layer));
        let r = layout::padstack_radius(now, v.padstack) + SAMPLE / 5;
        pours.all(|z| self.tied(z, (v.position, r), &others, moved))
    }

    /// [`Pass::served`] in the zone `z`.
    fn tied(&self, z: &Refilled, (at, pad): (Point, Coord), others: &[Point], moved: Option<Point>) -> bool {
        let Some(piece) = z.piece_at(at) else { return true };
        let others: Vec<Point> = others.iter().copied().filter(|&p| z.piece_at(p) == Some(piece)).collect();
        let k = self.reach / SAMPLE + 1;
        let reach2 = (self.reach as i128).pow(2);
        let moved = moved.filter(|&p| z.piece_at(p) == Some(piece)).map(|p| {
            let by = p.dist(at).ceil() as Coord;
            (p, (i128::from(self.reach + if by <= NUDGE { by } else { 0 })).pow(2))
        });
        (-k..=k).flat_map(|i| (-k..=k).map(move |j| at + Point::new(i * SAMPLE, j * SAMPLE))).all(|p| {
            let mine = (p - at).norm2();
            // Its own spot, places near another stitch, or farther than asked from this one.
            mine > reach2
                || mine <= (pad as i128).pow(2)
                || others.iter().any(|&o| (p - o).norm2() <= reach2)
                || moved.is_some_and(|(o, r2)| (p - o).norm2() <= r2)
                || z.piece_at(p) != Some(piece)
        })
    }
}

/// Ground's pours on the layers that are no planes, as the EDA tool refills them. (A plane has
/// all the board to tie down, and nobody stitches it for its own sake.)
fn ground_pours(board: &Board) -> Vec<Refilled> {
    let st = board.stackup();
    let signal = st.all().iter().filter(|&l| st.layer(l).kind == router_core::layer::LayerKind::Signal);
    let ground = |z: &Refilled| board.net(z.net).kind == NetKind::Ground;
    signal.flat_map(|l| refilled(board, 0, Some(l))).filter(ground).collect()
}

fn via_of(m: Move) -> ViaId {
    match m {
        Move::Remove(v) | Move::Slide(v, _) | Move::Drop(v, _) => v,
    }
}

/// Where `net` ties its pours together: its vias and drilled pads.
fn stitches(board: &Board, net: NetId) -> impl Iterator<Item = Point> + '_ {
    let vias = board.vias().filter(move |(_, v)| v.net == net).map(|(_, v)| v.position);
    let pads = board.pads().filter(move |(_, p)| p.net == Some(net) && p.drill.is_some()).map(|(_, p)| p.position);
    vias.chain(pads)
}
