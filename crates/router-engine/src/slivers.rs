//! Thin places of pours (`PourSliver`), on a finished board.
//!
//! [`cover_slivers`] finds where the EDA tool's refill leaves a pour narrower than
//! [`WIDTH`] (`router_core::pieces::refilled`): slivers, thin all over, and necks between
//! wider parts. Where a plain unlocked track beside a neck can be shoved off so that the neck
//! gets wide enough, that is done. Else a rule area that keeps pours out is laid over the thin
//! copper: a sliver's whole, a neck's only the neck, so the wide parts stay.
//!
//! An area is laid only where the parts each keep their own joint to the rest of the net: no
//! island more, no pour losing more than the area covers, no DRC kind of the whole board up
//! (starved thermals, return paths). Never on a reference plane, nor beside a trace that needs
//! its return copper there. Pieces with many necks are left: a rule area for each would be a
//! drawing of its own, and a wider minimum width of the zone says the same in one number.

use std::collections::{BTreeMap, HashSet};

use router_core::board::FixedState;
use router_core::drc;
use router_core::geom::Polygon;
use router_core::ids::{ItemRef, NetId, TrackId};
use router_core::layer::{LayerKind, LayerSet};
use router_core::pieces::{REFILL_CELL, Refilled, ThinPour, refilled};
use router_core::units::Coord;
use router_core::{Board, LayerId, NetKind, Point, Shape};

use crate::clean::{Kinds, kinds_of};
use crate::optimize::{copper_islands_of, islands_of};
use crate::pour_edges::{by_tight_pad, tight_pads};

/// Narrowest copper a pour should have (nm), as `PourSliver` and the board checker ask.
const WIDTH: Coord = 400_000;
/// Necks of one piece covered at most.
const MAX_NECKS: usize = 6;
/// Areas laid at most.
const MAX_AREAS: usize = 60;
/// Largest area (nm²) over one neck or sliver.
const MAX_AREA: i128 = 6_000_000_000_000;
/// How far an area goes past the cells it covers (nm). With it the copper left beside it is
/// far narrower than any zone's minimum width.
const GROW: Coord = 100_000;
/// Copper of nets that need their return path keeps this far (nm) from an area, on its layer
/// and the next ones.
const RETURN_ROOM: Coord = 500_000;
/// Copper (mm²) of a part cut off that may go with a neck: nothing joins it.
const LOSS_MM2: f64 = 1.0;
/// Smallest part (mm²) a neck is cut off: a speck left is a sliver of its own.
const PART_MM2: f64 = 0.1;
/// A pour is in no more pieces of this size (mm²) after than before: covering a neck may part
/// a corner from it, never cut it apart.
const PIECE_MM2: f64 = 10.0;
/// Shoves tried (nm) to widen a neck.
const SHOVES: [Coord; 3] = [100_000, 200_000, 300_000];
const SHOVE_DEPTH: usize = 2;

/// Why a thin place stays.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Kept {
    /// On a reference plane, or beside a trace that needs its return copper there.
    Reference,
    /// Its piece hangs together by too many necks.
    ManyNecks,
    /// A neck of a supply's pour, which may carry its current.
    Supply,
    /// Too large, no simple shape covers it alone, or specks would be left.
    Shape,
    /// Without it copper of the net would be an island or lost, or the pour cut apart.
    Joint,
    /// Another DRC kind would grow, or a pad that can spare no thermal spoke is near.
    Worse,
    /// The areas laid are as many as may be.
    Areas,
}

/// What [`cover_slivers`] did.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Slivers {
    /// Areas without pours the design has, which the pours were not judged by before.
    pub heeded: usize,
    /// Thin pieces found, and left.
    pub before: usize,
    pub after: usize,
    /// `PourSliver` warnings before (the design's areas heeded) and after.
    pub warned: (usize, usize),
    /// Necks widened by a shove.
    pub shoved: usize,
    /// Rule areas laid.
    pub areas: usize,
    /// The pieces left, by why.
    pub left: BTreeMap<Kept, usize>,
}

/// Widens or covers the thin places of the pours (see the module). Moves only `Unfixed` tracks;
/// the areas laid are on `Board::pour_keepouts` too, after the design's own.
pub fn cover_slivers(board: &mut Board, snap: Coord) -> Slivers {
    router_core::memo::with_memo(|| cover(board, snap.max(1)))
}

/// Pads that can spare no spoke ([`tight_pads`]).
type Tight = [(NetId, LayerId, Shape)];

struct Now {
    kinds: Kinds,
    islands: Vec<(usize, usize)>,
    /// The pours, by the order of `Board::copper_areas`.
    pours: Vec<Refilled>,
}

impl Now {
    fn of(board: &Board, nets: &[NetId]) -> Now {
        Now { kinds: kinds_of(&drc::check(board)), islands: islands(board, nets), pours: refilled(board, WIDTH, None) }
    }
}

fn islands(b: &Board, nets: &[NetId]) -> Vec<(usize, usize)> {
    nets.iter().map(|&n| (islands_of(b, n), copper_islands_of(b, n))).collect()
}

/// Thin pieces of `pours`, all or those on `layer`.
fn thin_on(pours: &[Refilled], layer: Option<LayerId>) -> usize {
    pours.iter().filter(|z| layer.is_none_or(|l| z.layer == l)).map(|z| z.thin.len()).sum()
}

fn cover(board: &mut Board, snap: Coord) -> Slivers {
    let started = std::time::Instant::now();
    let mut out = Slivers { heeded: board.heed_pour_areas(), ..Slivers::default() };
    let poured: Vec<NetId> =
        board.zones().map(|(_, z)| z.net).collect::<std::collections::BTreeSet<_>>().into_iter().collect();
    let tight = tight_pads(board, 1);
    let mut now = Now::of(board, &poured);
    let mut thin: Vec<ThinPour> = now.pours.iter().flat_map(|z| z.thin.iter().cloned()).collect();
    out.before = thin.len();
    let warned = |now: &Now| now.kinds.get(&(false, drc::ViolationKind::PourSliver)).copied().unwrap_or(0);
    out.warned.0 = warned(&now);
    // The simplest first: what they leave is what the others are judged on.
    thin.sort_by(|a, b| a.necks.len().cmp(&b.necks.len()).then(a.area.total_cmp(&b.area)));
    for t in &thin {
        let why = 'done: {
            if let Some(why) = barred(board, t) {
                break 'done Some(why);
            }
            if t.parts > 0 && widen(board, t, snap, &poured, &mut now) {
                out.shoved += 1;
                break 'done None;
            }
            if out.areas + t.necks.len() > MAX_AREAS {
                break 'done Some(Kept::Areas);
            }
            match lay(board, t, &poured, &tight, &mut now) {
                Ok(n) => {
                    out.areas += n;
                    None
                }
                Err(why) => Some(why),
            }
        };
        let at = t.necks.first().and_then(|n| n.across.first()).copied().unwrap_or(Point::ORIGIN);
        tracing::debug!(target: "slivers", net = %board.net(t.net).name, layer = t.layer.idx(), parts = t.parts,
            necks = t.necks.len(), area = t.area, at = ?board.at_mm(at), left = ?why, "thin pour");
        if let Some(why) = why {
            *out.left.entry(why).or_default() += 1;
        }
    }
    out.after = thin_on(&now.pours, None);
    out.warned.1 = warned(&now);
    tracing::info!(
        phase = "slivers",
        heeded = out.heeded,
        before = out.before,
        after = out.after,
        warned = ?out.warned,
        shoved = out.shoved,
        areas = out.areas,
        left = ?out.left,
        elapsed_ms = started.elapsed().as_secs_f64() * 1e3,
        "thin places of the pours widened or covered"
    );
    out
}

/// Why `t` is not touched at all.
fn barred(board: &Board, t: &ThinPour) -> Option<Kept> {
    let st = board.stackup();
    let reference =
        |l: LayerId| st.layer(l).kind != LayerKind::Signal || st.all().iter().any(|k| st.return_planes(k).contains(&l));
    let ground = board.net(t.net).kind == NetKind::Ground;
    let outer = t.layer.idx() == 0 || t.layer.idx() + 1 == st.len();
    if reference(t.layer) || (ground && !outer) {
        return Some(Kept::Reference);
    }
    if t.necks.len() > MAX_NECKS {
        return Some(Kept::ManyNecks);
    }
    // A supply's current may take the neck; ground's has the planes.
    (!ground && t.parts > 0).then_some(Kept::Supply)
}

/// The board after a change around `t`, if there it has a thin piece less and is no worse
/// otherwise. `covered`: the area (mm²) no pour may enter any more.
fn better(trial: &Board, t: &ThinPour, nets: &[NetId], now: &Now, covered: f64) -> Result<Now, Kept> {
    // Shoves move copper on one layer and areas are on one: the other layers' pours stay.
    let on = refilled(trial, WIDTH, Some(t.layer));
    if thin_on(&on, None) >= thin_on(&now.pours, Some(t.layer)) {
        return Err(Kept::Shape);
    }
    // Nor one the tool might find thin.
    let nearly = |p: &[Refilled]| p.iter().filter(|z| z.layer == t.layer).map(|z| z.nearly).sum::<usize>();
    if nearly(&on) > nearly(&now.pours) {
        return Err(Kept::Shape);
    }
    let was = |z: &Refilled| now.pours.iter().find(|o| o.zone == z.zone);
    let worse = |z: &Refilled, o: &Refilled| {
        z.total < o.total - covered - LOSS_MM2 || z.larger(PIECE_MM2) > o.larger(PIECE_MM2)
    };
    if on.iter().any(|z| was(z).is_some_and(|o| worse(z, o))) {
        return Err(Kept::Joint);
    }
    let islands = islands(trial, nets);
    if islands.iter().zip(&now.islands).any(|(a, b)| a.0 > b.0 || a.1 > b.1) {
        return Err(Kept::Joint);
    }
    let kinds = kinds_of(&drc::check(trial));
    let up: Vec<_> = kinds.iter().filter(|(k, n)| **n > now.kinds.get(k).copied().unwrap_or(0)).collect();
    if !up.is_empty() {
        tracing::debug!(target: "slivers", ?up, "refused");
        return Err(Kept::Worse);
    }
    let others = now.pours.iter().filter(|z| z.layer != t.layer).cloned();
    let pours = others.chain(on).collect();
    Ok(Now { kinds, islands, pours })
}

/// Shoves a plain track beside a neck of `t` off, if that makes the piece whole.
fn widen(board: &mut Board, t: &ThinPour, snap: Coord, nets: &[NetId], now: &mut Now) -> bool {
    let [neck] = t.necks.as_slice() else { return false };
    let mid = middle(&neck.across);
    let reach = WIDTH + board.rules.max_clearance();
    let mut near: Vec<(TrackId, Point)> = Vec::new();
    for it in board.query_rect(t.layer, Shape::circle(mid, reach).bbox()) {
        let ItemRef::Track(id) = it else { continue };
        let tr = board.track(id);
        if tr.net == t.net || tr.fixed != FixedState::Unfixed || crate::keeps_shape(board, tr.net).is_some() {
            continue;
        }
        let d = tr.seg.b - tr.seg.a;
        // The two steps square to it; the one away from the neck.
        let side = Point::new(-d.y.signum(), d.x.signum());
        let away = side.dot(mid - tr.seg.a);
        near.push((id, if away > 0 { -side } else { side }));
    }
    near.sort_unstable();
    for (id, side) in near {
        for need in SHOVES {
            let mut trial = board.clone();
            if !crate::shove::try_shove(&mut trial, id, side, need, SHOVE_DEPTH, snap) {
                break;
            }
            if let Ok(next) = better(&trial, t, nets, now, 0.0) {
                *now = next;
                *board = trial;
                return true;
            }
        }
    }
    false
}

fn middle(pts: &[Point]) -> Point {
    let n = pts.len().max(1) as i64;
    let sum = pts.iter().fold(Point::ORIGIN, |a, &p| a + p);
    let mean = Point::new(sum.x / n, sum.y / n);
    pts.iter().copied().min_by_key(|p| (*p - mean).norm2()).unwrap_or(mean)
}

/// Lays an area over each neck of `t` (over all of it where it is thin all over); how many.
fn lay(board: &mut Board, t: &ThinPour, nets: &[NetId], tight: &Tight, now: &mut Now) -> Result<usize, Kept> {
    // Copper wide enough of any pour on the layer is not for covering: the whole neck where a
    // simple shape has none of that, else only across it.
    let mut last = Kept::Shape;
    if t.parts > 0 && t.necks.iter().any(|n| n.part < PART_MM2) {
        return Err(last);
    }
    for whole in [true, false] {
        if !whole && t.parts == 0 {
            break;
        }
        let shapes: Option<Vec<Polygon>> =
            t.necks.iter().map(|n| Polygon::hull(if whole { &n.along } else { &n.across }, GROW)).collect();
        let Some(shapes) = shapes else { return Err(Kept::Shape) };
        if shapes.iter().any(|s| s.signed_area2().abs() / 2 > MAX_AREA) {
            continue;
        }
        if shapes.iter().any(|s| beside_return(board, t.layer, s)) {
            last = Kept::Reference;
            continue;
        }
        if shapes.iter().any(|s| by_tight_pad(tight, t.net, t.layer, &Shape::polygon(s.clone()))) {
            last = Kept::Worse;
            continue;
        }
        let mut trial = board.clone();
        for s in &shapes {
            let name = free_name(&trial);
            if trial.add_pour_area(&name, s.clone(), LayerSet::single(t.layer)).is_err() {
                return Err(Kept::Shape);
            }
        }
        // What the areas cover of the thin copper; more is wide copper lost.
        let cells: HashSet<Point> =
            t.necks.iter().flat_map(|n| if whole { &n.along } else { &n.across }).copied().collect();
        let covered = cells.len() as f64 * (REFILL_CELL as f64 / 1e6).powi(2);
        match better(&trial, t, nets, now, covered) {
            Ok(next) => {
                *now = next;
                *board = trial;
                return Ok(shapes.len());
            }
            Err(why) => last = why,
        }
    }
    Err(last)
}

/// Whether copper of a net that keeps its shape is near `area` on `layer` or the next ones.
fn beside_return(board: &Board, layer: LayerId, area: &Polygon) -> bool {
    let shape = Shape::polygon(area.clone());
    let next = |l: LayerId| l.idx().abs_diff(layer.idx()) <= 1;
    board.stackup().all().iter().filter(|&l| next(l)).any(|l| {
        board.query_rect(l, shape.bbox().inflate(RETURN_ROOM)).any(|it| {
            matches!(it, ItemRef::Track(_))
                && board.item_net(it).is_some_and(|n| crate::keeps_shape(board, n).is_some())
                && board.item_shape(it, l).is_some_and(|s| !s.clearance_ok(&shape, RETURN_ROOM))
        })
    })
}

/// A name no area of the board has yet.
fn free_name(board: &Board) -> String {
    let has = |n: &str| {
        board.pour_keepouts.iter().any(|k| k.name.as_deref() == Some(n)) || board.rule_areas.iter().any(|a| a.name == n)
    };
    (1..).map(|k| format!("NO_POUR_SLIVER_{k}")).find(|n| !has(n)).unwrap_or_default()
}
