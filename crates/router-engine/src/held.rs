//! Pours of the nets a partial route holds.
//!
//! A run that routes only some nets (`RouteOptions::nets`) lays their tracks across the
//! zones of nets it does not route, and those nets' copper may not change: a pour the new
//! tracks cut into pieces leaves pads it joined open, and nothing may repair it. Planning
//! cannot see that (it leaves routable-layer pours out: routing cuts them), so it is
//! judged on the routed board, the held zones poured again around the new copper.
//!
//! Pouring a whole zone for every check is what made that slow. [`HeldPours`] rasters each
//! held zone once without the routed nets' copper ([`FillMask::without`]); a check copies
//! the raster, blocks the routed copper there now (or all of it but some items, to find
//! which items cut) and labels the pieces. Where routed copper cuts a held pour, the cells
//! it took, and the pieces it cut off, become a [`PourGuard`]: moves over them cost
//! [`POUR_CUT_FACTOR`] times more (`prefs::held_pour`), so the culprits (and, failing
//! that, all routed nets together) are routed again round those necks or under them
//! (`pathfinder::spare_held_pours`). Guarding the cut-off pieces, not only the cut, keeps a
//! route from crossing a strip of pour again a millimetre further on.

use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};
use std::sync::Arc;

use router_core::board::{CopperArea, FixedState};
use router_core::fill::{Fill, FillMask};
use router_core::geom::{Core, Segment, Shape};
use router_core::ids::{ItemRef, NetId, ZoneId};
use router_core::units::{Coord, UM};
use router_core::{Board, LayerId, Point};

/// Cost multiplier of a planar move over a cell of a held pour that routed copper cut
/// before (and of a via whose pad lands on one, on the via cost): crossing 1 mm of it
/// costs as much as a 10 mm detour or several layer changes under it.
pub(crate) const POUR_CUT_FACTOR: f64 = 10.0;

/// Bucket size of [`PourGuard`]'s cell index.
const BUCKET: Coord = 500 * UM;

/// Cells of held pours that routed copper must not take again, per layer: a move whose
/// track would cover one (its centre line within `reach` of the cell's centre) costs
/// [`POUR_CUT_FACTOR`] times more.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PourGuard {
    cells: BTreeMap<LayerId, HashMap<(i64, i64), Vec<Point>>>,
    /// How far a routed track keeps a pour back from its centre line (half its width,
    /// its void and half the pour's minimum width): the largest seen on the cutting copper.
    reach: Coord,
    count: usize,
}

impl PourGuard {
    /// Adds a cell centre on `layer`; `false` if it was there already.
    pub fn add(&mut self, layer: LayerId, p: Point, reach: Coord) -> bool {
        self.reach = self.reach.max(reach);
        let b = self.cells.entry(layer).or_default().entry(bucket(p)).or_default();
        if b.contains(&p) {
            return false;
        }
        b.push(p);
        self.count += 1;
        true
    }

    /// Number of guarded cells.
    pub fn len(&self) -> usize {
        self.count
    }

    /// `true` if no cell is guarded.
    pub fn is_empty(&self) -> bool {
        self.count == 0
    }

    /// `true` if a track along `a → b` on `layer` would cover a guarded cell.
    pub fn hits(&self, layer: LayerId, a: Point, b: Point) -> bool {
        let Some(map) = self.cells.get(&layer) else { return false };
        let r = self.reach;
        let (lo, hi) = (
            bucket(Point::new(a.x.min(b.x) - r, a.y.min(b.y) - r)),
            bucket(Point::new(a.x.max(b.x) + r, a.y.max(b.y) + r)),
        );
        let seg = Shape { core: if a == b { Core::Point(a) } else { Core::Segment(Segment::new(a, b)) }, inflate: 0 };
        for i in lo.0..=hi.0 {
            for j in lo.1..=hi.1 {
                let Some(ps) = map.get(&(i, j)) else { continue };
                if ps.iter().any(|&p| !seg.clearance_ok(&Shape::circle(p, 0), r)) {
                    return true;
                }
            }
        }
        false
    }
}

fn bucket(p: Point) -> (i64, i64) {
    (p.x.div_euclid(BUCKET), p.y.div_euclid(BUCKET))
}

/// A held net's zones, each rastered without the routed copper.
struct HeldNet {
    net: NetId,
    /// Islands before routing.
    base: usize,
    zones: Vec<HeldZone>,
}

struct HeldZone {
    id: ZoneId,
    area: CopperArea,
    mask: FillMask,
    /// The raster labelled as it is (no routed copper on it).
    bare: Arc<Fill>,
}

/// The routed copper over a held zone on one board: per item, the cells it takes, and
/// the zone poured around all of it.
struct ZoneCuts {
    items: Vec<(ItemRef, Vec<usize>)>,
    all: Arc<Fill>,
}

/// The held nets' zones, rastered once, for fast checks of what routed copper cuts.
pub struct HeldPours {
    routed: HashSet<NetId>,
    nets: Vec<HeldNet>,
}

impl HeldPours {
    /// Rasters the zones of the `held` nets on `board`, the `routed` nets' unlocked copper
    /// left out (a route removes and replaces it), and counts their islands as they are.
    pub fn new(board: &Board, held: &[NetId], routed: &[NetId]) -> HeldPours {
        use rayon::prelude::*;
        let routed: HashSet<NetId> = routed.iter().copied().collect();
        let areas: Vec<(usize, CopperArea)> = held
            .iter()
            .enumerate()
            .flat_map(|(k, &n)| board.areas_of(n).into_iter().filter(|a| a.zone.is_some()).map(move |a| (k, a)))
            .collect();
        let zones: Vec<(usize, HeldZone)> = areas
            .into_par_iter()
            .map(|(k, area)| {
                let mask = FillMask::without(board, &area, &|it| routed_copper(board, &routed, it));
                let bare = Arc::new(Fill::label(mask.clone()));
                (k, HeldZone { id: area.zone.expect("zones only"), area, mask, bare })
            })
            .collect();
        let mut nets: Vec<HeldNet> = held.iter().map(|&net| HeldNet { net, base: 0, zones: Vec::new() }).collect();
        for (k, z) in zones {
            nets[k].zones.push(z);
        }
        let mut out = HeldPours { routed, nets };
        let base: Vec<usize> = (0..out.nets.len())
            .map(|k| {
                let snap = out.snapshot(board, k);
                out.islands(board, k, &snap, &HashSet::new())
            })
            .collect();
        for (h, b) in out.nets.iter_mut().zip(base) {
            h.base = b;
        }
        out
    }

    /// `true` if no held net has a zone.
    pub fn is_empty(&self) -> bool {
        self.nets.iter().all(|h| h.zones.is_empty())
    }

    /// The routed copper on `board` over held net `k`'s zones, with the cells it takes.
    fn snapshot(&self, board: &Board, k: usize) -> Vec<ZoneCuts> {
        self.nets[k]
            .zones
            .iter()
            .map(|z| {
                let items: Vec<(ItemRef, Vec<usize>)> = board
                    .query_rect(z.area.layer, z.mask.reach(board, &z.area))
                    .filter(|&it| routed_copper(board, &self.routed, it))
                    .map(|it| (it, z.mask.cut_cells(board, &z.area, it)))
                    .filter(|(_, c)| !c.is_empty())
                    .collect();
                let all = if items.is_empty() {
                    z.bare.clone()
                } else {
                    let mut m = z.mask.clone();
                    for (_, c) in &items {
                        m.clear(c);
                    }
                    Arc::new(Fill::label(m))
                };
                ZoneCuts { items, all }
            })
            .collect()
    }

    /// Islands of held net `k`, its zones poured around the routed copper of `snap` but
    /// the items in `skip`.
    fn islands(&self, board: &Board, k: usize, snap: &[ZoneCuts], skip: &HashSet<ItemRef>) -> usize {
        let h = &self.nets[k];
        let fills: HashMap<ZoneId, Arc<Fill>> = h
            .zones
            .iter()
            .zip(snap)
            .map(|(z, c)| {
                let f = if c.items.iter().any(|(it, _)| skip.contains(it)) {
                    let mut m = z.mask.clone();
                    for (_, cells) in c.items.iter().filter(|(it, _)| !skip.contains(it)) {
                        m.clear(cells);
                    }
                    Arc::new(Fill::label(m))
                } else {
                    c.all.clone()
                };
                (z.id, f)
            })
            .collect();
        let items = net_items(board, h.net);
        let fill_of = |a: &CopperArea| match a.zone.and_then(|z| fills.get(&z)) {
            Some(f) => f.clone(),
            None => Arc::new(Fill::of(board, a)),
        };
        router_core::connectivity::net_islands_filled(board, &items, &fill_of)
            .into_iter()
            .filter(|i| !i.items.is_empty())
            .count()
    }

    /// Per held net: how many islands it has on `board` beyond those it had before.
    pub fn cuts(&self, board: &Board) -> Vec<usize> {
        use rayon::prelude::*;
        (0..self.nets.len())
            .into_par_iter()
            .map(|k| {
                if self.nets[k].zones.is_empty() {
                    0
                } else {
                    let snap = self.snapshot(board, k);
                    self.islands(board, k, &snap, &HashSet::new()).saturating_sub(self.nets[k].base)
                }
            })
            .collect()
    }

    /// The routed copper on `board` that cuts held net `k`'s pours into more islands:
    /// items whose removal (with the others found) joins some of them again, found by
    /// halving. Candidates are the items of cuts that split a pour (their cells, with those
    /// of the items they meet, border two of its pieces) or lie by the net's own copper
    /// (a pad the pour no longer reaches). Empty if removing them all would not help.
    pub fn cutting(&self, board: &Board, k: usize) -> Vec<ItemRef> {
        let h = &self.nets[k];
        let snap = self.snapshot(board, k);
        let mut cand: BTreeSet<ItemRef> = BTreeSet::new();
        for (z, c) in h.zones.iter().zip(&snap) {
            if c.items.is_empty() {
                continue;
            }
            // The net's own copper this pour reached before and no longer does.
            let lost: Vec<router_core::Rect> = board
                .query_rect(z.area.layer, z.area.outline.bbox())
                .filter(|&it| board.item_net(it) == Some(h.net) && !matches!(it, ItemRef::Keepout(_)))
                .filter_map(|it| board.item_shape(it, z.area.layer))
                .filter(|sh| c.all.pieces_touching(sh).is_empty() && !z.bare.pieces_touching(sh).is_empty())
                .map(|sh| sh.bbox())
                .collect();
            let cells: Vec<Vec<usize>> = c.items.iter().map(|(_, cells)| cells.clone()).collect();
            for (members, pieces, bbox) in z.mask.cut_groups(&c.all, &cells) {
                let near = bbox.inflate(2 * router_core::fill::CELL);
                if pieces.len() >= 2 || lost.iter().any(|r| r.intersects(&near)) {
                    cand.extend(members.into_iter().map(|m| c.items[m].0));
                }
            }
        }
        let cand: Vec<ItemRef> = cand.into_iter().collect();
        let now = self.islands(board, k, &snap, &HashSet::new());
        let joins = |g: &[ItemRef]| self.islands(board, k, &snap, &g.iter().copied().collect()) < now;
        let mut out = Vec::new();
        let mut stack: Vec<(Vec<ItemRef>, Vec<ItemRef>)> =
            if cand.is_empty() || !joins(&cand) { Vec::new() } else { vec![(cand, Vec::new())] };
        while let Some((group, with)) = stack.pop() {
            if group.len() == 1 {
                out.push(group[0]);
                continue;
            }
            let (l, r) = group.split_at(group.len() / 2);
            let off = |g: &[ItemRef]| [g, &with[..]].concat();
            let (jl, jr) = (joins(&off(l)), joins(&off(r)));
            if jl {
                stack.push((l.to_vec(), with.clone()));
            }
            if jr {
                stack.push((r.to_vec(), with.clone()));
            }
            if !jl && !jr {
                // Each half joins only with the other off (a cut two items make side by
                // side): search each with the other taken off.
                stack.push((l.to_vec(), off(r)));
                stack.push((r.to_vec(), off(l)));
            }
        }
        out.sort();
        out.dedup();
        out
    }

    /// Adds to `guard` the cells of held net `k`'s pours that `items` take, and the pieces
    /// their cuts cut off: of the pieces a cut borders, those no longer in the island of
    /// the largest (a route crossing them a little further on would cut them off again).
    /// Returns how many cells were new.
    pub fn guard(&self, board: &Board, k: usize, items: &[ItemRef], guard: &mut PourGuard) -> usize {
        let h = &self.nets[k];
        let snap = self.snapshot(board, k);
        // The island of every piece of the zones as poured now.
        let fills: HashMap<ZoneId, Arc<Fill>> = h.zones.iter().zip(&snap).map(|(z, c)| (z.id, c.all.clone())).collect();
        let fill_of = |a: &CopperArea| match a.zone.and_then(|z| fills.get(&z)) {
            Some(f) => f.clone(),
            None => Arc::new(Fill::of(board, a)),
        };
        let mut island: HashMap<(ZoneId, u32), usize> = HashMap::new();
        for (n, isl) in router_core::connectivity::net_islands_filled(board, &net_items(board, h.net), &fill_of)
            .into_iter()
            .enumerate()
        {
            for a in isl.areas {
                if let (Some(z), Some(p)) = (a.zone, a.piece) {
                    island.insert((z, p.id), n);
                }
            }
        }
        let wanted: HashSet<ItemRef> = items.iter().copied().collect();
        let mut added = 0;
        for (z, c) in h.zones.iter().zip(&snap) {
            let cells: Vec<Vec<usize>> = c.items.iter().map(|(_, cells)| cells.clone()).collect();
            for (members, pieces, _) in z.mask.cut_groups(&c.all, &cells) {
                let mine: Vec<ItemRef> =
                    members.iter().map(|&m| c.items[m].0).filter(|it| wanted.contains(it)).collect();
                if mine.is_empty() {
                    continue;
                }
                let mut reach = 0;
                for &it in &mine {
                    let Some((shape, d)) = z.mask.void_of(board, &z.area, it) else { continue };
                    reach = reach.max(shape.inflate + d);
                    for p in z.mask.cut_by(board, &z.area, it) {
                        added += usize::from(guard.add(z.area.layer, p, reach));
                    }
                }
                let Some(&main) = pieces.iter().max_by_key(|&&p| (c.all.size(p), std::cmp::Reverse(p))) else {
                    continue;
                };
                let home = island.get(&(z.id, main));
                for &p in &pieces {
                    if p != main && island.get(&(z.id, p)) != home {
                        for q in c.all.cells_of(p) {
                            added += usize::from(guard.add(z.area.layer, q, reach));
                        }
                    }
                }
            }
        }
        added
    }

    /// Number of held nets.
    pub fn len(&self) -> usize {
        self.nets.len()
    }

    /// Held net `k`.
    pub fn net(&self, k: usize) -> NetId {
        self.nets[k].net
    }
}

/// `true` for a routed net's unlocked track or via: copper a route lays (or replaces).
fn routed_copper(board: &Board, routed: &HashSet<NetId>, it: ItemRef) -> bool {
    match it {
        ItemRef::Track(t) => {
            let t = board.track(t);
            t.fixed == FixedState::Unfixed && routed.contains(&t.net)
        }
        ItemRef::Via(v) => {
            let v = board.via(v);
            v.fixed == FixedState::Unfixed && routed.contains(&v.net)
        }
        _ => false,
    }
}

/// `net`'s pads, tracks and vias.
pub(crate) fn net_items(board: &Board, net: NetId) -> Vec<ItemRef> {
    let mut items: Vec<ItemRef> = board.net(net).pads.iter().map(|&p| ItemRef::Pad(p)).collect();
    items.extend(board.tracks().filter(|(_, t)| t.net == net).map(|(id, _)| ItemRef::Track(id)));
    items.extend(board.vias().filter(|(_, v)| v.net == net).map(|(id, _)| ItemRef::Via(id)));
    items
}

#[cfg(test)]
mod tests {
    use super::*;
    use router_core::units::MM;

    #[test]
    fn a_guard_prices_tracks_over_its_cells() {
        let mut g = PourGuard::default();
        assert!(g.is_empty());
        let (l0, l1) = (LayerId(0), LayerId(1));
        assert!(g.add(l0, Point::new(5 * MM, 5 * MM), 300 * UM));
        assert!(!g.add(l0, Point::new(5 * MM, 5 * MM), 300 * UM), "once");
        assert_eq!(g.len(), 1);
        // Across the cell, within reach of it, or ending on it.
        assert!(g.hits(l0, Point::new(0, 5 * MM), Point::new(10 * MM, 5 * MM)));
        assert!(g.hits(l0, Point::new(0, 5 * MM + 250 * UM), Point::new(10 * MM, 5 * MM + 250 * UM)));
        assert!(g.hits(l0, Point::new(5 * MM, 5 * MM), Point::new(5 * MM, 5 * MM)));
        // Out of reach, or on another layer.
        assert!(!g.hits(l0, Point::new(0, 5 * MM + 350 * UM), Point::new(10 * MM, 5 * MM + 350 * UM)));
        assert!(!g.hits(l1, Point::new(0, 5 * MM), Point::new(10 * MM, 5 * MM)));
        // Buckets: a long move far from the cell's own bucket still finds it.
        assert!(g.hits(l0, Point::new(-20 * MM, 5 * MM), Point::new(30 * MM, 5 * MM)));
    }
}
