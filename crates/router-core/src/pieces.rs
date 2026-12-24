//! The pieces the EDA tool's refill leaves each zone in, for judging a local change.
//!
//! [`crate::fill`] pours at the fab's minimum width and knows nothing of thermal reliefs or of
//! other nets' zones that fill first: enough to say what a pour joins, but a pour it shows in
//! one piece can fall apart in the tool, at a way narrower than the zone's `min_thickness`
//! or one that a relief gap takes. [`PourPieces`] pours each zone with all three. What of it
//! no track or via decides is worked out once ([`PourPieces::new`]); [`PourPieces::moved`]
//! then takes a copy of the board that differs in some tracks and vias, pouring again only
//! round those.

mod thin;

pub use thin::{Neck, REFILL_CELL, Refilled, ThinPour, refilled};

use std::collections::{HashMap, HashSet};
use std::sync::Arc;

use crate::Board;
use crate::board::{CopperArea, Track, Via};
use crate::drc::ThermalPad;
use crate::fill::{CELL, Fill, FillMask};
use crate::geom::{Core, Point, Shape};
use crate::ids::{ItemRef, NetId, PadId, ZoneId};
use crate::layer::LayerId;
use crate::units::Coord;

/// What of one zone's pour no track or via decides.
#[derive(Debug)]
struct Ground {
    area: CopperArea,
    /// Its place in `Board::copper_areas`.
    index: usize,
    zone: ZoneId,
    /// The cells no pad, keepout, relief or zone that fills first takes, the zone's minimum
    /// width allowed for.
    open: FillMask,
    /// Per thermal pad: the ends of its spokes, just past them.
    spokes: Vec<(PadId, Vec<Point>)>,
    /// Pads the pour flows over.
    pads: Vec<Point>,
}

/// A zone's pour on one board.
#[derive(Clone, Debug)]
struct Poured {
    /// Per cell: how many tracks and vias take it.
    taken: Vec<u16>,
    /// Per cell: its piece, of those that pads, vias or tracks of the net join (0: in none).
    of: Vec<u32>,
    /// Cells of each such piece, the largest first.
    pieces: Vec<u32>,
    /// Per thermal pad, per spoke: whether nothing else of the net joins the piece it leads to
    /// (`None`: it leads to none here).
    alone: Vec<Vec<Option<bool>>>,
}

/// Every zone's pour as the EDA tool refills it (see the module).
#[derive(Clone, Debug)]
pub struct PourPieces {
    zones: Vec<(Arc<Ground>, Arc<Poured>)>,
}

/// The pieces of one zone's pour.
#[derive(Clone, Copy, Debug)]
pub struct ZonePieces<'a> {
    pub zone: ZoneId,
    pub net: NetId,
    pub layer: LayerId,
    /// Area of each piece (mm²), the largest first: that of the centres of the narrowest copper
    /// the zone keeps, so less than the copper's by its rim.
    cells: &'a [u32],
}

impl ZonePieces<'_> {
    /// Area (mm²) of the piece at `k` in falling size (0: no such piece).
    pub fn area(&self, k: usize) -> f64 {
        self.cells.get(k).map_or(0.0, |&c| mm2(c))
    }

    /// Pieces of `least` mm² or more.
    pub fn count(&self, least: f64) -> usize {
        self.cells.iter().take_while(|&&c| mm2(c) >= least).count()
    }

    /// Area (mm²) of all its pieces.
    pub fn total(&self) -> f64 {
        self.cells.iter().map(|&c| mm2(c)).sum()
    }
}

/// `n` cells in mm².
fn mm2(n: u32) -> f64 {
    f64::from(n) * (CELL as f64 / 1e6).powi(2)
}

impl PourPieces {
    /// Every zone of `board` as it stands.
    pub fn new(board: &Board) -> PourPieces {
        let areas = board.copper_areas();
        let thermal = crate::drc::thermal_pads(board);
        let mut zones = Vec::new();
        for (k, area) in areas.iter().enumerate() {
            let Some(zone) = area.zone else { continue };
            let ground = Arc::new(Ground::of(
                board,
                zone,
                (k, area),
                thermal.iter().filter(|t| t.area == k),
                (0, 0, CELL),
                true,
            ));
            let mut taken = vec![0u16; ground.open.raster().0.len()];
            for it in board.query_rect(area.layer, ground.open.reach(board, area)) {
                ground.mark(board, it, |c| taken[c] += 1);
            }
            let poured = Arc::new(ground.poured(board, taken));
            zones.push((ground, poured));
        }
        PourPieces { zones }
    }

    /// The pours of `after`, a copy of `before` (whose pours these are) with other tracks and
    /// vias and all else the same.
    pub fn moved(&self, before: &Board, after: &Board) -> PourPieces {
        let (gone, come) = (only(before, after), only(after, before));
        let mut out = self.clone();
        for (ground, poured) in &mut out.zones {
            let mut taken: Option<Vec<u16>> = None;
            let mut cut = false;
            for (b, items, add) in [(before, &gone, false), (after, &come, true)] {
                for &it in items.iter().filter(|&&it| b.item_shape(it, ground.area.layer).is_some()) {
                    // The net's own copper cuts nothing, but it can hold a piece.
                    cut |= b.item_net(it) == Some(ground.area.net);
                    ground.mark(b, it, |c| {
                        let t = &mut taken.get_or_insert_with(|| poured.taken.clone())[c];
                        *t = if add { *t + 1 } else { *t - 1 };
                    });
                }
            }
            if cut || taken.is_some() {
                let taken = taken.unwrap_or_else(|| poured.taken.clone());
                *poured = Arc::new(ground.poured(after, taken));
            }
        }
        out
    }

    /// Whether `after`, the same zones on a changed copy of the board, leaves some piece of the
    /// zone at `n` (in [`PourPieces::zones`]) in two parts or more of `least` mm² each.
    pub fn splits(&self, after: &PourPieces, n: usize, least: f64) -> bool {
        let (was, now) = (&self.zones[n].1, &after.zones[n].1);
        if Arc::ptr_eq(was, now) {
            return false;
        }
        let mut parts: HashMap<(u32, u32), u32> = HashMap::new();
        // Along the rows: cells beside each other are mostly of the same pieces.
        let mut run = ((0, 0), 0);
        for pair in was.of.iter().copied().zip(now.of.iter().copied()).chain([(0, 0)]) {
            if pair != run.0 {
                if run.0.0 != 0 && run.0.1 != 0 {
                    *parts.entry(run.0).or_insert(0) += run.1;
                }
                run = (pair, 0);
            }
            run.1 += 1;
        }
        let mut seen = HashSet::new();
        parts.iter().filter(|&(_, &c)| mm2(c) >= least).any(|((a, _), _)| !seen.insert(*a))
    }

    /// Where the copper `after` has over `before` cuts the pours of the zones `of` accepts (by
    /// their place in [`PourPieces::zones`]) apart: the points (on the raster) of each run of
    /// newly taken cells with parts of `least` mm² or more on both sides, with the layer.
    pub fn cuts(&self, after: &PourPieces, of: impl Fn(usize) -> bool, least: f64) -> Vec<(LayerId, Vec<Point>)> {
        let mut out = Vec::new();
        for (n, ((g, was), (_, now))) in self.zones.iter().zip(&after.zones).enumerate() {
            if Arc::ptr_eq(was, now) || !of(n) {
                continue;
            }
            let (open, nx, origin) = g.open.raster();
            let mut new = g.open.clone();
            new.keep_cells(|k| was.taken[k] == 0 && now.taken[k] > 0);
            let runs = Fill::label(new);
            let mut rest = g.open.clone();
            rest.keep_cells(|k| now.taken[k] == 0);
            let rest = Fill::label(rest);
            let mut sides = vec![Vec::new(); runs.pieces() + 1];
            let mut cells = vec![Vec::new(); runs.pieces() + 1];
            for (k, &r) in runs.piece_cells().iter().enumerate().filter(|(_, r)| **r != 0) {
                cells[r as usize].push(k);
                let i = k % nx;
                let beside = [(i > 0).then(|| k - 1), (i + 1 < nx).then_some(k + 1), k.checked_sub(nx), Some(k + nx)];
                for q in beside.into_iter().flatten().filter_map(|q| rest.piece_cells().get(q).copied()) {
                    if q != 0 && mm2(rest.size(q) as u32) >= least && !sides[r as usize].contains(&q) {
                        sides[r as usize].push(q);
                    }
                }
            }
            debug_assert_eq!(open.len(), runs.cells());
            let at = |k: usize| {
                let (i, j) = ((k % nx) as i64, (k / nx) as i64);
                Point::new(origin.x + i * CELL + CELL / 2, origin.y + j * CELL + CELL / 2)
            };
            out.extend(
                cells
                    .into_iter()
                    .zip(sides)
                    .filter(|(_, s)| s.len() > 1)
                    .map(|(c, _)| (g.area.layer, c.into_iter().map(at).collect())),
            );
        }
        out
    }

    /// Whether a zone on `layer` of a net `of` accepts has copper at `p` (as far as the centres
    /// of its narrowest copper go).
    pub fn covers(&self, layer: LayerId, p: Point, of: impl Fn(NetId) -> bool) -> bool {
        self.zones.iter().filter(|(g, _)| g.area.layer == layer && of(g.area.net)).any(|(g, poured)| {
            let (open, nx, origin) = g.open.raster();
            let (i, j) = ((p.x - origin.x).div_euclid(CELL), (p.y - origin.y).div_euclid(CELL));
            let k = (j * nx as i64 + i) as usize;
            i >= 0 && j >= 0 && i < nx as i64 && k < open.len() && open[k] && poured.taken[k] == 0
        })
    }

    /// The piece of the zone at `n` (in [`PourPieces::zones`]) at `p`, or within a cell of it
    /// (`None`: no copper the net joins).
    pub fn piece_at(&self, n: usize, p: Point) -> Option<u32> {
        let (g, poured) = &self.zones[n];
        let (open, nx, origin) = g.open.raster();
        let (i, j) = ((p.x - origin.x).div_euclid(CELL), (p.y - origin.y).div_euclid(CELL));
        let near = [(0, 0), (1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (-1, 1), (1, -1), (-1, -1)];
        near.into_iter().find_map(|(di, dj)| {
            let (i, j) = (i + di, j + dj);
            let k = (j * nx as i64 + i) as usize;
            (i >= 0 && j >= 0 && i < nx as i64 && k < open.len()).then(|| poured.of[k]).filter(|&p| p != 0)
        })
    }

    /// Thermal pads with too few kept spokes (`drc::thermal_pads`, under
    /// `drc::MIN_RESOLVED_SPOKES`), all to pieces nothing else of the net joins: the EDA tool
    /// calls such a pad starved ("connected to isolated island") whatever tracks join it to the
    /// rest, which `StarvedThermal` counts as spokes. `board`: the one these pours are of.
    fn alone(&self, board: &Board) -> Vec<ThermalPad> {
        let mut out = crate::drc::thermal_pads(board);
        let thermal: HashMap<(usize, PadId), &Vec<Option<bool>>> = self
            .zones
            .iter()
            .flat_map(|(g, p)| g.spokes.iter().zip(&p.alone).map(|((pad, _), leads)| ((g.index, *pad), leads)))
            .collect();
        out.retain(|t| {
            let Some(leads) = thermal.get(&(t.area, t.pad)) else { return false };
            if !(1..crate::drc::MIN_RESOLVED_SPOKES).contains(&t.fill_spokes()) {
                return false;
            }
            // Other copper of the net on the spoke is on its piece too.
            let met = |s: &Shape| {
                board.query_rect(t.layer, s.bbox()).into_iter().any(|it| {
                    matches!(it, ItemRef::Track(_) | ItemRef::Via(_))
                        && board.item_net(it) == Some(t.net)
                        && board.item_shape(it, t.layer).is_some_and(|o| o.intersects(s))
                })
            };
            let kept = t.spokes.iter().zip(&t.resolved).zip(*leads).filter(|((_, r), _)| **r);
            kept.into_iter().all(|((s, _), lead)| *lead == Some(true) && !met(&s.shape()))
        });
        out
    }

    /// Thermal pads `after`, the pours of `trial`, leaves on spokes that lead nowhere
    /// ([`PourPieces::alone`]) and these, the pours of `board`, do not: per pad its layer and
    /// where the spokes ended that it had. (One that had none has not lost by it.)
    pub fn cut_off(&self, board: &Board, after: &PourPieces, trial: &Board) -> Vec<(LayerId, Vec<Point>)> {
        let mut now = after.alone(trial);
        if now.is_empty() {
            return Vec::new();
        }
        let had: HashSet<(usize, PadId)> = self.alone(board).iter().map(|t| (t.area, t.pad)).collect();
        now.retain(|t| !had.contains(&(t.area, t.pad)));
        let before = if now.is_empty() { Vec::new() } else { crate::drc::thermal_pads(board) };
        let was = |t: &ThermalPad| before.iter().find(|b| (b.area, b.pad) == (t.area, t.pad));
        now.iter()
            .filter_map(was)
            .filter(|t| t.fill_spokes() > 0)
            .map(|t| {
                let kept = t.spokes.iter().zip(&t.resolved).filter(|(_, r)| **r);
                (t.layer, kept.map(|(s, _)| s.end).collect())
            })
            .collect()
    }

    /// Each zone's pieces, in the order of `Board::copper_areas`.
    pub fn zones(&self) -> impl Iterator<Item = ZonePieces<'_>> {
        self.zones.iter().map(|(g, p)| ZonePieces {
            zone: g.zone,
            net: g.area.net,
            layer: g.area.layer,
            cells: &p.pieces,
        })
    }
}

/// Whether zone `o` of another net fills before `z` on its layer.
fn fills_first(o: &crate::board::Zone, z: &crate::board::Zone) -> bool {
    o.layer == z.layer && o.net != z.net && o.priority > z.priority
}

/// Tracks and vias of `a` that `b` has not, or has otherwise.
fn only(a: &Board, b: &Board) -> Vec<ItemRef> {
    let same_t = |x: &Track, y: Option<&Track>| y == Some(x);
    let same_v = |x: &Via, y: Option<&Via>| y == Some(x);
    let tracks = a.tracks().filter(|(id, t)| !same_t(t, b.get_track(*id))).map(|(id, _)| ItemRef::Track(id));
    let vias = a.vias().filter(|(id, v)| !same_v(v, b.get_via(*id))).map(|(id, _)| ItemRef::Via(id));
    tracks.chain(vias).collect()
}

impl Ground {
    /// `least`: the narrowest copper to count where the zone would keep narrower; `slack`: how
    /// much less still counts (a raster of side `cell` misses the middle of a neck by up to
    /// that). `outlines`: whether zones that fill first take their whole outline here.
    fn of<'a>(
        board: &Board,
        zone: ZoneId,
        (index, area): (usize, &CopperArea),
        thermal: impl Iterator<Item = &'a crate::drc::ThermalPad>,
        (least, slack, cell): (Coord, Coord, Coord),
        outlines: bool,
    ) -> Ground {
        let z = board.zone(zone);
        let width = z.min_thickness.unwrap_or(0).max(board.rules.limits.min_trace_width).max(least) - slack;
        let mut b = board.clone();
        b.rules.limits.min_trace_width = width;
        let mut open = FillMask::finer(&b, area, &|it| matches!(it, ItemRef::Track(_) | ItemRef::Via(_)), cell);
        let half = width / 2;
        let gap = z.thermal.map_or(0, |t| t.gap.max(0));
        let mut spokes = Vec::new();
        let mut relieved = HashSet::new();
        for t in thermal {
            relieved.insert(t.pad);
            if let Some(s) = board.pad(t.pad).shape_on(area.layer) {
                open.block_shape(s, gap + half, &|_| false);
            }
            let past = |s: &crate::drc::ThermalSpoke| {
                let (d, len) = (s.end - s.centre, s.end.dist(s.centre).max(1.0));
                let on = |v: i64| (v as f64 * CELL as f64 / len / 2.0).round() as i64;
                Point::new(s.end.x + on(d.x), s.end.y + on(d.y))
            };
            spokes.push((t.pad, t.spokes.iter().map(past).collect()));
        }
        let first = |o: &crate::board::Zone| outlines && fills_first(o, z);
        for (_, o) in board.zones().filter(|(_, o)| first(o)) {
            let d = board.area_clearance(area).max(o.clearance.unwrap_or(0)) + half;
            let shape = Shape { core: Core::Polygon(o.outline.clone()), inflate: 0 };
            open.block_shape(&shape, d, &|p| o.holes.iter().any(|h| h.contains(p)));
        }
        let on = |&p: &crate::ids::PadId| !relieved.contains(&p) && board.pad(p).layers.contains(area.layer);
        let pads = board.net(area.net).pads.iter().copied().filter(on).map(|p| board.pad(p).position).collect();
        Ground { area: area.clone(), index, zone, open, spokes, pads }
    }

    /// Calls `on` with each open cell track or via `it` takes.
    fn mark(&self, board: &Board, it: ItemRef, on: impl FnMut(usize)) {
        if matches!(it, ItemRef::Track(_) | ItemRef::Via(_)) {
            self.open.cut_cells(board, &self.area, it).into_iter().for_each(on);
        }
    }

    /// The pour where the tracks and vias take the cells `taken`.
    fn poured(&self, board: &Board, taken: Vec<u16>) -> Poured {
        let mut mask = self.open.clone();
        mask.keep_cells(|k| taken[k] == 0);
        let fill = Fill::label(mask);
        // Pieces a pad's spokes join are one.
        let mut up: Vec<u32> = (0..=fill.pieces() as u32).collect();
        let mut held = vec![false; up.len()];
        fn root(up: &[u32], mut k: u32) -> u32 {
            while up[k as usize] != k {
                k = up[k as usize];
            }
            k
        }
        let leads = |(_, ends): &(PadId, Vec<Point>)| -> Vec<Option<u32>> {
            ends.iter().map(|&p| fill.piece_near(p, CELL)).collect()
        };
        let leads: Vec<Vec<Option<u32>>> = self.spokes.iter().map(leads).collect();
        let spokes: Vec<Vec<u32>> = leads.iter().map(|l| l.iter().copied().flatten().collect()).collect();
        for on in &spokes {
            for &p in on {
                let (a, b) = (root(&up, on[0]), root(&up, p));
                up[a.max(b) as usize] = a.min(b);
                held[p as usize] = true;
            }
        }
        let net = self.area.net;
        let l = self.area.layer;
        let vias = board.vias().filter(|(_, v)| v.net == net && v.layers.contains(l)).map(|(_, v)| v.position);
        let tracks = board.tracks().filter(|(_, t)| t.net == net && t.layer == l).flat_map(|(_, t)| [t.seg.a, t.seg.b]);
        // How many of the net's pads, vias and tracks join each piece.
        let mut joined = vec![0u32; up.len()];
        for p in self.pads.iter().copied().chain(vias).chain(tracks) {
            if let Some(k) = fill.piece_near(p, CELL) {
                held[k as usize] = true;
                joined[k as usize] += 1;
            }
        }
        for on in &spokes {
            let on: std::collections::BTreeSet<u32> = on.iter().copied().collect();
            on.into_iter().for_each(|k| joined[k as usize] += 1);
        }
        let alone = leads.iter().map(|l| l.iter().map(|k| k.map(|k| joined[k as usize] == 1)).collect()).collect();
        let mut sizes = vec![(0u32, false); up.len()];
        for (k, &held) in held.iter().enumerate().skip(1) {
            let r = root(&up, k as u32) as usize;
            sizes[r].0 += fill.size(k as u32) as u32;
            sizes[r].1 |= held;
        }
        let piece = |k: u32| Some(root(&up, k)).filter(|&r| sizes[r as usize].1).unwrap_or(0);
        let piece: Vec<u32> = (0..up.len() as u32).map(piece).collect();
        let of = fill.piece_cells().iter().map(|&k| piece[k as usize]).collect();
        let mut pieces: Vec<u32> = sizes.iter().filter(|s| s.1).map(|s| s.0).collect();
        pieces.sort_unstable_by(|a, b| b.cmp(a));
        Poured { taken, of, pieces, alone }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::board::{FixedState, Footprint, FootprintPin, Padstack, Placement, ThermalRelief, Zone, ZoneConnection};
    use crate::geom::{Polygon, Rect};
    use crate::layer::Stackup;
    use crate::rules::{LayerRule, NetClass, Rules};
    use crate::units::UM;

    const TOP: LayerId = LayerId(0);

    fn mm(x: f64, y: f64) -> Point {
        Point::new((x * 1e6).round() as i64, (y * 1e6).round() as i64)
    }

    /// A ground pour of 16 × 16 mm with 0.25 mm minimum width, a pad of its net in each half
    /// and a signal net.
    fn board(thermal: Option<ThermalRelief>) -> (Board, NetId, NetId) {
        let rules = Rules::new(NetClass::new("default", LayerRule::new(150 * UM, 150 * UM)));
        let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, mm(20.0, 20.0)));
        let mut b = Board::new("t", Stackup::kicad_signal(2), rules, outline);
        let gnd = b.add_net("GND", None).unwrap();
        let s = b.add_net("S", None).unwrap();
        b.add_zone(Zone {
            name: None,
            net: gnd,
            layer: TOP,
            outline: Polygon::from_rect(&Rect::new(mm(2.0, 2.0), mm(18.0, 18.0))),
            priority: 0,
            holes: vec![],
            thermal,
            hatched: false,
            clearance: None,
            min_thickness: Some(250 * UM),
            remove_islands: None,
        })
        .unwrap();
        let ps = b.add_padstack(Padstack::smd("p", TOP, Shape::circle(Point::ORIGIN, 500 * UM)));
        let fp = b.add_footprint(Footprint {
            name: "P".into(),
            pins: vec![FootprintPin { name: "1".into(), padstack: ps, offset: Point::ORIGIN, rotation_mdeg: 0 }],
            courtyard: None,
        });
        for (name, at) in [("L", mm(5.0, 10.0)), ("R", mm(15.0, 10.0))] {
            let c = b.place_component(name, fp, Placement::front(at, 0)).unwrap();
            let p = b.component(c).pads[0];
            b.connect_pad(p, gnd).unwrap();
        }
        (b, gnd, s)
    }

    fn track(b: &mut Board, net: NetId, a: (f64, f64), c: (f64, f64)) {
        b.add_track(net, TOP, mm(a.0, a.1), mm(c.0, c.1), 150 * UM, FixedState::Unfixed).unwrap();
    }

    fn same(a: &PourPieces, b: &PourPieces) {
        assert_eq!(a.zones.len(), b.zones.len());
        for ((_, x), (_, y)) in a.zones.iter().zip(&b.zones) {
            assert_eq!((&x.taken, &x.pieces), (&y.taken, &y.pieces));
            assert_eq!((&x.of, &x.alone), (&y.of, &y.alone));
        }
    }

    fn count(p: &PourPieces) -> usize {
        p.zones().next().unwrap().count(1.0)
    }

    #[test]
    fn a_changed_copy_is_poured_as_afresh() {
        let (before, gnd, s) = board(None);
        let was = PourPieces::new(&before);
        assert_eq!(count(&was), 1);
        let mut b = before.clone();
        track(&mut b, s, (10.0, 1.0), (10.0, 19.0));
        track(&mut b, s, (3.0, 3.0), (6.0, 6.0));
        let cut = was.moved(&before, &b);
        same(&cut, &PourPieces::new(&b));
        assert_eq!(count(&cut), 2);
        assert!(was.splits(&cut, 0, 10.0) && !was.splits(&cut, 0, 1000.0));
        assert!(!was.splits(&was, 0, 10.0));
        assert!(!cut.covers(TOP, mm(10.0, 10.0), |n| n == gnd) && cut.covers(TOP, mm(8.0, 10.0), |n| n == gnd));
        let cuts = was.cuts(&cut, |_| true, 1.0);
        assert_eq!(cuts.len(), 1, "the short track parts nothing");
        assert!(cuts[0].1.iter().all(|p| (p.x - mm(10.0, 0.0).x).abs() < 1_000_000));
        // The other way round, and with a track of the pour's own net in place of the pad.
        let mut c = b.clone();
        let ids: Vec<_> = c.tracks().map(|(id, _)| id).collect();
        c.remove_track(ids[0]);
        track(&mut c, gnd, (15.0, 10.0), (15.0, 12.0));
        let back = cut.moved(&b, &c);
        same(&back, &PourPieces::new(&c));
        assert_eq!(count(&back), 1);
    }

    /// A pad whose one spoke leads into a pocket nothing else joins.
    #[test]
    fn a_pad_alone_on_its_piece_is_found() {
        let relief = ThermalRelief { gap: 250 * UM, spoke_width: 300 * UM, connection: ZoneConnection::Thermal };
        let (before, gnd, s) = board(Some(relief));
        let was = PourPieces::new(&before);
        let mut b = before.clone();
        // The left pad keeps two of its (diagonal) spokes with the upper ones blocked; with
        // another, one, into the half the track cuts off.
        track(&mut b, s, (10.0, 1.0), (10.0, 19.0));
        track(&mut b, s, (4.2, 10.8), (5.8, 10.8));
        assert!(was.cut_off(&before, &was.moved(&before, &b), &b).is_empty());
        track(&mut b, s, (5.7, 9.2), (5.9, 9.2));
        let cut = was.moved(&before, &b);
        same(&cut, &PourPieces::new(&b));
        let left = was.cut_off(&before, &cut, &b);
        assert_eq!(left.len(), 1);
        assert!(left[0].0 == TOP && left[0].1.len() == 4);
        assert!(left[0].1.iter().all(|p| p.dist(mm(5.0, 10.0)) < 1_500_000.0));
        assert!(cut.cut_off(&b, &cut, &b).is_empty(), "it was so before");
        // Vias of the net join it: in that half, or on the spoke that is left.
        let round = Shape::circle(Point::ORIGIN, 150 * UM);
        let ps = b.add_padstack(Padstack::through("v", b.stackup().all(), round, 150 * UM));
        for at in [mm(5.0, 5.0), mm(4.5, 9.5)] {
            let mut c = b.clone();
            c.add_via(gnd, at, ps, None, FixedState::Unfixed).unwrap();
            assert!(was.cut_off(&before, &PourPieces::new(&c), &c).is_empty());
        }
    }

    /// Two tracks with a way between their voids the fab could make, but narrower than the
    /// zone's minimum width.
    #[test]
    fn a_way_under_the_zones_minimum_width_parts_a_pour() {
        for (way, parts) in [(0.2, 2), (0.6, 1)] {
            let (mut b, _, s) = board(None);
            let half = (way + 0.45) / 2.0;
            track(&mut b, s, (10.0, 1.0), (10.0, 10.0 - half));
            track(&mut b, s, (10.0, 10.0 + half), (10.0, 19.0));
            assert_eq!(count(&PourPieces::new(&b)), parts, "{way}");
        }
    }

    /// A relief takes the ways past a pad, but its spokes join what is left on its sides.
    #[test]
    fn a_relief_is_cut_out_and_its_spokes_join() {
        let relief = |gap| ThermalRelief { gap, spoke_width: 300 * UM, connection: ZoneConnection::Thermal };
        let pour = |gap: i64, (up, down): (f64, f64)| {
            let (mut b, _, s) = board(Some(relief(gap)));
            track(&mut b, s, (5.0, 1.0), (5.0, down));
            track(&mut b, s, (5.0, up), (5.0, 19.0));
            PourPieces::new(&b)
        };
        let total = |p: &PourPieces| p.zones().next().unwrap().total();
        let (narrow, wide) = (pour(100 * UM, (11.5, 8.5)), pour(600 * UM, (11.5, 8.5)));
        assert!(total(&narrow) - total(&wide) > 2.0, "both pads' reliefs");
        // No room is left between the relief and the tracks.
        assert_eq!((count(&narrow), count(&wide)), (1, 1));
        let (g, p) = &wide.zones[0];
        let mut open = g.open.clone();
        open.keep_cells(|k| p.taken[k] == 0);
        let bare = Fill::label(open);
        assert_ne!(bare.piece_near(mm(3.0, 5.0), CELL), bare.piece_near(mm(8.0, 5.0), CELL));
    }

    /// The necks [`refilled`] names: under the width asked, not above, with both parts' joints.
    #[test]
    fn necks_are_named_where_they_are() {
        for (way, found) in [(0.3, 1), (0.36, 1), (0.5, 0), (0.1, 0)] {
            let (mut b, _, s) = board(None);
            let half = (way + 0.45) / 2.0;
            track(&mut b, s, (10.0, 1.0), (10.0, 10.0 - half));
            track(&mut b, s, (10.0, 10.0 + half), (10.0, 19.0));
            let z = &refilled(&b, 400 * UM, None)[0];
            assert_eq!(z.thin.len(), found, "{way}");
            for t in &z.thin {
                assert_eq!((t.parts, t.necks.len(), t.necks[0].carries), (2, 1, true));
                let near = |p: &Point| p.dist(mm(10.0, 10.0)) < 0.6e6;
                assert!(t.necks[0].across.iter().all(near), "{:?}", t.necks[0].across);
            }
        }
    }

    /// A zone that fills first takes the room its copper has, not what its outline claims; one
    /// that keeps pours out takes its area, though tracks may cross it.
    #[test]
    fn first_filled_zones_and_pour_areas_cut_the_refill() {
        let (mut b, ..) = board(None);
        let total = |b: &Board| -> f64 { refilled(b, 400 * UM, None)[0].total };
        let bare = total(&b);
        let v = b.add_net("V", None).unwrap();
        let first = Zone { net: v, priority: 1, ..b.zones().next().unwrap().1.clone() };
        let square = |a, c| Polygon::from_rect(&Rect::new(a, c));
        let id = b.add_zone(Zone { outline: square(mm(8.0, 8.0), mm(12.0, 12.0)), ..first }).unwrap();
        // Nothing of its net is there: the tool drops it, and ground takes the room.
        let of = |b: &Board| refilled(b, 400 * UM, None).into_iter().find(|z| z.zone != id).unwrap().total;
        assert!((of(&b) - bare).abs() < 0.1);
        track(&mut b, v, (9.0, 10.0), (11.0, 10.0));
        assert!((15.0..20.0).contains(&(bare - of(&b))), "{}", bare - of(&b));
        b.remove_zone(id);

        let (mut b, _, s) = board(None);
        b.add_pour_area("A", square(mm(8.0, 8.0), mm(12.0, 12.0)), crate::layer::LayerSet::single(TOP)).unwrap();
        assert!((15.0..20.0).contains(&(bare - total(&b))));
        assert_eq!(b.heed_pour_areas(), 0, "it is heeded already");
        let t = Shape::track(mm(7.0, 10.0), mm(13.0, 10.0), 150 * UM);
        assert!(b.clearance_conflicts(&t, TOP, Some(s), crate::board::ProbeKind::Track).is_empty());
        // The design's own are only heeded when asked to.
        let mut own = board(None).0;
        own.pour_keepouts = b.pour_keepouts.clone();
        assert!((total(&own) - bare).abs() < 0.01);
        assert_eq!(own.heed_pour_areas(), 1);
        assert!((total(&own) - total(&b)).abs() < 0.01);
    }
}
