//! Power and heat: thermal vias and reliefs, copper weights, via current capacity.

use super::*;
use std::collections::{BTreeMap, HashMap};
use std::sync::Arc;

use crate::geom::{Core, Segment};
use crate::ids::NetId;
use crate::units::UM;

/// Heat one thermal via carries at a 10–20 °C rise: 150 mW for a 10 mil drill plated with
/// 1 oz copper (Sierra Circuits, *PCB Via Design Guide* p 25: 100–200 mW), scaled by the
/// barrel's copper cross-section for other drills and platings.
pub(super) const THERMAL_VIA_W: f64 = 0.15;

pub(super) const THERMAL_REF_DRILL: f64 = 254_000.0;

pub(super) const THERMAL_REF_PLATING: f64 = 35_000.0;

/// Smallest pad taken for an exposed thermal pad (1 mm²).
pub(super) const EXPOSED_PAD_MIN_AREA: f64 = 1e12;

/// Heat (W) a plated via of drill `drill` carries (see [`THERMAL_VIA_W`]).
pub fn thermal_via_watts(drill: Coord, plating: Coord) -> f64 {
    let ring = |d: f64, t: f64| (d / 2.0 + t).powi(2) - (d / 2.0).powi(2);
    THERMAL_VIA_W * ring(drill as f64, plating as f64) / ring(THERMAL_REF_DRILL, THERMAL_REF_PLATING)
}

/// Exposed pads without enough thermal vias. A component's exposed pad is its largest
/// surface pad (at least 1 mm² and twice any other pad of the part) covering the centre
/// of its other pads (a QFN or power package's slug; the part needs four other pads).
/// Its thermal vias are the vias of its net inside it and drilled pads of the same part
/// and net inside it (footprints that carry their own). A part with a `power_w` needs
/// their capacity to reach it (per via [`thermal_via_watts`]; Sierra Circuits, *PCB Via
/// Design Guide* pp 24–26, with 3×3 to 4×4 arrays at 1–2 W); without one, an exposed pad
/// with no via at all is reported (Bogatin, *PCB Design Guide* p 48).
pub fn thermal_vias(board: &Board) -> Vec<Violation> {
    let area = |s: &Shape| {
        let b = s.bbox();
        b.width() as f64 * b.height() as f64
    };
    let plating = board.rules.limits.via_plating;
    let mut out = Vec::new();
    for (_, comp) in board.components() {
        if comp.pads.len() < 5 {
            continue;
        }
        let smd: Vec<(crate::ids::PadId, &Shape, f64)> = comp
            .pads
            .iter()
            .filter_map(|&id| {
                let p = board.pad(id);
                if p.drill.is_some() {
                    return None;
                }
                let s = p.shape_on(p.layers.first()?)?;
                Some((id, s, area(s)))
            })
            .collect();
        let Some(&(eid, eshape, earea)) = smd.iter().max_by(|a, b| a.2.total_cmp(&b.2)) else { continue };
        let e = board.pad(eid);
        let Some(net) = e.net else { continue };
        if earea < EXPOSED_PAD_MIN_AREA || smd.iter().any(|&(id, _, a)| id != eid && 2.0 * a > earea) {
            continue;
        }
        let others: Vec<Point> = comp.pads.iter().filter(|&&id| id != eid).map(|&id| board.pad(id).position).collect();
        let n = others.len() as i64;
        let centre =
            Point::new(others.iter().map(|p| p.x).sum::<i64>() / n, others.iter().map(|p| p.y).sum::<i64>() / n);
        if !eshape.contains_point(centre) {
            continue;
        }
        let drills: Vec<Coord> = board
            .vias()
            .filter(|(_, v)| v.net == net && eshape.contains_point(v.position))
            .map(|(_, v)| v.drill.unwrap_or(0))
            .chain(comp.pads.iter().filter_map(|&id| {
                let p = board.pad(id);
                (p.net == Some(net) && eshape.contains_point(p.position)).then_some(p.drill).flatten()
            }))
            .filter(|&d| d > 0)
            .collect();
        let watts: f64 = drills.iter().map(|&d| thermal_via_watts(d, plating)).sum();
        let message = match comp.power_w {
            Some(power) if watts < power => {
                let per = drills.iter().map(|&d| thermal_via_watts(d, plating)).fold(0.0, f64::max);
                let per = if per > 0.0 {
                    per
                } else {
                    thermal_via_watts(board.rules.limits.min_via_drill.max(200_000), plating)
                };
                format!(
                    "thermal vias: {} ({:.1} W) has {} via(s) under its exposed pad {} carrying {:.2} W; about {} \
                     needed",
                    comp.refdes,
                    power,
                    drills.len(),
                    e.pin,
                    watts,
                    ((power - watts) / per).ceil() as usize + drills.len()
                )
            }
            None if drills.is_empty() => format!(
                "thermal vias: {} has no via under its exposed pad {}; heat leaves only through the surface",
                comp.refdes, e.pin
            ),
            _ => continue,
        };
        out.push(Violation {
            kind: ViolationKind::ThermalVias,
            layer: e.layers.first(),
            a: ItemRef::Pad(eid),
            b: None,
            location: e.position,
            required: 0,
            actual: watts,
            message,
        });
    }
    out
}

/// How far past the relief gap (beyond half the zone's minimum width) KiCad tests a spoke's
/// end: its default max error.
pub const SPOKE_EPSILON: Coord = 5_000;

/// How far beyond a [`starved_thermals_in`] / [`thermal_pads_in`] window its pours are
/// filled.
pub const STARVED_WINDOW_MARGIN: Coord = 3_000_000;

/// Spokes a thermal relief needs to reach its pour (KiCad's `min_resolved_spokes` default).
pub const MIN_RESOLVED_SPOKES: usize = 2;

/// One thermal spoke as the EDA tool's filler builds it (KiCad `buildThermalSpokes`): a
/// square-ended strip from the pad's centre along one of its axes (diagonals for a round
/// pad) to `end`, the relief gap plus half the zone's minimum width past the pad. The
/// filler keeps the spoke only if `end` lands on the pour (or on a spoke of another pad
/// that lands on it in turn).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ThermalSpoke {
    /// The pad's centre.
    pub centre: Point,
    /// Where the spoke leaves the pad.
    pub edge: Point,
    /// Its outer end (KiCad's test point).
    pub end: Point,
    /// Spoke width (nm).
    pub width: Coord,
}

impl ThermalSpoke {
    /// The spoke's copper (centre to end).
    pub fn shape(&self) -> Shape {
        Shape::track(self.centre, self.end, self.width)
    }

    /// `true` if `p` lies on the spoke as the EDA tool builds it: a square-ended strip from
    /// the pad's centre to `end` (no round caps), shrunk by `margin` on every side (a
    /// negative margin grows it). KiCad tests spoke ends and joined copper against this
    /// strip, so a point behind the centre or a hair past the end is off it.
    pub fn covers(&self, p: Point, margin: f64) -> bool {
        let (dx, dy) = ((self.end.x - self.centre.x) as f64, (self.end.y - self.centre.y) as f64);
        let len = dx.hypot(dy);
        if len < 1.0 {
            return false;
        }
        let (qx, qy) = ((p.x - self.centre.x) as f64, (p.y - self.centre.y) as f64);
        let t = (qx * dx + qy * dy) / len;
        let v = (qx * dy - qy * dx) / len;
        t >= margin && t <= len - margin && v.abs() <= self.width as f64 / 2.0 - margin
    }
}

/// A pad joined to a pour of its net through thermal spokes, as [`thermal_pads`] finds it.
#[derive(Clone, Debug)]
pub struct ThermalPad {
    /// The pad.
    pub pad: crate::ids::PadId,
    /// The pour's net.
    pub net: crate::ids::NetId,
    /// The pour's layer.
    pub layer: LayerId,
    /// Index of the pour in `Board::copper_areas`.
    pub area: usize,
    /// Its four spokes.
    pub spokes: Vec<ThermalSpoke>,
    /// Per spoke: the filler keeps it (its end lands on the pour).
    pub resolved: Vec<bool>,
    /// Tracks of the net that join the pad to the pour (one end inside the pad, the other
    /// on the pour): KiCad counts each as a spoke.
    pub tracks: usize,
}

impl ThermalPad {
    /// Spokes the pour resolves.
    pub fn fill_spokes(&self) -> usize {
        self.resolved.iter().filter(|&&r| r).count()
    }

    /// Spokes and joining tracks together: what KiCad compares with `min_resolved_spokes`.
    pub fn spokes_reached(&self) -> usize {
        self.fill_spokes() + self.tracks
    }

    /// KiCad's `starved_thermal`: some spoke reaches the pour (none: the pad is left to the
    /// connectivity check) but, with the joining tracks, fewer than [`MIN_RESOLVED_SPOKES`].
    pub fn starved(&self) -> bool {
        self.fill_spokes() > 0 && self.spokes_reached() < MIN_RESOLVED_SPOKES
    }
}

/// Slack (nm) the pour tests give the EDA tool's polygon arithmetic: KiCad's fill keeps
/// spokes whose ends sit a few µm inside the exact minimum-width opening (seen on a
/// designed board's saved fill, 1–5 µm), so voids and reliefs are taken this much smaller.
pub const POUR_SLACK: Coord = 10_000;

/// What a pour's fill is cut by around its thermal pads, for testing points on it as the
/// EDA tool fills it ([`PourTest::holds`]).
pub struct PourTest<'a> {
    /// The pour.
    pub area: &'a crate::board::CopperArea,
    /// Its raster fill (only used to rule out points far from any pour).
    pub fill: &'a crate::fill::Fill,
    /// Its thermal pads' shapes with their relief gaps (the filler knocks them out first).
    pub reliefs: Vec<(&'a Shape, Coord)>,
    /// The fills of other nets' zones on the layer that fill first (higher priority), the
    /// pieces their refill keeps, and the clearance the pour keeps from them (KiCad cuts a
    /// pour by those fills grown by the clearance, so a pour still reaches its own copper
    /// inside them; spokes are decided against every piece, the final pour only against
    /// the kept ones).
    pub over: Vec<(Arc<crate::fill::Fill>, std::collections::HashSet<u32>, Coord)>,
    /// Half the zone's minimum width.
    pub half: Coord,
    /// How much smaller than it is a void is taken: [`POUR_SLACK`] for the spokes the
    /// filler keeps; 0 to be sure of the pour.
    pub slack: Coord,
}

impl<'a> PourTest<'a> {
    /// The test for `area` (index `index` in `Board::copper_areas`, whose list is `areas`)
    /// with the given reliefs and minimum width.
    pub fn new(
        board: &Board,
        areas: &'a [crate::board::CopperArea],
        index: usize,
        fill: &'a crate::fill::Fill,
        reliefs: Vec<(&'a Shape, Coord)>,
        min_width: Coord,
        window: Option<Rect>,
    ) -> PourTest<'a> {
        let area = &areas[index];
        let prio = |a: &crate::board::CopperArea| a.zone.map(|z| board.zone(z).priority);
        let mine = prio(area);
        let over = areas
            .iter()
            .filter(|o| o.layer == area.layer && o.net != area.net && o.zone.is_some() && prio(o) > mine)
            .map(|o| {
                let fill = match window {
                    Some(w) => Arc::new(crate::fill::Fill::of_window(board, o, w)),
                    None => crate::fill::Fill::shared(board, o),
                };
                // Pieces the refill keeps: those copper of the zone's net touches, or all
                // when the zone keeps its islands.
                let remove = o.zone.is_some_and(|z| board.zone(z).remove_islands != Some(false));
                let kept: std::collections::HashSet<u32> = if remove {
                    board
                        .query_rect(o.layer, o.outline.bbox())
                        .filter(|&it| board.item_net(it) == Some(o.net))
                        .filter_map(|it| board.item_shape(it, o.layer))
                        .flat_map(|sh| fill.pieces_touching(&sh))
                        .collect()
                } else {
                    (1..=fill.pieces() as u32).collect()
                };
                // The fill reaches half a minimum width past its raster cells.
                let d =
                    board.area_clearance(area).max(board.area_clearance(o)) + board.rules.limits.min_trace_width / 2;
                (fill, kept, d)
            })
            .collect();
        PourTest { area, fill, reliefs, over, half: min_width / 2, slack: POUR_SLACK }
    }

    /// `true` if the pour covers `p` as the EDA tool fills it (KiCad's spoke test area):
    /// `p` lies in a disc of radius `half` (half the zone's minimum width) that fits inside
    /// the outline, out of the thermal reliefs and away from higher-priority zones' fills
    /// of other nets (by the clearance), clear of every other net's void (exact distances,
    /// so a point just clear of a void counts as it does in KiCad) and of keepouts; i.e. `p` survives
    /// the fill's minimum-width pruning (deflate, then inflate by `half`). Centres are
    /// tried at `p` and on three rings around it; voids are taken `slack` smaller.
    pub fn holds(&self, board: &Board, p: Point) -> bool {
        self.holds_at(board, p, false)
    }

    /// [`PourTest::holds`] on the pour as it is finally left: higher-priority zones of other
    /// nets cut it only by the pieces their refill keeps. KiCad decides spokes against
    /// those zones' fills before their islands are removed ([`PourTest::holds`]), then
    /// pours into the room the removed islands leave, so a track end there is on the pour
    /// although no spoke could reach it.
    pub fn holds_final(&self, board: &Board, p: Point) -> bool {
        self.holds_at(board, p, true)
    }

    fn holds_at(&self, board: &Board, p: Point, finally: bool) -> bool {
        use crate::board::KeepoutKind;
        let area = self.area;
        let half = (self.half - crate::units::UM).max(0);
        if !area.contains(p) || self.fill.piece_near(p, half + 2 * crate::fill::CELL).is_none() {
            return false;
        }
        let reach = board.rules.max_clearance().max(board.area_clearance(area)) + 2 * half;
        // Every disc tried lies within this one (2 nm: their centres are rounded): what keeps
        // clear of it keeps clear of them all.
        let all = Shape::circle(p, 2 * half + 2);
        let near = |sh: &Shape, d: Coord| !sh.clearance_ok(&all, d);
        let slack = |d: Coord| (d - self.slack).max(0);
        let reliefs: Vec<&(&Shape, Coord)> = self.reliefs.iter().filter(|(sh, gap)| near(sh, slack(*gap))).collect();
        let voids: Vec<(std::borrow::Cow<'_, Shape>, Option<Coord>)> = board
            .query_rect(area.layer, Rect::from_center(p, 2 * reach, 2 * reach))
            .filter_map(|it| {
                let shape = board.item_shape(it, area.layer)?;
                match it {
                    ItemRef::Keepout(k) => {
                        let k = board.keepout(k);
                        (!k.exempts(Some(area.net))
                            && matches!(k.kind, KeepoutKind::All | KeepoutKind::Pour)
                            && k.holes.is_empty())
                        .then_some((shape, None))
                    }
                    _ => pour_void(board, area, it).filter(|&d| near(&shape, slack(d))).map(|d| (shape, Some(d))),
                }
            })
            .collect();
        let fits = |c: Point| {
            let dot = Shape::circle(c, half);
            area.contains(c)
                && reliefs.iter().all(|(sh, gap)| sh.clearance_ok(&dot, slack(*gap)))
                && self
                    .over
                    .iter()
                    .all(|(o, kept, d)| !o.any_near(c, half + slack(*d), &|k| !finally || kept.contains(&k)))
                && voids.iter().all(|(sh, d)| match d {
                    Some(d) => sh.clearance_ok(&dot, slack(*d)),
                    None => !sh.intersects(&dot),
                })
        };
        if fits(p) {
            return true;
        }
        (1..=3).any(|ring| {
            let r = half as f64 * ring as f64 / 3.0;
            (0..24).any(|k| {
                let a = std::f64::consts::PI * k as f64 / 12.0;
                fits(Point::new(p.x + (r * a.cos()).round() as Coord, p.y + (r * a.sin()).round() as Coord))
            })
        })
    }
}

/// The void the pour of `area` leaves around `item` (`Board::plane_void` for other nets'
/// copper), or `None` when the pour flows over it. A pad of the pour's own net that the
/// zone does not connect (KiCad zone connection "none") is knocked out too, at the
/// zone's own clearance, as KiCad's filler does.
fn pour_void(board: &Board, area: &crate::board::CopperArea, item: ItemRef) -> Option<Coord> {
    use crate::board::ZoneConnection;
    if board.item_net(item) != Some(area.net) {
        return Some(board.plane_void(area, item));
    }
    let ItemRef::Pad(p) = item else { return None };
    let zone = area.zone.map(|z| board.zone(z))?;
    let conn = board.pad(p).thermal.connection.or(zone.thermal.map(|t| t.connection))?;
    (conn == ZoneConnection::None).then(|| board.area_clearance(area).max(board.rules.limits.min_clearance))
}

/// `true` if spoke `s` keeps copper of at least `min_width` across every station from the
/// pad's edge across the relief gap `gap` once the pour's other-net voids are cut out of
/// it (the filler subtracts them after adding the spoke, then prunes what is narrower
/// than the zone's minimum width). Stations every 25 µm, each sampled at 13 points across
/// the spoke.
fn spoke_survives(
    board: &Board,
    area: &crate::board::CopperArea,
    over: &[(Arc<crate::fill::Fill>, std::collections::HashSet<u32>, Coord)],
    s: &ThermalSpoke,
    gap: Coord,
    min_width: Coord,
) -> bool {
    use crate::board::KeepoutKind;
    let reach = board.rules.max_clearance().max(board.area_clearance(area));
    let body = Shape::track(s.edge, s.end, s.width);
    let voids: Vec<(Shape, Coord)> = board
        .query_rect(area.layer, body.bbox().inflate(reach))
        .filter_map(|it| {
            let shape = board.item_shape(it, area.layer)?.into_owned();
            match it {
                ItemRef::Keepout(k) => {
                    let k = board.keepout(k);
                    (!k.exempts(Some(area.net))
                        && matches!(k.kind, KeepoutKind::All | KeepoutKind::Pour)
                        && k.holes.is_empty())
                    .then_some((shape, 0))
                }
                _ => pour_void(board, area, it).map(|d| (shape, d)),
            }
        })
        .collect();
    if voids.is_empty() && over.is_empty() {
        return true;
    }
    let (dx, dy) = ((s.end.x - s.edge.x) as f64, (s.end.y - s.edge.y) as f64);
    let len = dx.hypot(dy);
    if len < 1.0 {
        return true;
    }
    let (ux, uy) = (dx / len, dy / len);
    let (px, py) = (-uy, ux);
    const ACROSS: usize = 13;
    let step = s.width as f64 / (ACROSS - 1) as f64;
    // Only across the relief gap: past it the spoke runs into the pour, which widens it.
    let span = len.min(gap as f64);
    let stations = ((span / 25_000.0).ceil() as usize).max(1);
    (0..=stations).all(|i| {
        let t = span * i as f64 / stations as f64;
        let mut run = 0usize;
        let mut best = 0usize;
        for j in 0..ACROSS {
            let o = -(s.width as f64) / 2.0 + j as f64 * step;
            let p = Point::new(
                s.edge.x + (ux * t + px * o).round() as Coord,
                s.edge.y + (uy * t + py * o).round() as Coord,
            );
            let dot = Shape::circle(p, 0);
            let clear = voids.iter().all(|(sh, d)| {
                if *d == 0 { !sh.contains_point(p) } else { sh.clearance_ok(&dot, (*d - POUR_SLACK).max(0)) }
            }) && over.iter().all(|(o, _, d)| !o.any_near(p, (*d - POUR_SLACK).max(0), &|_| true));
            run = if clear { run + 1 } else { 0 };
            best = best.max(run);
        }
        // `best` clear samples span (best − 1) steps; a sample's half-step either side too.
        best as f64 * step + 1.0 >= min_width as f64
    })
}

/// Every pad joined to a pour of its net through thermal spokes (the zone's connection, or
/// the pad's own), with the spokes KiCad's filler would build and which of them it keeps.
/// Per pour: the pads of its net on its layer whose centre it covers. A spoke is as wide
/// as the relief's (the pad's own, else the zone's), at most the pad's smaller size (as
/// KiCad clamps it); a pad whose spokes would be narrower than the zone's minimum width
/// gets none (KiCad builds none). A spoke is kept when its end lands on the pour as the
/// tool fills it ([`PourTest::holds`]: out of every thermal pad's relief gap, other nets'
/// voids and higher-priority zones, wide enough to survive the minimum width), or on a
/// spoke of another pad of the pour whose end lands on it in turn (two pads relieved
/// towards each other; each end strictly on the other's square-ended strip, as KiCad
/// tests it, so stacked pads do not hold each other), and when its copper still crosses
/// the relief gap at the minimum width once other nets' voids and higher-priority zones
/// are cut out of it. Voids are each item's `Board::plane_void` (a zone rule replaces the
/// zone's own clearance, as in KiCad), and pads of the pour's own net it does not connect.
/// A joined track counts when its far end is on the final pour or on a kept spoke's
/// strip (a via behind the pad's centre is not).
pub fn thermal_pads(board: &Board) -> Vec<ThermalPad> {
    thermal_pads_in(board, None)
}

/// [`thermal_pads`] of the pads whose centres lie in `window` (all pads: `None`), for
/// judging a local change: the pours are filled only within [`STARVED_WINDOW_MARGIN`] of
/// the window (pieces cut at its edge, which spokes and joined copper near the pads do
/// not reach), so compare its counts before and after, never with the board's.
pub fn thermal_pads_in(board: &Board, window: Option<Rect>) -> Vec<ThermalPad> {
    use crate::board::ZoneConnection;
    let areas = board.copper_areas();
    let of_area = |ai: usize| -> Vec<ThermalPad> {
        let area = &areas[ai];
        let Some(t) = area.zone.and_then(|z| board.zone(z).thermal) else { return Vec::new() };
        let pads: Vec<_> = board
            .net(area.net)
            .pads
            .iter()
            .copied()
            .filter(|&p| {
                let pad = board.pad(p);
                pad.layers.contains(area.layer)
                    && window.is_none_or(|w| w.contains(pad.position))
                    && area.contains(pad.position)
                    && match pad.thermal.connection.unwrap_or(t.connection) {
                        ZoneConnection::Thermal => true,
                        ZoneConnection::ThroughHoleThermal => pad.drill.is_some(),
                        ZoneConnection::Solid | ZoneConnection::None => false,
                    }
            })
            .collect();
        if pads.is_empty() {
            return Vec::new();
        }
        if window.is_some() {
            return thermal_pads_of(board, &areas, ai, &pads, window);
        }
        let make = || thermal_pads_of(board, &areas, ai, &pads, None);
        crate::memo::thermals(board, area, &pads, thermal_reach(board, &areas, ai, &pads), make).to_vec()
    };
    let all: Vec<usize> = (0..areas.len()).collect();
    crate::memo::par_map(&all, |&ai| of_area(ai)).concat()
}

/// The box items on the pour's layer are read in to judge its thermal pads `pads`
/// ([`thermal_pads_of`], no window): the pour, the pours that may cut it and the pads
/// with their spokes, grown by the widest void looked for round a point of any of them.
fn thermal_reach(board: &Board, areas: &[crate::board::CopperArea], index: usize, pads: &[crate::ids::PadId]) -> Rect {
    let area = &areas[index];
    let limits = &board.rules.limits;
    let zone = area.zone.map(|z| board.zone(z));
    let min_width = zone.and_then(|z| z.min_thickness).unwrap_or(limits.min_trace_width).max(0);
    let gap = zone.and_then(|z| z.thermal).map_or(0, |t| t.gap.max(0));
    let mut reach = area.outline.bbox();
    for &p in pads {
        let pad = board.pad(p);
        let Some(sh) = pad.shape_on(area.layer) else { continue };
        // A spoke is no wider than its pad, and no longer than the pad's extent plus the gap.
        let bb = sh.bbox().union(&Rect::from_center(pad.position, 1, 1));
        reach = reach.union(&bb.inflate(bb.width() + bb.height() + gap + SPOKE_EPSILON + min_width));
    }
    let mut void = board.rules.max_clearance().max(board.area_clearance(area));
    for o in areas.iter().filter(|o| o.layer == area.layer && o.net != area.net && o.zone.is_some()) {
        void = void.max(board.area_clearance(o));
        reach = reach.union(&o.outline.bbox());
    }
    reach.inflate(2 * void + 4 * min_width + 2 * limits.min_trace_width + crate::units::MM)
}

/// [`thermal_pads_in`] for the pour `areas[ai]` and its thermal pads `pads`.
fn thermal_pads_of(
    board: &Board,
    areas: &[crate::board::CopperArea],
    ai: usize,
    pads: &[crate::ids::PadId],
    window: Option<Rect>,
) -> Vec<ThermalPad> {
    use crate::geom::Core;
    let poured = window.map(|w| w.inflate(STARVED_WINDOW_MARGIN));
    let area = &areas[ai];
    let mut out = Vec::new();
    let Some(zone) = area.zone.map(|z| board.zone(z)) else { return out };
    let Some(t) = zone.thermal else { return out };
    let gap = t.gap.max(0);
    let min_width = zone.min_thickness.unwrap_or(board.rules.limits.min_trace_width).max(0);
    // Each pad: its shape and spokes.
    let mut built: Vec<(crate::ids::PadId, &Shape, Vec<ThermalSpoke>)> = Vec::new();
    for &pid in pads {
        let pad = board.pad(pid);
        let Some(shape) = pad.shape_on(area.layer) else { continue };
        let c = pad.position;
        // The pad's axes: a polygon's first edge, an oval's length; a circle: diagonals.
        let axis: (f64, f64) = match &shape.core {
            Core::Polygon(p) => {
                let v = p.points();
                let d = v[1] - v[0];
                (d.x as f64, d.y as f64)
            }
            Core::Segment(s) if s.a != s.b => ((s.b.x - s.a.x) as f64, (s.b.y - s.a.y) as f64),
            _ => (1.0, 1.0),
        };
        let n = axis.0.hypot(axis.1).max(1.0);
        let u = (axis.0 / n, axis.1 / n);
        let dirs = [u, (-u.1, u.0), (-u.0, -u.1), (u.1, -u.0)];
        // How far the pad reaches along a direction from its centre.
        let reach = |d: (f64, f64)| -> f64 {
            let pts: Vec<Point> = match &shape.core {
                Core::Point(p) => vec![*p],
                Core::Segment(s) => vec![s.a, s.b],
                Core::Polygon(p) => p.points().to_vec(),
            };
            pts.iter().map(|q| (q.x - c.x) as f64 * d.0 + (q.y - c.y) as f64 * d.1).fold(f64::MIN, f64::max)
                + shape.inflate as f64
        };
        let minor = 2.0 * reach(dirs[0]).min(reach(dirs[1]));
        let width = pad.thermal.spoke_width.unwrap_or(t.spoke_width).min(minor as Coord).max(1);
        if width < min_width {
            continue;
        }
        let at = |d: (f64, f64), r: f64| Point::new(c.x + (d.0 * r).round() as Coord, c.y + (d.1 * r).round() as Coord);
        let spokes = dirs
            .iter()
            .map(|&d| {
                let r = reach(d);
                // KiCad: the pad's box grown by the gap, its max error (5 µm) and half
                // the zone's minimum width.
                let end = at(d, r + (gap + SPOKE_EPSILON + min_width / 2) as f64);
                ThermalSpoke { centre: c, edge: at(d, r), end, width }
            })
            .collect();
        built.push((pid, shape, spokes));
    }
    if built.is_empty() {
        return out;
    }
    let fill = match poured {
        Some(w) => Arc::new(crate::fill::Fill::of_window(board, area, w)),
        None => crate::fill::Fill::shared(board, area),
    };
    // Inside some thermal pad's relief gap: the filler knocks that out before testing.
    let reliefs: Vec<(&Shape, Coord)> = built.iter().map(|(_, s, _)| (*s, gap)).collect();
    let test = PourTest::new(board, areas, ai, &fill, reliefs, min_width, poured);
    let on_pour = |p: Point| test.holds(board, p);
    let mut resolved: Vec<Vec<bool>> =
        built.iter().map(|(_, _, sp)| sp.iter().map(|s| on_pour(s.end)).collect()).collect();
    // Spokes of two pads that end on each other hold each other.
    for (i, (_, _, spokes)) in built.iter().enumerate() {
        for (k, s) in spokes.iter().enumerate() {
            if !resolved[i][k] {
                resolved[i][k] = built.iter().enumerate().any(|(j, (_, _, other))| {
                    j != i && other.iter().any(|o| o.covers(s.end, 1.0) && s.covers(o.end, 1.0))
                });
            }
        }
    }
    // A kept spoke still has to cross the relief gap: other nets' voids cut it, and
    // what is left narrower than the zone's minimum width is pruned with the pour.
    for (i, (_, _, spokes)) in built.iter().enumerate() {
        for (k, s) in spokes.iter().enumerate() {
            if resolved[i][k] && !spoke_survives(board, area, &test.over, s, gap, min_width) {
                resolved[i][k] = false;
            }
        }
    }
    for ((pid, shape, spokes), resolved) in built.iter().zip(resolved) {
        let pad = board.pad(*pid);
        let kept: Vec<&ThermalSpoke> = spokes.iter().zip(&resolved).filter(|(_, r)| **r).map(|(s, _)| s).collect();
        // Tracks and vias of the net joined to the pad with one end within half the relief
        // gap of it and the other on the pour (the pour with its kept spokes): KiCad counts
        // each as a spoke (a via is a track whose ends coincide: one in the pad's centre
        // on a kept spoke counts).
        let on_fill = |p: Point| test.holds_final(board, p) || kept.iter().any(|k| k.covers(p, -1.0));
        let near = |p: Point| !shape.clearance_ok(&Shape::circle(p, 0), gap / 2 + 1);
        let joined_track = |a: Point, b: Point| if near(a) { on_fill(b) } else { near(b) && on_fill(a) };
        let tracks = board
            .tracks()
            .filter(|(_, tr)| tr.net == area.net && pad.layers.contains(tr.layer) && tr.shape().intersects(shape))
            .filter(|(_, tr)| joined_track(tr.seg.a, tr.seg.b))
            .count()
            + board
                .vias()
                .filter(|(_, v)| v.net == area.net)
                .filter(|(_, v)| v.shape_on(area.layer).is_some_and(|vs| vs.intersects(shape)))
                .filter(|(_, v)| near(v.position) && on_fill(v.position))
                .count();
        out.push(ThermalPad {
            pad: *pid,
            net: area.net,
            layer: area.layer,
            area: ai,
            spokes: spokes.clone(),
            resolved,
            tracks,
        });
    }
    out
}

/// Largest `extra` [`SpokeGuard::hits`] is asked about (a via pad's radius beyond a
/// track's half width); larger is clamped.
const VIA_EXTRA_MAX: Coord = 400 * UM;

/// Bucket size of [`SpokeGuard`]'s index.
const BUCKET: Coord = 500 * UM;

/// One guarded spoke: its copper across the gap, its end, and how far (from a track's
/// centre line) other copper must stay from each.
#[derive(Clone, Debug, PartialEq)]
struct GuardSpoke {
    net: NetId,
    body: Shape,
    end: Point,
    /// The pour's void around another net's track plus the track's half width.
    body_reach: Coord,
    /// That plus half the zone's minimum width: the room the spoke's end needs.
    end_reach: Coord,
}

/// The thermal spokes routing must not take ([`SpokeGuard::new`]), per layer.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SpokeGuard {
    spokes: Vec<GuardSpoke>,
    index: BTreeMap<LayerId, HashMap<(i64, i64), Vec<usize>>>,
}

fn bucket(p: Point) -> (i64, i64) {
    (p.x.div_euclid(BUCKET), p.y.div_euclid(BUCKET))
}

impl SpokeGuard {
    /// The kept spokes of every thermal pad that reaches its pour through some spoke but no
    /// more than [`MIN_RESOLVED_SPOKES`] spokes and joining tracks (`drc::thermal_pads`):
    /// losing any of them starves the pad (or cuts it off). The reach uses the default
    /// class's track width on the layer and the larger of the class clearance to the pour's
    /// net and the zone's own clearance.
    pub fn new(board: &Board) -> SpokeGuard {
        let mut g = SpokeGuard::default();
        let areas = board.copper_areas();
        let class = board.rules.class(board.rules.default_class());
        for tp in thermal_pads(board) {
            if tp.fill_spokes() == 0 || tp.spokes_reached() > MIN_RESOLVED_SPOKES {
                continue;
            }
            let area = &areas[tp.area];
            let half_min =
                area.zone.and_then(|z| board.zone(z).min_thickness).unwrap_or(board.rules.limits.min_trace_width) / 2;
            let void = board.required_clearance(tp.layer, Some(tp.net), None).max(board.area_clearance(area));
            let body_reach = void + class.rule(tp.layer).trace_width / 2;
            for (s, _) in tp.spokes.iter().zip(&tp.resolved).filter(|(_, r)| **r) {
                let spoke = GuardSpoke {
                    net: tp.net,
                    body: Shape::track(s.edge, s.end, s.width),
                    end: s.end,
                    body_reach,
                    end_reach: body_reach + half_min,
                };
                // Room for a via pad's `extra` too.
                let bb = spoke.body.bbox().inflate(spoke.end_reach + VIA_EXTRA_MAX);
                let (lo, hi) = (bucket(bb.min), bucket(bb.max));
                let k = g.spokes.len();
                let layer = g.index.entry(tp.layer).or_default();
                for i in lo.0..=hi.0 {
                    for j in lo.1..=hi.1 {
                        layer.entry((i, j)).or_default().push(k);
                    }
                }
                g.spokes.push(spoke);
            }
        }
        g
    }

    /// Guarded spokes.
    pub fn len(&self) -> usize {
        self.spokes.len()
    }

    /// `true` if no spoke is guarded.
    pub fn is_empty(&self) -> bool {
        self.spokes.is_empty()
    }

    /// `true` if copper of another net than `own` along `a → b` on `layer` (a track's
    /// centre line, `extra` wider on each side than the default track: a via pad's
    /// radius beyond the track's half width) would take a guarded spoke.
    pub fn hits(&self, layer: LayerId, a: Point, b: Point, extra: Coord, own: &[NetId]) -> bool {
        let extra = extra.clamp(0, VIA_EXTRA_MAX);
        let Some(map) = self.index.get(&layer) else { return false };
        let (lo, hi) = (bucket(Point::new(a.x.min(b.x), a.y.min(b.y))), bucket(Point::new(a.x.max(b.x), a.y.max(b.y))));
        let seg = Shape { core: if a == b { Core::Point(a) } else { Core::Segment(Segment::new(a, b)) }, inflate: 0 };
        for i in lo.0..=hi.0 {
            for j in lo.1..=hi.1 {
                let Some(ks) = map.get(&(i, j)) else { continue };
                for &k in ks {
                    let s = &self.spokes[k];
                    if own.contains(&s.net) {
                        continue;
                    }
                    if !seg.clearance_ok(&s.body, s.body_reach + extra)
                        || !seg.clearance_ok(&Shape::circle(s.end, 0), s.end_reach + extra)
                    {
                        return true;
                    }
                }
            }
        }
        false
    }
}

/// Pads joined to a pour of their net through thermal spokes of which fewer than
/// [`MIN_RESOLVED_SPOKES`] reach the pour (KiCad `starved_thermal`), as KiCad counts them
/// ([`thermal_pads`]): the spokes its filler keeps, plus each track of the net with one
/// end inside the pad and the other on the pour. A pad no spoke reaches is left to the
/// connectivity check. One warning per pad and layer.
pub fn starved_thermals(board: &Board) -> Vec<Violation> {
    starved_thermals_in(board, None)
}

/// [`starved_thermals`] of the pads whose centres lie in `window` (all pads: `None`),
/// from [`thermal_pads_in`]: for comparing a local change before and after.
pub fn starved_thermals_in(board: &Board, window: Option<Rect>) -> Vec<Violation> {
    let st = board.stackup();
    thermal_pads_in(board, window)
        .into_iter()
        .filter(ThermalPad::starved)
        .map(|tp| {
            let pad = board.pad(tp.pad);
            let comp = board.component(pad.component);
            let reached = tp.spokes_reached();
            Violation {
                kind: ViolationKind::StarvedThermal,
                layer: Some(tp.layer),
                a: ItemRef::Pad(tp.pad),
                b: None,
                location: pad.position,
                required: MIN_RESOLVED_SPOKES as Coord,
                actual: reached as f64,
                message: format!(
                    "starved thermal: {}-{} ({}) reaches its pour on {} through {reached} spoke(s) or track(s) ({} needed)",
                    comp.refdes,
                    pad.pin,
                    board.net(tp.net).name,
                    st.layer(tp.layer).name,
                    MIN_RESOLVED_SPOKES
                ),
            }
        })
        .collect()
}

/// Thermal reliefs too thin for the current. A pad of a net whose class carries
/// `current_a`, inside a pour of its net that joins it through spokes (the pour's
/// connection, or the pad's own), needs the spokes together as wide as the class's
/// current width on that layer (`NetClass::current_width`): Sierra Circuits, *DFA
/// Handbook* p 35 (a 40 mil requirement is four 10 mil spokes). Spokes are counted as
/// [`THERMAL_SPOKES`](crate::board::THERMAL_SPOKES). Vias always join a pour solid, so
/// they never have reliefs.
pub fn thermal_reliefs(board: &Board) -> Vec<Violation> {
    use crate::board::{THERMAL_SPOKES, ZoneConnection};
    let st = board.stackup();
    let mut out = Vec::new();
    let areas = board.copper_areas();
    for (pid, pad) in board.pads() {
        let Some(net) = pad.net else { continue };
        let class = board.rules.class(board.net(net).class);
        if class.current_a.is_none() {
            continue;
        }
        for area in areas.iter().filter(|a| a.net == net && pad.layers.contains(a.layer)) {
            let Some(t) = area.zone.and_then(|z| board.zone(z).thermal) else { continue };
            if !area.contains(pad.position) {
                continue;
            }
            let spokes = match pad.thermal.connection.unwrap_or(t.connection) {
                ZoneConnection::Thermal => true,
                ZoneConnection::ThroughHoleThermal => pad.drill.is_some(),
                ZoneConnection::Solid | ZoneConnection::None => false,
            };
            if !spokes {
                continue;
            }
            let spoke = pad.thermal.spoke_width.unwrap_or(t.spoke_width);
            let need = class.current_width(st, area.layer, &board.rules.limits);
            if THERMAL_SPOKES * spoke >= need {
                continue;
            }
            let comp = board.component(pad.component);
            out.push(Violation {
                kind: ViolationKind::ThermalRelief,
                layer: Some(area.layer),
                a: ItemRef::Pad(pid),
                b: None,
                location: pad.position,
                required: need,
                actual: (THERMAL_SPOKES * spoke) as f64,
                message: format!(
                    "thermal relief: {}-{} ({}) joins its pour on {} through {} spokes of {:.3} mm ({:.3} mm in \
                     all); its {:.1} A needs {:.3} mm: widen the spokes or connect it solid",
                    comp.refdes,
                    pad.pin,
                    board.net(net).name,
                    st.layer(area.layer).name,
                    THERMAL_SPOKES,
                    to_mm(spoke),
                    to_mm(THERMAL_SPOKES * spoke),
                    class.current_a.unwrap_or(0.0),
                    to_mm(need)
                ),
            });
        }
    }
    out
}

/// Thickness of 1 oz/ft² copper (nm).
pub const OZ_COPPER: Coord = 34_800;

/// Copper plated onto outer layers with the holes (oz/ft²): finished outer copper is the
/// starting foil plus about this.
pub const OUTER_PLATING_OZ: f64 = 0.5;

/// Narrowest track and space (nm) copper of `thickness` etches reliably on an outer
/// (`outer`) or inner layer: thicker copper etches longer, undercutting the sides
/// (Sierra Circuits, *PCB Trace and Space Handbook* pp 6–7, by starting copper weight,
/// ½ to 4 oz; heavier copper takes the 4 oz row). Outer: 4 / 5 / 7 / 11 / 14 mil wide
/// and 3.5 / 5 / 7 / 11 / 14 mil apart; inner: 3 / 4 / 6 / 7 / 8 mil wide and
/// 3.25 / 4.25 / 6.25 / 8 / 10 mil apart. `thickness` is the finished copper (what
/// stackups declare): an outer layer starts about ½ oz thinner, plated up with the holes,
/// so ½ oz is taken off there (at least ½ oz left). Under ½ oz (thin foils) nothing is
/// asked.
pub fn copper_weight_limits(thickness: Coord, outer: bool) -> Option<(Coord, Coord)> {
    const MIL: f64 = 25_400.0;
    let finished = thickness as f64 / OZ_COPPER as f64;
    if finished < 0.45 {
        return None;
    }
    let oz = if outer { (finished - OUTER_PLATING_OZ).max(0.5) } else { finished };
    // A weight up to 10 % over a row still takes it (foils are quoted nominal).
    let row = [0.5, 1.0, 2.0, 3.0].iter().position(|&w| oz <= w * 1.1).unwrap_or(4);
    let (w, s) = if outer {
        ([4.0, 5.0, 7.0, 11.0, 14.0][row], [3.5, 5.0, 7.0, 11.0, 14.0][row])
    } else {
        ([3.0, 4.0, 6.0, 7.0, 8.0][row], [3.25, 4.25, 6.25, 8.0, 10.0][row])
    };
    Some(((w * MIL).round() as Coord, (s * MIL).round() as Coord))
}

/// Tracks narrower than their layer's copper weight etches, and tracks nearer another
/// net's copper than it can space ([`copper_weight_limits`]), on layers whose copper
/// thickness the stackup gives. One warning per track for width and per pair of items for
/// space. Pours are left out (the fill keeps its own clearance).
pub fn copper_weights(board: &Board) -> Vec<Violation> {
    let st = board.stackup();
    let mut out = Vec::new();
    let mut seen: std::collections::BTreeSet<(ItemRef, ItemRef)> = Default::default();
    for (id, t) in board.tracks() {
        let layer = st.layer(t.layer);
        let Some(th) = layer.copper_thickness else { continue };
        let outer = t.layer == st.top() || t.layer == st.bottom();
        let Some((min_w, min_s)) = copper_weight_limits(th, outer) else { continue };
        let me = ItemRef::Track(id);
        let mid = Point::new((t.seg.a.x + t.seg.b.x) / 2, (t.seg.a.y + t.seg.b.y) / 2);
        let oz = th as f64 / OZ_COPPER as f64;
        if t.width < min_w {
            out.push(Violation {
                kind: ViolationKind::CopperWeight,
                layer: Some(t.layer),
                a: me,
                b: None,
                location: mid,
                required: min_w,
                actual: t.width as f64,
                message: format!(
                    "copper weight: {} track {:.3} mm wide on {} ({oz:.1} oz) at ({:.3}, {:.3}) mm; that copper etches {:.3} mm at the least",
                    board.net(t.net).name,
                    to_mm(t.width),
                    layer.name,
                    to_mm(mid.x),
                    board.report_y(mid.y),
                    to_mm(min_w),
                ),
            });
        }
        let shape = t.shape();
        for it in board.query_rect(t.layer, shape.bbox().inflate(min_s)) {
            if it == me || matches!(it, ItemRef::Keepout(_)) || board.item_net(it) == Some(t.net) {
                continue;
            }
            let key = if me < it { (me, it) } else { (it, me) };
            if seen.contains(&key) {
                continue;
            }
            let Some(other) = board.item_shape(it, t.layer) else { continue };
            let gap = shape.gap(&other);
            if gap >= min_s as f64 {
                continue;
            }
            seen.insert(key);
            out.push(Violation {
                kind: ViolationKind::CopperWeight,
                layer: Some(t.layer),
                a: me,
                b: Some(it),
                location: mid,
                required: min_s,
                actual: gap,
                message: format!(
                    "copper weight: {} track {:.3} mm from other copper on {} ({oz:.1} oz) at ({:.3}, {:.3}) mm; that copper etches {:.3} mm gaps at the least",
                    board.net(t.net).name,
                    gap.max(0.0) / 1e6,
                    layer.name,
                    to_mm(mid.x),
                    board.report_y(mid.y),
                    to_mm(min_s),
                ),
            });
        }
    }
    out
}

/// Vias of nets whose class carries `current_a` that cannot carry it between them: vias of
/// the net within [`VIA_GROUP`] of one another share the current (an array at one layer
/// change). Only nets without copper areas are checked: on a plane or pour the current
/// spreads and each drop carries a share no one knows, while on tracks the vias are in
/// series with the whole current.
pub fn via_currents(board: &Board) -> Vec<Violation> {
    let plating = board.rules.limits.via_plating;
    let areas = board.copper_areas();
    let mut out = Vec::new();
    for (net_id, net) in board.nets() {
        let class = board.rules.class(net.class);
        let Some(amps) = class.current_a else { continue };
        if areas.iter().any(|a| a.net == net_id) {
            continue;
        }
        let rise = class.temperature_rise_c.unwrap_or(crate::current::DEFAULT_RISE_C);
        let vias: Vec<(ViaId, Point, f64)> = board
            .vias()
            .filter(|(_, v)| v.net == net_id)
            .map(|(id, v)| {
                let drill = v.drill.or(board.padstack(v.padstack).drill).unwrap_or(0);
                (
                    id,
                    v.position,
                    crate::current::via_current_by(board.rules.limits.via_current_model, drill, plating, rise),
                )
            })
            .collect();
        // Groups: vias within VIA_GROUP of one another, transitively.
        let mut group: Vec<usize> = (0..vias.len()).collect();
        fn root(g: &mut [usize], mut i: usize) -> usize {
            while g[i] != i {
                g[i] = g[g[i]];
                i = g[i];
            }
            i
        }
        for i in 0..vias.len() {
            for j in i + 1..vias.len() {
                if (vias[i].1 - vias[j].1).norm2() <= (VIA_GROUP as i128) * (VIA_GROUP as i128) {
                    let (a, b) = (root(&mut group, i), root(&mut group, j));
                    group[a] = b;
                }
            }
        }
        let mut cap: std::collections::BTreeMap<usize, (f64, usize)> = std::collections::BTreeMap::new();
        for (i, v) in vias.iter().enumerate() {
            let r = root(&mut group, i);
            let e = cap.entry(r).or_insert((0.0, 0));
            e.0 += v.2;
            e.1 += 1;
        }
        for (r, (carry, n)) in cap {
            if carry >= amps {
                continue;
            }
            let need = (amps / (carry / n as f64)).ceil() as usize;
            out.push(Violation {
                kind: ViolationKind::ViaCurrent,
                layer: None,
                a: ItemRef::Via(vias[r].0),
                b: None,
                location: vias[r].1,
                required: (amps * 1000.0) as Coord,
                actual: carry * 1000.0,
                message: format!(
                    "via current: {} carries {amps:.2} A but its {n} via(s) at ({:.3}, {:.3}) mm carry {carry:.2} A \
                     ({need} needed, {} µm plating)",
                    net.name,
                    to_mm(vias[r].1.x),
                    board.report_y(vias[r].1.y),
                    plating / 1000
                ),
            });
        }
    }
    out
}

/// Vias of one net closer than this share its current (nm).
pub const VIA_GROUP: Coord = 1_000_000;
