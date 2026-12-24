//! Tracks lying wholly inside their own net's pour.
//!
//! The EDA tool pours a zone over the tracks of its own net, so a track the fill covers
//! adds no copper: taking it out leaves the net's copper as it was, less the track's tees
//! and jogs. [`tracks_in_own_pour`] finds such tracks; `TrackInOwnPour` reports them.
//!
//! What counts is the whole track: its copper (each edge less [`EDGE_SLACK`]) inside one
//! zone's fill as the tool leaves it, spokes included. A track of which only a part is
//! covered is not one: it leads somewhere the pour does not reach (across a thermal
//! relief, through a neck another net's void pinches off, between two pieces of a cut
//! pour), and its covered end is the overlap that joins it to the pour. Nor is a track on
//! a spoke of a pad that has fewer than [`MIN_RESOLVED_SPOKES`] others: `starved_thermal`
//! counts the track too.

use std::collections::HashMap;

use super::*;
use crate::board::{CopperArea, ZoneConnection};
use crate::fill::Fill;
use crate::geom::Segment;
use crate::ids::{PadId, TrackId};
use crate::units::UM;

/// How far each edge of a track may reach past the fill and the track still count as
/// covered: fills are polygons (their arcs, and the rounding by half the minimum width, are
/// a few µm off exact).
pub const EDGE_SLACK: Coord = 20 * UM;

/// How far apart (nm) a track's copper is tested, along and across, where exact distances
/// alone do not settle it.
const STEP: Coord = 25 * UM;

/// `TrackInOwnPour`: one warning per track ([`tracks_in_own_pour`]), at its middle, with
/// its net, layer, ends and length.
pub fn own_pour_tracks(board: &Board) -> Vec<Violation> {
    tracks_in_own_pour(board, EDGE_SLACK)
        .into_iter()
        .map(|id| {
            let t = board.track(id);
            let (a, b) = (board.at_mm(t.seg.a), board.at_mm(t.seg.b));
            Violation {
                kind: ViolationKind::TrackInOwnPour,
                layer: Some(t.layer),
                a: ItemRef::Track(id),
                b: None,
                location: t.seg.a.midpoint(t.seg.b),
                required: 0,
                actual: t.seg.length(),
                message: format!(
                    "a {:.3} mm track of {} on {} from {a} to {b} lies wholly inside its own net's pour: it adds no copper",
                    t.seg.length() / 1e6,
                    board.net(t.net).name,
                    board.stackup().layer(t.layer).name,
                ),
            }
        })
        .collect()
}

/// The tracks whose copper lies wholly inside one zone's fill of their own net, in board
/// order.
///
/// The fill is judged from exact distances, not from the 0.1 mm raster, and on the safe
/// side. The track's copper without its end caps, each edge less `slack` (0: all of it), must keep
///
/// - inside the outline, out of the cut-outs and off the board edge by its clearance;
/// - the pour's void (`Board::plane_void`) from every other net's copper, the hole
///   clearance from its drills, and out of keepouts and areas without pours
///   (`Board::pour_keepouts`);
/// - its clearance from every pad of the net the zone does not join;
/// - clear of the outlines of zones that fill before this one: another net's fill keeps off
///   the track itself, so without the track it would take that room from this pour, and the
///   abutting fills of the net's own zones may be joined by the track only;
/// - the relief gap from every pad the zone joins by thermal spokes; or, over that gap, on
///   a spoke the filler keeps (`thermal_pads`) of a pad that has [`MIN_RESOLVED_SPOKES`]
///   of them without the track.
///
/// Where the same room is not there for the track with its caps and at least the zone's
/// minimum width, each point of it must also survive the fill's pruning of what is narrower
/// ([`PourTest::holds_final`]).
///
/// Cross-hatched zones cover nothing here, nor do plane layers without a zone (their fill
/// is not modelled), nor zones whose source does not say how they are filled (Specctra
/// gives outlines only: the reliefs, clearance and minimum width the tool will pour with
/// are not known, so what its fill covers is not either).
pub fn tracks_in_own_pour(board: &Board, slack: Coord) -> Vec<TrackId> {
    let areas = board.copper_areas();
    let tracks: Vec<TrackId> = board
        .tracks()
        .filter(|(_, t)| t.seg.a != t.seg.b)
        .filter(|(_, t)| areas.iter().any(|a| a.zone.is_some() && a.net == t.net && a.layer == t.layer))
        .map(|(id, _)| id)
        .collect();
    if tracks.is_empty() {
        return Vec::new();
    }
    let mut pours = Pours { board, areas: &areas, slack, pads: HashMap::new() };
    for tp in thermal_pads(board) {
        pours.pads.insert((tp.area, tp.pad), tp);
    }
    let inside = crate::memo::par_map(&tracks, |&id| {
        let t = board.track(id);
        (0..areas.len()).filter(|&k| areas[k].net == t.net && areas[k].layer == t.layer).any(|k| pours.cover(k, id))
    });
    tracks.into_iter().zip(inside).filter(|&(_, c)| c).map(|(id, _)| id).collect()
}

/// How a pad of the zone's net stands to the fill.
enum Join {
    /// The pour flows over it.
    Solid,
    /// The pour keeps this far off it, spokes or none.
    Gap(Coord, bool),
}

struct Pours<'a> {
    board: &'a Board,
    areas: &'a [CopperArea],
    /// How far a track's edges may reach past the fill.
    slack: Coord,
    /// The thermal pads by area and pad.
    pads: HashMap<(usize, PadId), ThermalPad>,
}

impl Pours<'_> {
    fn join(&self, area: &CopperArea, pad: PadId) -> Join {
        let zone = area.zone.map(|z| self.board.zone(z));
        let pad = self.board.pad(pad);
        let relief = zone.and_then(|z| z.thermal);
        let gap = relief.map_or(0, |t| t.gap.max(0));
        match pad.thermal.connection.or(relief.map(|t| t.connection)) {
            Some(ZoneConnection::Thermal) => Join::Gap(gap, true),
            Some(ZoneConnection::ThroughHoleThermal) if pad.drill.is_some() => Join::Gap(gap, true),
            Some(ZoneConnection::None) => {
                Join::Gap(self.board.area_clearance(area).max(self.board.rules.limits.min_clearance), false)
            }
            _ => Join::Solid,
        }
    }

    /// Whether the fill of area `index` covers track `id` of its net ([`tracks_in_own_pour`]).
    fn cover(&self, index: usize, id: TrackId) -> bool {
        let (board, areas) = (self.board, self.areas);
        let area = &areas[index];
        let Some(zone) = area.zone.map(|z| board.zone(z)) else { return false };
        let track = board.track(id);
        let seg = track.seg;
        // No fill settings, no telling what the tool's fill covers.
        let Some(min_width) = zone.min_thickness.filter(|_| zone.thermal.is_some()) else { return false };
        if zone.hatched || !area.outline.contains(seg.a) {
            return false;
        }
        let limits = &board.rules.limits;
        let half = (track.width / 2 - self.slack).max(1);
        // The track without its end caps, and, where the fill's pruning keeps all of it for
        // sure, with them and as wide as that asks.
        let side = across(seg, half);
        let corners = vec![seg.a + side, seg.b + side, seg.b - side, seg.a - side];
        let Some(strip) = crate::geom::Polygon::try_new(corners).map(Shape::polygon) else { return false };
        let r = half.max(min_width / 2);
        let wide = Shape::track(seg.a, seg.b, 2 * r);
        // The outline, its cut-outs, the board edge and areas without pours.
        let on = |body: &Shape, r: Coord| {
            area.outline.edges().all(|e| Shape::track(e.a, e.b, 0).clearance_ok(body, 0))
                && !area.holes.iter().any(|h| Shape::polygon(h.clone()).intersects(body))
                && board.segment_edge_ok(seg.a, seg.b, r + board.edge_clearance(area.layer))
                && !board.pour_keepouts.iter().any(|k| k.layers.contains(area.layer) && k.blocks(body))
        };
        if !on(&strip, half) || !self.under_no_other(index, &strip) {
            return false;
        }
        let mut sure = on(&wide, r);
        // Other copper, holes and keepouts, and the net's own pads the pour stands off from.
        let widest_drill = board.padstacks().filter_map(|(_, p)| p.drill).max().unwrap_or(0);
        let relief = zone.thermal.map_or(0, |t| t.gap.max(0));
        let reach = board
            .rules
            .max_clearance()
            .max(board.area_clearance(area))
            .max(limits.min_hole_clearance + widest_drill / 2)
            .max(limits.min_clearance)
            .max(relief);
        let mut relieved: Vec<(PadId, Vec<ThermalSpoke>)> = Vec::new();
        for it in board.query_rect(area.layer, wide.bbox().inflate(reach)) {
            let Some(shape) = board.item_shape(it, area.layer) else { continue };
            let clear = |body: &Shape| match it {
                ItemRef::Keepout(k) => {
                    let k = board.keepout(k);
                    if !matches!(k.kind, KeepoutKind::All | KeepoutKind::Pour) {
                        return true;
                    }
                    if !k.exempts(Some(area.net)) {
                        return !k.blocks(body);
                    }
                    // What only this net may cross can be its own copper (a custom pad's
                    // rings), which a thermal pour stands off from.
                    zone.thermal.is_none_or(|t| t.connection == ZoneConnection::Solid)
                        || k.shape.clearance_ok(body, relief)
                }
                ItemRef::Pad(p) if board.item_net(it) == Some(area.net) => match self.join(area, p) {
                    Join::Solid => true,
                    Join::Gap(d, _) => shape.clearance_ok(body, d),
                },
                _ if board.item_net(it) == Some(area.net) => true,
                _ => {
                    shape.clearance_ok(body, board.plane_void(area, it))
                        && board
                            .item_hole(it)
                            .is_none_or(|(p, d)| Shape::circle(p, d / 2).clearance_ok(body, limits.min_hole_clearance))
                }
            };
            let clears = clear(&strip);
            if let ItemRef::Pad(p) = it {
                if board.item_net(it) == Some(area.net) && matches!(self.join(area, p), Join::Gap(_, true)) {
                    let spokes = if clears { Vec::new() } else { self.spokes(index, p) };
                    if !clears && spokes.len() < MIN_RESOLVED_SPOKES {
                        return false;
                    }
                    sure &= clear(&wide);
                    relieved.push((p, spokes));
                    continue;
                }
            }
            if !clears {
                return false;
            }
            sure &= clear(&wide);
        }
        sure || self.poured(index, seg, half, &relieved)
    }

    /// Whether `body` keeps clear of the zones that fill before area `index` (or may: the
    /// tool breaks ties of priority its own way).
    fn under_no_other(&self, index: usize, body: &Shape) -> bool {
        let board = self.board;
        let area = &self.areas[index];
        let priority = |a: &CopperArea| a.zone.map(|z| board.zone(z).priority);
        let mine = priority(area);
        self.areas.iter().enumerate().filter(|&(k, o)| k != index && o.layer == area.layer).all(|(_, o)| {
            let d = if o.net == area.net {
                0
            } else {
                let own = board.area_clearance(area).max(board.area_clearance(o));
                own.max(board.required_clearance(area.layer, Some(area.net), Some(o.net)))
            };
            priority(o) < mine || Shape::polygon(o.outline.clone()).clearance_ok(body, d)
        })
    }

    /// The spokes of pad `p` that the fill of area `index` keeps for sure: `thermal_pads`
    /// gives the pour [`POUR_SLACK`] where KiCad's rounding may decide; here each end must
    /// be on it without.
    fn spokes(&self, index: usize, p: PadId) -> Vec<ThermalSpoke> {
        let Some(tp) = self.pads.get(&(index, p)) else { return Vec::new() };
        let bb = tp.spokes.iter().map(|s| s.shape().bbox()).reduce(|a, b| a.union(&b));
        let fill = Fill::shared(self.board, &self.areas[index]);
        let Some(pour) = bb.and_then(|bb| self.pour(index, bb, &fill)) else { return Vec::new() };
        let kept = tp.spokes.iter().zip(&tp.resolved).filter(|&(_, r)| *r).map(|(s, _)| *s);
        kept.filter(|s| self.under_no_other(index, &s.shape()) && pour.holds_final(self.board, s.end)).collect()
    }

    /// The test for points of `near` on the pour of area `index`, where no zone that fills
    /// before it comes ([`PourTest`] without slack).
    fn pour<'b>(&'b self, index: usize, near: Rect, fill: &'b Fill) -> Option<PourTest<'b>> {
        let (board, area) = (self.board, &self.areas[index]);
        let zone = area.zone.map(|z| board.zone(z))?;
        let gap = zone.thermal.map_or(0, |t| t.gap.max(0));
        let min_width = zone.min_thickness.unwrap_or(board.rules.limits.min_trace_width).max(0);
        let mut reliefs: Vec<(&Shape, Coord)> = Vec::new();
        for it in board.query_rect(area.layer, near.inflate(gap + 2 * min_width)) {
            let ItemRef::Pad(p) = it else { continue };
            if board.item_net(it) == Some(area.net) && matches!(self.join(area, p), Join::Gap(_, true)) {
                reliefs.extend(board.pad(p).shape_on(area.layer).map(|s| (s, gap)));
            }
        }
        Some(PourTest { area, fill, reliefs, over: Vec::new(), half: min_width / 2, slack: 0 })
    }

    /// Whether the copper of the track `seg` (`half` either side) lies, point for point
    /// (every [`STEP`] along and across), on the fill of area `index`: on the pour where the
    /// minimum width keeps it, or, within the relief gap of a pad of `relieved` with spokes,
    /// on that pad or one of them.
    fn poured(&self, index: usize, seg: Segment, half: Coord, relieved: &[(PadId, Vec<ThermalSpoke>)]) -> bool {
        let (board, area) = (self.board, &self.areas[index]);
        let near = Shape::track(seg.a, seg.b, 2 * half).bbox();
        let fill = Fill::shared(board, area);
        let Some(pour) = self.pour(index, near, &fill) else { return false };
        let pads: Vec<(&Shape, &[ThermalSpoke])> = relieved
            .iter()
            .filter(|(_, spokes)| !spokes.is_empty())
            .filter_map(|(p, spokes)| Some((board.pad(*p).shape_on(area.layer)?, spokes.as_slice())))
            .collect();
        let lanes = (half + STEP - 1) / STEP;
        let sides: Vec<Point> = (-lanes..=lanes).map(|i| across(seg, half * i / lanes)).collect();
        along(seg, STEP).flat_map(|p| sides.iter().map(move |&s| p + s)).all(|p| {
            let dot = Shape::circle(p, 0);
            pads.iter().any(|(sh, spokes)| sh.intersects(&dot) || spokes.iter().any(|s| s.covers(p, 0.0)))
                || pour.holds_final(board, p)
        })
    }
}

/// The step from `seg`'s centre line to `d` beside it.
fn across(seg: Segment, d: Coord) -> Point {
    let (dx, dy) = ((seg.b.x - seg.a.x) as f64, (seg.b.y - seg.a.y) as f64);
    let k = d as f64 / dx.hypot(dy).max(1.0);
    Point::new((-dy * k).round() as Coord, (dx * k).round() as Coord)
}

/// Points along `seg`, its ends included, at most `step` apart.
fn along(seg: Segment, step: Coord) -> impl Iterator<Item = Point> {
    let n = (seg.length() / step as f64).ceil().max(1.0) as i64;
    let d = seg.b - seg.a;
    (0..=n).map(move |i| Point::new(seg.a.x + d.x * i / n, seg.a.y + d.y * i / n))
}
