//! Power and heat: thermal vias and reliefs, copper weights, via current capacity.

use super::*;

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

/// How far beyond a [`starved_thermals_in`] window its pours are filled.
pub const STARVED_WINDOW_MARGIN: crate::units::Coord = 3_000_000;

/// Spokes a thermal relief needs to reach its pour (KiCad's `min_resolved_spokes` default).
pub const MIN_RESOLVED_SPOKES: usize = 2;

/// Pads joined to a pour of their net through thermal spokes (the zone's connection, or the
/// pad's own) of which fewer than [`MIN_RESOLVED_SPOKES`] reach the pour (KiCad
/// `starved_thermal`). Four spokes are cast from the pad's centre, along its own axes
/// (diagonals for a round pad, as KiCad draws them), across the relief gap and 0.1 mm
/// into the pour; a spoke counts
/// when its copper keeps clear of other nets (`Board::clearance_conflicts`) and its end
/// lands in the pour's fill (`router_core::fill`, which voids around other copper). As in
/// KiCad, copper of the net joined to the pad on that layer (tracks, and vias on the pad or
/// its tracks) that the pour reaches counts as a spoke each, and a pad no spoke reaches is
/// left to the connectivity check. One warning per pad and layer.
pub fn starved_thermals(board: &Board) -> Vec<Violation> {
    starved_thermals_in(board, None)
}

/// [`starved_thermals`] of the pads whose centres lie in `window` (all pads: `None`), for
/// judging a local change: the pours are filled only within [`STARVED_WINDOW_MARGIN`] of
/// the window, so compare its counts before and after, never with the board's.
pub fn starved_thermals_in(board: &Board, window: Option<crate::geom::Rect>) -> Vec<Violation> {
    use crate::board::{ProbeKind, ZoneConnection};
    use crate::geom::Core;
    let st = board.stackup();
    let mut out = Vec::new();
    for area in board.copper_areas() {
        let Some(t) = area.zone.and_then(|z| board.zone(z).thermal) else { continue };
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
            continue;
        }
        // A window pours only round itself (pieces cut at its edge, which spokes and
        // joined copper near the pads do not reach): for comparing a local change.
        let fill = match window {
            Some(w) => crate::fill::Fill::of_window(board, &area, w.inflate(STARVED_WINDOW_MARGIN)),
            None => crate::fill::Fill::of(board, &area),
        };
        for pid in pads {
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
            let spoke = pad.thermal.spoke_width.unwrap_or(t.spoke_width).max(1);
            let gap = t.gap.max(0);
            let at =
                |d: (f64, f64), r: f64| Point::new(c.x + (d.0 * r).round() as Coord, c.y + (d.1 * r).round() as Coord);
            let reached = dirs
                .iter()
                .filter(|&&d| {
                    let r = reach(d);
                    // Across the relief gap and one fill cell into the pour.
                    let end = at(d, r + (gap + 100 * crate::units::UM) as f64);
                    let track = Shape::track(at(d, r), end, spoke);
                    fill.piece_at(end).is_some()
                        && !board
                            .clearance_conflicts(&track, area.layer, Some(area.net), ProbeKind::Track)
                            .into_iter()
                            .any(|it| board.item_net(it) != Some(area.net))
                })
                .count();
            // KiCad leaves a pad no spoke reaches to the connectivity check (unconnected).
            if reached == 0 {
                continue;
            }
            // Copper of the net joined to the pad on this layer (tracks touching it, and vias
            // on it or on those tracks) that the pour reaches counts as a spoke each.
            let tracks: Vec<Shape> = board
                .tracks()
                .filter(|(_, tr)| tr.net == area.net && tr.layer == area.layer && shape.intersects(&tr.shape()))
                .map(|(_, tr)| tr.shape())
                .collect();
            let vias: Vec<Shape> = board
                .vias()
                .filter(|(_, v)| v.net == area.net)
                .filter_map(|(_, v)| v.shape_on(area.layer).cloned())
                .filter(|vs| vs.intersects(shape) || tracks.iter().any(|t| t.intersects(vs)))
                .collect();
            let joined = tracks.iter().chain(&vias).filter(|s| !fill.pieces_touching(s).is_empty()).count();
            let reached = reached + joined;
            if reached >= MIN_RESOLVED_SPOKES {
                continue;
            }
            let comp = board.component(pad.component);
            out.push(Violation {
                kind: ViolationKind::StarvedThermal,
                layer: Some(area.layer),
                a: ItemRef::Pad(pid),
                b: None,
                location: c,
                required: MIN_RESOLVED_SPOKES as Coord,
                actual: reached as f64,
                message: format!(
                    "starved thermal: {}-{} ({}) reaches its pour on {} through {reached} spoke(s) or track(s) ({} needed)",
                    comp.refdes,
                    pad.pin,
                    board.net(area.net).name,
                    st.layer(area.layer).name,
                    MIN_RESOLVED_SPOKES
                ),
            });
        }
    }
    out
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
