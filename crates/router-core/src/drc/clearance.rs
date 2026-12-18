//! Hard rules on copper: clearances between nets, edge and keepouts, widths, via sizes, annular rings, holes.

use super::*;

pub(super) fn check_occurrence(board: &Board, item: ItemRef, layer: LayerId, reach: Coord) -> (Vec<Violation>, usize) {
    let mut out = Vec::new();
    let mut pairs = 0;
    let Some(shape) = board.item_shape(item, layer) else {
        return (out, 0);
    };
    let net = board.item_net(item);
    let bbox = shape.bbox();
    let lname = &board.stackup().layer(layer).name;

    for other in board.query_rect(layer, bbox.inflate(reach)) {
        if other == item {
            continue;
        }
        let Some(oshape) = board.item_shape(other, layer) else { continue };
        if let ItemRef::Keepout(k) = other {
            let ko = board.keepout(k);
            let applies = match (ko.kind, item) {
                (_, ItemRef::Pad(_)) => false,
                (KeepoutKind::All, _) => true,
                (KeepoutKind::Track, ItemRef::Track(_)) => true,
                (KeepoutKind::Via, ItemRef::Via(_)) => true,
                _ => false,
            };
            pairs += 1;
            if applies && !ko.exempts(net) && ko.blocks(&shape) {
                out.push(Violation {
                    kind: ViolationKind::Keepout,
                    layer: Some(layer),
                    a: item,
                    b: Some(other),
                    location: marker(&bbox, &oshape.bbox(), 0),
                    required: 0,
                    actual: shape.gap(&oshape),
                    message: format!(
                        "{} intrudes into keepout {} on {lname}",
                        describe(board, item),
                        ko.name.as_deref().unwrap_or("")
                    ),
                });
            }
            continue;
        }
        // Visit each unordered pair once.
        if other < item {
            continue;
        }
        let onet = board.item_net(other);
        if net.is_some() && net == onet {
            continue;
        }
        // Pads of one part that share a pin name are one pin drawn as several pads (a
        // mounting hole with its ring of via pads, a split thermal pad): overlapping is
        // what they are for, with or without a net.
        if let (ItemRef::Pad(a), ItemRef::Pad(b)) = (item, other) {
            let (pa, pb) = (board.pad(a), board.pad(b));
            if pa.component == pb.component && pa.pin == pb.pin {
                continue;
            }
        }
        pairs += 1;
        let mut required = board.drc_clearance(layer, net, onet, &shape, &oshape);
        // A two-item custom rule replaces it (the last that matches, as in KiCad).
        if !board.rules.pair_rules.is_empty() {
            if let (Some(x), Some(y)) = (board.item_view(item, &shape), board.item_view(other, &oshape)) {
                if let Some(c) = board.pair_rule_clearance(layer, &x, &y) {
                    required = c.max(board.rules.limits.min_clearance).max(board.voltage_clearance(layer, net, onet));
                }
            }
        }
        // Pads of one part keep the land pattern's spacing when a rule gives one.
        if let (ItemRef::Pad(a), ItemRef::Pad(b), Some(c)) = (item, other, board.rules.same_part_pad_clearance) {
            if board.pad(a).component == board.pad(b).component {
                required = c;
            }
        }
        // Copper within `DRC_EPSILON` of the limit passes, as in KiCad's DRC (exported
        // designs carry nm rounding); router probes stay exact.
        match shape.dist_cmp(&oshape, (required - DRC_EPSILON).max(0)) {
            Ordering::Less => {
                let short = shape.intersects(&oshape);
                let gap = shape.gap(&oshape).max(0.0);
                let location = marker(&bbox, &oshape.bbox(), required / 2);
                let at = format!("({:.3}, {:.3}) mm", to_mm(location.x), board.report_y(location.y));
                out.push(Violation {
                    kind: if short { ViolationKind::Short } else { ViolationKind::Clearance },
                    layer: Some(layer),
                    a: item,
                    b: Some(other),
                    location,
                    required,
                    actual: gap,
                    message: if short {
                        format!(
                            "short between {} and {} on {lname} near {at}",
                            describe(board, item),
                            describe(board, other)
                        )
                    } else {
                        // Enough digits that the two figures differ (a gap just under the
                        // limit must not read "0.1500 < 0.1500").
                        let digits = (4..=6)
                            .find(|&d| format!("{:.d$}", gap / 1e6) != format!("{:.d$}", to_mm(required)))
                            .unwrap_or(6);
                        format!(
                            "clearance {:.digits$} mm < {:.digits$} mm between {} and {} on {lname} near {at}",
                            gap / 1e6,
                            to_mm(required),
                            describe(board, item),
                            describe(board, other)
                        )
                    },
                });
            }
            Ordering::Equal | Ordering::Greater => {}
        }
    }

    // Board edge: the shape must lie inside the outline and keep `edge_clearance` from it.
    let outline = board.outline();
    let edge = board.edge_clearance(layer);
    let inside = outline.contains(shape.core.anchor());
    let too_close = outline.edges().any(|e| shape.dist_cmp(&Shape::track(e.a, e.b, 0), edge) == Ordering::Less);
    if !inside || too_close {
        let actual = outline.edges().map(|e| shape.gap(&Shape::track(e.a, e.b, 0))).fold(f64::INFINITY, f64::min);
        out.push(Violation {
            kind: ViolationKind::EdgeClearance,
            layer: Some(layer),
            a: item,
            b: None,
            location: shape.core.anchor(),
            required: edge,
            actual: if inside { actual } else { -actual },
            message: if inside {
                format!(
                    "{} is {:.4} mm from the board edge (min {:.4} mm) on {lname}",
                    describe(board, item),
                    actual / 1e6,
                    to_mm(edge)
                )
            } else {
                format!("{} is outside the board outline on {lname}", describe(board, item))
            },
        });
    }
    (out, pairs)
}

/// Clearance shortfalls up to this much are not reported (KiCad's `DRCEpsilon`, 0.5 µm):
/// designs drawn in another tool carry nm rounding at the limit.
pub const DRC_EPSILON: Coord = 500;

/// Plated holes (vias, drilled pads) closer than `min_hole_clearance` to other nets'
/// copper, on every copper layer the hole passes. One violation per hole and item.
pub(super) fn hole_clearances(board: &Board) -> Vec<Violation> {
    let hc = board.rules.limits.min_hole_clearance;
    let mut out = Vec::new();
    if hc <= 0 {
        return out;
    }
    let holes = board
        .vias()
        .filter_map(|(id, v)| v.drill.map(|d| (ItemRef::Via(id), v.position, d, v.layers, Some(v.net))))
        .chain(board.pads().filter_map(|(id, p)| {
            // Plated: a drilled pad with copper.
            p.drill
                .filter(|&d| d > 0 && !p.shapes.is_empty())
                .map(|d| (ItemRef::Pad(id), p.position, d, p.layers, p.net))
        }))
        .collect::<Vec<_>>();
    for (hole, at, drill, layers, net) in holes {
        let mut seen = std::collections::BTreeSet::new();
        for l in layers.iter() {
            for other in board.hole_copper_conflicts(at, drill, l, net) {
                // Pads of one part sit as the land pattern places them.
                if let (ItemRef::Pad(a), ItemRef::Pad(b)) = (hole, other) {
                    if board.pad(a).component == board.pad(b).component {
                        continue;
                    }
                }
                if !seen.insert(other) {
                    continue;
                }
                let gap = board.item_shape(other, l).map_or(0.0, |s| Shape::circle(at, drill / 2).gap(&s));
                out.push(Violation {
                    kind: ViolationKind::HoleClearance,
                    layer: Some(l),
                    a: hole,
                    b: Some(other),
                    location: at,
                    required: hc,
                    actual: gap,
                    message: format!(
                        "hole clearance {:.4} mm < {:.4} mm between the hole of {} and {} on {}",
                        gap / 1e6,
                        to_mm(hc),
                        describe(board, hole),
                        describe(board, other),
                        board.stackup().layer(l).name
                    ),
                });
            }
        }
    }
    out
}

/// Per-item (non-pairwise) checks: track widths and via sizes.
pub(super) fn check_items(board: &Board) -> Vec<Violation> {
    let mut out = hole_clearances(board);
    let limits = board.rules.limits;
    for (id, v) in board.vias() {
        let Some(drill) = v.drill else { continue };
        for other in board.hole_conflicts(v.position, drill, v.layers, Some(ItemRef::Via(id))) {
            // Each via pair once (from the lower id); via-to-pad from the via.
            if matches!(other, ItemRef::Via(o) if o < id) {
                continue;
            }
            let (q, d) = match other {
                ItemRef::Via(o) => (board.via(o).position, board.via(o).drill.unwrap_or(0)),
                ItemRef::Pad(p) => (board.pad(p).position, board.pad(p).drill.unwrap_or(0)),
                _ => continue,
            };
            let wall = v.position.dist(q) - (drill + d) as f64 / 2.0;
            out.push(Violation {
                kind: ViolationKind::HoleToHole,
                layer: None,
                a: ItemRef::Via(id),
                b: Some(other),
                location: v.position,
                required: limits.min_hole_to_hole,
                actual: wall,
                message: format!(
                    "{} hole is {:.4} mm from the hole of {} (minimum {:.4} mm)",
                    describe(board, ItemRef::Via(id)),
                    wall / 1e6,
                    describe(board, other),
                    to_mm(limits.min_hole_to_hole)
                ),
            });
        }
    }
    for (id, t) in board.tracks() {
        let class = board.rules.class(board.net(t.net).class);
        // Neck-down relaxes the class's width inside its regions; it never asks more.
        let class_req = class.required_width(t.layer, board.rules.class_width_is_minimum, &limits);
        let required = match board.drc_neck_width_for(t.layer, t.seg, t.width) {
            Some(w) => w.min(class_req),
            None => class_req,
        };
        if t.width < required {
            out.push(Violation {
                kind: ViolationKind::TrackWidth,
                layer: Some(t.layer),
                a: ItemRef::Track(id),
                b: None,
                location: t.seg.a.midpoint(t.seg.b),
                required,
                actual: t.width as f64,
                message: format!(
                    "track width {:.4} mm < {:.4} mm ({} on {})",
                    to_mm(t.width),
                    to_mm(required),
                    class.name,
                    board.stackup().layer(t.layer).name
                ),
            });
        }
    }
    for (id, v) in board.vias() {
        let pad = v.pad_shapes().map(|(_, s)| s.bbox().width().min(s.bbox().height())).min().unwrap_or(0);
        // A via spanning exactly one dielectric (two adjacent layers) that is not a through
        // via (as it would be on a 2-layer board) is a laser microvia.
        let micro = board.is_microvia(v);
        let (min_drill, min_pad) = if micro {
            (limits.min_microvia_drill, limits.min_microvia_pad)
        } else {
            (limits.min_via_drill, limits.min_via_pad)
        };
        // The via's own drill, else its padstack's (router vias carry it there).
        let drill = v.drill.or(board.padstack(v.padstack).drill);
        let drill_bad = drill.is_some_and(|d| d < min_drill);
        if drill_bad || pad < min_pad {
            out.push(Violation {
                kind: ViolationKind::ViaSize,
                layer: None,
                a: ItemRef::Via(id),
                b: None,
                location: v.position,
                required: if drill_bad { min_drill } else { min_pad },
                actual: if drill_bad { drill.unwrap_or(0) as f64 } else { pad as f64 },
                message: format!(
                    "{} {} below fab minimum (drill {:.3} mm / pad {:.3} mm)",
                    if micro { "microvia" } else { "via" },
                    board.padstack(v.padstack).name,
                    to_mm(drill.unwrap_or(0)),
                    to_mm(pad)
                ),
            });
        }
    }
    out
}

/// Manufacturability of plated holes: annular rings (vias and through-hole pads, every
/// layer with copper), drill aspect ratios (vias), via and pin stubs, and microvia stack
/// depth.
pub(super) fn check_holes(board: &Board) -> Vec<Violation> {
    let mut out = annular_rings(board);
    out.extend(aspect_ratios(board));
    out.extend(via_stubs(board));
    out.extend(pin_stubs(board));
    out.extend(stacked_microvias(board));
    out
}

/// Annular rings of plated pads (`min_pad_annular_ring`) and vias (`min_annular_ring`):
/// the thinnest ring over the layers with copper.
fn annular_rings(board: &Board) -> Vec<Violation> {
    let lim = board.rules.limits;
    let st = board.stackup();
    let mut out = Vec::new();
    let ring_of = |shapes: &[(LayerId, Shape)], at: Point, drill: Coord| {
        shapes.iter().map(|(l, s)| (*l, s.depth_of(at) - drill as f64 / 2.0)).min_by(|a, b| a.1.total_cmp(&b.1))
    };
    let mut ring = |item: ItemRef, shapes: &[(LayerId, Shape)], at: Point, drill: Option<Coord>, min: Coord| {
        let Some(d) = drill.filter(|&d| d > 0 && min > 0) else { return };
        let what = if matches!(item, ItemRef::Pad(_)) { "pad" } else { "via" };
        if let Some((l, r)) = ring_of(shapes, at, d).filter(|&(_, r)| r < min as f64) {
            out.push(Violation {
                kind: ViolationKind::AnnularRing,
                layer: Some(l),
                a: item,
                b: None,
                location: at,
                required: min,
                actual: r,
                message: format!(
                    "{what} annular ring {:.3} mm < {:.3} mm on {} (drill {:.3} mm)",
                    r / 1e6,
                    to_mm(min),
                    st.layer(l).name,
                    to_mm(d)
                ),
            });
        }
    };
    for (id, p) in board.pads() {
        ring(ItemRef::Pad(id), &p.shapes, p.position, p.drill, lim.min_pad_annular_ring);
    }
    for (id, v) in board.vias() {
        let pads: Vec<(LayerId, Shape)> = v.pad_shapes().cloned().collect();
        ring(ItemRef::Via(id), &pads, v.position, v.drill, lim.min_annular_ring);
    }
    out
}

/// Drilled depth over drill (`max_aspect_ratio`; microvias `max_microvia_aspect_ratio`).
fn aspect_ratios(board: &Board) -> Vec<Violation> {
    let lim = board.rules.limits;
    let st = board.stackup();
    let mut out = Vec::new();
    for (id, v) in board.vias() {
        let (Some(d), Some(a), Some(b)) = (v.drill.filter(|&d| d > 0), v.layers.first(), v.layers.last()) else {
            continue;
        };
        let micro = board.is_microvia(v);
        let max = if micro { lim.max_microvia_aspect_ratio } else { lim.max_aspect_ratio };
        let depth = (st.layer_z(b) - st.layer_z(a)).abs();
        let ratio = depth as f64 / d as f64;
        if max > 0.0 && ratio > max * (1.0 + 1e-9) {
            out.push(Violation {
                kind: ViolationKind::AspectRatio,
                layer: None,
                a: ItemRef::Via(id),
                b: None,
                location: v.position,
                required: (d as f64 * max).round() as Coord,
                actual: depth as f64,
                message: format!(
                    "{} {} drills {:.3} mm with a {:.3} mm drill: aspect ratio {ratio:.2} > {max:.2}",
                    if micro { "microvia" } else { "via" },
                    board.padstack(v.padstack).name,
                    to_mm(depth),
                    to_mm(d)
                ),
            });
        }
    }
    out
}

/// The unused barrel of every via of a class with `max_via_stub`.
fn via_stubs(board: &Board) -> Vec<Violation> {
    let st = board.stackup();
    let mut out = Vec::new();
    for (id, v) in board.vias() {
        let Some(max) = board.rules.class(board.net(v.net).class).max_via_stub else { continue };
        let used = board.via_layers_used(v);
        let stub = st.via_stub(v.layers, used);
        if stub > max {
            out.push(Violation {
                kind: ViolationKind::ViaStub,
                layer: None,
                a: ItemRef::Via(id),
                b: None,
                location: v.position,
                required: max,
                actual: stub as f64,
                message: format!(
                    "via stub {:.3} mm > {:.3} mm ({} uses {} of {})",
                    to_mm(stub),
                    to_mm(max),
                    board.net(v.net).name,
                    layer_names(board, used),
                    layer_names(board, v.layers)
                ),
            });
        }
    }
    out
}

/// Through-hole pins of a class with `max_via_stub`.
fn pin_stubs(board: &Board) -> Vec<Violation> {
    let mut out = Vec::new();
    // Through-hole pins: the barrel beyond the layers the net leaves on, counted from the
    // component's side (a connector pin entered from the near layer is all stub).
    for (id, pad) in board.pads() {
        let Some(net) = pad.net else { continue };
        let Some(max) = board.rules.class(board.net(net).class).max_via_stub else { continue };
        let used = board.pad_layers_used(id);
        if used.is_empty() {
            continue;
        }
        let stub = board.pin_stub(id, used);
        if stub > max {
            let c = board.component(pad.component);
            out.push(Violation {
                kind: ViolationKind::ViaStub,
                layer: None,
                a: ItemRef::Pad(id),
                b: None,
                location: pad.position,
                required: max,
                actual: stub as f64,
                message: format!(
                    "pin stub {:.3} mm > {:.3} mm ({}-{}: {} leaves on {})",
                    to_mm(stub),
                    to_mm(max),
                    c.refdes,
                    pad.pin,
                    board.net(net).name,
                    layer_names(board, used)
                ),
            });
        }
    }
    out
}

/// Microvias stacked deeper than `max_stacked_microvias`.
fn stacked_microvias(board: &Board) -> Vec<Violation> {
    let lim = board.rules.limits;
    let mut out = Vec::new();
    if lim.max_stacked_microvias > 0 {
        // Microvias of one net whose drills overlap in plan, chained through consecutive
        // dielectrics, form a stack.
        let micro: Vec<(ViaId, &Via)> =
            board.vias().filter(|(_, v)| board.is_microvia(v) && v.drill.is_some()).collect();
        let stacked = |a: &Via, b: &Via| {
            let r = (a.drill.unwrap_or(0) + b.drill.unwrap_or(0)) / 2;
            a.net == b.net && a.position.dist2(b.position) < (r as i128) * (r as i128)
        };
        let max = lim.max_stacked_microvias as usize;
        for &(id, v) in &micro {
            // Count the stack downward from its topmost via only.
            let top = v.layers.first();
            if micro.iter().any(|(_, w)| w.layers.last() == top && stacked(v, w)) {
                continue;
            }
            let (mut depth, mut cur) = (1usize, v);
            while let Some((_, next)) =
                micro.iter().find(|(_, w)| w.layers.first() == cur.layers.last() && stacked(cur, w))
            {
                depth += 1;
                cur = next;
            }
            if depth > max {
                out.push(Violation {
                    kind: ViolationKind::StackedMicrovias,
                    layer: None,
                    a: ItemRef::Via(id),
                    b: None,
                    location: v.position,
                    required: max as Coord,
                    actual: depth as f64,
                    message: format!("{depth} microvias stacked at this point, at most {max} allowed"),
                });
            }
        }
    }
    out
}
