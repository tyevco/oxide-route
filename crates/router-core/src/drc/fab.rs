//! Manufacturability: solder mask, antipads, drill to copper, laminations, edge advice, vias in pads, acid traps.

use super::*;

/// Solder-mask openings on the outer layers. A pad's opening is its copper grown by its
/// margin (`PadMask::margin`, else `limits.mask_expansion`); pads without mask data are
/// open wherever they have outer copper. Two openings of pads of different nets must leave
/// `limits.min_mask_web` of mask between them (Sierra Circuits, *DFM Handbook* pp 61–68:
/// about 4 mil for green, 5 mil for other colours), else solder can bridge them; and no
/// other net's track may lie bare inside an opening. Vias left bare through the mask
/// (`Board::via_mask_open`; tented by default, as tenting keeps solder off them, Sierra
/// Circuits, *PCB Via Design Guide* p 56) open like pads at the board's expansion and need
/// the same web to other nets' openings and to soldered pads of their own net. One warning
/// per pair.
pub fn solder_mask(board: &Board) -> Vec<Violation> {
    let st = board.stackup();
    let mut out = Vec::new();
    let sides = [(st.top(), true), (st.bottom(), false)];
    for (layer, top) in sides {
        if top && layer == st.bottom() && st.len() > 1 {
            continue;
        }
        let m = MaskSide { layer, top, side: st.layer(layer).name.clone() };
        out.extend(pad_openings(board, &m));
        out.extend(bare_vias(board, &m));
    }
    out
}

/// One outer side of the board for the solder-mask checks.
struct MaskSide {
    layer: LayerId,
    top: bool,
    /// The layer's name, for messages.
    side: String,
}

impl MaskSide {
    /// A pad's mask opening on this side: its copper and its mask expansion (the pad's
    /// own margin, else the board's), if the mask is open there.
    fn opening<'b>(&self, board: &'b Board, id: crate::ids::PadId) -> Option<(&'b Shape, Coord)> {
        let p = board.pad(id);
        let shape = p.shape_on(self.layer)?;
        let open = p.mask.is_none_or(|m| if self.top { m.top } else { m.bottom });
        open.then(|| (shape, p.mask.and_then(|m| m.margin).unwrap_or(board.rules.limits.mask_expansion)))
    }
}

/// Pad openings on one side: the web to other nets' openings, and other nets' tracks
/// bare inside an opening.
fn pad_openings(board: &Board, m: &MaskSide) -> Vec<Violation> {
    let lim = &board.rules.limits;
    let web = lim.min_mask_web;
    let (layer, side) = (m.layer, &m.side);
    let mut out = Vec::new();
    for (a, pa) in board.pads() {
        let Some((sa, ma)) = m.opening(board, a) else { continue };
        let reach = sa.bbox().inflate(ma.max(0) + web + lim.mask_expansion.max(0) + 500_000);
        for item in board.query_rect(layer, reach) {
            match item {
                ItemRef::Pad(b) if b > a => {
                    let pb = board.pad(b);
                    if pa.net.is_some() && pa.net == pb.net {
                        continue;
                    }
                    let Some((sb, mb)) = m.opening(board, b) else { continue };
                    let left = sa.gap(sb) - (ma + mb) as f64;
                    if left >= web as f64 {
                        continue;
                    }
                    let (ca, cb) = (board.component(pa.component), board.component(pb.component));
                    let what = if left <= 0.0 {
                        "merge".to_string()
                    } else {
                        format!("leave a {:.3} mm web (minimum {:.3} mm)", left / 1e6, to_mm(web))
                    };
                    out.push(Violation {
                        kind: ViolationKind::SolderMask,
                        layer: Some(layer),
                        a: ItemRef::Pad(a),
                        b: Some(ItemRef::Pad(b)),
                        location: Point::new((pa.position.x + pb.position.x) / 2, (pa.position.y + pb.position.y) / 2),
                        required: web,
                        actual: left,
                        message: format!(
                            "solder mask: the openings of {}-{} and {}-{} on {side} {what}",
                            ca.refdes, pa.pin, cb.refdes, pb.pin
                        ),
                    });
                }
                ItemRef::Track(t) if ma > 0 => {
                    let tr = board.track(t);
                    if Some(tr.net) == pa.net {
                        continue;
                    }
                    if tr.shape().gap(sa) < ma as f64 {
                        let c = board.component(pa.component);
                        out.push(Violation {
                            kind: ViolationKind::SolderMask,
                            layer: Some(layer),
                            a: ItemRef::Pad(a),
                            b: Some(item),
                            location: pa.position,
                            required: ma,
                            actual: tr.shape().gap(sa),
                            message: format!(
                                "solder mask: {} copper lies bare in the opening of {}-{} on {side}",
                                board.net(tr.net).name,
                                c.refdes,
                                pa.pin
                            ),
                        });
                    }
                }
                _ => {}
            }
        }
    }
    out
}

/// Bare (untented) vias on one side.
fn bare_vias(board: &Board, m: &MaskSide) -> Vec<Violation> {
    let lim = &board.rules.limits;
    let web = lim.min_mask_web;
    let (layer, top, side) = (m.layer, m.top, &m.side);
    let mut out = Vec::new();
    // Bare (untented) vias: their opening needs the web to every pad opening of
    // another net (bridging) and to soldered pads of their own net (solder runs down
    // the hole: a dog-bone needs a mask dam).
    for (vid, v) in board.vias() {
        if !board.via_mask_open(v, top) {
            continue;
        }
        let Some(sv) = v.shape_on(layer) else { continue };
        let mv = lim.mask_expansion;
        let sealed = board.via_filled_and_capped(v);
        let reach = sv.bbox().inflate(mv.max(0) + web + lim.mask_expansion.max(0) + 500_000);
        for item in board.query_rect(layer, reach) {
            let ItemRef::Pad(b) = item else { continue };
            let pb = board.pad(b);
            let Some((sb, mb)) = m.opening(board, b) else { continue };
            if pb.net == Some(v.net) {
                let soldered = pb.mask.is_none_or(|m| if top { m.paste_top } else { m.paste_bottom });
                // A via drilled into the pad is `OpenViaInPad`'s.
                let inside =
                    v.drill.is_some_and(|d| sb.dist_cmp(&Shape::circle(v.position, d / 2), 0) == Ordering::Less);
                if sealed || !soldered || inside || pb.drill.is_some() {
                    continue;
                }
            }
            let left = sv.gap(sb) - (mv + mb) as f64;
            if left >= web as f64 {
                continue;
            }
            let cb = board.component(pb.component);
            let what = if left <= 0.0 {
                "merges with".to_string()
            } else {
                format!("leaves a {:.3} mm web (minimum {:.3} mm) to", left / 1e6, to_mm(web))
            };
            out.push(Violation {
                kind: ViolationKind::SolderMask,
                layer: Some(layer),
                a: ItemRef::Via(vid),
                b: Some(item),
                location: v.position,
                required: web,
                actual: left,
                message: format!(
                    "solder mask: the bare {} via at ({:.3}, {:.3}) mm {what} the opening of {}-{} on {side}",
                    board.net(v.net).name,
                    to_mm(v.position.x),
                    board.report_y(v.position.y),
                    cb.refdes,
                    pb.pin
                ),
            });
        }
    }
    out
}

/// Plane copper kept back from another net's drill wall: the antipad is to be the drill
/// plus 16 mil (IPC-4761; Sierra Circuits, *PCB Via Design Guide* p 43 and *DFM Handbook*
/// p 38; Ritchey, *Right the First Time* vol. 1 p 592), so drill wander and plating
/// cannot reach the plane. Taken as its metric round figure, 0.2 mm a side (a 0.2 mm
/// drill in a 0.6 mm hole passes; 8 mil exactly would fail it by 3 µm).
pub const ANTIPAD_RING: Coord = 200_000;

/// Drilled items (vias, plated pins) of other nets whose clearance hole in a plane (their
/// copper on the layer, or their drill where it has none, grown by the pour's clearance)
/// leaves less than [`ANTIPAD_RING`] between the drill wall and the plane. One warning
/// per plane with the count and the tightest item.
pub fn antipad_sizes(board: &Board) -> Vec<Violation> {
    let st = board.stackup();
    let mut out = Vec::new();
    for area in board.copper_areas() {
        if st.layer(area.layer).kind == crate::layer::LayerKind::Signal {
            continue;
        }
        let mut count = 0;
        let mut worst: Option<(ItemRef, Point, f64, Coord)> = None;
        for it in board.query_rect(area.layer, area.outline.bbox()) {
            let net = board.item_net(it);
            if net == Some(area.net) {
                continue;
            }
            let (shape, drill, at) = match it {
                ItemRef::Via(v) => {
                    let v = board.via(v);
                    (v.shape_on(area.layer).cloned(), v.drill, v.position)
                }
                ItemRef::Pad(p) => {
                    let p = board.pad(p);
                    (p.shape_on(area.layer).cloned(), p.drill, p.position)
                }
                _ => continue,
            };
            let Some(drill) = drill.filter(|&d| d > 0) else { continue };
            if !area.contains(at) {
                continue;
            }
            let reach = shape.map_or(drill as f64 / 2.0, |s| s.depth_of(at).max(drill as f64 / 2.0));
            let ring = reach + board.plane_void(&area, it) as f64 - drill as f64 / 2.0;
            if ring >= ANTIPAD_RING as f64 {
                continue;
            }
            count += 1;
            if worst.is_none_or(|w| ring < w.2) {
                worst = Some((it, at, ring, drill));
            }
        }
        let Some((it, at, ring, drill)) = worst else { continue };
        out.push(Violation {
            kind: ViolationKind::AntipadSize,
            layer: Some(area.layer),
            a: it,
            b: None,
            location: at,
            required: ANTIPAD_RING,
            actual: ring,
            message: format!(
                "antipad size: {count} clearance hole(s) in {} on {} are under drill + 0.4 mm; the tightest, {} at ({:.3}, {:.3}) mm, is {:.3} mm for a {:.3} mm drill",
                board.net(area.net).name,
                st.layer(area.layer).name,
                describe(board, it),
                to_mm(at.x),
                board.report_y(at.y),
                to_mm(drill) + 2.0 * ring / 1e6,
                to_mm(drill),
            ),
        });
    }
    out
}

/// Drilled items (vias, plated pins) of other nets whose clearance voids in a plane merge
/// or leave less than `limits.min_trace_width` of copper between them. A plane is a
/// copper area on a `Plane` or `Mixed` layer; an item's void is its copper on that layer
/// (its drill where it has none) grown by the clearance the pour keeps from it, as
/// `router_core::fill` cuts it. Antipads in via fields must not overlap and must leave a
/// defined web (Bogatin, *SI/PI Simplified* pp 247–248 and checklist item 54; Montrose,
/// *PCB Design Techniques for EMC* pp 152–154). One warning per pair of items and plane.
pub fn antipad_webs(board: &Board) -> Vec<Violation> {
    let st = board.stackup();
    let web = board.rules.limits.min_trace_width;
    let max_reach = board.rules.max_clearance();
    let mut out = Vec::new();
    for area in board.copper_areas() {
        if st.layer(area.layer).kind == crate::layer::LayerKind::Signal {
            continue;
        }
        let void = |item: ItemRef| -> Option<(Shape, Coord)> {
            let net = board.item_net(item);
            if net == Some(area.net) {
                return None;
            }
            let (shape, drill, at) = match item {
                ItemRef::Via(v) => {
                    let v = board.via(v);
                    (v.shape_on(area.layer).cloned(), v.drill, v.position)
                }
                ItemRef::Pad(p) => {
                    let p = board.pad(p);
                    (p.shape_on(area.layer).cloned(), p.drill, p.position)
                }
                _ => return None,
            };
            let drill = drill.filter(|&d| d > 0)?;
            if !area.contains(at) {
                return None;
            }
            let shape = shape.unwrap_or_else(|| Shape::circle(at, drill / 2));
            Some((shape, board.plane_void(&area, item)))
        };
        let mut seen: std::collections::BTreeSet<(ItemRef, ItemRef)> = Default::default();
        for a in board.query_rect(area.layer, area.outline.bbox()) {
            let Some((sa, ca)) = void(a) else { continue };
            let reach = sa.bbox().inflate(
                ca + web + max_reach.max(board.area_clearance(&area)) + sa.bbox().width().max(sa.bbox().height()),
            );
            for b in board.query_rect(area.layer, reach) {
                if b <= a || seen.contains(&(a, b)) {
                    continue;
                }
                let Some((sb, cb)) = void(b) else { continue };
                let left = sa.gap(&sb) - (ca + cb) as f64;
                if left >= web as f64 {
                    continue;
                }
                seen.insert((a, b));
                let at = Point::new(
                    (sa.core.anchor().x + sb.core.anchor().x) / 2,
                    (sa.core.anchor().y + sb.core.anchor().y) / 2,
                );
                let what = if left <= 0.0 {
                    "merge".to_string()
                } else {
                    format!("leave a {:.3} mm web (minimum {:.3} mm)", left / 1e6, to_mm(web))
                };
                out.push(Violation {
                    kind: ViolationKind::AntipadWeb,
                    layer: Some(area.layer),
                    a,
                    b: Some(b),
                    location: at,
                    required: web,
                    actual: left,
                    message: format!(
                        "antipad web: the clearance holes in {} on {} at ({:.3}, {:.3}) mm {what}",
                        board.net(area.net).name,
                        st.layer(area.layer).name,
                        to_mm(at.x),
                        board.report_y(at.y),
                    ),
                });
            }
        }
    }
    out
}

/// Inner-layer drill-to-copper a fab holds (nm): from the drilled hole's wall to the
/// nearest copper of another net. It grows with the cores pressed together, whose
/// registration errors add up, and with sequential laminations (blind or buried holes are
/// drilled before the final press and registered again). Sierra Circuits, *DFM Handbook*
/// pp 20–21, 12 × 18 in panel: single lamination 5 / 5.5 / 5.5 / 7 mil for 1 / 2 / 3 / ≥ 4
/// cores; sequential 6 / 6.5 / 7 / 8 mil.
pub fn drill_to_copper(cores: usize, sequential: bool) -> Coord {
    const MIL: Coord = 25_400;
    let tenths = match (sequential, cores) {
        (false, 0..=1) => 50,
        (false, 2..=3) => 55,
        (false, _) => 70,
        (true, 0..=1) => 60,
        (true, 2) => 65,
        (true, 3) => 70,
        (true, _) => 80,
    };
    tenths * MIL / 10
}

/// Cores in a foil-built stackup of `copper` layers: one per pair of inner layers, at
/// least one.
pub fn core_count(copper: usize) -> usize {
    (copper.saturating_sub(2) / 2).max(1)
}

/// Copper of other nets on inner layers within the fab's drill-to-copper of a drilled
/// hole's wall (`limits.min_drill_to_copper`, else [`drill_to_copper`] for the stackup's
/// cores, sequential when the board has blind, buried or micro vias). Pours are not checked
/// (they keep their clearance from the hole's pad, see `antipad_webs`). One warning per
/// hole and item.
pub fn drill_to_copper_checks(board: &Board) -> Vec<Violation> {
    let st = board.stackup();
    let n = st.len();
    let mut out = Vec::new();
    if n < 3 {
        return out;
    }
    let all = st.all();
    let holes: Vec<(ItemRef, Point, Coord, LayerSet, Option<crate::ids::NetId>)> = board
        .vias()
        .filter_map(|(id, v)| {
            v.drill.filter(|&d| d > 0).map(|d| (ItemRef::Via(id), v.position, d, v.layers, Some(v.net)))
        })
        .chain(board.pads().filter_map(|(id, p)| {
            p.drill.filter(|&d| d > 0).map(|d| (ItemRef::Pad(id), p.position, d, p.layers, p.net))
        }))
        .collect();
    let limit = match board.rules.limits.min_drill_to_copper {
        0 => drill_to_copper(core_count(n), holes.iter().any(|h| h.3 != all)),
        v => v,
    };
    let (top, bottom) = (st.top(), st.bottom());
    for &(hole, at, drill, span, net) in &holes {
        let r = drill / 2;
        let mut seen: Vec<ItemRef> = Vec::new();
        for l in span.iter().filter(|&l| l != top && l != bottom) {
            for it in board.query_rect(l, Rect::from_center(at, r + limit, r + limit)) {
                if it == hole || seen.contains(&it) || matches!(it, ItemRef::Keepout(_)) {
                    continue;
                }
                let other = board.item_net(it);
                if other.is_some() && other == net {
                    continue;
                }
                let Some(shape) = board.item_shape(it, l) else { continue };
                let wall = shape.gap(&Shape::circle(at, 0)) - r as f64;
                if wall >= limit as f64 {
                    continue;
                }
                seen.push(it);
                out.push(Violation {
                    kind: ViolationKind::DrillToCopper,
                    layer: Some(l),
                    a: hole,
                    b: Some(it),
                    location: at,
                    required: limit,
                    actual: wall,
                    message: format!(
                        "drill to copper: copper of another net {:.3} mm from the hole wall at ({:.3}, {:.3}) mm on {} (the fab holds {:.3} mm)",
                        wall.max(0.0) / 1e6,
                        to_mm(at.x),
                        board.report_y(at.y),
                        st.layer(l).name,
                        to_mm(limit),
                    ),
                });
            }
        }
    }
    out
}

/// Tracks and vias that keep the board's edge clearance (`Board::edge_clearance`) but
/// come nearer the edge than fabs recommend on their layer
/// ([`crate::rules::FAB_INNER_EDGE_CLEARANCE`], 15 mil, and
/// [`crate::rules::FAB_OUTER_EDGE_CLEARANCE`], 10 mil). It is advice: a narrow card tab
/// may need the room, so only a fab requirement given in `limits` binds the router.
/// Parts' pads are placed by the designer (edge fingers) and are not checked. One
/// warning per item.
pub fn fab_edge_clearances(board: &Board) -> Vec<Violation> {
    let st = board.stackup();
    let edges: Vec<(Rect, crate::geom::Segment)> = board.outline().edges().map(|e| (Rect::new(e.a, e.b), e)).collect();
    let mut out = Vec::new();
    let items = board
        .tracks()
        .map(|(id, t)| (ItemRef::Track(id), LayerSet::single(t.layer)))
        .chain(board.vias().map(|(id, v)| (ItemRef::Via(id), v.layers)));
    for (item, layers) in items {
        for l in layers.iter() {
            let design = board.edge_clearance(l);
            let fab = if l == st.top() || l == st.bottom() {
                crate::rules::FAB_OUTER_EDGE_CLEARANCE
            } else {
                crate::rules::FAB_INNER_EDGE_CLEARANCE
            };
            let need = design.max(fab);
            if need <= design {
                continue;
            }
            let Some(shape) = board.item_shape(item, l) else { continue };
            // (Edges whose box is further than that are further than that themselves.)
            let near = shape.bbox().inflate(need);
            let gap = edges
                .iter()
                .filter(|(b, _)| b.intersects(&near))
                .map(|(_, e)| shape.gap(&Shape::track(e.a, e.b, 0)))
                .fold(f64::INFINITY, f64::min);
            if gap < design as f64 || gap >= need as f64 {
                continue;
            }
            if !board.edge_ok(shape.core.anchor(), 0) {
                continue; // outside or on the edge: the hard check reports it
            }
            out.push(Violation {
                kind: ViolationKind::FabEdgeClearance,
                layer: Some(l),
                a: item,
                b: None,
                location: shape.core.anchor(),
                required: need,
                actual: gap,
                message: format!(
                    "fab edge clearance: {} is {:.3} mm from the board edge on {} (the fab holds {:.3} mm there)",
                    describe(board, item),
                    gap / 1e6,
                    st.layer(l).name,
                    to_mm(need),
                ),
            });
            break;
        }
    }
    out
}

/// Vias whose hole opens into a soldered surface-mount pad (paste on that side; the drill
/// overlaps the pad's copper on an outer layer) and that are not filled and plated over (`Board::via_filled_and_capped`):
/// the open hole wicks solder away from the joint and traps flux. Via-in-pad must be filled
/// and capped (Sierra Circuits, *DFM Handbook* pp 61–68; *PCB Via Design Guide* pp 15–18).
/// One warning per via.
pub fn open_vias_in_pads(board: &Board) -> Vec<Violation> {
    let st = board.stackup();
    let mut out = Vec::new();
    for (id, v) in board.vias() {
        if board.via_filled_and_capped(v) {
            continue;
        }
        let Some((pad, layer)) = soldered_pad_drilled(board, v) else { continue };
        out.push(Violation {
            kind: ViolationKind::OpenViaInPad,
            layer: Some(layer),
            a: ItemRef::Via(id),
            b: Some(ItemRef::Pad(pad)),
            location: v.position,
            required: 0,
            actual: 0.0,
            message: format!(
                "open via in pad: {} via at ({:.3}, {:.3}) mm is drilled into pad {} on {} and is not filled and capped",
                board.net(v.net).name,
                to_mm(v.position.x),
                board.report_y(v.position.y),
                describe(board, ItemRef::Pad(pad)),
                st.layer(layer).name,
            ),
        });
    }
    out
}

/// The soldered surface-mount pad (paste on that side; pads without mask data count) whose
/// copper the via's drill overlaps on an outer layer, with that layer.
pub fn soldered_pad_drilled(board: &Board, v: &crate::board::Via) -> Option<(crate::ids::PadId, LayerId)> {
    let st = board.stackup();
    let drill = v.drill.filter(|&d| d > 0)?;
    let hole = Shape::circle(v.position, drill / 2);
    [st.top(), st.bottom()].into_iter().filter(|&l| v.layers.contains(l)).find_map(|l| {
        board.query_rect(l, hole.bbox()).find_map(|it| match it {
            ItemRef::Pad(p) => {
                let pad = board.pad(p);
                // Only a soldered pad loses solder down the hole: one with paste on that
                // side (not one under mask, nor a bare sensing electrode).
                let soldered = pad.mask.is_none_or(|m| if l == st.top() { m.paste_top } else { m.paste_bottom });
                let overlaps = pad.drill.is_none()
                    && soldered
                    && pad.shape_on(l).is_some_and(|s| s.dist_cmp(&hole, 0) == Ordering::Less);
                overlaps.then_some((p, l))
            }
            _ => None,
        })
    })
}

/// Specifies as filled and capped (IPC-4761 type VII) every via `pick` selects that is
/// drilled into a soldered pad and is not already: a stage that places via-in-pad says so,
/// as via-in-pad must be (Sierra Circuits, *PCB Via Design Guide* p 56). Returns how many.
pub fn seal_vias_in_pads(board: &mut Board, pick: impl Fn(crate::ids::ViaId, &crate::board::Via) -> bool) -> usize {
    let seal: Vec<_> = board
        .vias()
        .filter(|&(id, v)| pick(id, v) && !board.via_filled_and_capped(v))
        .filter(|(_, v)| soldered_pad_drilled(board, v).is_some())
        .map(|(id, _)| id)
        .collect();
    for &id in &seal {
        let finish = board.via(id).finish;
        board.set_via_finish(id, crate::board::ViaFinish { filled: Some(true), capped: Some(true), ..finish });
    }
    seal.len()
}

/// Sequential laminations the board's holes default to when no limit is given: more
/// than three is a last resort (Sierra Circuits, *HDI Design Guide* p 14; p 23: a 3-N-3
/// build takes four lamination cycles and costs the most).
pub const DEFAULT_MAX_SEQUENTIAL_LAMINATIONS: u32 = 3;

/// Lamination cycles the board's holes need, and for each cycle after the first one hole
/// that needs it. A hole is drilled in the sub-composite whose faces are its own depth
/// from the nearer surface (`min(top, n − 1 − bottom)` in copper layers): through holes
/// and blind holes from the outside at depth 0, the final press; a 1-N-1 microvia L2–L3
/// or a buried core via at their depth. Each distinct depth is one press, the final one
/// always counted (a 2-N-2 build: three).
pub fn lamination_cycles(board: &Board) -> (usize, Vec<(usize, ItemRef, Point)>) {
    let st = board.stackup();
    let n = st.len();
    let mut depths: std::collections::BTreeMap<usize, (ItemRef, Point)> = Default::default();
    let holes = board
        .vias()
        .filter(|(_, v)| v.drill.is_some_and(|d| d > 0))
        .map(|(id, v)| (ItemRef::Via(id), v.position, v.layers))
        .chain(
            board
                .pads()
                .filter(|(_, p)| p.drill.is_some_and(|d| d > 0))
                .map(|(id, p)| (ItemRef::Pad(id), p.position, p.layers)),
        );
    for (item, at, span) in holes {
        let ids: Vec<usize> = span.iter().map(|l| l.idx()).collect();
        let (Some(&top), Some(&bottom)) = (ids.iter().min(), ids.iter().max()) else { continue };
        let depth = top.min(n.saturating_sub(1).saturating_sub(bottom));
        depths.entry(depth).or_insert((item, at));
    }
    let cycles = depths.len() + usize::from(!depths.contains_key(&0));
    (cycles, depths.into_iter().filter(|(d, _)| *d > 0).map(|(d, (i, p))| (d, i, p)).collect())
}

/// One warning when the board's holes need more sequential laminations than
/// `limits.max_sequential_laminations` (default [`DEFAULT_MAX_SEQUENTIAL_LAMINATIONS`]),
/// anchored at a hole of the deepest press.
pub fn sequential_laminations(board: &Board) -> Vec<Violation> {
    let max = match board.rules.limits.max_sequential_laminations {
        0 => DEFAULT_MAX_SEQUENTIAL_LAMINATIONS,
        m => m,
    } as usize;
    let (cycles, inner) = lamination_cycles(board);
    let sequential = cycles - 1;
    if sequential <= max {
        return Vec::new();
    }
    let Some(&(depth, item, at)) = inner.last() else { return Vec::new() };
    vec![Violation {
        kind: ViolationKind::SequentialLaminations,
        layer: None,
        a: item,
        b: None,
        location: at,
        required: max as Coord,
        actual: sequential as f64,
        message: format!(
            "sequential laminations: the holes need {sequential} presses after the first (at most {max}); the deepest is {depth} layers in, at ({:.3}, {:.3}) mm",
            to_mm(at.x),
            board.report_y(at.y),
        ),
    }]
}

/// Tracks of one net meeting at an acute angle: at a shared end point, or where one ends on
/// the other (a T-join). The wedge between them can trap etchant (EMA DFM guide p 5; Sierra
/// Circuits DFM handbook p 87); right angles are not traps (Ritchey, *Right the First
/// Time* v1 p 224). Exact integer test: the two directions away from the junction have a
/// positive dot product and are not parallel.
pub fn acute_angles(board: &Board) -> Vec<Violation> {
    acute_angles_of(board, None)
}

/// [`acute_angles`] of one net's tracks only (`None`: every net's).
pub fn acute_angles_of(board: &Board, only: Option<crate::ids::NetId>) -> Vec<Violation> {
    let mut out = Vec::new();
    let mut seen: std::collections::HashSet<(ItemRef, ItemRef)> = std::collections::HashSet::new();
    for (_, t) in board.tracks().filter(|(_, t)| only.is_none_or(|n| n == t.net)) {
        for p in [t.seg.a, t.seg.b] {
            // Under a pad or via of the net the copper fills the wedge.
            let covered = board.query_rect(t.layer, Rect::from_center(p, 1, 1)).any(|it| {
                matches!(it, ItemRef::Pad(_) | ItemRef::Via(_))
                    && board.item_net(it) == Some(t.net)
                    && board.item_shape(it, t.layer).is_some_and(|sh| sh.intersects(&Shape::circle(p, 0)))
            });
            if covered {
                continue;
            }
            // Directions away from `p` along each track of the net touching it.
            let mut rays: Vec<(ItemRef, Point)> = Vec::new();
            let mut tee = false;
            for it in board.query_rect(t.layer, Rect::from_center(p, 1, 1)) {
                let ItemRef::Track(o) = it else { continue };
                let ot = board.track(o);
                if ot.net != t.net || ot.layer != t.layer {
                    continue;
                }
                let s = ot.seg;
                if s.a == s.b {
                    continue;
                }
                if p == s.a {
                    rays.push((it, s.b - s.a));
                } else if p == s.b {
                    rays.push((it, s.a - s.b));
                } else if s.contains_point(p) {
                    tee = true;
                    rays.push((it, s.b - s.a));
                    rays.push((it, s.a - s.b));
                }
            }
            for (i, &(ia, ra)) in rays.iter().enumerate() {
                for &(ib, rb) in &rays[i + 1..] {
                    if ia == ib || ra.dot(rb) <= 0 || ra.cross(rb) == 0 {
                        continue;
                    }
                    let key = if ia < ib { (ia, ib) } else { (ib, ia) };
                    if !seen.insert(key) {
                        continue;
                    }
                    let deg = (ra.cross(rb) as f64).atan2(ra.dot(rb) as f64).abs().to_degrees();
                    out.push(Violation {
                        kind: ViolationKind::AcuteAngle,
                        layer: Some(t.layer),
                        a: key.0,
                        b: Some(key.1),
                        location: p,
                        required: 90,
                        actual: deg,
                        message: format!(
                            "acute angle: tracks of {} meet at {deg:.0}° ({}) on {} at ({:.3}, {:.3}) mm (acid trap)",
                            board.net(t.net).name,
                            if tee { "T-join" } else { "corner" },
                            board.stackup().layer(t.layer).name,
                            to_mm(p.x),
                            board.report_y(p.y)
                        ),
                    });
                }
            }
        }
    }
    out.sort_by_key(|x| (x.a, x.b));
    out
}
