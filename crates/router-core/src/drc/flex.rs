//! Flex circuits: bend areas.

use super::*;

/// How far plated holes keep from a flex bend (Sierra Circuits, *Flex Design Guide* p 12).
pub const BEND_HOLE_MARGIN: Coord = 500_000;

/// Flex bend areas (`Board::bend_areas`): no plated hole within [`BEND_HOLE_MARGIN`] of
/// one, conductors crossing at right angles to the bend axis, and planes across it
/// cross-hatched, since a solid flood does not bend (Sierra Circuits, *Flex Design Guide*
/// pp 12, 14–15). One warning per bend and kind, counted, at the first offender.
pub fn flex_bends(board: &Board) -> Vec<Violation> {
    let mut out = Vec::new();
    for bend in &board.bend_areas {
        let region = Shape::polygon(bend.outline.clone());
        let near = Shape { core: region.core.clone(), inflate: BEND_HOLE_MARGIN };
        let (ax, ay) = {
            let a = (bend.axis_mdeg as f64 / 1000.0).to_radians();
            (a.cos(), a.sin())
        };
        let mut holes: Vec<(ItemRef, Point)> = Vec::new();
        let mut angled: Vec<(ItemRef, Point)> = Vec::new();
        // Zones are not indexed items: a solid pour is reported against the bend's own via
        // keepout (the sidecar adds one), else the first track or hole found.
        let anchor = board
            .keepouts()
            .find(|(_, k)| k.name.as_deref() == Some(bend.name.as_str()))
            .map(|(id, _)| ItemRef::Keepout(id));
        let mut solid: Vec<(ItemRef, Point, LayerId)> = Vec::new();
        for (id, v) in board.vias() {
            if v.drill.is_some() && near.contains_point(v.position) {
                holes.push((ItemRef::Via(id), v.position));
            }
        }
        for (id, p) in board.pads() {
            if p.drill.is_some() && near.contains_point(p.position) {
                holes.push((ItemRef::Pad(id), p.position));
            }
        }
        let mut inside: Vec<(crate::ids::TrackId, Shape, LayerId, Point)> = Vec::new();
        for (id, t) in board.tracks() {
            if t.shape().dist_cmp(&region, 0) == Ordering::Greater {
                continue;
            }
            inside.push((id, t.shape(), t.layer, t.seg.a));
            // Along the fold line the copper bends with it; any slant puts it under
            // shear. Perpendicular within 1°.
            let d = t.seg.b - t.seg.a;
            let len = (d.x as f64).hypot(d.y as f64);
            if len > 0.0 && ((d.x as f64 * ax + d.y as f64 * ay) / len).abs() > 1f64.to_radians().sin() {
                angled.push((ItemRef::Track(id), t.seg.a));
            }
        }
        for (_, z) in board.zones() {
            if !z.hatched && Shape::polygon(z.outline.clone()).dist_cmp(&region, 0) != Ordering::Greater {
                let Some(a) = anchor.or(holes.first().map(|h| h.0)).or(angled.first().map(|h| h.0)) else { continue };
                solid.push((a, bend.outline.bbox().center(), z.layer));
            }
        }
        let mut push = |what: &str, items: &[(ItemRef, Point)], layer: Option<LayerId>| {
            let Some(&(a, at)) = items.first() else { return };
            out.push(Violation {
                kind: ViolationKind::FlexBend,
                layer,
                a,
                b: None,
                location: at,
                required: 0,
                actual: items.len() as f64,
                message: format!(
                    "flex bend {}: {} {what}, the first at ({:.3}, {:.3}) mm",
                    bend.name,
                    items.len(),
                    to_mm(at.x),
                    board.report_y(at.y)
                ),
            });
        };
        push("plated hole(s) within 0.5 mm of the bend", &holes, None);
        push("track(s) cross the bend not at right angles to its axis", &angled, None);
        // Traces on different layers stacked over one another stiffen the bend and thin
        // at its radius: they are staggered (SC 07 pp 15, 22).
        let stacked: Vec<(ItemRef, Point)> = inside
            .iter()
            .enumerate()
            .filter(|(i, (_, s, l, _))| {
                inside[..*i]
                    .iter()
                    .chain(&inside[i + 1..])
                    .any(|(_, o, ol, _)| ol != l && s.dist_cmp(o, 0) != Ordering::Greater)
            })
            .map(|(_, &(id, _, _, at))| (ItemRef::Track(id), at))
            .collect();
        push("track(s) stacked over a track on another layer; stagger them", &stacked, None);
        let solid_items: Vec<(ItemRef, Point)> = solid.iter().map(|&(i, p, _)| (i, p)).collect();
        push("solid pour(s) across the bend; cross-hatch them", &solid_items, solid.first().map(|s| s.2));
    }
    out
}
