//! Non-functional pads.
//!
//! A via's pad on an inner layer where nothing of its net connects (no track, pad or copper
//! area of the net touches it) does no electrical work. It adds capacitance to the via
//! (Bogatin, *SI/PI Simplified* p 403), takes routing room, and fabricators ask for such
//! pads to be removed from inner layers (Ritchey, *Right the First Time* vol. 1, pp 513,
//! 587; Sierra Circuits, *HDI Design Guide* p 46). [`remove_unused_pads`] removes them,
//! keeping the end layers of each via's span (the capture pads), as KiCad's
//! `remove_unused_layers` with `keep_end_layers` does. On another net's plane a pad stays
//! when the plane's clearance alone would leave less than [`crate::drc::ANTIPAD_RING`]
//! around the drill: there the pad is what keeps the antipad large enough.

use std::cmp::Ordering;

use crate::board::Board;
use crate::ids::ItemRef;
use crate::ids::ViaId;
use crate::layer::LayerSet;

/// Inner layers of a via's span (end layers excluded) where its pad connects to nothing of
/// its net and has not been removed yet.
pub fn unused_via_layers(board: &Board, id: ViaId) -> LayerSet {
    let v = board.via(id);
    let mut out = LayerSet::default();
    let span: Vec<_> = v.layers.iter().collect();
    if span.len() < 3 || v.drill.is_none_or(|d| d <= 0) {
        return out;
    }
    let all_areas = board.copper_areas();
    let areas: Vec<_> = all_areas.iter().filter(|a| a.net == v.net).collect();
    for &(layer, ref shape) in &v.shapes {
        if layer == span[0] || layer == span[span.len() - 1] || v.pads_removed.contains(layer) {
            continue;
        }
        let touches = |s: &crate::geom::Shape| s.dist_cmp(shape, 0) != Ordering::Greater;
        let used = board.query_rect(layer, shape.bbox()).any(|it| match it {
            ItemRef::Track(t) => {
                let t = board.track(t);
                t.net == v.net && touches(&t.shape())
            }
            ItemRef::Pad(p) => {
                let p = board.pad(p);
                p.net == Some(v.net) && p.shape_on(layer).is_some_and(touches)
            }
            _ => false,
        }) || areas.iter().any(|a| a.layer == layer && a.touches(shape));
        // On a plane of another net the pad sets the antipad: without it the plane comes
        // to the clearance from the drill wall, which must still leave the antipad ring.
        let plane_too_close = board.stackup().layer(layer).kind != crate::layer::LayerKind::Signal
            && all_areas.iter().any(|a| {
                a.layer == layer
                    && a.net != v.net
                    && a.contains(v.position)
                    && board.required_clearance(layer, Some(a.net), Some(v.net)) < crate::drc::ANTIPAD_RING
            });
        if !used && !plane_too_close {
            out.insert(layer);
        }
    }
    out
}

/// Removes every via's non-functional inner pads ([`unused_via_layers`]). Returns how many
/// pads were removed. Locked vias are treated alike: removing a pad moves no copper that
/// connects anything.
pub fn remove_unused_pads(board: &mut Board) -> usize {
    let ids: Vec<ViaId> = board.vias().map(|(id, _)| id).collect();
    let mut n = 0;
    for id in ids {
        for layer in unused_via_layers(board, id).iter() {
            board.remove_via_pad(id, layer);
            n += 1;
        }
    }
    n
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::board::{FixedState, Padstack, Zone};
    use crate::geom::{Point, Polygon, Rect, Shape};
    use crate::layer::{LayerId, Stackup};
    use crate::rules::{LayerRule, NetClass, Rules};
    use crate::units::{MM, UM};

    #[test]
    fn inner_pads_without_connections_are_removed() {
        let rules = Rules::new(NetClass::new("DEFAULT", LayerRule::new(100 * UM, 100 * UM)));
        let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(20 * MM, 20 * MM)));
        let mut b = Board::new("nfp", Stackup::kicad_signal(6), rules, outline);
        let (sig, gnd) = (b.add_net("SIG", None).unwrap(), b.add_net("GND", None).unwrap());
        let all = b.stackup().all();
        let ps = b.add_padstack(Padstack::through("V", all, Shape::circle(Point::ORIGIN, 250 * UM), 250 * UM));
        let at = Point::new(10 * MM, 10 * MM);
        let v = b.add_via(sig, at, ps, None, FixedState::Unfixed).unwrap();
        // SIG leaves on In2; GND has a zone over the via's spot on In3 (another net's area
        // does not count).
        b.add_track(sig, LayerId(2), at, Point::new(15 * MM, 10 * MM), 100 * UM, FixedState::Unfixed).unwrap();
        let g = b.add_via(gnd, Point::new(5 * MM, 5 * MM), ps, None, FixedState::Unfixed).unwrap();
        b.add_zone(Zone {
            name: None,
            net: gnd,
            layer: LayerId(3),
            outline: Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(20 * MM, 20 * MM))),
            priority: 0,
            holes: Vec::new(),
            thermal: None,
            hatched: false,
            clearance: None,
            min_thickness: None,
            remove_islands: None,
        })
        .unwrap();
        let unused = |b: &Board, id| unused_via_layers(b, id).iter().map(|l| l.0).collect::<Vec<_>>();
        assert_eq!(unused(&b, v), vec![1, 3, 4]);
        assert_eq!(unused(&b, g), vec![1, 2, 4]);
        assert_eq!(remove_unused_pads(&mut b), 6);
        let via = b.via(v);
        assert_eq!(via.shape_on(LayerId(1)).unwrap().bbox().width(), 250 * UM, "the hole wall");
        assert_eq!(via.shape_on(LayerId(2)).unwrap().bbox().width(), 500 * UM, "kept");
        assert_eq!(via.pad_shapes().count(), 3);
        assert!(unused_via_layers(&b, v).is_empty(), "nothing left to remove");
        assert!(b.contains_item(ItemRef::Via(v)));
        assert!(crate::drc::check(&b).violations.is_empty(), "{:#?}", crate::drc::check(&b).violations);
    }
}
