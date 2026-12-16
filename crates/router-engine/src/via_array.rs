//! Via arrays for high current: a class with `current_a` on a net without copper areas
//! needs enough vias at each layer change to carry it (Sierra Circuits, *PCB Via Design
//! Guide* p 40). After commit, every router via of such a net whose group (vias of the net
//! within `drc::VIA_GROUP`) cannot carry the current gets neighbours of the same padstack
//! and span, joined to it by a short track on each layer the net leaves it on, until the
//! group can, where they fit clear of everything else.

use router_core::board::ProbeKind;
use router_core::ids::ViaId;
use router_core::{Board, Coord, FixedState, ItemRef, LayerId, Point};

/// Adds parallel vias. Returns (added, groups still short).
pub(crate) fn reinforce(board: &mut Board, snap: Coord) -> (usize, usize) {
    let plating = board.rules.limits.via_plating;
    let with_area: std::collections::HashSet<_> = board.copper_areas().iter().map(|a| a.net).collect();
    let todo: Vec<ViaId> = board
        .vias()
        .filter(|(_, v)| {
            v.fixed == FixedState::Unfixed
                && !with_area.contains(&v.net)
                && board.rules.class(board.net(v.net).class).current_a.is_some()
        })
        .map(|(id, _)| id)
        .collect();
    let (mut added, mut short) = (0, 0);
    let group2 = (router_core::drc::VIA_GROUP as i128).pow(2);
    for id in todo {
        let v = board.via(id).clone();
        let class = board.rules.class(board.net(v.net).class);
        let amps = class.current_a.unwrap_or(0.0);
        let rise = class.temperature_rise_c.unwrap_or(router_core::current::DEFAULT_RISE_C);
        let drill = v.drill.or(board.padstack(v.padstack).drill).unwrap_or(0);
        let each = router_core::current::via_current_by(board.rules.limits.via_current_model, drill, plating, rise);
        if each <= 0.0 {
            continue;
        }
        let near =
            |b: &Board| b.vias().filter(|(_, w)| w.net == v.net && (w.position - v.position).norm2() <= group2).count();
        let need = (amps / each).ceil() as usize;
        if near(board) >= need {
            continue;
        }
        // Layers the net leaves the via on, with the width it leaves at.
        let used: Vec<(LayerId, Coord)> = v
            .layers
            .iter()
            .filter_map(|l| {
                let s = v.shape_on(l)?;
                let mut width = None;
                let mut touched = false;
                for it in board.query_rect(l, s.bbox()) {
                    match it {
                        ItemRef::Track(t) => {
                            let t = board.track(t);
                            if t.net == v.net && (t.seg.a == v.position || t.seg.b == v.position) {
                                width = Some(width.map_or(t.width, |w: Coord| w.max(t.width)));
                                touched = true;
                            }
                        }
                        ItemRef::Pad(p) => {
                            let p = board.pad(p);
                            touched |= p.net == Some(v.net) && p.shape_on(l).is_some_and(|ps| s.intersects(ps));
                        }
                        _ => {}
                    }
                }
                touched.then(|| (l, width.unwrap_or_else(|| class.rule(l).trace_width)))
            })
            .collect();
        if used.is_empty() {
            continue;
        }
        let ps = board.padstack(v.padstack);
        let pad = ps.shapes.iter().map(|(_, s)| s.bbox().width()).max().unwrap_or(0);
        let pitch = pad.max(drill + board.rules.limits.min_hole_to_hole);
        let span = {
            let mut ls = v.layers.iter();
            let lo = ls.next();
            (lo, v.layers.iter().last())
        };
        let span = match span {
            (Some(a), Some(b)) => Some((a, b)),
            _ => None,
        };
        let edge = board.edge_clearance_over(v.layers) + pad / 2;
        let round = |x: f64| ((x / snap as f64).round() as Coord) * snap;
        let mut spots = Vec::new();
        for k in 1..=2 {
            for d in 0..8 {
                let a = d as f64 * std::f64::consts::FRAC_PI_4;
                let r = pitch as f64 * k as f64;
                spots.push(Point::new(v.position.x + round(r * a.cos()), v.position.y + round(r * a.sin())));
            }
        }
        for q in spots {
            if near(board) >= need {
                break;
            }
            let fits = board.edge_ok(q, edge)
                && board.hole_conflicts(q, drill, v.layers, None).is_empty()
                && board
                    .padstack(v.padstack)
                    .shapes
                    .iter()
                    .filter(|(l, _)| v.layers.contains(*l))
                    .all(|(l, s)| !board.has_conflict(&s.translated(q), *l, Some(v.net), ProbeKind::Via))
                && board.hole_clear(q, drill, v.layers, Some(v.net))
                && used.iter().all(|&(l, w)| {
                    let t = router_core::Shape::track(v.position, q, w);
                    !board.has_conflict(&t, l, Some(v.net), ProbeKind::Track)
                });
            if !fits {
                continue;
            }
            let Ok(nv) = board.add_via(v.net, q, v.padstack, span, FixedState::Unfixed) else { continue };
            let mut ok = true;
            let mut laid = Vec::new();
            for &(l, w) in &used {
                match board.add_track(v.net, l, v.position, q, w, FixedState::Unfixed) {
                    Ok(t) => laid.push(t),
                    Err(_) => ok = false,
                }
            }
            if ok {
                board.set_via_finish(nv, v.finish);
                added += 1;
            } else {
                for t in laid {
                    board.remove_track(t);
                }
                board.remove_via(nv);
            }
        }
        if near(board) < need {
            short += 1;
        }
    }
    (added, short)
}
