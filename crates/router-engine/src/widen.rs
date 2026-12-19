//! Widening narrowed tracks back towards their class width.
//!
//! A single-ended connection that does not fit at its class width is routed at the
//! class's narrow width (`NetClass::narrow_width`) and keeps it all along its route,
//! though only a few places along it were too tight. On a rail whose class width comes
//! from its current (a KiCad `track_width` rule with a small `min` and a large `opt`),
//! that leaves amps on minimum-width copper. Here, after routing and the optimiser's
//! reshaping, every such track of a plain net (`drc::layout::plain_chains`: no delay,
//! length or return path to keep) is widened on its own centre line to the widest width
//! up to its class width that fits: probed like routed copper
//! (`Board::clearance_conflicts`, the board edge kept at the clearance fabs recommend),
//! and touching no pad, via or track of its net beyond its own chain that it did not
//! touch already (so no two connections the route kept apart, such as two capacitors'
//! own drops, are joined). Only the tight places stay narrow; the board stays as clean
//! as it was.

use std::collections::BTreeSet;

use router_core::drc::layout::plain_chains;
use router_core::ids::{ItemRef, TrackId};
use router_core::units::Coord;
use router_core::{Board, FixedState, LayerId, NetId, Shape};

/// Widths are tried in steps of this (nm), so widened tracks carry round numbers.
const WIDTH_STEP: Coord = 10_000;

/// Widens the narrowed tracks of `nets` (see the module docs). Returns the tracks
/// widened.
pub fn widen_narrowed(board: &mut Board, nets: &[NetId]) -> usize {
    let mut widened = 0;
    for chain in plain_chains(board) {
        if !nets.contains(&chain.net) {
            continue;
        }
        let nominal = class_width(board, chain.net, chain.layer);
        for &t in &chain.tracks {
            let Some(tr) = board.get_track(t).cloned() else { continue };
            if tr.fixed != FixedState::Unfixed || tr.width >= nominal {
                continue;
            }
            // What the track touches of its net now (beyond its own chain): widening may
            // not reach anything else (a neighbouring pad or via of the net would join
            // copper the route kept apart, such as two capacitors' own drops).
            let before = touched(board, &tr.shape(), tr.layer, tr.net, &chain.tracks);
            let fits = |w: Coord| {
                fits_at(board, t, w)
                    && touched(board, &Shape::track(tr.seg.a, tr.seg.b, w), tr.layer, tr.net, &chain.tracks)
                        .is_subset(&before)
            };
            // The widest width that fits (a track's room only shrinks as it widens, so the
            // widths that fit are an interval from its own width up).
            let steps = (nominal - tr.width) / WIDTH_STEP;
            let width_at = |k: Coord| if k >= steps { nominal } else { tr.width + k * WIDTH_STEP };
            let (mut lo, mut hi) = (0, steps.max(1));
            if fits(width_at(hi)) {
                lo = hi;
            } else {
                while hi - lo > 1 {
                    let mid = (lo + hi) / 2;
                    if fits(width_at(mid)) { lo = mid } else { hi = mid }
                }
            }
            if lo == 0 {
                continue;
            }
            board.remove_track(t);
            board
                .add_track(tr.net, tr.layer, tr.seg.a, tr.seg.b, width_at(lo), tr.fixed)
                .expect("a widened track stays inside the board");
            widened += 1;
        }
    }
    widened
}

/// `net`'s pads, vias and tracks (other than `own`) that `shape` on `layer` touches.
fn touched(board: &Board, shape: &Shape, layer: LayerId, net: NetId, own: &[TrackId]) -> BTreeSet<ItemRef> {
    board
        .query_rect(layer, shape.bbox())
        .filter(|&it| match it {
            ItemRef::Track(o) => board.track(o).net == net && !own.contains(&o),
            ItemRef::Via(v) => board.via(v).net == net,
            ItemRef::Pad(p) => board.pad(p).net == Some(net),
            _ => false,
        })
        .filter(|&it| board.item_shape(it, layer).is_some_and(|o| o.intersects(shape)))
        .collect()
}

/// The width a narrowed track of `net` is widened back to on `layer`: its class width
/// (never under the fab minimum); for a class whose width rule is scoped to some layers
/// with an `opt` above its `min` (`NetClass::min_trace_width_layers`: a rail's width for
/// its current, given on the outer layers only), at least that rule's width on the
/// layers it does not name. Copper inside the board needs more width than outer copper
/// for the same current (IPC-2221), so the outer width is a floor there, and only taken
/// where it fits. That holds for rails only (supply nets, or nets the design gives copper
/// areas): on a signal net such a rule is as likely an outer impedance width (microstrip),
/// which stripline must not take, so a rule with `(layer …)` reaches no other layer there.
fn class_width(board: &Board, net: NetId, layer: LayerId) -> Coord {
    let class = board.rules.class(board.net(net).class);
    let own = class.rule(layer).trace_width.max(board.rules.limits.min_trace_width);
    let rail_net = || board.net(net).kind.is_supply() || !board.areas_of(net).is_empty();
    match (class.min_trace_width, class.min_trace_width_layers) {
        (Some(min), Some(scoped)) if !scoped.contains(layer) && rail_net() => {
            let rail = scoped.iter().map(|l| class.rule(l).trace_width).max().unwrap_or(0);
            if rail > min { own.max(rail) } else { own }
        }
        _ => own,
    }
}

/// `true` if track `t` at width `w` keeps clear of other nets' copper, keepouts and
/// drills, and of the board edge by the clearance fabs recommend on its layer.
fn fits_at(board: &Board, t: TrackId, w: Coord) -> bool {
    let tr = board.track(t);
    let st = board.stackup();
    let fab = if tr.layer == st.top() || tr.layer == st.bottom() {
        router_core::rules::FAB_OUTER_EDGE_CLEARANCE
    } else {
        router_core::rules::FAB_INNER_EDGE_CLEARANCE
    };
    let edge = board.edge_clearance(tr.layer).max(fab) + w / 2;
    board.segment_edge_ok(tr.seg.a, tr.seg.b, edge)
        && !board.has_conflict(
            &Shape::track(tr.seg.a, tr.seg.b, w),
            tr.layer,
            Some(tr.net),
            router_core::board::ProbeKind::Track,
        )
}

#[cfg(test)]
mod tests {
    use super::*;
    use router_core::layer::{Layer, Stackup};
    use router_core::rules::{LayerRule, NetClass, Rules};
    use router_core::units::UM;
    use router_core::{LayerId, Point, Polygon, Rect};

    fn mm(x: f64, y: f64) -> Point {
        Point::new((x * 1e6).round() as i64, (y * 1e6).round() as i64)
    }

    /// A board with one class: 1 mm wide (0.3 mm at least), 0.2 mm clearance.
    fn board() -> Board {
        let st = Stackup::new(vec![Layer::signal("F.Cu"), Layer::signal("B.Cu")]);
        let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, mm(30.0, 20.0)));
        let mut class = NetClass::new("power", LayerRule::new(1_000 * UM, 200 * UM));
        class.min_trace_width = Some(300 * UM);
        Board::new("widen", st, Rules::new(class), outline)
    }

    /// A narrowed track with room on both sides is widened to its class width; one
    /// beside another net's copper only as far as the clearance allows, each track of a
    /// chain on its own; a track at its class width, and a locked one, are left alone.
    #[test]
    fn narrowed_tracks_widen_as_far_as_they_fit() {
        let mut b = board();
        let (p, q, s) = (b.add_net("P", None).unwrap(), b.add_net("Q", None).unwrap(), b.add_net("S", None).unwrap());
        let un = FixedState::Unfixed;
        b.add_track(p, LayerId(0), mm(2.0, 5.0), mm(12.0, 5.0), 400 * UM, un).unwrap();
        // Q's chain: two tracks, the second beside S's locked track 0.8 mm away (centre
        // to centre); at 0.2 mm clearance from its 0.3 mm copper Q takes 0.9 mm there.
        b.add_track(q, LayerId(0), mm(2.0, 10.0), mm(12.0, 10.0), 400 * UM, un).unwrap();
        b.add_track(q, LayerId(0), mm(12.0, 10.0), mm(22.0, 10.0), 400 * UM, un).unwrap();
        b.add_track(s, LayerId(0), mm(14.0, 10.8), mm(24.0, 10.8), 300 * UM, FixedState::UserFixed).unwrap();
        b.add_track(p, LayerId(1), mm(2.0, 15.0), mm(12.0, 15.0), 400 * UM, FixedState::UserFixed).unwrap();
        b.add_track(p, LayerId(0), mm(2.0, 18.0), mm(12.0, 18.0), 1_000 * UM, un).unwrap();
        let n = widen_narrowed(&mut b, &[p, q, s]);
        let width = |net: NetId, l: LayerId, a: Point| -> Vec<Coord> {
            b.tracks().filter(|(_, t)| t.net == net && t.layer == l && t.seg.a == a).map(|(_, t)| t.width).collect()
        };
        assert_eq!(width(p, LayerId(0), mm(2.0, 5.0)), [1_000 * UM], "free room: the class width");
        assert_eq!(width(q, LayerId(0), mm(2.0, 10.0)), [1_000 * UM], "free room: the class width");
        let tight = width(q, LayerId(0), mm(12.0, 10.0));
        assert!(tight.len() == 1 && (850 * UM..=900 * UM).contains(&tight[0]), "{tight:?}");
        assert_eq!(width(s, LayerId(0), mm(14.0, 10.8)), [300 * UM], "locked copper stays");
        assert_eq!(width(p, LayerId(1), mm(2.0, 15.0)), [400 * UM], "locked copper stays");
        assert_eq!(width(p, LayerId(0), mm(2.0, 18.0)), [1_000 * UM]);
        assert_eq!(n, 3);
        let r = router_core::drc::check(&b);
        assert!(r.is_clean(), "{:?}", r.violations);
    }

    /// A track is not widened into its net's copper that it did not touch: beside a
    /// parallel track of its own net it stops short of it.
    #[test]
    fn widening_joins_no_copper_of_the_net() {
        let mut b = board();
        let p = b.add_net("P", None).unwrap();
        let un = FixedState::Unfixed;
        // Two P tracks 0.8 mm apart (centre to centre), each its own connection.
        b.add_track(p, LayerId(0), mm(2.0, 10.0), mm(12.0, 10.0), 400 * UM, un).unwrap();
        b.add_track(p, LayerId(0), mm(2.0, 10.8), mm(12.0, 10.8), 400 * UM, un).unwrap();
        widen_narrowed(&mut b, &[p]);
        let w: Vec<Coord> = b.tracks().map(|(_, t)| t.width).collect();
        assert!(w.iter().all(|&w| w > 400 * UM), "{w:?}");
        assert!(w.iter().sum::<Coord>() < 2 * 800 * UM, "{w:?}: the two would touch");
    }

    /// A class whose width rule names the outer layers only (0.4 mm at least, 1 mm
    /// wanted) has its narrow inner tracks of rails widened towards the outer width too,
    /// not those of signal nets.
    #[test]
    fn inner_tracks_of_an_outer_width_rule_widen_to_it() {
        let st = Stackup::new(vec![Layer::signal("F.Cu"), Layer::signal("In1.Cu"), Layer::signal("B.Cu")]);
        let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, mm(30.0, 20.0)));
        let mut class = NetClass::new("rail", LayerRule::new(400 * UM, 200 * UM));
        for l in [LayerId(0), LayerId(2)] {
            class.set_layer_rule(l, LayerRule::new(1_000 * UM, 200 * UM));
        }
        class.min_trace_width = Some(400 * UM);
        class.min_trace_width_layers = Some([LayerId(0), LayerId(2)].into_iter().collect());
        let mut b = Board::new("widen", st, Rules::new(class), outline);
        let p = b.add_net("VCC5V0", None).unwrap();
        b.add_track(p, LayerId(1), mm(2.0, 10.0), mm(12.0, 10.0), 400 * UM, FixedState::Unfixed).unwrap();
        // A signal net of the class: the outer rule may be an impedance width, so its
        // inner track keeps the inner class width.
        let sig = b.add_net("SIG", None).unwrap();
        b.add_track(sig, LayerId(1), mm(2.0, 15.0), mm(12.0, 15.0), 400 * UM, FixedState::Unfixed).unwrap();
        assert_eq!(widen_narrowed(&mut b, &[p, sig]), 1);
        assert!(b.tracks().all(|(_, t)| t.width == if t.net == p { 1_000 * UM } else { 400 * UM }));
        let st = b.tracks().find(|(_, t)| t.net == sig).unwrap().0;
        b.remove_track(st);
        // Without the scoped rule the inner class width (0.4 mm) is all it asks for.
        let mut b2 = b.clone();
        let c = b2.rules.default_class();
        b2.rules.class_mut(c).min_trace_width_layers = None;
        let t: Vec<_> = b2.tracks().map(|(id, _)| id).collect();
        b2.remove_track(t[0]);
        b2.add_track(p, LayerId(1), mm(2.0, 10.0), mm(12.0, 10.0), 400 * UM, FixedState::Unfixed).unwrap();
        assert_eq!(widen_narrowed(&mut b2, &[p]), 0);
    }
}
