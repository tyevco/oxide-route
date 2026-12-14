//! Design-rule checking.
//!
//! The DRC visits every (item, layer) occurrence in parallel (`rayon`), gathers neighbours
//! from the R*-tree within the largest clearance any class requires, and evaluates the exact
//! shape predicates against the layer-aware clearance of the two nets' classes. Results are
//! sorted, so reports are deterministic regardless of thread scheduling.

use std::cmp::Ordering;

use rayon::prelude::*;
use serde::{Deserialize, Serialize};

use crate::board::{Board, KeepoutKind};
use crate::geom::{Point, Rect, Shape};
use crate::ids::ItemRef;
use crate::layer::LayerId;
use crate::units::{Coord, to_mm};

/// Category of a rule violation.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub enum ViolationKind {
    /// Copper of two different nets overlaps or touches.
    Short,
    /// Copper of two different nets is closer than the required clearance.
    Clearance,
    /// Copper is closer to the board edge than allowed (or outside the board).
    EdgeClearance,
    /// A track or via intrudes into a keepout.
    Keepout,
    /// A track is narrower than its class (or the fab minimum) allows.
    TrackWidth,
    /// A via drill or pad is below the fabrication minimum.
    ViaSize,
    /// A via's hole is closer to another hole (any net) than `min_hole_to_hole`, or
    /// overlaps it (co-located vias).
    HoleToHole,
}

/// One rule violation.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Violation {
    /// Category.
    pub kind: ViolationKind,
    /// Layer the violation occurs on (if layer-specific).
    pub layer: Option<LayerId>,
    /// First offending item.
    pub a: ItemRef,
    /// Second offending item, for pairwise violations.
    pub b: Option<ItemRef>,
    /// Approximate location (for markers).
    pub location: Point,
    /// Required value (clearance, width, …) in nm.
    pub required: Coord,
    /// Actual value in nm (approximate).
    pub actual: f64,
    /// Human-readable description.
    pub message: String,
}

/// Result of a DRC run.
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct DrcReport {
    /// All violations, sorted by kind, layer and items.
    pub violations: Vec<Violation>,
    /// Number of (item, layer) occurrences visited.
    pub items_checked: usize,
    /// Number of exact pairwise shape tests performed.
    pub pairs_checked: usize,
}

impl DrcReport {
    /// `true` when no violations were found.
    pub fn is_clean(&self) -> bool {
        self.violations.is_empty()
    }

    /// Number of violations of one kind.
    pub fn count(&self, kind: ViolationKind) -> usize {
        self.violations.iter().filter(|v| v.kind == kind).count()
    }
}

/// Runs a full DRC over the board.
pub fn check(board: &Board) -> DrcReport {
    let occurrences: Vec<(ItemRef, LayerId)> = board
        .pads()
        .flat_map(|(id, p)| p.layers.iter().map(move |l| (ItemRef::Pad(id), l)))
        .chain(board.tracks().map(|(id, t)| (ItemRef::Track(id), t.layer)))
        .chain(board.vias().flat_map(|(id, v)| v.layers.iter().map(move |l| (ItemRef::Via(id), l))))
        .collect();

    let reach = board.rules.max_clearance();
    let results: Vec<(Vec<Violation>, usize)> =
        occurrences.par_iter().map(|&(item, layer)| check_occurrence(board, item, layer, reach)).collect();

    let mut violations: Vec<Violation> = Vec::new();
    let mut pairs_checked = 0;
    for (v, n) in results {
        violations.extend(v);
        pairs_checked += n;
    }
    violations.extend(check_items(board));
    violations.sort_by(|x, y| {
        (x.kind, x.a, x.b, x.layer).cmp(&(y.kind, y.a, y.b, y.layer)).then(x.location.cmp(&y.location))
    });
    // Multi-layer items (through-hole pads, vias) violate on every layer they span; report
    // each (kind, a, b) once.
    violations.dedup_by(|x, y| x.kind == y.kind && x.a == y.a && x.b == y.b);
    DrcReport { violations, items_checked: occurrences.len(), pairs_checked }
}

fn describe(board: &Board, item: ItemRef) -> String {
    let net = board.item_net(item).map_or_else(|| "<no net>".to_owned(), |n| board.net(n).name.clone());
    match item {
        ItemRef::Pad(id) => format!("pad {} ({net})", board.pad_label(id)),
        _ => format!("{} ({net})", item.kind_name()),
    }
}

fn marker(a: &Rect, b: &Rect, pad: Coord) -> Point {
    let (a, b) = (a.inflate(pad), b.inflate(pad));
    a.intersection(&b).map_or_else(|| a.center().midpoint(b.center()), |r| r.center())
}

fn check_occurrence(board: &Board, item: ItemRef, layer: LayerId, reach: Coord) -> (Vec<Violation>, usize) {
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
        pairs += 1;
        let required = board.effective_clearance(layer, net, onet, board.item_anchor(item), board.item_anchor(other));
        match shape.dist_cmp(&oshape, required) {
            Ordering::Less => {
                let short = shape.intersects(&oshape);
                let gap = shape.gap(&oshape).max(0.0);
                let location = marker(&bbox, &oshape.bbox(), required / 2);
                let at = format!("({:.3}, {:.3}) mm", to_mm(location.x), to_mm(location.y));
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
                        format!(
                            "clearance {:.4} mm < {:.4} mm between {} and {} on {lname} near {at}",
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
    let edge = board.rules.edge_clearance;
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

/// Per-item (non-pairwise) checks: track widths and via sizes.
fn check_items(board: &Board) -> Vec<Violation> {
    let mut out = Vec::new();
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
        let in_neck = board.in_neckdown_region(t.seg.a) && board.in_neckdown_region(t.seg.b);
        // Neck-down relaxes the class's width inside its courtyards; it never asks more.
        let class_req = class.required_width(t.layer, board.rules.class_width_is_minimum, &limits);
        let required = match (in_neck, board.rules.neckdown) {
            (true, Some(nd)) => nd.trace_width.max(limits.min_trace_width).min(class_req),
            _ => class_req,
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
        let pad = v.shapes.iter().map(|(_, s)| s.bbox().width().min(s.bbox().height())).min().unwrap_or(0);
        // A via spanning exactly one dielectric (two adjacent layers) that is not a through
        // via (as it would be on a 2-layer board) is a laser microvia.
        let st = board.stackup();
        let through = v.layers.first() == Some(st.top()) && v.layers.last() == Some(st.bottom());
        let micro = !through
            && v.layers.count() == 2
            && v.layers.first().zip(v.layers.last()).is_some_and(|(a, b)| b.0 == a.0 + 1);
        let (min_drill, min_pad) = if micro {
            (limits.min_microvia_drill, limits.min_microvia_pad)
        } else {
            (limits.min_via_drill, limits.min_via_pad)
        };
        let drill_bad = v.drill.is_some_and(|d| d < min_drill);
        if drill_bad || pad < min_pad {
            out.push(Violation {
                kind: ViolationKind::ViaSize,
                layer: None,
                a: ItemRef::Via(id),
                b: None,
                location: v.position,
                required: if drill_bad { min_drill } else { min_pad },
                actual: if drill_bad { v.drill.unwrap_or(0) as f64 } else { pad as f64 },
                message: format!(
                    "{} {} below fab minimum (drill {:.3} mm / pad {:.3} mm)",
                    if micro { "microvia" } else { "via" },
                    board.padstack(v.padstack).name,
                    to_mm(v.drill.unwrap_or(0)),
                    to_mm(pad)
                ),
            });
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::board::{FixedState, Footprint, FootprintPin, Keepout, Padstack, Placement};
    use crate::geom::Polygon;
    use crate::layer::{LayerSet, Stackup};
    use crate::rules::{LayerRule, NeckDown, NetClass, Rules};
    use crate::units::{MM, UM};

    fn board() -> Board {
        let mut rules = Rules::new(NetClass::new("DEFAULT", LayerRule::new(100 * UM, 100 * UM)));
        rules.edge_clearance = 200 * UM;
        let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(20 * MM, 20 * MM)));
        Board::new("drc", Stackup::kicad_signal(2), rules, outline)
    }

    #[test]
    fn detects_clearance_short_and_respects_same_net() {
        let mut b = board();
        let a = b.add_net("A", None).unwrap();
        let c = b.add_net("C", None).unwrap();
        let l = LayerId(0);
        b.add_track(a, l, Point::new(2 * MM, 5 * MM), Point::new(10 * MM, 5 * MM), 100 * UM, FixedState::Unfixed)
            .unwrap();
        // Same net, overlapping: fine.
        b.add_track(a, l, Point::new(10 * MM, 5 * MM), Point::new(10 * MM, 9 * MM), 100 * UM, FixedState::Unfixed)
            .unwrap();
        assert!(check(&b).is_clean());
        // Other net exactly at clearance (200 µm centerline spacing): fine.
        b.add_track(
            c,
            l,
            Point::new(2 * MM, 5 * MM + 200 * UM),
            Point::new(8 * MM, 5 * MM + 200 * UM),
            100 * UM,
            FixedState::Unfixed,
        )
        .unwrap();
        assert!(check(&b).is_clean());
        // One nanometer closer: violation.
        b.add_track(
            c,
            l,
            Point::new(2 * MM, 5 * MM - 200 * UM + 1),
            Point::new(8 * MM, 5 * MM - 200 * UM + 1),
            100 * UM,
            FixedState::Unfixed,
        )
        .unwrap();
        let r = check(&b);
        assert_eq!(r.count(ViolationKind::Clearance), 1, "{:#?}", r.violations);
        // Crossing track: short.
        b.add_track(
            c,
            l,
            Point::new(4 * MM, 3 * MM),
            Point::new(4 * MM, 4 * MM + 950 * UM),
            100 * UM,
            FixedState::Unfixed,
        )
        .unwrap();
        let r = check(&b);
        assert_eq!(r.count(ViolationKind::Short), 1, "{:#?}", r.violations);
        // Different layer: no interaction.
        b.add_track(
            c,
            LayerId(1),
            Point::new(2 * MM, 5 * MM),
            Point::new(10 * MM, 5 * MM),
            100 * UM,
            FixedState::Unfixed,
        )
        .unwrap();
        assert_eq!(check(&b).violations.len(), 2);
    }

    #[test]
    fn diff_pair_legs_only_need_the_pair_gap() {
        let mut b = board();
        let diff = b.rules.add_class(NetClass::new("DIFF", LayerRule::diff(100 * UM, 120 * UM, 200 * UM)));
        let (p, n, x) = (
            b.add_net("CLK_P", Some(diff)).unwrap(),
            b.add_net("CLK_N", Some(diff)).unwrap(),
            b.add_net("X", Some(diff)).unwrap(),
        );
        b.add_diff_pair("CLK", p, n, Some(diff)).unwrap();
        let l = LayerId(0);
        assert_eq!(b.required_clearance(l, Some(p), Some(n)), 120 * UM);
        assert_eq!(b.required_clearance(l, Some(p), Some(x)), 200 * UM);
        // Legs 220 µm apart centre to centre (100 µm wide): the gap is exactly 120 µm.
        let leg = |b: &mut Board, net, y: i64| {
            b.add_track(net, l, Point::new(2 * MM, y), Point::new(10 * MM, y), 100 * UM, FixedState::Unfixed).unwrap()
        };
        leg(&mut b, p, 5 * MM);
        leg(&mut b, n, 5 * MM + 220 * UM);
        assert!(check(&b).is_clean(), "{:#?}", check(&b).violations);
        // A third net at the same spacing violates the class clearance.
        leg(&mut b, x, 5 * MM + 440 * UM);
        let r = check(&b);
        assert_eq!(r.count(ViolationKind::Clearance), 1);
        assert_eq!(r.violations[0].required, 200 * UM);
    }

    #[test]
    fn microvia_limits_apply_to_single_dielectric_spans_only() {
        let rules = Rules::new(NetClass::new("DEFAULT", LayerRule::new(100 * UM, 100 * UM)));
        let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(20 * MM, 20 * MM)));
        let mut b = Board::new("micro", Stackup::kicad_signal(4), rules, outline);
        let a = b.add_net("A", None).unwrap();
        let ps = Padstack::through(
            "Via[0-3]_200:100_um",
            LayerSet::all(4),
            Shape::circle(Point::ORIGIN, 100 * UM),
            100 * UM,
        );
        let ps = b.add_padstack(ps);
        // L1→L2 laser microvia: within the 75 µm / 200 µm microvia limits.
        b.add_via(a, Point::new(5 * MM, 5 * MM), ps, Some((LayerId(0), LayerId(1))), FixedState::Unfixed).unwrap();
        assert!(check(&b).is_clean(), "{:#?}", check(&b).violations);
        // The same size as a through via breaks the mechanical 150 µm / 300 µm limits.
        b.add_via(a, Point::new(10 * MM, 5 * MM), ps, None, FixedState::Unfixed).unwrap();
        let r = check(&b);
        assert_eq!(r.count(ViolationKind::ViaSize), 1);
        assert!(r.violations[0].message.starts_with("via "), "{}", r.violations[0].message);
    }

    #[test]
    fn hole_to_hole_counts_own_net_vias_but_not_stacked_microvias() {
        let rules = Rules::new(NetClass::new("DEFAULT", LayerRule::new(100 * UM, 100 * UM)));
        let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(20 * MM, 20 * MM)));
        let mut b = Board::new("holes", Stackup::kicad_signal(4), rules, outline);
        b.rules.limits.min_hole_to_hole = 250 * UM;
        let gnd = b.add_net("GND", None).unwrap();
        let ps = b.add_padstack(Padstack::through(
            "Via[0-3]_600:300_um",
            LayerSet::all(4),
            Shape::circle(Point::ORIGIN, 300 * UM),
            300 * UM,
        ));
        let at = Point::new(5 * MM, 5 * MM);
        b.add_via(gnd, at, ps, None, FixedState::Unfixed).unwrap();
        assert!(check(&b).is_clean());
        // A second GND via on the same spot: same net, so no clearance issue, but a
        // co-located hole.
        b.add_via(gnd, at, ps, None, FixedState::Unfixed).unwrap();
        assert_eq!(check(&b).count(ViolationKind::HoleToHole), 1);
        // Walls 0.2 mm apart (< 0.25 mm), one more.
        b.add_via(gnd, Point::new(5 * MM + 500 * UM, 5 * MM), ps, None, FixedState::Unfixed).unwrap();
        assert_eq!(check(&b).count(ViolationKind::HoleToHole), 3, "{:#?}", check(&b).violations);
        assert!(!b.hole_conflicts(Point::new(5 * MM + 300 * UM, 5 * MM), 300 * UM, LayerSet::all(4), None).is_empty());
        // Stacked microvias L1-L2 over L2-L3 drill different dielectrics: fine.
        let micro = b.add_padstack(Padstack::through(
            "Via[0-1]_250:100_um",
            LayerSet::all(4),
            Shape::circle(Point::ORIGIN, 125 * UM),
            100 * UM,
        ));
        let m = Point::new(12 * MM, 12 * MM);
        b.add_via(gnd, m, micro, Some((LayerId(0), LayerId(1))), FixedState::Unfixed).unwrap();
        b.add_via(gnd, m, micro, Some((LayerId(1), LayerId(2))), FixedState::Unfixed).unwrap();
        assert_eq!(check(&b).count(ViolationKind::HoleToHole), 3);
    }

    #[test]
    fn edge_keepout_width_and_via_checks() {
        let mut b = board();
        let a = b.add_net("A", None).unwrap();
        let l = LayerId(0);
        // 100 µm from the left edge (needs 200 µm): edge violation.
        b.add_track(a, l, Point::new(150 * UM, 2 * MM), Point::new(150 * UM, 6 * MM), 100 * UM, FixedState::Unfixed)
            .unwrap();
        // Entirely outside.
        b.add_track(a, l, Point::new(-5 * MM, 2 * MM), Point::new(-3 * MM, 2 * MM), 100 * UM, FixedState::Unfixed)
            .unwrap();
        // Too narrow.
        b.add_track(a, l, Point::new(5 * MM, 15 * MM), Point::new(8 * MM, 15 * MM), 80 * UM, FixedState::Unfixed)
            .unwrap();
        b.add_keepout(Keepout {
            name: Some("MH1".into()),
            shape: Shape::circle(Point::new(15 * MM, 15 * MM), MM),
            layers: LayerSet::all(2),
            kind: crate::board::KeepoutKind::All,
            holes: Vec::new(),
            net: None,
        })
        .unwrap();
        b.add_track(
            a,
            LayerId(1),
            Point::new(12 * MM, 15 * MM),
            Point::new(18 * MM, 15 * MM),
            100 * UM,
            FixedState::Unfixed,
        )
        .unwrap();
        let tiny_via = b.add_padstack(Padstack::through(
            "tiny",
            LayerSet::all(2),
            Shape::circle(Point::ORIGIN, 100 * UM),
            100 * UM,
        ));
        b.add_via(a, Point::new(5 * MM, 10 * MM), tiny_via, None, FixedState::Unfixed).unwrap();
        let r = check(&b);
        assert_eq!(r.count(ViolationKind::EdgeClearance), 2, "{:#?}", r.violations);
        assert_eq!(r.count(ViolationKind::TrackWidth), 1);
        assert_eq!(r.count(ViolationKind::Keepout), 1);
        assert_eq!(r.count(ViolationKind::ViaSize), 1);
        assert!(r.violations.iter().any(|v| v.message.contains("outside the board")));
    }

    #[test]
    fn neckdown_relaxes_rules_inside_courtyard() {
        let mut b = board();
        b.rules.neckdown = Some(NeckDown { trace_width: 65 * UM, clearance: 65 * UM });
        b.rules.limits.min_trace_width = 60 * UM;
        b.rules.limits.min_clearance = 60 * UM;
        let ps = b.add_padstack(Padstack::smd("ball", LayerId(0), Shape::circle(Point::ORIGIN, 200 * UM)));
        let fp = b.add_footprint(Footprint {
            name: "BGA".into(),
            pins: vec![FootprintPin { name: "A1".into(), padstack: ps, offset: Point::ORIGIN, rotation_mdeg: 0 }],
            courtyard: Some(Polygon::from_rect(&Rect::from_center(Point::ORIGIN, 2 * MM, 2 * MM))),
        });
        let u1 = b.place_component("U1", fp, Placement::front(Point::new(10 * MM, 10 * MM), 0)).unwrap();
        let gnd = b.add_net("GND", None).unwrap();
        let sig = b.add_net("SIG", None).unwrap();
        b.connect_pad(b.pad_by_pin("U1", "A1").unwrap(), gnd).unwrap();
        // 70 µm wide track, 70 µm from the ball edge: violates DEFAULT, legal under neck-down.
        let y = 10 * MM + 200 * UM + 70 * UM + 35 * UM;
        b.add_track(sig, LayerId(0), Point::new(9 * MM, y), Point::new(11 * MM, y), 70 * UM, FixedState::Unfixed)
            .unwrap();
        let r = check(&b);
        assert_eq!(r.count(ViolationKind::Clearance), 1);
        assert_eq!(r.count(ViolationKind::TrackWidth), 1);
        b.set_component_neckdown(u1, true);
        let r = check(&b);
        assert!(r.is_clean(), "{:#?}", r.violations);
        // A neck-down wider than a class's own width asks nothing more of it.
        b.rules.neckdown = Some(NeckDown { trace_width: 200 * UM, clearance: 65 * UM });
        b.rules.class_width_is_minimum = false;
        let r = check(&b);
        assert_eq!(r.count(ViolationKind::TrackWidth), 0, "{:#?}", r.violations);
    }
}
