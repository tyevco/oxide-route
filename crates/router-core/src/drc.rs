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
    /// A via's hole overlaps another drilled hole or is closer to it than allowed.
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
            if applies && ko.blocks(&shape) {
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
            // (A Specctra export has to keep pin names unique and writes the repeats of
            // pin `1` as `1@1`, `1@2`.)
            let pin = |name: &'_ str| name.split_once('@').map_or(name, |(base, _)| base).to_owned();
            if pa.component == pb.component && pin(&pa.pin) == pin(&pb.pin) {
                continue;
            }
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
    for (id, t) in board.tracks() {
        let class = board.rules.class(board.net(t.net).class);
        let in_neck = board.in_neckdown_region(t.seg.a) && board.in_neckdown_region(t.seg.b);
        let class_min = match (in_neck, board.rules.neckdown) {
            (true, Some(nd)) => nd.trace_width,
            _ if !board.rules.class_width_is_minimum => 0,
            _ => class.rule(t.layer).trace_width,
        };
        let required = class_min.max(limits.min_trace_width);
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
    // Holes: a via against every other via and every drilled pad.
    for (id, v) in board.vias() {
        let Some(hole) = v.drill else { continue };
        for (other, at) in board.holes_near(v.position, hole, v.layers) {
            let theirs = match other {
                // Each pair of vias once.
                ItemRef::Via(o) if o <= id => continue,
                ItemRef::Via(o) => board.via(o).drill,
                ItemRef::Pad(o) => board.pad(o).drill,
                _ => None,
            };
            let actual = (at - v.position).length() - (hole + theirs.unwrap_or(0)) as f64 / 2.0;
            let required = limits.min_hole_to_hole;
            out.push(Violation {
                kind: ViolationKind::HoleToHole,
                layer: None,
                a: ItemRef::Via(id),
                b: Some(other),
                location: v.position,
                required,
                actual,
                message: format!(
                    "hole of {} is {:.4} mm from the hole of {} (min {:.4} mm) near ({:.3}, {:.3}) mm",
                    describe(board, ItemRef::Via(id)),
                    to_mm(actual.round() as Coord),
                    describe(board, other),
                    to_mm(required),
                    to_mm(v.position.x),
                    to_mm(v.position.y)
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

    /// Two holes must not overlap, whatever their nets, nor come closer than the limit.
    /// Vias in different dielectrics (stacked microvias) do not meet.
    #[test]
    fn holes_keep_their_distance() {
        let mut b = Board::new("holes", Stackup::kicad_signal(4), board().rules.clone(), board().outline().clone());
        let all = b.stackup().all();
        let through = b.add_padstack(Padstack::through("via", all, Shape::circle(Point::ORIGIN, 300 * UM), 300 * UM));
        let a = b.add_net("A", None).unwrap();
        let at = |x: i64| Point::new(10 * MM + x, 10 * MM);
        b.add_via(a, at(0), through, None, FixedState::Unfixed).unwrap();
        assert!(check(&b).is_clean());
        assert!(b.hole_conflict(Some(a), at(-250 * UM), 300 * UM, all));
        assert!(!b.hole_conflict(Some(a), at(0), 300 * UM, all), "the same hole of the same net");
        assert!(b.hole_conflict(None, at(0), 300 * UM, all));
        // Same net, 0.25 mm apart: 0.3 mm holes overlap.
        b.add_via(a, at(250 * UM), through, None, FixedState::Unfixed).unwrap();
        assert_eq!(check(&b).count(ViolationKind::HoleToHole), 1);
        // 0.4 mm apart the walls are 0.1 mm apart: fine without a limit, not with 0.25 mm.
        let mut c = Board::new("holes", Stackup::kicad_signal(4), board().rules.clone(), board().outline().clone());
        let through = c.add_padstack(Padstack::through("via", all, Shape::circle(Point::ORIGIN, 300 * UM), 300 * UM));
        let a = c.add_net("A", None).unwrap();
        c.add_via(a, at(0), through, None, FixedState::Unfixed).unwrap();
        c.add_via(a, at(400 * UM), through, None, FixedState::Unfixed).unwrap();
        assert!(check(&c).is_clean());
        c.rules.limits.min_hole_to_hole = 250 * UM;
        assert_eq!(check(&c).count(ViolationKind::HoleToHole), 1);
        // Stacked: L1-L2 over L2-L3 at one point share a pad on L2 and no dielectric.
        c.rules.limits.min_hole_to_hole = 0;
        let (l1, l2, l3) = (LayerId(0), LayerId(1), LayerId(2));
        c.add_via(a, at(5 * MM), through, Some((l1, l2)), FixedState::Unfixed).unwrap();
        c.add_via(a, at(5 * MM), through, Some((l2, l3)), FixedState::Unfixed).unwrap();
        assert!(check(&c).is_clean(), "{:#?}", check(&c).violations);
        c.add_via(a, at(5 * MM), through, Some((l1, l3)), FixedState::Unfixed).unwrap();
        assert_eq!(check(&c).count(ViolationKind::HoleToHole), 2, "a longer via through both");
    }

    /// A mounting hole drawn as a big pad with a ring of small ones under one number is
    /// one pin: its pads overlap by design, net or no net. Two different pins that overlap
    /// are still a short.
    #[test]
    fn pads_of_one_pin_may_overlap() {
        let hole = |names: [&str; 2]| {
            let mut b = board();
            let big = b.add_padstack(Padstack::smd("big", LayerId(0), Shape::circle(Point::ORIGIN, 2 * MM)));
            let small = b.add_padstack(Padstack::smd("small", LayerId(0), Shape::circle(Point::ORIGIN, 300 * UM)));
            let pin = |name: &str, padstack, x| FootprintPin {
                name: name.into(),
                padstack,
                offset: Point::new(x, 0),
                rotation_mdeg: 0,
            };
            let pins = vec![pin(names[0], big, 0), pin(names[1], small, 1800 * UM)];
            let fp = b.add_footprint(Footprint { name: "hole".into(), pins, courtyard: None });
            b.place_component("H1", fp, Placement::front(Point::new(10 * MM, 10 * MM), 0)).unwrap();
            check(&b)
        };
        assert!(hole(["1", "1"]).is_clean());
        assert!(hole(["1", "1@1"]).is_clean(), "a Specctra export's name for the second pad of pin 1");
        assert_eq!(hole(["1", "2"]).count(ViolationKind::Short), 1);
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
    }
}
