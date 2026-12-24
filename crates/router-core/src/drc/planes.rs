//! Return paths and power delivery: via fences, mixed-signal partitions, split crossings, stitching and decoupling.

use super::*;

/// Widest band along the edge in which a via counts as part of the perimeter fence.
pub(super) const FENCE_BAND: Coord = 5_000_000;

/// The highest frequency of concern (GHz): `Rules::emc_frequency_ghz`, else the knee of the
/// fastest class rise time; `None` where neither is given.
fn concern_ghz(board: &Board) -> Option<f64> {
    let rules = &board.rules;
    let f = rules
        .emc_frequency_ghz
        .or_else(|| rules.classes().filter_map(|(_, c)| c.rise_time_ps).map(crate::loss::knee_ghz).reduce(f64::max));
    f.filter(|&f| f > 0.0)
}

/// λ/20 (nm) in the board's dielectric at `f` GHz.
fn stitch_spacing(board: &Board, f: f64) -> f64 {
    crate::layer::C_MM_PER_PS * 1e6 * (1000.0 / f) / board.stackup().via_dk().sqrt() / 20.0
}

/// The widest spacing (nm) of ground stitching vias: λ/20 at the highest frequency of concern,
/// as [`via_fence`] asks of the board's edge, and never wider than at 1 GHz.
pub fn widest_stitching(board: &Board) -> Coord {
    stitch_spacing(board, concern_ghz(board).unwrap_or(1.0).max(1.0)).round() as Coord
}

/// Perimeter stitching. The net poured on the most layers (at least two: the ground) must
/// be tied together along the board edge by vias at most λ/20 apart at the highest
/// frequency of concern (`Rules::emc_frequency_ghz`, else the knee of the fastest class
/// rise time), so the planes' edges form a cage (Sierra Circuits, *EMI and EMC Design
/// Guidelines* pp 52–53 and *RF & Microwave Design Guide*: under 9 mm at 1 GHz in FR4).
/// λ is taken in the board's dielectric (`Stackup::via_dk`). Fence vias are the net's vias
/// and drilled pads within λ/20 (at most 5 mm) of the outline, placed along it; each run
/// of the perimeter longer than λ/20 between them is reported. Without a frequency there
/// is nothing to space for.
pub fn via_fence(board: &Board) -> Vec<Violation> {
    use std::collections::BTreeMap;
    let Some(f) = concern_ghz(board) else { return Vec::new() };
    let mut layers: BTreeMap<crate::ids::NetId, crate::layer::LayerSet> = BTreeMap::new();
    for a in board.copper_areas() {
        let e = layers.entry(a.net).or_default();
        *e = e.union(crate::layer::LayerSet::single(a.layer));
    }
    let Some((&net, _)) =
        layers.iter().filter(|(_, l)| l.count() >= 2).max_by_key(|(n, l)| (l.count(), std::cmp::Reverse(**n)))
    else {
        return Vec::new();
    };
    let spacing = stitch_spacing(board, f);
    let band = (spacing as Coord).min(FENCE_BAND);
    let outline = board.outline();
    let edges: Vec<crate::geom::Segment> = outline.edges().collect();
    let mut start = Vec::with_capacity(edges.len());
    let mut perimeter = 0.0;
    for e in &edges {
        start.push(perimeter);
        perimeter += e.a.dist(e.b);
    }
    // Arc length along the outline of each fence via.
    let holes = board
        .vias()
        .filter(|(_, v)| v.net == net && v.drill.is_some())
        .map(|(_, v)| v.position)
        .chain(board.pads().filter(|(_, p)| p.net == Some(net) && p.drill.is_some()).map(|(_, p)| p.position));
    let mut at: Vec<f64> = Vec::new();
    for p in holes {
        let Some((i, d)) =
            edges.iter().enumerate().map(|(i, e)| (i, e.dist_to_point(p))).min_by(|a, b| a.1.total_cmp(&b.1))
        else {
            continue;
        };
        if d > band as f64 || !outline.contains(p) {
            continue;
        }
        let (cx, cy) = edges[i].closest_point_f64(p);
        at.push(start[i] + (cx - edges[i].a.x as f64).hypot(cy - edges[i].a.y as f64));
    }
    at.sort_by(f64::total_cmp);
    let point_at = |s: f64| -> Point {
        let s = s.rem_euclid(perimeter);
        let i = start.partition_point(|&x| x <= s).saturating_sub(1);
        let e = &edges[i];
        let len = e.a.dist(e.b).max(1.0);
        let t = (s - start[i]) / len;
        Point::new(
            e.a.x + ((e.b.x - e.a.x) as f64 * t).round() as Coord,
            e.a.y + ((e.b.y - e.a.y) as f64 * t).round() as Coord,
        )
    };
    let name = &board.net(net).name;
    // Warnings hang on an item of the fence net (a net with no copper item has no fence).
    let Some(anchor) = board
        .vias()
        .find(|(_, v)| v.net == net)
        .map(|(id, _)| ItemRef::Via(id))
        .or_else(|| board.pads().find(|(_, p)| p.net == Some(net)).map(|(id, _)| ItemRef::Pad(id)))
    else {
        return Vec::new();
    };
    let mut out = Vec::new();
    let mut report = |from: f64, len: f64| {
        let mid = point_at(from + len / 2.0);
        out.push(Violation {
            kind: ViolationKind::ViaFence,
            layer: None,
            a: anchor,
            b: None,
            location: mid,
            required: spacing.round() as Coord,
            actual: len,
            message: format!(
                "via fence: {name} is not stitched along {:.1} mm of the board edge around ({:.3}, {:.3}) mm; \
                 at {f:.2} GHz its fence vias should be at most {:.1} mm (λ/20) apart",
                len / 1e6,
                to_mm(mid.x),
                board.report_y(mid.y),
                spacing / 1e6
            ),
        });
    };
    if at.is_empty() {
        report(0.0, perimeter);
        return out;
    }
    for k in 0..at.len() {
        let (a, b) = (at[k], if k + 1 < at.len() { at[k + 1] } else { at[0] + perimeter });
        if b - a > spacing {
            report(a, b - a);
        }
    }
    out
}

/// Mixed-signal sections (`Board::partitions`): with one ground plane, the board is
/// divided into analog and digital sections and each class's signals are routed only in
/// its own section, on every layer, so return currents stay under their traces and out of
/// the other section's ground (Ott, *EMC Engineering* pp 684–686; Montrose, *PCB Design
/// Techniques for EMC* pp 166–171). A net of a partition's class with track length outside
/// it, or a net of no partition's class with track length inside one, is reported once
/// with that length. Power and ground nets, and nets with copper areas, are not judged.
pub fn partitions(board: &Board) -> Vec<Violation> {
    let mut out = Vec::new();
    if board.partitions.is_empty() {
        return out;
    }
    let with_area: std::collections::HashSet<_> = board.copper_areas().iter().map(|a| a.net).collect();
    let mut stray: std::collections::BTreeMap<crate::ids::NetId, (f64, crate::ids::TrackId, Point, String)> =
        Default::default();
    for (id, t) in board.tracks() {
        let net = board.net(t.net);
        if net.kind != crate::board::NetKind::Signal || with_area.contains(&t.net) {
            continue;
        }
        let home: Vec<_> = board.partitions.iter().filter(|p| p.classes.contains(&net.class)).collect();
        let mid = t.seg.a.midpoint(t.seg.b);
        let why = if home.is_empty() {
            board.partitions.iter().find(|p| p.outline.contains(mid)).map(|p| format!("inside {}", p.name))
        } else if home.iter().any(|p| p.outline.contains(mid)) {
            None
        } else {
            Some(format!("outside {}", home.iter().map(|p| p.name.as_str()).collect::<Vec<_>>().join(" / ")))
        };
        let Some(why) = why else { continue };
        let e = stray.entry(t.net).or_insert((0.0, id, mid, why));
        e.0 += (t.seg.b - t.seg.a).length();
    }
    for (net, (len, track, at, why)) in stray {
        out.push(Violation {
            kind: ViolationKind::Partition,
            layer: Some(board.track(track).layer),
            a: ItemRef::Track(track),
            b: None,
            location: at,
            required: 0,
            actual: len,
            message: format!(
                "partition: {} ({}) runs {:.1} mm {why}, from ({:.3}, {:.3}) mm",
                board.net(net).name,
                board.rules.class(board.net(net).class).name,
                len / 1e6,
                to_mm(at.x),
                board.report_y(at.y)
            ),
        });
    }
    out
}

/// Split grounds: a mixed-signal board does better with one ground and sections than with
/// analog and digital grounds as separate nets, whose returns are forced through the one
/// point that joins them (Ott, *EMC Engineering* pp 684–688). Judged where the design is
/// mixed-signal: sections declared (`Board::partitions`), or a ground net named for one
/// side (`AGND`, `DGND`, `GNDA`, `GNDD`). One warning naming the ground nets with pads.
pub fn split_grounds(board: &Board) -> Vec<Violation> {
    let mut grounds: Vec<(crate::ids::NetId, crate::ids::PadId)> = Vec::new();
    for (id, pad) in board.pads() {
        let Some(n) = pad.net else { continue };
        if board.net(n).kind == crate::board::NetKind::Ground && !grounds.iter().any(|g| g.0 == n) {
            grounds.push((n, id));
        }
    }
    let sided = |name: &str| {
        let base = name.rsplit('/').next().unwrap_or(name).to_ascii_uppercase();
        ["AGND", "DGND", "GNDA", "GNDD"].iter().any(|k| base.starts_with(k))
    };
    if grounds.len() < 2 || (board.partitions.is_empty() && !grounds.iter().any(|g| sided(&board.net(g.0).name))) {
        return Vec::new();
    }
    grounds.sort_by(|a, b| board.net(a.0).name.cmp(&board.net(b.0).name));
    let names: Vec<&str> = grounds.iter().map(|g| board.net(g.0).name.as_str()).collect();
    let at = board.pad(grounds[1].1).position;
    vec![Violation {
        kind: ViolationKind::SplitGround,
        layer: None,
        a: ItemRef::Pad(grounds[1].1),
        b: None,
        location: at,
        required: 0,
        actual: grounds.len() as f64,
        message: format!(
            "split ground: {} ground nets ({}); one ground with sections keeps returns local",
            names.len(),
            names.join(", ")
        ),
    }]
}

/// Parts in mixed-signal sections (`Board::partitions`): a part's signal pins sit where
/// their nets belong, so a converter joining an analog and a digital class straddles the
/// boundary, its analog pins in the analog section and its digital pins outside (Ott,
/// *EMC Engineering* pp 686–688). One warning per part, counting the pins on the wrong
/// side, at the first. Power, ground and area nets are not judged.
pub fn partition_placements(board: &Board) -> Vec<Violation> {
    let mut out = Vec::new();
    if board.partitions.is_empty() {
        return out;
    }
    let with_area: std::collections::HashSet<_> = board.copper_areas().iter().map(|a| a.net).collect();
    let mut wrong: std::collections::BTreeMap<crate::ids::ComponentId, (usize, crate::ids::PadId, Vec<String>)> =
        Default::default();
    for (id, pad) in board.pads() {
        let Some(n) = pad.net.filter(|n| !with_area.contains(n)) else { continue };
        let net = board.net(n);
        if net.kind != crate::board::NetKind::Signal {
            continue;
        }
        let home: Vec<_> = board.partitions.iter().filter(|p| p.classes.contains(&net.class)).collect();
        let ok = if home.is_empty() {
            !board.partitions.iter().any(|p| p.outline.contains(pad.position))
        } else {
            home.iter().any(|p| p.outline.contains(pad.position))
        };
        if !ok {
            let e = wrong.entry(pad.component).or_insert((0, id, Vec::new()));
            e.0 += 1;
            let class = board.rules.class(net.class).name.clone();
            if !e.2.contains(&class) {
                e.2.push(class);
            }
        }
    }
    for (c, (count, pad, classes)) in wrong {
        let at = board.pad(pad).position;
        out.push(Violation {
            kind: ViolationKind::PartitionPlacement,
            layer: None,
            a: ItemRef::Pad(pad),
            b: None,
            location: at,
            required: 0,
            actual: count as f64,
            message: format!(
                "partition placement: {} has {count} signal pin(s) ({}) in the wrong section, first at ({:.3}, {:.3}) mm",
                board.component(c).refdes,
                classes.join(", "),
                to_mm(at.x),
                board.report_y(at.y)
            ),
        });
    }
    out
}

/// How far along its tracks a capacitor pad's via may be and still count as its drop.
pub const DECAP_REACH: Coord = 3_000_000;

/// `true` for a two-terminal capacitor (`C…` reference designator, two pads).
pub fn is_capacitor(board: &Board, c: crate::ids::ComponentId) -> bool {
    let comp = board.component(c);
    let mut chars = comp.refdes.chars();
    comp.pads.len() == 2 && chars.next() == Some('C') && chars.next().is_some_and(|ch| ch.is_ascii_digit())
}

/// The vias of a pad's net reached from the pad over its own tracks within
/// [`DECAP_REACH`] of track length (a via touching the pad at 0), with that length.
pub fn pad_drop_vias(board: &Board, pad: crate::ids::PadId) -> Vec<(crate::ids::ViaId, f64)> {
    let p = board.pad(pad);
    let Some(net) = p.net else { return Vec::new() };
    let mut out: Vec<(crate::ids::ViaId, f64)> = Vec::new();
    let mut seen = std::collections::HashSet::new();
    let mut stack: Vec<(LayerId, Shape, f64)> = p.shapes.iter().map(|(l, s)| (*l, s.clone(), 0.0)).collect();
    while let Some((layer, shape, at)) = stack.pop() {
        for it in board.query_rect(layer, shape.bbox()) {
            match it {
                ItemRef::Track(t) if !seen.contains(&it) => {
                    let tr = board.track(t);
                    let len = at + (tr.seg.b - tr.seg.a).length();
                    if tr.net == net && len <= DECAP_REACH as f64 && tr.shape().dist_cmp(&shape, 0) != Ordering::Greater
                    {
                        seen.insert(it);
                        stack.push((layer, tr.shape(), len));
                    }
                }
                ItemRef::Via(v) => {
                    let via = board.via(v);
                    let touches = via.shape_on(layer).is_some_and(|s| s.dist_cmp(&shape, 0) != Ordering::Greater);
                    if via.net == net && touches {
                        match out.iter_mut().find(|(id, _)| *id == v) {
                            Some(e) => e.1 = e.1.min(at),
                            None => out.push((v, at)),
                        }
                    }
                }
                _ => {}
            }
        }
    }
    out
}

/// Decoupling capacitors whose plane drop sits off the end of a pad: vias beside the pads
/// (on the long sides of the part) enclose a smaller current loop than vias beyond its
/// ends (Ott, *EMC Engineering* pp 480–481). A pad's drop is its nearest via
/// ([`pad_drop_vias`]); it is off the end when it lies within 45° of the capacitor's axis,
/// outward from the pad. One warning per capacitor.
pub fn decoupling_via_ends(board: &Board) -> Vec<Violation> {
    let with_area: std::collections::HashSet<_> = board.copper_areas().iter().map(|a| a.net).collect();
    let mut out = Vec::new();
    for (c, comp) in board.components() {
        if !is_capacitor(board, c) {
            continue;
        }
        let (pa, pb) = (board.pad(comp.pads[0]).position, board.pad(comp.pads[1]).position);
        let mut ends = Vec::new();
        for (&pad, other) in comp.pads.iter().zip([pb, pa]) {
            if !board.pad(pad).net.is_some_and(|n| with_area.contains(&n)) {
                continue;
            }
            let at = board.pad(pad).position;
            let out_dir = at - other;
            let vias = pad_drop_vias(board, pad);
            // The pad's drop: its nearest via. Off the end when it lies within 45° of the
            // capacitor's axis, outward from the pad.
            let Some(&(v, _)) = vias.iter().min_by(|a, b| a.1.total_cmp(&b.1)) else { continue };
            let d = board.via(v).position - at;
            let (dot, cross) = (out_dir.dot(d) as f64, out_dir.cross(d) as f64);
            if dot > 0.0 && cross.abs() < dot {
                ends.push((pad, v));
            }
        }
        if let Some(&(pad, v)) = ends.first() {
            let at = board.via(v).position;
            out.push(Violation {
                kind: ViolationKind::DecouplingViaAtEnd,
                layer: None,
                a: ItemRef::Pad(pad),
                b: Some(ItemRef::Via(v)),
                location: at,
                required: 0,
                actual: ends.len() as f64,
                message: format!(
                    "decoupling via: {} drops {} pad(s) off the end; vias beside the pads make a smaller loop, at ({:.3}, {:.3}) mm",
                    comp.refdes,
                    ends.len(),
                    to_mm(at.x),
                    board.report_y(at.y)
                ),
            });
        }
    }
    out
}

/// Vias shared between decoupling capacitors: each capacitor pad on a net with a copper
/// area (plane or pour) should drop to it by its own via, since a shared via carries both
/// capacitors' current through one inductance (Ott, *EMC Engineering* pp 457–458; Bogatin,
/// *SI/PI Simplified* pp 766–768). A pad's drops are the vias of its net its tracks reach
/// within [`DECAP_REACH`]; one warning per via serving pads of two or more capacitors.
pub fn shared_decoupling_vias(board: &Board) -> Vec<Violation> {
    let with_area: std::collections::HashSet<_> = board.copper_areas().iter().map(|a| a.net).collect();
    let mut served: std::collections::BTreeMap<crate::ids::ViaId, Vec<crate::ids::PadId>> = Default::default();
    for (c, comp) in board.components() {
        if !is_capacitor(board, c) {
            continue;
        }
        for &pad in &comp.pads {
            if !board.pad(pad).net.is_some_and(|n| with_area.contains(&n)) {
                continue;
            }
            for (v, _) in pad_drop_vias(board, pad) {
                served.entry(v).or_default().push(pad);
            }
        }
    }
    let mut out = Vec::new();
    for (v, pads) in served {
        let mut comps: Vec<_> = pads.iter().map(|&p| board.pad(p).component).collect();
        comps.sort();
        comps.dedup();
        if comps.len() < 2 {
            continue;
        }
        let via = board.via(v);
        let names: Vec<String> = pads
            .iter()
            .map(|&p| format!("{}-{}", board.component(board.pad(p).component).refdes, board.pad(p).pin))
            .collect();
        out.push(Violation {
            kind: ViolationKind::SharedDecouplingVia,
            layer: None,
            a: ItemRef::Via(v),
            b: Some(ItemRef::Pad(pads[1])),
            location: via.position,
            required: 0,
            actual: comps.len() as f64,
            message: format!(
                "shared decoupling via: the {} via at ({:.3}, {:.3}) mm serves {}; give each capacitor its own",
                board.net(via.net).name,
                to_mm(via.position.x),
                board.report_y(via.position.y),
                names.join(", ")
            ),
        });
    }
    out
}

/// How near a reference change a capacitor between the two plane nets must sit to carry
/// the return: half an inch. Return currents of vias within about 0.6 inch of each other
/// share one return impedance between the planes (Bogatin, *SI/PI Simplified* p 287);
/// Ott asks for the capacitor adjacent to the via (*EMC Engineering* pp 654–655).
pub const STITCH_CAP_REACH: Coord = 12_700_000;

/// Two-terminal parts across two different nets (capacitors, in practice): their centre
/// and nets.
pub(super) fn bridging_parts(board: &Board) -> Vec<(Point, crate::ids::NetId, crate::ids::NetId)> {
    let mut parts: std::collections::BTreeMap<crate::ids::ComponentId, Vec<(Point, Option<crate::ids::NetId>)>> =
        Default::default();
    for (_, p) in board.pads() {
        parts.entry(p.component).or_default().push((p.position, p.net));
    }
    parts
        .values()
        .filter_map(|pads| match pads.as_slice() {
            [(pa, Some(a)), (pb, Some(b))] if a != b => {
                Some((Point::new((pa.x + pb.x) / 2, (pa.y + pb.y) / 2), *a, *b))
            }
            _ => None,
        })
        .collect()
}

/// Step along a track when looking for the plane nets under it.
pub(super) const SPLIT_STEP: Coord = 100_000;

/// Signal tracks crossing between partitions (sidecar `[[partitions]]`) off every declared
/// bridge (`[[bridges]]`): the return current of such a crossing has no way over the split
/// (Ott, *EMC Engineering* pp 684–688). Only when bridges are declared; one warning per
/// track.
pub fn bridge_crossings(board: &Board) -> Vec<Violation> {
    let mut out = Vec::new();
    if board.bridges.is_empty() || board.partitions.is_empty() {
        return out;
    }
    for (id, t) in board.tracks() {
        if board.net(t.net).kind != crate::board::NetKind::Signal {
            continue;
        }
        let len = (t.seg.b - t.seg.a).length();
        let n = ((len / SPLIT_STEP as f64).ceil() as i64).max(1);
        let d = t.seg.b - t.seg.a;
        let at = |k: i64| t.seg.a + Point::new(d.x * k / n, d.y * k / n);
        let hit = (1..=n).map(|k| (at(k - 1), at(k))).find(|&(p, q)| {
            board.partition_set(p) != board.partition_set(q) && !board.on_bridge(p) && !board.on_bridge(q)
        });
        let Some((p, q)) = hit else { continue };
        let mid = Point::new((p.x + q.x) / 2, (p.y + q.y) / 2);
        out.push(Violation {
            kind: ViolationKind::BridgeCrossing,
            layer: Some(t.layer),
            a: ItemRef::Track(id),
            b: None,
            location: mid,
            required: 0,
            actual: 0.0,
            message: format!(
                "bridge crossing: {} crosses between partitions off every bridge at ({:.3}, {:.3}) mm",
                board.net(t.net).name,
                to_mm(mid.x),
                board.report_y(mid.y)
            ),
        });
    }
    out
}

/// Tracks of return-sensitive nets that cross a split in their reference plane: along the
/// track, the copper of the nearest return plane changes from one net to another (a split
/// power plane, with or without a gap between the pieces). Such a crossing needs small
/// stitching capacitors across the split close to it, so the return current has a way
/// over (Ott, *EMC Engineering* pp 652, 663). Quiet when a two-terminal part joins the two
/// nets within [`STITCH_CAP_REACH`] of the crossing. One warning per crossing.
pub fn split_crossings(board: &Board) -> Vec<Violation> {
    let st = board.stackup();
    let areas = board.copper_areas();
    let caps = bridging_parts(board);
    let nets_at = |layer: LayerId, p: Point| -> Vec<crate::ids::NetId> {
        let mut v: Vec<_> = areas.iter().filter(|a| a.layer == layer && a.contains(p)).map(|a| a.net).collect();
        v.sort();
        v.dedup();
        v
    };
    let mut out = Vec::new();
    for (id, t) in board.tracks() {
        if !board.return_sensitive(t.net) {
            continue;
        }
        let z = st.layer_z(t.layer);
        let planes = st.return_planes(t.layer);
        let Some(h) = planes.iter().map(|&r| (st.layer_z(r) - z).abs()).min() else { continue };
        let near: Vec<LayerId> = planes.into_iter().filter(|&r| (st.layer_z(r) - z).abs() == h).collect();
        let len = (t.seg.b - t.seg.a).length();
        let n = ((len / SPLIT_STEP as f64).ceil() as i64).max(1);
        // The last plane nets seen under the track, and where.
        let mut last: Option<(Vec<crate::ids::NetId>, Point)> = None;
        for k in 0..=n {
            let d = t.seg.b - t.seg.a;
            let p = t.seg.a + Point::new(d.x * k / n, d.y * k / n);
            let here: Vec<_> = near.iter().flat_map(|&r| nets_at(r, p)).collect();
            if here.is_empty() {
                continue; // in the gap of the split, or off the plane
            }
            if let Some((was, at)) = &last {
                if !here.iter().any(|x| was.contains(x)) {
                    let mid = Point::new((at.x + p.x) / 2, (at.y + p.y) / 2);
                    let reach = STITCH_CAP_REACH as i128;
                    let bridged = caps.iter().any(|&(c, a, b)| {
                        (c - mid).norm2() <= reach * reach
                            && (was.contains(&a) && here.contains(&b) || was.contains(&b) && here.contains(&a))
                    });
                    if !bridged {
                        let names = |ns: &[crate::ids::NetId]| {
                            ns.iter().map(|&x| board.net(x).name.as_str()).collect::<Vec<_>>().join("/")
                        };
                        out.push(Violation {
                            kind: ViolationKind::SplitCrossing,
                            layer: Some(t.layer),
                            a: ItemRef::Track(id),
                            b: None,
                            location: mid,
                            required: 0,
                            actual: 0.0,
                            message: format!(
                                "split crossing: {} crosses from {} to {} in its reference plane at ({:.3}, {:.3}) mm \
                                 with no capacitor between them within {:.1} mm",
                                board.net(t.net).name,
                                names(was),
                                names(&here),
                                to_mm(mid.x),
                                board.report_y(mid.y),
                                to_mm(STITCH_CAP_REACH)
                            ),
                        });
                    }
                }
            }
            last = Some((here, p));
        }
    }
    out
}

/// Vias of return-sensitive nets (`Board::return_sensitive`) whose layers' nearest return
/// planes carry no common net at the via: the return current has to cross from one plane
/// net to another, which only a capacitor between them can carry at speed (Ott, *EMC
/// Engineering* pp 654–655; Bogatin, *SI/PI Simplified* p 321). Plane nets are read where
/// the via is: a plane layer's net, or the nets of the copper areas covering the point. A
/// two-terminal part across two of those nets within [`STITCH_CAP_REACH`] is that
/// capacitor, and the via is fine.
pub fn stitching_capacitors(board: &Board) -> Vec<Violation> {
    let st = board.stackup();
    let areas = board.copper_areas();
    let caps = bridging_parts(board);
    let nets_at = |layer: LayerId, p: Point| -> Vec<crate::ids::NetId> {
        let mut v: Vec<_> = areas.iter().filter(|a| a.layer == layer && a.contains(p)).map(|a| a.net).collect();
        v.sort();
        v.dedup();
        v
    };
    let mut out = Vec::new();
    for (id, v) in board.vias() {
        if !board.return_sensitive(v.net) {
            continue;
        }
        let used = board.via_layers_used(v);
        if used.count() < 2 {
            continue;
        }
        // Per used layer, the nets of its nearest return planes at the via.
        let mut refs: Vec<(LayerId, Vec<crate::ids::NetId>)> = Vec::new();
        for l in used.iter() {
            let z = st.layer_z(l);
            let planes = st.return_planes(l);
            let Some(h) = planes.iter().map(|&r| (st.layer_z(r) - z).abs()).min() else { continue };
            let nets: Vec<_> = planes
                .iter()
                .filter(|&&r| (st.layer_z(r) - z).abs() == h)
                .flat_map(|&r| nets_at(r, v.position))
                .collect();
            if !nets.is_empty() {
                refs.push((l, nets));
            }
        }
        if refs.len() < 2 {
            continue;
        }
        let common = refs[0].1.iter().any(|n| refs[1..].iter().all(|(_, ns)| ns.contains(n)));
        if common {
            continue;
        }
        // A capacitor across two of the reference nets, close enough to share the via's
        // return impedance, carries the return.
        let reach = STITCH_CAP_REACH as i128;
        let bridged = caps.iter().any(|&(c, a, b)| {
            (c - v.position).norm2() <= reach * reach
                && refs.iter().any(|(_, x)| x.contains(&a))
                && refs.iter().any(|(_, y)| y.contains(&b))
                && !refs.iter().any(|(_, ns)| ns.contains(&a) && ns.contains(&b))
        });
        if bridged {
            continue;
        }
        let mut names: Vec<&str> =
            refs.iter().flat_map(|(_, ns)| ns.iter().map(|&n| board.net(n).name.as_str())).collect();
        names.sort();
        names.dedup();
        out.push(Violation {
            kind: ViolationKind::StitchingCapacitor,
            layer: None,
            a: ItemRef::Via(id),
            b: None,
            location: v.position,
            required: 0,
            actual: 0.0,
            message: format!(
                "stitching capacitor: {} changes reference at ({:.3}, {:.3}) mm between {} with no capacitor \
                 between them within {:.1} mm",
                board.net(v.net).name,
                to_mm(v.position.x),
                board.report_y(v.position.y),
                names.join(" and "),
                to_mm(STITCH_CAP_REACH)
            ),
        });
    }
    out
}
