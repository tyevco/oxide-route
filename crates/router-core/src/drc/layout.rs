//! Layout-quality review rules: copper a reviewer sends back even when it is DRC-clean.
//!
//! Each rule is its own warning kind, located in the source tool's coordinates
//! (`Board::at_mm`) with net and layer, so a position can be pasted into the EDA tool:
//!
//! - `AngleGrid`: a track not at 0 / 45 / 90 / 135° (within 0.5°); `AngleDrift` when it is
//!   within 10° of one of those (a run left slightly tilted instead of snapped). Chords
//!   of a curved source track (`Board::arc_tracks`) are not judged.
//! - `SelfCrossing`: two tracks of one net cross on a layer without sharing an end.
//! - `Hairpin`: a chain (tracks between pads, vias and branch points) turns by 150° or more
//!   within 4 mm of its length, on any net; only turns at the meanders the tuner and phase
//!   matching laid (`Board::meander_tracks`) are exempt.
//! - `ExtraBends`: a chain of a net without delay or impedance to keep has more than one
//!   bend beyond the geometric minimum (0 when its ends line up at 0/45/90°, else 1), or is
//!   over 3 % longer than the octilinear distance between its ends.
//! - `Jogs`: a net (tuned nets excepted: pairs, match groups, length windows) with more than [`MAX_JOGS`] jogs: a chain
//!   segment shorter than [`JOG_SHORT`] between two turns of at least [`JOG_MIN_TURN_DEG`]
//!   that undo each other (opposite signs: an offset or zig-zag) or reverse (summing past
//!   100°: a hairpin). Collinear pieces and a source arc's chords count as one segment; a
//!   45° + 45° chamfered corner is not a jog ([`jogs_of`], the board checker's
//!   `TRACK_JOGS` measure).
//! - `Corner90`: two tracks meet at a right angle away from pads and vias.
//! - `MidTrackTee`: a track ends on the inside of another track of its net.
//! - `BranchOffPad`: a signal net branches at a free point or at a via.
//! - `PowerBranch`: a supply net branches at a free point, or two of its tracks leave a pad
//!   or via less than 45° apart.
//! - `DuplicateSegment`: a zero-length track, or two collinear tracks of a net that overlap.
//! - `SelfOverlap`: a net's tracks on a layer overlap other than at a join: drawn twice,
//!   a zero-length piece, a fold-back under 30° at a shared end, or copper touching where
//!   the on-layer route between the two tracks is over max(4 × touch, 0.6 mm) or missing
//!   (a second copy alongside, a branch lying on another); touches inside the net's pads
//!   and vias do not count. Its own check (`self_overlaps`, the board checker's
//!   `TRACK_SELF_OVERLAP`), outside [`layout_rules`].
//! - `ViaBudget`: a signal net without delay, impedance or pair to keep has more vias than
//!   two plus one per pad past the second ([`via_budget`], the board checker's
//!   `SIGNAL_VIA_BUDGET`).
//! - `Dangling`: a track end or via that connects to nothing more.
//! - `PourEdgeWrap`: a supply zone's outline (or a cut-out) passes within a via's radius plus 0.45 mm
//!   of another net's via (the outline wraps around it).
//! - `PourEdgeAngle`: an edge of a zone's outline or cut-out is off 0 / 45 / 90 / 135° by
//!   more than 0.5°; runs of short chords that flatten an arc are not judged. Its own
//!   check (`pour_edge_angles`), outside [`layout_rules`].
//! - `PourSliver`: a zone's pour has a piece narrower than 0.4 mm, a neck under 0.4 mm, or
//!   an island touching nothing of its net.
//!
//! - `StrictTee`: the board checker's strict `TRACK_T_JUNCTION` rule, on every net (high
//!   speed and supply nets included): a tee (three or more track ends at a point off the
//!   net's pads and vias on that layer, an end on another track's inside counting as
//!   three), an anchor branch (a signal net with three or more track ends on one pad, the
//!   net's vias in the pad counted, or on one via over all its layers) and an acute split
//!   (three or more tracks at a point, two leaving under 45° apart, pads and vias
//!   included). Its own check (`strict_tees`), outside [`layout_rules`]; one warning per
//!   spot, its message naming the sub-rule (`tee`, `anchor`, `acute split`).
//!
//! Acute corners are `AcuteAngle` (`drc::acute_angles`).

use std::collections::{BTreeMap, HashMap, HashSet};

use super::{Violation, ViolationKind};
use crate::board::{Board, NetKind};
use crate::geom::{Point, Rect, Shape};
use crate::ids::{ItemRef, NetId, PadId, TrackId};
use crate::layer::LayerId;
use crate::units::Coord;

/// Window of chain length a hairpin's turns are summed over.
pub const HAIRPIN_WINDOW: Coord = 4_000_000;
/// Total turn within the window that makes a hairpin (degrees).
pub const HAIRPIN_TURN_DEG: f64 = 150.0;
/// Length over the octilinear distance a chain may take (fraction).
pub const EXTRA_LENGTH: f64 = 0.03;
/// Vias a low-speed signal's first pad-to-pad link may use ([`via_budget`]).
pub const VIA_BUDGET: usize = 2;
/// Margin beyond a via's radius within which a pour's edge wraps around it.
pub const POUR_EDGE_MARGIN: Coord = 450_000;
/// Narrowest pour piece or neck.
pub const POUR_MIN_WIDTH: Coord = 400_000;
/// Smallest pour piece `PourEdgeWrap` judges (nm², the board checker's 0.05 mm²).
pub const POUR_WRAP_MIN_AREA: i128 = 50_000_000_000;

/// Off-grid angle a track may have (degrees).
pub const ANGLE_TOLERANCE_DEG: f64 = 0.5;
/// Off-grid angle under which a track counts as drifting off an axis or diagonal.
pub const ANGLE_DRIFT_DEG: f64 = 10.0;
/// Largest sagitta (nm) of an edge of a zone outline that can be a chord of a flattened
/// arc, the arc's radius taken from the chord's length and its turn to a neighbouring
/// chord (`chord / 2 · tan(turn / 4)`). Rounded outlines arrive flattened (KiCad zone arcs
/// through `arc_points`: 5 µm sagitta, or a 0.02 rad step on radii past ~25 mm, which
/// stays under 54 µm on any radius within `MAX_COORD`; DSN plane polygons as drawn), so a
/// bound on the sagitta, not on the chord's length, holds on every radius: a 1 mm chord
/// Zone edges shorter than this are slivers nobody sees: `PourEdgeAngle` does not judge them.
pub const POUR_EDGE_MIN: Coord = 10_000;
/// on a 30 mm radius and a 20 mm one on a 1 m radius are both arc chords.
pub const ARC_SAGITTA_MAX: Coord = 60_000;
/// Largest turn between neighbouring chords of a flattened arc (degrees); a corner turning
/// more is a corner the designer drew.
pub const ARC_TURN_MAX_DEG: f64 = 20.0;
/// Fewest consecutive arc-like edges that make an arc run (exempt from `PourEdgeAngle`).
pub const ARC_RUN_MIN: usize = 3;

/// All layout-quality warnings (`ViaBudget` as the board checker counts it,
/// [`via_budget`]).
pub fn layout_rules(board: &Board) -> Vec<Violation> {
    layout_rules_with(board, false)
}

/// [`layout_rules`] as the router judges a change by: `ViaBudget` per piece of copper
/// (`link_via_budgets`), like [`route_shape_rules`] and [`net_review_rules`].
pub fn router_layout_rules(board: &Board) -> Vec<Violation> {
    layout_rules_with(board, true)
}

/// `BranchOffPad` and `PowerBranch` (and `Corner90`) over the copper of `nets` only, as
/// [`layout_rules`] finds them there and in its order.
pub fn branch_rules(board: &Board, nets: &[NetId]) -> Vec<Violation> {
    let mut tracks = NetTracks::new(board);
    tracks.groups.retain(|(n, _), _| nets.contains(n));
    junctions(board, &tracks)
}

/// Every via budget warning as the board checker counts it ([`via_budget`]).
pub fn via_budget_rules(board: &Board) -> Vec<Violation> {
    via_budgets(board, &NetTracks::new(board))
}

fn layout_rules_with(board: &Board, links: bool) -> Vec<Violation> {
    let nets = NetTracks::new(board);
    let rules: [&(dyn Fn() -> Vec<Violation> + Sync); 10] = [
        &|| angles(board),
        &|| self_crossings(board, &nets),
        &|| duplicates(board, &nets),
        &|| tees(board, &nets),
        &|| junctions(board, &nets),
        &|| chain_rules(board, &nets, Some(&LazySpokes::new())),
        &|| jogs(board, &nets),
        &|| if links { link_via_budgets(board, &nets) } else { via_budgets(board, &nets) },
        &|| dangling(board, &nets),
        &|| pours(board),
    ];
    crate::memo::par_map(&rules, |r| r()).concat()
}

/// The cheap routing-shape rules only (`Corner90`, `BranchOffPad`, `PowerBranch`,
/// `Hairpin`, `ViaBudget` per piece of copper: `link_via_budgets`): no pours and no
/// `ExtraBends` route search, for passes that judge many candidate routes.
pub fn route_shape_rules(board: &Board) -> Vec<Violation> {
    let nets = NetTracks::new(board);
    let mut out = junctions(board, &nets);
    out.extend(chain_rules(board, &nets, None));
    out.extend(link_via_budgets(board, &nets));
    out
}

/// The hard topology rules (`SelfCrossing`, `DuplicateSegment`, `MidTrackTee`,
/// `Dangling`) over one net's copper only: cheap enough to judge each candidate route of
/// that net with.
pub fn net_topology_rules(board: &Board, net: NetId) -> Vec<Violation> {
    let nets = NetTracks::of(board, Some(net));
    let mut out = self_crossings(board, &nets);
    out.extend(duplicates(board, &nets));
    out.extend(tees(board, &nets));
    out.extend(dangling(board, &nets));
    out
}

/// The layout rules a reshaped net is judged by, over its copper only: the topology rules
/// ([`net_topology_rules`]), the junction rules, `Hairpin`, `Jogs` and `ViaBudget` per
/// piece of copper (`link_via_budgets`; no `ExtraBends` route search, no pours).
pub fn net_review_rules(board: &Board, net: NetId) -> Vec<Violation> {
    let nets = NetTracks::of(board, Some(net));
    let mut out = self_crossings(board, &nets);
    out.extend(duplicates(board, &nets));
    out.extend(tees(board, &nets));
    out.extend(dangling(board, &nets));
    out.extend(junctions(board, &nets));
    out.extend(chain_rules(board, &nets, None));
    out.extend(jogs(board, &nets));
    out.extend(link_via_budgets(board, &nets));
    out
}

/// `Jogs` over one net's copper only.
pub fn net_jogs(board: &Board, net: NetId) -> Vec<Violation> {
    jogs(board, &NetTracks::of(board, Some(net)))
}

/// The chain rules (`Hairpin`, `ExtraBends` with its simpler-route search) over one
/// net's copper only (`Corner90` is a junction rule: `route_shape_rules`).
pub fn net_chain_rules(board: &Board, net: NetId) -> Vec<Violation> {
    chain_rules(board, &NetTracks::of(board, Some(net)), Some(&LazySpokes::new()))
}

/// [`net_chain_rules`] of each of `nets`, in order (the board's thermal spokes are taken
/// once for all of them).
pub fn nets_chain_rules(board: &Board, nets: &[NetId]) -> Vec<Vec<Violation>> {
    let spokes = LazySpokes::new();
    nets.iter().map(|&n| chain_rules(board, &NetTracks::of(board, Some(n)), Some(&spokes))).collect()
}

/// A net's tracks on one layer.
struct NetTracks {
    groups: BTreeMap<(NetId, LayerId), Vec<TrackId>>,
    /// Only this net's copper is judged (`None`: every net's).
    only: Option<NetId>,
}

impl NetTracks {
    fn new(board: &Board) -> Self {
        Self::of(board, None)
    }

    fn of(board: &Board, only: Option<NetId>) -> Self {
        let mut groups: BTreeMap<(NetId, LayerId), Vec<TrackId>> = BTreeMap::new();
        for (id, t) in board.tracks().filter(|(_, t)| only.is_none_or(|n| n == t.net)) {
            groups.entry((t.net, t.layer)).or_default().push(id);
        }
        NetTracks { groups, only }
    }
}

#[allow(clippy::too_many_arguments)]
fn warn(
    board: &Board,
    kind: ViolationKind,
    layer: Option<LayerId>,
    a: ItemRef,
    b: Option<ItemRef>,
    at: Point,
    actual: f64,
    what: String,
) -> Violation {
    let on = layer.map(|l| format!(" on {}", board.stackup().layer(l).name)).unwrap_or_default();
    Violation {
        kind,
        layer,
        a,
        b,
        location: at,
        required: 0,
        actual,
        message: format!("{kind:?}: {what}{on} at {}", board.at_mm(at)),
    }
}

/// A jog's middle segment is shorter than this.
pub const JOG_SHORT: Coord = 500_000;
/// Both of a jog's turns are at least this sharp (degrees).
pub const JOG_MIN_TURN_DEG: f64 = 20.0;
/// A net may have this many jogs (one unavoidable offset at each end).
pub const MAX_JOGS: usize = 2;

/// Signed turn from direction `u` to `v`, degrees in (-180, 180].
fn turn_deg(u: Point, v: Point) -> f64 {
    (u.cross(v) as f64).atan2(u.dot(v) as f64).to_degrees()
}

/// The polyline with collinear pieces merged (turns under 1°) and runs of `arc` chords
/// (segment `i` from `pts[i]` to `pts[i + 1]`) joined into one segment.
pub fn merged_polyline(pts: &[Point], arc: &dyn Fn(usize) -> bool) -> Vec<Point> {
    let mut out: Vec<Point> = Vec::new();
    let mut prev_arc = false;
    for (i, w) in pts.windows(2).enumerate() {
        let (a, b) = (w[0], w[1]);
        // Ends within a micron are one point (the board checker's coincidence).
        if (b - a).x.abs().max((b - a).y.abs()) < 1_000 {
            if let Some(last) = out.last_mut() {
                *last = b;
            }
            continue;
        }
        if out.is_empty() {
            out.push(a);
            out.push(b);
            prev_arc = arc(i);
            continue;
        }
        let n = out.len();
        let (p0, p1) = (out[n - 2], out[n - 1]);
        let is_arc = arc(i);
        if (prev_arc && is_arc) || turn_deg(p1 - p0, b - a).abs() < 1.0 {
            out[n - 1] = b;
        } else {
            out.push(b);
        }
        prev_arc = is_arc;
    }
    out
}

/// Jogs of a merged polyline ([`merged_polyline`]): for each, the index of its middle
/// segment (from `pts[i]` to `pts[i + 1]`) and that segment's length.
pub fn jogs_of(pts: &[Point]) -> Vec<(usize, f64)> {
    let mut out = Vec::new();
    for i in 1..pts.len().saturating_sub(2) {
        let (u, m, v) = (pts[i] - pts[i - 1], pts[i + 1] - pts[i], pts[i + 2] - pts[i + 1]);
        let len = (m.x as f64).hypot(m.y as f64);
        let (t1, t2) = (turn_deg(u, m), turn_deg(m, v));
        if len < JOG_SHORT as f64
            && t1.abs() >= JOG_MIN_TURN_DEG
            && t2.abs() >= JOG_MIN_TURN_DEG
            && (t1 * t2 < 0.0 || (t1 + t2).abs() > 100.0)
        {
            out.push((i, len));
        }
    }
    out
}

/// `Jogs`: nets (differential pairs excepted) whose chains hold more than [`MAX_JOGS`]
/// jogs; one warning per net, at its shortest jog.
fn jogs(board: &Board, nets: &NetTracks) -> Vec<Violation> {
    // Per net: jog count and its shortest jog (length, start, layer, a track of its chain).
    type Worst = Option<(f64, Point, LayerId, TrackId)>;
    let mut per: BTreeMap<NetId, (usize, Worst)> = BTreeMap::new();
    for c in chains(board, nets) {
        // Pairs, match groups and length windows carry deliberate tuning bumps (the
        // checker's skip_diff_pairs / exclude_nets for tuned nets).
        if tuned(board, c.net) {
            continue;
        }
        let arc = |i: usize| c.tracks.get(i).is_some_and(|t| board.arc_tracks.contains(t));
        let m = merged_polyline(&c.pts, &arc);
        let found = jogs_of(&m);
        if found.is_empty() {
            continue;
        }
        let e = per.entry(c.net).or_default();
        e.0 += found.len();
        for (i, len) in found {
            if e.1.is_none_or(|w| len < w.0) {
                e.1 = Some((len, m[i], c.layer, c.first));
            }
        }
    }
    per.into_iter()
        .filter(|(_, (n, _))| *n > MAX_JOGS)
        .filter_map(|(net, (n, worst))| {
            let (len, at, layer, t) = worst?;
            Some(warn(
                board,
                ViolationKind::Jogs,
                Some(layer),
                ItemRef::Track(t),
                None,
                at,
                n as f64,
                format!(
                    "{} jogs {n} times (offsets / zig-zags under {} mm, at most {MAX_JOGS}); shortest jog {:.3} mm",
                    net_name(board, net),
                    JOG_SHORT as f64 / 1e6,
                    len / 1e6
                ),
            ))
        })
        .collect()
}

/// The pad or via of `net` whose copper on `layer` covers `p`.
fn covered(board: &Board, net: NetId, layer: LayerId, p: Point) -> Option<ItemRef> {
    board.query_rect(layer, Rect::from_center(p, 1, 1)).find(|&it| {
        matches!(it, ItemRef::Pad(_) | ItemRef::Via(_))
            && board.item_net(it) == Some(net)
            && board.item_shape(it, layer).is_some_and(|sh| sh.intersects(&Shape::circle(p, 0)))
    })
}

/// `p` lies on the inside of segment `s` (not at an end).
fn inside(s: &crate::geom::Segment, p: Point) -> bool {
    p != s.a && p != s.b && s.contains_point(p)
}

fn net_name(board: &Board, net: NetId) -> &str {
    &board.net(net).name
}

/// A net that keeps a delay, an impedance or a length (exempt from the shape rules that
/// would forbid what the tuner and coupled routing do).
pub fn high_speed(board: &Board, net: NetId) -> bool {
    board.return_sensitive(net) || board.length_windows.iter().any(|w| w.nets.contains(&net))
}

/// A net the tuner or phase matching may meander (match groups, length windows, pairs).
pub fn tuned(board: &Board, net: NetId) -> bool {
    board.diff_pairs().any(|(_, p)| p.p == net || p.n == net)
        || board.match_groups.iter().any(|g| g.nets.contains(&net) || g.reference == Some(net))
        || board.length_windows.iter().any(|w| w.nets.contains(&net))
}

/// `AngleGrid` / `AngleDrift` over one net's copper only.
pub fn net_angles(board: &Board, net: NetId) -> Vec<Violation> {
    angles_of(board, Some(net))
}

/// `AngleGrid` / `AngleDrift`: tracks off the octilinear directions.
fn angles(board: &Board) -> Vec<Violation> {
    angles_of(board, None)
}

fn angles_of(board: &Board, only: Option<NetId>) -> Vec<Violation> {
    let mut out = Vec::new();
    for (id, t) in board.tracks().filter(|(_, t)| only.is_none_or(|n| n == t.net)) {
        let v = t.seg.b - t.seg.a;
        if (v.x == 0 && v.y == 0) || board.arc_tracks.contains(&id) {
            continue;
        }
        let off = off_grid_deg(v);
        if off <= ANGLE_TOLERANCE_DEG {
            continue;
        }
        let kind = if off < ANGLE_DRIFT_DEG { ViolationKind::AngleDrift } else { ViolationKind::AngleGrid };
        let len = t.seg.length();
        out.push(warn(
            board,
            kind,
            Some(t.layer),
            ItemRef::Track(id),
            None,
            t.seg.a.midpoint(t.seg.b),
            off,
            format!("a {:.3} mm track of {} is {off:.1}° off 0/45/90°", len / 1e6, net_name(board, t.net)),
        ));
    }
    out
}

fn self_crossings(board: &Board, nets: &NetTracks) -> Vec<Violation> {
    let mut out = Vec::new();
    for (&(net, layer), ids) in &nets.groups {
        for (i, &ta) in ids.iter().enumerate() {
            let a = board.track(ta).seg;
            for &tb in &ids[i + 1..] {
                let b = board.track(tb).seg;
                if !a.bbox().intersects(&b.bbox()) || !a.intersects(&b) {
                    continue;
                }
                let shared = a.a == b.a || a.a == b.b || a.b == b.a || a.b == b.b;
                let tee = inside(&a, b.a) || inside(&a, b.b) || inside(&b, a.a) || inside(&b, a.b);
                if shared || tee || a.vector().cross(b.vector()) == 0 {
                    continue;
                }
                // Where they cross.
                let (u, v) = (a.vector(), b.vector());
                let t = (b.a - a.a).cross(v) as f64 / u.cross(v) as f64;
                let at = Point::new(a.a.x + (u.x as f64 * t) as Coord, a.a.y + (u.y as f64 * t) as Coord);
                out.push(warn(
                    board,
                    ViolationKind::SelfCrossing,
                    Some(layer),
                    ItemRef::Track(ta),
                    Some(ItemRef::Track(tb)),
                    at,
                    0.0,
                    format!("tracks of {} cross", net_name(board, net)),
                ));
            }
        }
    }
    out
}

fn duplicates(board: &Board, nets: &NetTracks) -> Vec<Violation> {
    let mut out = Vec::new();
    for (&(net, layer), ids) in &nets.groups {
        for (i, &ta) in ids.iter().enumerate() {
            let a = board.track(ta).seg;
            if a.a == a.b {
                out.push(warn(
                    board,
                    ViolationKind::DuplicateSegment,
                    Some(layer),
                    ItemRef::Track(ta),
                    None,
                    a.a,
                    0.0,
                    format!("zero-length track of {}", net_name(board, net)),
                ));
                continue;
            }
            for &tb in &ids[i + 1..] {
                let b = board.track(tb).seg;
                if b.a == b.b || !a.bbox().intersects(&b.bbox()) {
                    continue;
                }
                let u = a.vector();
                if u.cross(b.vector()) != 0 || u.cross(b.a - a.a) != 0 {
                    continue;
                }
                let len = a.length();
                let along = |p: Point| (p - a.a).dot(u) as f64 / len;
                let (oa, ob) = (along(b.a), along(b.b));
                let overlap = len.min(oa.max(ob)) - 0f64.max(oa.min(ob));
                if overlap > 0.5 {
                    let mid = if oa.min(ob) > 0.0 { if oa < ob { b.a } else { b.b } } else { a.a };
                    out.push(warn(
                        board,
                        ViolationKind::DuplicateSegment,
                        Some(layer),
                        ItemRef::Track(ta),
                        Some(ItemRef::Track(tb)),
                        mid,
                        overlap,
                        format!("tracks of {} overlap for {:.3} mm", net_name(board, net), overlap / 1e6),
                    ));
                }
            }
        }
    }
    out
}

fn tees(board: &Board, nets: &NetTracks) -> Vec<Violation> {
    let mut out = Vec::new();
    for (&(net, layer), ids) in &nets.groups {
        for &ta in ids {
            let a = board.track(ta).seg;
            for p in [a.a, a.b] {
                let Some(&tb) = ids.iter().find(|&&tb| tb != ta && inside(&board.track(tb).seg, p)) else {
                    continue;
                };
                if covered(board, net, layer, p).is_some() {
                    continue;
                }
                out.push(warn(
                    board,
                    ViolationKind::MidTrackTee,
                    Some(layer),
                    ItemRef::Track(ta),
                    Some(ItemRef::Track(tb)),
                    p,
                    0.0,
                    format!("a track of {} ends on the inside of another", net_name(board, net)),
                ));
            }
        }
    }
    out
}

/// Directions away from `p` along each track of the group touching it (two for a track
/// `p` lies inside of), with the track.
fn rays(board: &Board, ids: &[TrackId], p: Point) -> Vec<(TrackId, Point)> {
    let mut out = Vec::new();
    for &t in ids {
        let s = board.track(t).seg;
        if s.a == s.b {
            continue;
        }
        if p == s.a {
            out.push((t, s.b - s.a));
        } else if p == s.b {
            out.push((t, s.a - s.b));
        } else if s.contains_point(p) {
            out.push((t, s.b - s.a));
            out.push((t, s.a - s.b));
        }
    }
    out
}

/// How far direction `v` is off the nearest multiple of 45° (degrees, 0..=22.5).
fn off_grid_deg(v: Point) -> f64 {
    let deg = (v.y as f64).atan2(v.x as f64).to_degrees().rem_euclid(45.0);
    deg.min(45.0 - deg)
}

fn angle_deg(u: Point, v: Point) -> f64 {
    (u.cross(v) as f64).atan2(u.dot(v) as f64).abs().to_degrees()
}

/// Branch rules (`BranchOffPad`, `PowerBranch`) and right-angle corners (`Corner90`).
fn junctions(board: &Board, nets: &NetTracks) -> Vec<Violation> {
    let mut out = Vec::new();
    for (&(net, layer), ids) in &nets.groups {
        let supply = board.net(net).kind.is_supply();
        let mut points: Vec<Point> = ids
            .iter()
            .flat_map(|&t| {
                let s = board.track(t).seg;
                [s.a, s.b]
            })
            .collect();
        points.sort_by_key(|p| (p.x, p.y));
        points.dedup();
        for p in points {
            let r = rays(board, ids, p);
            if r.len() < 2 {
                continue;
            }
            let cover = covered(board, net, layer, p);
            if r.len() == 2 && cover.is_none() && r[0].1.dot(r[1].1) == 0 {
                out.push(warn(
                    board,
                    ViolationKind::Corner90,
                    Some(layer),
                    ItemRef::Track(r[0].0),
                    Some(ItemRef::Track(r[1].0)),
                    p,
                    90.0,
                    format!("tracks of {} turn by 90°", net_name(board, net)),
                ));
            }
            if r.len() >= 3 && cover.is_none() {
                let kind = if supply { ViolationKind::PowerBranch } else { ViolationKind::BranchOffPad };
                out.push(warn(
                    board,
                    kind,
                    Some(layer),
                    ItemRef::Track(r[0].0),
                    None,
                    p,
                    r.len() as f64,
                    format!("{} branches {} ways at a free point", net_name(board, net), r.len()),
                ));
            }
        }
    }
    // At pads and vias: signal nets may not branch at a via; supply branches keep 45°.
    for (vid, v) in board.vias() {
        let net = v.net;
        let supply = board.net(net).kind.is_supply();
        let mut ends = 0usize;
        let mut on_pad = false;
        for l in v.layers.iter() {
            let Some(shape) = board.item_shape(ItemRef::Via(vid), l) else { continue };
            on_pad |= board.query_rect(l, Rect::from_center(v.position, 1, 1)).any(|it| {
                matches!(it, ItemRef::Pad(_))
                    && board.item_net(it) == Some(net)
                    && board.item_shape(it, l).is_some_and(|s| s.intersects(&Shape::circle(v.position, 0)))
            });
            let Some(ids) = nets.groups.get(&(net, l)) else { continue };
            let here = leaving(board, ids, &shape);
            ends += here.len();
            if supply {
                out.extend(narrow_branches(board, net, l, ItemRef::Via(vid), v.position, &here));
            }
        }
        if !supply && !on_pad && ends >= 3 && !high_speed(board, net) {
            out.push(warn(
                board,
                ViolationKind::BranchOffPad,
                None,
                ItemRef::Via(vid),
                None,
                v.position,
                ends as f64,
                format!("{} branches {ends} ways at a via", net_name(board, net)),
            ));
        }
    }
    for (pid, pad) in board.pads() {
        let Some(net) = pad.net else { continue };
        if !board.net(net).kind.is_supply() {
            continue;
        }
        for (l, _) in &pad.shapes {
            let Some(shape) = board.item_shape(ItemRef::Pad(pid), *l) else { continue };
            let Some(ids) = nets.groups.get(&(net, *l)) else { continue };
            let here = leaving(board, ids, &shape);
            out.extend(narrow_branches(board, net, *l, ItemRef::Pad(pid), pad.position, &here));
        }
    }
    out
}

/// Directions in which tracks of `ids` leave `shape` (from an end inside it).
fn leaving(board: &Board, ids: &[TrackId], shape: &Shape) -> Vec<(TrackId, Point)> {
    let mut out = Vec::new();
    let bb = shape.bbox();
    for &t in ids {
        let s = board.track(t).seg;
        for (p, q) in [(s.a, s.b), (s.b, s.a)] {
            if p != q
                && bb.contains(p)
                && shape.intersects(&Shape::circle(p, 0))
                && !shape.intersects(&Shape::circle(q, 0))
            {
                out.push((t, q - p));
            }
        }
    }
    out
}

fn narrow_branches(
    board: &Board,
    net: NetId,
    layer: LayerId,
    item: ItemRef,
    at: Point,
    here: &[(TrackId, Point)],
) -> Vec<Violation> {
    let mut out = Vec::new();
    for (i, &(ta, u)) in here.iter().enumerate() {
        for &(tb, v) in &here[i + 1..] {
            let deg = angle_deg(u, v);
            if deg < 45.0 - 1e-6 {
                out.push(warn(
                    board,
                    ViolationKind::PowerBranch,
                    Some(layer),
                    item,
                    Some(ItemRef::Track(ta.min(tb))),
                    at,
                    deg,
                    format!("tracks of {} leave {deg:.0}° apart (45° at least)", net_name(board, net)),
                ));
            }
        }
    }
    out
}

/// Polylines of one net on one layer between stop points (pads, vias, track ends where
/// other than two tracks meet, tees).
struct Chain {
    net: NetId,
    layer: LayerId,
    first: TrackId,
    pts: Vec<Point>,
    tracks: Vec<TrackId>,
}

fn chains(board: &Board, nets: &NetTracks) -> Vec<Chain> {
    let mut out = Vec::new();
    for (&(net, layer), ids) in &nets.groups {
        let mut at: HashMap<Point, Vec<TrackId>> = HashMap::new();
        for &t in ids {
            let s = board.track(t).seg;
            if s.a != s.b {
                at.entry(s.a).or_default().push(t);
                at.entry(s.b).or_default().push(t);
            }
        }
        let stop = |p: Point| {
            at.get(&p).map_or(0, Vec::len) != 2
                || ids.iter().any(|&t| inside(&board.track(t).seg, p))
                || covered(board, net, layer, p).is_some()
        };
        let mut seen: HashSet<TrackId> = HashSet::new();
        for &t0 in ids {
            let s0 = board.track(t0).seg;
            if s0.a == s0.b || seen.contains(&t0) {
                continue;
            }
            let start = if stop(s0.a) {
                s0.a
            } else if stop(s0.b) {
                s0.b
            } else {
                continue; // inside a chain, reached from its stop (or a loop)
            };
            let mut pts = vec![start];
            let mut tracks = Vec::new();
            let (mut cur, mut t) = (start, t0);
            loop {
                seen.insert(t);
                tracks.push(t);
                let s = board.track(t).seg;
                let next = if s.a == cur { s.b } else { s.a };
                pts.push(next);
                if stop(next) {
                    break;
                }
                let Some(&n) = at[&next].iter().find(|&&o| o != t) else { break };
                if seen.contains(&n) {
                    break;
                }
                cur = next;
                t = n;
            }
            out.push(Chain { net, layer, first: t0, pts, tracks });
        }
    }
    out
}

/// A polyline of one net on one layer between stop points, with its tracks in order.
#[derive(Clone, Debug)]
pub struct PlainChain {
    /// Net.
    pub net: NetId,
    /// Layer.
    pub layer: LayerId,
    /// Vertices, stop point to stop point.
    pub pts: Vec<Point>,
    /// Its tracks, in order.
    pub tracks: Vec<TrackId>,
}

/// The chains `ExtraBends` judges (nets with no delay, length or return path to keep),
/// for a straightening pass.
pub fn plain_chains(board: &Board) -> Vec<PlainChain> {
    let nets = NetTracks::new(board);
    chains(board, &nets)
        .into_iter()
        .filter(|c| !high_speed(board, c.net) && !tuned(board, c.net))
        .map(|c| PlainChain { net: c.net, layer: c.layer, pts: c.pts, tracks: c.tracks })
        .collect()
}

/// The chains of one net, whatever it keeps.
pub fn net_chains(board: &Board, net: NetId) -> Vec<PlainChain> {
    chains(board, &NetTracks::of(board, Some(net)))
        .into_iter()
        .map(|c| PlainChain { net: c.net, layer: c.layer, pts: c.pts, tracks: c.tracks })
        .collect()
}

/// Octilinear distance between two points (the shortest 0/45/90° route).
fn octile(a: Point, b: Point) -> f64 {
    let (dx, dy) = ((b.x - a.x).abs(), (b.y - a.y).abs());
    dx.max(dy) as f64 + (std::f64::consts::SQRT_2 - 1.0) * dx.min(dy) as f64
}

fn poly_len(pts: &[Point]) -> f64 {
    pts.windows(2).map(|w| w[0].dist(w[1])).sum()
}

/// Candidate routes from `a` to `b`, simplest first, then shortest: straight when the
/// ends are on one axis or diagonal; else one 45° bend (diagonal first, or axis first);
/// then two: the axis run or the diagonal split around the other at eighths of its
/// length, and, for ends on one line, a trapezoid hump to either side at heights from
/// one track width doubling up to half the run. Split points are on the `snap` grid.
pub fn simple_routes(a: Point, b: Point, snap: Coord, width: Coord) -> Vec<Vec<Point>> {
    const DIRS: [(Coord, Coord); 8] = [(1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0), (-1, -1), (0, -1), (1, -1)];
    let snap = snap.max(1);
    let (dx, dy) = (b.x - a.x, b.y - a.y);
    let (adx, ady) = (dx.abs(), dy.abs());
    let snapped = |n: Coord| n / snap * snap;
    let scale = |u: (Coord, Coord), n: Coord| Point::new(u.0 * n, u.1 * n);
    let mut out: Vec<Vec<Point>> = Vec::new();
    if adx == 0 && ady == 0 {
        return out;
    }
    if adx == 0 || ady == 0 || adx == ady {
        out.push(vec![a, b]);
        // Humps: out at 45° from the line, along it, back at 45°.
        let run = adx.max(ady);
        let du = DIRS.iter().position(|&d| d == (dx.signum(), dy.signum())).expect("octilinear");
        let mut h = snapped(width.max(snap));
        while h > 0 && 2 * h < run {
            for side in [1usize, 7] {
                let (r1, r2) = (DIRS[(du + side) % 8], DIRS[(du + 4 + 8 - side) % 8]);
                out.push(vec![a, a + scale(r1, h), b + scale(r2, h), b]);
            }
            h = snapped(h * 2);
        }
    } else {
        let (sx, sy) = (dx.signum(), dy.signum());
        let m = adx.min(ady);
        let diag = Point::new(sx * m, sy * m);
        let axis = if adx > ady { Point::new(sx * (adx - ady), 0) } else { Point::new(0, sy * (ady - adx)) };
        out.push(vec![a, a + diag, b]);
        out.push(vec![a, a + axis, b]);
        let part = |v: Point, k: Coord| {
            let n = snapped(v.x.abs().max(v.y.abs()) * k / 8);
            Point::new(v.x.signum() * n, v.y.signum() * n)
        };
        for k in [4, 2, 6, 1, 7] {
            for (first, other) in [(axis, diag), (diag, axis)] {
                let p = part(first, k);
                if p != Point::ORIGIN && p != first {
                    out.push(vec![a, a + p, a + p + other, b]);
                }
            }
        }
    }
    out.sort_by(|x, y| x.len().cmp(&y.len()).then(poly_len(x).total_cmp(&poly_len(y))));
    out.dedup();
    out
}

/// The first of [`simple_routes`] that would replace `chain` legally and is simpler: fewer
/// bends, or (for a chain over 3 % longer than the octilinear distance) no more bends and
/// within 3 % of it. Legal: each track (at the chain's widest width) clears everything but
/// the chain's own tracks (`Board::clearance_conflicts`), keeps the edge clearance along
/// its length, crosses no other copper of the net, and meets the copper at the chain's
/// ends at 90° or more (45° for anything leaving the same pad or via). This is the test
/// behind `ExtraBends` (layout rule 7: a simpler legal route existed) and what the
/// optimiser's straightening applies. With `spokes`, a route that would take a thermal
/// spoke a pad cannot spare (`SpokeGuard::hits`) is not legal either: the detour round it
/// is what the route needs.
pub fn simpler_route(
    board: &Board,
    chain: &PlainChain,
    snap: Coord,
    spokes: Option<&super::SpokeGuard>,
) -> Option<Vec<Point>> {
    simpler_routes(board, chain, snap, spokes, |_| true)
}

/// [`simpler_route`] among those that make no strict tee by turning inside a pad they end in
/// (`ExtraBends` only asks for these).
pub fn simpler_route_off_pads(
    board: &Board,
    chain: &PlainChain,
    snap: Coord,
    spokes: Option<&super::SpokeGuard>,
) -> Option<Vec<Point>> {
    simpler_routes(board, chain, snap, spokes, |r| !turns_in_pad(board, chain.net, chain.layer, r))
}

/// [`simpler_route`] among those `fits` takes.
fn simpler_routes(
    board: &Board,
    chain: &PlainChain,
    snap: Coord,
    spokes: Option<&super::SpokeGuard>,
    fits: impl Fn(&[Point]) -> bool,
) -> Option<Vec<Point>> {
    let (net, layer, pts, ids) = (chain.net, chain.layer, &chain.pts, &chain.tracks);
    if pts.len() < 2 {
        return None;
    }
    let (a, b) = (pts[0], pts[pts.len() - 1]);
    let (n_bends, _) = bends(pts);
    let oct = octile(a, b);
    let long = poly_len(pts) > (1.0 + EXTRA_LENGTH) * oct + 1_000.0;
    let width = ids.iter().map(|&t| board.track(t).width).max()?;
    simple_routes(a, b, snap, width).into_iter().find(|r| {
        let rb = bends(r).0;
        (rb < n_bends || long && rb <= n_bends && poly_len(r) <= (1.0 + EXTRA_LENGTH) * oct + 1_000.0)
            && fits(r)
            && route_legal(board, net, layer, width, ids, r)
            && spokes.is_none_or(|g| !r.windows(2).any(|w| g.hits(layer, w[0], w[1], 0, &[net])))
    })
}

/// Whether `route` (tracks of `width` for `net` on `layer`) may replace the tracks `own`:
/// every piece clears everything but `own` (`Board::clearance_conflicts`), keeps the edge
/// clearance along its length, and crosses no other copper of the net; and at each end it
/// meets the copper there at 90° or more (45° for anything leaving the same pad or via).
/// On a signal net (not [`strict_power`]) a route ending on a via's centre does not turn
/// inside that via's pad: the short piece's far end would be a third track end on the via
/// (`StrictTee`, an anchor branch), so that route is not a simpler one.
pub fn route_legal(board: &Board, net: NetId, layer: LayerId, width: Coord, own: &[TrackId], route: &[Point]) -> bool {
    if route.len() < 2 || turns_in_via(board, net, layer, route) {
        return false;
    }
    let ids = own;
    let (a, b) = (route[0], route[route.len() - 1]);
    // The copper of the net's pad or via under `p` on this layer, if any (of vias on one
    // spot, the first).
    let cover = |p: Point| -> Option<Shape> {
        let vias = board.query_rect(layer, Rect::from_center(p, 1, 1)).filter_map(|it| match it {
            ItemRef::Via(v) if board.via(v).net == net && board.via(v).position == p => Some(v),
            _ => None,
        });
        vias.min().and_then(|v| board.via(v).shape_on(layer).cloned()).or_else(|| {
            board
                .net(net)
                .pads
                .iter()
                .find_map(|&pd| board.pad(pd).shape_on(layer).filter(|s| s.contains_point(p)).cloned())
        })
    };
    let covers = [cover(a), cover(b)];
    // The net's other tracks the route or the copper under its ends can meet.
    let mut near = Rect::new(route[0], route[0]);
    for &p in route {
        near = near.union(&Rect::new(p, p));
    }
    for s in covers.iter().flatten() {
        near = near.union(&s.bbox());
    }
    let others: Vec<crate::geom::Segment> = board
        .query_rect(layer, near)
        .filter_map(|it| match it {
            ItemRef::Track(id) if board.track(id).net == net && !ids.contains(&id) => Some(board.track(id).seg),
            _ => None,
        })
        .collect();
    let edge = board.edge_clearance(layer) + width / 2;
    let legal = |route: &[Point]| {
        route.windows(2).all(|w| {
            let shape = Shape::track(w[0], w[1], width);
            let seg = crate::geom::Segment::new(w[0], w[1]);
            let step = (edge.max(40_000) / 2) as f64;
            let samples = (seg.length() / step).ceil().max(1.0) as i64;
            (0..=samples).all(|k| {
                let t = k as f64 / samples as f64;
                let p = Point::new(
                    w[0].x + ((w[1].x - w[0].x) as f64 * t).round() as Coord,
                    w[0].y + ((w[1].y - w[0].y) as f64 * t).round() as Coord,
                );
                board.edge_ok(p, edge)
            }) && !board
                .clearance_conflicts(&shape, layer, Some(net), crate::board::ProbeKind::Track)
                .into_iter()
                .any(|it| !matches!(it, ItemRef::Track(t) if ids.contains(&t)))
                && others.iter().all(|o| {
                    // Touching only at a shared end of the chain (two segments sharing an
                    // end meet elsewhere only when they overlap on one line).
                    !o.intersects(&seg)
                        || [a, b].iter().any(|&e| {
                            let (of, sf) = match (o.a == e || o.b == e, seg.a == e || seg.b == e) {
                                (true, true) => {
                                    (if o.a == e { o.b } else { o.a }, if seg.a == e { seg.b } else { seg.a })
                                }
                                _ => return false,
                            };
                            seg.dist_to_point(of) > 0.0 && o.dist_to_point(sf) > 0.0
                        })
                })
        }) && [(a, route[1]), (b, route[route.len() - 2])].iter().zip(&covers).all(|(&(e, next), shape)| {
            let min_cos = if shape.is_some() { std::f64::consts::FRAC_1_SQRT_2 } else { 0.0 };
            let on = |q: Point| shape.as_ref().map_or(q == e, |s| s.contains_point(q));
            others.iter().filter(|o| on(o.a) || on(o.b)).all(|o| {
                let (end, far) = if on(o.a) { (o.a, o.b) } else { (o.b, o.a) };
                if on(far) {
                    return true; // wholly on the pad
                }
                let (u, v) = (far - end, next - e);
                let cos = u.dot(v) as f64 / ((u.x as f64).hypot(u.y as f64) * (v.x as f64).hypot(v.y as f64));
                cos <= min_cos + 1e-9
            })
        })
    };
    legal(route)
}

/// Whether `route` (on `layer`, for a signal net) turns inside the pad of a via of `net`
/// sitting on one of its ends: its second or last-but-one vertex lies in that via's pad.
pub fn turns_in_via(board: &Board, net: NetId, layer: LayerId, route: &[Point]) -> bool {
    if route.len() < 3 || strict_power(board, net) {
        return false;
    }
    let n = route.len();
    [(route[0], route[1]), (route[n - 1], route[n - 2])].iter().any(|&(e, next)| {
        board.query_rect(layer, Rect::from_center(e, 1, 1)).any(|it| match it {
            ItemRef::Via(v) => {
                let v = board.via(v);
                v.net == net && v.position == e && v.shape_on(layer).is_some_and(|sh| sh.contains_point(next))
            }
            _ => false,
        })
    })
}

/// Whether `route` (on `layer`, for a signal net) turns inside a pad of `net` that one of its
/// ends sits in: a `StrictTee` there, as in a via ([`turns_in_via`]).
fn turns_in_pad(board: &Board, net: NetId, layer: LayerId, route: &[Point]) -> bool {
    if route.len() < 3 || strict_power(board, net) {
        return false;
    }
    let n = route.len();
    let pads = &board.net(net).pads;
    [(route[0], route[1]), (route[n - 1], route[n - 2])].iter().any(|&(e, next)| {
        let on = |s: &Shape| s.contains_point(e) && s.contains_point(next);
        pads.iter().any(|&p| board.pad(p).shape_on(layer).is_some_and(on))
    })
}

/// Bends of a polyline (turns and reversals at inner vertices), and the fewest an
/// octilinear route between its ends needs (0 straight, else 1).
pub fn bends(pts: &[Point]) -> (usize, usize) {
    if pts.len() < 2 {
        return (0, 0);
    }
    let (a, b) = (pts[0], pts[pts.len() - 1]);
    let (dx, dy) = ((b.x - a.x).abs(), (b.y - a.y).abs());
    let least = usize::from(!(dx == 0 || dy == 0 || dx == dy));
    let n = (1..pts.len() - 1)
        .filter(|&i| {
            let (u, v) = (pts[i] - pts[i - 1], pts[i + 1] - pts[i]);
            u.cross(v) != 0 || u.dot(v) < 0
        })
        .count();
    (n, least)
}

/// A hairpin found by [`hairpins`]: the window starts at vertex `start` and reaches
/// [`HAIRPIN_TURN_DEG`] of total turn at vertex `end`; `turn` is that signed total
/// (degrees) and `span` the polyline length between the two vertices (nm).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HairpinSpan {
    pub start: usize,
    pub end: usize,
    pub turn: f64,
    pub span: f64,
}

/// The hairpins of polyline `pts` (the `Hairpin` rule): from each inner vertex, the
/// signed turns are summed along at most [`HAIRPIN_WINDOW`] of length until they reach
/// [`HAIRPIN_TURN_DEG`]; a hit restarts the search past its last vertex. A window stops
/// at a vertex `exempt` says is not judged (the tuner's meanders). Shared by DRC and the
/// router's pair clean-up, so both judge a curl the same way.
pub fn hairpins(pts: &[Point], exempt: impl Fn(usize) -> bool) -> Vec<HairpinSpan> {
    let mut out = Vec::new();
    if pts.len() < 3 {
        return out;
    }
    // Arc length at each vertex, signed turn at each inner vertex.
    let mut s = vec![0.0f64; pts.len()];
    for i in 1..pts.len() {
        s[i] = s[i - 1] + pts[i - 1].dist(pts[i]);
    }
    let turn = |i: usize| {
        let (u, v) = (pts[i] - pts[i - 1], pts[i + 1] - pts[i]);
        (u.cross(v) as f64).atan2(u.dot(v) as f64).to_degrees()
    };
    let mut i = 1;
    while i + 1 < pts.len() {
        let mut sum = 0.0;
        let mut hit = None;
        let mut j = i;
        while j + 1 < pts.len() && s[j] - s[i] <= HAIRPIN_WINDOW as f64 {
            if exempt(j) {
                break;
            }
            sum += turn(j);
            if sum.abs() >= HAIRPIN_TURN_DEG - 1e-6 {
                hit = Some(j);
                break;
            }
            j += 1;
        }
        if let Some(j) = hit {
            out.push(HairpinSpan { start: i, end: j, turn: sum, span: s[j] - s[i] });
            i = j + 1;
        } else {
            i += 1;
        }
    }
    out
}

/// Thermal spokes pads cannot spare, taken only once a chain is up for a simpler route
/// (a whole-board pass over every pour).
type LazySpokes = std::cell::OnceCell<Option<super::SpokeGuard>>;

/// `Hairpin` and, given the board's thermal spokes, `ExtraBends`.
fn chain_rules(board: &Board, nets: &NetTracks, extra_bends: Option<&LazySpokes>) -> Vec<Violation> {
    let mut out = Vec::new();
    for c in chains(board, nets) {
        let pts = &c.pts;
        if pts.len() < 2 {
            continue;
        }
        let name = net_name(board, c.net);
        // Every net is judged; only turns at the tuner's own (tagged) meanders are exempt.
        let meander =
            |j: usize| board.meander_tracks.contains(&c.tracks[j - 1]) || board.meander_tracks.contains(&c.tracks[j]);
        for h in hairpins(pts, meander) {
            out.push(warn(
                board,
                ViolationKind::Hairpin,
                Some(c.layer),
                ItemRef::Track(c.first),
                None,
                pts[h.start],
                h.turn.abs(),
                format!("{name} turns by {:.0}° within {:.1} mm", h.turn.abs(), h.span / 1e6),
            ));
        }
        let Some(spokes) = extra_bends.filter(|_| !high_speed(board, c.net)) else { continue };
        let (a, b) = (pts[0], pts[pts.len() - 1]);
        let (dx, dy) = ((b.x - a.x).abs(), (b.y - a.y).abs());
        let octile = dx.max(dy) as f64 + (std::f64::consts::SQRT_2 - 1.0) * dx.min(dy) as f64;
        let (bends, least) = bends(pts);
        let len: f64 = pts.windows(2).map(|w| w[0].dist(w[1])).sum();
        let extra = len - octile;
        let chain = PlainChain { net: c.net, layer: c.layer, pts: c.pts.clone(), tracks: c.tracks.clone() };
        if (bends > least + 1 || extra > EXTRA_LENGTH * octile + 1_000.0)
            && let Some(r) = simpler_route_off_pads(
                board,
                &chain,
                1,
                spokes.get_or_init(|| Some(super::SpokeGuard::new(board)).filter(|g| !g.is_empty())).as_ref(),
            )
        {
            let rb = super::layout::bends(&r).0;
            out.push(warn(
                board,
                ViolationKind::ExtraBends,
                Some(c.layer),
                ItemRef::Track(c.first),
                None,
                a,
                extra,
                format!(
                    "{name} bends {bends} times ({least} needed) over {:.3} mm, {:.3} mm more than the octilinear {:.3} mm; a route with {rb} fits",
                    len / 1e6,
                    extra / 1e6,
                    octile / 1e6
                ),
            ));
        }
    }
    out
}

/// The via budget of a low-speed signal net (the board checker's `SIGNAL_VIA_BUDGET`):
/// [`VIA_BUDGET`] vias for its first pad-to-pad link (down and back up) and one more per
/// pad past the second, counted over all the net's vias. `None` for nets the rule
/// exempts: supplies (by kind, or named or classed as rails: [`rail_named`]),
/// differential pairs and nets with a delay, impedance or length to keep ([`high_speed`]).
pub fn via_budget(board: &Board, net: NetId) -> Option<usize> {
    if board.net(net).kind.is_supply()
        || rail_named(board, net)
        || high_speed(board, net)
        || board.diff_pair_of(net).is_some()
    {
        return None;
    }
    Some(VIA_BUDGET + copper_pads(board, net).saturating_sub(2))
}

/// The pads of `net` with copper (what [`via_budget`] counts).
fn copper_pads(board: &Board, net: NetId) -> usize {
    board.net(net).pads.iter().filter(|&&p| !board.pad(p).shapes.is_empty()).count()
}

/// A net whose name or class reads as a rail although [`crate::board::NetKind::classify`]
/// takes it as a signal (a hierarchical `/sheet/VCC5V0_BUCK`, `VIN_JACK`): the via
/// budget's power exemption, as the board checker words it (in the whole name or its last
/// path element: `*VCC*`, `*VDD*`, `*VBUS*`,
/// `*VIN*`, `*VSYS*`, `V[0-9]*`, `+*`; classes `*POWER*`, `*PWR*`).
fn rail_named(board: &Board, net: NetId) -> bool {
    let full = board.net(net).name.to_ascii_uppercase();
    let leaf = full.rsplit('/').next().unwrap_or(&full).to_string();
    let class = board.rules.class(board.net(net).class).name.to_ascii_uppercase();
    // The checker globs the whole name and its last path element alike.
    let rail = |n: &str| {
        let b = n.as_bytes();
        ["VCC", "VDD", "VBUS", "VIN", "VSYS"].iter().any(|p| n.contains(p))
            || n.starts_with('+')
            || (b.first() == Some(&b'V') && b.get(1).is_some_and(u8::is_ascii_digit))
    };
    rail(&full) || rail(&leaf) || class.contains("POWER") || class.contains("PWR")
}

/// Disjoint sets over item indices.
struct Dsu(Vec<usize>);

impl Dsu {
    fn find(&mut self, mut x: usize) -> usize {
        while self.0[x] != x {
            self.0[x] = self.0[self.0[x]];
            x = self.0[x];
        }
        x
    }
    fn join(&mut self, a: usize, b: usize) {
        let (a, b) = (self.find(a), self.find(b));
        if a != b {
            self.0[a.max(b)] = a.min(b);
        }
    }
}

/// The router's own `ViaBudget` judge (`route_shape_rules`, `net_review_rules`,
/// [`router_layout_rules`]): per piece of a net's copper (tracks and vias, pads not
/// joining), the vias against [`VIA_BUDGET`] per pad-to-pad link of the pads it joins.
/// Finer than the board checker's [`via_budget`] (a reroute of one link moves it) and
/// kept so that routing decides as it did before the report followed the checker.
fn link_via_budgets(board: &Board, nets: &NetTracks) -> Vec<Violation> {
    let mut by_net: BTreeMap<NetId, (Vec<TrackId>, Vec<crate::ids::ViaId>)> = BTreeMap::new();
    for (&(net, _), ids) in &nets.groups {
        by_net.entry(net).or_default().0.extend(ids);
    }
    for (vid, v) in board.vias().filter(|(_, v)| nets.only.is_none_or(|n| n == v.net)) {
        by_net.entry(v.net).or_default().1.push(vid);
    }
    let mut out = Vec::new();
    for (net, (tracks, vias)) in by_net {
        if vias.is_empty() || board.net(net).kind.is_supply() || high_speed(board, net) {
            continue;
        }
        let nt = tracks.len();
        let mut dsu = Dsu((0..nt + vias.len()).collect());
        let mut ends: HashMap<(LayerId, Point), usize> = HashMap::new();
        for (i, &t) in tracks.iter().enumerate() {
            let tr = board.track(t);
            for p in [tr.seg.a, tr.seg.b] {
                match ends.get(&(tr.layer, p)) {
                    Some(&j) => dsu.join(i, j),
                    None => {
                        ends.insert((tr.layer, p), i);
                    }
                }
            }
        }
        for (i, &t) in tracks.iter().enumerate() {
            let tr = board.track(t);
            for (j, &o) in tracks.iter().enumerate() {
                let ot = board.track(o);
                if i != j && ot.layer == tr.layer && (inside(&ot.seg, tr.seg.a) || inside(&ot.seg, tr.seg.b)) {
                    dsu.join(i, j);
                }
            }
        }
        for (k, &vid) in vias.iter().enumerate() {
            let v = board.via(vid);
            for (i, &t) in tracks.iter().enumerate() {
                let tr = board.track(t);
                if !v.layers.contains(tr.layer) {
                    continue;
                }
                let Some(sh) = board.item_shape(ItemRef::Via(vid), tr.layer) else { continue };
                if [tr.seg.a, tr.seg.b].iter().any(|&p| sh.intersects(&Shape::circle(p, 0))) {
                    dsu.join(i, nt + k);
                }
            }
            for (k2, &o) in vias.iter().enumerate().skip(k + 1) {
                if board.via(o).position == v.position {
                    dsu.join(nt + k, nt + k2);
                }
            }
        }
        // Pads each piece reaches.
        let mut pads: HashMap<usize, HashSet<crate::ids::PadId>> = HashMap::new();
        for &pid in &board.net(net).pads {
            let pad = board.pad(pid);
            for (l, _) in &pad.shapes {
                let Some(sh) = board.item_shape(ItemRef::Pad(pid), *l) else { continue };
                for (i, &t) in tracks.iter().enumerate() {
                    let tr = board.track(t);
                    if tr.layer == *l && [tr.seg.a, tr.seg.b].iter().any(|&p| sh.intersects(&Shape::circle(p, 0))) {
                        let r = dsu.find(i);
                        pads.entry(r).or_default().insert(pid);
                    }
                }
                for (k, &vid) in vias.iter().enumerate() {
                    let v = board.via(vid);
                    if v.layers.contains(*l) && sh.intersects(&Shape::circle(v.position, 0)) {
                        let r = dsu.find(nt + k);
                        pads.entry(r).or_default().insert(pid);
                    }
                }
            }
        }
        let mut count: BTreeMap<usize, Vec<crate::ids::ViaId>> = BTreeMap::new();
        for (k, &vid) in vias.iter().enumerate() {
            count.entry(dsu.find(nt + k)).or_default().push(vid);
        }
        for (root, vs) in count {
            let k = pads.get(&root).map_or(0, HashSet::len);
            if k < 2 || vs.len() <= VIA_BUDGET * (k - 1) {
                continue;
            }
            let at = board.via(vs[0]).position;
            out.push(warn(
                board,
                ViolationKind::ViaBudget,
                None,
                ItemRef::Via(vs[0]),
                None,
                at,
                vs.len() as f64,
                format!(
                    "{} uses {} vias to join {k} pads ({} allowed)",
                    net_name(board, net),
                    vs.len(),
                    VIA_BUDGET * (k - 1)
                ),
            ));
        }
    }
    out
}

/// `ViaBudget`: a low-speed signal net with more vias than [`via_budget`] allows.
fn via_budgets(board: &Board, nets: &NetTracks) -> Vec<Violation> {
    let mut by_net: BTreeMap<NetId, Vec<crate::ids::ViaId>> = BTreeMap::new();
    for (vid, v) in board.vias().filter(|(_, v)| nets.only.is_none_or(|n| n == v.net)) {
        by_net.entry(v.net).or_default().push(vid);
    }
    let mut out = Vec::new();
    for (net, vias) in by_net {
        let Some(budget) = via_budget(board, net) else { continue };
        if vias.len() <= budget {
            continue;
        }
        let at = board.via(vias[0]).position;
        out.push(warn(
            board,
            ViolationKind::ViaBudget,
            None,
            ItemRef::Via(vias[0]),
            None,
            at,
            vias.len() as f64,
            format!(
                "{} uses {} vias for {} pads ({budget} allowed)",
                net_name(board, net),
                vias.len(),
                copper_pads(board, net)
            ),
        ));
    }
    out
}

/// `Dangling`: track ends and vias that connect to nothing more.
fn dangling(board: &Board, nets: &NetTracks) -> Vec<Violation> {
    let mut areas: HashMap<NetId, Vec<crate::board::CopperArea>> = HashMap::new();
    let mut in_area = |net: NetId, layer: LayerId, p: Point| {
        areas.entry(net).or_insert_with(|| board.areas_of(net)).iter().any(|a| a.layer == layer && a.contains(p))
    };
    let mut out = Vec::new();
    for (&(net, layer), ids) in &nets.groups {
        for &t in ids {
            let s = board.track(t).seg;
            for p in [s.a, s.b] {
                let joined = ids.iter().any(|&o| {
                    let os = board.track(o).seg;
                    o != t && (os.a == p || os.b == p || os.contains_point(p))
                }) || covered(board, net, layer, p).is_some()
                    || in_area(net, layer, p);
                if !joined {
                    out.push(warn(
                        board,
                        ViolationKind::Dangling,
                        Some(layer),
                        ItemRef::Track(t),
                        None,
                        p,
                        0.0,
                        format!("a track end of {} connects to nothing", net_name(board, net)),
                    ));
                }
            }
        }
    }
    for (vid, v) in board.vias().filter(|(_, v)| nets.only.is_none_or(|n| n == v.net)) {
        let net = v.net;
        let mut layers = 0usize;
        for l in v.layers.iter() {
            let Some(sh) = board.item_shape(ItemRef::Via(vid), l) else { continue };
            let track = nets.groups.get(&(net, l)).is_some_and(|ids| {
                ids.iter().any(|&t| {
                    let s = board.track(t).seg;
                    sh.intersects(&Shape::circle(s.a, 0)) || sh.intersects(&Shape::circle(s.b, 0))
                })
            });
            let pad = board.query_rect(l, sh.bbox()).any(|it| {
                matches!(it, ItemRef::Pad(_) | ItemRef::Via(_))
                    && it != ItemRef::Via(vid)
                    && board.item_net(it) == Some(net)
                    && board.item_shape(it, l).is_some_and(|o| o.intersects(&sh))
            });
            if track || pad || in_area(net, l, v.position) {
                layers += 1;
            }
        }
        if layers < 2 {
            out.push(warn(
                board,
                ViolationKind::Dangling,
                None,
                ItemRef::Via(vid),
                None,
                v.position,
                layers as f64,
                format!("a via of {} connects on {layers} layer(s)", net_name(board, net)),
            ));
        }
    }
    out
}

/// `PourEdgeWrap` (supply zones) and `PourSliver` (every zone).
fn pours(board: &Board) -> Vec<Violation> {
    pours_where(board, |_| true)
}

/// The pour rules (`PourSliver`, `PourEdgeWrap`) over the zones' copper areas on `layer`
/// whose outline's bounding box meets `rect`: what moving copper inside `rect` can change.
pub fn pours_near(board: &Board, layer: LayerId, rect: Rect) -> Vec<Violation> {
    pours_where(board, |a| a.layer == layer && a.outline.bbox().intersects(&rect))
}

fn pours_where(board: &Board, pick: impl Fn(&crate::board::CopperArea) -> bool) -> Vec<Violation> {
    let areas: Vec<_> = board.copper_areas().into_iter().filter(|a| a.zone.is_some() && pick(a)).collect();
    let found = crate::memo::par_map(&areas, |area| {
        crate::memo::pours(board, area, POUR_EDGE_MARGIN * 4, || {
            pours_of(board, area, &crate::fill::Fill::shared(board, area))
        })
    });
    found.iter().flat_map(|f| f.iter().cloned()).collect()
}

/// The pour rules (`PourSliver`, `PourEdgeWrap`) of one zone's copper area, poured as
/// `fill` (`Fill::of(board, area)`, or the same raster built another way); none for an
/// area that is not a zone's.
pub fn pours_of(board: &Board, area: &crate::board::CopperArea, fill: &crate::fill::Fill) -> Vec<Violation> {
    let mut out = Vec::new();
    pours_scan(board, area, fill, Some(&mut out));
    out
}

/// How many warnings [`pours_of`] gives, without placing them (for judges that compare
/// counts: every warning it gives has a place, so the counts are equal).
pub fn pours_count(board: &Board, area: &crate::board::CopperArea, fill: &crate::fill::Fill) -> usize {
    pours_scan(board, area, fill, None)
}

/// [`pours_of`] into `out`, or only counted when `out` is `None`; the count either way.
fn pours_scan(
    board: &Board,
    area: &crate::board::CopperArea,
    fill: &crate::fill::Fill,
    mut out: Option<&mut Vec<Violation>>,
) -> usize {
    let mut count = 0;
    let Some(zone) = area.zone else { return count };
    let name = net_name(board, area.net).to_owned();
    let zone = board.zone(zone);
    // Zones are not indexed items: name a pad of the net.
    let Some(&pad) = board.net(area.net).pads.first() else { return count };
    let item = ItemRef::Pad(pad);
    // Judged as the EDA tool's refill leaves the pour: pieces under its minimum width
    // vanish there (narrower than `min_thickness` everywhere), and so do islands when
    // it removes them.
    let vanish: HashSet<u32> = zone.min_thickness.map_or_else(HashSet::new, |t| {
        fill.sliver_parts(t / 2).into_iter().filter(|&(_, parts)| parts == 0).map(|(id, _)| id).collect()
    });
    match out.as_deref_mut() {
        Some(out) => {
            for (id, parts, at) in fill.slivers(POUR_MIN_WIDTH / 2) {
                if parts == 0 && vanish.contains(&id) {
                    continue;
                }
                let what = if parts == 0 {
                    format!("a piece of {name}'s pour is narrower than {:.1} mm", POUR_MIN_WIDTH as f64 / 1e6)
                } else {
                    format!("{name}'s pour necks under {:.1} mm ({parts} parts)", POUR_MIN_WIDTH as f64 / 1e6)
                };
                out.push(warn(board, ViolationKind::PourSliver, Some(area.layer), item, None, at, parts as f64, what));
                count += 1;
            }
        }
        None => {
            count += fill
                .sliver_parts(POUR_MIN_WIDTH / 2)
                .into_iter()
                .filter(|&(id, parts)| !(parts == 0 && vanish.contains(&id)))
                .count();
        }
    }
    // Islands: pieces nothing of the net touches (unless the refill removes them).
    let mut reached: HashSet<u32> = HashSet::new();
    for it in board.query_rect(area.layer, area.outline.bbox()) {
        if board.item_net(it) != Some(area.net) {
            continue;
        }
        if let Some(sh) = board.item_shape(it, area.layer) {
            reached.extend(fill.pieces_touching(&sh));
        }
    }
    // Islands the refill removes are gone (neither reported nor judged below).
    let removed: HashSet<u32> = if zone.remove_islands == Some(true) {
        (1..=fill.pieces() as u32).filter(|id| !reached.contains(id)).collect()
    } else {
        HashSet::new()
    };
    let islands: Vec<u32> =
        (1..=fill.pieces() as u32).filter(|id| !reached.contains(id) && !removed.contains(id)).collect();
    match out.as_deref_mut() {
        Some(out) => {
            for at in fill.anchors(&islands).into_iter().flatten() {
                out.push(warn(
                    board,
                    ViolationKind::PourSliver,
                    Some(area.layer),
                    item,
                    None,
                    at,
                    0.0,
                    format!("an island of {name}'s pour touches nothing of its net"),
                ));
                count += 1;
            }
        }
        // Every piece has cells, so an anchor.
        None => count += islands.len(),
    }
    // The board checker's `POUR_EDGE_WRAP`: on every zone but ground's, each refilled
    // piece's outer outline (a closed outline: a point inside it, holes included, is at
    // distance 0) passing within a ground via's radius plus `POUR_EDGE_MARGIN` of its
    // centre, whatever layers the via spans; one per piece and via.
    if board.net(area.net).kind == NetKind::Ground {
        return count;
    }
    let bb = area.outline.bbox().inflate(POUR_EDGE_MARGIN * 4);
    let half = board.rules.limits.min_trace_width / 2;
    let vias: Vec<(crate::ids::ViaId, Point, Coord)> = board
        .vias()
        .filter(|(_, v)| v.net != area.net && board.net(v.net).kind == NetKind::Ground && bb.contains(v.position))
        .map(|(vid, v)| (vid, v.position, via_radius(board, vid)))
        .collect();
    if vias.is_empty() {
        return count;
    }
    // Pieces the refill keeps (as the checker reads the saved fills) of at least its
    // 0.05 mm²; the raster's copper reaches half the minimum width past its cells.
    let keep = |id: u32| {
        fill.size(id) as i128 * (crate::fill::CELL as i128).pow(2) >= POUR_WRAP_MIN_AREA
            && !vanish.contains(&id)
            && !removed.contains(&id)
    };
    let points: Vec<(Point, Coord)> = vias.iter().map(|&(_, p, r)| (p, r + POUR_EDGE_MARGIN + half)).collect();
    for (_, n, edge) in fill.outer_near(&points, 2 * half, &keep) {
        count += 1;
        if let Some(out) = out.as_deref_mut() {
            let (vid, at, r) = vias[n];
            let of = net_name(board, board.via(vid).net);
            out.push(warn(
                board,
                ViolationKind::PourEdgeWrap,
                Some(area.layer),
                ItemRef::Via(vid),
                Some(item),
                at,
                if edge { 0.0 } else { (r + POUR_EDGE_MARGIN) as f64 },
                if edge {
                    format!("{name}'s pour edge wraps around a via of {of}")
                } else {
                    format!("{name}'s pour stands all round a via of {of} (in mid-pour, clear of its edge)")
                },
            ));
        }
    }
    count
}

/// `true` for a `PourEdgeWrap` whose via is at the pour's outer edge, which bends round it.
/// The others stand in mid-pour, `actual` nm or more from that edge: the board checker counts
/// them too, as it reads the fill with its holes slit open to the outline.
pub fn at_pour_edge(v: &Violation) -> bool {
    v.kind == ViolationKind::PourEdgeWrap && v.actual == 0.0
}

/// The outlines of zones of nets other than ground, on any layer (one per distinct
/// outline), with their boxes: where a ground via makes a supply pour's edge wrap round
/// it (`PourEdgeWrap`), as [`wraps_outline`] tests a site against them.
pub fn wrap_outlines(board: &Board) -> Vec<(&crate::geom::Polygon, Rect)> {
    let mut out: Vec<(&crate::geom::Polygon, Rect)> = Vec::new();
    for (_, z) in board.zones() {
        if board.net(z.net).kind != NetKind::Ground && !out.iter().any(|(o, _)| *o == &z.outline) {
            out.push((&z.outline, z.outline.bbox()));
        }
    }
    out
}

/// `true` when a ground via of pad radius `r` at `p` lies inside one of `outlines`
/// ([`wrap_outlines`]) or within `r` plus [`POUR_EDGE_MARGIN`] of one: a pour drawn there
/// wraps round it, or stands round it (the board checker counts both).
pub fn wraps_outline(outlines: &[(&crate::geom::Polygon, Rect)], p: Point, r: Coord) -> bool {
    let reach = r + POUR_EDGE_MARGIN;
    outlines.iter().any(|(o, bb)| {
        bb.inflate(reach).contains(p) && (o.contains(p) || o.edges().any(|e| e.dist_to_point(p) < reach as f64))
    })
}

/// A padstack's pad radius as [`wraps_outline`] takes it (its widest pad).
pub fn padstack_radius(board: &Board, ps: crate::ids::PadstackId) -> Coord {
    board.padstack(ps).shapes.iter().map(|(_, s)| s.bbox().width().max(s.bbox().height()) / 2).max().unwrap_or(0)
}

/// A via's pad radius as the board checker reads it (its widest pad; the drill's radius
/// where it has none).
fn via_radius(board: &Board, vid: crate::ids::ViaId) -> Coord {
    let v = board.via(vid);
    v.shapes
        .iter()
        .map(|(_, s)| s.bbox().width().max(s.bbox().height()) / 2)
        .max()
        .or(v.drill.map(|d| d / 2))
        .unwrap_or(0)
}

/// `PourEdgeAngle`: zone outline and cut-out edges off the octilinear directions. Edges
/// in a run of at least [`ARC_RUN_MIN`] arc-like edges (each turning by a non-zero angle
/// under [`ARC_TURN_MAX_DEG`] to a neighbour, with a sagitta on the arc that turn implies
/// of at most [`ARC_SAGITTA_MAX`]) flatten a rounded outline and are not judged, nor are
/// slivers shorter than [`POUR_EDGE_MIN`]. An edge a net's zones share on several layers
/// (one zone drawn on many layers) is reported once, naming its layers. Zones are not
/// indexed items, so a warning names a pad of the zone's net (as `PourEdgeWrap` does);
/// zones of a net without pads are skipped.
/// An off-grid zone edge: net, a pad of it, the edge's ends, the ring kind and its layers.
type EdgeHit<'a> = (NetId, PadId, Point, Point, &'a str, Vec<LayerId>);

pub fn pour_edge_angles(board: &Board) -> Vec<Violation> {
    // (net, edge, ring kind) → index in `found`, so an edge on several layers is one item.
    let mut index: HashMap<(NetId, Point, Point, &str), usize> = HashMap::new();
    let mut found: Vec<EdgeHit<'_>> = Vec::new();
    for (_, zone) in board.zones() {
        let Some(&pad) = board.net(zone.net).pads.first() else { continue };
        let rings = std::iter::once((&zone.outline, "outline")).chain(zone.holes.iter().map(|h| (h, "cut-out")));
        for (poly, what) in rings {
            for (a, b) in off_grid_edges(poly.points()) {
                if crate::geom::Segment::new(a, b).length() < POUR_EDGE_MIN as f64 {
                    continue;
                }
                let (a, b) = if (a.x, a.y) <= (b.x, b.y) { (a, b) } else { (b, a) };
                match index.get(&(zone.net, a, b, what)) {
                    Some(&k) => {
                        if !found[k].5.contains(&zone.layer) {
                            found[k].5.push(zone.layer);
                        }
                    }
                    None => {
                        index.insert((zone.net, a, b, what), found.len());
                        found.push((zone.net, pad, a, b, what, vec![zone.layer]));
                    }
                }
            }
        }
    }
    found
        .into_iter()
        .map(|(net, pad, a, b, what, layers)| {
            let off = off_grid_deg(b - a);
            let names: Vec<&str> = layers.iter().map(|&l| board.stackup().layer(l).name.as_str()).collect();
            warn(
                board,
                ViolationKind::PourEdgeAngle,
                Some(layers[0]),
                ItemRef::Pad(pad),
                None,
                a.midpoint(b),
                off,
                format!(
                    "a {:.3} mm {what} edge of {}'s zone{} is {off:.1}° off 0/45/90°",
                    crate::geom::Segment::new(a, b).length() / 1e6,
                    net_name(board, net),
                    if names.len() > 1 { format!(" (also on {})", names[1..].join(", ")) } else { String::new() }
                ),
            )
        })
        .collect()
}

/// Edges of the closed ring `pts` off the octilinear directions by more than
/// [`ANGLE_TOLERANCE_DEG`], outside arc runs (see [`pour_edge_angles`]).
fn off_grid_edges(pts: &[Point]) -> Vec<(Point, Point)> {
    let mut v: Vec<Point> = pts.to_vec();
    v.dedup();
    while v.len() > 1 && v.first() == v.last() {
        v.pop();
    }
    let n = v.len();
    if n < 3 {
        return Vec::new();
    }
    let edge = |i: usize| (v[i % n], v[(i + 1) % n]);
    let dir = |i: usize| {
        let (a, b) = edge(i);
        b - a
    };
    // The turn (degrees) between edges `i` and `i + 1` when it is gentle and non-zero.
    let gentle = |i: usize| {
        let (u, w) = (dir(i), dir(i + 1));
        let turn = angle_deg(u, w);
        (u.cross(w) != 0 && turn < ARC_TURN_MAX_DEG).then_some(turn)
    };
    // Edge `i` is a chord of the arc its turn to a neighbour implies, with a sagitta of
    // `chord / 2 · tan(turn / 4)` on it.
    let arc_like: Vec<bool> = (0..n)
        .map(|i| {
            let (a, b) = edge(i);
            let chord = crate::geom::Segment::new(a, b).length();
            [gentle(i + n - 1), gentle(i)]
                .into_iter()
                .flatten()
                .any(|turn| chord / 2.0 * (turn / 4.0).to_radians().tan() <= ARC_SAGITTA_MAX as f64)
        })
        .collect();
    let mut exempt = vec![false; n];
    if arc_like.iter().all(|&x| x) {
        exempt.fill(true);
    } else {
        // Walk runs starting just after a non-arc edge, so a run wrapping the ring's
        // start is counted whole.
        let start = (0..n).find(|&i| !arc_like[i]).unwrap_or(0) + 1;
        let mut k = 0;
        while k < n {
            let i = (start + k) % n;
            if !arc_like[i] {
                k += 1;
                continue;
            }
            let mut len = 0;
            while k + len < n && arc_like[(start + k + len) % n] {
                len += 1;
            }
            if len >= ARC_RUN_MIN {
                for j in 0..len {
                    exempt[(start + k + j) % n] = true;
                }
            }
            k += len;
        }
    }
    (0..n).filter(|&i| !exempt[i] && off_grid_deg(dir(i)) > ANGLE_TOLERANCE_DEG).map(edge).collect()
}

/// Track ends closer than this are one node of a net's track graph (the board checker's
/// 1 µm rounding).
const NODE_GRID: Coord = 1_000;
/// An end within this of another track's inside splits it there (a tee is a join).
const TEE_SNAP: f64 = 10_000.0;
/// Copper touches when the centre lines are closer than the half widths by this much.
const TOUCH_SLACK: f64 = 100.0;
/// Two tracks leaving a shared end less than this apart fold back over each other (deg).
pub const FOLD_BACK_DEG: f64 = 30.0;
/// Touching copper whose on-layer route is longer than this (or [`MERGE_TOUCHES`]
/// touch distances) is a second copy, not a join.
pub const MERGE_MIN_PATH: Coord = 600_000;
/// Multiple of the touch distance an on-layer route between touching tracks may take.
pub const MERGE_TOUCHES: f64 = 4.0;
/// Step at which touching copper is sampled along a track.
const TOUCH_STEP: f64 = 50_000.0;

/// How a net's copper overlaps itself (`SelfOverlap`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum OverlapKind {
    /// Two tracks with the same two ends.
    Duplicate,
    /// A track with both ends on one point.
    ZeroLength,
    /// Two tracks leaving one shared end less than [`FOLD_BACK_DEG`] apart.
    FoldBack,
    /// Two tracks whose copper touches where the on-layer route between them is long or
    /// missing: a second copy of a run, a branch lying on another.
    Merge,
}

impl OverlapKind {
    /// The board checker's name.
    pub fn name(self) -> &'static str {
        match self {
            OverlapKind::Duplicate => "duplicate",
            OverlapKind::ZeroLength => "zero-length",
            OverlapKind::FoldBack => "fold-back",
            OverlapKind::Merge => "merge",
        }
    }
}

/// One place a net's tracks on a layer overlap each other other than at a join.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SelfOverlap {
    pub kind: OverlapKind,
    pub at: Point,
    pub a: TrackId,
    /// The other track (`a` again for a zero-length track).
    pub b: TrackId,
}

/// A node of a net's track graph: a point on the [`NODE_GRID`].
type Node = (Coord, Coord);

fn node_key(p: Point) -> Node {
    let r = |v: Coord| (v as f64 / NODE_GRID as f64).round() as Coord;
    (r(p.x), r(p.y))
}

/// Closest points between two segments (approximate).
fn closest_points(s: &crate::geom::Segment, t: &crate::geom::Segment) -> (Point, Point) {
    let rp = |(x, y): (f64, f64)| Point::new(x.round() as Coord, y.round() as Coord);
    if s.intersects(t) && s.vector().cross(t.vector()) != 0 {
        let (u, v) = (s.vector(), t.vector());
        let k = (t.a - s.a).cross(v) as f64 / u.cross(v) as f64;
        let p = rp((s.a.x as f64 + u.x as f64 * k, s.a.y as f64 + u.y as f64 * k));
        return (p, p);
    }
    let cands = [
        (t.a, rp(s.closest_point_f64(t.a))),
        (t.b, rp(s.closest_point_f64(t.b))),
        (rp(t.closest_point_f64(s.a)), s.a),
        (rp(t.closest_point_f64(s.b)), s.b),
    ];
    let (q, p) = cands.into_iter().min_by(|x, y| x.0.dist(x.1).total_cmp(&y.0.dist(y.1))).unwrap();
    (p, q)
}

/// Places where the tracks `ids` (one net, one layer) overlap each other other than at
/// an ordinary join: the board checker's `TRACK_SELF_OVERLAP` (`self_overlaps`). Tracks
/// are split at tees first (a tee is a join); touches inside a pad or via of the net
/// are its copper, not the tracks'.
pub fn self_overlaps_of(board: &Board, net: NetId, layer: LayerId, ids: &[TrackId]) -> Vec<SelfOverlap> {
    use crate::geom::Segment;
    let segs: Vec<(Segment, Coord)> = ids.iter().map(|&t| (board.track(t).seg, board.track(t).width)).collect();
    let short = |s: &Segment| s.length() <= NODE_GRID as f64;
    let ends: Vec<Point> = segs.iter().flat_map(|(s, _)| [s.a, s.b]).collect();
    // Each track's nodes in order along it, split where an end lies on its inside.
    let nodes: Vec<Vec<Node>> = segs
        .iter()
        .map(|(s, _)| {
            let mut pts = vec![(0.0, s.a)];
            if !short(s) {
                let (len2, v) = (s.len2() as f64, s.vector());
                let bb = s.bbox().inflate(TEE_SNAP as Coord + 1);
                for &p in ends.iter().filter(|&&p| bb.contains(p)) {
                    let u = (p - s.a).dot(v) as f64 / len2;
                    if u > 1e-3 && u < 1.0 - 1e-3 && s.dist_to_point(p) < TEE_SNAP {
                        pts.push((u, p));
                    }
                }
            }
            pts.push((1.0, s.b));
            pts.sort_by(|x, y| x.0.total_cmp(&y.0));
            pts.into_iter().map(|(_, p)| node_key(p)).collect()
        })
        .collect();
    let mut adj: HashMap<Node, Vec<(Node, f64)>> = HashMap::new();
    for ks in &nodes {
        for w in ks.windows(2) {
            let l = (((w[0].0 - w[1].0) as f64).hypot((w[0].1 - w[1].1) as f64)) * NODE_GRID as f64;
            adj.entry(w[0]).or_default().push((w[1], l));
            adj.entry(w[1]).or_default().push((w[0], l));
        }
    }
    // Shortest on-layer route from any node of `src` to any of `dst`, if within `cap`.
    let path_within = |src: &[Node], dst: &HashSet<Node>, cap: f64| -> bool {
        use std::cmp::Reverse;
        use std::collections::BinaryHeap;
        let mut best: HashMap<Node, f64> = HashMap::new();
        let mut heap = BinaryHeap::new();
        for &s in src {
            best.insert(s, 0.0);
            heap.push((Reverse(0u64), s));
        }
        while let Some((Reverse(d), u)) = heap.pop() {
            let d = f64::from_bits(d);
            if dst.contains(&u) {
                return d <= cap;
            }
            if d > cap || best.get(&u).is_some_and(|&b| b < d) {
                continue;
            }
            for &(v, l) in adj.get(&u).map(Vec::as_slice).unwrap_or(&[]) {
                let nd = d + l;
                if nd < best.get(&v).copied().unwrap_or(f64::INFINITY) {
                    best.insert(v, nd);
                    // Non-negative floats order like their bits.
                    heap.push((Reverse(nd.to_bits()), v));
                }
            }
        }
        false
    };
    let anchored = |p: Point| {
        board.query_rect(layer, Rect::from_center(p, 2 * NODE_GRID, 2 * NODE_GRID)).any(|it| {
            matches!(it, ItemRef::Pad(_) | ItemRef::Via(_))
                && board.item_net(it) == Some(net)
                && board.item_shape(it, layer).is_some_and(|sh| sh.intersects(&Shape::circle(p, NODE_GRID)))
        })
    };
    let mut out = Vec::new();
    for (i, (s, _)) in segs.iter().enumerate() {
        if short(s) {
            out.push(SelfOverlap { kind: OverlapKind::ZeroLength, at: s.a, a: ids[i], b: ids[i] });
        }
    }
    for i in 0..segs.len() {
        let (s, ws) = segs[i];
        if short(&s) {
            continue;
        }
        for j in i + 1..segs.len() {
            let (t, wt) = segs[j];
            if short(&t) {
                continue;
            }
            let touch = (ws + wt) as f64 / 2.0;
            if !s.bbox().inflate(touch as Coord + 1).intersects(&t.bbox()) {
                continue;
            }
            if s.dist_to_segment(&t) >= touch - TOUCH_SLACK {
                continue;
            }
            let (ka, kb) = ([node_key(s.a), node_key(s.b)], [node_key(t.a), node_key(t.b)]);
            let ea: HashSet<_> = ka.into_iter().collect();
            let eb: HashSet<_> = kb.into_iter().collect();
            if ea == eb {
                let at = s.a.midpoint(s.b);
                out.push(SelfOverlap { kind: OverlapKind::Duplicate, at, a: ids[i], b: ids[j] });
                continue;
            }
            if let Some(&c) = ea.intersection(&eb).next() {
                let far = |x: &Segment| if node_key(x.a) == c { (x.a, x.b) } else { (x.b, x.a) };
                let ((cs, u), (_, v)) = (far(&s), far(&t));
                if angle_deg(u - cs, v - cs) < FOLD_BACK_DEG {
                    out.push(SelfOverlap { kind: OverlapKind::FoldBack, at: cs, a: ids[i], b: ids[j] });
                }
                continue;
            }
            let ni: HashSet<_> = nodes[i].iter().copied().collect();
            let nj: HashSet<_> = nodes[j].iter().copied().collect();
            if !ni.is_disjoint(&nj) {
                continue;
            }
            // Where the copper touches, sampled along both tracks; off the net's pads
            // and vias.
            let (p, q) = closest_points(&s, &t);
            let mut pts = vec![p, q];
            for (x, o) in [(&s, &t), (&t, &s)] {
                let n = ((x.length() / TOUCH_STEP).ceil() as usize).max(2);
                let v = x.vector();
                for k in 0..=n {
                    let f = k as f64 / n as f64;
                    let sp = Point::new(
                        x.a.x + (v.x as f64 * f).round() as Coord,
                        x.a.y + (v.y as f64 * f).round() as Coord,
                    );
                    if o.dist_to_point(sp) < touch - TOUCH_SLACK {
                        pts.push(sp);
                    }
                }
            }
            pts.retain(|&x| !anchored(x));
            if pts.is_empty() {
                continue;
            }
            let at = pts[pts.len() / 2];
            let cap = (MERGE_TOUCHES * touch).max(MERGE_MIN_PATH as f64);
            if !path_within(&nodes[i], &nj, cap) {
                out.push(SelfOverlap { kind: OverlapKind::Merge, at, a: ids[i], b: ids[j] });
            }
        }
    }
    out
}

/// `SelfOverlap`: a net's tracks on one layer overlapping each other other than at a
/// join (the board checker's `TRACK_SELF_OVERLAP`, an error there): duplicates,
/// zero-length tracks, fold-backs and merges ([`self_overlaps_of`]); one warning each.
pub fn self_overlaps(board: &Board) -> Vec<Violation> {
    let nets = NetTracks::new(board);
    self_overlap_warnings(board, &nets)
}

fn self_overlap_warnings(board: &Board, nets: &NetTracks) -> Vec<Violation> {
    let mut out = Vec::new();
    for (&(net, layer), ids) in &nets.groups {
        for o in self_overlaps_of(board, net, layer, ids) {
            out.push(warn(
                board,
                ViolationKind::SelfOverlap,
                Some(layer),
                ItemRef::Track(o.a),
                (o.a != o.b).then_some(ItemRef::Track(o.b)),
                o.at,
                0.0,
                format!(
                    "tracks of {} overlap ({}, {:.3} / {:.3} mm wide)",
                    net_name(board, net),
                    o.kind.name(),
                    board.track(o.a).width as f64 / 1e6,
                    board.track(o.b).width as f64 / 1e6
                ),
            ));
        }
    }
    out
}

/// Smallest angle between split directions under which a split is acute (`StrictTee`).
pub const STRICT_SPLIT_DEG: f64 = 45.0;

/// `StrictTee` (see the module notes): the strict tee rule over the whole board.
pub fn strict_tees(board: &Board) -> Vec<Violation> {
    strict_tees_of(board, &NetTracks::new(board))
}

/// `StrictTee` over one net's copper only.
pub fn net_strict_tees(board: &Board, net: NetId) -> Vec<Violation> {
    strict_tees_of(board, &NetTracks::of(board, Some(net)))
}

/// A supply net as the board checker's tee rule sees one: a supply net kind, a class
/// named like power, or a base name (after the last `/` of a hierarchical name) of a
/// rail: `+…`, `V` and a digit, or holding `VCC`, `VDD`, `VBUS`, `VIN` or `VSYS`.
pub fn strict_power(board: &Board, net: NetId) -> bool {
    let n = board.net(net);
    if n.kind.is_supply() {
        return true;
    }
    let class = board.rules.class(n.class).name.to_ascii_uppercase();
    if class.contains("POWER") || class.contains("PWR") {
        return true;
    }
    let name = n.name.to_ascii_uppercase();
    let base = name.rsplit('/').next().unwrap_or(&name);
    let b = base.as_bytes();
    base.starts_with('+')
        || (b.first() == Some(&b'V') && b.get(1).is_some_and(u8::is_ascii_digit))
        || ["VCC", "VDD", "VBUS", "VIN", "VSYS"].iter().any(|k| base.contains(k))
        || NetKind::classify(base).is_supply()
}

/// Track ends of `ids` inside `shape` (both ends of a track lying wholly inside count).
fn ends_inside(board: &Board, ids: &[TrackId], shape: &Shape) -> usize {
    let bb = shape.bbox();
    ids.iter()
        .flat_map(|&t| {
            let s = board.track(t).seg;
            if s.a == s.b { vec![] } else { vec![s.a, s.b] }
        })
        .filter(|&p| bb.contains(p) && shape.intersects(&Shape::circle(p, 0)))
        .count()
}

fn strict_tees_of(board: &Board, nets: &NetTracks) -> Vec<Violation> {
    let mut out = Vec::new();
    for (&(net, layer), ids) in &nets.groups {
        let mut ends: BTreeMap<(Coord, Coord), usize> = BTreeMap::new();
        for &t in ids {
            let s = board.track(t).seg;
            if s.a != s.b {
                *ends.entry((s.a.x, s.a.y)).or_default() += 1;
                *ends.entry((s.b.x, s.b.y)).or_default() += 1;
            }
        }
        for (&(x, y), &n) in &ends {
            let p = Point::new(x, y);
            let mid = ids.iter().filter(|&&t| inside(&board.track(t).seg, p)).count();
            let k = n + 2 * mid;
            if k < 3 {
                continue;
            }
            let r = rays(board, ids, p);
            if covered(board, net, layer, p).is_none() {
                out.push(warn(
                    board,
                    ViolationKind::StrictTee,
                    Some(layer),
                    ItemRef::Track(r[0].0),
                    r.get(1).map(|x| ItemRef::Track(x.0)),
                    p,
                    k as f64,
                    format!("tee: {} meets {k} ways off its pads and vias", net_name(board, net)),
                ));
            }
            let mut deg: Vec<f64> = r.iter().map(|(_, v)| (v.y as f64).atan2(v.x as f64).to_degrees()).collect();
            deg.sort_by(f64::total_cmp);
            let gap = (0..deg.len())
                .map(|i| (deg[(i + 1) % deg.len()] - deg[i]).rem_euclid(360.0))
                .fold(f64::INFINITY, f64::min);
            if deg.len() >= 3 && gap < STRICT_SPLIT_DEG - 1e-6 {
                out.push(warn(
                    board,
                    ViolationKind::StrictTee,
                    Some(layer),
                    ItemRef::Track(r[0].0),
                    r.get(1).map(|x| ItemRef::Track(x.0)),
                    p,
                    gap,
                    format!("acute split: {} splits {} ways, two {gap:.0}° apart", net_name(board, net), deg.len()),
                ));
            }
        }
    }
    // Anchor branches: a signal net is a daisy chain, each pad and via entered and left once.
    let judged = |net: NetId| nets.only.is_none_or(|o| o == net) && !strict_power(board, net);
    for (vid, v) in board.vias() {
        if !judged(v.net) {
            continue;
        }
        let mut n = 0;
        for l in v.layers.iter() {
            let (Some(shape), Some(ids)) = (board.item_shape(ItemRef::Via(vid), l), nets.groups.get(&(v.net, l)))
            else {
                continue;
            };
            n += ends_inside(board, ids, &shape);
        }
        if n >= 3 {
            out.push(warn(
                board,
                ViolationKind::StrictTee,
                None,
                ItemRef::Via(vid),
                None,
                v.position,
                n as f64,
                format!("anchor: {} branches {n} ways at a via", net_name(board, v.net)),
            ));
        }
    }
    for (pid, pad) in board.pads() {
        let Some(net) = pad.net.filter(|&n| judged(n)) else { continue };
        let mut n = 0;
        let mut vias: HashSet<crate::ids::ViaId> = HashSet::new();
        for (l, _) in &pad.shapes {
            let Some(shape) = board.item_shape(ItemRef::Pad(pid), *l) else { continue };
            if let Some(ids) = nets.groups.get(&(net, *l)) {
                n += ends_inside(board, ids, &shape);
            }
            for it in board.query_rect(*l, shape.bbox()) {
                if let ItemRef::Via(vid) = it
                    && board.via(vid).net == net
                    && shape.intersects(&Shape::circle(board.via(vid).position, 0))
                {
                    vias.insert(vid);
                }
            }
        }
        n += vias.len();
        if n >= 3 {
            out.push(warn(
                board,
                ViolationKind::StrictTee,
                None,
                ItemRef::Pad(pid),
                None,
                pad.position,
                n as f64,
                format!("anchor: {} branches {n} ways at pad {}", net_name(board, net), board.pad_label(pid)),
            ));
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::board::{CopperArea, FixedState};
    use crate::geom::Polygon;
    use crate::layer::Stackup;
    use crate::rules::{LayerRule, NetClass, Rules};
    use crate::units::{MM, UM};

    fn board() -> (Board, NetId) {
        let rules = Rules::new(NetClass::new("DEFAULT", LayerRule::new(100 * UM, 100 * UM)));
        let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(20 * MM, 20 * MM)));
        let mut b = Board::new("layout", Stackup::kicad_signal(2), rules, outline);
        let n = b.add_net("SIG", None).unwrap();
        (b, n)
    }

    fn pt(x: f64, y: f64) -> Point {
        Point::new((x * MM as f64) as Coord, (y * MM as f64) as Coord)
    }

    /// Counts of each kind for a net drawn as the given polylines on layer 0.
    fn count(lines: &[&[(f64, f64)]], kind: ViolationKind) -> usize {
        let (mut b, n) = board();
        for line in lines {
            for w in line.windows(2) {
                b.add_track(n, LayerId(0), pt(w[0].0, w[0].1), pt(w[1].0, w[1].1), 100 * UM, FixedState::Unfixed)
                    .unwrap();
            }
        }
        layout_rules(&b).iter().filter(|v| v.kind == kind).count()
    }

    /// A route ending on a via's centre may not turn inside the via's pad on a signal net
    /// (its short piece would put a third track end on the via); a supply net may.
    #[test]
    fn routes_do_not_turn_inside_a_via() {
        let (mut b, n) = board();
        let all = b.stackup().all();
        let ps =
            b.add_padstack(crate::board::Padstack::through("v", all, Shape::circle(Point::ORIGIN, 225 * UM), 200 * UM));
        b.add_via(n, pt(6.0, 6.0), ps, None, FixedState::Unfixed).unwrap();
        let into = [pt(2.0, 2.2), pt(5.8, 6.0), pt(6.0, 6.0)];
        let outside = [pt(2.0, 2.2), pt(2.2, 2.2), pt(6.0, 6.0)];
        assert!(turns_in_via(&b, n, LayerId(0), &into));
        assert!(!route_legal(&b, n, LayerId(0), 100 * UM, &[], &into));
        assert!(!turns_in_via(&b, n, LayerId(0), &outside));
        assert!(route_legal(&b, n, LayerId(0), 100 * UM, &[], &outside));
        let vcc = b.add_net("VCC", None).unwrap();
        b.add_via(vcc, pt(12.0, 6.0), ps, None, FixedState::Unfixed).unwrap();
        let into_vcc = [pt(8.0, 2.2), pt(11.8, 6.0), pt(12.0, 6.0)];
        assert!(!turns_in_via(&b, vcc, LayerId(0), &into_vcc), "a supply may branch at its vias");
    }

    #[test]
    fn track_shapes() {
        use ViolationKind::*;
        let cross: &[&[(f64, f64)]] = &[&[(1.0, 1.0), (5.0, 5.0)], &[(1.0, 5.0), (5.0, 1.0)]];
        assert_eq!(count(cross, SelfCrossing), 1);
        let square: &[&[(f64, f64)]] = &[&[(1.0, 1.0), (5.0, 1.0), (5.0, 5.0)]];
        assert_eq!(count(square, Corner90), 1);
        assert_eq!(count(square, ExtraBends), 1, "8 mm for a 5.66 mm diagonal");
        let chamfer: &[&[(f64, f64)]] = &[&[(1.0, 1.0), (4.0, 1.0), (5.0, 2.0), (5.0, 5.0)]];
        assert_eq!(count(chamfer, Corner90), 0);
        let jog: &[&[(f64, f64)]] = &[&[(1.0, 1.0), (4.0, 1.0), (5.0, 2.0)]];
        assert_eq!(count(jog, ExtraBends), 0, "one 45° bend to an offset end");
        let hairpin: &[&[(f64, f64)]] = &[&[(1.0, 1.0), (3.0, 1.0), (3.0, 2.0), (1.0, 2.0)]];
        assert_eq!(count(hairpin, Hairpin), 1);
        let tee: &[&[(f64, f64)]] = &[&[(1.0, 1.0), (5.0, 1.0)], &[(3.0, 1.0), (3.0, 4.0)]];
        assert_eq!(count(tee, MidTrackTee), 1);
        assert_eq!(count(tee, BranchOffPad), 1);
        let doubled: &[&[(f64, f64)]] = &[&[(1.0, 1.0), (4.0, 1.0)], &[(3.0, 1.0), (6.0, 1.0)]];
        assert_eq!(count(doubled, DuplicateSegment), 1);
        let tilted: &[&[(f64, f64)]] = &[&[(1.0, 1.0), (6.0, 1.3)], &[(1.0, 5.0), (3.0, 9.0)]];
        assert_eq!(count(tilted, AngleDrift), 1, "3.4° off the axis");
        assert_eq!(count(tilted, AngleGrid), 1, "63° is 18° off the diagonal");
        let straight: &[&[(f64, f64)]] = &[&[(1.0, 1.0), (3.0, 1.0), (6.0, 1.0)]];
        for k in [SelfCrossing, Corner90, ExtraBends, Hairpin, MidTrackTee, DuplicateSegment, BranchOffPad, AngleGrid] {
            assert_eq!(count(straight, k), 0, "{k:?}");
        }
        assert_eq!(count(straight, Dangling), 2, "both ends lead nowhere");
    }

    /// `ViaBudget` follows the board checker's `SIGNAL_VIA_BUDGET`: all the net's vias
    /// against two plus one per pad past the second; supplies are exempt.
    #[test]
    fn via_budget_is_two_plus_one_per_pad_past_the_second() {
        use crate::board::{Footprint, FootprintPin, NetKind, Padstack, Placement};
        let warned = |pads: usize, vias: usize, kind: NetKind| {
            let (mut b, n) = board();
            b.set_net_kind(n, kind);
            let smd = b.add_padstack(Padstack::smd("P", LayerId(0), Shape::circle(Point::ORIGIN, 200 * UM)));
            let fp = b.add_footprint(Footprint {
                name: "P".into(),
                pins: vec![FootprintPin { name: "1".into(), padstack: smd, offset: Point::ORIGIN, rotation_mdeg: 0 }],
                courtyard: None,
            });
            for k in 0..pads {
                let r = format!("J{k}");
                b.place_component(&r, fp, Placement::front(pt(2.0 + 2.0 * k as f64, 2.0), 0)).unwrap();
                let pad = b.pad_by_pin(&r, "1").unwrap();
                b.connect_pad(pad, n).unwrap();
            }
            let all = b.stackup().all();
            let ps = b.add_padstack(Padstack::through("V", all, Shape::circle(Point::ORIGIN, 150 * UM), 150 * UM));
            for k in 0..vias {
                b.add_via(n, pt(2.0 + 2.0 * k as f64, 10.0), ps, None, FixedState::Unfixed).unwrap();
            }
            assert_eq!(via_budget(&b, n), (!kind.is_supply()).then_some(pads.max(2)));
            layout_rules(&b).iter().filter(|v| v.kind == ViolationKind::ViaBudget).count()
        };
        assert_eq!(warned(2, 2, NetKind::Signal), 0);
        assert_eq!(warned(2, 3, NetKind::Signal), 1);
        assert_eq!(warned(3, 3, NetKind::Signal), 0);
        assert_eq!(warned(3, 4, NetKind::Signal), 1, "the old per-link rule allowed 4");
        assert_eq!(warned(6, 7, NetKind::Signal), 1);
        assert_eq!(warned(1, 3, NetKind::Signal), 1);
        assert_eq!(warned(3, 12, NetKind::Power), 0);
        // Rail names the net kind does not catch are exempt too, as in the checker.
        let (mut b, sig) = board();
        for name in ["/power/VIN_JACK", "/power_5v/VCC5V0_BUCK", "+5V_USB", "V1P8_X", "/vdd_cpu/EN"] {
            let v = b.add_net(name, None).unwrap();
            assert_eq!(via_budget(&b, v), None, "{name}");
        }
        assert_eq!(via_budget(&b, sig), Some(2));
    }

    #[test]
    fn pour_slivers_and_necks() {
        let (b, n) = board();
        let poly = |pts: &[(f64, f64)]| Polygon::new(pts.iter().map(|&(x, y)| pt(x, y)).collect());
        let area = |outline| CopperArea { zone: None, net: n, layer: LayerId(0), outline, holes: vec![], piece: None };
        // Two 3 mm squares joined by a 0.3 mm neck.
        let dumbbell = poly(&[
            (1.0, 1.0),
            (4.0, 1.0),
            (4.0, 2.35),
            (7.0, 2.35),
            (7.0, 1.0),
            (10.0, 1.0),
            (10.0, 4.0),
            (7.0, 4.0),
            (7.0, 2.65),
            (4.0, 2.65),
            (4.0, 4.0),
            (1.0, 4.0),
        ]);
        let f = crate::fill::Fill::of(&b, &area(dumbbell));
        let s = f.slivers(POUR_MIN_WIDTH / 2);
        assert_eq!(s.len(), 1, "{s:?}");
        assert_eq!(s[0].1, 2);
        assert!(s[0].2.x > pt(3.5, 0.0).x && s[0].2.x < pt(7.5, 0.0).x, "{:?}", s[0].2);
        // A 0.3 mm strip on its own vanishes; a 1 mm one is fine.
        let strip =
            |w: f64| crate::fill::Fill::of(&b, &area(poly(&[(1.0, 1.0), (9.0, 1.0), (9.0, 1.0 + w), (1.0, 1.0 + w)])));
        assert_eq!(strip(0.3).slivers(POUR_MIN_WIDTH / 2).first().map(|s| s.1), Some(0));
        assert!(strip(1.0).slivers(POUR_MIN_WIDTH / 2).is_empty());
    }

    /// A pour is judged as the EDA tool's refill leaves it: a piece under the zone's
    /// `min_thickness` vanishes, and islands go when the zone removes them.
    #[test]
    fn pour_checks_follow_the_zone_fill_settings() {
        let slivers = |min_thickness: Option<f64>, remove_islands: Option<bool>| {
            let (mut b, n) = board();
            // A pad of the net far from the pour (warnings name one).
            use crate::board::{Footprint, FootprintPin, Padstack, Placement};
            let smd = b.add_padstack(Padstack::smd("P", LayerId(0), Shape::circle(Point::ORIGIN, 200 * UM)));
            let fp = b.add_footprint(Footprint {
                name: "P".into(),
                pins: vec![FootprintPin { name: "1".into(), padstack: smd, offset: Point::ORIGIN, rotation_mdeg: 0 }],
                courtyard: None,
            });
            b.place_component("J1", fp, Placement::front(pt(15.0, 15.0), 0)).unwrap();
            let pad = b.pad_by_pin("J1", "1").unwrap();
            b.connect_pad(pad, n).unwrap();
            // A 0.3 mm strip touching nothing of its net: a sliver and an island.
            let outline = Polygon::new(vec![pt(1.0, 1.0), pt(9.0, 1.0), pt(9.0, 1.3), pt(1.0, 1.3)]);
            b.add_zone(crate::board::Zone {
                name: None,
                net: n,
                layer: LayerId(0),
                outline,
                priority: 0,
                holes: vec![],
                thermal: None,
                hatched: false,
                clearance: None,
                min_thickness: min_thickness.map(|t| (t * 1e6) as Coord),
                remove_islands,
            })
            .unwrap();
            counted_as_reported(&b);
            pours(&b).iter().filter(|v| v.kind == ViolationKind::PourSliver).count()
        };
        assert_eq!(slivers(None, None), 2, "settings unknown: sliver and island");
        assert_eq!(slivers(Some(0.35), Some(true)), 0, "the refill drops both");
        assert_eq!(slivers(Some(0.2), Some(true)), 1, "kept by the refill, under 0.4 mm");
        assert_eq!(slivers(Some(0.2), Some(false)), 2, "islands kept");
    }

    /// `pours_count` counts what `pours_of` reports, zone by zone.
    fn counted_as_reported(b: &Board) {
        for area in b.copper_areas() {
            let fill = crate::fill::Fill::of(b, &area);
            assert_eq!(pours_count(b, &area, &fill), pours_of(b, &area, &fill).len());
        }
    }

    /// `PourEdgeWrap` mirrors the board checker: a ground via within its radius plus
    /// 0.45 mm of a supply pour piece's outer outline, or inside it (a closed outline is at
    /// distance 0 there, holes included), counts once per piece; signal vias, vias far
    /// outside and ground zones do not.
    #[test]
    fn pour_edge_wrap_counts_ground_vias_by_the_pieces_outer_outline() {
        let (mut b, sig) = board();
        let vcc = b.add_net("VCC", None).unwrap();
        let gnd = b.add_net("GND", None).unwrap();
        use crate::board::{Footprint, FootprintPin, Padstack, Placement};
        let smd = b.add_padstack(Padstack::smd("P", LayerId(0), Shape::circle(Point::ORIGIN, 200 * UM)));
        let fp = b.add_footprint(Footprint {
            name: "P".into(),
            pins: vec![FootprintPin { name: "1".into(), padstack: smd, offset: Point::ORIGIN, rotation_mdeg: 0 }],
            courtyard: None,
        });
        for (r, at, net) in [("J1", pt(5.0, 3.0), vcc), ("J2", pt(15.0, 3.0), gnd)] {
            b.place_component(r, fp, Placement::front(at, 0)).unwrap();
            let pad = b.pad_by_pin(r, "1").unwrap();
            b.connect_pad(pad, net).unwrap();
        }
        let zone = |net, x0: f64, x1: f64| crate::board::Zone {
            name: None,
            net,
            layer: LayerId(0),
            outline: Polygon::new(vec![pt(x0, 1.0), pt(x1, 1.0), pt(x1, 9.0), pt(x0, 9.0)]),
            priority: 0,
            holes: vec![],
            thermal: None,
            hatched: false,
            clearance: None,
            min_thickness: None,
            remove_islands: Some(true),
        };
        b.add_zone(zone(vcc, 1.0, 9.0)).unwrap();
        b.add_zone(zone(gnd, 11.0, 19.0)).unwrap();
        let all = b.stackup().all();
        let ps = b.add_padstack(Padstack::through("V", all, Shape::circle(Point::ORIGIN, 150 * UM), 150 * UM));
        // Beside the outline (outside it), deep inside the pour, far outside it.
        b.add_via(gnd, pt(9.4, 5.0), ps, None, FixedState::Unfixed).unwrap();
        b.add_via(gnd, pt(5.0, 6.0), ps, None, FixedState::Unfixed).unwrap();
        b.add_via(gnd, pt(10.3, 7.0), ps, None, FixedState::Unfixed).unwrap();
        // A signal via (reported by the checker, never gated) and one in the ground pour.
        b.add_via(sig, pt(8.6, 3.0), ps, None, FixedState::Unfixed).unwrap();
        b.add_via(sig, pt(11.2, 5.0), ps, None, FixedState::Unfixed).unwrap();
        let mut wraps: Vec<_> =
            pours(&b).into_iter().filter(|v| v.kind == ViolationKind::PourEdgeWrap).map(|v| v.location).collect();
        wraps.sort_by_key(|p| (p.x, p.y));
        assert_eq!(wraps, vec![pt(5.0, 6.0), pt(9.4, 5.0)]);
        counted_as_reported(&b);
    }
    /// `PourEdgeAngle` over a zone with `outline` and `holes` (mm), on a net with a pad.
    fn pour_edge_angle_count(outline: &[(f64, f64)], holes: &[&[(f64, f64)]]) -> usize {
        let (mut b, n) = board();
        use crate::board::{Footprint, FootprintPin, Padstack, Placement};
        let smd = b.add_padstack(Padstack::smd("P", LayerId(0), Shape::circle(Point::ORIGIN, 200 * UM)));
        let fp = b.add_footprint(Footprint {
            name: "P".into(),
            pins: vec![FootprintPin { name: "1".into(), padstack: smd, offset: Point::ORIGIN, rotation_mdeg: 0 }],
            courtyard: None,
        });
        b.place_component("J1", fp, Placement::front(pt(18.0, 18.0), 0)).unwrap();
        let pad = b.pad_by_pin("J1", "1").unwrap();
        b.connect_pad(pad, n).unwrap();
        let poly = |pts: &[(f64, f64)]| Polygon::new(pts.iter().map(|&(x, y)| pt(x, y)).collect());
        b.add_zone(crate::board::Zone {
            name: None,
            net: n,
            layer: LayerId(0),
            outline: poly(outline),
            priority: 0,
            holes: holes.iter().map(|h| poly(h)).collect(),
            thermal: None,
            hatched: false,
            clearance: None,
            min_thickness: None,
            remove_islands: None,
        })
        .unwrap();
        let found = pour_edge_angles(&b);
        assert!(found.iter().all(|v| v.kind == ViolationKind::PourEdgeAngle && v.a == ItemRef::Pad(pad)));
        found.len()
    }

    #[test]
    fn pour_edge_angles_flag_slanted_edges_but_not_flattened_arcs() {
        let square: &[(f64, f64)] = &[(1.0, 1.0), (9.0, 1.0), (9.0, 9.0), (1.0, 9.0)];
        assert_eq!(pour_edge_angle_count(square, &[]), 0, "axis-aligned");
        // The right edge leans 30° off the vertical.
        let leaning = &[(1.0, 1.0), (9.0, 1.0), (9.0 + 8.0 * 30f64.to_radians().tan() / 2.0, 5.0), (1.0, 5.0)];
        assert_eq!(pour_edge_angle_count(leaning, &[]), 1, "a 30° edge");
        let chamfered =
            &[(2.0, 1.0), (8.0, 1.0), (9.0, 2.0), (9.0, 8.0), (8.0, 9.0), (2.0, 9.0), (1.0, 8.0), (1.0, 2.0)];
        assert_eq!(pour_edge_angle_count(chamfered, &[]), 0, "45° chamfers");
        // The top-right corner rounded by a 2 mm radius, flattened into 8 chords.
        let mut rounded = vec![(1.0, 1.0), (9.0, 1.0), (9.0, 7.0)];
        for k in 1..8 {
            let a = (k as f64 * 90.0 / 8.0).to_radians();
            rounded.push((7.0 + 2.0 * a.cos(), 7.0 + 2.0 * a.sin()));
        }
        rounded.extend([(7.0, 9.0), (1.0, 9.0)]);
        assert_eq!(pour_edge_angle_count(&rounded, &[]), 0, "a flattened arc");
        // A 30 mm radius corner flattened with KiCad `arc_points`' step (5 µm sagitta,
        // 0.02 rad floor): 44 chords of ~1.1 mm, each turning ~2°.
        let r = 30_000_000.0f64;
        let step = (2.0 * (1.0 - (5_000.0 / r).min(1.0)).acos()).clamp(0.02, 0.26);
        let chords = (std::f64::consts::FRAC_PI_2 / step).ceil() as usize;
        let mut big = vec![(1.0, 1.0), (61.0, 1.0), (61.0, 31.0)];
        for k in 1..chords {
            let a = k as f64 * std::f64::consts::FRAC_PI_2 / chords as f64;
            big.push((31.0 + 30.0 * a.cos(), 31.0 + 30.0 * a.sin()));
        }
        big.extend([(31.0, 61.0), (1.0, 61.0)]);
        assert!(r * std::f64::consts::FRAC_PI_2 / chords as f64 > 1e6, "chords longer than 1 mm");
        assert_eq!(pour_edge_angle_count(&big, &[]), 0, "a flattened 30 mm radius arc");
        // A cut-out with one slanted edge.
        let hole: &[(f64, f64)] = &[(3.0, 3.0), (6.0, 3.0), (5.0, 6.0), (3.0, 6.0)];
        assert_eq!(pour_edge_angle_count(square, &[hole]), 1, "a slanted cut-out edge");
    }

    /// `SelfOverlap` kinds for a net drawn as the given (polyline, width mm) on layer 0,
    /// with through vias of the net at `vias`.
    fn overlap_kinds(lines: &[(&[(f64, f64)], f64)], vias: &[(f64, f64)]) -> Vec<OverlapKind> {
        let (mut b, n) = board();
        for (line, w) in lines {
            for s in line.windows(2) {
                let width = (w * MM as f64) as Coord;
                b.add_track(n, LayerId(0), pt(s[0].0, s[0].1), pt(s[1].0, s[1].1), width, FixedState::Unfixed).unwrap();
            }
        }
        if !vias.is_empty() {
            use crate::board::Padstack;
            let all = b.stackup().all();
            let ps = b.add_padstack(Padstack::through("V", all, Shape::circle(Point::ORIGIN, 300 * UM), 150 * UM));
            for &(x, y) in vias {
                b.add_via(n, pt(x, y), ps, None, FixedState::Unfixed).unwrap();
            }
        }
        let ids: Vec<TrackId> = b.tracks().map(|(id, _)| id).collect();
        let mut k: Vec<OverlapKind> = self_overlaps_of(&b, n, LayerId(0), &ids).into_iter().map(|o| o.kind).collect();
        assert_eq!(self_overlaps(&b).len(), k.len());
        k.sort();
        k
    }

    #[test]
    fn self_overlaps_follow_the_checker() {
        use OverlapKind::*;
        // A second copy beside a run, 0.2 mm off with 0.3 mm tracks, joined only far away.
        let copy: &[(&[(f64, f64)], f64)] =
            &[(&[(1.0, 1.0), (9.0, 1.0)], 0.3), (&[(1.0, 1.0), (1.0, 3.0), (3.0, 3.0), (3.0, 1.2), (8.0, 1.2)], 0.3)];
        assert_eq!(overlap_kinds(copy, &[]), vec![Merge, Merge]);
        // A plain polyline, a tee and a 90° corner are joins.
        let plain: &[(&[(f64, f64)], f64)] =
            &[(&[(1.0, 1.0), (5.0, 1.0), (5.0, 5.0)], 0.3), (&[(3.0, 1.0), (3.0, 4.0)], 0.3)];
        assert_eq!(overlap_kinds(plain, &[]), vec![]);
        // Drawn twice, a zero-length piece and a fold-back under 30°.
        let twice: &[(&[(f64, f64)], f64)] = &[(&[(1.0, 1.0), (5.0, 1.0)], 0.3), (&[(5.0, 1.0), (1.0, 1.0)], 0.3)];
        assert_eq!(overlap_kinds(twice, &[]), vec![Duplicate]);
        let dot: &[(&[(f64, f64)], f64)] = &[(&[(1.0, 1.0), (1.0, 1.0)], 0.3)];
        assert_eq!(overlap_kinds(dot, &[]), vec![ZeroLength]);
        let fold: &[(&[(f64, f64)], f64)] = &[(&[(1.0, 1.0), (5.0, 1.0)], 0.3), (&[(1.0, 1.0), (5.0, 2.0)], 0.3)];
        assert_eq!(overlap_kinds(fold, &[]), vec![FoldBack]);
        // Two tracks meeting at a shared end almost straight on are a join, not a fold-back.
        let at_via: &[(&[(f64, f64)], f64)] = &[(&[(1.0, 1.0), (5.0, 1.0)], 0.3), (&[(5.0, 1.0), (9.0, 1.1)], 0.3)];
        assert_eq!(overlap_kinds(at_via, &[]), vec![]);
        let near: &[(&[(f64, f64)], f64)] =
            &[(&[(1.0, 1.0), (5.0, 1.0)], 0.3), (&[(5.2, 1.0), (5.2, 4.0), (9.0, 4.0)], 0.3)];
        assert_eq!(overlap_kinds(near, &[]), vec![Merge], "ends 0.2 mm apart, not joined");
        assert_eq!(overlap_kinds(near, &[(5.1, 1.0)]), vec![], "a via of the net covers the touch");
        // Touching close to a join along the tracks is the join's copper.
        let u_turn: &[(&[(f64, f64)], f64)] = &[(&[(1.0, 1.0), (5.0, 1.0), (5.0, 1.2), (1.5, 1.2)], 0.3)];
        assert_eq!(overlap_kinds(u_turn, &[]), vec![], "0.2 mm round the turn");
        let back: &[(&[(f64, f64)], f64)] =
            &[(&[(1.0, 1.0), (5.0, 1.0), (6.0, 2.0), (6.0, 4.0), (4.0, 4.0), (4.0, 1.2), (2.0, 1.2)], 0.3)];
        assert_eq!(overlap_kinds(back, &[]), vec![Merge, Merge], "a loop run back beside itself");
    }

    /// `StrictTee`: off-pad tees on any net, a signal net branching at a pad or via, and
    /// splits under 45°; a daisy chain through a pad passes.
    #[test]
    fn strict_tees_mirror_the_checker() {
        use crate::board::{Footprint, FootprintPin, Padstack, Placement};
        let (mut b, sig) = board();
        let gnd = b.add_net("GND", None).unwrap();
        let smd = b.add_padstack(Padstack::smd("P", LayerId(0), Shape::circle(Point::ORIGIN, 300 * UM)));
        let fp = b.add_footprint(Footprint {
            name: "P".into(),
            pins: vec![FootprintPin { name: "1".into(), padstack: smd, offset: Point::ORIGIN, rotation_mdeg: 0 }],
            courtyard: None,
        });
        for (r, x, y, n) in [("J1", 3.0, 3.0, sig), ("J2", 3.0, 12.0, gnd)] {
            b.place_component(r, fp, Placement::front(pt(x, y), 0)).unwrap();
            let pad = b.pad_by_pin(r, "1").unwrap();
            b.connect_pad(pad, n).unwrap();
        }
        let tr = |b: &mut Board, n, a: (f64, f64), c: (f64, f64)| {
            b.add_track(n, LayerId(0), pt(a.0, a.1), pt(c.0, c.1), 100 * UM, FixedState::Unfixed).unwrap();
        };
        let strict =
            |b: &Board| strict_tees(b).into_iter().filter(|v| v.kind == ViolationKind::StrictTee).collect::<Vec<_>>();
        // A daisy chain through J1: two ends on the pad.
        tr(&mut b, sig, (3.0, 3.0), (6.0, 3.0));
        tr(&mut b, sig, (3.0, 3.0), (0.5, 3.0));
        assert!(strict(&b).is_empty(), "{:?}", strict(&b));
        // A third leg on the pad: an anchor branch (a signal net).
        tr(&mut b, sig, (3.0, 3.0), (3.0, 6.0));
        let v = strict(&b);
        assert_eq!(v.len(), 1, "{v:?}");
        assert!(v[0].message.contains("anchor"), "{}", v[0].message);
        // The supply net may branch at its pad, but not off it.
        for c in [(6.0, 12.0), (0.5, 12.0), (3.0, 15.0)] {
            tr(&mut b, gnd, (3.0, 12.0), c);
        }
        assert_eq!(strict(&b).len(), 1);
        tr(&mut b, gnd, (5.0, 12.0), (5.0, 15.0));
        let v = strict(&b);
        assert_eq!(v.len(), 2, "{v:?}");
        assert!(v.iter().any(|v| v.message.contains("tee:") && v.location == pt(5.0, 12.0)));
        // Three ends at a free point, two 45° apart: a tee; at 26.6° also an acute split.
        tr(&mut b, sig, (6.0, 3.0), (9.0, 3.0));
        tr(&mut b, sig, (6.0, 3.0), (8.0, 4.0));
        let v = strict(&b);
        assert_eq!(v.iter().filter(|v| v.location == pt(6.0, 3.0)).count(), 2, "{v:?}");
        assert!(v.iter().any(|v| v.message.contains("acute split")));
    }
}
