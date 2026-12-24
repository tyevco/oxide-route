//! Post-route optimisation (Phase 4): 45° mitres on 90° corners and removal of redundant
//! vias. Only `Unfixed` copper is touched; every change is clearance-checked.

use std::collections::{BTreeSet, HashMap};

use router_core::board::ProbeKind;
use router_core::ids::{ItemRef, NetId, TrackId, ViaId};
use router_core::units::Coord;
use router_core::{Board, FixedState, LayerId, NetKind, Point, Rect, Shape};

use crate::access::is_plane_net;
use crate::grid::{DIRS, dir_of};

/// What [`optimize`] changed.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct OptimizeReport {
    /// 90° corners replaced by 45° chamfers.
    pub corners_mitred: usize,
    /// 90° corners left square (no room for a chamfer).
    pub corners_kept: usize,
    /// Vias removed because the net uses only one layer at them.
    pub vias_removed: usize,
    /// Acute junctions (acid traps, `drc::acute_angles`) reshaped to 90° / 135°.
    pub acute_fixed: usize,
    /// Redundant tracks removed: ones closing a loop in a net's copper, and the stubs
    /// that left dangling.
    pub loop_tracks_removed: usize,
    /// Dangling router copper removed: track ends and vias that join nothing.
    pub dangling_removed: usize,
    /// Copper laid twice or crossing itself, tidied (see [`tidy`]): tracks removed.
    pub doubled_removed: usize,
    /// Chains rebuilt with fewer bends (see [`straighten`]).
    pub straightened: usize,
    /// Jogs (`Jogs`: short offsets between turns that undo each other) taken out of
    /// chains by [`dejog`].
    pub dejogged: usize,
    /// Branches at a free point or a via moved to start from a pad of the net instead
    /// (layout rule 11, [`rejoin_branches`]).
    pub rejoined: usize,
    /// Branches the simple routes could not move, joined pad to pad by a lattice search
    /// instead ([`optimize_on`] with a lattice; `branches::reroute_branches`).
    pub branches_rerouted: usize,
    /// Tracks routed at their class's narrow width widened again as far as their run has
    /// room, up to the class width (`widen::widen_narrowed`).
    pub widened: usize,
    /// Same-net overlaps (`SelfOverlap`: doubled runs, branches lying on each other,
    /// sliver pieces) taken out (layout rule 19, `overlaps::merge_overlaps`).
    pub overlaps_removed: usize,
    /// Tracks lying wholly inside a pad or via of their net removed (their ends counted
    /// as a branch there; [`trim_anchor_stubs`]).
    pub anchor_stubs_removed: usize,
    /// Router ground drops moved out of other nets' zones and their wrap margin
    /// (`PourEdgeWrap`, [`crate::wrap::slide_wrapped_drops`]).
    pub drops_slid: usize,
}

/// Where segment `b` crosses segment `a` at a single point inside both, when that point
/// has integer coordinates (exactly on the grid: splitting there moves no copper).
fn exact_crossing(a: &router_core::Segment, b: &router_core::Segment) -> Option<Point> {
    let (u, v) = (a.b - a.a, b.b - b.a);
    let den = u.cross(v);
    if den == 0 || !a.intersects(b) {
        return None;
    }
    let num = (b.a - a.a).cross(v);
    let (x, y) = (u.x as i128 * num, u.y as i128 * num);
    if x % den != 0 || y % den != 0 {
        return None;
    }
    let p = Point::new(a.a.x + (x / den) as Coord, a.a.y + (y / den) as Coord);
    (p != a.a && p != a.b && p != b.a && p != b.b).then_some(p)
}

/// Rank of a fixed state when two copies of one segment are merged: the more locked one
/// stays.
fn lock_rank(f: FixedState) -> u8 {
    match f {
        FixedState::Unfixed => 0,
        FixedState::EscapeLocked => 1,
        FixedState::UserFixed => 2,
        FixedState::System => 3,
    }
}

/// Splits the movable tracks of `net` (unfixed or escape copper) wherever another track
/// of the net ends on their inside or crosses them exactly on the grid (the halves keep
/// the track's width and state; no copper moves), so that every join is at track ends.
/// Returns the splits made.
pub(crate) fn split_at_joins(board: &mut Board, net: NetId) -> usize {
    let cuts = join_cuts(board, net);
    let n = cuts.len();
    for (id, points) in cuts {
        let Some(t) = board.remove_track(id) else { continue };
        let mut prev = t.seg.a;
        for p in points.into_iter().chain([t.seg.b]) {
            let _ = board.add_track(t.net, t.layer, prev, p, t.width, t.fixed);
            prev = p;
        }
    }
    n
}

/// Where [`split_at_joins`] would cut each track of `net`: the points, ordered from the
/// track's first end.
fn join_cuts(board: &Board, net: NetId) -> Vec<(TrackId, Vec<Point>)> {
    let tracks: Vec<(TrackId, &router_core::board::Track)> =
        board.tracks().filter(|(_, t)| t.net == net && t.seg.a != t.seg.b).collect();
    let mut out = Vec::new();
    // User-locked and system copper is never split (the design's items stay as they are).
    for (id, t) in tracks.iter().filter(|(_, t)| matches!(t.fixed, FixedState::Unfixed | FixedState::EscapeLocked)) {
        let mut cuts: Vec<Point> = Vec::new();
        for (o, ot) in &tracks {
            if o == id || ot.layer != t.layer || !t.seg.bbox().intersects(&ot.seg.bbox()) {
                continue;
            }
            for p in [ot.seg.a, ot.seg.b] {
                if p != t.seg.a && p != t.seg.b && t.seg.contains_point(p) {
                    cuts.push(p);
                }
            }
            cuts.extend(exact_crossing(&t.seg, &ot.seg));
        }
        if !cuts.is_empty() {
            cuts.sort_by_key(|p| p.dist2(t.seg.a));
            cuts.dedup();
            out.push((*id, cuts));
        }
    }
    out
}

/// `true` when `net` has anything [`tidy`] would change (without cloning the board).
fn needs_tidy(board: &Board, net: NetId, keep_loops: bool, bypass: bool) -> bool {
    if !join_cuts(board, net).is_empty()
        || !escape_stubs(board, net, bypass).is_empty()
        || loose_copper(board, net).is_some()
    {
        return true;
    }
    let mut seen: std::collections::HashSet<(LayerId, Point, Point)> = std::collections::HashSet::new();
    for (_, t) in board.tracks().filter(|(_, t)| t.net == net) {
        if t.seg.a == t.seg.b && t.fixed == FixedState::Unfixed {
            return true;
        }
        let (a, b) =
            if (t.seg.a.x, t.seg.a.y) <= (t.seg.b.x, t.seg.b.y) { (t.seg.a, t.seg.b) } else { (t.seg.b, t.seg.a) };
        if !seen.insert((t.layer, a, b)) {
            return true;
        }
    }
    !keep_loops && !net_loops(board, net).is_empty()
}

/// Joins tracks of `net` that continue each other straight on at a point where nothing
/// else of the net is (same layer, width and state; no pad or via there): what
/// [`split_at_joins`] cut and nothing ended up joining.
pub(crate) fn merge_straight(board: &mut Board, net: NetId) {
    loop {
        let mut ends: HashMap<(LayerId, Point), Vec<TrackId>> = HashMap::new();
        for (id, t) in board.tracks().filter(|(_, t)| t.net == net && t.seg.a != t.seg.b) {
            ends.entry((t.layer, t.seg.a)).or_default().push(id);
            ends.entry((t.layer, t.seg.b)).or_default().push(id);
        }
        let mut keys: Vec<(LayerId, Point)> = ends.keys().copied().collect();
        keys.sort_by_key(|&(l, p)| (l, p.x, p.y));
        let dot = |p: Point| Shape::circle(p, 0);
        let pick = keys.into_iter().find_map(|(l, p)| {
            let [ta, tb] = ends[&(l, p)][..] else { return None };
            let (a, b) = (board.track(ta), board.track(tb));
            let far_a = if a.seg.a == p { a.seg.b } else { a.seg.a };
            let far_b = if b.seg.a == p { b.seg.b } else { b.seg.a };
            let (u, v) = (far_a - p, far_b - p);
            let straight = u.cross(v) == 0 && u.dot(v) < 0;
            // Movable copper only: user-locked and system items stay as the design has them.
            let same = a.width == b.width
                && a.fixed == b.fixed
                && matches!(a.fixed, FixedState::Unfixed | FixedState::EscapeLocked);
            let bare = !board
                .tracks()
                .any(|(o, ot)| o != ta && o != tb && ot.net == net && ot.layer == l && ot.seg.contains_point(p))
                && !board.vias().any(|(_, vv)| {
                    vv.net == net && vv.shapes.iter().any(|(vl, sh)| *vl == l && sh.intersects(&dot(p)))
                })
                && !board
                    .net(net)
                    .pads
                    .iter()
                    .any(|&q| board.pad(q).shape_on(l).is_some_and(|sh| sh.intersects(&dot(p))));
            (straight && same && bare).then_some((ta, tb, far_a, far_b))
        });
        let Some((ta, tb, far_a, far_b)) = pick else { return };
        let Some(t) = board.remove_track(ta) else { return };
        board.remove_track(tb);
        let _ = board.add_track(t.net, t.layer, far_a, far_b, t.width, t.fixed);
    }
}

/// Removes every copy but one of a segment `net` has twice on a layer (the most locked
/// copy, then the widest, stays) and its zero-length `Unfixed` tracks.
pub(crate) fn drop_duplicates(board: &mut Board, net: NetId) -> usize {
    let mut best: HashMap<(LayerId, Point, Point), (TrackId, u8, Coord)> = HashMap::new();
    let mut doomed = Vec::new();
    let mut tracks: Vec<(TrackId, router_core::board::Track)> =
        board.tracks().filter(|(_, t)| t.net == net).map(|(id, t)| (id, t.clone())).collect();
    tracks.sort_by_key(|(id, _)| *id);
    for (id, t) in tracks {
        if t.seg.a == t.seg.b {
            if t.fixed == FixedState::Unfixed {
                doomed.push(id);
            }
            continue;
        }
        let (a, b) =
            if (t.seg.a.x, t.seg.a.y) <= (t.seg.b.x, t.seg.b.y) { (t.seg.a, t.seg.b) } else { (t.seg.b, t.seg.a) };
        let key = (t.layer, a, b);
        let mine = (id, lock_rank(t.fixed), t.width);
        match best.get(&key).copied() {
            None => {
                best.insert(key, mine);
            }
            Some(old) => {
                // The copy that goes must be movable.
                let (keep, go) = if (mine.1, mine.2) > (old.1, old.2) { (mine, old) } else { (old, mine) };
                if go.1 == 0 {
                    best.insert(key, keep);
                    doomed.push(go.0);
                }
            }
        }
    }
    for &id in &doomed {
        board.remove_track(id);
    }
    doomed.len()
}

/// Locked escape copper of `net` left dangling past a branch: a chain of `EscapeLocked`
/// tracks from an end joining nothing back to a point where two other things of the net
/// join it (track ends, a via or pad over it, a router via on that pad): the route left
/// the escape before its end. A chain that reaches its pad or via with nothing else there
/// is an escape not routed yet, and stays. The router-via case counts only with `bypass`
/// (the optimiser): the router's own commit leaves it, so the delays negotiation measures
/// are unchanged by it.
fn escape_stubs(board: &Board, net: NetId, bypass: bool) -> Vec<TrackId> {
    let tracks: Vec<(TrackId, &router_core::board::Track)> = board.tracks().filter(|(_, t)| t.net == net).collect();
    let areas = board.areas_of(net);
    let pads = &board.net(net).pads;
    let vias: Vec<&router_core::board::Via> = board.vias().filter(|(_, v)| v.net == net).map(|(_, v)| v).collect();
    let covered = |l: LayerId, p: Point| {
        let dot = Shape::circle(p, 0);
        vias.iter().any(|v| v.shapes.iter().any(|(vl, s)| *vl == l && s.intersects(&dot)))
            || pads.iter().any(|&q| board.pad(q).shape_on(l).is_some_and(|s| s.intersects(&dot)))
            || areas.iter().any(|a| a.layer == l && a.contains(p))
    };
    let ends_at = |l: LayerId, p: Point, skip: TrackId| -> Vec<TrackId> {
        tracks
            .iter()
            .filter(|(id, o)| *id != skip && o.layer == l && (o.seg.a == p || o.seg.b == p))
            .map(|(id, _)| *id)
            .collect()
    };
    let touches = |l: LayerId, p: Point, skip: TrackId| {
        tracks.iter().any(|(id, o)| *id != skip && o.layer == l && o.shape().contains_point(p))
    };
    let mut out: Vec<TrackId> = Vec::new();
    for (id, t) in &tracks {
        if t.fixed != FixedState::EscapeLocked {
            continue;
        }
        for (free, first_next) in [(t.seg.a, t.seg.b), (t.seg.b, t.seg.a)] {
            if touches(t.layer, free, *id) || covered(t.layer, free) {
                continue;
            }
            // Walk the chain of locked pieces while exactly one other piece continues it.
            let (mut chain, mut cur, mut at) = (vec![*id], *id, first_next);
            let trimmed = loop {
                let others = ends_at(t.layer, at, cur);
                // A router via on the pad or via there is another way in (a route that
                // took the pad itself, not the escape's end).
                let router_via = bypass
                    && vias.iter().any(|v| {
                        v.fixed == FixedState::Unfixed
                            && v.shapes.iter().any(|(vl, s)| *vl == t.layer && s.intersects(&Shape::circle(at, 0)))
                    });
                let joins = others.len() + usize::from(covered(t.layer, at)) + usize::from(router_via);
                if joins >= 2 {
                    break true;
                }
                let [next] = others[..] else { break false };
                let nt = board.track(next);
                if nt.fixed != FixedState::EscapeLocked || covered(t.layer, at) || chain.contains(&next) {
                    break false;
                }
                chain.push(next);
                cur = next;
                at = if nt.seg.a == at { nt.seg.b } else { nt.seg.a };
            };
            if trimmed {
                for c in chain {
                    if !out.contains(&c) {
                        out.push(c);
                    }
                }
            }
        }
    }
    out
}

/// Copper a net has laid twice or that crosses itself, tidied: tracks are split where
/// copper of their net lands on or crosses them, duplicate segments are dropped (a locked
/// copy stays), loops of `Unfixed` tracks are broken, and what that leaves dangling is
/// removed, including a locked escape's stub past the point where the route left it; then
/// straight pieces nothing else joins are merged again.
///
/// Nets whose delay or length is measured (match groups, length windows) and pair nets
/// keep their loops: a delay detour can close one with the escape, and breaking it would
/// throw the detour away. A pair is tidied as one unit, kept only if its skew (the two
/// nets' whole delays) stays within the class's intra-pair tolerance or does not grow.
/// Every unit is transactional: kept only if no net's islands, with pours and on copper
/// alone, grow.
pub fn tidy(board: &mut Board, nets: &[NetId]) -> usize {
    tidy_nets(board, nets, true, true)
}

/// [`tidy`], with pair nets left out when `pairs` is false (their legs are found again by
/// geometry before phase matching), and escapes bypassed by a router via in their pad
/// trimmed only with `bypass` ([`escape_stubs`]).
pub(crate) fn tidy_nets(board: &mut Board, nets: &[NetId], pairs: bool, bypass: bool) -> usize {
    let measured = measured_nets(board);
    let mut removed = 0;
    let mut done: std::collections::HashSet<NetId> = std::collections::HashSet::new();
    for &net in nets {
        if !done.insert(net) {
            continue;
        }
        let pair = board.diff_pair_of(net).map(|id| board.diff_pair(id).clone());
        if pair.is_some() && !pairs {
            continue;
        }
        let unit: Vec<NetId> = match &pair {
            Some(p) => {
                done.insert(p.p);
                done.insert(p.n);
                vec![p.p, p.n]
            }
            None => vec![net],
        };
        let keep_loops = pair.is_some() || unit.iter().any(|n| measured.contains(n));
        if !unit.iter().any(|&u| needs_tidy(board, u, keep_loops, bypass)) {
            continue;
        }
        let mut scratch = board.clone();
        let mut changed = 0;
        let mut n = 0;
        for &u in &unit {
            changed += split_at_joins(&mut scratch, u);
            n += drop_duplicates(&mut scratch, u);
            if !keep_loops {
                let loops = net_loops(&scratch, u);
                for &t in &loops {
                    scratch.remove_track(t);
                }
                n += loops.len();
            }
            loop {
                let stubs = escape_stubs(&scratch, u, bypass);
                let loose = strip_loose(&mut scratch, u);
                n += loose + stubs.len();
                if stubs.is_empty() && loose == 0 {
                    break;
                }
                for t in stubs {
                    scratch.remove_track(t);
                }
            }
            merge_straight(&mut scratch, u);
        }
        if changed + n == 0 {
            continue;
        }
        let connected = unit.iter().all(|&u| {
            islands_of(&scratch, u) <= islands_of(board, u)
                && copper_islands_of(&scratch, u) <= copper_islands_of(board, u)
        });
        let skew_ok = match &pair {
            None => true,
            Some(p) => {
                let skew = |b: &Board| {
                    let (dp, dn) = (crate::delay::net_delay(b, p.p), crate::delay::net_delay(b, p.n));
                    ((dp.trace_ps + dp.via_ps) - (dn.trace_ps + dn.via_ps)).abs()
                };
                let tol = board.rules.class(board.net(p.p).class).intra_pair_skew_tolerance_ps.unwrap_or(1.0);
                let after = skew(&scratch);
                after <= tol || after <= skew(board) + 1e-9
            }
        };
        if connected && skew_ok {
            *board = scratch;
            removed += n;
        }
    }
    removed
}

/// The tidy's escape clean-up for a coupled pair's two nets, run on the committed board
/// before phase matching (the optimiser's own [`tidy`] would only keep it if the skew it
/// moves stayed in tolerance, and by then the pair is matched): where a leg runs back
/// along its own escape (its breakout via sits on the escape), the escape is split at the
/// joins on it, the router copy of the doubled piece goes (the locked copy stays) and the
/// escape's stub past the via is trimmed, with what that leaves dangling. Only escape
/// copper is split and nothing is merged, so the ribbon's tracks, which phase matching
/// finds by the leg's polyline, are untouched. Kept only if a doubled piece went and no
/// net's islands (with pours and on copper alone) grow. Returns the items removed.
pub(crate) fn tidy_pair_escapes(board: &mut Board, nets: [NetId; 2]) -> usize {
    let doubled = |b: &Board, net: NetId| {
        let escapes: Vec<&router_core::board::Track> =
            b.tracks().map(|(_, t)| t).filter(|t| t.net == net && t.fixed == FixedState::EscapeLocked).collect();
        b.tracks().any(|(_, t)| {
            t.net == net
                && t.fixed == FixedState::Unfixed
                && t.seg.a != t.seg.b
                && escapes
                    .iter()
                    .any(|e| e.layer == t.layer && e.seg.contains_point(t.seg.a) && e.seg.contains_point(t.seg.b))
        })
    };
    if !nets.iter().any(|&n| doubled(board, n)) {
        return 0;
    }
    let mut scratch = board.clone();
    let mut dups = 0;
    let mut n = 0;
    for &u in &nets {
        for (id, points) in join_cuts(&scratch, u) {
            if scratch.track(id).fixed != FixedState::EscapeLocked {
                continue;
            }
            let Some(t) = scratch.remove_track(id) else { continue };
            let mut prev = t.seg.a;
            for p in points.into_iter().chain([t.seg.b]) {
                let _ = scratch.add_track(t.net, t.layer, prev, p, t.width, t.fixed);
                prev = p;
            }
        }
        dups += drop_duplicates(&mut scratch, u);
        loop {
            let stubs = escape_stubs(&scratch, u, false);
            let loose = strip_loose(&mut scratch, u);
            n += loose + stubs.len();
            if stubs.is_empty() && loose == 0 {
                break;
            }
            for t in stubs {
                scratch.remove_track(t);
            }
        }
    }
    let connected = nets.iter().all(|&u| {
        islands_of(&scratch, u) <= islands_of(board, u) && copper_islands_of(&scratch, u) <= copper_islands_of(board, u)
    });
    if dups == 0 || !connected {
        return 0;
    }
    *board = scratch;
    dups + n
}

/// Removes `Unfixed` copper that joins nothing (KiCad `track_dangling` / `via_dangling`):
/// a track with an end touching no other copper of its net (track, T-join, pad, via or
/// copper area), and a via its net's copper reaches on at most one layer, repeated until
/// none is left. Locked copper is never touched. Per net it is transactional: kept only
/// if the net's islands (pours included) do not grow, since copper can also join by
/// overlap and through pours the test above does not see.
pub(crate) fn remove_dangling(board: &mut Board, nets: &[NetId]) -> usize {
    let measured = measured_nets(board);
    let mut removed = 0;
    for &net in nets {
        if loose_copper(board, net).is_some() {
            let mut scratch = board.clone();
            let n = strip_loose(&mut scratch, net);
            if islands_of(&scratch, net) <= islands_of(board, net) {
                *board = scratch;
                removed += n;
            }
        }
        if !measured.contains(&net) && board.diff_pair_of(net).is_none() {
            removed += remove_tee_stubs(board, net);
        }
    }
    removed
}

/// The strict tee rule (`StrictTee`, the board checker's `TRACK_T_JUNCTION`) counts every
/// track end inside a pad or via of a signal net: a chain entered and left once there
/// has two. The router leaves more where its last grid step into the anchor lies inside
/// the anchor's copper: a diagonal ending one step short of a via's centre, finished by a
/// 0.2 mm axis step (three ends where the chain has one), or a stub across a pad. This
/// pass takes them out of plain signal nets (not supply nets, which may branch at their
/// pads, and not pair nets, whose legs are coupled and phase matched):
///
/// - at a via, the chain's last pieces are rebuilt by a simple route into the centre
///   whose last turn is outside the via's copper, no longer and with no more bends
///   ([`via_step_routes`]; first of all the parallelogram: the step taken first, at the
///   diagonal's far end, then the diagonal straight into the centre, the same length);
///   where none is legal (or kept) and the net's length or delay is not measured, the via
///   moves onto the step's inner end instead ([`shift_via`]);
/// - unfixed tracks lying wholly inside a pad of the net with no end on a via's centre
///   go (the pad's copper joins what met them; a via's joins stay at its centre, where
///   `Board::via_layers_used` and the delay model find them), on nets whose length or
///   delay is not measured; so do dead-end steps from a via's centre inside its pad
///   ([`drop_via_stubs`]).
///
/// Each via step (its candidate routes in turn, then the move), then the net's pad stubs
/// together and its via stubs together, on a copy: kept only if the net's islands (with pours and without) do not grow, its
/// `StrictTee` count goes down, and none of its other layout warnings
/// (`drc::layout::net_review_rules`, `ExtraBends`, acute junctions, `SelfOverlap`) grows.
pub(crate) fn trim_anchor_stubs(board: &mut Board, nets: &[NetId], snap: Coord) -> usize {
    use router_core::drc::layout;
    let measured = measured_nets(board);
    let mut done = 0;
    let mut pours = crate::pours::PourCache::new(board);
    for &net in nets {
        // Nets with nothing to judge are skipped before the (whole-board) judge runs.
        if board.diff_pair_of(net).is_some()
            || layout::strict_power(board, net)
            || layout::net_strict_tees(board, net).is_empty()
        {
            continue;
        }
        let mut state = AnchorState::of(board, net);
        if state.tees == 0 {
            continue;
        }
        // Each step on its own: the first candidate route that the judge keeps.
        for (vid, l, ts) in via_steps(board, net) {
            if board.get_track(ts).is_none() || board.get_via(vid).is_none() {
                continue;
            }
            let mut kept = false;
            for (own, route) in via_step_routes(board, net, vid, l, ts, snap) {
                let mut copy = board.clone();
                for &t in &own {
                    copy.remove_track(t);
                }
                for w in route.windows(2) {
                    let _ = copy.add_track(net, l, w[0], w[1], board.track(ts).width, FixedState::Unfixed);
                }
                merge_straight(&mut copy, net);
                let mut rect = Rect::from_points(route.iter().copied()).expect("a route");
                for &t in &own {
                    rect = rect.union(&board.track(t).seg.bbox());
                }
                if let Some(next) = state.improved_by(&copy, net)
                    && let (true, judged) = pours.kept(board, &copy, net, &[(l, rect)])
                {
                    pours.accept(board, &copy, judged);
                    *board = copy;
                    state = next;
                    done += 1;
                    kept = true;
                    break;
                }
            }
            // No route takes the step elsewhere: the via moves onto the step's end instead,
            // its other joins rebuilt to the new centre (nets whose delay is not measured).
            if !kept
                && !measured.contains(&net)
                && let Some((copy, changed)) = shift_via(board, net, vid, ts, snap)
                && let Some(next) = state.improved_by(&copy, net)
                && let (true, judged) = pours.kept(board, &copy, net, &changed)
            {
                pours.accept(board, &copy, judged);
                *board = copy;
                state = next;
                done += 1;
            }
        }
        if !measured.contains(&net) {
            // Pad stubs, then via stubs, each judged on its own.
            let drops: [StubDrop; 2] = [drop_pad_stubs, drop_via_stubs];
            for drop in drops {
                let mut copy = board.clone();
                let gone = drop(&mut copy, net);
                if !gone.is_empty()
                    && let Some(next) = state.improved_by(&copy, net)
                    && next.tees < state.tees
                    && let (true, judged) = pours.kept(board, &copy, net, &gone)
                {
                    pours.accept(board, &copy, judged);
                    *board = copy;
                    state = next;
                    done += 1;
                }
            }
        }
    }
    done
}

/// A [`trim_anchor_stubs`] pass taking stubs of a net off (their layers and boxes).
type StubDrop = fn(&mut Board, NetId) -> Vec<(LayerId, Rect)>;

/// What [`trim_anchor_stubs`] judges a net by: its `StrictTee` warnings, its other layout
/// warnings by kind, and its islands with and without pours.
struct AnchorState {
    tees: usize,
    faults: std::collections::BTreeMap<String, usize>,
    islands: (usize, usize),
}

impl AnchorState {
    fn of(b: &Board, net: NetId) -> Self {
        use router_core::drc::{ViolationKind as K, layout};
        let mut faults: std::collections::BTreeMap<String, usize> = Default::default();
        for v in layout::net_review_rules(b, net)
            .into_iter()
            .chain(layout::net_chain_rules(b, net).into_iter().filter(|v| v.kind == K::ExtraBends))
        {
            *faults.entry(format!("{:?}", v.kind)).or_default() += 1;
        }
        let acute = router_core::drc::acute_angles_of(b, Some(net)).len();
        faults.insert("acute".into(), acute);
        let layers: std::collections::BTreeSet<LayerId> =
            b.tracks().filter(|(_, t)| t.net == net).map(|(_, t)| t.layer).collect();
        let overlaps: usize = layers
            .into_iter()
            .map(|l| {
                let ids: Vec<TrackId> =
                    b.tracks().filter(|(_, t)| t.net == net && t.layer == l).map(|(id, _)| id).collect();
                layout::self_overlaps_of(b, net, l, &ids).len()
            })
            .sum();
        faults.insert("overlap".into(), overlaps);
        // Ends past two at each pad or via, so taking one step out of a via with three
        // more counts; any other strict tee as ten.
        let tees = layout::net_strict_tees(b, net)
            .iter()
            .map(|v| if v.message.contains("anchor:") { (v.actual as usize).saturating_sub(2) } else { 10 })
            .sum();
        AnchorState { tees, faults, islands: (islands_of(b, net), copper_islands_of(b, net)) }
    }

    /// The state of `b` if it is better: fewer `StrictTee`s, no other kind up, no island
    /// more.
    fn improved_by(&self, b: &Board, net: NetId) -> Option<Self> {
        let next = Self::of(b, net);
        let ok = next.tees < self.tees
            && next.faults.iter().all(|(k, &v)| v <= self.faults.get(k).copied().unwrap_or(0))
            && next.islands.0 <= self.islands.0
            && next.islands.1 <= self.islands.1;
        ok.then_some(next)
    }
}

/// Steps of `net` into a via's centre that start inside the via's copper on their layer
/// (via, layer, the step's track).
fn via_steps(board: &Board, net: NetId) -> Vec<(ViaId, LayerId, TrackId)> {
    let mut out = Vec::new();
    for (vid, via) in board.vias().filter(|(_, v)| v.net == net) {
        let c = via.position;
        for l in via.layers.iter() {
            let Some(sh) = via.shape_on(l) else { continue };
            for (id, t) in board.tracks().filter(|(_, t)| t.net == net && t.layer == l) {
                let x = if t.seg.a == c {
                    t.seg.b
                } else if t.seg.b == c {
                    t.seg.a
                } else {
                    continue;
                };
                if x != c && t.fixed == FixedState::Unfixed && sh.intersects(&Shape::circle(x, 0)) {
                    out.push((vid, l, id));
                }
            }
        }
    }
    out
}

/// [`trim_anchor_stubs`] at a via step `ts` (see [`via_steps`]): the chain's last pieces
/// back from the centre (up to [`VIA_STEP_REACH`] vertices, through plain joins of
/// unfixed tracks of the step's width) and, for each, the simple routes
/// (`drc::layout::simple_routes`) from one of their vertices to the centre whose last
/// turn is outside the via, no longer and with no more bends than what they replace, and
/// legal (`drc::layout::route_legal`); simplest first, the parallelogram (the step taken
/// at the far end of the piece before it) among the first.
fn via_step_routes(
    board: &Board,
    net: NetId,
    vid: ViaId,
    l: LayerId,
    ts: TrackId,
    snap: Coord,
) -> Vec<(Vec<TrackId>, Vec<Point>)> {
    use router_core::drc::layout;
    let via = board.via(vid);
    let c = via.position;
    let Some(sh) = via.shape_on(l) else { return vec![] };
    let inside = |p: Point| sh.intersects(&Shape::circle(p, 0));
    let at = |p: Point| -> Vec<TrackId> {
        board
            .query_rect(l, Rect::from_center(p, 1, 1))
            .filter_map(|it| match it {
                ItemRef::Track(t) => Some(t),
                _ => None,
            })
            .filter(|&t| {
                let tr = board.track(t);
                tr.net == net && tr.layer == l && (tr.seg.a == p || tr.seg.b == p)
            })
            .collect()
    };
    let step = board.track(ts);
    let x = if step.seg.a == c { step.seg.b } else { step.seg.a };
    if (step.seg.a != c && step.seg.b != c) || x == c || !inside(x) {
        return vec![];
    }
    // The chain back from the centre: [c, x, p0, p1, …] and its tracks.
    let (mut pts, mut own) = (vec![c, x], vec![ts]);
    while pts.len() < VIA_STEP_REACH + 2 {
        let here = *pts.last().expect("chain");
        let anchored = board.query_rect(l, Rect::from_center(here, 1, 1)).any(|it| {
            matches!(it, ItemRef::Pad(_) | ItemRef::Via(_))
                && board.item_net(it) == Some(net)
                && board.item_shape(it, l).is_some_and(|sh| sh.intersects(&Shape::circle(here, 0)))
        });
        let next: Vec<TrackId> = at(here).into_iter().filter(|t| !own.contains(t)).collect();
        // A pad, a via or a fork past the step ends the chain.
        if pts.len() > 2 && (anchored || next.len() != 1) {
            break;
        }
        let [t] = next[..] else { break };
        let tr = board.track(t);
        if tr.fixed != FixedState::Unfixed || tr.width != step.width {
            break;
        }
        own.push(t);
        pts.push(if tr.seg.a == here { tr.seg.b } else { tr.seg.a });
    }
    let mut out = Vec::new();
    for k in 2..pts.len() {
        let old: Vec<Point> = pts[..=k].iter().rev().copied().collect();
        let (old_len, old_bends) = (poly_len(&old), layout::bends(&old).0);
        for r in layout::simple_routes(pts[k], c, snap, step.width) {
            if r.len() >= 2
                && !inside(r[r.len() - 2])
                && poly_len(&r) <= old_len + 1.0
                && layout::bends(&r).0 <= old_bends
                && layout::route_legal(board, net, l, step.width, &own[..k], &r)
            {
                out.push((own[..k].to_vec(), r));
            }
        }
    }
    out.truncate(VIA_STEP_TRIES);
    out
}

/// [`trim_anchor_stubs`] at a via step `ts` no route can take elsewhere: the via moves
/// to the step's inner end `x` (the step goes, so the chain that ran into `x` now ends on
/// the centre), and every other join of the net at the old centre (on any of the via's
/// layers) is rebuilt to `x` by a simple route ([`via_step_routes`]'s kind: the chain's
/// last pieces back to a vertex, legal, no longer than they were plus the step and with
/// no more bends, last turn outside the via). The via must fit at `x` as the router's
/// probes require (edge, hole to hole, hole clearance, its pads' clearances). Returns the
/// board with the move and the layers and boxes it changed, or `None` if it does not fit.
fn shift_via(board: &Board, net: NetId, vid: ViaId, ts: TrackId, snap: Coord) -> Option<(Board, Vec<(LayerId, Rect)>)> {
    let via = board.via(vid).clone();
    let c = via.position;
    let step = board.track(ts).clone();
    let x = if step.seg.a == c { step.seg.b } else { step.seg.a };
    if via.fixed != FixedState::Unfixed
        || step.fixed != FixedState::Unfixed
        || x == c
        || !via.shape_on(step.layer).is_some_and(|sh| sh.contains_point(x))
    {
        return None;
    }
    let ps = board.padstack(via.padstack);
    let drill = via.drill.unwrap_or(0);
    let pad_r = ps.shapes.iter().map(|(_, sh)| sh.bbox().width() / 2).max().unwrap_or(0);
    let fits = board.edge_ok(x, board.edge_clearance_over(via.layers) + pad_r)
        && board.hole_conflicts(x, drill, via.layers, Some(ItemRef::Via(vid))).is_empty()
        && board.hole_clear(x, drill, via.layers, Some(net))
        && via.shapes.iter().all(|(vl, sh)| !board.has_conflict(&sh.translated(x - c), *vl, Some(net), ProbeKind::Via));
    if !fits {
        return None;
    }
    // Every track of the net ending on the old centre but the step: rebuilt to `x`.
    let joins: Vec<TrackId> = board
        .tracks()
        .filter(|&(id, t)| id != ts && t.net == net && via.layers.contains(t.layer) && (t.seg.a == c || t.seg.b == c))
        .map(|(id, _)| id)
        .collect();
    if joins.iter().any(|&t| board.track(t).fixed != FixedState::Unfixed) {
        return None;
    }
    let mut copy = board.clone();
    copy.remove_track(ts);
    copy.remove_via(vid);
    let span = (via.layers.iter().next()?, via.layers.iter().last()?);
    let nv = copy.add_via(net, x, via.padstack, Some(span), FixedState::Unfixed).ok()?;
    copy.set_via_finish(nv, via.finish);
    let mut changed: Vec<(LayerId, Rect)> =
        via.layers.iter().map(|vl| (vl, Rect::from_points([c, x]).expect("two points"))).collect();
    for t in joins {
        if copy.get_track(t).is_none() {
            continue; // taken with an earlier join's chain
        }
        let tr = copy.track(t).clone();
        let (own, route) = rejoin_to(&copy, net, t, c, x, snap)?;
        let mut rect = Rect::from_points(route.iter().copied()).expect("a route");
        for &o in &own {
            rect = rect.union(&copy.track(o).seg.bbox());
            copy.remove_track(o);
        }
        for w in route.windows(2) {
            copy.add_track(net, tr.layer, w[0], w[1], tr.width, FixedState::Unfixed).ok()?;
        }
        changed.push((tr.layer, rect));
    }
    merge_straight(&mut copy, net);
    // The moved via keeps its layers in use.
    (copy.via_layers_used(copy.via(nv)) == board.via_layers_used(&via)).then_some((copy, changed))
}

/// [`shift_via`]'s rebuild of one join `t` that ended on the old centre `c`: the chain back
/// from `c` (up to [`VIA_STEP_REACH`] vertices through plain joins of unfixed tracks of
/// `t`'s width) and the first simple route from one of its vertices to the new centre `x`
/// that is legal on `board` (which already has the via at `x`), turns outside the via, is
/// no longer than the pieces it replaces plus `|x - c|` and has no more bends.
fn rejoin_to(
    board: &Board,
    net: NetId,
    t: TrackId,
    c: Point,
    x: Point,
    snap: Coord,
) -> Option<(Vec<TrackId>, Vec<Point>)> {
    use router_core::drc::layout;
    let first = board.track(t);
    let (l, width) = (first.layer, first.width);
    let at = |p: Point| -> Vec<TrackId> {
        board
            .query_rect(l, Rect::from_center(p, 1, 1))
            .filter_map(|it| match it {
                ItemRef::Track(t) => Some(t),
                _ => None,
            })
            .filter(|&o| {
                let tr = board.track(o);
                tr.net == net && tr.layer == l && (tr.seg.a == p || tr.seg.b == p)
            })
            .collect()
    };
    let (mut pts, mut own) = (vec![c, if first.seg.a == c { first.seg.b } else { first.seg.a }], vec![t]);
    while pts.len() < VIA_STEP_REACH + 1 {
        let here = *pts.last().expect("chain");
        let anchored = board.query_rect(l, Rect::from_center(here, 1, 1)).any(|it| {
            matches!(it, ItemRef::Pad(_) | ItemRef::Via(_))
                && board.item_net(it) == Some(net)
                && board.item_shape(it, l).is_some_and(|sh| sh.intersects(&Shape::circle(here, 0)))
        });
        let next: Vec<TrackId> = at(here).into_iter().filter(|o| !own.contains(o)).collect();
        if anchored || next.len() != 1 {
            break;
        }
        let tr = board.track(next[0]);
        if tr.fixed != FixedState::Unfixed || tr.width != width {
            break;
        }
        own.push(next[0]);
        pts.push(if tr.seg.a == here { tr.seg.b } else { tr.seg.a });
    }
    let slack = x.dist(c);
    for k in 1..pts.len() {
        let old: Vec<Point> = pts[..=k].iter().rev().copied().collect();
        let (old_len, old_bends) = (poly_len(&old), layout::bends(&old).0);
        for r in layout::simple_routes(pts[k], x, snap, width) {
            if r.len() >= 2
                && poly_len(&r) <= old_len + slack + 1.0
                && layout::bends(&r).0 <= old_bends
                && !layout::turns_in_via(board, net, l, &r)
                && layout::route_legal(board, net, l, width, &own[..k], &r)
            {
                return Some((own[..k].to_vec(), r));
            }
        }
    }
    None
}

/// Candidate routes [`trim_anchor_stubs`] judges per via step.
const VIA_STEP_TRIES: usize = 6;

/// Vertices back from a via's centre [`trim_anchor_stubs`] may rebuild.
const VIA_STEP_REACH: usize = 4;

fn poly_len(r: &[Point]) -> f64 {
    r.windows(2).map(|w| w[0].dist(w[1])).sum()
}

/// [`trim_anchor_stubs`] at the pads of `net`: unfixed tracks lying wholly inside one of
/// its pads, with no end on the centre of a via of the net, removed (their layers and
/// boxes).
fn drop_pad_stubs(board: &mut Board, net: NetId) -> Vec<(LayerId, Rect)> {
    let centres: std::collections::HashSet<Point> =
        board.vias().filter(|(_, v)| v.net == net).map(|(_, v)| v.position).collect();
    let stubs: Vec<TrackId> = board
        .tracks()
        .filter(|(_, t)| t.net == net && t.fixed == FixedState::Unfixed && t.seg.a != t.seg.b)
        .filter(|(_, t)| !centres.contains(&t.seg.a) && !centres.contains(&t.seg.b))
        .filter(|(_, t)| {
            board.net(net).pads.iter().any(|&pd| {
                board.pad(pd).shape_on(t.layer).is_some_and(|sh| {
                    sh.intersects(&Shape::circle(t.seg.a, 0)) && sh.intersects(&Shape::circle(t.seg.b, 0))
                })
            })
        })
        .map(|(id, _)| id)
        .collect();
    stubs.into_iter().filter_map(|id| board.remove_track(id)).map(|t| (t.layer, t.seg.bbox())).collect()
}

/// [`trim_anchor_stubs`] at the vias of `net`: unfixed tracks from a via's centre to a
/// point inside the via's pad on their layer where nothing else of the net's tracks ends
/// (a dead end within the via's copper, e.g. the last step of a route into a pad that the
/// via's pad already overlaps), removed (their layers and boxes). The judge keeps them
/// where the net would come apart.
fn drop_via_stubs(board: &mut Board, net: NetId) -> Vec<(LayerId, Rect)> {
    let mut stubs: Vec<TrackId> = Vec::new();
    for (_, via) in board.vias().filter(|(_, v)| v.net == net) {
        let c = via.position;
        for (id, t) in board.tracks().filter(|(_, t)| t.net == net && t.fixed == FixedState::Unfixed) {
            let y = if t.seg.a == c {
                t.seg.b
            } else if t.seg.b == c {
                t.seg.a
            } else {
                continue;
            };
            let Some(sh) = via.shape_on(t.layer) else { continue };
            if y == c || !sh.contains_point(y) {
                continue;
            }
            let ends_there = board
                .tracks()
                .any(|(o, u)| o != id && u.net == net && u.layer == t.layer && (u.seg.a == y || u.seg.b == y));
            if !ends_there && !stubs.contains(&id) {
                stubs.push(id);
            }
        }
    }
    stubs.into_iter().filter_map(|id| board.remove_track(id)).map(|t| (t.layer, t.seg.bbox())).collect()
}

/// Short `Unfixed` segments with an end teed onto the middle of another track of their
/// net, removed when the net does not need them (a stub whose other end only crosses
/// copper, which the loop pass's graph does not see). Each attempt also removes what it
/// leaves dangling, and is kept only if the net's islands do not grow, judged both with
/// pours and on copper alone: a pour's fill is only modelled, and a tee whose only other
/// way is through it stays (the fill may not reach there).
fn remove_tee_stubs(board: &mut Board, net: NetId) -> usize {
    const SHORT: Coord = 1_000_000;
    let mut removed = 0;
    let candidates: Vec<TrackId> = board
        .tracks()
        .filter(|(_, t)| {
            t.net == net && t.fixed == FixedState::Unfixed && t.seg.a.dist2(t.seg.b) < (SHORT * SHORT) as i128
        })
        .filter(|(id, t)| {
            [t.seg.a, t.seg.b].into_iter().any(|p| {
                board.tracks().any(|(o, ot)| {
                    o != *id
                        && ot.net == net
                        && ot.layer == t.layer
                        && ot.seg.a != p
                        && ot.seg.b != p
                        && ot.seg.contains_point(p)
                })
            })
        })
        .map(|(id, _)| id)
        .collect();
    if candidates.is_empty() {
        return 0;
    }
    let mut islands = (islands_of(board, net), copper_islands_of(board, net));
    for id in candidates {
        if !board.contains_item(ItemRef::Track(id)) {
            continue;
        }
        let mut scratch = board.clone();
        scratch.remove_track(id);
        let n = 1 + strip_loose(&mut scratch, net);
        let after = (islands_of(&scratch, net), copper_islands_of(&scratch, net));
        if after.0 <= islands.0 && after.1 <= islands.1 {
            *board = scratch;
            islands = after;
            removed += n;
        }
    }
    removed
}

/// Removes [`loose_copper`] of `net` until none is left; returns how many items went.
pub(crate) fn strip_loose(board: &mut Board, net: NetId) -> usize {
    let mut n = 0;
    while let Some((tracks, vias)) = loose_copper(board, net) {
        n += tracks.len() + vias.len();
        for id in tracks {
            board.remove_track(id);
        }
        for id in vias {
            board.remove_via(id);
        }
    }
    n
}

/// How many islands `net`'s copper makes, pours included.
pub(crate) fn islands_of(board: &Board, net: NetId) -> usize {
    let items: Vec<ItemRef> = board
        .net(net)
        .pads
        .iter()
        .map(|&p| ItemRef::Pad(p))
        .chain(board.tracks().filter(|(_, t)| t.net == net).map(|(id, _)| ItemRef::Track(id)))
        .chain(board.vias().filter(|(_, v)| v.net == net).map(|(id, _)| ItemRef::Via(id)))
        .collect();
    router_core::connectivity::net_islands(board, &items).len()
}

/// How many islands `net`'s pads, tracks and vias make without zone pours.
pub(crate) fn copper_islands_of(board: &Board, net: NetId) -> usize {
    let items: Vec<ItemRef> = board
        .net(net)
        .pads
        .iter()
        .map(|&p| ItemRef::Pad(p))
        .chain(board.tracks().filter(|(_, t)| t.net == net).map(|(id, _)| ItemRef::Track(id)))
        .chain(board.vias().filter(|(_, v)| v.net == net).map(|(id, _)| ItemRef::Via(id)))
        .collect();
    router_core::connectivity::copper_islands(board, &items).len()
}

/// Nets whose length or delay is measured (match groups, length windows).
fn measured_nets(board: &Board) -> std::collections::HashSet<NetId> {
    board
        .match_groups
        .iter()
        .flat_map(|g| g.nets.iter().copied().chain(g.reference))
        .chain(board.length_windows.iter().flat_map(|w| w.nets.iter().copied()))
        .collect()
}

/// The `Unfixed` tracks and vias of `net` that join nothing (see [`remove_dangling`]),
/// or `None` if there are none.
fn loose_copper(board: &Board, net: NetId) -> Option<(Vec<TrackId>, Vec<ViaId>)> {
    let areas = board.areas_of(net);
    let tracks: Vec<(TrackId, &router_core::board::Track)> = board.tracks().filter(|(_, t)| t.net == net).collect();
    if !tracks.iter().any(|(_, t)| t.fixed == FixedState::Unfixed)
        && !board.vias().any(|(_, v)| v.net == net && v.fixed == FixedState::Unfixed)
    {
        return None;
    }
    let vias: Vec<(ViaId, &router_core::board::Via)> = board.vias().filter(|(_, v)| v.net == net).collect();
    let pads = &board.net(net).pads;
    // Copper of the net other than track `skip` at `p` on `l`.
    let joined = |l: LayerId, p: Point, skip: TrackId| {
        let dot = Shape::circle(p, 0);
        tracks.iter().any(|(id, o)| *id != skip && o.layer == l && o.shape().contains_point(p))
            || vias.iter().any(|(_, v)| v.shapes.iter().any(|(vl, s)| *vl == l && s.intersects(&dot)))
            || pads.iter().any(|&q| board.pad(q).shape_on(l).is_some_and(|s| s.intersects(&dot)))
            || areas.iter().any(|a| a.layer == l && a.contains(p))
    };
    let loose_tracks: Vec<TrackId> = tracks
        .iter()
        .filter(|(id, t)| {
            t.fixed == FixedState::Unfixed && [t.seg.a, t.seg.b].iter().any(|&p| !joined(t.layer, p, *id))
        })
        .map(|(id, _)| *id)
        .collect();
    // A via joins what reaches it, layer by layer: tracks on it, pads over it, areas
    // holding it.
    let loose_vias: Vec<ViaId> = vias
        .iter()
        .filter(|(_, v)| v.fixed == FixedState::Unfixed)
        .filter(|(_, v)| {
            v.shapes
                .iter()
                .filter(|(l, s)| {
                    tracks.iter().any(|(_, t)| t.layer == *l && t.shape().intersects(s))
                        || pads.iter().any(|&q| board.pad(q).shape_on(*l).is_some_and(|ps| ps.intersects(s)))
                        || areas.iter().any(|a| a.layer == *l && a.contains(v.position))
                })
                .count()
                <= 1
        })
        .map(|(id, _)| *id)
        .collect();
    (!loose_tracks.is_empty() || !loose_vias.is_empty()).then_some((loose_tracks, loose_vias))
}

/// Breaks loops in the router's copper. Two connections that leave one pad a fraction of
/// a millimetre apart and rejoin make a sliver loop whose corners are acid traps
/// (`drc::acute_angles`) and whose copper carries nothing. Per net, `Unfixed` tracks
/// join a spanning forest (longest first) over the net's copper, with pads, vias,
/// locked tracks and T-joins as connections; a track whose ends are already joined is
/// removed, then the stubs that leaves dangling. Not for nets whose length or delay is
/// measured (pairs, match groups, length windows): their copper is accounted for.
pub(crate) fn remove_loops(board: &mut Board, nets: &[NetId]) -> usize {
    let measured = measured_nets(board);
    let mut removed = 0;
    for &net in nets {
        if measured.contains(&net) || board.diff_pair_of(net).is_some() {
            continue;
        }
        let doomed = net_loops(board, net);
        if doomed.is_empty() {
            continue;
        }
        // Kept only if the net stays as connected as it was (ends can also touch by
        // overlap, which the graph does not see).
        let count = |b: &Board| {
            let items: Vec<ItemRef> = b
                .net(net)
                .pads
                .iter()
                .map(|&p| ItemRef::Pad(p))
                .chain(b.tracks().filter(|(_, t)| t.net == net).map(|(id, _)| ItemRef::Track(id)))
                .chain(b.vias().filter(|(_, v)| v.net == net).map(|(id, _)| ItemRef::Via(id)))
                .collect();
            router_core::connectivity::islands(b, &items).len()
        };
        let before = count(board);
        let saved: Vec<router_core::board::Track> = doomed.iter().filter_map(|&t| board.remove_track(t)).collect();
        if count(board) > before {
            for t in saved {
                let _ = board.add_track(t.net, t.layer, t.seg.a, t.seg.b, t.width, t.fixed);
            }
        } else {
            removed += saved.len();
        }
    }
    removed
}

/// The tracks [`remove_loops`] would remove from `net`.
fn net_loops(board: &Board, net: NetId) -> Vec<TrackId> {
    let tracks: Vec<(TrackId, router_core::board::Track)> =
        board.tracks().filter(|(_, t)| t.net == net).map(|(id, t)| (id, t.clone())).collect();
    if !tracks.iter().any(|(_, t)| t.fixed == FixedState::Unfixed) {
        return Vec::new();
    }
    // Nodes: (layer, point) ends; pads and vias are nodes of their own.
    #[derive(Clone, Copy, PartialEq, Eq, Hash)]
    enum Node {
        End(LayerId, Point),
        Pad(router_core::ids::PadId),
        Via(ViaId),
    }
    let mut ids: HashMap<Node, usize> = HashMap::new();
    let mut parent: Vec<usize> = Vec::new();
    let mut id = |n: Node, parent: &mut Vec<usize>| {
        *ids.entry(n).or_insert_with(|| {
            parent.push(parent.len());
            parent.len() - 1
        })
    };
    fn find(parent: &mut [usize], mut x: usize) -> usize {
        while parent[x] != x {
            parent[x] = parent[parent[x]];
            x = parent[x];
        }
        x
    }
    let pads: Vec<router_core::ids::PadId> = board.net(net).pads.clone();
    let vias: Vec<(ViaId, Point, router_core::LayerSet)> =
        board.vias().filter(|(_, v)| v.net == net).map(|(id, v)| (id, v.position, v.layers)).collect();
    // What an end point touches besides tracks.
    let anchors = |l: LayerId, p: Point| -> Vec<Node> {
        let mut out = Vec::new();
        for &pd in &pads {
            let pad = board.pad(pd);
            if pad.layers.contains(l) && pad.shape_on(l).is_some_and(|s| s.contains_point(p)) {
                out.push(Node::Pad(pd));
            }
        }
        for &(v, at, layers) in &vias {
            if at == p && layers.contains(l) {
                out.push(Node::Via(v));
            }
        }
        out
    };
    let mut ends: Vec<[usize; 2]> = Vec::new();
    let mut anchored: HashMap<(LayerId, Point), bool> = HashMap::new();
    for (_, t) in &tracks {
        let mut e = [0; 2];
        for (k, p) in [t.seg.a, t.seg.b].into_iter().enumerate() {
            e[k] = id(Node::End(t.layer, p), &mut parent);
            let an = anchors(t.layer, p);
            anchored.insert((t.layer, p), !an.is_empty());
            for n in an {
                let (x, y) = (find(&mut parent, e[k]), id(n, &mut parent));
                let y = find(&mut parent, y);
                parent[x] = y;
            }
        }
        ends.push(e);
    }
    // Kept for certain: locked tracks, and tracks another track ends on (a T-join).
    let mut keep: Vec<bool> = tracks.iter().map(|(_, t)| t.fixed != FixedState::Unfixed).collect();
    for (i, (_, t)) in tracks.iter().enumerate() {
        for (j, (_, o)) in tracks.iter().enumerate() {
            if i != j && o.layer == t.layer {
                for p in [o.seg.a, o.seg.b] {
                    if p != t.seg.a && p != t.seg.b && t.seg.contains_point(p) {
                        keep[i] = true;
                        let (x, y) = (
                            find(&mut parent, ends[j][if p == o.seg.a { 0 } else { 1 }]),
                            find(&mut parent, ends[i][0]),
                        );
                        parent[x] = y;
                    }
                }
            }
        }
    }
    let union = |parent: &mut Vec<usize>, a: usize, b: usize| -> bool {
        let (x, y) = (find(parent, a), find(parent, b));
        if x == y {
            return false;
        }
        parent[x] = y;
        true
    };
    for (i, e) in ends.iter().enumerate() {
        if keep[i] {
            union(&mut parent, e[0], e[1]);
        }
    }
    let mut order: Vec<usize> = (0..tracks.len()).filter(|&i| !keep[i]).collect();
    order.sort_by_key(|&i| std::cmp::Reverse(tracks[i].1.seg.a.dist2(tracks[i].1.seg.b)));
    let mut gone = vec![false; tracks.len()];
    for i in order {
        if !union(&mut parent, ends[i][0], ends[i][1]) {
            gone[i] = true;
        }
    }
    if !gone.iter().any(|&g| g) {
        return Vec::new();
    }
    // Stubs left dangling: an unanchored end no other remaining track touches.
    loop {
        let mut degree: HashMap<(LayerId, Point), usize> = HashMap::new();
        for (i, (_, t)) in tracks.iter().enumerate() {
            if !gone[i] {
                *degree.entry((t.layer, t.seg.a)).or_default() += 1;
                *degree.entry((t.layer, t.seg.b)).or_default() += 1;
            }
        }
        let tee = |l: LayerId, p: Point| {
            tracks
                .iter()
                .enumerate()
                .any(|(j, (_, o))| !gone[j] && o.layer == l && o.seg.contains_point(p) && o.seg.a != p && o.seg.b != p)
        };
        // Only ends a removed track left bare (a track ending in a pour is deliberate).
        let bared: std::collections::HashSet<(LayerId, Point)> = tracks
            .iter()
            .enumerate()
            .filter(|&(i, _)| gone[i])
            .flat_map(|(_, (_, t))| [(t.layer, t.seg.a), (t.layer, t.seg.b)])
            .collect();
        let loose: Vec<usize> = tracks
            .iter()
            .enumerate()
            .filter(|&(i, (_, t))| {
                !gone[i]
                    && !keep[i]
                    && [t.seg.a, t.seg.b].into_iter().any(|p| {
                        bared.contains(&(t.layer, p))
                            && degree[&(t.layer, p)] == 1
                            && !anchored[&(t.layer, p)]
                            && !tee(t.layer, p)
                    })
            })
            .map(|(i, _)| i)
            .collect();
        let changed = !loose.is_empty();
        for i in loose {
            gone[i] = true;
        }
        if !changed {
            break;
        }
    }
    tracks.iter().enumerate().filter(|&(i, _)| gone[i]).map(|(_, (tid, _))| *tid).collect()
}

/// Removes vias of `nets` that connect copper on at most one layer (never ground or plane
/// nets, whose lone vias are deliberate stitching / plane drops).
pub(crate) fn remove_redundant_vias(board: &mut Board, nets: &[NetId]) -> usize {
    let mut touch: HashMap<(NetId, Point), Vec<LayerId>> = HashMap::new();
    for (_, t) in board.tracks() {
        touch.entry((t.net, t.seg.a)).or_default().push(t.layer);
        touch.entry((t.net, t.seg.b)).or_default().push(t.layer);
    }
    // A fanout's supply drop with nothing of its net on any other layer (no plane, no
    // zone there, and the router never used it) is dead copper: it goes too, and the tidy
    // then strips its dangling dog-bone. Signal escapes stay (they are terminals).
    let dead_drop = |v: &router_core::board::Via| {
        v.fixed == FixedState::EscapeLocked
            && board.net(v.net).kind.is_supply()
            && !board.areas_of(v.net).iter().any(|a| v.layers.contains(a.layer) && a.contains(v.position))
    };
    let doomed: Vec<(ViaId, bool)> = board
        .vias()
        .filter(|(_, v)| (v.fixed == FixedState::Unfixed || dead_drop(v)) && nets.contains(&v.net))
        .filter(|(_, v)| board.net(v.net).kind != NetKind::Ground && !is_plane_net(board, v.net))
        .filter(|(_, v)| {
            let mut layers = touch.get(&(v.net, v.position)).cloned().unwrap_or_default();
            for &p in &board.net(v.net).pads {
                let pad = board.pad(p);
                layers.extend(
                    pad.layers.iter().filter(|&l| pad.shape_on(l).is_some_and(|s| s.contains_point(v.position))),
                );
            }
            layers.sort_by_key(|l| l.0);
            layers.dedup();
            layers.len() <= 1
        })
        .map(|(id, v)| (id, dead_drop(v)))
        .collect();
    for &(v, drop) in &doomed {
        let via = board.via(v).clone();
        board.remove_via(v);
        if drop {
            // Its dog-bone: locked pieces from the via back towards the ball, while
            // nothing else of the net meets them.
            for l in via.layers.iter() {
                let mut at = via.position;
                loop {
                    let here: Vec<TrackId> = board
                        .tracks()
                        .filter(|(_, t)| t.net == via.net && t.layer == l && (t.seg.a == at || t.seg.b == at))
                        .map(|(id, _)| id)
                        .collect();
                    let [t] = here[..] else { break };
                    let tr = board.track(t);
                    if tr.fixed != FixedState::EscapeLocked {
                        break;
                    }
                    let next = if tr.seg.a == at { tr.seg.b } else { tr.seg.a };
                    board.remove_track(t);
                    let on_pad = board
                        .net(via.net)
                        .pads
                        .iter()
                        .any(|&p| board.pad(p).shape_on(l).is_some_and(|s| s.contains_point(next)));
                    if on_pad {
                        break;
                    }
                    at = next;
                }
            }
        }
    }
    doomed.len()
}

/// Step vector of a track leaving `corner`.
fn away(corner: Point, other: Point) -> Option<Point> {
    let (dx, dy) = DIRS[dir_of(other - corner)?];
    Some(Point::new(dx, dy))
}

/// Chamfers 90° corners between two tracks of the same net, layer and width: both
/// unfixed, or one of them the end of a locked escape (the fanout's own copper, which
/// keeps its state and loses the chamfer's length at that end; never user-locked copper).
pub(crate) fn mitre(board: &mut Board, nets: &[NetId], snap: Coord) -> (usize, usize) {
    let mut ends: HashMap<(NetId, LayerId, Point), Vec<TrackId>> = HashMap::new();
    for (id, t) in board.tracks() {
        if nets.contains(&t.net) {
            ends.entry((t.net, t.layer, t.seg.a)).or_default().push(id);
            ends.entry((t.net, t.layer, t.seg.b)).or_default().push(id);
        }
    }
    let mut corners: Vec<(Point, TrackId, TrackId)> = ends
        .iter()
        .filter(|(_, ids)| ids.len() == 2)
        .map(|(&(_, _, p), ids)| (p, ids[0].min(ids[1]), ids[0].max(ids[1])))
        .collect();
    corners.sort_by_key(|&(p, a, b)| (a, b, p.x, p.y));
    let vias: Vec<(NetId, Point)> = board.vias().map(|(_, v)| (v.net, v.position)).collect();
    let (mut done, mut kept) = (0, 0);
    for (v, ta, tb) in corners {
        let (Some(a), Some(b)) = (board.get_track(ta).cloned(), board.get_track(tb).cloned()) else { continue };
        let movable = |f: FixedState| matches!(f, FixedState::Unfixed | FixedState::EscapeLocked);
        if !movable(a.fixed)
            || !movable(b.fixed)
            || (a.fixed == FixedState::EscapeLocked && b.fixed == FixedState::EscapeLocked)
            || a.width != b.width
        {
            continue;
        }
        if vias.contains(&(a.net, v))
            || board
                .net(a.net)
                .pads
                .iter()
                .any(|&p| board.pad(p).shape_on(a.layer).is_some_and(|s| s.contains_point(v)))
        {
            continue;
        }
        let far_a = if a.seg.a == v { a.seg.b } else { a.seg.a };
        let far_b = if b.seg.a == v { b.seg.b } else { b.seg.a };
        let (Some(ua), Some(ub)) = (away(v, far_a), away(v, far_b)) else { continue };
        if ua.x * ub.x + ua.y * ub.y != 0 {
            continue; // not a right angle
        }
        // Chamfer length in direction steps (a diagonal step is √2 long), up to 3 widths and
        // under half of either track, on the output grid.
        let steps_a = (far_a - v).x.abs().max((far_a - v).y.abs());
        let steps_b = (far_b - v).x.abs().max((far_b - v).y.abs());
        let mut c = (3 * a.width).min(steps_a * 9 / 20).min(steps_b * 9 / 20) / snap * snap;
        let mut placed = false;
        while c >= (a.width / 2).max(snap) {
            let (pa, pb) = (v + ua * c, v + ub * c);
            let shape = Shape::track(pa, pb, a.width);
            let blocked = board
                .clearance_conflicts(&shape, a.layer, Some(a.net), ProbeKind::Track)
                .into_iter()
                .any(|it| it != ItemRef::Track(ta) && it != ItemRef::Track(tb));
            if !blocked {
                board.remove_track(ta);
                board.remove_track(tb);
                let _ = board.add_track(a.net, a.layer, far_a, pa, a.width, a.fixed);
                let _ = board.add_track(a.net, a.layer, pa, pb, a.width, FixedState::Unfixed);
                let _ = board.add_track(a.net, a.layer, pb, far_b, a.width, b.fixed);
                placed = true;
                break;
            }
            c = c / 2 / snap * snap;
        }
        if placed { done += 1 } else { kept += 1 }
    }
    (done, kept)
}

/// Reshapes acute (45°) junctions of unfixed tracks so no angle under 90° is left:
/// * a corner between an axis-aligned and a diagonal track is cut by a chord square to the
///   axis-aligned one (angles 90° and 135°);
/// * a track ending at 45° on another (a T-join) is bent to arrive square to it (the joint
///   at 90°, the bend at 135°).
///
/// Differential-pair nets are left alone: their legs are phase-matched to the picosecond.
/// Every new piece is clearance-checked against everything but the tracks it replaces.
pub(crate) fn fix_acute(board: &mut Board, nets: &[NetId], snap: Coord) -> usize {
    let pair_nets: Vec<NetId> = board.diff_pairs().flat_map(|(_, p)| [p.p, p.n]).collect();
    let warnings = router_core::drc::acute_angles(board);
    let mut fixed = 0;
    for w in warnings {
        let (ItemRef::Track(ta), Some(ItemRef::Track(tb))) = (w.a, w.b) else { continue };
        let (Some(a), Some(b)) = (board.get_track(ta).cloned(), board.get_track(tb).cloned()) else { continue };
        let v = w.location;
        if !nets.contains(&a.net) || pair_nets.contains(&a.net) || a.layer != b.layer {
            continue;
        }
        let end_a = a.seg.a == v || a.seg.b == v;
        let end_b = b.seg.a == v || b.seg.b == v;
        let (layer, net) = (a.layer, a.net);
        let clear = |board: &Board, from: Point, to: Point, width: Coord, ids: &[TrackId]| {
            board
                .clearance_conflicts(&Shape::track(from, to, width), layer, Some(net), ProbeKind::Track)
                .iter()
                .all(|it| matches!(it, ItemRef::Track(t) if ids.contains(t)))
        };
        let steps = |d: Point| d.x.abs().max(d.y.abs());
        let movable = |t: &router_core::board::Track| t.fixed == FixedState::Unfixed;
        // Copper of the net at `v` besides the two tracks (a third track, a zone): a chord
        // would cut it off, so only a lone pair of tracks is cut.
        let others = board.query_rect(layer, router_core::Rect::from_center(v, 1, 1)).any(|it| {
            it != ItemRef::Track(ta)
                && it != ItemRef::Track(tb)
                && board.item_net(it) == Some(net)
                && board.item_shape(it, layer).is_some_and(|sh| sh.intersects(&Shape::circle(v, 0)))
        }) || board.zones().any(|(_, z)| z.net == net && z.layer == layer && z.outline.contains(v));
        if end_a && end_b && !others && movable(&a) && movable(&b) && a.width == b.width {
            // Corner of two movable tracks.
            let far_a = if a.seg.a == v { a.seg.b } else { a.seg.a };
            let far_b = if b.seg.a == v { b.seg.b } else { b.seg.a };
            let (Some(ua), Some(ub)) = (away(v, far_a), away(v, far_b)) else { continue };
            let room = steps(far_a - v).min(steps(far_b - v)) - snap;
            let mut c = (2 * a.width).min(room) / snap * snap;
            while c >= (a.width / 2).max(snap) {
                let (pa, pb) = (v + ua * c, v + ub * c);
                if clear(board, pa, pb, a.width, &[ta, tb]) {
                    board.remove_track(ta);
                    board.remove_track(tb);
                    let _ = board.add_track(a.net, a.layer, far_a, pa, a.width, FixedState::Unfixed);
                    let _ = board.add_track(a.net, a.layer, pa, pb, a.width, FixedState::Unfixed);
                    let _ = board.add_track(a.net, a.layer, pb, far_b, a.width, FixedState::Unfixed);
                    fixed += 1;
                    break;
                }
                c = c / 2 / snap * snap;
            }
        } else if (end_a && movable(&a)) || (end_b && movable(&b)) {
            // T-join (`stub` ends on `host`'s interior), or a corner with one leg locked:
            // the movable `stub` is bent to meet `host` square, short of a locked end.
            let ((ts, stub), host) = if end_a && movable(&a) { ((ta, a), b) } else { ((tb, b), a) };
            let far = if stub.seg.a == v { stub.seg.b } else { stub.seg.a };
            let Some(us) = away(v, far) else { continue };
            // The host direction the stub makes 45° with.
            let Some(h) = [host.seg.a, host.seg.b].into_iter().filter_map(|e| away(v, e)).find(|h| h.dot(us) > 0)
            else {
                continue;
            };
            let host_end = if away(v, host.seg.a) == Some(h) { host.seg.a } else { host.seg.b };
            let diag_stub = us.x != 0 && us.y != 0;
            let mut c = (2 * stub.width).min(steps(far - v) - snap) / (2 * snap) * (2 * snap);
            while c >= (stub.width / 2).max(2 * snap) {
                let ps = v + us * c;
                // Square onto the host: straight across for a diagonal stub on an axis-aligned
                // host, half-way back along the diagonal otherwise.
                let q = if diag_stub { v + h * c } else { v + h * (c / 2) };
                if steps(q - v) < steps(host_end - v) && clear(board, ps, q, stub.width, &[ts]) {
                    board.remove_track(ts);
                    let _ = board.add_track(stub.net, stub.layer, far, ps, stub.width, FixedState::Unfixed);
                    let _ = board.add_track(stub.net, stub.layer, ps, q, stub.width, FixedState::Unfixed);
                    fixed += 1;
                    break;
                }
                c = c / 2 / (2 * snap) * (2 * snap);
            }
        }
    }
    fixed
}

/// Mitres 90° corners and removes redundant vias on `nets` (all nets when `None`).
/// Computed points stay on the `snap` grid.
pub fn optimize(board: &mut Board, nets: Option<&[NetId]>, snap: Coord) -> OptimizeReport {
    optimize_on(board, nets, snap, None)
}

/// [`optimize`]; with the routing `lattice` (pitch, origin), branches the simple routes
/// of [`rejoin_branches`] leave are then searched pad to pad on it
/// (`branches::reroute_branches`), before the straightening and the mitres.
pub fn optimize_on(
    board: &mut Board,
    nets: Option<&[NetId]>,
    snap: Coord,
    lattice: Option<(Coord, Point)>,
) -> OptimizeReport {
    // Its passes judge many copies of the board; each zone is poured again only where
    // what it reads changed (the stage moves no pad, zone or rule).
    router_core::memo::with_memo(|| optimize_passes(board, nets, snap, lattice))
}

fn optimize_passes(
    board: &mut Board,
    nets: Option<&[NetId]>,
    snap: Coord,
    lattice: Option<(Coord, Point)>,
) -> OptimizeReport {
    let all: Vec<NetId> = match nets {
        Some(n) => n.to_vec(),
        None => board.nets().map(|(id, _)| id).collect(),
    };
    let vias_removed = remove_redundant_vias(board, &all);
    let doubled_removed = tidy(board, &all);
    // After the via pass: a loop's removal can leave a via with track ends on one layer
    // that still joins copper by overlap, which that pass would take for redundant.
    let loop_tracks_removed = remove_loops(board, &all);
    let acute_fixed = fix_acute(board, &all, snap.max(1));
    // A reshaped acute corner can leave a T-join on locked escape copper and the escape's
    // end past it dangling; trimming that leaves corners to mitre.
    let doubled_removed = doubled_removed + tidy(board, &all);
    let rejoined = rejoin_branches(board, &all, snap.max(1));
    let branches_rerouted =
        lattice.map_or(0, |(pitch, origin)| crate::branches::reroute_branches(board, &all, snap.max(1), pitch, origin));
    let (vias_removed, doubled_removed) = if rejoined + branches_rerouted > 0 {
        // A via left joining one layer, and straight pieces to merge.
        (vias_removed + remove_redundant_vias(board, &all), doubled_removed + tidy(board, &all))
    } else {
        (vias_removed, doubled_removed)
    };
    let straightened = straighten(board, &all, snap.max(1));
    let dejogged = dejog(board, &all, snap.max(1));
    let mut overlaps_removed = crate::overlaps::merge_overlaps(board, &all, snap.max(1));
    let (corners_mitred, corners_kept) = mitre(board, &all, snap.max(1));
    // Again on the mitred board: chamfered corners (the net's own and its neighbours')
    // leave room a square corner took. It adds no square corner, so nothing to mitre.
    let dejogged = dejogged + dejog(board, &all, snap.max(1));
    // A chamfer can leave a sliver piece on the grid's last step.
    overlaps_removed += crate::overlaps::merge_overlaps(board, &all, snap.max(1));
    // Last, once nothing reshapes the joins: steps lying inside a pad or via.
    let dangling_removed = remove_dangling(board, &all);
    let anchor_stubs_removed = trim_anchor_stubs(board, &all, snap.max(1));
    // Once every chain is final: ground drops a supply pour's edge would wrap round.
    let drops_slid = crate::wrap::slide_wrapped_drops(board, &all, snap.max(1));
    let widened = crate::widen::widen_narrowed(board, &all);
    OptimizeReport {
        corners_mitred,
        corners_kept,
        vias_removed,
        acute_fixed,
        loop_tracks_removed,
        dangling_removed,
        doubled_removed,
        straightened,
        dejogged,
        rejoined,
        branches_rerouted,
        widened,
        overlaps_removed,
        anchor_stubs_removed,
        drops_slid,
    }
}

/// A branch of a net: unfixed tracks on one layer running from a junction to a pad.
pub(crate) struct Branch {
    /// Length (nm).
    pub len: f64,
    /// The tracks, from the junction to the pad.
    pub tracks: Vec<TrackId>,
    pub layer: LayerId,
    /// The pad the branch ends on.
    pub pad: router_core::ids::PadId,
    /// The widest of its tracks.
    pub width: Coord,
}

/// Branches of `net` leaving `p` (on the via's layers, or on every layer with track ends
/// there) that run, through no via, pad or fork, to a pad of the net, wholly of unfixed
/// tracks; shortest first.
pub(crate) fn branches_to_pads(board: &Board, net: NetId, p: Point) -> Vec<Branch> {
    let mut cands: Vec<Branch> = Vec::new();
    let starts: Vec<(TrackId, LayerId)> = board
        .tracks()
        .filter(|(_, t)| t.net == net && (t.seg.a == p || t.seg.b == p))
        .map(|(id, t)| (id, t.layer))
        .collect();
    for &(t0, layer) in &starts {
        let (mut ids, mut cur, mut t) = (Vec::new(), p, t0);
        let end = loop {
            ids.push(t);
            let seg = board.track(t).seg;
            let next = if seg.a == cur { seg.b } else { seg.a };
            let on_item = board.vias().any(|(_, v)| v.net == net && v.position == next)
                || board
                    .net(net)
                    .pads
                    .iter()
                    .any(|&pd| board.pad(pd).shape_on(layer).is_some_and(|s| s.contains_point(next)));
            let more: Vec<TrackId> = board
                .tracks()
                .filter(|(id, x)| *id != t && x.net == net && x.layer == layer && (x.seg.a == next || x.seg.b == next))
                .map(|(id, _)| id)
                .collect();
            if on_item || more.len() != 1 || ids.len() > 64 || ids.contains(&more[0]) {
                break next;
            }
            (cur, t) = (next, more[0]);
        };
        let Some(&pad) = board
            .net(net)
            .pads
            .iter()
            .find(|&&pd| board.pad(pd).shape_on(layer).is_some_and(|s| s.contains_point(end)))
        else {
            continue;
        };
        if ids.iter().any(|&x| board.track(x).fixed != FixedState::Unfixed) {
            continue;
        }
        let len: f64 = ids.iter().map(|&x| board.track(x).seg.length()).sum();
        let width = ids.iter().map(|&x| board.track(x).width).max().unwrap_or(0);
        cands.push(Branch { len, tracks: ids, layer, pad, width });
    }
    cands.sort_by(|x, y| x.len.total_cmp(&y.len));
    cands
}

/// Rule 11 of the layout review (signals branch only at pads; supply nets at pads or
/// vias): where a net branches at a free point or a via, the shortest branch running from
/// there to a pad of the net is taken off and that pad joined instead to the nearest pad
/// of the net in the other piece, by the first legal simple route
/// (`drc::layout::simple_routes`, `route_legal`). Plain nets only (no delay, length or
/// return path to keep), unfixed branch copper, the new route at most half as long again
/// as the branch (plus 0.5 mm); kept only if the net stays as connected (with and
/// without pours) and the board's branch warnings go down with no other layout warning
/// up (except jogs, which the straightening after it takes). Simple routes only: on a
/// dense board most such pads have no 0–2-bend route to another pad of their net.
pub fn rejoin_branches(board: &mut Board, nets: &[NetId], snap: Coord) -> usize {
    use router_core::drc::{ViolationKind as K, layout};
    if !board.partitions.is_empty() {
        return 0;
    }
    let counts = |b: &Board| {
        let mut m: std::collections::BTreeMap<K, usize> = Default::default();
        for v in layout::router_layout_rules(b) {
            *m.entry(v.kind).or_default() += 1;
        }
        m
    };
    let branchy = |m: &std::collections::BTreeMap<K, usize>| {
        m.get(&K::BranchOffPad).copied().unwrap_or(0) + m.get(&K::PowerBranch).copied().unwrap_or(0)
    };
    let mut done = 0;
    let points: Vec<(NetId, Point)> = layout::branch_rules(board, nets)
        .into_iter()
        .filter(|v| matches!(v.kind, K::BranchOffPad | K::PowerBranch) && !v.message.contains(" apart "))
        .filter_map(|v| board.item_net(v.a).map(|n| (n, v.location)))
        .filter(|&(n, _)| nets.contains(&n) && !layout::high_speed(board, n) && !layout::tuned(board, n))
        .collect();
    for (net, p) in points {
        let base = counts(board);
        let base_branch = branchy(&base);
        let cands = branches_to_pads(board, net, p);
        let before = (islands_of(board, net), copper_islands_of(board, net));
        'cand: for Branch { len, tracks: ids, layer, pad, width } in cands {
            let from = board.pad(pad).position;
            let mut targets: Vec<(Coord, router_core::ids::PadId)> = board
                .net(net)
                .pads
                .iter()
                .filter(|&&pd| pd != pad && board.pad(pd).shape_on(layer).is_some())
                .map(|&pd| {
                    let q = board.pad(pd).position;
                    ((q.x - from.x).abs().max((q.y - from.y).abs()), pd)
                })
                .collect();
            targets.sort();
            for &(_, target) in targets.iter().take(4) {
                let to = board.pad(target).position;
                let Some(route) = layout::simple_routes(from, to, snap, width).into_iter().find(|r| {
                    let l: f64 = r.windows(2).map(|w| w[0].dist(w[1])).sum();
                    l <= 1.5 * len + 500_000.0 && layout::route_legal(board, net, layer, width, &ids, r)
                }) else {
                    continue;
                };
                let saved = board.clone();
                for &t in &ids {
                    board.remove_track(t);
                }
                let mut ok = true;
                for w in route.windows(2) {
                    ok &= board.add_track(net, layer, w[0], w[1], width, FixedState::Unfixed).is_ok();
                }
                let after = ok.then(|| counts(board));
                let better = after.as_ref().is_some_and(|m| {
                    branchy(m) < base_branch
                        && m.iter().all(|(k, &n)| {
                            matches!(k, K::BranchOffPad | K::PowerBranch | K::ExtraBends)
                                || n <= base.get(k).copied().unwrap_or(0)
                        })
                });
                if better && (islands_of(board, net), copper_islands_of(board, net)) == before {
                    done += 1;
                    break 'cand;
                }
                *board = saved;
            }
        }
    }
    done
}

/// Rule 7 of the layout review ("jogs"): each chain of a plain net (no delay, length or
/// return path to keep; [`router_core::drc::layout::plain_chains`]) with more bends than
/// its ends need is rebuilt by the simplest route that is legal: straight, then one 45°
/// bend, then two ([`simple_routes`]), kept only with fewer bends than before. Only
/// chains wholly of unfixed tracks of one width, at least the class width (a necked track
/// stays where its neck is), on boards without partitions. Every new track is
/// clearance-probed (all but the chain's own tracks), kept off the board edge, crosses no
/// other copper of its net, and meets the copper at its ends at 90° or more (45° at a pad
/// or via, as `PowerBranch` asks); the net
/// must stay as connected (with and without pours), other nets' pours nearby may not
/// be cut apart (more pieces in `pours::window_shape`'s window and more islands of their nets)
/// and thermal pads within
/// [`STRAIGHTEN_THERMAL_REACH`] their spokes (`drc::starved_thermals_in`), else it is
/// restored.
pub fn straighten(board: &mut Board, nets: &[NetId], snap: Coord) -> usize {
    straighten_by(board, nets, snap, router_core::drc::layout::simpler_route)
}

/// [`straighten`] by routes that do not turn inside the pads they end in: on a signal net
/// that is a strict tee, which nothing after a finished board's stages would take out.
pub(crate) fn straighten_off_pads(board: &mut Board, nets: &[NetId], snap: Coord) -> usize {
    straighten_by(board, nets, snap, router_core::drc::layout::simpler_route_off_pads)
}

/// What gives a chain a simpler route.
type Simpler = fn(
    &Board,
    &router_core::drc::layout::PlainChain,
    Coord,
    Option<&router_core::drc::SpokeGuard>,
) -> Option<Vec<Point>>;

fn straighten_by(board: &mut Board, nets: &[NetId], snap: Coord, simpler: Simpler) -> usize {
    if !board.partitions.is_empty() {
        return 0;
    }
    let areas = board.copper_areas();
    let mut done = 0;
    let mut spokes: Option<Option<router_core::drc::SpokeGuard>> = None;
    for chain in router_core::drc::layout::plain_chains(board) {
        let net = chain.net;
        if !nets.contains(&net) || chain.pts.len() < 3 {
            continue;
        }
        let (bends, least) = router_core::drc::layout::bends(&chain.pts);
        if bends <= least {
            continue;
        }
        let width = board.track(chain.tracks[0]).width;
        if chain.tracks.iter().any(|&t| board.track(t).fixed != FixedState::Unfixed || board.track(t).width != width)
            || width < board.rules.class(board.class_of(Some(net))).rule(chain.layer).trace_width
        {
            continue;
        }
        // Thermal spokes pads cannot spare: a detour round one stays (taken once, lazily).
        let guard = spokes.get_or_insert_with(|| {
            let g = router_core::drc::SpokeGuard::new(board);
            (!g.is_empty()).then_some(g)
        });
        let Some(route) = simpler(board, &chain, snap, guard.as_ref()) else {
            continue;
        };
        if router_core::drc::layout::bends(&route).0 >= bends {
            continue;
        }
        let before = (islands_of(board, net), copper_islands_of(board, net));
        // Other nets' pours nearby are not cut apart (pieces in the dejog's window, then
        // the nets' islands) and thermal pads near the route keep their spokes (a
        // straighter track beside a pad can take one, or cut a pour's neck). New slivers
        // are not refused: that left three times as many chains bent on a real board as it
        // saved slivers.
        let window = Rect::from_points(chain.pts.iter().chain(&route).copied()).expect("points");
        let pours = window.inflate(DEJOG_POUR_MARGIN);
        let pads = window.inflate(STRAIGHTEN_THERMAL_REACH);
        let others = |b: &Board| {
            let masks = crate::pours::window_masks(b, &areas, net, chain.layer, pours);
            (crate::pours::window_shape(b, &areas, &masks), router_core::drc::starved_thermals_in(b, Some(pads)).len())
        };
        let others_before = others(board);
        let saved = board.clone();
        for &t in &chain.tracks {
            board.remove_track(t);
        }
        let mut ok = true;
        for w in route.windows(2) {
            ok &= board.add_track(net, chain.layer, w[0], w[1], width, FixedState::Unfixed).is_ok();
        }
        if ok && (islands_of(board, net), copper_islands_of(board, net)) == before && {
            let ((_, _, p0), t0) = others_before;
            let ((_, _, p1), t1) = others(board);
            // More pieces in the window: judged on the whole board, the pours' nets as
            // connected as before (a piece cut off locally may still join round about).
            t1 <= t0
                && (p1 <= p0
                    || areas
                        .iter()
                        .filter(|a| {
                            a.zone.is_some()
                                && a.net != net
                                && a.layer == chain.layer
                                && a.outline.bbox().intersects(&pours)
                        })
                        .map(|a| a.net)
                        .collect::<BTreeSet<NetId>>()
                        .into_iter()
                        .all(|n| islands_of(board, n) <= islands_of(&saved, n)))
        } {
            done += 1;
        } else {
            *board = saved;
        }
    }
    done
}

/// How far round a straightened chain thermal pads are judged for starved spokes.
const STRAIGHTEN_THERMAL_REACH: Coord = 1_500_000;

/// Widest window around a jog, in chain segments on each side.
const DEJOG_REACH: usize = 6;
/// A dejogged chain may grow by this much.
const DEJOG_SLACK: f64 = 100_000.0;

/// How far round a dejogged piece other nets' pours are judged
/// (`pours::window_shape`).
const DEJOG_POUR_MARGIN: Coord = 2_000_000;

/// A run of a chain [`dejog`] works on: collinear tracks of one width and lock merged.
struct JogSeg {
    width: Coord,
    movable: bool,
    /// The board tracks it stands for (none: new copper).
    ids: Vec<TrackId>,
}

/// Layout rule "no jogs" (the board checker's `TRACK_JOGS`; `drc::layout::jogs_of`): in
/// the chains of nets without delay, length or return path to keep, the segments around
/// each jog are replaced by the simplest octilinear route between the same two points
/// (straight, one 45° bend, two: `drc::layout::simple_routes`), the window widening up
/// to [`DEJOG_REACH`] segments on each side, smallest first. Every jog of a chain is
/// tried, again after each change, so a staircase of lattice steps goes in one window
/// and a jog that cannot go does not hold up the rest. A window covers unfixed tracks
/// only (locked pieces of a chain stay); across a width step the replacement takes the
/// widest width there (never narrowing copper). A replacement is kept only if the chain
/// then has fewer jogs, no turn sharper than 90° where it changed, no more square
/// corners, no crossing of its own, the new piece is clear
/// (`drc::layout::route_legal`), the chain grows by at most [`DEJOG_SLACK`], and, laid
/// on the board, other nets' pours nearby get no more slivers, necks or pieces
/// (`pours::window_shape`) and the net stays as connected (else it is taken back). Returns the
/// jogs taken out.
pub fn dejog(board: &mut Board, nets: &[NetId], snap: Coord) -> usize {
    use router_core::drc::layout::{jogs_of, merged_polyline, route_legal, simple_routes};
    if !board.partitions.is_empty() {
        return 0;
    }
    let no_arc = |_: usize| false;
    let jog_count = |p: &[Point]| jogs_of(&merged_polyline(p, &no_arc)).len();
    let len = |p: &[Point]| p.windows(2).map(|w| w[0].dist(w[1])).sum::<f64>();
    // A turn past 90° at vertex `k` of `p`.
    let sharp_at = |p: &[Point], k: usize| k >= 1 && k + 1 < p.len() && (p[k] - p[k - 1]).dot(p[k + 1] - p[k]) < 0;
    // Segment `k` of `p` (from `p[k]`) crosses a segment of `p` it does not share an end with.
    let crosses_at = |p: &[Point], k: usize| {
        let s = router_core::geom::Segment::new(p[k], p[k + 1]);
        (0..p.len() - 1).any(|j| {
            j + 1 != k && j != k && j != k + 1 && s.intersects(&router_core::geom::Segment::new(p[j], p[j + 1]))
        })
    };
    // Square corners (the mitre after this may not find room for their chamfers).
    let square = |p: &[Point]| p.windows(3).filter(|w| (w[1] - w[0]).dot(w[2] - w[1]) == 0).count();
    let collinear = |u: Point, v: Point| u.cross(v) == 0 && u.dot(v) > 0;
    let areas = board.copper_areas();
    let mut done = 0;
    for chain in router_core::drc::layout::plain_chains(board) {
        let net = chain.net;
        if !nets.contains(&net) || chain.tracks.is_empty() || board.diff_pair_of(net).is_some() {
            continue;
        }
        let start = jog_count(&chain.pts);
        if start == 0 {
            continue;
        }
        // The chain as runs: vertex k starts run k.
        let mut pts: Vec<Point> = vec![chain.pts[0]];
        let mut segs: Vec<JogSeg> = Vec::new();
        for (k, &t) in chain.tracks.iter().enumerate() {
            let tr = board.track(t);
            let (a, b) = (chain.pts[k], chain.pts[k + 1]);
            let movable = tr.fixed == FixedState::Unfixed;
            if let Some(last) = segs.last_mut() {
                let n = pts.len();
                if last.width == tr.width && last.movable == movable && collinear(pts[n - 1] - pts[n - 2], b - a) {
                    last.ids.push(t);
                    pts[n - 1] = b;
                    continue;
                }
            }
            segs.push(JogSeg { width: tr.width, movable, ids: vec![t] });
            pts.push(b);
        }
        let old_len = len(&pts);
        let islands = (islands_of(board, net), copper_islands_of(board, net));
        // Replacements tried on the board and taken back.
        let mut refused: Vec<Vec<Point>> = Vec::new();
        let mut count = start;
        'pass: while count > 0 {
            let merged = merged_polyline(&pts, &no_arc);
            for (mi, _) in jogs_of(&merged) {
                // The jog's middle segment in run vertices.
                let Some(wi) = pts.iter().position(|&p| p == merged[mi]) else { continue };
                let Some(wj) = pts.iter().skip(wi + 1).position(|&p| p == merged[mi + 1]).map(|j| j + wi + 1) else {
                    continue;
                };
                let mut windows: Vec<(usize, usize)> = (0..=DEJOG_REACH)
                    .flat_map(|l| (0..=DEJOG_REACH).map(move |r| (l, r)))
                    .map(|(l, r)| (wi.saturating_sub(1 + l), (wj + 1 + r).min(pts.len() - 1)))
                    .collect();
                windows.sort_by_key(|&(s, e)| (e - s, s));
                windows.dedup();
                for (s, e) in windows {
                    // Across a width step the replacement takes the widest (never narrowing
                    // copper; the probe says whether it fits).
                    let width = segs[s..e].iter().map(|g| g.width).max().unwrap_or(0);
                    if segs[s..e].iter().any(|g| !g.movable) {
                        continue;
                    }
                    let own: Vec<TrackId> = segs.iter().flat_map(|g| g.ids.iter().copied()).collect();
                    for r in simple_routes(pts[s], pts[e], snap, width) {
                        let mut cand: Vec<Point> = pts[..s].to_vec();
                        cand.extend_from_slice(&r);
                        cand.extend_from_slice(&pts[e + 1..]);
                        let span = s..s + r.len();
                        let left = jog_count(&cand);
                        if left >= count
                            || refused.contains(&r)
                            || span.clone().any(|k| sharp_at(&cand, k))
                            || square(&cand) > square(&pts)
                            || span.clone().take(r.len() - 1).any(|k| crosses_at(&cand, k))
                            || len(&cand) > old_len + DEJOG_SLACK
                            || !route_legal(board, net, chain.layer, width, &own, &r)
                        {
                            continue;
                        }
                        // Judged on the board: other nets' pours nearby keep their shape (no
                        // more slivers, necks or pieces) and the net stays as connected.
                        let window = Rect::from_points(pts[s..=e].iter().chain(&r).copied())
                            .expect("points")
                            .inflate(DEJOG_POUR_MARGIN);
                        let masks = crate::pours::window_masks(board, &areas, net, chain.layer, window);
                        let pour_before = crate::pours::window_shape(board, &areas, &masks);
                        let saved = board.clone();
                        for g in &segs[s..e] {
                            for &t in &g.ids {
                                board.remove_track(t);
                            }
                        }
                        let new: Option<Vec<JogSeg>> = r
                            .windows(2)
                            .map(|w| {
                                let id =
                                    board.add_track(net, chain.layer, w[0], w[1], width, FixedState::Unfixed).ok()?;
                                Some(JogSeg { width, movable: true, ids: vec![id] })
                            })
                            .collect();
                        let ch = crate::pours::Changes::of(&saved, board, net);
                        let after = crate::pours::window_after(&saved, board, &areas, &masks, &ch);
                        let pour_after = crate::pours::window_shape(board, &areas, &after);
                        let kept = new.filter(|_| {
                            pour_after.0 <= pour_before.0
                                && pour_after.1 <= pour_before.1
                                && pour_after.2 <= pour_before.2
                                && (islands_of(board, net), copper_islands_of(board, net)) == islands
                        });
                        let Some(new) = kept else {
                            *board = saved;
                            refused.push(r);
                            continue;
                        };
                        segs.splice(s..e, new);
                        pts = cand;
                        done += count - left;
                        count = left;
                        continue 'pass;
                    }
                }
            }
            break;
        }
    }
    done
}

#[cfg(test)]
mod tests {
    use super::*;
    use router_core::board::{Footprint, FootprintPin, Padstack, Placement};
    use router_core::connectivity::ratsnest;
    use router_core::rules::{LayerRule, NetClass, Rules};
    use router_core::units::UM;
    use router_core::{Polygon, Rect, Stackup};

    fn mm(x: f64, y: f64) -> Point {
        Point::new((x * 1e6).round() as Coord, (y * 1e6).round() as Coord)
    }

    /// A one-pad part on `layer` at `at`, joined to `net`.
    fn pad(b: &mut Board, name: &str, at: Point, layer: LayerId, net: NetId) {
        let ps = b.add_padstack(Padstack::smd(format!("p{name}"), layer, Shape::circle(Point::ORIGIN, 150 * UM)));
        let fp = b.add_footprint(Footprint {
            name: name.into(),
            pins: vec![FootprintPin { name: "1".into(), padstack: ps, offset: Point::ORIGIN, rotation_mdeg: 0 }],
            courtyard: None,
        });
        let c = b.place_component(name, fp, Placement::front(at, 0)).unwrap();
        let pad = b.component(c).pads[0];
        b.connect_pad(pad, net).unwrap();
    }

    /// A pair leg laid back along its escape to a breakout via on it: the router's copy of
    /// the doubled piece and the escape's stub past the via go, the net stays connected,
    /// and the rest of the escape stays locked. A leg that leaves the escape's end is left
    /// alone.
    #[test]
    fn pair_escape_doubled_back_to_its_via_is_trimmed() {
        let build = |doubled: bool| {
            let rules = Rules::new(NetClass::new("default", LayerRule::new(75 * UM, 100 * UM)));
            let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, mm(20.0, 20.0)));
            let mut b = Board::new("t", Stackup::kicad_signal(2), rules, outline);
            let n = b.add_net("D_N", None).unwrap();
            let p = b.add_net("D_P", None).unwrap();
            pad(&mut b, "A", mm(2.0, 5.0), LayerId(0), n);
            pad(&mut b, "B", mm(12.0, 5.0), LayerId(1), n);
            let all = b.stackup().all();
            let via = b.add_padstack(Padstack::through("v", all, Shape::circle(Point::ORIGIN, 150 * UM), 100 * UM));
            let w = 75 * UM;
            b.add_track(n, LayerId(0), mm(2.0, 5.0), mm(4.0, 5.0), w, FixedState::EscapeLocked).unwrap();
            let at = if doubled {
                b.add_track(n, LayerId(0), mm(4.0, 5.0), mm(3.6, 5.0), w, FixedState::Unfixed).unwrap();
                mm(3.6, 5.0)
            } else {
                mm(4.0, 5.0)
            };
            b.add_via(n, at, via, None, FixedState::Unfixed).unwrap();
            b.add_track(n, LayerId(1), at, mm(12.0, 5.0), w, FixedState::Unfixed).unwrap();
            (b, [p, n])
        };
        let (mut b, nets) = build(true);
        assert_eq!(ratsnest(&b).incomplete_nets, 0);
        assert!(tidy_pair_escapes(&mut b, nets) > 0);
        let top: Vec<_> =
            b.tracks().filter(|(_, t)| t.layer == LayerId(0)).map(|(_, t)| (t.seg.a, t.seg.b, t.fixed)).collect();
        assert_eq!(top, vec![(mm(2.0, 5.0), mm(3.6, 5.0), FixedState::EscapeLocked)]);
        assert_eq!(b.vias().count(), 1);
        assert_eq!(ratsnest(&b).incomplete_nets, 0);
        let (mut b, nets) = build(false);
        let tracks = b.tracks().count();
        assert_eq!(tidy_pair_escapes(&mut b, nets), 0);
        assert_eq!(b.tracks().count(), tracks);
    }

    /// A chain stepping up a lattice staircase (45° steps between short runs) after a
    /// locked escape of another width: the staircase goes in one window, the escape stays.
    #[test]
    fn dejog_takes_a_staircase_out_beside_a_locked_escape() {
        let rules = Rules::new(NetClass::new("default", LayerRule::new(150 * UM, 150 * UM)));
        let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, mm(20.0, 20.0)));
        let mut b = Board::new("t", Stackup::kicad_signal(2), rules, outline);
        let n = b.add_net("S", None).unwrap();
        pad(&mut b, "A", mm(2.0, 5.0), LayerId(0), n);
        pad(&mut b, "B", mm(12.0, 5.8), LayerId(0), n);
        let pts = [
            mm(2.0, 5.0),
            mm(4.0, 5.0),
            mm(4.2, 5.2),
            mm(4.6, 5.2),
            mm(4.8, 5.4),
            mm(5.2, 5.4),
            mm(5.4, 5.6),
            mm(5.8, 5.6),
            mm(6.0, 5.8),
            mm(12.0, 5.8),
        ];
        for (k, w) in pts.windows(2).enumerate() {
            let (width, fixed) =
                if k == 0 { (200 * UM, FixedState::EscapeLocked) } else { (150 * UM, FixedState::Unfixed) };
            b.add_track(n, LayerId(0), w[0], w[1], width, fixed).unwrap();
        }
        let jogs = |b: &Board| {
            router_core::drc::layout::plain_chains(b)
                .iter()
                .map(|c| {
                    let m = router_core::drc::layout::merged_polyline(&c.pts, &|_| false);
                    router_core::drc::layout::jogs_of(&m).len()
                })
                .sum::<usize>()
        };
        let before = jogs(&b);
        assert!(before > 2, "{before}");
        let taken = dejog(&mut b, &[n], 10 * UM);
        assert_eq!(taken, before);
        assert_eq!(jogs(&b), 0);
        assert_eq!(ratsnest(&b).incomplete_nets, 0);
        let locked: Vec<_> =
            b.tracks().filter(|(_, t)| t.fixed == FixedState::EscapeLocked).map(|(_, t)| t.seg).collect();
        assert_eq!(locked.len(), 1);
        assert_eq!((locked[0].a, locked[0].b), (mm(2.0, 5.0), mm(4.0, 5.0)));
        assert!(b.tracks().all(|(_, t)| t.fixed == FixedState::EscapeLocked || t.width == 150 * UM));
    }

    /// A jog whose replacement would cut through another net's track stays; the jogs
    /// past it still go.
    #[test]
    fn dejog_skips_a_blocked_jog_and_takes_the_rest() {
        let rules = Rules::new(NetClass::new("default", LayerRule::new(150 * UM, 150 * UM)));
        let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, mm(20.0, 20.0)));
        let mut b = Board::new("t", Stackup::kicad_signal(2), rules, outline);
        let n = b.add_net("S", None).unwrap();
        let o = b.add_net("O", None).unwrap();
        pad(&mut b, "A", mm(2.0, 5.0), LayerId(0), n);
        pad(&mut b, "B", mm(14.0, 5.6), LayerId(0), n);
        // A 0.2 mm bump over the other net's track at (3.0..3.6, 4.75) (two jogs the
        // straight line would need to clear), then a staircase further on.
        let pts = [
            mm(2.0, 5.0),
            mm(2.4, 5.0),
            mm(2.6, 5.2),
            mm(3.8, 5.2),
            mm(4.0, 5.0),
            mm(8.0, 5.0),
            mm(8.2, 5.2),
            mm(8.6, 5.2),
            mm(8.8, 5.4),
            mm(9.2, 5.4),
            mm(9.4, 5.6),
            mm(14.0, 5.6),
        ];
        for w in pts.windows(2) {
            b.add_track(n, LayerId(0), w[0], w[1], 150 * UM, FixedState::Unfixed).unwrap();
        }
        b.add_track(o, LayerId(0), mm(3.0, 4.75), mm(3.6, 4.75), 150 * UM, FixedState::UserFixed).unwrap();
        b.add_track(o, LayerId(0), mm(3.0, 4.75), mm(3.0, 3.0), 150 * UM, FixedState::UserFixed).unwrap();
        assert!(router_core::drc::check(&b).is_clean());
        let taken = dejog(&mut b, &[n], 10 * UM);
        assert!(taken >= 3, "{taken}");
        assert_eq!(ratsnest(&b).incomplete_nets, 0);
        assert!(router_core::drc::check(&b).is_clean());
        // Nothing of the net runs straight past the other net's track.
        assert!(!b.tracks().any(|(_, t)| t.net == n
            && t.seg.a.y == mm(0.0, 5.0).y
            && t.seg.b.y == mm(0.0, 5.0).y
            && t.seg.a.x.min(t.seg.b.x) < mm(3.3, 0.0).x
            && t.seg.a.x.max(t.seg.b.x) > mm(3.3, 0.0).x));
    }

    /// A diagonal approach ending one grid step short of a via's centre, finished by a
    /// 0.2 mm step inside the via's copper: the step is taken first instead, at the far
    /// end of the diagonal, so the via is entered by one track end on that layer, still at
    /// its centre, with the length unchanged; locked copper is left alone.
    #[test]
    fn steps_inside_a_via_are_trimmed() {
        let build = |fixed: FixedState| {
            let rules = Rules::new(NetClass::new("default", LayerRule::new(150 * UM, 150 * UM)));
            let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, mm(20.0, 20.0)));
            let mut b = Board::new("t", Stackup::kicad_signal(2), rules, outline);
            let n = b.add_net("S", None).unwrap();
            pad(&mut b, "A", mm(2.0, 2.2), LayerId(0), n);
            pad(&mut b, "B", mm(10.0, 10.0), LayerId(1), n);
            let all = b.stackup().all();
            let via = b.add_padstack(Padstack::through("v", all, Shape::circle(Point::ORIGIN, 225 * UM), 200 * UM));
            b.add_via(n, mm(6.0, 6.0), via, None, FixedState::Unfixed).unwrap();
            b.add_track(n, LayerId(0), mm(2.0, 2.2), mm(5.8, 6.0), 150 * UM, FixedState::Unfixed).unwrap();
            b.add_track(n, LayerId(0), mm(5.8, 6.0), mm(6.0, 6.0), 150 * UM, fixed).unwrap();
            b.add_track(n, LayerId(1), mm(6.0, 6.0), mm(10.0, 10.0), 150 * UM, FixedState::Unfixed).unwrap();
            (b, n)
        };
        let (mut b, n) = build(FixedState::Unfixed);
        assert_eq!(router_core::drc::layout::net_strict_tees(&b, n).len(), 1, "three ends at the via");
        let len = |b: &Board| b.tracks().map(|(_, t)| t.seg.length()).sum::<f64>();
        let before = len(&b);
        assert_eq!(trim_anchor_stubs(&mut b, &[n], 1000), 1);
        assert!(router_core::drc::layout::net_strict_tees(&b, n).is_empty());
        assert_eq!(b.tracks().count(), 3);
        assert!((len(&b) - before).abs() < 1.0, "a parallelogram keeps the length");
        let via = b.vias().next().unwrap().1.clone();
        assert_eq!(b.via_layers_used(&via).iter().count(), 2, "both layers still end at the centre");
        assert!(b.tracks().any(|(_, t)| t.seg.a == mm(2.0, 2.2) && t.seg.b == mm(2.2, 2.2)));
        assert_eq!((islands_of(&b, n), copper_islands_of(&b, n)), (1, 1));
        assert_eq!(ratsnest(&b).incomplete_nets, 0);
        let (mut b, n) = build(FixedState::UserFixed);
        assert_eq!(trim_anchor_stubs(&mut b, &[n], 1000), 0, "locked copper stays");
        assert_eq!(b.tracks().count(), 3);
    }

    /// A via step no route can take elsewhere (the parallelogram's diagonal would pass too
    /// close to another net's track): the via moves onto the step's inner end, the track
    /// on the other layer is rebuilt to the new centre, and the via is entered once per
    /// layer.
    #[test]
    fn a_via_moves_onto_a_step_that_cannot_go() {
        let rules = Rules::new(NetClass::new("default", LayerRule::new(100 * UM, 100 * UM)));
        let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, mm(20.0, 20.0)));
        let mut b = Board::new("t", Stackup::kicad_signal(2), rules, outline);
        let n = b.add_net("S", None).unwrap();
        let o = b.add_net("O", None).unwrap();
        pad(&mut b, "A", mm(2.0, 2.2), LayerId(0), n);
        pad(&mut b, "B", mm(10.0, 6.0), LayerId(1), n);
        let all = b.stackup().all();
        let via = b.add_padstack(Padstack::through("v", all, Shape::circle(Point::ORIGIN, 225 * UM), 200 * UM));
        b.add_via(n, mm(6.0, 6.0), via, None, FixedState::Unfixed).unwrap();
        b.add_track(n, LayerId(0), mm(2.0, 2.2), mm(5.8, 6.0), 100 * UM, FixedState::Unfixed).unwrap();
        b.add_track(n, LayerId(0), mm(5.8, 6.0), mm(6.0, 6.0), 100 * UM, FixedState::Unfixed).unwrap();
        b.add_track(n, LayerId(1), mm(6.0, 6.0), mm(10.0, 6.0), 100 * UM, FixedState::Unfixed).unwrap();
        // Beside the diagonal: the parallelogram's diagonal, 0.14 mm closer, would not clear it.
        b.add_track(o, LayerId(0), mm(3.0, 2.8), mm(5.0, 4.8), 100 * UM, FixedState::UserFixed).unwrap();
        assert!(router_core::drc::check(&b).is_clean());
        assert_eq!(router_core::drc::layout::net_strict_tees(&b, n).len(), 1, "three ends at the via");
        assert_eq!(trim_anchor_stubs(&mut b, &[n], 1000), 1);
        assert!(router_core::drc::layout::net_strict_tees(&b, n).is_empty());
        assert_eq!(b.vias().next().unwrap().1.position, mm(5.8, 6.0));
        assert!(b.tracks().any(|(_, t)| t.layer == LayerId(1) && (t.seg.a == mm(5.8, 6.0) || t.seg.b == mm(5.8, 6.0))));
        assert_eq!(ratsnest(&b).incomplete_nets, 0);
        assert!(router_core::drc::check(&b).is_clean());
    }

    /// A step from a via's centre to a point inside its pad where nothing else of the net
    /// ends (into a pad the via's pad already overlaps) goes: the via is entered once.
    #[test]
    fn dead_end_steps_inside_a_via_are_trimmed() {
        let rules = Rules::new(NetClass::new("default", LayerRule::new(100 * UM, 100 * UM)));
        let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, mm(20.0, 20.0)));
        let mut b = Board::new("t", Stackup::kicad_signal(2), rules, outline);
        let n = b.add_net("S", None).unwrap();
        pad(&mut b, "A", mm(5.75, 6.0), LayerId(0), n);
        pad(&mut b, "B", mm(10.0, 10.0), LayerId(1), n);
        pad(&mut b, "C", mm(2.0, 10.0), LayerId(1), n);
        let all = b.stackup().all();
        let via = b.add_padstack(Padstack::through("v", all, Shape::circle(Point::ORIGIN, 225 * UM), 200 * UM));
        b.add_via(n, mm(6.0, 6.0), via, None, FixedState::Unfixed).unwrap();
        b.add_track(n, LayerId(0), mm(6.0, 6.0), mm(5.8, 6.0), 100 * UM, FixedState::Unfixed).unwrap();
        b.add_track(n, LayerId(1), mm(6.0, 6.0), mm(10.0, 10.0), 100 * UM, FixedState::Unfixed).unwrap();
        b.add_track(n, LayerId(1), mm(2.0, 10.0), mm(6.0, 6.0), 100 * UM, FixedState::Unfixed).unwrap();
        assert_eq!(router_core::drc::layout::net_strict_tees(&b, n).len(), 1, "four ends at the via");
        assert_eq!(trim_anchor_stubs(&mut b, &[n], 1000), 1);
        assert_eq!(b.tracks().count(), 2);
        assert_eq!(ratsnest(&b).incomplete_nets, 0);
    }

    /// A stub across a pad (a track lying wholly in the pad's copper, after the track
    /// that entered it) goes: the pad is entered once; on a measured net it stays.
    #[test]
    fn stubs_across_a_pad_are_trimmed() {
        let rules = Rules::new(NetClass::new("default", LayerRule::new(150 * UM, 150 * UM)));
        let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, mm(20.0, 20.0)));
        let mut b = Board::new("t", Stackup::kicad_signal(2), rules, outline);
        let n = b.add_net("S", None).unwrap();
        let ps = b.add_padstack(Padstack::smd("big", LayerId(0), Shape::circle(Point::ORIGIN, 400 * UM)));
        let fp = b.add_footprint(Footprint {
            name: "A".into(),
            pins: vec![FootprintPin { name: "1".into(), padstack: ps, offset: Point::ORIGIN, rotation_mdeg: 0 }],
            courtyard: None,
        });
        let c = b.place_component("A", fp, Placement::front(mm(2.0, 2.0), 0)).unwrap();
        let pa = b.component(c).pads[0];
        b.connect_pad(pa, n).unwrap();
        pad(&mut b, "B", mm(8.0, 2.2), LayerId(0), n);
        b.add_track(n, LayerId(0), mm(8.0, 2.2), mm(2.2, 2.2), 150 * UM, FixedState::Unfixed).unwrap();
        b.add_track(n, LayerId(0), mm(2.2, 2.2), mm(2.0, 2.0), 150 * UM, FixedState::Unfixed).unwrap();
        assert_eq!(router_core::drc::layout::net_strict_tees(&b, n).len(), 1, "three ends on A");
        assert_eq!(trim_anchor_stubs(&mut b, &[n], 1000), 1);
        assert!(router_core::drc::layout::net_strict_tees(&b, n).is_empty());
        assert_eq!(b.tracks().count(), 1);
        assert_eq!(ratsnest(&b).incomplete_nets, 0);
    }
}
