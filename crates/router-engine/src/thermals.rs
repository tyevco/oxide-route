//! Starved thermals: routed copper that keeps a pour's spokes from a thermal pad.
//!
//! A pad joined to its pour through thermal spokes needs [`MIN_RESOLVED_SPOKES`] of them
//! to reach the pour (KiCad `starved_thermal`, `router_core::drc::thermal_pads`). A track
//! of another net laid across the relief gap, or close enough that its void takes the
//! spoke's end, leaves the pad on fewer. [`relieve_starved_thermals`] finds the routed
//! (`Unfixed`) copper that blocks spokes of starved pads, and routes each net it belongs
//! to again alone with the blocked spokes kept clear (temporary keepouts over each
//! spoke and the void its end needs), keeping a reroute only if the board is better for
//! it and no worse anywhere else.
//!
//! On request (`RouteOptions::price_spokes`) the search prices, before that, the spokes a
//! pad cannot spare (`router_core::drc::SpokeGuard`): on the board as routing starts,
//! every spoke the pour keeps of a pad that reaches it through no more than
//! [`MIN_RESOLVED_SPOKES`] spokes and tracks. A move of another net whose track would cut
//! such a spoke across its relief gap, or take the room its end needs on the pour, costs
//! [`SPOKE_FACTOR`] times its length (a via there, that many vias more).

use std::collections::{BTreeMap, BTreeSet};

use router_core::Board;
use router_core::board::{FixedState, Keepout, KeepoutKind};
use router_core::drc::{MIN_RESOLVED_SPOKES, ThermalPad, ThermalSpoke, thermal_pads};
use router_core::geom::Shape;
use router_core::ids::{ItemRef, NetId, PadId};
use router_core::layer::{LayerId, LayerSet};
use router_core::units::{Coord, UM};

use crate::pathfinder::{RouteOptions, route_board_unsealed};

/// Price factor of a move that would take a spoke a thermal pad cannot spare
/// (`router_core::drc::SpokeGuard`): crossing one (about half a millimetre) costs as much
/// as a 5 mm detour, as a held pour's cut does (`crate::held::POUR_CUT_FACTOR`).
pub(crate) const SPOKE_FACTOR: f64 = 10.0;

/// Margin (nm) a kept-clear spoke gets beyond the void its end needs.
const SPOKE_MARGIN: Coord = 20 * UM;

/// Most nets [`relieve_starved_thermals`] routes again in one run.
const MAX_TRIES: usize = 16;

/// Starved pads, by (pad, layer).
fn starved(board: &Board) -> BTreeSet<(PadId, LayerId)> {
    thermal_pads(board).into_iter().filter(ThermalPad::starved).map(|t| (t.pad, t.layer)).collect()
}

/// How far other copper must stay from spoke `s` of a pad on pour `area` for the spoke to
/// be kept: the void `item` needs (`Board::plane_void`) plus half the zone's minimum width.
fn needs(board: &Board, area: &router_core::board::CopperArea, item: ItemRef) -> Coord {
    let half = area.zone.and_then(|z| board.zone(z).min_thickness).unwrap_or(board.rules.limits.min_trace_width) / 2;
    board.plane_void(area, item) + half
}

/// The other-net items that come within what spoke `s` (on pour `area`) needs clear:
/// `(item, movable)`, movable when it is an `Unfixed` track or via.
fn blockers(board: &Board, area: &router_core::board::CopperArea, s: &ThermalSpoke) -> Vec<(ItemRef, bool)> {
    let body = Shape::track(s.edge, s.end, s.width);
    let reach = board.rules.max_clearance().max(board.area_clearance(area)) + board.rules.limits.min_trace_width;
    board
        .query_rect(area.layer, body.bbox().inflate(reach + SPOKE_MARGIN))
        .filter(|&it| it.is_copper() && board.item_net(it) != Some(area.net))
        .filter_map(|it| {
            let shape = board.item_shape(it, area.layer)?;
            // Within the void of the spoke's end, or cutting the spoke across the gap.
            let d = needs(board, area, it);
            let end = Shape::circle(s.end, 0);
            let near_end = !shape.clearance_ok(&end, d);
            let across = !shape.clearance_ok(&body, board.plane_void(area, it));
            (near_end || across).then(|| {
                let movable = match it {
                    ItemRef::Track(t) => board.track(t).fixed == FixedState::Unfixed,
                    ItemRef::Via(v) => board.via(v).fixed == FixedState::Unfixed,
                    _ => false,
                };
                (it, movable)
            })
        })
        .collect()
}

/// `kind net(state)` of each blocker, for the debug log.
fn describe(board: &Board, items: &[(ItemRef, bool)]) -> String {
    items
        .iter()
        .map(|&(it, movable)| {
            let net = board.item_net(it).map_or("-".to_string(), |n| board.net(n).name.clone());
            let kind = match it {
                ItemRef::Track(_) => "track",
                ItemRef::Via(_) => "via",
                ItemRef::Pad(_) => "pad",
                _ => "other",
            };
            format!("{kind} {net}{}", if movable { "" } else { " (fixed)" })
        })
        .collect::<Vec<_>>()
        .join(", ")
}

/// Nets [`relieve_starved_thermals`] may route again: plain single-ended nets of the run
/// without copper areas, outside pairs, match groups and length windows.
fn movable_net(board: &Board, opts: &RouteOptions, net: NetId) -> bool {
    opts.nets.as_ref().is_none_or(|s| s.contains(&net))
        && board.diff_pair_of(net).is_none()
        && board.areas_of(net).is_empty()
        && !board.length_windows.iter().any(|w| w.nets.contains(&net))
        && !board.match_groups.iter().any(|g| g.nets.contains(&net) || g.reference == Some(net))
}

/// Warning and violation counts by kind (the acceptance guard: none may grow).
fn kinds(board: &Board) -> BTreeMap<String, usize> {
    let r = router_core::drc::check(board);
    let mut m = BTreeMap::new();
    for v in r.violations.iter().chain(&r.warnings) {
        *m.entry(format!("{:?}", v.kind)).or_default() += 1;
    }
    m
}

/// Routes again, alone, each net whose routed copper starves a thermal pad: the spokes it
/// blocks (those nothing fixed blocks too, on pads that would reach
/// [`MIN_RESOLVED_SPOKES`] with them) are kept clear by temporary keepouts on the pour's
/// layer, which the pad's own net may cross. A reroute is kept only if every connection
/// of the net still routes, its islands do not grow, fewer pads are starved, and no DRC
/// violation or warning kind grows (`drc::check`, against the board as it was, the net
/// straightened on both, as the optimiser will) and the rerouted net has no `Hairpin` or
/// `ExtraBends` of its own; returns how many were kept.
pub fn relieve_starved_thermals(board: &mut Board, opts: &RouteOptions) -> usize {
    let mut cur_starved = starved(board);
    if cur_starved.is_empty() {
        return 0;
    }
    let mut tried: BTreeSet<NetId> = BTreeSet::new();
    let mut kept = 0;
    for _ in 0..MAX_TRIES {
        // Spokes to keep clear per net: those of starved pads that only movable copper
        // blocks, on pads that would then have enough.
        let areas = board.copper_areas();
        let mut wants: BTreeMap<NetId, Vec<(LayerId, ThermalSpoke, ItemRef)>> = BTreeMap::new();
        for tp in thermal_pads(board).into_iter().filter(ThermalPad::starved) {
            let area = &areas[tp.area];
            let mut freeable = Vec::new();
            let mut why = Vec::new();
            for (s, _) in tp.spokes.iter().zip(&tp.resolved).filter(|(_, r)| !**r) {
                let b = blockers(board, area, s);
                if b.is_empty() {
                    why.push("no blocker".to_string());
                    continue;
                }
                if b.iter().any(|&(it, movable)| !movable || board.item_net(it).is_none()) {
                    why.push(format!("fixed: {}", describe(board, &b)));
                    continue;
                }
                let nets: BTreeSet<NetId> = b.iter().filter_map(|&(it, _)| board.item_net(it)).collect();
                if nets.iter().all(|&n| movable_net(board, opts, n)) {
                    freeable.push((*s, nets));
                } else {
                    why.push(format!("net not reroutable: {}", describe(board, &b)));
                }
            }
            if tp.spokes_reached() + freeable.len() < MIN_RESOLVED_SPOKES {
                if tracing::enabled!(tracing::Level::DEBUG) {
                    let pad = board.pad(tp.pad);
                    tracing::debug!(
                        pad = %format!("{}-{}", board.component(pad.component).refdes, pad.pin),
                        reached = tp.spokes_reached(),
                        freeable = freeable.len(),
                        why = %why.join("; "),
                        "starved thermal left"
                    );
                }
                continue;
            }
            for (s, nets) in freeable {
                for n in nets {
                    wants.entry(n).or_default().push((tp.layer, s, ItemRef::Pad(tp.pad)));
                }
            }
        }
        // The net blocking the most spokes first, not tried yet.
        let Some((&net, spokes)) =
            wants.iter().filter(|(n, _)| !tried.contains(n)).max_by_key(|(n, v)| (v.len(), std::cmp::Reverse(**n)))
        else {
            break;
        };
        tried.insert(net);
        let mut scratch = board.clone();
        let mut keepouts = Vec::new();
        for &(layer, s, pad) in spokes {
            let Some(pad_net) = board.item_net(pad) else { continue };
            let Some(area) = areas.iter().find(|a| a.layer == layer && a.net == pad_net) else { continue };
            // Clear of the void the spoke's end needs from this net's copper (the class's
            // tracks: the largest void any of its copper there takes).
            let d = board
                .tracks()
                .filter(|(_, t)| t.net == net && t.layer == layer)
                .map(|(id, _)| needs(board, area, ItemRef::Track(id)))
                .chain(board.vias().filter(|(_, v)| v.net == net).map(|(id, _)| needs(board, area, ItemRef::Via(id))))
                .max()
                .unwrap_or_else(|| board.rules.max_clearance().max(board.area_clearance(area)))
                + SPOKE_MARGIN;
            let shape = Shape::track(s.edge, s.end, s.width + 2 * d);
            if let Ok(id) = scratch.add_keepout(Keepout {
                name: Some("thermal spoke".into()),
                shape,
                layers: LayerSet::single(layer),
                kind: KeepoutKind::All,
                holes: Vec::new(),
                net: Some(pad_net),
            }) {
                keepouts.push(id);
            }
        }
        let islands = (crate::optimize::islands_of(board, net), crate::optimize::copper_islands_of(board, net));
        let sub = RouteOptions {
            nets: Some(vec![net]),
            remove_existing: true,
            delay_detours: false,
            pour_repairs: 0,
            decap_drops: false,
            cleanup: false,
            ..opts.clone()
        };
        let rep = route_board_unsealed(&mut scratch, &sub);
        for id in keepouts {
            scratch.remove_keepout(id);
        }
        let name = &board.net(net).name;
        if !rep.failed.is_empty()
            || (crate::optimize::islands_of(&scratch, net), crate::optimize::copper_islands_of(&scratch, net)) > islands
        {
            tracing::debug!(net = %name, failed = rep.failed.len(), "thermal relief: reroute lost a connection");
            continue;
        }
        let next_starved = starved(&scratch);
        if next_starved.len() >= cur_starved.len() {
            tracing::debug!(
                net = %name,
                before = cur_starved.len(),
                after = next_starved.len(),
                "thermal relief: starved pads not fewer"
            );
            continue;
        }
        // Both as routed, the net straightened on each (the optimiser runs on the whole
        // board afterwards; a detour it would straighten is not judged by its bends).
        crate::optimize::straighten(&mut scratch, &[net], opts.snap.max(1));
        // The rerouted net's own shape is judged as DRC finally will: its old copper may
        // carry bends the optimiser removes, so a reroute must leave none of its own.
        let own = router_core::drc::layout::net_chain_rules(&scratch, net);
        if !own.is_empty() {
            tracing::debug!(net = %name, warnings = own.len(), "thermal relief: reroute bends more than it needs");
            continue;
        }
        let mut base = board.clone();
        crate::optimize::straighten(&mut base, &[net], opts.snap.max(1));
        let before = kinds(&base);
        let after = kinds(&scratch);
        let worse: Vec<String> = after
            .iter()
            .filter(|(k, n)| k.as_str() != "StarvedThermal" && **n > before.get(*k).copied().unwrap_or(0))
            .map(|(k, n)| format!("{k} {}->{n}", before.get(k).copied().unwrap_or(0)))
            .collect();
        if !worse.is_empty() {
            tracing::debug!(net = %name, worse = %worse.join(", "), "thermal relief: a DRC kind grew");
            continue;
        }
        tracing::debug!(net = %board.net(net).name, before = cur_starved.len(), after = next_starved.len(), "thermal relief");
        *board = scratch;
        cur_starved = next_starved;
        kept += 1;
        if cur_starved.is_empty() {
            break;
        }
    }
    kept
}

/// How far past the shortest counted length a [`stub_starved_thermals`] stub reaches into
/// the pour, so the EDA tool's fill (a few µm off the model) still holds its end.
const STUB_REACH: Coord = 150 * UM;

/// Steps of the stub length search past the relief gap, and how far it goes.
const STUB_STEP: Coord = 50 * UM;
const STUB_MAX: Coord = 1_500 * UM;

/// Stubs within this of a warning that appeared with them are taken off again.
const STUB_BLAME: Coord = 1_000 * UM;

/// Lays a track of the pour's net from each starved thermal pad's centre straight out
/// (one of the eight octilinear directions, none along a spoke it keeps) across its
/// relief gap onto the pour: KiCad counts such a track as a spoke (one end inside the
/// pad's relief, the other on the fill), and it is a second real path from the pad to
/// the pour. Only pads that the run's own (`Unfixed`) copper starves get one, whatever
/// their pour's net (a held pour's net included: the stub gives back what the run took,
/// and moves nothing of it). Each stub is
/// as wide as the net's class on the layer, clear of other nets' copper, keepouts and
/// the edge, touches no other copper of its net away from the pad, and reaches
/// [`STUB_REACH`] past the shortest length the check counts. Stubs near a DRC warning
/// kind that grew with them are taken off again. Returns how many stubs stayed.
pub fn stub_starved_thermals(board: &mut Board, snap: Coord) -> usize {
    use router_core::board::ProbeKind;
    use router_core::geom::{Point, Rect};
    let todo: Vec<ThermalPad> = thermal_pads(board).into_iter().filter(ThermalPad::starved).collect();
    // Only a pad whose lost spokes the run's own copper (`Unfixed`) blocks: the run starved
    // it, so the run gives it its spoke back (held and locked copper are the design's).
    let areas = board.copper_areas();
    let todo: Vec<ThermalPad> = todo
        .into_iter()
        .filter(|t| {
            t.spokes
                .iter()
                .zip(&t.resolved)
                .filter(|(_, r)| !**r)
                .any(|(s, _)| blockers(board, &areas[t.area], s).iter().any(|&(_, movable)| movable))
        })
        .collect();
    if todo.is_empty() {
        return 0;
    }
    let before = kinds(board);
    let snap = snap.max(1);
    let on_grid = |x: f64| ((x / snap as f64).round() as Coord) * snap;
    let mut added: Vec<(router_core::ids::TrackId, Point)> = Vec::new();
    for tp in &todo {
        let pad = board.pad(tp.pad);
        let pc = pad.position;
        let Some(shape) = pad.shape_on(tp.layer).cloned() else { continue };
        // From the pad's centre, or from the centre of a via of the net there (a track
        // ending inside a via off its centre is flagged by the EDA tool).
        let c = board
            .vias()
            .filter(|(_, v)| v.net == tp.net)
            .filter_map(|(_, v)| v.shape_on(tp.layer).filter(|s| s.contains_point(pad.position)).map(|_| v.position))
            .find(|&p| shape.contains_point(p))
            .unwrap_or(pad.position);
        let width = board.rules.class(board.net(tp.net).class).rule(tp.layer).trace_width;
        let gap = tp.spokes.first().map_or(0, |s| {
            let d = ((s.end.x - s.edge.x) as f64).hypot((s.end.y - s.edge.y) as f64);
            d as Coord
        });
        let kept: Vec<(f64, f64)> = tp
            .spokes
            .iter()
            .zip(&tp.resolved)
            .filter(|(_, r)| **r)
            .map(|(s, _)| {
                let (x, y) = ((s.end.x - c.x) as f64, (s.end.y - c.y) as f64);
                let n = x.hypot(y).max(1.0);
                (x / n, y / n)
            })
            .collect();
        let reached = |b: &Board| {
            router_core::drc::thermal_pads_in(b, Some(Rect::from_center(pc, 2, 2)))
                .into_iter()
                .find(|t| t.pad == tp.pad && t.layer == tp.layer)
                .map_or(0, |t| t.spokes_reached())
        };
        let start = reached(board);
        let mut best: Option<(Coord, Point)> = None;
        for k in 0..8 {
            let a = std::f64::consts::FRAC_PI_4 * k as f64;
            let d = (a.cos(), a.sin());
            // Not along a spoke the pour already keeps: a second path, not a doubled one.
            if kept.iter().any(|&(x, y)| x * d.0 + y * d.1 > 0.85) {
                continue;
            }
            // How far the pad reaches that way.
            let mut r = 0;
            while r < 5_000 * UM
                && shape.contains_point(Point::new(c.x + (d.0 * r as f64) as Coord, c.y + (d.1 * r as f64) as Coord))
            {
                r += 10 * UM;
            }
            let mut len = r + gap;
            while len <= r + gap + STUB_MAX {
                if best.is_some_and(|(l, _)| l <= len) {
                    break;
                }
                let e = Point::new(on_grid(c.x as f64 + d.0 * len as f64), on_grid(c.y as f64 + d.1 * len as f64));
                let ok = |b: &Board, e: Point| {
                    let sh = Shape::track(c, e, width);
                    !b.has_conflict(&sh, tp.layer, Some(tp.net), ProbeKind::Track)
                        && b.segment_edge_ok(c, e, b.edge_clearance(tp.layer))
                        && b.query_rect(tp.layer, sh.bbox()).all(|it| {
                            if b.item_net(it) != Some(tp.net) || it == ItemRef::Pad(tp.pad) {
                                return true;
                            }
                            let Some(s) = b.item_shape(it, tp.layer) else { return true };
                            // Other copper of the net only where it joins the pad itself,
                            // and never at the stub's end.
                            !s.intersects(&sh) || (s.intersects(&shape) && s.clearance_ok(&Shape::circle(e, 0), width))
                        })
                };
                if ok(board, e) {
                    let mut trial = board.clone();
                    if let Ok(id) = trial.add_track(tp.net, tp.layer, c, e, width, FixedState::Unfixed) {
                        if reached(&trial) > start {
                            // Reach a little further in for margin, where that is clear too.
                            let deeper = len + STUB_REACH;
                            let e2 = Point::new(
                                on_grid(c.x as f64 + d.0 * deeper as f64),
                                on_grid(c.y as f64 + d.1 * deeper as f64),
                            );
                            trial.remove_track(id);
                            let mut t2 = board.clone();
                            let far = if ok(board, e2)
                                && t2.add_track(tp.net, tp.layer, c, e2, width, FixedState::Unfixed).is_ok()
                                && reached(&t2) > start
                            {
                                (deeper, e2)
                            } else {
                                (len, e)
                            };
                            best = Some(far);
                            break;
                        }
                    }
                }
                len += STUB_STEP;
            }
        }
        tracing::debug!(pad = %board.pad_label(tp.pad), layer = tp.layer.0, found = best.is_some(), "thermal stub");
        if let Some((_, e)) = best {
            if let Ok(id) = board.add_track(tp.net, tp.layer, c, e, width, FixedState::Unfixed) {
                added.push((id, e));
            }
        }
    }
    // Take stubs off where a warning kind grew with them; if a kind still grows and no
    // stub is near what grew (or after a few rounds), take every stub off: no kind may
    // grow for them.
    for round in 0..=3 {
        if added.is_empty() {
            break;
        }
        let r = router_core::drc::check(board);
        let mut now: BTreeMap<String, usize> = BTreeMap::new();
        for v in r.violations.iter().chain(&r.warnings) {
            *now.entry(format!("{:?}", v.kind)).or_default() += 1;
        }
        let grown: BTreeSet<String> = now
            .iter()
            .filter(|(k, n)| k.as_str() != "StarvedThermal" && **n > before.get(*k).copied().unwrap_or(0))
            .map(|(k, _)| k.clone())
            .collect();
        if grown.is_empty() {
            break;
        }
        let spots: Vec<Point> = r
            .violations
            .iter()
            .chain(&r.warnings)
            .filter(|v| grown.contains(&format!("{:?}", v.kind)))
            .map(|v| v.location)
            .collect();
        let near = |id: router_core::ids::TrackId, e: Point, b: &Board| {
            let sh = b.track(id).shape();
            spots.iter().any(|&p| !sh.clearance_ok(&Shape::circle(p, 0), STUB_BLAME) || p == e)
        };
        let all = round == 3 || !added.iter().any(|&(id, e)| near(id, e, board));
        let mut keep = Vec::new();
        for (id, e) in added {
            if all || near(id, e, board) {
                tracing::debug!(?grown, at = ?e, all, "thermal stub taken off");
                board.remove_track(id);
            } else {
                keep.push((id, e));
            }
        }
        added = keep;
    }
    added.len()
}

/// Unfixed copper of `nets`: total track length (nm) and vias.
fn copper_of(board: &Board, nets: &[NetId]) -> (f64, usize) {
    let len = board
        .tracks()
        .filter(|(_, t)| nets.contains(&t.net) && t.fixed == FixedState::Unfixed)
        .map(|(_, t)| t.seg.length())
        .sum();
    let vias = board.vias().filter(|(_, v)| nets.contains(&v.net) && v.fixed == FixedState::Unfixed).count();
    (len, vias)
}

/// A settled relief job: the pad, the spokes to keep clear (layer, spoke, pad) and the
/// nets to route again.
type Job = ((PadId, LayerId), Vec<(LayerId, ThermalSpoke, ItemRef)>, Vec<NetId>);

/// [`relieve_starved_thermals`] on the finished board: per starved pad, the nets of the
/// run whose copper alone blocks the fewest spokes it needs to reach
/// [`MIN_RESOLVED_SPOKES`] are routed again together, alone, with those spokes kept clear
/// (temporary keepouts the pad's net may cross), then optimised as the pipeline's
/// optimiser would (`optimize::optimize_on` on those nets). A reroute is kept only if
/// every connection still routes, no net's islands grow, no other net's pour is cut into
/// more pieces, fewer pads are starved, no DRC violation or warning kind grows
/// (`drc::check` against the finished board) and the nets carry at most half as much
/// copper again (plus 2 mm) and no more vias. Returns how many reroutes were kept.
pub fn relieve_settled(board: &mut Board, opts: &RouteOptions) -> usize {
    let mut cur_starved = starved(board);
    if cur_starved.is_empty() {
        return 0;
    }
    let mut cur_kinds: Option<BTreeMap<String, usize>> = None;
    let mut tried: BTreeSet<(PadId, LayerId)> = BTreeSet::new();
    let mut kept = 0;
    for _ in 0..MAX_TRIES {
        let areas = board.copper_areas();
        // The first starved pad not tried whose blocked spokes the run can free.
        let mut job: Option<Job> = None;
        for tp in thermal_pads(board).into_iter().filter(ThermalPad::starved) {
            if tried.contains(&(tp.pad, tp.layer)) {
                continue;
            }
            let area = &areas[tp.area];
            let mut freeable: Vec<(ThermalSpoke, BTreeSet<NetId>)> = Vec::new();
            for (s, _) in tp.spokes.iter().zip(&tp.resolved).filter(|(_, r)| !**r) {
                let b = blockers(board, area, s);
                if b.is_empty() || b.iter().any(|&(it, movable)| !movable || board.item_net(it).is_none()) {
                    continue;
                }
                let nets: BTreeSet<NetId> = b.iter().filter_map(|&(it, _)| board.item_net(it)).collect();
                if nets.iter().all(|&n| movable_net(board, opts, n)) {
                    freeable.push((*s, nets));
                }
            }
            let need = MIN_RESOLVED_SPOKES.saturating_sub(tp.spokes_reached());
            if need == 0 || freeable.len() < need {
                tried.insert((tp.pad, tp.layer));
                continue;
            }
            freeable.sort_by_key(|(_, n)| n.len());
            freeable.truncate(need);
            let nets: BTreeSet<NetId> = freeable.iter().flat_map(|(_, n)| n.iter().copied()).collect();
            let spokes = freeable.into_iter().map(|(s, _)| (tp.layer, s, ItemRef::Pad(tp.pad))).collect();
            job = Some(((tp.pad, tp.layer), spokes, nets.into_iter().collect()));
            break;
        }
        let Some((key, spokes, nets)) = job else { break };
        tried.insert(key);
        let mut scratch = board.clone();
        let mut keepouts = Vec::new();
        for &(layer, s, pad) in &spokes {
            let Some(pad_net) = board.item_net(pad) else { continue };
            let Some(area) = areas.iter().find(|a| a.layer == layer && a.net == pad_net) else { continue };
            let d = board
                .tracks()
                .filter(|(_, t)| nets.contains(&t.net) && t.layer == layer)
                .map(|(id, _)| needs(board, area, ItemRef::Track(id)))
                .chain(
                    board
                        .vias()
                        .filter(|(_, v)| nets.contains(&v.net))
                        .map(|(id, _)| needs(board, area, ItemRef::Via(id))),
                )
                .max()
                .unwrap_or_else(|| board.rules.max_clearance().max(board.area_clearance(area)))
                + SPOKE_MARGIN;
            if let Ok(id) = scratch.add_keepout(Keepout {
                name: Some("thermal spoke".into()),
                shape: Shape::track(s.edge, s.end, s.width + 2 * d),
                layers: LayerSet::single(layer),
                kind: KeepoutKind::All,
                holes: Vec::new(),
                net: Some(pad_net),
            }) {
                keepouts.push(id);
            }
        }
        let islands: Vec<_> = nets
            .iter()
            .map(|&n| (crate::optimize::islands_of(board, n), crate::optimize::copper_islands_of(board, n)))
            .collect();
        let (len, vias) = copper_of(board, &nets);
        let sub = RouteOptions {
            nets: Some(nets.clone()),
            remove_existing: true,
            delay_detours: false,
            pour_repairs: 0,
            decap_drops: false,
            cleanup: false,
            thermal_relief: false,
            ..opts.clone()
        };
        let vias_before: BTreeSet<_> = board.vias().map(|(id, _)| id).collect();
        let rep = route_board_unsealed(&mut scratch, &sub);
        for id in keepouts {
            scratch.remove_keepout(id);
        }
        // Vias drilled into soldered pads are specified filled and capped, as routing does.
        router_core::drc::seal_vias_in_pads(&mut scratch, |id, _| !vias_before.contains(&id));
        let names: Vec<&str> = nets.iter().map(|&n| board.net(n).name.as_str()).collect();
        let names = names.join(",");
        if !rep.failed.is_empty()
            || nets.iter().zip(&islands).any(|(&n, i)| {
                (crate::optimize::islands_of(&scratch, n), crate::optimize::copper_islands_of(&scratch, n)) > *i
            })
        {
            tracing::debug!(nets = %names, "settled thermal relief: reroute lost a connection");
            continue;
        }
        crate::optimize::optimize_on(&mut scratch, Some(&nets), opts.snap.max(1), Some((opts.pitch, opts.grid_origin)));
        let (nlen, nvias) = copper_of(&scratch, &nets);
        if nvias > vias || nlen > 1.5 * len + 2e6 {
            tracing::debug!(nets = %names, "settled thermal relief: reroute too long");
            continue;
        }
        let next_starved = starved(&scratch);
        if next_starved.len() >= cur_starved.len() {
            tracing::debug!(nets = %names, "settled thermal relief: starved pads not fewer");
            continue;
        }
        if !nets.iter().all(|&n| crate::pathfinder::pours_whole(board, &scratch, n)) {
            tracing::debug!(nets = %names, "settled thermal relief: a pour cut apart");
            continue;
        }
        let before = cur_kinds.get_or_insert_with(|| kinds(board));
        let after = kinds(&scratch);
        let worse: Vec<String> = after
            .iter()
            .filter(|(k, n)| k.as_str() != "StarvedThermal" && **n > before.get(*k).copied().unwrap_or(0))
            .map(|(k, n)| format!("{k} {}->{n}", before.get(k).copied().unwrap_or(0)))
            .collect();
        if !worse.is_empty() {
            tracing::debug!(nets = %names, worse = %worse.join(", "), "settled thermal relief: a DRC kind grew");
            continue;
        }
        tracing::debug!(nets = %names, before = cur_starved.len(), after = next_starved.len(), "settled thermal relief");
        *board = scratch;
        cur_starved = next_starved;
        cur_kinds = Some(after);
        kept += 1;
        if cur_starved.is_empty() {
            break;
        }
    }
    kept
}
