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
