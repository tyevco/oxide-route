//! Pour judgments kept across the candidates of an optimiser pass.
//!
//! A pass that tries many local changes and keeps a change only if other nets' pours keep
//! their shape (`drc::layout::pours_of`: slivers, necks, islands, edge wraps) would pour
//! every zone near the change twice per candidate. [`PourCache`] keeps each zone's raster
//! ([`FillMask`]) and its warnings for the board as it stands, and re-pours a candidate
//! only round the copper it changes ([`FillMask::patched`]), so a judgment is the one a
//! whole re-pour gives, at a fraction of the cost.

use router_core::Board;
use router_core::board::CopperArea;
use router_core::drc::layout;
use router_core::fill::{Fill, FillMask};
use router_core::geom::Rect;
use router_core::ids::{ItemRef, NetId};
use router_core::layer::LayerId;

/// One zone area's raster and pour warning count, for the board as it stands.
#[derive(Clone)]
struct Entry {
    mask: FillMask,
    warnings: usize,
    /// Judged on the board being accepted (set only while [`PourCache::accept`] runs).
    fresh: bool,
}

/// The items of one net that differ between two boards: `removed` are items of the
/// first, `added` of the second (a changed track is both).
pub(crate) struct Changes {
    removed: Vec<ItemRef>,
    added: Vec<ItemRef>,
    /// Layers either list has copper on.
    layers: Vec<LayerId>,
}

impl Changes {
    /// The tracks and vias of `net` that differ between `before` and `after`.
    pub(crate) fn of(before: &Board, after: &Board, net: NetId) -> Changes {
        let mut out = Changes { removed: Vec::new(), added: Vec::new(), layers: Vec::new() };
        for (id, t) in before.tracks().filter(|(_, t)| t.net == net) {
            if after.get_track(id) != Some(t) {
                out.removed.push(ItemRef::Track(id));
                out.layers.push(t.layer);
            }
        }
        for (id, t) in after.tracks().filter(|(_, t)| t.net == net) {
            if before.get_track(id) != Some(t) {
                out.added.push(ItemRef::Track(id));
                out.layers.push(t.layer);
            }
        }
        for (id, v) in before.vias().filter(|(_, v)| v.net == net) {
            if after.get_via(id) != Some(v) {
                out.removed.push(ItemRef::Via(id));
                out.layers.extend(v.layers.iter());
            }
        }
        for (id, v) in after.vias().filter(|(_, v)| v.net == net) {
            if before.get_via(id) != Some(v) {
                out.added.push(ItemRef::Via(id));
                out.layers.extend(v.layers.iter());
            }
        }
        out.layers.sort_unstable_by_key(|l| l.0);
        out.layers.dedup();
        out
    }

    /// Whether a changed item's copper on `layer` meets `rect`.
    fn near(&self, before: &Board, after: &Board, layer: LayerId, rect: Rect) -> bool {
        let meets = |b: &Board, it: ItemRef| b.item_shape(it, layer).is_some_and(|s| s.bbox().intersects(&rect));
        self.removed.iter().any(|&it| meets(before, it)) || self.added.iter().any(|&it| meets(after, it))
    }
}

/// A judgment's re-poured areas, to keep if the candidate is taken ([`PourCache::accept`]).
pub(crate) struct Pending {
    entries: Vec<(usize, Entry)>,
    changes: Changes,
}

/// Zone rasters and pour warnings of a board, kept while a pass changes it.
pub(crate) struct PourCache {
    /// The board's zone areas (`Board::copper_areas` order).
    areas: Vec<CopperArea>,
    /// Per area, for the board as it stands (`None`: not poured yet, or stale).
    state: Vec<Option<Entry>>,
}

impl PourCache {
    pub(crate) fn new(board: &Board) -> PourCache {
        let areas: Vec<CopperArea> = board.copper_areas().into_iter().filter(|a| a.zone.is_some()).collect();
        let state = vec![None; areas.len()];
        PourCache { areas, state }
    }

    fn entry(&mut self, board: &Board, k: usize) -> &Entry {
        if self.state[k].is_none() {
            let area = &self.areas[k];
            let mask = FillMask::of(board, area);
            let warnings = layout::pours_count(board, area, &Fill::label_of(&mask));
            self.state[k] = Some(Entry { mask, warnings, fresh: false });
        }
        self.state[k].as_ref().expect("poured")
    }

    /// Whether the pour warnings of the zones on each changed layer whose outline's box
    /// meets the changed box (1 mm round it) are no more on `after` than on `before`
    /// (`drc::layout::pours_near` on both boards), where `before` is the board this cache
    /// stands for and `after` differs from it only in copper of `net`. With the re-poured
    /// areas, for [`PourCache::accept`].
    pub(crate) fn kept(
        &mut self,
        before: &Board,
        after: &Board,
        net: NetId,
        changed: &[(LayerId, Rect)],
    ) -> (bool, Pending) {
        let ch = Changes::of(before, after, net);
        let mut pending = Pending {
            entries: Vec::new(),
            changes: Changes { removed: Vec::new(), added: Vec::new(), layers: Vec::new() },
        };
        let mut ok = true;
        for &(l, r) in changed {
            let r = r.inflate(1_000_000);
            let (mut was, mut now) = (0, 0);
            for k in 0..self.areas.len() {
                if self.areas[k].layer != l || !self.areas[k].outline.bbox().intersects(&r) {
                    continue;
                }
                let base = self.entry(before, k).clone();
                was += base.warnings;
                let e = match pending.entries.iter().find(|(j, _)| *j == k) {
                    Some((_, e)) => e.clone(),
                    None => {
                        let area = &self.areas[k];
                        let mask = base.mask.patched(before, after, area, &ch.removed, &ch.added);
                        let warnings = layout::pours_count(after, area, &Fill::label_of(&mask));
                        let e = Entry { mask, warnings, fresh: true };
                        pending.entries.push((k, e.clone()));
                        e
                    }
                };
                now += e.warnings;
            }
            if now > was {
                ok = false;
                break;
            }
        }
        pending.changes = ch;
        (ok, pending)
    }

    /// The candidate judged in `pending` (on `before`, this cache's board, against
    /// `after`) was taken: its areas stand for `after` now, and every other area poured so
    /// far is re-poured round the change (its warnings counted again unless neither its
    /// raster nor anything they read near it changed).
    pub(crate) fn accept(&mut self, before: &Board, after: &Board, pending: Pending) {
        let Pending { entries, changes } = pending;
        for (k, e) in entries {
            self.state[k] = Some(e);
        }
        for k in 0..self.areas.len() {
            let area = &self.areas[k];
            let Some(old) = &self.state[k] else { continue };
            if !changes.layers.contains(&area.layer) || old.fresh {
                continue;
            }
            let mask = old.mask.patched(before, after, area, &changes.removed, &changes.added);
            // The warnings read the raster, the zone net's copper over the zone and other
            // nets' vias near its outline.
            let near = area.outline.bbox().inflate(4 * layout::POUR_EDGE_MARGIN + router_core::fill::CELL);
            let touched = changes.near(before, after, area.layer, near);
            let warnings = if touched || mask.differs(&old.mask) {
                layout::pours_count(after, area, &Fill::label_of(&mask))
            } else {
                old.warnings
            };
            self.state[k] = Some(Entry { mask, warnings, fresh: false });
        }
        for e in self.state.iter_mut().flatten() {
            e.fresh = false;
        }
    }
}

/// The rasters of the pours of nets other than `net` on `layer` within `window` (index
/// into `areas`, raster): what [`window_shape`] measures before a local change, and
/// [`window_after`] re-pours after it.
pub(crate) fn window_masks(
    board: &Board,
    areas: &[CopperArea],
    net: NetId,
    layer: LayerId,
    window: Rect,
) -> Vec<(usize, FillMask)> {
    areas
        .iter()
        .enumerate()
        .filter(|(_, a)| a.zone.is_some() && a.net != net && a.layer == layer && a.outline.bbox().intersects(&window))
        .filter_map(|(k, a)| FillMask::of_window(board, a, window).map(|m| (k, m)))
        .collect()
}

/// `masks` (of `before`) as `after` pours them, the two boards differing in `ch`.
pub(crate) fn window_after(
    before: &Board,
    after: &Board,
    areas: &[CopperArea],
    masks: &[(usize, FillMask)],
    ch: &Changes,
) -> Vec<(usize, FillMask)> {
    masks.iter().map(|(k, m)| (*k, m.patched(before, after, &areas[*k], &ch.removed, &ch.added))).collect()
}

/// Slivers / necks (the DRC's `PourSliver` measure), the parts the necks leave, and
/// pieces of the windowed pours `masks`: compared before and after a local change.
pub(crate) fn window_shape(board: &Board, areas: &[CopperArea], masks: &[(usize, FillMask)]) -> (usize, usize, usize) {
    let mut out = (0, 0, 0);
    for (k, mask) in masks {
        let Some(zone) = areas[*k].zone else { continue };
        let fill = Fill::label_of(mask);
        // Pieces the EDA tool's refill drops (under the zone's minimum width) do not count.
        let vanish: Vec<u32> = board.zone(zone).min_thickness.map_or_else(Vec::new, |t| {
            fill.sliver_parts(t / 2).into_iter().filter(|&(_, parts)| parts == 0).map(|(id, _)| id).collect()
        });
        for (id, parts) in fill.sliver_parts(layout::POUR_MIN_WIDTH / 2) {
            if parts == 0 && vanish.contains(&id) {
                continue;
            }
            out.0 += 1;
            out.1 += parts;
        }
        out.2 += fill.pieces();
    }
    out
}
