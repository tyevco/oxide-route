//! Results remembered while a stage judges many copies of one board.
//!
//! An optimiser pass tries a local change, judges the whole board (connectivity with
//! pours, the layout rules with their pour checks) and keeps or drops it, thousands of
//! times; most zones are poured again each time although nothing they read changed.
//! Inside [`with_memo`] a zone's pour ([`fill`]) and its pour warnings ([`pours`]) are
//! reused when everything they read is the same as when they were computed, compared in
//! full (items by identity and value, not by a hash), so every result is the one computing
//! it again would give. Pads, keepouts, zones and rules are compared by identity only:
//! a stage running inside the memo must not change them.

use std::cell::RefCell;
use std::sync::Arc;

use crate::Board;
use crate::board::{CopperArea, Track, Via};
use crate::drc::Violation;
use crate::fill::Fill;
use crate::geom::Rect;
use crate::ids::{ItemRef, TrackId, ViaId};

/// An item as a remembered result read it.
#[derive(PartialEq)]
enum Item {
    Track(TrackId, Track),
    Via(ViaId, Via),
    /// Pads, keepouts and other items that do not change inside the memo.
    Fixed(ItemRef),
}

impl Item {
    fn order(&self) -> ItemRef {
        match self {
            Item::Track(id, _) => ItemRef::Track(*id),
            Item::Via(id, _) => ItemRef::Via(*id),
            Item::Fixed(it) => *it,
        }
    }
}

/// The items on `area`'s layer in `rect`, sorted (the index's order depends on its
/// history), leaving out tracks and vias `skip` names.
fn items_in(board: &Board, area: &CopperArea, rect: Rect, skip: &dyn Fn(ItemRef) -> bool) -> Vec<Item> {
    let mut items: Vec<Item> = board
        .query_rect(area.layer, rect)
        .filter(|&it| !skip(it))
        .map(|it| match it {
            ItemRef::Track(id) => Item::Track(id, board.track(id).clone()),
            ItemRef::Via(id) => Item::Via(id, board.via(id).clone()),
            other => Item::Fixed(other),
        })
        .collect();
    items.sort_unstable_by_key(Item::order);
    items
}

/// The area without the pour piece it may stand for (a pour reads the outline only).
fn bare(area: &CopperArea) -> CopperArea {
    CopperArea { piece: None, ..area.clone() }
}

/// What [`Fill::of`] reads: the area, and every item where the raster looks for items
/// but the tracks and vias of the zone's own net (they never cut it).
#[derive(PartialEq)]
struct FillKey {
    area: CopperArea,
    items: Vec<Item>,
}

/// What `drc::layout::pours_of` reads besides the pour: every item near the zone (its
/// own net's copper reaches the pieces; other nets' vias by the outline wrap it).
#[derive(PartialEq)]
struct PoursKey {
    fill: FillKey,
    items: Vec<Item>,
    vias: Vec<(ViaId, Via)>,
}

#[derive(Default)]
struct Memo {
    /// Most recent last.
    fills: Vec<(FillKey, Arc<Fill>)>,
    pours: Vec<(PoursKey, Arc<Vec<Violation>>)>,
}

/// Results a memo keeps at most, per kind (more than a board has zone areas, so a sweep
/// over all of them does not push out what the next sweep reads).
const ENTRIES: usize = 512;

/// Raster cells the remembered pours may hold together (4 bytes each).
const FILL_CELLS: usize = 64 << 20;

thread_local! {
    static MEMO: RefCell<Option<Memo>> = const { RefCell::new(None) };
}

/// Runs `f` with pours and pour warnings remembered on this thread (see the module). For
/// stages that change no pad, keepout, zone or rule while it runs.
pub fn with_memo<R>(f: impl FnOnce() -> R) -> R {
    let outer = MEMO.with(|m| m.borrow_mut().replace(Memo::default()));
    let out = f();
    MEMO.with(|m| *m.borrow_mut() = outer);
    out
}

fn active() -> bool {
    MEMO.with(|m| m.borrow().is_some())
}

/// Looks `key` up in the list `pick` selects (moving a hit to the end), else computes it
/// and keeps it.
fn lookup<K: PartialEq, V>(
    key: K,
    pick: impl Fn(&mut Memo) -> &mut Vec<(K, Arc<V>)>,
    weight: impl Fn(&V) -> usize,
    budget: usize,
    make: impl FnOnce() -> V,
) -> Arc<V> {
    let hit = MEMO.with(|m| {
        let mut m = m.borrow_mut();
        let list = pick(m.as_mut()?);
        let at = list.iter().position(|(k, _)| *k == key)?;
        let e = list.remove(at);
        let v = e.1.clone();
        list.push(e);
        Some(v)
    });
    if let Some(v) = hit {
        return v;
    }
    let v = Arc::new(make());
    MEMO.with(|m| {
        if let Some(memo) = m.borrow_mut().as_mut() {
            let list = pick(memo);
            list.push((key, v.clone()));
            let mut total: usize = list.iter().map(|(_, x)| weight(x)).sum();
            while list.len() > 1 && (list.len() > ENTRIES || total > budget) {
                total -= weight(&list[0].1);
                list.remove(0);
            }
        }
    });
    v
}

fn fill_key(board: &Board, area: &CopperArea) -> FillKey {
    let half = board.rules.limits.min_trace_width / 2;
    let reach = area.outline.bbox().inflate(board.rules.max_clearance().max(board.area_clearance(area)) + half);
    let own = |it: ItemRef| match it {
        ItemRef::Track(id) => board.track(id).net == area.net,
        ItemRef::Via(id) => board.via(id).net == area.net,
        _ => false,
    };
    FillKey { area: bare(area), items: items_in(board, area, reach, &own) }
}

/// The pour of `area` (`make` pours it), remembered inside [`with_memo`].
pub fn fill(board: &Board, area: &CopperArea, make: impl FnOnce() -> Fill) -> Arc<Fill> {
    if !active() {
        return Arc::new(make());
    }
    lookup(fill_key(board, area), |m| &mut m.fills, Fill::cells, FILL_CELLS, make)
}

/// The pour warnings of `area` (`make` gives them, from its pour), remembered inside
/// [`with_memo`]. `near` is how far round the outline's box they read items.
pub fn pours(
    board: &Board,
    area: &CopperArea,
    near: crate::units::Coord,
    make: impl FnOnce() -> Vec<Violation>,
) -> Arc<Vec<Violation>> {
    if !active() {
        return Arc::new(make());
    }
    let bb = area.outline.bbox().inflate(near);
    let vias: Vec<(ViaId, Via)> = board
        .vias()
        .filter(|(_, v)| v.net != area.net && v.layers.contains(area.layer) && bb.contains(v.position))
        .map(|(id, v)| (id, v.clone()))
        .collect();
    let key =
        PoursKey { fill: fill_key(board, area), items: items_in(board, area, area.outline.bbox(), &|_| false), vias };
    lookup(key, |m| &mut m.pours, |_| 1, ENTRIES, make)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::board::{FixedState, Zone};
    use crate::geom::{Point, Polygon};
    use crate::layer::{LayerId, Stackup};
    use crate::rules::{LayerRule, NetClass, Rules};
    use crate::units::UM;

    fn mm(x: f64, y: f64) -> Point {
        Point::new((x * 1e6).round() as i64, (y * 1e6).round() as i64)
    }

    /// Inside the memo, pours and pour warnings follow every change of the board as if
    /// computed afresh: tracks of the zone's net and of others added, moved and removed.
    #[test]
    fn remembered_pours_follow_the_board() {
        let rules = Rules::new(NetClass::new("default", LayerRule::new(150 * UM, 150 * UM)));
        let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, mm(30.0, 20.0)));
        let mut b = Board::new("t", Stackup::kicad_signal(2), rules, outline);
        let gnd = b.add_net("GND", None).unwrap();
        let sig = b.add_net("S", None).unwrap();
        b.add_zone(Zone {
            name: None,
            net: gnd,
            layer: LayerId(0),
            outline: Polygon::from_rect(&Rect::new(mm(1.0, 1.0), mm(29.0, 19.0))),
            priority: 0,
            holes: vec![],
            thermal: None,
            hatched: false,
            clearance: None,
            min_thickness: None,
            remove_islands: None,
        })
        .unwrap();
        let fresh = |b: &Board| {
            let areas = b.copper_areas();
            let fills: Vec<Vec<Option<u32>>> = areas
                .iter()
                .map(|a| {
                    let f = Fill::of(b, a);
                    (0..30).map(|k| f.piece_at(mm(k as f64, 10.0))).collect()
                })
                .collect();
            (fills, crate::drc::layout::layout_rules(b))
        };
        let remembered = |b: &Board| {
            let areas = b.copper_areas();
            let fills: Vec<Vec<Option<u32>>> = areas
                .iter()
                .map(|a| {
                    let f = Fill::shared(b, a);
                    (0..30).map(|k| f.piece_at(mm(k as f64, 10.0))).collect()
                })
                .collect();
            (fills, crate::drc::layout::layout_rules(b))
        };
        with_memo(|| {
            assert_eq!(remembered(&b), fresh(&b));
            let t = b.add_track(sig, LayerId(0), mm(15.0, 0.5), mm(15.0, 19.5), 200 * UM, FixedState::Unfixed).unwrap();
            assert_eq!(remembered(&b), fresh(&b));
            // Same again: remembered.
            assert_eq!(remembered(&b), fresh(&b));
            let g = b.add_track(gnd, LayerId(0), mm(3.0, 3.0), mm(8.0, 3.0), 200 * UM, FixedState::Unfixed).unwrap();
            assert_eq!(remembered(&b), fresh(&b));
            b.remove_track(t);
            assert_eq!(remembered(&b), fresh(&b));
            b.remove_track(g);
            b.add_track(sig, LayerId(0), mm(10.0, 0.5), mm(10.0, 10.0), 300 * UM, FixedState::Unfixed).unwrap();
            assert_eq!(remembered(&b), fresh(&b));
        });
    }
}
