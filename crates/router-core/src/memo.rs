//! Results remembered while a stage judges many copies of one board.
//!
//! An optimiser pass tries a local change, judges the whole board (connectivity with
//! pours, the layout rules with their pour checks, the whole DRC) and keeps or drops it,
//! thousands of times; most zones are poured again each time although nothing they read
//! changed. Inside [`with_memo`] a zone's pour ([`fill`]), its pour warnings ([`pours`])
//! and its thermal pads ([`thermals`]) are reused when everything they read is the same as
//! when they were computed, compared in full (items by identity and value, not by a hash),
//! so every result is the one computing it again would give. Pads, nets, padstacks,
//! keepouts and zones are compared by identity (`board::Design`: a board that changed one
//! shares no result with the board it was copied from); rules are not compared: a stage
//! running inside the memo must not change them.
//!
//! A pour that is not remembered is made from one that is: the most alike remembered pour
//! of the zone, poured again round the copper that differs (`fill::Poured::patched`), which
//! gives the same raster.
//!
//! The memo belongs to the thread that called [`with_memo`]. Work it hands to other
//! threads sees it only where they take it over ([`handle`], [`Handle::enter`]), as the
//! DRC's parallel checks do; they then share it, each result made once.

use std::cell::RefCell;
use std::sync::{Arc, Mutex, OnceLock, PoisonError};

use rayon::prelude::*;

use crate::Board;
use crate::board::{CopperArea, Design, Track, Via};
use crate::drc::{PourTrace, ThermalPad, Violation};
use crate::fill::{Fill, Poured};
use crate::geom::Rect;
use crate::ids::{ItemRef, PadId, TrackId, ViaId};

/// An item as a remembered result read it.
#[derive(PartialEq)]
enum Item {
    Track(TrackId, Track),
    Via(ViaId, Via),
    /// Pads, keepouts and other items of the board's `Design`.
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

    /// The box of its copper on `layer` (`None`: none there, or an item that never changes).
    fn bbox(&self, layer: crate::LayerId) -> Option<Rect> {
        match self {
            Item::Track(_, t) => Some(t.shape().bbox()),
            Item::Via(_, v) => v.shape_on(layer).map(|s| s.bbox()),
            Item::Fixed(_) => None,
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
    design: Design,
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

/// What `drc::pour_traces` reads of one pour: everything that cuts it, and every item in its
/// box (its own net's pads and vias are what it feeds).
#[derive(PartialEq)]
struct TracesKey {
    fill: FillKey,
    items: Vec<Item>,
}

/// What `drc::thermal_pads` reads of one pour: the pour, the box its layer is read in with
/// every item there, and the tracks at its thermal pads on other layers (one can join a
/// through pad).
#[derive(PartialEq)]
struct ThermalKey {
    design: Design,
    area: CopperArea,
    reach: Rect,
    items: Vec<Item>,
    joined: Vec<Item>,
}

impl ThermalKey {
    /// Items it holds.
    fn len(&self) -> usize {
        self.items.len() + self.joined.len()
    }
}

/// The items of two sorted lists that differ: those only in `old` (or changed), those only
/// in `new` (or changed). `None` past `limit` of them.
fn changed<'a>(old: &'a [Item], new: &'a [Item], limit: usize) -> Option<(Vec<&'a Item>, Vec<&'a Item>)> {
    let (mut gone, mut come) = (Vec::new(), Vec::new());
    let (mut i, mut j) = (0, 0);
    while i < old.len() || j < new.len() {
        if gone.len() + come.len() > limit {
            return None;
        }
        let order = match (old.get(i), new.get(j)) {
            (Some(a), Some(b)) => a.order().cmp(&b.order()),
            (Some(_), None) => std::cmp::Ordering::Less,
            _ => std::cmp::Ordering::Greater,
        };
        if order.is_eq() && old[i] == new[j] {
            (i, j) = (i + 1, j + 1);
            continue;
        }
        if order.is_le() {
            gone.push(&old[i]);
            i += 1;
        }
        if order.is_ge() {
            come.push(&new[j]);
            j += 1;
        }
    }
    Some((gone, come))
}

/// A remembered result: what it read, and the result once it is made (whoever asks for it
/// first makes it, others wait for it).
struct Entry<K, V> {
    key: K,
    value: OnceLock<V>,
}

/// Remembered results of one kind, most recent last.
type Kept<K, V> = Vec<Arc<Entry<K, V>>>;

#[derive(Default)]
struct Memo {
    fills: Kept<FillKey, Poured>,
    pours: Kept<PoursKey, Arc<Vec<Violation>>>,
    thermals: Kept<ThermalKey, Arc<Vec<ThermalPad>>>,
    traces: Kept<TracesKey, Arc<Vec<PourTrace>>>,
}

/// Drops the oldest results past [`ENTRIES`] of them or `budget` of `weight` in all.
fn trim<K, V>(list: &mut Kept<K, V>, weight: impl Fn(&Entry<K, V>) -> usize, budget: usize) {
    let mut total: usize = list.iter().map(|e| weight(e)).sum();
    let mut old = 0;
    while old + 1 < list.len() && (list.len() - old > ENTRIES || total > budget) {
        total -= weight(&list[old]);
        old += 1;
    }
    list.drain(..old);
}

/// Results a memo keeps at most, per kind (more than a board has zone areas, so a sweep
/// over all of them does not push out what the next sweep reads).
const ENTRIES: usize = 512;

/// Raster cells the remembered pours may hold together (4 bytes each).
const FILL_CELLS: usize = 64 << 20;

/// Items the keys of the remembered thermal pads may hold together (about 100 bytes each).
const THERMAL_ITEMS: usize = 400_000;

/// Remembered pours of a zone looked at for the one most like a new one.
const ALIKE: usize = 8;

/// Items that may differ for a pour to be made from a remembered one.
const PATCH_ITEMS: usize = 200;

/// The memo a thread works in, to take over on another ([`handle`]); empty outside
/// [`with_memo`].
#[derive(Clone, Default)]
pub struct Handle(Option<Arc<Mutex<Memo>>>);

thread_local! {
    static MEMO: RefCell<Handle> = const { RefCell::new(Handle(None)) };
}

/// This thread's memo.
pub fn handle() -> Handle {
    MEMO.with(|m| m.borrow().clone())
}

impl Handle {
    /// An empty memo of its own, for boards judged by other rules than the thread's
    /// ([`with_memo`]'s results are for one set of rules).
    pub fn fresh() -> Handle {
        Handle(Some(Arc::default()))
    }

    /// Runs `f` with this memo as the thread's, whatever the thread's own was (a worker may
    /// be lent to other work in the middle of its own).
    pub fn enter<R>(&self, f: impl FnOnce() -> R) -> R {
        struct Back(Handle);
        impl Drop for Back {
            fn drop(&mut self) {
                let own = std::mem::take(&mut self.0);
                MEMO.with(|m| *m.borrow_mut() = own);
            }
        }
        let _back = Back(MEMO.with(|m| m.replace(self.clone())));
        f()
    }

    /// This memo, or a new one where there is none: for a function that reads the same
    /// pours several times over and is also called outside [`with_memo`].
    pub(crate) fn or_new(self) -> Handle {
        if self.0.is_some() { self } else { Handle(Some(Arc::default())) }
    }
}

/// Runs `f` with pours, pour warnings and thermal pads remembered on this thread (see the
/// module). For stages that change no rule while they run; inside another `with_memo` it
/// is part of that one.
pub fn with_memo<R>(f: impl FnOnce() -> R) -> R {
    handle().or_new().enter(f)
}

/// Runs `f` and `g` at the same time and gives both results, both in this thread's memo.
pub fn join<A, B: Send>(f: impl FnOnce() -> A, g: impl FnOnce() -> B + Send) -> (A, B) {
    let memo = handle();
    std::thread::scope(|s| {
        let other = s.spawn(move || memo.enter(g));
        let a = f();
        let b = other.join().unwrap_or_else(|e| std::panic::resume_unwind(e));
        (a, b)
    })
}

/// `f` of each of `items`, in their order, made in parallel, all in this thread's memo. Never
/// inside the making of a remembered result: the thread making it could then be lent to work
/// that waits for that very result.
pub(crate) fn par_map<T: Sync, R: Send>(items: &[T], f: impl Fn(&T) -> R + Sync) -> Vec<R> {
    let memo = handle();
    items.par_iter().map(|x| memo.enter(|| f(x))).collect()
}

/// The entry of `key` in the list `pick` selects (moved to the end), added if there is none.
fn entry<K: PartialEq, V>(
    memo: &Mutex<Memo>,
    key: K,
    pick: impl Fn(&mut Memo) -> &mut Kept<K, V>,
    weight: impl Fn(&Entry<K, V>) -> usize,
    budget: usize,
) -> Arc<Entry<K, V>> {
    let mut memo = memo.lock().unwrap_or_else(PoisonError::into_inner);
    let list = pick(&mut memo);
    let e = match list.iter().rposition(|e| e.key == key) {
        Some(at) => list.remove(at),
        None => Arc::new(Entry { key, value: OnceLock::new() }),
    };
    list.push(e.clone());
    trim(list, weight, budget);
    e
}

fn fill_key(board: &Board, area: &CopperArea) -> FillKey {
    let half = board.rules.limits.min_trace_width / 2;
    let reach = area.outline.bbox().inflate(board.rules.max_clearance().max(board.area_clearance(area)) + half);
    let own = |it: ItemRef| match it {
        ItemRef::Track(id) => board.track(id).net == area.net,
        ItemRef::Via(id) => board.via(id).net == area.net,
        _ => false,
    };
    FillKey { design: board.design(), area: bare(area), items: items_in(board, area, reach, &own) }
}

/// The pour of `area`, remembered inside [`with_memo`].
pub fn fill(board: &Board, area: &CopperArea) -> Arc<Fill> {
    let Handle(Some(memo)) = handle() else { return Arc::new(Fill::of(board, area)) };
    // (A pour still being made weighs nothing yet; the next trim counts it.)
    let weight = |e: &Entry<FillKey, Poured>| e.value.get().map_or(0, |p| p.fill.cells());
    let e = entry(&memo, fill_key(board, area), |m| &mut m.fills, weight, FILL_CELLS);
    e.value.get_or_init(|| poured(&memo, board, area, &e.key)).fill.clone()
}

/// The pour of `area` (`key`), made from the most alike remembered pour of the zone if
/// there is one alike enough.
fn poured(memo: &Mutex<Memo>, board: &Board, area: &CopperArea, key: &FillKey) -> Poured {
    let alike: Vec<Arc<Entry<FillKey, Poured>>> = {
        let memo = memo.lock().unwrap_or_else(PoisonError::into_inner);
        let same = |e: &&Arc<Entry<FillKey, Poured>>| {
            e.value.get().is_some() && e.key.design == key.design && e.key.area == key.area
        };
        memo.fills.iter().rev().filter(same).take(ALIKE).cloned().collect()
    };
    let nearest = alike
        .iter()
        .filter_map(|e| Some((e.value.get()?, changed(&e.key.items, &key.items, PATCH_ITEMS)?)))
        .min_by_key(|(_, (gone, come))| gone.len() + come.len());
    match nearest {
        Some((old, (gone, come))) => {
            let gone: Vec<Rect> = gone.iter().filter_map(|i| i.bbox(area.layer)).collect();
            let come: Vec<ItemRef> = come.iter().map(|i| i.order()).collect();
            old.patched(board, area, &gone, &come)
        }
        None => Poured::of(board, area),
    }
}

/// The pour warnings of `area` (`make` gives them, from its pour), remembered inside
/// [`with_memo`]. `near` is how far round the outline's box they read items.
pub fn pours(
    board: &Board,
    area: &CopperArea,
    near: crate::units::Coord,
    make: impl FnOnce() -> Vec<Violation>,
) -> Arc<Vec<Violation>> {
    let Handle(Some(memo)) = handle() else { return Arc::new(make()) };
    let bb = area.outline.bbox().inflate(near);
    let vias: Vec<(ViaId, Via)> = board
        .vias()
        .filter(|(_, v)| v.net != area.net && bb.contains(v.position))
        .map(|(id, v)| (id, v.clone()))
        .collect();
    let key =
        PoursKey { fill: fill_key(board, area), items: items_in(board, area, area.outline.bbox(), &|_| false), vias };
    let e = entry(&memo, key, |m| &mut m.pours, |_| 1, ENTRIES);
    e.value.get_or_init(|| Arc::new(make())).clone()
}

/// Other nets' traces in the pour of `area` (`make` gives them, from its pour), remembered
/// inside [`with_memo`].
pub fn traces(board: &Board, area: &CopperArea, make: impl FnOnce() -> Vec<PourTrace>) -> Arc<Vec<PourTrace>> {
    let Handle(Some(memo)) = handle() else { return Arc::new(make()) };
    // Of the net's own copper only its vias feed the pour; its tracks do not matter.
    let own = |it: ItemRef| matches!(it, ItemRef::Track(t) if board.track(t).net == area.net);
    let key = TracesKey { fill: fill_key(board, area), items: items_in(board, area, area.outline.bbox(), &own) };
    let e = entry(&memo, key, |m| &mut m.traces, |_| 1, ENTRIES);
    e.value.get_or_init(|| Arc::new(make())).clone()
}

/// The thermal pads of `area` (`make` finds them among `pads`), remembered inside
/// [`with_memo`]. `reach` is the box they read items of its layer in (the pours that cut
/// it included); on their other layers they read the tracks that touch a pad.
pub fn thermals(
    board: &Board,
    area: &CopperArea,
    pads: &[PadId],
    reach: Rect,
    make: impl FnOnce() -> Vec<ThermalPad>,
) -> Arc<Vec<ThermalPad>> {
    let Handle(Some(memo)) = handle() else { return Arc::new(make()) };
    let mut joined = Vec::new();
    for &p in pads {
        let pad = board.pad(p);
        let Some(shape) = pad.shape_on(area.layer) else { continue };
        for l in pad.layers.iter().filter(|&l| l != area.layer) {
            joined.extend(board.query_rect(l, shape.bbox()).filter_map(|it| match it {
                ItemRef::Track(id) => Some(Item::Track(id, board.track(id).clone())),
                _ => None,
            }));
        }
    }
    joined.sort_unstable_by_key(Item::order);
    let items = items_in(board, area, reach, &|_| false);
    let key = ThermalKey { design: board.design(), area: bare(area), reach, items, joined };
    let e = entry(&memo, key, |m| &mut m.thermals, |e| e.key.len(), THERMAL_ITEMS);
    e.value.get_or_init(|| Arc::new(make())).clone()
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
            // Two boards at once, on two threads.
            let mut c = b.clone();
            c.add_track(sig, LayerId(0), mm(20.0, 0.5), mm(20.0, 19.5), 200 * UM, FixedState::Unfixed).unwrap();
            let (x, y) = join(|| remembered(&b), || remembered(&c));
            assert_eq!((x, y), (fresh(&b), fresh(&c)));
            assert_eq!(remembered(&c), fresh(&c));
            b.remove_track(g);
            b.add_track(sig, LayerId(0), mm(10.0, 0.5), mm(10.0, 10.0), 300 * UM, FixedState::Unfixed).unwrap();
            assert_eq!(remembered(&b), fresh(&b));
        });
    }
}
