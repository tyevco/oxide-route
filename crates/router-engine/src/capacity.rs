//! Whether a net's reshaped copper carries what it did, parallel strands included.
//!
//! Track widths alone do not say: two strands side by side carry twice one's current, two
//! drawn over each other hardly more than one. So the copper itself is measured. Round what
//! changed on a layer the net's copper (tracks, pads, vias, its own pours) is rastered as
//! it was and as it would be. The places it is fed or tapped there (pads, vias, and where
//! copper goes on past the window) are split in two sides, every way there is, and the
//! narrowest cut between the sides, all ways together, is compared: the largest flow through
//! the cells. What is outside the window did not change, so no cut of the net anywhere gets
//! narrower where none in the window does. With more than [`ALL_SPLITS`] such places every one
//! against every other is compared, and of the [`MAX_TERMINALS`] nearest the change one or two
//! against the rest.

use std::collections::HashMap;
use std::sync::Arc;

use router_core::board::Track;
use router_core::fill::Fill;
use router_core::ids::{ItemRef, NetId, TrackId};
use router_core::units::Coord;
use router_core::{Board, LayerId, Point, Rect, Shape};

/// Raster cell: usual track widths are multiples of it, so a strip covers as many cells
/// wherever it lies.
const CELL: Coord = 12_500;
/// The raster's offset, so no track edge runs through cell centres.
const OFFSET: Coord = 6_287;
/// Most cells of a window; a larger one gets larger cells.
const MAX_CELLS: Coord = 100_000;
/// Copper kept round the change.
const MARGIN: Coord = 300_000;
/// What a cut may measure less (of itself, and in nm): the raster's own error, up to two and
/// a half cells on tracks of the same width laid at another angle. (Its caller holds
/// the widths themselves.)
const SLACK: (f64, f64) = (0.04, 32_500.0);
/// Most places fed or tapped of which one or two are split from the rest, the nearest to the
/// middle of the change first.
const MAX_TERMINALS: usize = 8;

/// Most places fed or tapped of which every split in two sides is compared.
const ALL_SPLITS: usize = 5;

/// The steps between cells that carry flow, and what each does, in [`PER_CELL`]ths of a
/// cell's width: weighted so that a cut measures its length at any angle (Cauchy–Crofton,
/// 16 directions), in small whole numbers so the flow is found in few steps.
const STEPS: [(i32, i32, i32); 8] =
    [(1, 0, 8), (0, 1, 8), (1, 1, 4), (1, -1, 4), (2, 1, 3), (1, 2, 3), (2, -1, 3), (1, -2, 3)];
/// See [`STEPS`].
const PER_CELL: f64 = 34.5;

/// Whether `net`'s copper on `after`, a changed copy of `now`, itself one of `before`, carries
/// at least what `before`'s did between any two places it is fed or tapped at (see the
/// module), wherever `after` is not as `now` is. Against `before`, not `now`: what one change
/// may lose to the raster's error, many may not.
pub(crate) fn carries_as_much(before: &Board, now: &Board, after: &Board, net: NetId) -> bool {
    let moved: Vec<(LayerId, Rect)> = changed_rects(now, after, net)
        .into_iter()
        .flat_map(|(l, a, b)| a.into_iter().chain(b).map(move |r| (l, r)))
        .collect();
    changed_rects(before, after, net).into_iter().all(|(l, taken, laid)| {
        // Changes near each other are one: a window each.
        let mut windows: Vec<(Rect, bool)> = Vec::new();
        for (mut r, mut took) in taken.into_iter().map(|r| (r, true)).chain(laid.into_iter().map(|r| (r, false))) {
            while let Some(k) = windows.iter().position(|w| w.0.intersects(&r)) {
                let w = windows.swap_remove(k);
                (r, took) = (r.union(&w.0), took || w.1);
            }
            windows.push((r, took));
        }
        windows.retain(|(w, took)| *took && moved.iter().any(|m| m.0 == l && m.1.intersects(w)));
        windows.sort_by_key(|(w, _)| (w.min.x, w.min.y));
        windows.into_iter().all(|(w, _)| window_carries(before, after, net, l, w))
    })
}

/// Round `net`'s tracks that `after` has no more and that it has new, by layer. Pieces a
/// change left as they were (split, merged) are no change.
fn changed_rects(before: &Board, after: &Board, net: NetId) -> Vec<(LayerId, Vec<Rect>, Vec<Rect>)> {
    let of = |b: &Board| -> HashMap<TrackId, Track> {
        b.tracks().filter(|(_, t)| t.net == net).map(|(id, t)| (id, t.clone())).collect()
    };
    let (was, now) = (of(before), of(after));
    let gone: Vec<&Track> = was.iter().filter(|(id, _)| !now.contains_key(id)).map(|x| x.1).collect();
    let new: Vec<&Track> = now.iter().filter(|(id, _)| !was.contains_key(id)).map(|x| x.1).collect();
    let mut layers: Vec<LayerId> = gone.iter().chain(&new).map(|t| t.layer).collect();
    layers.sort();
    layers.dedup();
    let rest = |l: LayerId, of: &[&Track], other: &[&Track]| -> Vec<Rect> {
        let kept = |t: &Track| other.iter().any(|o| o.layer == l && o.width >= t.width && covers(o, t));
        let of = of.iter().filter(|t| t.layer == l && !kept(t));
        of.map(|t| Rect::new(t.seg.a, t.seg.b).inflate(t.width + MARGIN)).collect()
    };
    layers.into_iter().map(|l| (l, rest(l, &gone, &new), rest(l, &new, &gone))).collect()
}

/// Whether track `a` runs all along `b`.
fn covers(a: &Track, b: &Track) -> bool {
    a.seg.contains_point(b.seg.a) && a.seg.contains_point(b.seg.b)
}

fn window_carries(before: &Board, after: &Board, net: NetId, l: LayerId, w: Rect) -> bool {
    let grid = Raster::over(w);
    let pours: Vec<Arc<Fill>> = before
        .areas_of(net)
        .iter()
        .filter(|a| a.layer == l && a.zone.is_some() && a.outline.bbox().intersects(&w))
        .map(|a| Fill::shared(before, a))
        .collect();
    let (a, b) = (grid.copper(before, net, l, w, &pours), grid.copper(after, net, l, w, &pours));
    // Copper only added, or taken where other copper of the net lies: nothing carries less.
    if a.iter().zip(&b).all(|(was, now)| !was || *now) {
        return true;
    }
    let taps = grid.taps(before, after, net, l, w, [&a, &b]);
    let mid = Point::new((w.min.x + w.max.x) / 2, (w.min.y + w.max.y) / 2);
    let mut taps: Vec<(f64, Vec<u32>)> =
        taps.into_iter().map(|t| (t.iter().map(|&c| grid.at(c).dist(mid)).fold(f64::INFINITY, f64::min), t)).collect();
    taps.sort_by(|x, y| x.0.total_cmp(&y.0).then_with(|| x.1.cmp(&y.1)));
    let taps: Vec<Vec<u32>> = taps.into_iter().map(|t| t.1).collect();
    let (all, n) = (taps.len(), taps.len().min(MAX_TERMINALS));
    let holds = |was: f64, now: f64| {
        let least = was - (SLACK.0 * was).max(SLACK.1 / grid.cell as f64);
        let ok = least <= 0.0 || now >= least;
        if !ok {
            let mm = |v: f64| v * grid.cell as f64 / 1e6;
            tracing::trace!(target: "clean_held", at = %before.at_mm(mid), was = mm(was), now = mm(now), "a cut gets narrower (mm)");
        }
        ok
    };
    let (mut fa, mut fb) = (Flow::new(&grid, &a, &taps), Flow::new(&grid, &b, &taps));
    let mut both = |f: &(dyn Fn(&mut Flow) -> Vec<f64> + Sync)| {
        let (was, now) = rayon::join(|| f(&mut fa), || f(&mut fb));
        was.iter().zip(&now).all(|(was, now)| holds(*was, *now))
    };
    // The first tap is always on the second side: the other way round is the same split.
    let few = |side: u32| n <= ALL_SPLITS || side.count_ones() <= 2 || side.count_ones() as usize >= n - 2;
    // Every two of them all: a strand's own ends may be far from the middle.
    (all <= ALL_SPLITS || both(&|f| f.cuts(all)))
        && (1..1u32 << n.saturating_sub(1)).filter(|&k| few(k)).all(|k| both(&|f| vec![f.split(n, k << 1)]))
}

/// A window's cells.
struct Raster {
    origin: Point,
    cell: Coord,
    nx: u32,
    ny: u32,
}

impl Raster {
    fn over(w: Rect) -> Raster {
        let mut cell = CELL;
        while (w.width() / cell + 1) * (w.height() / cell + 1) > MAX_CELLS {
            cell *= 2;
        }
        let snap = |v: Coord| v.div_euclid(CELL) * CELL + OFFSET;
        Raster {
            origin: Point::new(snap(w.min.x), snap(w.min.y)),
            cell,
            nx: (w.width() / cell + 1) as u32,
            ny: (w.height() / cell + 1) as u32,
        }
    }

    fn at(&self, c: u32) -> Point {
        let (i, j) = (Coord::from(c % self.nx), Coord::from(c / self.nx));
        self.origin + Point::new(i * self.cell, j * self.cell)
    }

    /// Calls `f` on every cell whose centre `shape` covers.
    fn each(&self, shape: &Shape, mut f: impl FnMut(u32)) {
        let bb = shape.bbox();
        let clamp = |v: Coord, n: u32| v.div_euclid(self.cell).clamp(0, Coord::from(n) - 1) as u32;
        let (i0, i1) = (clamp(bb.min.x - self.origin.x, self.nx), clamp(bb.max.x - self.origin.x + self.cell, self.nx));
        let (j0, j1) = (clamp(bb.min.y - self.origin.y, self.ny), clamp(bb.max.y - self.origin.y + self.cell, self.ny));
        for j in j0..=j1 {
            for i in i0..=i1 {
                let c = j * self.nx + i;
                if shape.contains_point(self.at(c)) {
                    f(c);
                }
            }
        }
    }

    /// The cells `net`'s copper covers on `l`.
    fn copper(&self, b: &Board, net: NetId, l: LayerId, w: Rect, pours: &[Arc<Fill>]) -> Vec<bool> {
        let mut out = vec![false; (self.nx * self.ny) as usize];
        for it in b.query_rect(l, w).filter(|&it| b.item_net(it) == Some(net)) {
            if matches!(it, ItemRef::Track(_) | ItemRef::Pad(_) | ItemRef::Via(_))
                && let Some(s) = b.item_shape(it, l)
            {
                self.each(&s, |c| out[c as usize] = true);
            }
        }
        for (c, x) in out.iter_mut().enumerate().filter(|(_, x)| !**x) {
            let p = self.at(c as u32);
            *x = pours.iter().any(|f| f.piece_at(p).is_some());
        }
        out
    }

    /// Where the net is fed or tapped: its pads and vias on both boards, and where copper
    /// on both reaches the window's rim, each as the cells it covers.
    fn taps(&self, a: &Board, b: &Board, net: NetId, l: LayerId, w: Rect, copper: [&[bool]; 2]) -> Vec<Vec<u32>> {
        let mut out: Vec<Vec<u32>> = Vec::new();
        for it in a.query_rect(l, w).filter(|&it| a.item_net(it) == Some(net)) {
            let same = match it {
                ItemRef::Pad(_) => true,
                ItemRef::Via(v) => b.get_via(v).is_some_and(|x| x.position == a.via(v).position),
                _ => false,
            };
            if same && let Some(s) = a.item_shape(it, l) {
                let mut cells = Vec::new();
                self.each(&s, |c| cells.push(c));
                if !cells.is_empty() {
                    out.push(cells);
                }
            }
        }
        // Along the rim, run by run.
        let (nx, ny) = (self.nx, self.ny);
        let rim = (0..nx)
            .chain((1..ny).map(|j| j * nx + nx - 1))
            .chain((0..nx.saturating_sub(1)).rev().map(|i| (ny - 1) * nx + i))
            .chain((1..ny.saturating_sub(1)).rev().map(|j| j * nx));
        let mut run: Vec<u32> = Vec::new();
        for c in rim {
            if copper.iter().all(|m| m[c as usize]) {
                run.push(c);
            } else if !run.is_empty() {
                out.push(std::mem::take(&mut run));
            }
        }
        if !run.is_empty() {
            out.push(run);
        }
        out
    }
}

/// Largest flows through copper cells (Dinic's algorithm), the cells of each tap one node.
struct Flow {
    /// Per node: its arcs.
    first: Vec<u32>,
    to: Vec<u32>,
    /// Per arc: the same arc the other way.
    back: Vec<u32>,
    full: Vec<i32>,
    room: Vec<i32>,
    level: Vec<u32>,
    next: Vec<u32>,
}

const NONE: u32 = u32::MAX;

impl Flow {
    fn new(grid: &Raster, copper: &[bool], taps: &[Vec<u32>]) -> Flow {
        let mut node = vec![NONE; copper.len()];
        for (k, t) in taps.iter().enumerate() {
            for &c in t {
                node[c as usize] = k as u32;
            }
        }
        let mut n = taps.len() as u32;
        for (c, _) in copper.iter().enumerate().filter(|x| *x.1) {
            if node[c] == NONE {
                node[c] = n;
                n += 1;
            }
        }
        // Two more nodes, for the sides of a split; no copper joins them.
        let mut arcs: Vec<(u32, u32, i32)> = (0..taps.len() as u32).flat_map(|k| [(k, n, 0), (k, n + 1, 0)]).collect();
        n += 2;
        for (c, &u) in node.iter().enumerate().filter(|x| *x.1 != NONE) {
            let (i, j) = (c as i32 % grid.nx as i32, c as i32 / grid.nx as i32);
            for (dx, dy, w) in STEPS {
                let (x, y) = (i + dx, j + dy);
                if x < 0 || y < 0 || x >= grid.nx as i32 || y >= grid.ny as i32 {
                    continue;
                }
                let v = node[(y * grid.nx as i32 + x) as usize];
                if v != NONE && v != u {
                    arcs.push((u, v, w));
                }
            }
        }
        // Both ways of an edge share its capacity: an arc each, the other's reverse.
        let mut count = vec![0u32; n as usize + 1];
        for &(u, v, _) in &arcs {
            count[u as usize + 1] += 1;
            count[v as usize + 1] += 1;
        }
        for k in 1..count.len() {
            count[k] += count[k - 1];
        }
        let first = count.clone();
        let m = arcs.len() * 2;
        let (mut to, mut back, mut full) = (vec![0; m], vec![0; m], vec![0; m]);
        for (u, v, w) in arcs {
            let (x, y) = (count[u as usize], count[v as usize]);
            count[u as usize] += 1;
            count[v as usize] += 1;
            (to[x as usize], back[x as usize], full[x as usize]) = (v, y, w);
            (to[y as usize], back[y as usize], full[y as usize]) = (u, x, w);
        }
        Flow { first, to, back, room: full.clone(), full, level: vec![NONE; n as usize], next: vec![0; n as usize] }
    }

    /// The narrowest cut between every two of the first `n` nodes, in cells of width: read off
    /// a tree of `n - 1` flows (Gusfield's), not one a pair.
    fn cuts(&mut self, n: usize) -> Vec<f64> {
        let mut parent = vec![0; n];
        let mut to_parent = vec![f64::INFINITY; n];
        for s in 1..n {
            let t = parent[s];
            to_parent[s] = self.most(s, t);
            // What is on `s`'s side of the cut found hangs from it.
            for (k, p) in parent.iter_mut().enumerate().skip(s + 1) {
                if *p == t && self.level[k] != NONE {
                    *p = s;
                }
            }
        }
        let mut out = vec![0.0; n * n];
        for s in 1..n {
            for k in 0..s {
                let c = if k == parent[s] { to_parent[s] } else { to_parent[s].min(out[parent[s] * n + k]) };
                (out[s * n + k], out[k * n + s]) = (c, c);
            }
        }
        out
    }

    fn arcs(&self, u: u32) -> std::ops::Range<u32> {
        self.first[u as usize]..self.first[u as usize + 1]
    }

    /// The most that flows from the taps in `side` (a bit each) of the first `n` to the
    /// others, in cells of width.
    fn split(&mut self, n: usize, side: u32) -> f64 {
        self.room.copy_from_slice(&self.full);
        let (s, t) = (self.next.len() as u32 - 2, self.next.len() as u32 - 1);
        for (from, on) in [(s, side), (t, !side)] {
            for e in self.arcs(from) {
                let k = self.to[e as usize];
                if on >> k & 1 == 1 && (k as usize) < n {
                    self.room[e as usize] = i32::MAX / 4;
                    self.room[self.back[e as usize] as usize] = i32::MAX / 4;
                }
            }
        }
        self.run(s, t)
    }

    /// The most that flows from tap `s` to tap `t`, in cells of width.
    fn most(&mut self, s: usize, t: usize) -> f64 {
        self.room.copy_from_slice(&self.full);
        self.run(s as u32, t as u32)
    }

    fn run(&mut self, s: u32, t: u32) -> f64 {
        let mut sum = 0i64;
        let mut queue = Vec::new();
        loop {
            self.level.fill(NONE);
            self.level[s as usize] = 0;
            queue.clear();
            queue.push(s);
            let mut k = 0;
            while k < queue.len() && self.level[t as usize] == NONE {
                let u = queue[k];
                k += 1;
                for e in self.arcs(u) {
                    let v = self.to[e as usize];
                    if self.room[e as usize] > 0 && self.level[v as usize] == NONE {
                        self.level[v as usize] = self.level[u as usize] + 1;
                        queue.push(v);
                    }
                }
            }
            if self.level[t as usize] == NONE {
                return sum as f64 / PER_CELL;
            }
            let n = self.next.len();
            self.next.copy_from_slice(&self.first[..n]);
            sum += self.fill(s, t);
        }
    }

    /// All that flows from `s` to `t` through the levels as they are.
    fn fill(&mut self, s: u32, t: u32) -> i64 {
        let mut sum = 0i64;
        let mut way: Vec<u32> = Vec::new();
        let mut u = s;
        loop {
            if u == t {
                let got = way.iter().map(|&e| self.room[e as usize]).min().unwrap_or(0);
                sum += i64::from(got);
                for &e in &way {
                    self.room[e as usize] -= got;
                    self.room[self.back[e as usize] as usize] += got;
                }
                // On from the first arc that is full now.
                let full = way.iter().position(|&e| self.room[e as usize] == 0).unwrap_or(0);
                u = self.to[self.back[way[full] as usize] as usize];
                way.truncate(full);
                continue;
            }
            let end = self.first[u as usize + 1];
            let mut found = false;
            while self.next[u as usize] < end {
                let e = self.next[u as usize];
                let v = self.to[e as usize];
                if self.room[e as usize] > 0 && self.level[v as usize] == self.level[u as usize] + 1 {
                    way.push(e);
                    u = v;
                    found = true;
                    break;
                }
                self.next[u as usize] += 1;
            }
            if !found {
                // A dead end: not this way again.
                let Some(e) = way.pop() else { return sum };
                u = self.to[self.back[e as usize] as usize];
                self.next[u as usize] += 1;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use router_core::rules::{LayerRule, NetClass, Rules};
    use router_core::{FixedState, Polygon, Stackup};

    const L: LayerId = LayerId(0);

    fn at(x: Coord, y: Coord) -> Point {
        Point::new(x * 1_000, y * 1_000)
    }

    /// A rail between two vias 6 mm apart.
    fn rail() -> (Board, NetId) {
        let rules = Rules::new(NetClass::new("default", LayerRule::new(400_000, 150_000)));
        let edge = Polygon::from_rect(&Rect::new(Point::ORIGIN, at(20_000, 10_000)));
        let mut b = Board::new("t", Stackup::kicad_signal(2), rules, edge);
        let n = b.add_net("VCC", None).unwrap();
        let round = Shape::circle(Point::ORIGIN, 250_000);
        let ps = b.add_padstack(router_core::board::Padstack::through("v", b.stackup().all(), round, 200_000));
        for x in [5_000, 11_000] {
            b.add_via(n, at(x, 5_000), ps, None, FixedState::Unfixed).unwrap();
        }
        (b, n)
    }

    fn lay(b: &mut Board, n: NetId, pts: &[Point], w: Coord) -> Vec<TrackId> {
        pts.windows(2).map(|p| b.add_track(n, L, p[0], p[1], w * 1_000, FixedState::Unfixed).unwrap()).collect()
    }

    fn without(b: &Board, ids: &[TrackId]) -> Board {
        let mut b = b.clone();
        for &t in ids {
            b.remove_track(t);
        }
        b
    }

    #[test]
    fn a_strand_beside_another_counts_and_one_on_top_does_not() {
        let (mut b, n) = rail();
        let (p, q) = (at(5_000, 5_000), at(11_000, 5_000));
        let one = lay(&mut b, n, &[p, q], 400);
        let on_top = lay(&mut b, n, &[p, q], 400);
        assert!(carries_as_much(&b, &b, &without(&b, &on_top), n), "drawn twice");
        let beside = lay(&mut b, n, &[p, at(6_000, 6_000), at(10_000, 6_000), q], 400);
        assert!(!carries_as_much(&b, &b, &without(&b, &beside), n), "a second strand");
        assert!(!carries_as_much(&b, &b, &without(&b, &[one[0], on_top[0]]), n), "the first strand");
    }

    #[test]
    fn the_angle_does_not_matter_but_the_width_does() {
        let (mut b, n) = rail();
        let (p, q) = (at(5_000, 5_000), at(11_000, 5_000));
        let bent = lay(&mut b, n, &[p, at(8_000, 6_100), q], 400);
        for (w, ok) in [(400, true), (350, false)] {
            let mut c = without(&b, &bent);
            lay(&mut c, n, &[p, q], w);
            assert_eq!(carries_as_much(&b, &b, &c, n), ok, "{w}");
            let mut c = without(&b, &bent);
            lay(&mut c, n, &[p, at(6_000, 4_000), at(10_000, 4_000), q], w);
            assert_eq!(carries_as_much(&b, &b, &c, n), ok, "{w} at 45°");
        }
    }

    /// Steps that each lose less than the raster can tell do not add up.
    #[test]
    fn small_losses_do_not_add_up() {
        let (mut b, n) = rail();
        lay(&mut b, n, &[at(5_000, 5_000), at(11_000, 5_000)], 400);
        let twin = |b: &Board, old: &[TrackId], y: i64| {
            let mut c = without(b, old);
            let ids = lay(&mut c, n, &[at(5_000, 5_000 + y), at(11_000, 5_000 + y)], 400);
            (c, ids)
        };
        let (b, ids) = twin(&b, &[], 60);
        let (c, ids) = twin(&b, &ids, 35);
        assert!(carries_as_much(&b, &b, &c, n));
        let (d, _) = twin(&c, &ids, 10);
        assert!(carries_as_much(&c, &c, &d, n), "the step alone passes");
        assert!(!carries_as_much(&b, &c, &d, n));
    }

    /// A strand is missed however many places the net has nearer the middle of the change.
    #[test]
    fn a_strand_past_many_other_vias_counts() {
        let (mut b, n) = rail();
        let ps = b.vias().next().unwrap().1.padstack;
        for k in 1..12 {
            b.add_via(n, at(5_300 + 450 * k, 5_600), ps, None, FixedState::Unfixed).unwrap();
        }
        let (p, q) = (at(5_000, 5_000), at(11_000, 5_000));
        lay(&mut b, n, &[p, q], 400);
        let beside = lay(&mut b, n, &[p, at(5_000, 6_200), at(11_000, 6_200), q], 400);
        assert!(!carries_as_much(&b, &b, &without(&b, &beside), n));
    }

    /// Two strands that share a short common piece now carry what one does.
    #[test]
    fn a_short_common_neck_is_seen() {
        let (mut b, n) = rail();
        let (p, q) = (at(5_000, 5_000), at(11_000, 5_000));
        lay(&mut b, n, &[p, at(6_000, 5_000), q], 400);
        let other = lay(&mut b, n, &[p, at(6_000, 6_000), at(10_000, 6_000), q], 400);
        let mut c = without(&b, &other[..1]);
        lay(&mut c, n, &[at(6_000, 5_000), at(6_000, 6_000)], 400);
        assert!(!carries_as_much(&b, &b, &c, n));
    }
}
