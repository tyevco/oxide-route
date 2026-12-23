//! Other nets' traces in a supply pour.
//!
//! A trace laid through a rail's pour cuts a slot in it as long as the trace runs there. The
//! pour can stay in one piece (`connectivity::net_islands` sees nothing) and still have lost
//! the copper its current took: what is left is the way round the slot. The measure here is
//! the pour's narrowest neck between the pads and vias it feeds, with the traces and without.

use super::*;
use crate::board::{CopperArea, NetKind};
use crate::fill::{CELL, Fill, FillMask};
use crate::ids::{NetId, TrackId, ZoneId};
use crate::units::MM;

/// The neck a rail needs where the design says nothing about its current (its class gives it
/// the default class's width, without `current_a`): what 2 A take in 1 oz outer copper for a rise
/// of 10 °C (IPC-2221), from where the board checker's `RAIL_DISTRIBUTION` asks for a pour.
pub const POUR_NECK: Coord = MM;

/// How far from its own pads a net's trace is the escape they need, not a run through the
/// pour.
pub const POUR_ESCAPE: Coord = 2 * MM;

/// A trace this long in a pour (nm), its escapes left out, is a run along it, not a way
/// across: the current has to go round a slot of that length wherever the pour's necks are.
pub const POUR_RUN: Coord = 10 * MM;

/// A neck has to lose this much (nm) to traces to count, unless they cut it: two cells of the
/// pour's raster.
const NECK_LOSS: Coord = 2 * CELL;

/// What the traces do to one neck of a pour.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PourNeck {
    /// Width of the widest way between the pads and vias on either side of it (nm); 0: no way.
    pub width: Coord,
    /// The same without the traces.
    pub without: Coord,
    /// What it should have: what the rail's current takes, at most what the pads and vias
    /// on its lesser side are wide together.
    pub needed: Coord,
    /// Where it is.
    pub at: Point,
}

/// One net's trace in another net's supply pour, past the escape from its own pads.
#[derive(Clone, Debug, PartialEq)]
pub struct PourTrace {
    pub zone: ZoneId,
    /// The pour's net and layer.
    pub zone_net: NetId,
    pub layer: LayerId,
    /// The trace's net.
    pub net: NetId,
    /// Its longest track there.
    pub track: TrackId,
    /// A point of it in the pour.
    pub at: Point,
    /// Its length (nm) where the pour's copper would be without it.
    pub run: f64,
    /// The neck it narrows most, if it narrows one below what it needs.
    pub neck: Option<PourNeck>,
}

/// A piece of another net's track that cuts the pour, past its pads' escapes.
struct Cut {
    track: TrackId,
    net: NetId,
    shape: Shape,
    /// The pour keeps this far (nm) from the shape.
    void: Coord,
    a: Point,
    b: Point,
}

/// The copper cells of a pour with their widths, and what it feeds.
struct Raster<'a> {
    cells: &'a [bool],
    nx: usize,
    origin: Point,
    /// Squared distance (cells) of each cell to the nearest one without copper, at most
    /// `cap`².
    room: Vec<u16>,
    /// Half the minimum width: a pour's copper reaches this far past its cells.
    half: Coord,
}

impl Raster<'_> {
    fn new(mask: &FillMask, half: Coord, cap: usize) -> Raster<'_> {
        let (cells, nx, origin) = mask.raster();
        Raster { cells, nx, origin, room: room(cells, nx, cap), half }
    }

    /// Joins each feed's own copper to the pour as wide as it touches it: a pad or via
    /// carries the current to whichever side of it the pour is wide on, and past the pour's
    /// edge. The cells under it count as wide as any, and where the free circle round a cell
    /// (its `room`) reaches the feed, so do the cells between them as that one.
    fn under(mut self, mask: &FillMask, feeds: &[Feed], cap: usize) -> Self {
        let open = self.room.clone();
        let most = open.iter().copied().max().unwrap_or(0);
        for f in feeds {
            // Each cell near the feed with (about) the nearest of the cells under it.
            let mut from: std::collections::HashMap<usize, usize> = std::collections::HashMap::new();
            let mut queue = std::collections::VecDeque::new();
            // (1 nm: a point in a polygon is at distance 0, which is clear of it.)
            for k in mask.cells_near(&f.shape, 1) {
                self.room[k] = most;
                from.insert(k, k);
                queue.push_back(k);
            }
            while let Some(k) = queue.pop_front() {
                let s = from[&k];
                let (i, j) = ((k % self.nx) as i64, (k / self.nx) as i64);
                let (di, dj) = ((s % self.nx) as i64 - i, (s / self.nx) as i64 - j);
                let d = ((di * di + dj * dj) as f64).sqrt();
                if d + 1.0 <= f64::from(open[k]).sqrt() {
                    let n = di.abs().max(dj.abs()).max(1);
                    // Each step sideways and up apart, so the cells meet at their sides.
                    let mut last = j;
                    for t in 0..=n {
                        let (x, y) = (i + di * t / n, j + dj * t / n);
                        for y in [last, y] {
                            let c = y as usize * self.nx + x as usize;
                            if open[c] > 0 {
                                self.room[c] = self.room[c].max(open[k]);
                            }
                        }
                        last = y;
                    }
                }
                if d < cap as f64 {
                    for n in self.around(k) {
                        if open[n] > 0 && !from.contains_key(&n) {
                            from.insert(n, s);
                            queue.push_back(n);
                        }
                    }
                }
            }
        }
        self
    }

    fn centre(&self, k: usize) -> Point {
        let (i, j) = ((k % self.nx) as Coord, (k / self.nx) as Coord);
        Point::new(self.origin.x + i * CELL + CELL / 2, self.origin.y + j * CELL + CELL / 2)
    }

    fn cell(&self, p: Point) -> Option<usize> {
        let (i, j) = ((p.x - self.origin.x).div_euclid(CELL), (p.y - self.origin.y).div_euclid(CELL));
        let k = (j * self.nx as Coord + i) as usize;
        (i >= 0 && j >= 0 && i < self.nx as Coord && k < self.cells.len()).then_some(k)
    }

    /// Width of pour (nm) around a cell of `room` r².
    fn width(&self, r2: u16) -> Coord {
        if r2 == 0 { 0 } else { ((2.0 * f64::from(r2).sqrt() - 1.0) * CELL as f64) as Coord + 2 * self.half }
    }

    /// Neighbours (4) of cell `k`.
    fn around(&self, k: usize) -> impl Iterator<Item = usize> + use<> {
        let (nx, n) = (self.nx, self.cells.len());
        let i = k % nx;
        [(i > 0).then(|| k - 1), (i + 1 < nx).then(|| k + 1), k.checked_sub(nx), (k + nx < n).then_some(k + nx)]
            .into_iter()
            .flatten()
    }

    /// Joins the `feeds` (their cells) through the widest ways: per join, in falling width,
    /// the two sides (each by its member with most room) with what they are wide together,
    /// the width and the cell of the neck.
    fn joins(&self, feeds: &[Feed], at: &[Option<usize>]) -> Vec<Join> {
        let top = self.room.iter().copied().max().unwrap_or(0) as usize;
        let mut by_room: Vec<Vec<u32>> = vec![Vec::new(); top + 1];
        for (k, &r) in self.room.iter().enumerate() {
            if r > 0 {
                by_room[r as usize].push(k as u32);
            }
        }
        const NONE: u32 = u32::MAX;
        let mut up: Vec<u32> = vec![NONE; self.cells.len()];
        // Per root cell: the feed that stands for its side, and the side's width.
        let mut side: std::collections::HashMap<u32, (usize, Coord)> = std::collections::HashMap::new();
        let mut here: std::collections::HashMap<u32, Vec<usize>> = std::collections::HashMap::new();
        for (f, k) in at.iter().enumerate() {
            if let Some(k) = k {
                here.entry(*k as u32).or_default().push(f);
            }
        }
        fn root(up: &mut [u32], mut k: u32) -> u32 {
            while up[k as usize] != k {
                up[k as usize] = up[up[k as usize] as usize];
                k = up[k as usize];
            }
            k
        }
        let mut out = Vec::new();
        for r in (1..=top).rev() {
            for &k in &by_room[r] {
                up[k as usize] = k;
                if let Some(fs) = here.get(&k) {
                    side.insert(k, (fs[0], fs.iter().map(|&f| feeds[f].width).sum()));
                }
                for n in self.around(k as usize) {
                    if up[n] == NONE {
                        continue;
                    }
                    let (x, y) = (root(&mut up, k), root(&mut up, n as u32));
                    if x == y {
                        continue;
                    }
                    let (keep, gone) = (x.min(y), x.max(y));
                    up[gone as usize] = keep;
                    let joined = match (side.remove(&keep), side.remove(&gone)) {
                        (Some(a), Some(b)) => {
                            out.push(Join { a: a.0, b: b.0, sides: (a.1, b.1), room: r as u16, at: Some(k as usize) });
                            let more = |f: usize| at[f].map_or(0, |k| self.room[k]);
                            Some((if more(b.0) > more(a.0) { b.0 } else { a.0 }, a.1 + b.1))
                        }
                        (a, b) => a.or(b),
                    };
                    if let Some(s) = joined {
                        side.insert(keep, s);
                    }
                }
            }
        }
        out
    }

    /// The shortest way between two cells through cells of at least `room`.
    fn way(&self, from: usize, to: usize, room: u16) -> Vec<usize> {
        let mut back: Vec<u32> = vec![u32::MAX; self.cells.len()];
        back[from] = from as u32;
        let mut queue = std::collections::VecDeque::from([from]);
        while let Some(k) = queue.pop_front() {
            if k == to {
                let mut out = vec![k];
                let mut k = k;
                while back[k] as usize != k {
                    k = back[k] as usize;
                    out.push(k);
                }
                return out;
            }
            for n in self.around(k) {
                if back[n] == u32::MAX && self.room[n] >= room.max(1) {
                    back[n] = k as u32;
                    queue.push_back(n);
                }
            }
        }
        Vec::new()
    }
}

/// Two sides of a pour joined at a neck ([`Raster::joins`]).
struct Join {
    a: usize,
    b: usize,
    sides: (Coord, Coord),
    room: u16,
    /// The neck's cell; `None`: the sides do not meet.
    at: Option<usize>,
}

/// A pad or via the pour feeds: its shape there and how wide a way its copper can take.
struct Feed {
    shape: Shape,
    width: Coord,
}

/// Squared distance (cells, at most `cap`²) from each copper cell to the nearest cell
/// without copper; outside the raster there is none.
fn room(cells: &[bool], nx: usize, cap: usize) -> Vec<u16> {
    let ny = cells.len() / nx;
    let cap16 = cap as u16;
    // Down each column, then up: rows to the nearest cell without copper.
    let mut col = vec![0u16; cells.len()];
    let mut run = vec![0u16; nx];
    for j in 0..ny {
        for (i, r) in run.iter_mut().enumerate() {
            *r = if cells[j * nx + i] { (*r + 1).min(cap16) } else { 0 };
            col[j * nx + i] = *r;
        }
    }
    run.fill(0);
    for j in (0..ny).rev() {
        for (i, r) in run.iter_mut().enumerate() {
            *r = if cells[j * nx + i] { (*r + 1).min(cap16) } else { 0 };
            col[j * nx + i] = col[j * nx + i].min(*r);
        }
    }
    let mut out = vec![0u16; cells.len()];
    let mut wide = vec![0u16; nx + 2 * cap];
    for (row, to) in col.chunks(nx).zip(out.chunks_mut(nx)) {
        for (w, &c) in wide[cap..cap + nx].iter_mut().zip(row) {
            *w = c * c;
        }
        to.fill(cap16 * cap16);
        for d in 0..=2 * cap {
            let off = (d as i64 - cap as i64).unsigned_abs() as u16;
            for (t, &w) in to.iter_mut().zip(&wide[d..d + nx]) {
                *t = (*t).min(w + off * off);
            }
        }
    }
    out
}

/// What the rail of `net` needs its pour to be wide on `layer`: the track width its class
/// gives it there (the design's own figure for its current: a `current_a` width, a KiCad
/// `opt`), or [`POUR_NECK`] where that is any net's width.
fn rail_width(board: &Board, net: NetId, layer: LayerId) -> Coord {
    let class = board.rules.class(board.net(net).class);
    let plain = board.rules.class(board.rules.default_class()).rule(layer).trace_width;
    let width = class.rule(layer).trace_width;
    if width == plain && class.current_a.is_none() { POUR_NECK } else { width }
}

/// Other nets' tracks that cut `area`'s pour: the pieces past the escapes of their own pads,
/// and the pieces within them (with their void).
fn cuts(board: &Board, area: &CopperArea, mask: &FillMask) -> (Vec<Cut>, Vec<(Shape, Coord)>) {
    let (mut out, mut escapes) = (Vec::new(), Vec::new());
    let mut pads: std::collections::HashMap<NetId, Vec<Shape>> = std::collections::HashMap::new();
    let mut items: Vec<TrackId> = board
        .query_rect(area.layer, mask.reach(board, area))
        .filter_map(|it| if let ItemRef::Track(t) = it { Some(t) } else { None })
        .collect();
    items.sort_unstable();
    for id in items {
        let Some((_, void)) = mask.void_of(board, area, ItemRef::Track(id)) else { continue };
        let t = board.track(id);
        let own = pads.entry(t.net).or_insert_with(|| {
            let on = |&p: &crate::ids::PadId| board.pad(p).shape_on(area.layer).cloned();
            board.net(t.net).pads.iter().filter_map(on).filter(|s| area.outline.contains(s.bbox().center())).collect()
        });
        let near = |p: Point| own.iter().any(|s| !s.clearance_ok(&Shape::circle(p, 0), POUR_ESCAPE));
        let (a, b) = (t.seg.a, t.seg.b);
        let n = if own.is_empty() { 1 } else { ((a.dist(b) / CELL as f64).ceil() as i64).max(1) };
        let at = |k: i64| Point::new(a.x + (b.x - a.x) * k / n, a.y + (b.y - a.y) * k / n);
        let mut k = 0;
        while k < n {
            let mid = |k: i64| at(k).midpoint(at(k + 1));
            let escape = !own.is_empty() && near(mid(k));
            let from = k;
            k += 1;
            while k < n && near(mid(k)) == escape {
                k += 1;
            }
            let (p, q) = (at(from), at(k));
            let shape = Shape::track(p, q, t.width);
            if escape {
                escapes.push((shape, void));
            } else {
                out.push(Cut { track: id, net: t.net, shape, void, a: p, b: q });
            }
        }
    }
    (out, escapes)
}

/// The pads and vias of the pour's net on its layer inside its outline.
fn feeds(board: &Board, area: &CopperArea) -> Vec<Feed> {
    let mut items: Vec<ItemRef> = board
        .query_rect(area.layer, area.outline.bbox())
        .filter(|&it| matches!(it, ItemRef::Pad(_) | ItemRef::Via(_)) && board.item_net(it) == Some(area.net))
        .collect();
    items.sort_unstable();
    items
        .into_iter()
        .filter_map(|it| board.item_shape(it, area.layer))
        .map(|s| Feed { width: s.bbox().width().max(s.bbox().height()), shape: s.into_owned() })
        .collect()
}

/// Every other net's trace in the pours of supply nets (each zone whose net is not ground:
/// a net the design pours is one the pour distributes, whatever its name). Ground pours on
/// routed layers are there to flow round traces, so they are left out.
pub fn pour_traces(board: &Board) -> Vec<PourTrace> {
    let areas: Vec<CopperArea> = board
        .copper_areas()
        .into_iter()
        .filter(|a| a.zone.is_some() && board.net(a.net).kind != NetKind::Ground)
        .collect();
    let found = crate::memo::par_map(&areas, |area| {
        crate::memo::traces(board, area, || traces_of(board, area, &Fill::shared(board, area)))
    });
    found.iter().flat_map(|f| f.iter().cloned()).collect()
}

/// [`pour_traces`] of one zone, poured as `fill`.
fn traces_of(board: &Board, area: &CopperArea, fill: &Fill) -> Vec<PourTrace> {
    let Some(zone) = area.zone else { return Vec::new() };
    let foreign = |it: ItemRef| matches!(it, ItemRef::Track(t) if board.track(t).net != area.net);
    let mut bare = FillMask::without(board, area, &foreign);
    let (cuts, escapes) = cuts(board, area, &bare);
    if cuts.is_empty() {
        return Vec::new();
    }
    for (shape, void) in &escapes {
        bare.block_shape(shape, *void, &|_| false);
    }
    // Other nets' zones that fill first take their outlines out of both.
    let mut taken = bare.clone();
    let mine = board.zone(zone).priority;
    for (_, z) in board.zones().filter(|(_, z)| z.layer == area.layer && z.net != area.net && z.priority > mine) {
        let d = board.area_clearance(area).max(z.clearance.unwrap_or(0));
        let shape = Shape { core: crate::geom::Core::Polygon(z.outline.clone()), inflate: 0 };
        taken.block_shape(&shape, d, &|p| z.holes.iter().any(|h| h.contains(p)));
    }
    let bare = taken;
    // The pour as it is: cells of both.
    let mut now = bare.clone();
    now.keep_cells(|k| fill.piece_cells()[k] != 0);

    let half = board.rules.limits.min_trace_width / 2;
    let need = rail_width(board, area.net, area.layer);
    let cap = ((need - 2 * half).max(0) / CELL / 2 + 2) as usize;
    let feeds = feeds(board, area);
    let without = Raster::new(&bare, half, cap).under(&bare, &feeds, cap);
    let with = Raster::new(&now, half, cap).under(&now, &feeds, cap);
    // The cell a feed joins the pour at: its centre, or the copper nearest it on its shape.
    let cell_of = |r: &Raster<'_>, f: &Feed| -> Option<usize> {
        let c = f.shape.bbox().center();
        r.cell(c).filter(|&k| r.cells[k]).or_else(|| {
            let b = f.shape.bbox();
            let (lo, hi) = (b.min, b.max);
            let steps = |a: Coord, z: Coord| (0..=(z - a) / CELL).map(move |s| a + s * CELL);
            steps(lo.y, hi.y)
                .flat_map(|y| steps(lo.x, hi.x).map(move |x| Point::new(x, y)))
                .filter(|&p| f.shape.contains_point(p))
                .filter_map(|p| r.cell(p).filter(|&k| r.cells[k]).map(|k| (p.dist(c), k)))
                .min_by(|x, y| x.0.total_cmp(&y.0).then(x.1.cmp(&y.1)))
                .map(|x| x.1)
        })
    };
    let at0: Vec<Option<usize>> = feeds.iter().map(|f| cell_of(&without, f)).collect();
    let at1: Vec<Option<usize>> = feeds.iter().map(|f| cell_of(&with, f)).collect();

    // The pieces the pour would have that feed something: only there does a trace take
    // copper that is used.
    let whole = Fill::label_of(&bare);
    let used: std::collections::HashSet<u32> =
        at0.iter().flatten().map(|&k| whole.piece_cells()[k]).filter(|&p| p != 0).collect();
    let mut found: std::collections::BTreeMap<NetId, PourTrace> = std::collections::BTreeMap::new();
    let mut longest: std::collections::HashMap<NetId, f64> = std::collections::HashMap::new();
    for c in &cuts {
        let len = c.a.dist(c.b);
        let n = ((len / (CELL / 2) as f64).ceil() as i64).max(1);
        let on: Vec<Point> = (0..n)
            .map(|k| {
                Point::new(
                    c.a.x + (c.b.x - c.a.x) * (2 * k + 1) / (2 * n),
                    c.a.y + (c.b.y - c.a.y) * (2 * k + 1) / (2 * n),
                )
            })
            .filter(|&p| without.cell(p).is_some_and(|k| used.contains(&whole.piece_cells()[k])))
            .collect();
        if on.is_empty() {
            continue;
        }
        let run = len * on.len() as f64 / n as f64;
        let e = found.entry(c.net).or_insert_with(|| PourTrace {
            zone,
            zone_net: area.net,
            layer: area.layer,
            net: c.net,
            track: c.track,
            at: on[on.len() / 2],
            run: 0.0,
            neck: None,
        });
        e.run += run;
        let l = longest.entry(c.net).or_insert(0.0);
        if run > *l {
            (*l, e.track, e.at) = (run, c.track, on[on.len() / 2]);
        }
    }
    if found.is_empty() {
        return Vec::new();
    }

    // The widest ways between the feeds, with the traces and without.
    let tree = without.joins(&feeds, &at0);
    let mut links: Vec<Vec<(usize, u16)>> = vec![Vec::new(); feeds.len()];
    for j in &tree {
        links[j.a].push((j.b, j.room));
        links[j.b].push((j.a, j.room));
    }
    let widest = |from: usize, to: usize| -> u16 {
        let mut seen = vec![0u16; feeds.len()];
        seen[from] = u16::MAX;
        let mut stack = vec![from];
        while let Some(f) = stack.pop() {
            for &(g, r) in &links[f] {
                if seen[g] == 0 {
                    seen[g] = r.min(seen[f]);
                    stack.push(g);
                }
            }
        }
        seen[to]
    };
    let mut necks = with.joins(&feeds, &at1);
    // What the traces cut apart.
    let mut group: Vec<usize> = (0..feeds.len()).collect();
    let merge = |group: &mut Vec<usize>, a: usize, b: usize| {
        let (x, y) = (group[a], group[b]);
        for g in group.iter_mut().filter(|g| **g == x) {
            *g = y;
        }
        x != y
    };
    for j in &necks {
        merge(&mut group, j.a, j.b);
    }
    for j in &tree {
        let wide = |g: &[usize], f: usize| -> Coord {
            (0..feeds.len()).filter(|&k| g[k] == g[f] && at0[k].is_some()).map(|k| feeds[k].width).sum()
        };
        let sides = (wide(&group, j.a), wide(&group, j.b));
        if merge(&mut group, j.a, j.b) {
            necks.push(Join { a: j.a, b: j.b, sides, room: 0, at: None });
        }
    }
    for j in necks {
        let needed = need.min(j.sides.0).min(j.sides.1);
        let width = with.width(j.room);
        if width + NECK_LOSS > needed {
            continue;
        }
        let r0 = widest(j.a, j.b);
        // A pour cut apart counts however narrow it was there.
        if width > 0 && without.width(r0).min(needed) < width + NECK_LOSS {
            continue;
        }
        let neck = |at: Point| PourNeck { width, without: without.width(r0), needed, at };
        // The traces that bound the neck; where none does (the ways the traces leave are all
        // round something else), the traces across the way there would be.
        let mut blamed: std::collections::BTreeMap<NetId, Point> = std::collections::BTreeMap::new();
        if let Some(k) = j.at {
            let dot = Shape::circle(with.centre(k), 0);
            for c in cuts.iter().filter(|c| !c.shape.clearance_ok(&dot, c.void - half + width / 2 + 3 * CELL / 2)) {
                blamed.insert(c.net, with.centre(k));
            }
        }
        if blamed.is_empty()
            && let (Some(a), Some(b)) = (at0[j.a], at0[j.b])
        {
            let r = (0..=r0).find(|&r| without.width(r) >= needed.min(without.width(r0))).unwrap_or(r0);
            // Cells the traces took on that way, in stretches; a stretch between two pieces of
            // the pour cuts it apart, one with the same piece on both sides does not.
            let way = without.way(a, b, r);
            let piece = |k: usize| fill.piece_cells()[k];
            let gaps: Vec<&[usize]> = way.chunk_by(|&x, &y| with.cells[x] == with.cells[y]).collect();
            let apart = |g: usize| match (g.checked_sub(1).map(|p| gaps[p]), gaps.get(g + 1)) {
                (Some(p), Some(n)) => piece(p[p.len() - 1]) != piece(n[0]),
                _ => true,
            };
            let parted = (0..gaps.len()).any(|g| !with.cells[gaps[g][0]] && apart(g));
            for g in (0..gaps.len()).filter(|&g| !with.cells[gaps[g][0]] && (!parted || apart(g))) {
                for &k in gaps[g] {
                    let dot = Shape::circle(without.centre(k), 0);
                    for c in cuts.iter().filter(|c| !c.shape.clearance_ok(&dot, c.void)) {
                        blamed.entry(c.net).or_insert(without.centre(k));
                    }
                }
            }
        }
        for (net, at) in blamed {
            if let Some(t) = found.get_mut(&net) {
                let lost = |n: &PourNeck| n.needed.min(n.without) - n.width;
                if t.neck.is_none_or(|n| lost(&neck(at)) > lost(&n)) {
                    t.neck = Some(neck(at));
                }
            }
        }
    }
    found.into_values().collect()
}

impl PourTrace {
    /// `true` if it hurts the pour ([`traces_in_pours`]): it narrows a neck below what the
    /// neck needs, or runs along the pour for [`POUR_RUN`] or more.
    pub fn hurts(&self) -> bool {
        self.neck.is_some() || self.run >= POUR_RUN as f64
    }
}

/// Other nets' traces that hurt a supply pour ([`pour_traces`], [`PourTrace::hurts`]): one
/// warning per zone and net, at the neck it narrows or in the middle of its longest track
/// there. A short crossing that leaves the pour as wide as the pads and vias on either
/// side need, and the escape of a net's own pads in the zone, do not warn.
pub fn traces_in_pours(board: &Board) -> Vec<Violation> {
    let mm = |v: Coord| v as f64 / MM as f64;
    pour_traces(board)
        .into_iter()
        .filter(PourTrace::hurts)
        .map(|t| {
            let what = format!(
                "TraceInPour: {} runs {:.1} mm through {}'s pour on {}",
                board.net(t.net).name,
                t.run / MM as f64,
                board.net(t.zone_net).name,
                board.stackup().layer(t.layer).name,
            );
            let (location, required, actual, what) = match t.neck {
                Some(n) if n.width == 0 => {
                    (n.at, n.needed, 0.0, format!("{what} and cuts it apart ({:.2} mm needed there)", mm(n.needed)))
                }
                Some(n) => (
                    n.at,
                    n.needed,
                    n.width as f64,
                    format!(
                        "{what} and leaves it {:.2} mm wide ({:.2} mm without traces, {:.2} mm needed)",
                        mm(n.width),
                        mm(n.without),
                        mm(n.needed)
                    ),
                ),
                None => (t.at, POUR_RUN, t.run, format!("{what}, a slot over {:.0} mm long", mm(POUR_RUN))),
            };
            Violation {
                kind: ViolationKind::TraceInPour,
                layer: Some(t.layer),
                a: ItemRef::Track(t.track),
                b: None,
                location,
                required,
                actual,
                message: format!("{what} at {}", board.at_mm(location)),
            }
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::board::{Footprint, FootprintPin, Padstack, Placement, Zone};
    use crate::rules::{LayerRule, NetClass, Rules};
    use crate::units::UM;
    use crate::{FixedState, Polygon, Stackup};

    fn mm(x: f64, y: f64) -> Point {
        Point::new((x * 1e6).round() as i64, (y * 1e6).round() as i64)
    }

    const TOP: LayerId = LayerId(0);

    fn pad(b: &mut Board, name: &str, at: Point, net: NetId) {
        let ps = match b.padstack_by_name("sq") {
            Some(p) => p,
            None => b.add_padstack(Padstack::smd("sq", TOP, Shape::circle(Point::ORIGIN, 1000 * UM))),
        };
        let fp = b.add_footprint(Footprint {
            name: name.into(),
            pins: vec![FootprintPin { name: "1".into(), padstack: ps, offset: Point::ORIGIN, rotation_mdeg: 0 }],
            courtyard: None,
        });
        let c = b.place_component(name, fp, Placement::front(at, 0)).unwrap();
        let p = b.component(c).pads[0];
        b.connect_pad(p, net).unwrap();
    }

    /// A 30 × 10 mm pour of `rail` on the top layer fed at one end and loaded at the other by
    /// 2 mm pads, and a signal net.
    fn pour(rail: &str) -> (Board, NetId) {
        let rules = Rules::new(NetClass::new("default", LayerRule::new(150 * UM, 150 * UM)));
        let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, mm(40.0, 20.0)));
        let mut b = Board::new("t", Stackup::kicad_signal(2), rules, outline);
        let r = b.add_net(rail, None).unwrap();
        let s = b.add_net("S", None).unwrap();
        b.add_zone(Zone {
            name: None,
            net: r,
            layer: TOP,
            outline: Polygon::from_rect(&Rect::new(mm(5.0, 5.0), mm(35.0, 15.0))),
            priority: 0,
            holes: vec![],
            thermal: None,
            hatched: false,
            clearance: None,
            min_thickness: None,
            remove_islands: None,
        })
        .unwrap();
        pad(&mut b, "IN", mm(7.0, 10.0), r);
        pad(&mut b, "OUT", mm(33.0, 10.0), r);
        (b, s)
    }

    fn lay(b: &mut Board, net: NetId, pts: &[(f64, f64)]) {
        for w in pts.windows(2) {
            b.add_track(net, TOP, mm(w[0].0, w[0].1), mm(w[1].0, w[1].1), 150 * UM, FixedState::Unfixed).unwrap();
        }
    }

    /// In from below and stopping short of the far edge: the current goes round its end.
    #[test]
    fn a_short_way_in_that_leaves_the_pour_wide_is_measured_but_not_flagged() {
        let (mut b, s) = pour("VCC3V3");
        lay(&mut b, s, &[(20.0, 2.0), (20.0, 9.0)]);
        let t = pour_traces(&b);
        assert_eq!(t.len(), 1);
        assert_eq!((t[0].net, t[0].layer, t[0].neck), (s, TOP, None));
        assert!((t[0].run / 1e6 - 4.0).abs() < 0.3, "{}", t[0].run);
        assert!(traces_in_pours(&b).is_empty());
    }

    /// The same trace taken on until 0.8 mm of the pour is left, and on through the edge.
    #[test]
    fn a_squeezed_neck_and_a_pour_cut_apart_are_flagged() {
        let (mut b, s) = pour("VCC3V3");
        lay(&mut b, s, &[(20.0, 6.0), (20.0, 14.0)]);
        let squeezed = |b: &Board| pour_traces(b)[0].neck;
        // Both ways round it are 0.8 mm wide.
        let n = squeezed(&b).unwrap();
        assert!((500 * UM..=900 * UM).contains(&n.width), "{n:?}");
        assert_eq!(n.needed, POUR_NECK);
        assert!(n.without >= POUR_NECK, "{n:?}");
        let v = traces_in_pours(&b);
        assert_eq!(v.len(), 1);
        assert_eq!((v[0].kind, v[0].layer, v[0].required), (ViolationKind::TraceInPour, Some(TOP), POUR_NECK));
        assert!((v[0].location.x - mm(20.0, 0.0).x).abs() < MM, "{:?}", v[0].location);
        assert!(v[0].message.contains("S runs 8.") && v[0].message.contains("VCC3V3's pour"), "{}", v[0].message);

        lay(&mut b, s, &[(20.0, 6.0), (20.0, 3.0)]);
        lay(&mut b, s, &[(20.0, 14.0), (20.0, 17.0)]);
        assert_eq!(squeezed(&b).unwrap().width, 0);
        assert!(traces_in_pours(&b)[0].message.contains("cuts it apart"));
        // It is a warning of the whole report.
        assert!(check(&b).warnings.iter().any(|w| w.kind == ViolationKind::TraceInPour));
    }

    /// A rail whose class is drawn wide for its current needs its pour as wide.
    #[test]
    fn the_rails_class_width_is_what_a_neck_needs() {
        let (mut b, s) = pour("VCC5V0");
        lay(&mut b, s, &[(20.0, 6.6), (20.0, 13.4)]);
        assert!(pour_traces(&b)[0].neck.is_none());
        let c = b.rules.add_class(NetClass::new("rail", LayerRule::new(1800 * UM, 150 * UM)));
        let r = b.net_by_name("VCC5V0").unwrap();
        b.set_net_class(r, c);
        let n = pour_traces(&b)[0].neck.unwrap();
        assert_eq!(n.needed, 1800 * UM);
        // Pads of 2 mm in all, not the class, bound what a neck to them can need.
        let c = b.rules.add_class(NetClass::new("wide", LayerRule::new(5000 * UM, 150 * UM)));
        b.set_net_class(r, c);
        assert_eq!(pour_traces(&b)[0].neck.unwrap().needed, 2000 * UM);
    }

    /// Traces each of which leaves room are blamed together where they do not.
    #[test]
    fn traces_side_by_side_are_blamed_together() {
        let (mut b, s) = pour("VCC3V3");
        let t = b.add_net("T", None).unwrap();
        lay(&mut b, s, &[(20.0, 2.0), (20.0, 9.7)]);
        assert!(traces_in_pours(&b).is_empty());
        lay(&mut b, t, &[(20.0, 18.0), (20.0, 10.6)]);
        let v = traces_in_pours(&b);
        assert_eq!(v.len(), 2, "{v:#?}");
    }

    /// A trace close along one side of a long pad leaves its other side open: the current
    /// takes the pad's own copper there.
    #[test]
    fn a_trace_beside_a_long_pad_does_not_squeeze_it() {
        let (mut b, s) = pour("VCC3V3");
        let r = b.net_by_name("VCC3V3").unwrap();
        let bar = Shape::rect(Rect::new(mm(-0.6, -0.15), mm(0.6, 0.15)));
        let ps = b.add_padstack(Padstack::smd("bar", TOP, bar));
        let fp = b.add_footprint(Footprint {
            name: "L".into(),
            pins: vec![FootprintPin { name: "1".into(), padstack: ps, offset: Point::ORIGIN, rotation_mdeg: 0 }],
            courtyard: None,
        });
        let c = b.place_component("L", fp, Placement::front(mm(20.0, 10.0), 0)).unwrap();
        let p = b.component(c).pads[0];
        b.connect_pad(p, r).unwrap();
        lay(&mut b, s, &[(18.0, 10.4), (22.0, 10.4)]);
        let t = pour_traces(&b);
        assert_eq!((t.len(), t[0].neck), (1, None));
        // On both sides of it, all but its ends: now it is squeezed.
        lay(&mut b, s, &[(18.0, 9.6), (22.0, 9.6)]);
        assert!(pour_traces(&b)[0].neck.is_some());
    }

    /// A via on the pour's edge, its centre just inside, that a trace cuts off.
    #[test]
    fn a_via_on_the_pours_edge_cut_off_is_flagged() {
        let (mut b, s) = pour("VCC3V3");
        let r = b.net_by_name("VCC3V3").unwrap();
        let through =
            b.add_padstack(Padstack::through("v", b.stackup().all(), Shape::circle(Point::ORIGIN, 300 * UM), 300 * UM));
        b.add_via(r, mm(20.0, 5.02), through, None, FixedState::Unfixed).unwrap();
        assert!(traces_in_pours(&b).is_empty());
        lay(&mut b, s, &[(19.0, 4.0), (19.0, 6.0), (21.0, 6.0), (21.0, 4.0)]);
        let v = traces_in_pours(&b);
        assert_eq!(v.len(), 1);
        assert!(v[0].message.contains("cuts it apart"), "{}", v[0].message);
    }

    #[test]
    fn a_long_run_along_the_pour_is_flagged_whatever_it_leaves() {
        let (mut b, s) = pour("VCC3V3");
        lay(&mut b, s, &[(12.0, 7.0), (21.0, 7.0)]);
        assert!(traces_in_pours(&b).is_empty());
        lay(&mut b, s, &[(21.0, 7.0), (23.0, 7.0)]);
        let v = traces_in_pours(&b);
        assert_eq!((v.len(), v[0].required), (1, POUR_RUN));
        assert!(v[0].message.contains("a slot over 10 mm long"), "{}", v[0].message);
    }

    /// The way out of a net's own pad in the pour is not a run through it.
    #[test]
    fn the_escape_of_a_pad_in_the_pour_is_left_out() {
        let (mut b, s) = pour("VCC3V3");
        pad(&mut b, "U", mm(20.0, 7.0), s);
        lay(&mut b, s, &[(20.0, 7.0), (20.0, 4.0)]);
        assert!(pour_traces(&b).is_empty(), "{:?}", pour_traces(&b));
    }

    #[test]
    fn ground_pours_are_not_judged() {
        let (mut b, s) = pour("GND");
        lay(&mut b, s, &[(20.0, 3.0), (20.0, 17.0)]);
        assert!(pour_traces(&b).is_empty());
    }

    /// Copper beyond the last pad carries nothing: a trace there takes no current's way.
    #[test]
    fn a_trace_behind_the_last_pad_squeezes_nothing() {
        let (mut b, s) = pour("VCC3V3");
        b.add_track(s, TOP, mm(34.6, 2.0), mm(34.6, 14.0), 150 * UM, FixedState::Unfixed).unwrap();
        assert!(traces_in_pours(&b).is_empty());
    }

    /// Inside the memo the result follows the board as if computed afresh.
    #[test]
    fn remembered_traces_follow_the_board() {
        let (mut b, s) = pour("VCC3V3");
        let r = b.net_by_name("VCC3V3").unwrap();
        let through =
            b.add_padstack(Padstack::through("v", b.stackup().all(), Shape::circle(Point::ORIGIN, 300 * UM), 300 * UM));
        crate::memo::with_memo(|| {
            let same = |b: &Board| {
                let fresh = crate::memo::Handle::default().enter(|| pour_traces(b));
                assert_eq!(pour_traces(b), fresh);
                assert_eq!(pour_traces(b), fresh);
            };
            same(&b);
            lay(&mut b, s, &[(20.0, 6.0), (20.0, 14.0)]);
            same(&b);
            // A via of the pour is one more thing it feeds, and changes no fill.
            let v = b.add_via(r, mm(24.0, 14.5), through, None, FixedState::Unfixed).unwrap();
            same(&b);
            b.remove_via(v);
            lay(&mut b, s, &[(20.0, 14.0), (20.0, 17.0)]);
            same(&b);
            let first = b.tracks().next().unwrap().0;
            b.remove_track(first);
            same(&b);
        });
    }
}
