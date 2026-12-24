//! Zone fills: where the copper of a zone actually is.
//!
//! A zone is an outline; the EDA tool pours copper into it around everything that belongs
//! to another net. Pads in a row cut the pour into strips, a via field leaves islands, and
//! a pad of the zone's own net that the pour cannot reach is not connected by it. The
//! outline alone says none of that, so connectivity that trusts the outline reports
//! boards as complete that KiCad, after refilling, reports as open.
//!
//! [`Fill`] is a raster of the zone at [`CELL`] resolution: a cell is copper when its
//! centre is inside the outline, outside every cut-out, and far enough from all other
//! nets' copper on the layer for a pour of the minimum width to exist there (the pair's
//! clearance plus half the minimum track width). Copper cells are labelled by connected
//! piece. It is an approximation at the cell size, used for connectivity only; the
//! geometry of the pour stays the EDA tool's business.

use std::hash::{Hash, Hasher};
use std::sync::Arc;

use crate::Board;
use crate::board::{CopperArea, KeepoutKind};
use crate::geom::{Point, Rect, Shape};
use crate::ids::ItemRef;
use crate::units::Coord;

/// Raster cell (nm).
pub const CELL: Coord = 100_000;

/// The pieces of a zone's pour.
#[derive(Debug)]
pub struct Fill {
    /// Side of a cell.
    cell: Coord,
    origin: Point,
    nx: i64,
    ny: i64,
    /// Piece per cell (row-major), 0 = no copper.
    piece: Vec<u32>,
    /// Cells per piece (index 0 unused).
    sizes: Vec<u32>,
}

/// A group of cuts ([`FillMask::cut_groups`]): indices into the cuts, the pieces its cells
/// border, and the box of its cell centres.
pub type CutGroup = (Vec<usize>, Vec<u32>, Rect);

/// A [`CutGroup`] being gathered (no cell seen yet: no box).
type PartGroup = (Vec<usize>, Vec<u32>, Option<Rect>);

/// A zone's raster before its pieces are labelled: which cells may hold copper. Built
/// once without some items ([`FillMask::without`]) and copied with those items blocked
/// ([`FillMask::block`]), it pours the zone again around copper that changes (a partial
/// route's new tracks) without testing the outline and the fixed copper each time.
#[derive(Clone, Debug)]
pub struct FillMask {
    /// Side of a cell: [`CELL`], or finer ([`FillMask::finer`]).
    cell: Coord,
    origin: Point,
    nx: i64,
    ny: i64,
    /// Per cell (row-major): copper may be there.
    cells: Vec<bool>,
    /// Half the minimum track width: a pour narrower than that does not exist.
    half: Coord,
    /// Where the items that cut the raster were looked for (the box poured, grown by the
    /// widest void it allows for).
    items: Rect,
    /// At least the widest void (plus half the minimum width) of any item that cut it.
    widest: Coord,
    /// Built with every item of the board ([`FillMask::of`], [`FillMask::of_window`]):
    /// [`FillMask::patched`] can re-pour it round a change.
    whole: bool,
}

impl FillMask {
    /// The raster of `area` on `board` as it stands, every other item blocking it.
    pub fn of(board: &Board, area: &CopperArea) -> FillMask {
        let mut mask = FillMask::without(board, area, &|_| false);
        mask.whole = true;
        mask
    }

    /// This raster ([`FillMask::of`] or [`FillMask::of_window`] of `area` on `before`) as
    /// `after` pours it, where the two boards differ only in the items `removed` (of
    /// `before`) and `added` (of `after`): only the cells those items' voids reach are
    /// tested again, against every item of `after` near them, so the result is the raster
    /// the same call on `after` builds, cell for cell. A raster built without some items
    /// ([`FillMask::without`]) is built again whole by [`FillMask::of`].
    pub fn patched(
        &self,
        before: &Board,
        after: &Board,
        area: &CopperArea,
        removed: &[ItemRef],
        added: &[ItemRef],
    ) -> FillMask {
        if !self.whole {
            return FillMask::of(after, area);
        }
        // The boxes the changed items' voids reach.
        let mut regions: Vec<Rect> = Vec::new();
        let mut widest = self.widest;
        for (b, items) in [(before, removed), (after, added)] {
            for &it in items {
                if let Some((shape, d)) = self.void_of(b, area, it) {
                    widest = widest.max(d);
                    regions.push(shape.bbox().inflate(d));
                }
            }
        }
        self.clone().repoured(after, area, regions, widest)
    }

    /// This raster of `area`, its cells in `regions` poured again as `after` has them: the
    /// raster [`FillMask::of`] builds on `after` when nothing that cuts it differs outside
    /// them. `widest` is at least the widest void of any item that cut this raster or cuts
    /// the new one.
    fn repoured(mut self, after: &Board, area: &CopperArea, mut regions: Vec<Rect>, widest: Coord) -> FillMask {
        self.widest = widest;
        // Boxes that meet are one, so no cell is poured many times over.
        let mut k = 0;
        while k < regions.len() {
            match (k + 1..regions.len()).find(|&n| regions[n].intersects(&regions[k])) {
                Some(n) => {
                    let r = regions.swap_remove(n);
                    regions[k] = regions[k].union(&r);
                }
                None => k += 1,
            }
        }
        for region in regions {
            self.repour_box(after, area, region);
        }
        self
    }

    /// Pours the cells near `region` again ([`FillMask::repoured`]).
    fn repour_box(&mut self, after: &Board, area: &CopperArea, region: Rect) {
        let out = self;
        let (nx, ny) = (out.nx, out.ny);
        let (i0, i1) = (
            ((region.min.x - out.origin.x) / out.cell - 1).max(0),
            ((region.max.x - out.origin.x) / out.cell + 1).min(nx - 1),
        );
        let (j0, j1) = (
            ((region.min.y - out.origin.y) / out.cell - 1).max(0),
            ((region.max.y - out.origin.y) / out.cell + 1).min(ny - 1),
        );
        if i0 > i1 || j0 > j1 {
            return;
        }
        // Those cells as the outline alone leaves them, then cut by every item whose void
        // can reach them (and that the whole build looked at: within `items`).
        let mut cells: Vec<usize> = Vec::new();
        for j in j0..=j1 {
            for i in i0..=i1 {
                let k = (j * nx + i) as usize;
                let c = out.centre(i, j);
                out.cells[k] = area.outline.contains(c) && !area.holes.iter().any(|h| h.contains(c));
                cells.push(k);
            }
        }
        let lo = out.centre(i0, j0);
        let hi = out.centre(i1, j1);
        let Some(q) = Rect::new(lo, hi).inflate(out.widest).intersection(&out.items) else { return };
        // The cells on a raster of their own (same cell centres), so cutting stays inside.
        let mut local = FillMask {
            cell: out.cell,
            origin: Point::new(out.origin.x + i0 * out.cell, out.origin.y + j0 * out.cell),
            nx: i1 - i0 + 1,
            ny: j1 - j0 + 1,
            cells: cells.iter().map(|&k| out.cells[k]).collect(),
            half: out.half,
            items: out.items,
            widest: out.widest,
            whole: false,
        };
        for item in after.query_rect(area.layer, q) {
            if let Some((shape, d)) = local.void_of(after, area, item) {
                out.widest = out.widest.max(d);
                for k in local.cells_near(&shape, d) {
                    local.cells[k] = false;
                }
            }
        }
        for (n, &k) in cells.iter().enumerate() {
            out.cells[k] = local.cells[n];
        }
    }

    /// The raster of `area` with the items `skip` selects left out (as if they were not
    /// on the board).
    pub fn without(board: &Board, area: &CopperArea, skip: &dyn Fn(ItemRef) -> bool) -> FillMask {
        FillMask::finer(board, area, skip, CELL)
    }

    /// [`FillMask::without`] on cells of side `cell`.
    pub(crate) fn finer(board: &Board, area: &CopperArea, skip: &dyn Fn(ItemRef) -> bool, cell: Coord) -> FillMask {
        FillMask::without_in(board, area, skip, area.outline.bbox(), cell)
    }

    /// The raster [`Fill::of_window`] labels (`None`: the window misses the zone's box),
    /// which [`FillMask::patched`] can re-pour round a change.
    pub fn of_window(board: &Board, area: &CopperArea, window: Rect) -> Option<FillMask> {
        let bb = area.outline.bbox();
        let w = bb.intersection(&window)?;
        let snap = |v: Coord, o: Coord| o + (v - o).div_euclid(CELL) * CELL;
        let min = Point::new(snap(w.min.x, bb.min.x), snap(w.min.y, bb.min.y));
        let mut mask = FillMask::without_in(board, area, &|_| false, Rect::new(min, w.max), CELL);
        mask.whole = true;
        Some(mask)
    }

    /// [`FillMask::without`] over the box `bb` only (its cells on the raster from `bb.min`).
    fn without_in(board: &Board, area: &CopperArea, skip: &dyn Fn(ItemRef) -> bool, bb: Rect, cell: Coord) -> FillMask {
        let origin = bb.min;
        let nx = (bb.width() / cell + 1).max(1);
        let ny = (bb.height() / cell + 1).max(1);
        let mut cells = vec![false; (nx * ny) as usize];
        let half = board.rules.limits.min_trace_width / 2;
        let reach = bb.inflate(board.rules.max_clearance().max(board.area_clearance(area)) + half);
        let mut mask =
            FillMask { cell, origin, nx, ny, cells: Vec::new(), half, items: reach, widest: 0, whole: false };
        let mut cut = vec![false; nx as usize];
        for (j, row) in cells.chunks_mut(nx as usize).enumerate() {
            let c = mask.centre(0, j as i64);
            area.outline.contains_row(c.x, cell, c.y, row);
            if !area.holes.is_empty() {
                cut.fill(false);
                area.holes.iter().for_each(|h| h.contains_row(c.x, cell, c.y, &mut cut));
                row.iter_mut().zip(&cut).for_each(|(r, &h)| *r &= !h);
            }
        }
        mask.cells = cells;
        // Other nets' copper, and regions where no copper may be at all, cut it back.
        for item in board.query_rect(area.layer, reach) {
            if !skip(item) {
                mask.block(board, area, item);
            }
        }
        mask
    }

    /// Whether any cell differs from `other`'s (same raster).
    pub fn differs(&self, other: &FillMask) -> bool {
        self.cells != other.cells
    }

    /// Where items that can cut the pour of `area` are looked for: its outline's box
    /// grown by the widest void.
    pub fn reach(&self, board: &Board, area: &CopperArea) -> Rect {
        area.outline.bbox().inflate(board.rules.max_clearance().max(board.area_clearance(area)) + self.half)
    }

    fn centre(&self, i: i64, j: i64) -> Point {
        Point::new(self.origin.x + i * self.cell + self.cell / 2, self.origin.y + j * self.cell + self.cell / 2)
    }

    /// How far around its copper `item` keeps the pour of `area` away (its void plus half
    /// the minimum width), with its shape there; `None` when it does not cut the pour
    /// (the area's own net, keepouts that exempt it, rule areas that forbid no copper).
    pub fn void_of<'b>(
        &self,
        board: &'b Board,
        area: &CopperArea,
        item: ItemRef,
    ) -> Option<(std::borrow::Cow<'b, Shape>, Coord)> {
        let shape = board.item_shape(item, area.layer)?;
        let d = match item {
            ItemRef::Keepout(k) if board.keepout(k).exempts(Some(area.net)) => return None,
            ItemRef::Keepout(k) => match board.keepout(k).kind {
                // Holes and board cut-outs (their clearance is in the shape already).
                KeepoutKind::All | KeepoutKind::Pour if board.keepout(k).holes.is_empty() => self.half,
                _ => return None,
            },
            _ => {
                if board.item_net(item) == Some(area.net) {
                    return None;
                }
                board.plane_void(area, item) + self.half
            }
        };
        Some((shape, d))
    }

    /// Takes `item`'s copper (and its void) out of the raster.
    pub fn block(&mut self, board: &Board, area: &CopperArea, item: ItemRef) {
        if let Some((shape, d)) = self.void_of(board, area, item) {
            self.widest = self.widest.max(d);
            for k in self.cells_near(&shape, d) {
                self.cells[k] = false;
            }
        }
    }

    /// Centres of the copper cells `item` would take out of the raster.
    pub fn cut_by(&self, board: &Board, area: &CopperArea, item: ItemRef) -> Vec<Point> {
        self.void_of(board, area, item).map_or_else(Vec::new, |(shape, d)| {
            self.cells_near(&shape, d)
                .into_iter()
                .map(|k| self.centre(k as i64 % self.nx, k as i64 / self.nx))
                .collect()
        })
    }

    /// Indices of the copper cells `item` would take out of the raster.
    pub fn cut_cells(&self, board: &Board, area: &CopperArea, item: ItemRef) -> Vec<usize> {
        self.void_of(board, area, item).map_or_else(Vec::new, |(shape, d)| self.cells_near(&shape, d))
    }

    /// Takes the cells `cells` (indices from [`FillMask::cut_cells`]) out of the raster.
    pub fn clear(&mut self, cells: &[usize]) {
        for &k in cells {
            self.cells[k] = false;
        }
    }

    /// Takes `shape`, grown by `d`, out of the raster (cells `but` accepts stay).
    pub(crate) fn block_shape(&mut self, shape: &Shape, d: Coord, but: &dyn Fn(Point) -> bool) {
        for k in self.cells_near(shape, d) {
            if !but(self.centre(k as i64 % self.nx, k as i64 / self.nx)) {
                self.cells[k] = false;
            }
        }
    }

    /// Leaves only the cells (row-major) `keep` accepts.
    pub(crate) fn keep_cells(&mut self, keep: impl Fn(usize) -> bool) {
        for (k, c) in self.cells.iter_mut().enumerate() {
            *c = *c && keep(k);
        }
    }

    /// The cells (row-major) with the raster's columns and first corner: a view for checks
    /// that walk it.
    pub(crate) fn raster(&self) -> (&[bool], usize, Point) {
        (&self.cells, self.nx as usize, self.origin)
    }

    /// Groups of `cuts` (cell index lists from [`FillMask::cut_cells`], e.g. one per item)
    /// whose cells meet (8-connected): per group, the indices into `cuts`, the pieces of
    /// `fill` (this raster labelled with every cut taken out) its cells border, and the box
    /// of its cell centres. A group bordering two pieces is a cut that splits the pour.
    pub fn cut_groups(&self, fill: &Fill, cuts: &[Vec<usize>]) -> Vec<CutGroup> {
        let (nx, ny) = (self.nx, self.ny);
        let mut owner: std::collections::HashMap<usize, usize> = std::collections::HashMap::new();
        let mut parent: Vec<usize> = (0..cuts.len()).collect();
        fn find(p: &mut [usize], mut i: usize) -> usize {
            while p[i] != i {
                p[i] = p[p[i]];
                i = p[i];
            }
            i
        }
        let union = |p: &mut Vec<usize>, a: usize, b: usize| {
            let (ra, rb) = (find(p, a), find(p, b));
            if ra != rb {
                p[ra.max(rb)] = ra.min(rb);
            }
        };
        for (c, cells) in cuts.iter().enumerate() {
            for &k in cells {
                if let Some(&o) = owner.get(&k) {
                    union(&mut parent, o, c);
                } else {
                    owner.insert(k, c);
                }
            }
        }
        // Cuts whose cells touch (8-connected) are one group.
        for (&k, &c) in &owner.clone() {
            let (i, j) = (k as i64 % nx, k as i64 / nx);
            for (di, dj) in [(1, 0), (0, 1), (1, 1), (1, -1)] {
                let (a, b) = (i + di, j + dj);
                if a < 0 || b < 0 || a >= nx || b >= ny {
                    continue;
                }
                if let Some(&o) = owner.get(&((b * nx + a) as usize)) {
                    union(&mut parent, o, c);
                }
            }
        }
        let mut groups: std::collections::BTreeMap<usize, PartGroup> = std::collections::BTreeMap::new();
        for (c, cut) in cuts.iter().enumerate() {
            if cut.is_empty() {
                continue;
            }
            let r = find(&mut parent, c);
            groups.entry(r).or_default().0.push(c);
        }
        for (&k, &c) in &owner {
            let r = find(&mut parent, c);
            let g = groups.get_mut(&r).expect("owned cells belong to a group");
            let (i, j) = (k as i64 % nx, k as i64 / nx);
            let p = self.centre(i, j);
            g.2 = Some(g.2.map_or(Rect::new(p, p), |b| b.union(&Rect::new(p, p))));
            for (di, dj) in [(1, 0), (-1, 0), (0, 1), (0, -1)] {
                let (a, b) = (i + di, j + dj);
                if a < 0 || b < 0 || a >= nx || b >= ny {
                    continue;
                }
                let q = fill.piece[(b * nx + a) as usize];
                if q != 0 && !g.1.contains(&q) {
                    g.1.push(q);
                }
            }
        }
        groups
            .into_values()
            .filter_map(|(c, mut p, r)| {
                r.map(|r| {
                    p.sort_unstable();
                    (c, p, r)
                })
            })
            .collect()
    }

    /// Copper cells whose centre lies within `d` of `shape`.
    pub(crate) fn cells_near(&self, shape: &Shape, d: Coord) -> Vec<usize> {
        let mut out = Vec::new();
        let mut one = |part: &Shape| {
            let b = part.bbox().inflate(d);
            let (nx, ny) = (self.nx, self.ny);
            let (i0, i1) = (
                ((b.min.x - self.origin.x) / self.cell - 1).max(0),
                ((b.max.x - self.origin.x) / self.cell + 1).min(nx - 1),
            );
            let (j0, j1) = (
                ((b.min.y - self.origin.y) / self.cell - 1).max(0),
                ((b.max.y - self.origin.y) / self.cell + 1).min(ny - 1),
            );
            for j in j0..=j1 {
                for i in i0..=i1 {
                    let k = (j * nx + i) as usize;
                    if self.cells[k] && !part.clearance_ok(&Shape::circle(self.centre(i, j), 0), d) {
                        out.push(k);
                    }
                }
            }
        };
        // Long tracks are cut into pieces so the cells tested stay near the copper.
        match &shape.core {
            crate::geom::Core::Segment(s) => {
                let len = s.a.dist(s.b);
                let n = ((len / (10 * self.cell) as f64).ceil() as i64).max(1);
                let at = |t: i64| Point::new(s.a.x + (s.b.x - s.a.x) * t / n, s.a.y + (s.b.y - s.a.y) * t / n);
                for t in 0..n {
                    one(&Shape {
                        core: crate::geom::Core::Segment(crate::geom::Segment::new(at(t), at(t + 1))),
                        inflate: shape.inflate,
                    });
                }
            }
            _ => one(shape),
        }
        out.sort_unstable();
        out.dedup();
        out
    }
}

/// A zone poured whole ([`Fill::of`]) with what pouring it again round a change takes.
pub(crate) struct Poured {
    pub fill: Arc<Fill>,
    half: Coord,
    items: Rect,
    widest: Coord,
}

impl Poured {
    fn new(mask: FillMask) -> Poured {
        let (half, items, widest) = (mask.half, mask.items, mask.widest);
        Poured { fill: Arc::new(Fill::label(mask)), half, items, widest }
    }

    /// Pours `area` on `board` as it stands.
    pub fn of(board: &Board, area: &CopperArea) -> Poured {
        Poured::new(FillMask::of(board, area))
    }

    /// The pour of `area` on `after`, from this one of a board that differs only in tracks
    /// and vias: `removed` are the boxes of those (cutting the pour) that board had and
    /// `after` has not, `added` those of `after` it had not. The same as [`Poured::of`]
    /// gives on `after`, cell for cell.
    pub fn patched(&self, after: &Board, area: &CopperArea, removed: &[Rect], added: &[ItemRef]) -> Poured {
        let f = &self.fill;
        let mask = FillMask {
            cell: f.cell,
            origin: f.origin,
            nx: f.nx,
            ny: f.ny,
            // A cell has a piece exactly where the raster has copper.
            cells: f.piece.iter().map(|&p| p != 0).collect(),
            half: self.half,
            items: self.items,
            widest: self.widest,
            whole: true,
        };
        // What was removed cut the old pour, so no wider than its widest void.
        let mut regions: Vec<Rect> = removed.iter().map(|r| r.inflate(self.widest)).collect();
        let mut widest = self.widest;
        for &it in added {
            if let Some((shape, d)) = mask.void_of(after, area, it) {
                widest = widest.max(d);
                regions.push(shape.bbox().inflate(d));
            }
        }
        Poured::new(mask.repoured(after, area, regions, widest))
    }
}

impl Fill {
    /// Pours `area` on `board` as it stands.
    pub fn of(board: &Board, area: &CopperArea) -> Fill {
        Fill::label(FillMask::of(board, area))
    }

    /// [`Fill::of`], shared; inside [`crate::memo::with_memo`] a pour of the same inputs
    /// is reused.
    pub fn shared(board: &Board, area: &CopperArea) -> Arc<Fill> {
        crate::memo::fill(board, area)
    }

    /// [`Fill::of`] for the part of the pour inside `window` only (cells on the same
    /// raster as the whole pour's). Pieces are cut at the window's edge, so it is for
    /// comparing one window of a pour before and after a local change, never for
    /// judging the pour.
    pub fn of_window(board: &Board, area: &CopperArea, window: Rect) -> Fill {
        match FillMask::of_window(board, area, window) {
            Some(mask) => Fill::label(mask),
            None => {
                let bb = area.outline.bbox();
                Fill { cell: CELL, origin: bb.min, nx: 1, ny: 1, piece: vec![0], sizes: vec![0] }
            }
        }
    }

    /// The pieces of a raster (4-connected copper cells).
    pub fn label(mask: FillMask) -> Fill {
        Fill::label_of(&mask)
    }

    /// [`Fill::label`] of a raster that is kept.
    pub fn label_of(mask: &FillMask) -> Fill {
        let (origin, nx, ny, cells) = (mask.origin, mask.nx, mask.ny, &mask.cells);
        let (piece, sizes) = connected(cells, nx as usize);
        Fill { cell: mask.cell, origin, nx, ny, piece, sizes }
    }

    /// The piece of each cell (row-major, 0: no copper), as [`FillMask::raster`] gives cells.
    pub(crate) fn piece_cells(&self) -> &[u32] {
        &self.piece
    }

    /// Cells of the raster.
    pub fn cells(&self) -> usize {
        self.piece.len()
    }

    /// Number of pieces.
    pub fn pieces(&self) -> usize {
        self.sizes.len() - 1
    }

    /// Cells of piece `id`.
    pub fn size(&self, id: u32) -> usize {
        self.sizes.get(id as usize).map_or(0, |&n| n as usize)
    }

    /// Centres of the cells of piece `id`.
    pub fn cells_of(&self, id: u32) -> Vec<Point> {
        (0..self.piece.len())
            .filter(|&k| self.piece[k] == id)
            .map(|k| {
                let (i, j) = (k as i64 % self.nx, k as i64 / self.nx);
                Point::new(self.origin.x + i * self.cell + self.cell / 2, self.origin.y + j * self.cell + self.cell / 2)
            })
            .collect()
    }

    /// The largest piece, if the zone has any copper.
    pub fn largest(&self) -> Option<u32> {
        (1..self.sizes.len()).max_by_key(|&k| (self.sizes[k], std::cmp::Reverse(k))).map(|k| k as u32)
    }

    /// A point on piece `id`, well inside it where it can be: the centre of the cell
    /// nearest the piece's centroid. Routes that start from the pour start here.
    pub fn anchor(&self, id: u32) -> Option<Point> {
        self.anchors(&[id]).pop().flatten()
    }

    /// [`Fill::anchor`] of each of `ids` (in order), in two passes over the raster
    /// whatever their number.
    pub fn anchors(&self, ids: &[u32]) -> Vec<Option<Point>> {
        let pieces = self.sizes.len();
        let mut wanted = vec![false; pieces];
        for &id in ids {
            if let Some(w) = wanted.get_mut(id as usize) {
                *w = true;
            }
        }
        // Per piece: cells, sum of i, sum of j.
        let mut sums = vec![(0i64, 0i64, 0i64); pieces];
        for (k, &pc) in self.piece.iter().enumerate() {
            if pc != 0 && wanted[pc as usize] {
                let s = &mut sums[pc as usize];
                s.0 += 1;
                s.1 += k as i64 % self.nx;
                s.2 += k as i64 / self.nx;
            }
        }
        let centroid: Vec<Option<(i64, i64)>> =
            sums.iter().map(|&(n, si, sj)| (n > 0).then(|| (si / n, sj / n))).collect();
        // Nearest cell to the centroid, ties to the lowest (j, i).
        // Per piece: the best key (distance², j, i) and its cell (i, j).
        type Best = Option<((i64, i64, i64), (i64, i64))>;
        let mut best: Vec<Best> = vec![None; pieces];
        for (k, &pc) in self.piece.iter().enumerate() {
            if pc == 0 || !wanted[pc as usize] {
                continue;
            }
            let Some((ci, cj)) = centroid[pc as usize] else { continue };
            let (i, j) = (k as i64 % self.nx, k as i64 / self.nx);
            let key = ((i - ci).pow(2) + (j - cj).pow(2), j, i);
            let b = &mut best[pc as usize];
            if b.is_none_or(|(bk, _)| key < bk) {
                *b = Some((key, (i, j)));
            }
        }
        ids.iter()
            .map(|&id| {
                let (_, (i, j)) = (*best.get(id as usize)?)?;
                Some(Point::new(
                    self.origin.x + i * self.cell + self.cell / 2,
                    self.origin.y + j * self.cell + self.cell / 2,
                ))
            })
            .collect()
    }

    /// [`Fill::slivers`] without the points: `(piece, parts left)`, the same pieces in the
    /// same order (every piece has a point), for judges that only count them.
    pub fn sliver_parts(&self, erode: Coord) -> Vec<(u32, usize)> {
        let parts = self.eroded(erode).parts;
        parts.iter().enumerate().skip(1).filter(|&(_, &n)| n != 1).map(|(id, &n)| (id as u32, n)).collect()
    }

    /// The erosion [`Fill::slivers`] measures by.
    fn eroded(&self, erode: Coord) -> Eroded {
        let r = erode as f64 / self.cell as f64 + 0.5;
        let ri = r.ceil() as i64;
        let offs: Vec<(i64, i64)> = (-ri..=ri)
            .flat_map(|dj| (-ri..=ri).map(move |di| (di, dj)))
            .filter(|&(di, dj)| ((di * di + dj * dj) as f64) < r * r)
            .collect();
        let (nx, ny) = (self.nx, self.ny);
        // The disc's rows: offset and half width.
        let rows: Vec<(i64, i64)> =
            (-ri..=ri).filter_map(|dj| offs.iter().filter(|o| o.1 == dj).map(|o| o.0).max().map(|w| (dj, w))).collect();
        let mut keep: Vec<bool> = self.piece.iter().map(|&p| p != 0).collect();
        // Row by row of the disc, all cells of a raster row at once (plain passes over two
        // rows, which the compiler does many cells at a time).
        let row = |j: i64| (j * nx) as usize..((j + 1) * nx) as usize;
        for (j, out) in (0..ny).zip(keep.chunks_mut(nx as usize)) {
            let own = &self.piece[row(j)];
            for &(dj, w) in &rows {
                if !(0..ny).contains(&(j + dj)) {
                    out.fill(false);
                    break;
                }
                let ids = &self.piece[row(j + dj)];
                for di in -w..=w {
                    // The cells whose neighbour `di` on is in the raster; the others go.
                    let (lo, hi) = ((-di).clamp(0, nx) as usize, (nx - di).clamp(0, nx) as usize);
                    out[..lo].fill(false);
                    out[hi..].fill(false);
                    if lo < hi {
                        let there = &ids[(lo as i64 + di) as usize..(hi as i64 + di) as usize];
                        for ((k, own), id) in out[lo..hi].iter_mut().zip(&own[lo..hi]).zip(there) {
                            *k &= own == id;
                        }
                    }
                }
            }
        }
        // What survived, and how many parts of each piece (kept neighbours are of one piece).
        let (part, sizes) = connected(&keep, nx as usize);
        let mut parts = vec![0usize; self.sizes.len()];
        let mut seen = 0;
        for (&p, &piece) in part.iter().zip(&self.piece) {
            if p > seen {
                seen = p;
                parts[piece as usize] += 1;
                if seen as usize + 1 == sizes.len() {
                    break;
                }
            }
        }
        Eroded { ri, keep, part, parts }
    }

    /// Pieces narrower than `2 · erode` everywhere (no cell survives an erosion by
    /// `erode`: 0 parts left) and pieces with a neck under `2 · erode` (they fall apart into
    /// several parts when eroded), at the raster's resolution: `(piece, parts left, a point
    /// on the piece or at the neck)`. A cell survives when every cell whose centre is within
    /// `erode` plus half a cell of its own is copper of the same piece.
    pub fn slivers(&self, erode: Coord) -> Vec<(u32, usize, Point)> {
        let Eroded { ri, keep, part, parts } = self.eroded(erode);
        let (nx, ny) = (self.nx, self.ny);
        let centre = |k: usize| {
            let (i, j) = (k as i64 % nx, k as i64 / nx);
            Point::new(self.origin.x + i * self.cell + self.cell / 2, self.origin.y + j * self.cell + self.cell / 2)
        };
        // The cells the erosion took, per piece with a neck (ascending).
        let mut taken: Vec<Vec<usize>> = vec![Vec::new(); parts.len()];
        for (k, (&pc, &kept)) in self.piece.iter().zip(&keep).enumerate() {
            if pc != 0 && !kept && parts[pc as usize] > 1 {
                taken[pc as usize].push(k);
            }
        }
        let mut found: Vec<(u32, usize, Option<Point>)> = Vec::new();
        for (id, &n) in parts.iter().enumerate().skip(1) {
            if n == 1 {
                continue;
            }
            let mut where_ = None;
            if n > 1 {
                // A cell the erosion took with surviving cells of two parts around it.
                let reach = ri + 2;
                'cells: for &k in &taken[id] {
                    let (i, j) = (k as i64 % nx, k as i64 / nx);
                    let mut seen = 0u32;
                    for dj in -reach..=reach {
                        for di in -reach..=reach {
                            let (a, b) = (i + di, j + dj);
                            if a < 0 || b < 0 || a >= nx || b >= ny {
                                continue;
                            }
                            let q = part[(b * nx + a) as usize];
                            if q != 0 && self.piece[(b * nx + a) as usize] as usize == id {
                                if seen == 0 {
                                    seen = q;
                                } else if q != seen {
                                    where_ = Some(centre(k));
                                    break 'cells;
                                }
                            }
                        }
                    }
                }
            }
            found.push((id as u32, n, where_));
        }
        // Pieces without a neck point are placed at their anchor (all in one pass).
        let need: Vec<u32> = found.iter().filter(|f| f.2.is_none()).map(|f| f.0).collect();
        let mut anchors = self.anchors(&need).into_iter();
        let mut out = Vec::new();
        for (id, n, where_) in found {
            let p = match where_ {
                Some(p) => Some(p),
                None => anchors.next().flatten(),
            };
            if let Some(p) = p {
                out.push((id, n, p));
            }
        }
        out
    }

    /// The piece under `p`, if there is copper there.
    pub fn piece_at(&self, p: Point) -> Option<u32> {
        let (i, j) = ((p.x - self.origin.x).div_euclid(self.cell), (p.y - self.origin.y).div_euclid(self.cell));
        if i < 0 || j < 0 || i >= self.nx || j >= self.ny {
            return None;
        }
        Some(self.piece[(j * self.nx + i) as usize]).filter(|&k| k != 0)
    }

    /// The piece of a copper cell whose centre lies within `r` of `p` (the nearest such
    /// cell), if any. The raster keeps a cell only where a pour of the minimum width fits
    /// around it, so the pour's copper reaches half that width past the cells: `r` = that
    /// half asks whether `p` is on the pour as the EDA tool fills it.
    pub fn piece_near(&self, p: Point, r: Coord) -> Option<u32> {
        if let Some(k) = self.piece_at(p) {
            return Some(k);
        }
        let reach = r / self.cell + 1;
        let (ci, cj) = ((p.x - self.origin.x).div_euclid(self.cell), (p.y - self.origin.y).div_euclid(self.cell));
        let mut best: Option<(i128, u32)> = None;
        for j in (cj - reach).max(0)..=(cj + reach).min(self.ny - 1) {
            for i in (ci - reach).max(0)..=(ci + reach).min(self.nx - 1) {
                let k = self.piece[(j * self.nx + i) as usize];
                if k == 0 {
                    continue;
                }
                let c = Point::new(
                    self.origin.x + i * self.cell + self.cell / 2,
                    self.origin.y + j * self.cell + self.cell / 2,
                );
                let d = ((c.x - p.x) as i128).pow(2) + ((c.y - p.y) as i128).pow(2);
                if d <= (r as i128).pow(2) && best.is_none_or(|(bd, _)| d < bd) {
                    best = Some((d, k));
                }
            }
        }
        best.map(|(_, k)| k)
    }

    /// `true` if a copper cell of a piece `keep` accepts has its centre within `r` of `p`.
    pub fn any_near(&self, p: Point, r: Coord, keep: &dyn Fn(u32) -> bool) -> bool {
        let reach = r / self.cell + 1;
        let (ci, cj) = ((p.x - self.origin.x).div_euclid(self.cell), (p.y - self.origin.y).div_euclid(self.cell));
        for j in (cj - reach).max(0)..=(cj + reach).min(self.ny - 1) {
            for i in (ci - reach).max(0)..=(ci + reach).min(self.nx - 1) {
                let k = self.piece[(j * self.nx + i) as usize];
                if k == 0 || !keep(k) {
                    continue;
                }
                let c = Point::new(
                    self.origin.x + i * self.cell + self.cell / 2,
                    self.origin.y + j * self.cell + self.cell / 2,
                );
                if ((c.x - p.x) as i128).pow(2) + ((c.y - p.y) as i128).pow(2) <= (r as i128).pow(2) {
                    return true;
                }
            }
        }
        false
    }

    /// Pieces whose copper reaches `shape` (same-net copper: the pour flows onto it).
    pub fn pieces_touching(&self, shape: &Shape) -> Vec<u32> {
        // A cell counts when its centre is within three quarters of a cell of the shape,
        // so that a track thinner than a cell still meets the cells it runs through.
        let d = self.cell * 3 / 4;
        let b = shape.bbox().inflate(d);
        let (i0, i1) = (
            ((b.min.x - self.origin.x) / self.cell - 1).max(0),
            ((b.max.x - self.origin.x) / self.cell + 1).min(self.nx - 1),
        );
        let (j0, j1) = (
            ((b.min.y - self.origin.y) / self.cell - 1).max(0),
            ((b.max.y - self.origin.y) / self.cell + 1).min(self.ny - 1),
        );
        let mut out: Vec<u32> = Vec::new();
        for j in j0..=j1 {
            for i in i0..=i1 {
                let k = self.piece[(j * self.nx + i) as usize];
                if k == 0 || out.contains(&k) {
                    continue;
                }
                let c = Point::new(
                    self.origin.x + i * self.cell + self.cell / 2,
                    self.origin.y + j * self.cell + self.cell / 2,
                );
                if !shape.clearance_ok(&Shape::circle(c, 0), d + 1) {
                    out.push(k);
                }
            }
        }
        out
    }

    /// The ground the pour takes with every hole it surrounds: what the raster's rim cannot
    /// reach (8-connected) without crossing copper.
    pub fn enclosed(&self) -> Enclosed {
        let (nx, ny) = (self.nx, self.ny);
        let mut inside = vec![true; self.piece.len()];
        let rim = (0..nx).flat_map(|i| [(i, 0), (i, ny - 1)]).chain((0..ny).flat_map(|j| [(0, j), (nx - 1, j)]));
        let mut stack: Vec<(i64, i64)> = Vec::new();
        let mut open = |i: i64, j: i64, stack: &mut Vec<(i64, i64)>| {
            let k = (j * nx + i) as usize;
            if inside[k] && self.piece[k] == 0 {
                inside[k] = false;
                stack.push((i, j));
            }
        };
        rim.for_each(|(i, j)| open(i, j, &mut stack));
        while let Some((i, j)) = stack.pop() {
            for (a, b) in (-1..=1).flat_map(|b| (-1..=1).map(move |a| (i + a, j + b))) {
                if (0..nx).contains(&a) && (0..ny).contains(&b) {
                    open(a, b, &mut stack);
                }
            }
        }
        Enclosed { cell: self.cell, origin: self.origin, nx, ny, inside }
    }

    /// For each point `(p, r)` of `points`, the pieces `keep` accepts whose outer outline
    /// passes within `r` of `p` or encloses it (the piece's copper and every hole it
    /// surrounds, as a closed outline's distance is 0 inside it): pairs of (piece, index
    /// into `points`), by piece then index. A piece's enclosed region is the cells of its
    /// box that the outside cannot reach (8-connected) without crossing the piece. With each
    /// pair, whether the point is at the piece's outer edge: outside it, or inside with that
    /// edge within `r` less `rim` (twice how far copper reaches past its cells); if not, it
    /// stands in mid-pour, clear of the edge all round.
    pub fn outer_near(
        &self,
        points: &[(Point, Coord)],
        rim: Coord,
        keep: &dyn Fn(u32) -> bool,
    ) -> Vec<(u32, usize, bool)> {
        let pieces = self.sizes.len();
        // Cell box per piece: (i0, j0, i1, j1).
        let mut boxes = vec![(i64::MAX, i64::MAX, i64::MIN, i64::MIN); pieces];
        for (k, &id) in self.piece.iter().enumerate() {
            if id == 0 {
                continue;
            }
            let (i, j) = (k as i64 % self.nx, k as i64 / self.nx);
            let b = &mut boxes[id as usize];
            *b = (b.0.min(i), b.1.min(j), b.2.max(i), b.3.max(j));
        }
        let cell =
            |p: Point| ((p.x - self.origin.x).div_euclid(self.cell), (p.y - self.origin.y).div_euclid(self.cell));
        let mut out = Vec::new();
        for (id, &(i0, j0, i1, j1)) in boxes.iter().enumerate().skip(1) {
            let id = id as u32;
            if i0 > i1 || !keep(id) {
                continue;
            }
            let near: Vec<usize> = (0..points.len())
                .filter(|&n| {
                    let (p, r) = points[n];
                    let reach = r / self.cell + 1;
                    let (ci, cj) = cell(p);
                    ci + reach >= i0 && ci - reach <= i1 && cj + reach >= j0 && cj - reach <= j1
                })
                .collect();
            if near.is_empty() {
                continue;
            }
            // The piece's box grown by one cell: the frame is outside by construction.
            let (w, h) = (i1 - i0 + 3, j1 - j0 + 3);
            let at = |i: i64, j: i64| ((j - j0 + 1) * w + (i - i0 + 1)) as usize;
            let mut outside = vec![false; (w * h) as usize];
            let mut stack = vec![0usize];
            outside[0] = true;
            while let Some(k) = stack.pop() {
                let (li, lj) = (k as i64 % w, k as i64 / w);
                for dj in -1..=1 {
                    for di in -1..=1 {
                        let (ni, nj) = (li + di, lj + dj);
                        if ni < 0 || nj < 0 || ni >= w || nj >= h {
                            continue;
                        }
                        let nk = (nj * w + ni) as usize;
                        if outside[nk] {
                            continue;
                        }
                        let (gi, gj) = (ni + i0 - 1, nj + j0 - 1);
                        let mine = gi >= 0
                            && gj >= 0
                            && gi < self.nx
                            && gj < self.ny
                            && self.piece[(gj * self.nx + gi) as usize] == id;
                        if !mine {
                            outside[nk] = true;
                            stack.push(nk);
                        }
                    }
                }
            }
            for n in near {
                let (p, r) = points[n];
                let reach = r / self.cell + 1;
                let (ci, cj) = cell(p);
                let r2 = (r as i128).pow(2);
                let hit = (cj - reach).max(j0)..=(cj + reach).min(j1);
                let hit = hit.into_iter().any(|j| {
                    ((ci - reach).max(i0)..=(ci + reach).min(i1)).any(|i| {
                        if outside[at(i, j)] {
                            return false;
                        }
                        let c = Point::new(
                            self.origin.x + i * self.cell + self.cell / 2,
                            self.origin.y + j * self.cell + self.cell / 2,
                        );
                        ((c.x - p.x) as i128).pow(2) + ((c.y - p.y) as i128).pow(2) <= r2
                    })
                });
                if hit {
                    let in_box = |i: i64, j: i64| (i0..=i1).contains(&i) && (j0..=j1).contains(&j);
                    let out_at = |i: i64, j: i64| !in_box(i, j) || outside[at(i, j)];
                    let r2 = ((r - rim + self.cell).max(0) as i128).pow(2);
                    let edge = out_at(ci, cj)
                        || (cj - reach..=cj + reach).any(|j| {
                            (ci - reach..=ci + reach).any(|i| {
                                let c = self.origin
                                    + Point::new(i * self.cell + self.cell / 2, j * self.cell + self.cell / 2);
                                out_at(i, j) && ((c.x - p.x) as i128).pow(2) + ((c.y - p.y) as i128).pow(2) <= r2
                            })
                        });
                    out.push((id, n, edge));
                }
            }
        }
        out
    }
}

/// The ground a pour takes, holes included ([`Fill::enclosed`]).
#[derive(Clone, Debug)]
pub struct Enclosed {
    cell: Coord,
    origin: Point,
    nx: i64,
    ny: i64,
    inside: Vec<bool>,
}

impl Enclosed {
    /// Whether some of it, and whether some of what is outside it, is within `r` of `p`.
    pub fn near(&self, p: Point, r: Coord) -> (bool, bool) {
        let reach = r / self.cell + 1;
        let (ci, cj) = ((p.x - self.origin.x).div_euclid(self.cell), (p.y - self.origin.y).div_euclid(self.cell));
        let mut out = (false, false);
        for (i, j) in (cj - reach..=cj + reach).flat_map(|j| (ci - reach..=ci + reach).map(move |i| (i, j))) {
            let c = self.origin + Point::new(i * self.cell + self.cell / 2, j * self.cell + self.cell / 2);
            if (c - p).norm2() <= (r as i128).pow(2) {
                let on =
                    (0..self.nx).contains(&i) && (0..self.ny).contains(&j) && self.inside[(j * self.nx + i) as usize];
                out = (out.0 | on, out.1 | !on);
            }
        }
        out
    }
}

/// The 4-connected parts of the set cells of a raster `nx` wide: each cell's part (from 1, by
/// the first cell of each in row order; 0: not set) and the cells of each part (none for 0).
fn connected(cells: &[bool], nx: usize) -> (Vec<u32>, Vec<u32>) {
    fn root(of: &mut [u32], mut r: u32) -> u32 {
        while of[r as usize] != r {
            of[r as usize] = of[of[r as usize] as usize];
            r = of[r as usize];
        }
        r
    }
    // The runs of set cells, row by row (first cell and the one past the last); runs that
    // meet across a row edge hang off the earliest of them.
    let mut runs: Vec<(usize, usize)> = Vec::new();
    let mut of: Vec<u32> = Vec::new();
    let mut above = 0..0;
    for (j, row) in cells.chunks(nx).enumerate() {
        let first = runs.len();
        let mut up = above.start;
        let mut i = 0;
        while let Some(a) = row[i..].iter().position(|&c| c).map(|n| i + n) {
            let b = row[a..].iter().position(|&c| !c).map_or(nx, |n| a + n);
            let (at, end) = (j * nx + a, j * nx + b);
            let me = runs.len() as u32;
            runs.push((at, end));
            of.push(me);
            // The runs above that end past this one's start and start before its end.
            while up < above.end && runs[up].1 + nx <= at {
                up += 1;
            }
            let mut k = up;
            while k < above.end && runs[k].0 + nx < end {
                let (x, y) = (root(&mut of, me), root(&mut of, k as u32));
                of[x.max(y) as usize] = x.min(y);
                k += 1;
            }
            i = b;
        }
        above = first..runs.len();
    }
    let mut part = vec![0u32; cells.len()];
    let mut sizes = vec![0u32];
    let mut id = vec![0u32; runs.len()];
    for (r, &(a, b)) in runs.iter().enumerate() {
        let top = root(&mut of, r as u32) as usize;
        if top == r {
            id[r] = sizes.len() as u32;
            sizes.push(0);
        }
        id[r] = id[top];
        sizes[id[r] as usize] += (b - a) as u32;
        part[a..b].fill(id[r]);
    }
    (part, sizes)
}

/// A fill eroded ([`Fill::eroded`]): the erosion's reach in cells, the cells that
/// survive, their parts (4-connected, numbered from 1) and the parts per piece.
struct Eroded {
    ri: i64,
    keep: Vec<bool>,
    part: Vec<u32>,
    parts: Vec<usize>,
}

/// One piece of a zone's fill. Equality and hashing are by identity of the fill, which is
/// what callers holding pieces of one fill need (a fill is never compared cell by cell).
#[derive(Clone, Debug)]
pub struct Piece {
    /// The fill.
    pub fill: Arc<Fill>,
    /// The piece.
    pub id: u32,
}

impl PartialEq for Piece {
    fn eq(&self, other: &Self) -> bool {
        Arc::ptr_eq(&self.fill, &other.fill) && self.id == other.id
    }
}

impl Eq for Piece {}

impl Hash for Piece {
    fn hash<H: Hasher>(&self, state: &mut H) {
        (Arc::as_ptr(&self.fill) as usize).hash(state);
        self.id.hash(state);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::board::{FixedState, Zone};
    use crate::geom::{Polygon, Rect};
    use crate::layer::{LayerId, Stackup};
    use crate::rules::{LayerRule, NetClass, Rules};
    use crate::units::UM;

    fn mm(x: f64, y: f64) -> Point {
        Point::new((x * 1e6).round() as i64, (y * 1e6).round() as i64)
    }

    /// The cells an erosion by `erode` keeps, by its definition: every cell whose centre is
    /// within `erode` plus half a cell of theirs is of the same piece.
    fn kept_by_cells(f: &Fill, erode: Coord) -> Vec<bool> {
        let r = erode as f64 / CELL as f64 + 0.5;
        let ri = r.ceil() as i64;
        let at = |i: i64, j: i64| {
            if i < 0 || j < 0 || i >= f.nx || j >= f.ny { 0 } else { f.piece[(j * f.nx + i) as usize] }
        };
        let keeps = |i: i64, j: i64| {
            at(i, j) != 0
                && (-ri..=ri).all(|dj| {
                    (-ri..=ri).all(|di| (di * di + dj * dj) as f64 >= r * r || at(i + di, j + dj) == at(i, j))
                })
        };
        (0..f.ny).flat_map(|j| (0..f.nx).map(move |i| (i, j))).map(|(i, j)| keeps(i, j)).collect()
    }

    /// [`connected`] by its definition: a flood from each cell not reached yet, in row order.
    fn flooded(cells: &[bool], nx: usize) -> (Vec<u32>, Vec<u32>) {
        let (mut part, mut sizes) = (vec![0u32; cells.len()], vec![0u32]);
        for start in 0..cells.len() {
            if !cells[start] || part[start] != 0 {
                continue;
            }
            let id = sizes.len() as u32;
            sizes.push(0);
            let mut open = vec![start];
            while let Some(k) = open.pop() {
                if !cells[k] || part[k] != 0 {
                    continue;
                }
                part[k] = id;
                sizes[id as usize] += 1;
                open.extend((k % nx > 0).then(|| k - 1));
                open.extend((k % nx + 1 < nx).then_some(k + 1));
                open.extend(k.checked_sub(nx));
                open.extend(Some(k + nx).filter(|&n| n < cells.len()));
            }
        }
        (part, sizes)
    }

    #[test]
    fn connected_parts_are_the_flooded_ones() {
        let mut seed: u64 = 0x1234_5678_9abc_def1;
        let mut rnd = |n: u64| {
            seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            (seed >> 33) % n
        };
        for k in 0..400 {
            let (nx, ny) = (1 + rnd(24) as usize, 1 + rnd(24) as usize);
            let dense = 1 + k % 10;
            let cells: Vec<bool> = (0..nx * ny).map(|_| rnd(11) < dense).collect();
            assert_eq!(connected(&cells, nx), flooded(&cells, nx), "{nx} x {ny}: {cells:?}");
        }
    }

    #[test]
    fn other_copper_cuts_a_pour_into_pieces() {
        let rules = Rules::new(NetClass::new("default", LayerRule::new(150 * UM, 150 * UM)));
        let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, mm(30.0, 20.0)));
        let mut b = Board::new("t", Stackup::kicad_signal(2), rules, outline);
        let gnd = b.add_net("GND", None).unwrap();
        let sig = b.add_net("S", None).unwrap();
        let zone = b
            .add_zone(Zone {
                name: None,
                net: gnd,
                layer: LayerId(0),
                outline: Polygon::from_rect(&Rect::new(mm(1.0, 1.0), mm(29.0, 19.0))),
                priority: 0,
                holes: vec![Polygon::from_rect(&Rect::new(mm(20.0, 8.0), mm(24.0, 12.0)))],
                thermal: None,
                hatched: false,
                clearance: None,
                min_thickness: None,
                remove_islands: None,
            })
            .unwrap();
        let area = b.copper_areas().into_iter().find(|a| a.zone == Some(zone)).unwrap();

        // Untouched: one piece, with the cut-out empty.
        let f = Fill::of(&b, &area);
        assert_eq!(f.pieces(), 1);
        assert_eq!(f.piece_at(mm(5.0, 10.0)), Some(1));
        assert_eq!(f.piece_at(mm(22.0, 10.0)), None);
        assert_eq!(f.piece_at(mm(0.5, 10.0)), None);

        // A track of another net right across the zone: two pieces, and a keep-clear band
        // of the clearance plus half the minimum width on either side of it.
        b.add_track(sig, LayerId(0), mm(15.0, 0.5), mm(15.0, 19.5), 200 * UM, FixedState::Unfixed).unwrap();
        // A ring of the same net around (8, 10): the pour inside it is a third piece.
        let ring = [mm(6.0, 8.0), mm(10.0, 8.0), mm(10.0, 12.0), mm(6.0, 12.0), mm(6.0, 8.0)];
        for w in ring.windows(2) {
            b.add_track(sig, LayerId(0), w[0], w[1], 200 * UM, FixedState::Unfixed).unwrap();
        }
        let f = Fill::of(&b, &area);
        assert_eq!(f.pieces(), 3);
        let (left, right, inner) = (f.piece_at(mm(3.0, 10.0)), f.piece_at(mm(27.0, 10.0)), f.piece_at(mm(8.0, 10.0)));
        assert!(left.is_some() && right.is_some() && inner.is_some());
        assert!(left != right && left != inner && right != inner);
        assert!(f.largest() == left || f.largest() == right);
        // 100 µm half width + 150 µm clearance + 37.5 µm half the minimum width.
        assert_eq!(f.piece_at(mm(15.25, 10.0)), None);
        assert!(f.piece_at(mm(15.45, 10.0)).is_some());

        // Same-net copper is reached by the piece it lies on, and only by that one.
        let on_left = Shape::circle(mm(3.0, 5.0), 250 * UM);
        assert_eq!(f.pieces_touching(&on_left), vec![left.unwrap()]);
        // A thin track through the keep-clear band of the cross track reaches both sides.
        let across = Shape::track(mm(13.0, 15.0), mm(17.0, 15.0), 100 * UM);
        let mut both = f.pieces_touching(&across);
        both.sort_unstable();
        let mut want = vec![left.unwrap(), right.unwrap()];
        want.sort_unstable();
        assert_eq!(both, want);
        // Nothing in the cut-out.
        assert!(f.pieces_touching(&Shape::circle(mm(22.0, 10.0), 250 * UM)).is_empty());

        // Rastered without the signal's copper and then blocked by it, the pour comes out
        // the same; the cells the cross track takes are those it would cut.
        let is_sig = |it: ItemRef| b.item_net(it) == Some(sig);
        let mask = FillMask::without(&b, &area, &is_sig);
        assert_eq!(Fill::label(mask.clone()).pieces(), 1);
        let cross = b.query_rect(LayerId(0), mask.reach(&b, &area)).find(|&it| is_sig(it)).unwrap();
        assert!(!mask.cut_by(&b, &area, cross).is_empty());
        let mut all = mask.clone();
        for it in b.query_rect(LayerId(0), mask.reach(&b, &area)).filter(|&it| is_sig(it)) {
            all.block(&b, &area, it);
        }
        let g = Fill::label(all);
        assert_eq!(g.pieces(), 3);
        assert_eq!(g.piece, f.piece);

        // A window over the cross track sees its two sides, on the whole pour's raster;
        // one left of it sees one piece; one off the zone sees none.
        let w = Fill::of_window(&b, &area, Rect::new(mm(12.03, 2.0), mm(18.0, 6.0)));
        assert_eq!(w.pieces(), 2);
        for p in [mm(13.0, 4.0), mm(15.25, 4.0), mm(15.45, 4.0), mm(17.0, 5.0)] {
            assert_eq!(w.piece_at(p).is_some(), f.piece_at(p).is_some(), "{p:?}");
        }
        assert_eq!(Fill::of_window(&b, &area, Rect::new(mm(2.0, 2.0), mm(5.0, 6.0))).pieces(), 1);
        assert_eq!(Fill::of_window(&b, &area, Rect::new(mm(40.0, 2.0), mm(45.0, 6.0))).pieces(), 0);
    }

    /// A re-pour round a change ([`FillMask::patched`]) is the whole re-pour, cell for
    /// cell, as tracks and a via of other nets come and go (zone edge, cut-out and an
    /// item reaching past the zone included); the batched anchors are the single ones.
    #[test]
    fn patched_pour_is_the_whole_pour() {
        let rules = Rules::new(NetClass::new("default", LayerRule::new(150 * UM, 150 * UM)));
        let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, mm(30.0, 20.0)));
        let mut b = Board::new("t", Stackup::kicad_signal(2), rules, outline);
        let gnd = b.add_net("GND", None).unwrap();
        let sig = b.add_net("S", None).unwrap();
        let zone = b
            .add_zone(Zone {
                name: None,
                net: gnd,
                layer: LayerId(0),
                outline: Polygon::from_rect(&Rect::new(mm(1.0, 1.0), mm(29.0, 19.0))),
                priority: 0,
                holes: vec![Polygon::from_rect(&Rect::new(mm(20.0, 8.0), mm(24.0, 12.0)))],
                thermal: None,
                hatched: false,
                clearance: None,
                min_thickness: None,
                remove_islands: None,
            })
            .unwrap();
        let area = b.copper_areas().into_iter().find(|a| a.zone == Some(zone)).unwrap();
        b.add_track(sig, LayerId(0), mm(15.0, 0.5), mm(15.0, 19.5), 200 * UM, FixedState::Unfixed).unwrap();
        b.add_track(gnd, LayerId(0), mm(3.0, 3.0), mm(8.0, 3.0), 200 * UM, FixedState::Unfixed).unwrap();
        let mut mask = FillMask::of(&b, &area);
        let edits: Vec<(Point, Point, Coord)> = vec![
            (mm(5.0, 5.0), mm(12.0, 9.0), 200 * UM),
            (mm(0.2, 10.0), mm(4.0, 10.0), 300 * UM),
            (mm(19.0, 7.0), mm(25.0, 13.0), 150 * UM),
            (mm(10.0, 15.0), mm(10.0, 19.9), 100 * UM),
            (mm(5.0, 5.0), mm(5.0, 5.0), 600 * UM),
        ];
        let mut placed: Vec<ItemRef> = Vec::new();
        for (k, &(a, c, w)) in edits.iter().enumerate() {
            // Add one; every other step also take an earlier one away.
            let before = b.clone();
            let t = b.add_track(sig, LayerId(0), a, c, w, FixedState::Unfixed).unwrap();
            let mut removed = Vec::new();
            if k % 2 == 1 {
                let old = placed.remove(0);
                if let ItemRef::Track(id) = old {
                    b.remove_track(id);
                }
                removed.push(old);
            }
            placed.push(ItemRef::Track(t));
            mask = mask.patched(&before, &b, &area, &removed, &[ItemRef::Track(t)]);
            assert_eq!(mask.cells, FillMask::of(&b, &area).cells, "edit {k}");
        }
        // A via of another net, then nothing changed at all.
        let before = b.clone();
        let ps = b.add_padstack(crate::board::Padstack::through(
            "V",
            crate::layer::LayerSet::span(LayerId(0), LayerId(1)),
            Shape::circle(Point::ORIGIN, 300 * UM),
            300 * UM,
        ));
        let v = b.add_via(sig, mm(18.0, 15.0), ps, None, FixedState::Unfixed).unwrap();
        mask = mask.patched(&before, &b, &area, &[], &[ItemRef::Via(v)]);
        assert_eq!(mask.cells, FillMask::of(&b, &area).cells);
        assert_eq!(mask.patched(&b, &b, &area, &[], &[]).cells, mask.cells);
        let f = Fill::label(mask);
        let ids: Vec<u32> = (1..=f.pieces() as u32).collect();
        let one: Vec<Option<Point>> = ids.iter().map(|&id| f.anchor(id)).collect();
        assert_eq!(f.anchors(&ids), one);
        assert!(f.pieces() >= 2);
    }

    /// Many random edits (tracks of several widths and vias, of the zone's net and of
    /// others, added and removed in batches) patched into a whole raster and a windowed
    /// one: each stays the raster a fresh pour of the same box builds.
    #[test]
    fn patched_pours_follow_random_edits() {
        let rules = Rules::new(NetClass::new("default", LayerRule::new(150 * UM, 150 * UM)));
        let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, mm(20.0, 14.0)));
        let mut b = Board::new("t", Stackup::kicad_signal(2), rules, outline);
        let gnd = b.add_net("GND", None).unwrap();
        let nets = [gnd, b.add_net("A", None).unwrap(), b.add_net("B", None).unwrap()];
        let zone = b
            .add_zone(Zone {
                name: None,
                net: gnd,
                layer: LayerId(0),
                outline: Polygon::new(vec![mm(1.0, 1.0), mm(19.0, 1.0), mm(19.0, 13.0), mm(6.0, 13.0), mm(1.0, 8.0)]),
                priority: 0,
                holes: vec![Polygon::from_rect(&Rect::new(mm(12.0, 5.0), mm(15.0, 8.0)))],
                thermal: None,
                hatched: false,
                clearance: None,
                min_thickness: None,
                remove_islands: None,
            })
            .unwrap();
        let area = b.copper_areas().into_iter().find(|a| a.zone == Some(zone)).unwrap();
        let ps = b.add_padstack(crate::board::Padstack::through(
            "V",
            crate::layer::LayerSet::span(LayerId(0), LayerId(1)),
            Shape::circle(Point::ORIGIN, 300 * UM),
            300 * UM,
        ));
        let window = Rect::new(mm(4.3, 2.7), mm(13.1, 9.9));
        let mut whole = FillMask::of(&b, &area);
        let mut win = FillMask::of_window(&b, &area, window).unwrap();
        let mut poured = Poured::of(&b, &area);
        let mut seed: u64 = 0x9e37_79b9_7f4a_7c15;
        let mut rnd = |n: u64| {
            seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            (seed >> 33) % n
        };
        let mut placed: Vec<ItemRef> = Vec::new();
        let mut changed = 0;
        for step in 0..60 {
            let before = b.clone();
            let (mut removed, mut added) = (Vec::new(), Vec::new());
            for _ in 0..rnd(3) {
                if placed.is_empty() {
                    break;
                }
                let it = placed.swap_remove(rnd(placed.len() as u64) as usize);
                match it {
                    ItemRef::Track(t) => {
                        b.remove_track(t);
                    }
                    ItemRef::Via(v) => {
                        b.remove_via(v);
                    }
                    _ => unreachable!(),
                }
                removed.push(it);
            }
            for _ in 0..rnd(3) + 1 {
                let net = nets[rnd(3) as usize];
                let p = |r: &mut dyn FnMut(u64) -> u64| {
                    Point::new(r(21_000) as i64 * 1000 - 500_000, r(15_000) as i64 * 1000 - 500_000)
                };
                let it = if rnd(4) == 0 {
                    let at = p(&mut rnd);
                    match b.add_via(net, at, ps, None, FixedState::Unfixed) {
                        Ok(v) => ItemRef::Via(v),
                        Err(_) => continue,
                    }
                } else {
                    let (a, c) = (p(&mut rnd), p(&mut rnd));
                    let w = (100 + rnd(500) as i64) * UM;
                    let layer = LayerId(rnd(2) as u8);
                    match b.add_track(net, layer, a, c, w, FixedState::Unfixed) {
                        Ok(t) => ItemRef::Track(t),
                        Err(_) => continue,
                    }
                };
                placed.push(it);
                added.push(it);
            }
            let was = whole.cells.clone();
            whole = whole.patched(&before, &b, &area, &removed, &added);
            changed += usize::from(whole.cells != was);
            let gone: Vec<Rect> =
                removed.iter().filter_map(|&it| before.item_shape(it, area.layer)).map(|s| s.bbox()).collect();
            poured = poured.patched(&b, &area, &gone, &added);
            let fresh = Fill::of(&b, &area);
            assert_eq!(poured.fill.piece, fresh.piece, "pour, step {step}");
            for min in [100 * UM, 250 * UM, 700 * UM, 1_300 * UM] {
                let e = fresh.eroded(min);
                assert_eq!(e.keep, kept_by_cells(&fresh, min), "erosion by {min}, step {step}");
                let mut parts = vec![0usize; fresh.sizes.len()];
                for p in 1..=e.part.iter().copied().max().unwrap_or(0) {
                    parts[fresh.piece[e.part.iter().position(|&q| q == p).unwrap()] as usize] += 1;
                }
                assert_eq!(e.parts, parts, "parts by {min}, step {step}");
            }
            win = win.patched(&before, &b, &area, &removed, &added);
            assert_eq!(whole.cells, FillMask::of(&b, &area).cells, "whole, step {step}");
            assert_eq!(win.cells, FillMask::of_window(&b, &area, window).unwrap().cells, "window, step {step}");
        }
        assert!(changed >= 30, "the edits change the pour ({changed} of 60)");
    }
}
