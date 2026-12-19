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
use crate::geom::{Point, Shape};
use crate::ids::ItemRef;
use crate::units::Coord;

/// Raster cell (nm).
pub const CELL: Coord = 100_000;

/// The pieces of a zone's pour.
#[derive(Debug)]
pub struct Fill {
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
pub type CutGroup = (Vec<usize>, Vec<u32>, crate::geom::Rect);

/// A [`CutGroup`] being gathered (no cell seen yet: no box).
type PartGroup = (Vec<usize>, Vec<u32>, Option<crate::geom::Rect>);

/// A zone's raster before its pieces are labelled: which cells may hold copper. Built
/// once without some items ([`FillMask::without`]) and copied with those items blocked
/// ([`FillMask::block`]), it pours the zone again around copper that changes (a partial
/// route's new tracks) without testing the outline and the fixed copper each time.
#[derive(Clone, Debug)]
pub struct FillMask {
    origin: Point,
    nx: i64,
    ny: i64,
    /// Per cell (row-major): copper may be there.
    cells: Vec<bool>,
    /// Half the minimum track width: a pour narrower than that does not exist.
    half: Coord,
}

impl FillMask {
    /// The raster of `area` on `board` as it stands, every other item blocking it.
    pub fn of(board: &Board, area: &CopperArea) -> FillMask {
        FillMask::without(board, area, &|_| false)
    }

    /// The raster of `area` with the items `skip` selects left out (as if they were not
    /// on the board).
    pub fn without(board: &Board, area: &CopperArea, skip: &dyn Fn(ItemRef) -> bool) -> FillMask {
        FillMask::without_in(board, area, skip, area.outline.bbox())
    }

    /// [`FillMask::without`] over the box `bb` only (its cells on the raster from `bb.min`).
    fn without_in(board: &Board, area: &CopperArea, skip: &dyn Fn(ItemRef) -> bool, bb: crate::geom::Rect) -> FillMask {
        let origin = bb.min;
        let nx = (bb.width() / CELL + 1).max(1);
        let ny = (bb.height() / CELL + 1).max(1);
        let mut cells = vec![false; (nx * ny) as usize];
        let half = board.rules.limits.min_trace_width / 2;
        let mut mask = FillMask { origin, nx, ny, cells: Vec::new(), half };
        for j in 0..ny {
            for i in 0..nx {
                let c = mask.centre(i, j);
                if area.outline.contains(c) && !area.holes.iter().any(|h| h.contains(c)) {
                    cells[(j * nx + i) as usize] = true;
                }
            }
        }
        mask.cells = cells;
        // Other nets' copper, and regions where no copper may be at all, cut it back.
        let reach = bb.inflate(board.rules.max_clearance().max(board.area_clearance(area)) + half);
        for item in board.query_rect(area.layer, reach) {
            if !skip(item) {
                mask.block(board, area, item);
            }
        }
        mask
    }

    /// Where items that can cut the pour of `area` are looked for: its outline's box
    /// grown by the widest void.
    pub fn reach(&self, board: &Board, area: &CopperArea) -> crate::geom::Rect {
        area.outline.bbox().inflate(board.rules.max_clearance().max(board.area_clearance(area)) + self.half)
    }

    fn centre(&self, i: i64, j: i64) -> Point {
        Point::new(self.origin.x + i * CELL + CELL / 2, self.origin.y + j * CELL + CELL / 2)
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
                KeepoutKind::All if board.keepout(k).holes.is_empty() => self.half,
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
            g.2 = Some(g.2.map_or(crate::geom::Rect::new(p, p), |b| b.union(&crate::geom::Rect::new(p, p))));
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
    fn cells_near(&self, shape: &Shape, d: Coord) -> Vec<usize> {
        let mut out = Vec::new();
        let mut one = |part: &Shape| {
            let b = part.bbox().inflate(d);
            let (nx, ny) = (self.nx, self.ny);
            let (i0, i1) =
                (((b.min.x - self.origin.x) / CELL - 1).max(0), ((b.max.x - self.origin.x) / CELL + 1).min(nx - 1));
            let (j0, j1) =
                (((b.min.y - self.origin.y) / CELL - 1).max(0), ((b.max.y - self.origin.y) / CELL + 1).min(ny - 1));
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
                let n = ((len / (10 * CELL) as f64).ceil() as i64).max(1);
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

impl Fill {
    /// Pours `area` on `board` as it stands.
    pub fn of(board: &Board, area: &CopperArea) -> Fill {
        Fill::label(FillMask::of(board, area))
    }

    /// [`Fill::of`] for the part of the pour inside `window` only (cells on the same
    /// raster as the whole pour's). Pieces are cut at the window's edge, so it is for
    /// comparing one window of a pour before and after a local change, never for
    /// judging the pour.
    pub fn of_window(board: &Board, area: &CopperArea, window: crate::geom::Rect) -> Fill {
        let bb = area.outline.bbox();
        let Some(w) = bb.intersection(&window) else {
            return Fill { origin: bb.min, nx: 1, ny: 1, piece: vec![0], sizes: vec![0] };
        };
        let snap = |v: Coord, o: Coord| o + (v - o).div_euclid(CELL) * CELL;
        let min = Point::new(snap(w.min.x, bb.min.x), snap(w.min.y, bb.min.y));
        Fill::label(FillMask::without_in(board, area, &|_| false, crate::geom::Rect::new(min, w.max)))
    }

    /// The pieces of a raster (4-connected copper cells).
    pub fn label(mask: FillMask) -> Fill {
        let FillMask { origin, nx, ny, cells, .. } = mask;
        // 1 = copper so far.
        let mut piece: Vec<u32> = cells.iter().map(|&c| u32::from(c)).collect();
        // Label the pieces (4-connected).
        let mut sizes = vec![0u32];
        let mut stack = Vec::new();
        for start in 0..piece.len() {
            if piece[start] != 1 {
                continue;
            }
            let id = sizes.len() as u32 + 1;
            let mut count = 0u32;
            piece[start] = id;
            stack.push(start as i64);
            while let Some(k) = stack.pop() {
                count += 1;
                let (i, j) = (k % nx, k / nx);
                for (di, dj) in [(1, 0), (-1, 0), (0, 1), (0, -1)] {
                    let (ni, nj) = (i + di, j + dj);
                    if ni < 0 || nj < 0 || ni >= nx || nj >= ny {
                        continue;
                    }
                    let nk = (nj * nx + ni) as usize;
                    if piece[nk] == 1 {
                        piece[nk] = id;
                        stack.push(nk as i64);
                    }
                }
            }
            sizes.push(count);
        }
        // Ids were assigned from 2 (1 marks unlabelled copper): shift down to 1-based.
        for p in &mut piece {
            if *p != 0 {
                *p -= 1;
            }
        }
        Fill { origin, nx, ny, piece, sizes }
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
                Point::new(self.origin.x + i * CELL + CELL / 2, self.origin.y + j * CELL + CELL / 2)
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
        let cells =
            || (0..self.piece.len()).filter(|&k| self.piece[k] == id).map(|k| (k as i64 % self.nx, k as i64 / self.nx));
        let (mut n, mut si, mut sj) = (0i64, 0i64, 0i64);
        for (i, j) in cells() {
            n += 1;
            si += i;
            sj += j;
        }
        if n == 0 {
            return None;
        }
        let (ci, cj) = (si / n, sj / n);
        let (i, j) = cells().min_by_key(|&(i, j)| ((i - ci).pow(2) + (j - cj).pow(2), j, i))?;
        Some(Point::new(self.origin.x + i * CELL + CELL / 2, self.origin.y + j * CELL + CELL / 2))
    }

    /// Pieces narrower than `2 · erode` everywhere (no cell survives an erosion by
    /// `erode`: 0 parts left) and pieces with a neck under `2 · erode` (they fall apart into
    /// several parts when eroded), at the raster's resolution: `(piece, parts left, a point
    /// on the piece or at the neck)`. A cell survives when every cell whose centre is within
    /// `erode` plus half a cell of its own is copper of the same piece.
    pub fn slivers(&self, erode: Coord) -> Vec<(u32, usize, Point)> {
        let r = erode as f64 / CELL as f64 + 0.5;
        let ri = r.ceil() as i64;
        let offs: Vec<(i64, i64)> = (-ri..=ri)
            .flat_map(|dj| (-ri..=ri).map(move |di| (di, dj)))
            .filter(|&(di, dj)| ((di * di + dj * dj) as f64) < r * r)
            .collect();
        let (nx, ny) = (self.nx, self.ny);
        let at = |i: i64, j: i64| -> u32 {
            if i < 0 || j < 0 || i >= nx || j >= ny { 0 } else { self.piece[(j * nx + i) as usize] }
        };
        let mut keep = vec![false; self.piece.len()];
        for j in 0..ny {
            for i in 0..nx {
                let id = at(i, j);
                if id != 0 && offs.iter().all(|&(di, dj)| at(i + di, j + dj) == id) {
                    keep[(j * nx + i) as usize] = true;
                }
            }
        }
        // Label what survived (4-connected), counting parts per piece.
        let mut part = vec![0u32; self.piece.len()];
        let mut parts = vec![0usize; self.sizes.len()];
        let mut next = 0u32;
        let mut stack = Vec::new();
        for start in 0..keep.len() {
            if !keep[start] || part[start] != 0 {
                continue;
            }
            next += 1;
            parts[self.piece[start] as usize] += 1;
            part[start] = next;
            stack.push(start as i64);
            while let Some(k) = stack.pop() {
                let (i, j) = (k % nx, k / nx);
                for (di, dj) in [(1, 0), (-1, 0), (0, 1), (0, -1)] {
                    let (a, b) = (i + di, j + dj);
                    if a < 0 || b < 0 || a >= nx || b >= ny {
                        continue;
                    }
                    let nk = (b * nx + a) as usize;
                    if keep[nk] && part[nk] == 0 {
                        part[nk] = next;
                        stack.push(nk as i64);
                    }
                }
            }
        }
        let centre = |k: usize| {
            let (i, j) = (k as i64 % nx, k as i64 / nx);
            Point::new(self.origin.x + i * CELL + CELL / 2, self.origin.y + j * CELL + CELL / 2)
        };
        let mut out = Vec::new();
        for (id, &n) in parts.iter().enumerate().skip(1) {
            if n == 1 {
                continue;
            }
            let mut where_ = None;
            if n > 1 {
                // A cell the erosion took with surviving cells of two parts around it.
                let reach = ri + 2;
                'cells: for (k, (&pc, &kept)) in self.piece.iter().zip(&keep).enumerate() {
                    if pc as usize != id || kept {
                        continue;
                    }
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
            if let Some(p) = where_.or_else(|| self.anchor(id as u32)) {
                out.push((id as u32, n, p));
            }
        }
        out
    }

    /// The piece under `p`, if there is copper there.
    pub fn piece_at(&self, p: Point) -> Option<u32> {
        let (i, j) = ((p.x - self.origin.x).div_euclid(CELL), (p.y - self.origin.y).div_euclid(CELL));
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
        let reach = r / CELL + 1;
        let (ci, cj) = ((p.x - self.origin.x).div_euclid(CELL), (p.y - self.origin.y).div_euclid(CELL));
        let mut best: Option<(i128, u32)> = None;
        for j in (cj - reach).max(0)..=(cj + reach).min(self.ny - 1) {
            for i in (ci - reach).max(0)..=(ci + reach).min(self.nx - 1) {
                let k = self.piece[(j * self.nx + i) as usize];
                if k == 0 {
                    continue;
                }
                let c = Point::new(self.origin.x + i * CELL + CELL / 2, self.origin.y + j * CELL + CELL / 2);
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
        let reach = r / CELL + 1;
        let (ci, cj) = ((p.x - self.origin.x).div_euclid(CELL), (p.y - self.origin.y).div_euclid(CELL));
        for j in (cj - reach).max(0)..=(cj + reach).min(self.ny - 1) {
            for i in (ci - reach).max(0)..=(ci + reach).min(self.nx - 1) {
                let k = self.piece[(j * self.nx + i) as usize];
                if k == 0 || !keep(k) {
                    continue;
                }
                let c = Point::new(self.origin.x + i * CELL + CELL / 2, self.origin.y + j * CELL + CELL / 2);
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
        let d = CELL * 3 / 4;
        let b = shape.bbox().inflate(d);
        let (i0, i1) =
            (((b.min.x - self.origin.x) / CELL - 1).max(0), ((b.max.x - self.origin.x) / CELL + 1).min(self.nx - 1));
        let (j0, j1) =
            (((b.min.y - self.origin.y) / CELL - 1).max(0), ((b.max.y - self.origin.y) / CELL + 1).min(self.ny - 1));
        let mut out: Vec<u32> = Vec::new();
        for j in j0..=j1 {
            for i in i0..=i1 {
                let k = self.piece[(j * self.nx + i) as usize];
                if k == 0 || out.contains(&k) {
                    continue;
                }
                let c = Point::new(self.origin.x + i * CELL + CELL / 2, self.origin.y + j * CELL + CELL / 2);
                if !shape.clearance_ok(&Shape::circle(c, 0), d + 1) {
                    out.push(k);
                }
            }
        }
        out
    }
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
}
