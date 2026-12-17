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

impl Fill {
    /// Pours `area` on `board` as it stands.
    pub fn of(board: &Board, area: &CopperArea) -> Fill {
        let bb = area.outline.bbox();
        let origin = bb.min;
        let nx = (bb.width() / CELL + 1).max(1);
        let ny = (bb.height() / CELL + 1).max(1);
        let centre = |i: i64, j: i64| Point::new(origin.x + i * CELL + CELL / 2, origin.y + j * CELL + CELL / 2);
        // 1 = copper so far.
        let mut piece = vec![0u32; (nx * ny) as usize];
        for j in 0..ny {
            for i in 0..nx {
                let c = centre(i, j);
                if area.outline.contains(c) && !area.holes.iter().any(|h| h.contains(c)) {
                    piece[(j * nx + i) as usize] = 1;
                }
            }
        }
        // Other nets' copper, and regions where no copper may be at all, cut it back.
        let half = board.rules.limits.min_trace_width / 2;
        let reach = bb.inflate(board.rules.max_clearance().max(board.area_clearance(area)) + half);
        let mut block = |shape: &Shape, d: Coord| {
            let b = shape.bbox().inflate(d);
            let (i0, i1) = (((b.min.x - origin.x) / CELL - 1).max(0), ((b.max.x - origin.x) / CELL + 1).min(nx - 1));
            let (j0, j1) = (((b.min.y - origin.y) / CELL - 1).max(0), ((b.max.y - origin.y) / CELL + 1).min(ny - 1));
            for j in j0..=j1 {
                for i in i0..=i1 {
                    let k = (j * nx + i) as usize;
                    if piece[k] != 0 && !shape.clearance_ok(&Shape::circle(centre(i, j), 0), d) {
                        piece[k] = 0;
                    }
                }
            }
        };
        for item in board.query_rect(area.layer, reach) {
            let Some(shape) = board.item_shape(item, area.layer) else { continue };
            let d = match item {
                ItemRef::Keepout(k) if board.keepout(k).exempts(Some(area.net)) => continue,
                ItemRef::Keepout(k) => match board.keepout(k).kind {
                    // Holes and board cut-outs (their clearance is in the shape already).
                    KeepoutKind::All if board.keepout(k).holes.is_empty() => half,
                    _ => continue,
                },
                _ => {
                    let net = board.item_net(item);
                    if net == Some(area.net) {
                        continue;
                    }
                    board.plane_void(area, item) + half
                }
            };
            // Long tracks are cut into pieces so the cells tested stay near the copper.
            match &shape.core {
                crate::geom::Core::Segment(s) => {
                    let len = s.a.dist(s.b);
                    let n = ((len / (10 * CELL) as f64).ceil() as i64).max(1);
                    let at = |t: i64| Point::new(s.a.x + (s.b.x - s.a.x) * t / n, s.a.y + (s.b.y - s.a.y) * t / n);
                    for t in 0..n {
                        block(
                            &Shape {
                                core: crate::geom::Core::Segment(crate::geom::Segment::new(at(t), at(t + 1))),
                                inflate: shape.inflate,
                            },
                            d,
                        );
                    }
                }
                _ => block(&shape, d),
            }
        }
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
                'cells: for k in 0..self.piece.len() {
                    if self.piece[k] as usize != id || keep[k] {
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

    /// Cells without copper joined (4-connected) to the raster's border: outside the pour,
    /// as opposed to the voids it surrounds.
    pub fn outside(&self) -> Vec<bool> {
        let (nx, ny) = (self.nx, self.ny);
        let mut out = vec![false; self.piece.len()];
        let mut stack: Vec<i64> = Vec::new();
        for j in 0..ny {
            for i in 0..nx {
                if (i == 0 || j == 0 || i == nx - 1 || j == ny - 1) && self.piece[(j * nx + i) as usize] == 0 {
                    out[(j * nx + i) as usize] = true;
                    stack.push(j * nx + i);
                }
            }
        }
        while let Some(k) = stack.pop() {
            let (i, j) = (k % nx, k / nx);
            for (di, dj) in [(1, 0), (-1, 0), (0, 1), (0, -1)] {
                let (a, b) = (i + di, j + dj);
                if a < 0 || b < 0 || a >= nx || b >= ny {
                    continue;
                }
                let nk = (b * nx + a) as usize;
                if !out[nk] && self.piece[nk] == 0 {
                    out[nk] = true;
                    stack.push(nk as i64);
                }
            }
        }
        out
    }

    /// `true` when the disc of `radius` around `c` holds both copper and cells `outside`
    /// (from [`Fill::outside`]; the raster's surroundings count as outside): the pour's
    /// outer edge passes within `radius` of `c`.
    pub fn edge_near(&self, outside: &[bool], c: Point, radius: Coord) -> bool {
        let (mut copper, mut out) = (false, false);
        let r = radius / CELL + 1;
        let (ci, cj) = ((c.x - self.origin.x).div_euclid(CELL), (c.y - self.origin.y).div_euclid(CELL));
        for j in cj - r..=cj + r {
            for i in ci - r..=ci + r {
                let q = Point::new(self.origin.x + i * CELL + CELL / 2, self.origin.y + j * CELL + CELL / 2);
                if q.dist2(c) > (radius as i128) * (radius as i128) {
                    continue;
                }
                if i < 0 || j < 0 || i >= self.nx || j >= self.ny {
                    out = true;
                    continue;
                }
                let k = (j * self.nx + i) as usize;
                if self.piece[k] != 0 {
                    copper = true;
                } else if outside[k] {
                    out = true;
                }
            }
        }
        copper && out
    }

    /// The piece under `p`, if there is copper there.
    pub fn piece_at(&self, p: Point) -> Option<u32> {
        let (i, j) = ((p.x - self.origin.x).div_euclid(CELL), (p.y - self.origin.y).div_euclid(CELL));
        if i < 0 || j < 0 || i >= self.nx || j >= self.ny {
            return None;
        }
        Some(self.piece[(j * self.nx + i) as usize]).filter(|&k| k != 0)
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
    }
}
