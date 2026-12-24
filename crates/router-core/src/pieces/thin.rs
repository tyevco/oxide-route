//! Where the EDA tool's refill leaves a pour thinner than asked: slivers and necks.
//!
//! `PourSliver` measures the raster of [`crate::fill`]; [`refilled`] measures the pour the tool
//! leaves (the zone's minimum width, thermal reliefs, zones that fill first, no islands), and
//! says which cells a rule area without pours has to cover to be rid of each place.

use std::collections::{BTreeMap, BTreeSet, HashSet, VecDeque};

use super::*;

/// Side of a cell of a [`Refilled`] pour (nm): half [`CELL`], as 0.25 mm of copper, which zones
/// often keep, and the 0.4 mm a pour should have are less than a cell of that apart on a side.
pub const REFILL_CELL: Coord = 50_000;

/// How far (nm) the copper no 0.4 mm disc reaches goes on into a corner of a wide part.
const RIM: Coord = 150_000;

/// Smaller pieces (mm²) are no matter, as the board checker has it.
const SPECK_MM2: f64 = 0.05;

/// How much wider (nm) copper has to be to be surely wide enough.
const WARY: Coord = 50_000;

/// `n` cells in mm².
fn mm2_of(n: u32) -> f64 {
    f64::from(n) * (REFILL_CELL as f64 / 1e6).powi(2)
}

/// A piece of a zone's pour narrower than asked somewhere.
#[derive(Clone, Debug)]
pub struct ThinPour {
    pub zone: ZoneId,
    pub net: NetId,
    pub layer: LayerId,
    /// The piece's area (mm², of the centres of its narrowest copper).
    pub area: f64,
    /// Parts at least as wide as asked (0: narrower everywhere).
    pub parts: usize,
    /// The necks between two parts, or the whole piece where it has none.
    pub necks: Vec<Neck>,
}

/// One neck between two parts of a pour (or a piece that is thin all over).
#[derive(Clone, Debug)]
pub struct Neck {
    /// Cells across the neck, half way between the parts: without them the parts are apart.
    pub across: Vec<Point>,
    /// All the thin cells of the neck (`across` where it is too short to have any).
    pub along: Vec<Point>,
    /// The smaller of the two parts (mm²).
    pub part: f64,
    /// Whether copper of the net joins both parts, so current may flow through the neck.
    pub carries: bool,
}

/// A zone's pour as the EDA tool refills it, more closely than [`PourPieces`] has it: zones that
/// fill first take what they pour, not their outlines.
#[derive(Clone, Debug)]
pub struct Refilled {
    pub zone: ZoneId,
    pub net: NetId,
    pub layer: LayerId,
    /// Area (mm²) of the pieces the net's copper joins (the refill drops the others).
    pub total: f64,
    /// Its pieces narrower than asked somewhere.
    pub thin: Vec<ThinPour>,
    /// Pieces the tool may find narrower than asked: the same with [`WARY`] more asked, as a
    /// width near the limit falls either way by the outlines it rounds.
    pub nearly: usize,
    origin: Point,
    nx: i64,
    /// Per cell: its piece (0: no copper, or a piece that is dropped).
    piece: Vec<u32>,
    /// Half the zone's minimum width, which its copper reaches past its cells.
    half: Coord,
}

impl Refilled {
    /// The piece at `p`, or within a cell of it.
    pub fn piece_at(&self, p: Point) -> Option<u32> {
        let (i, j) = ((p.x - self.origin.x).div_euclid(REFILL_CELL), (p.y - self.origin.y).div_euclid(REFILL_CELL));
        let near = [(0, 0), (1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (-1, 1), (1, -1), (-1, -1)];
        let near = near.into_iter().map(|(a, b)| (i + a, j + b)).filter(|&(i, j)| i >= 0 && j >= 0 && i < self.nx);
        near.filter_map(|(i, j)| self.piece.get((j * self.nx + i) as usize).copied()).find(|&k| k != 0)
    }

    /// How many of its pieces have `least` mm² or more.
    pub fn larger(&self, least: f64) -> usize {
        let mut size = BTreeMap::new();
        for &k in self.piece.iter().filter(|&&k| k != 0) {
            *size.entry(k).or_insert(0u32) += 1;
        }
        size.into_values().filter(|&n| mm2_of(n) >= least).count()
    }

    /// Takes the cells of `open` this pour leaves no room for, `d` its clearance and what `open`
    /// allows its own copper.
    fn take(&self, open: &mut FillMask, d: Coord) {
        let (nx, ny) = (self.nx, self.piece.len() as i64 / self.nx);
        let there =
            |i: i64, j: i64| (0..nx).contains(&i) && (0..ny).contains(&j) && self.piece[(j * nx + i) as usize] != 0;
        let (cells, w, origin) = open.raster();
        let (w, h) = (w as i64, cells.len() as i64 / w as i64);
        let mut taken = vec![false; cells.len()];
        // Copper goes on from its last cell to somewhere short of the next.
        let far = d + self.half + REFILL_CELL / 2;
        for (j, i) in (0..ny).flat_map(|j| (0..nx).map(move |i| (j, i))).filter(|&(j, i)| there(i, j)) {
            let rim = !(there(i + 1, j) && there(i - 1, j) && there(i, j + 1) && there(i, j - 1));
            let r = if rim { far } else { REFILL_CELL };
            let c = self.origin + Point::new(i * REFILL_CELL, j * REFILL_CELL);
            let (ci, cj) = ((c.x - origin.x).div_euclid(REFILL_CELL), (c.y - origin.y).div_euclid(REFILL_CELL));
            let n = r / REFILL_CELL + 1;
            for b in (cj - n).max(0)..=(cj + n).min(h - 1) {
                for a in (ci - n).max(0)..=(ci + n).min(w - 1) {
                    if (origin + Point::new(a * REFILL_CELL, b * REFILL_CELL) - c).norm2() < (r as i128).pow(2) {
                        taken[(b * w + a) as usize] = true;
                    }
                }
            }
        }
        open.keep_cells(|k| !taken[k]);
    }
}

/// Every zone of `board` (or those on `layer`) as the EDA tool refills it, with its pieces
/// narrower than `width` somewhere.
pub fn refilled(board: &Board, width: Coord, layer: Option<LayerId>) -> Vec<Refilled> {
    let areas = board.copper_areas();
    let thermal = crate::drc::thermal_pads(board);
    let mut left: Vec<(usize, ZoneId)> = areas
        .iter()
        .enumerate()
        .filter(|(_, a)| layer.is_none_or(|l| a.layer == l))
        .filter_map(|(k, a)| Some((k, a.zone?)))
        .collect();
    let mut out: Vec<Refilled> = Vec::new();
    // The zones no other left fills before, together; then those they were in the way of.
    while !left.is_empty() {
        let waits = |z: ZoneId| left.iter().any(|&(_, o)| fills_first(board.zone(o), board.zone(z)));
        let (wait, ready): (Vec<_>, Vec<_>) = left.iter().copied().partition(|&(_, z)| waits(z));
        let done = crate::memo::par_map(&ready, |&(k, zone)| {
            let area = &areas[k];
            let z = board.zone(zone);
            let mask = |least: Coord, slack: Coord| {
                let mine = thermal.iter().filter(|t| t.area == k);
                let ground = Ground::of(board, zone, (k, area), mine, (least, slack, REFILL_CELL), false);
                let mut taken = vec![false; ground.open.raster().0.len()];
                for it in board.query_rect(area.layer, ground.open.reach(board, area)) {
                    ground.mark(board, it, |c| taken[c] = true);
                }
                let mut open = ground.open.clone();
                open.keep_cells(|c| !taken[c]);
                let half =
                    z.min_thickness.unwrap_or(0).max(board.rules.limits.min_trace_width).max(least) / 2 - slack / 2;
                for o in out.iter().filter(|o| fills_first(board.zone(o.zone), z)) {
                    let d = board.area_clearance(area).max(board.zone(o.zone).clearance.unwrap_or(0));
                    o.take(&mut open, d + half);
                }
                (ground, open, half)
            };
            let (ground, open, half) = mask(0, REFILL_CELL / 2);
            let (_, wide, _) = mask(width, REFILL_CELL * 7 / 10);
            let (_, sure, _) = mask(width + WARY, 0);
            refill_of(board, &ground, [open, wide, sure], half)
        });
        out.extend(done);
        left = wait;
    }
    out
}

/// The pour of `ground` where its copper has room (`open`), `wide` the cells with room for copper
/// as wide as asked, `sure` for some more.
fn refill_of(board: &Board, ground: &Ground, [open, wide, sure]: [FillMask; 3], half: Coord) -> Refilled {
    let area = &ground.area;
    let (_, nx, origin) = open.raster();
    let nx = nx as i64;
    let at = |k: usize| {
        let (i, j) = (k as i64 % nx, k as i64 / nx);
        Point::new(origin.x + i * REFILL_CELL + REFILL_CELL / 2, origin.y + j * REFILL_CELL + REFILL_CELL / 2)
    };
    let fill = Fill::label(open);
    let piece = fill.piece_cells();
    let ny = piece.len() as i64 / nx;
    // Cells beside one: those across an edge, or those across a corner too.
    let step = |k: usize, by: &'static [(i64, i64)]| {
        let (i, j) = (k as i64 % nx, k as i64 / nx);
        let on = by.iter().map(move |&(a, b)| (i + a, j + b));
        on.filter(move |&(i, j)| (0..nx).contains(&i) && (0..ny).contains(&j)).map(move |(i, j)| (j * nx + i) as usize)
    };
    const EDGES: &[(i64, i64)] = &[(1, 0), (-1, 0), (0, 1), (0, -1)];
    const ROUND: &[(i64, i64)] = &[(1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (-1, 1), (1, -1), (-1, -1)];
    // Pieces the net's copper joins.
    let net = area.net;
    let vias = board.vias().filter(|(_, v)| v.net == net && v.layers.contains(area.layer)).map(|x| x.1.position);
    let tracks = board.tracks().filter(|(_, t)| t.net == net && t.layer == area.layer);
    let ends = tracks.flat_map(|(_, t)| [t.seg.a, t.seg.b]);
    let spokes = ground.spokes.iter().flat_map(|(_, s)| s.iter().copied());
    let joints: Vec<Point> = ground.pads.iter().copied().chain(vias).chain(ends).chain(spokes).collect();
    let mut held = vec![false; fill.pieces() + 1];
    for &p in &joints {
        if let Some(k) = fill.piece_near(p, REFILL_CELL) {
            held[k as usize] = true;
        }
    }
    // The parts wide enough, by the piece each is of.
    let parts = Fill::label(wide);
    let mut part: Vec<u32> = parts.piece_cells().to_vec();
    let mut of_piece: BTreeMap<u32, BTreeSet<u32>> = BTreeMap::new();
    for (&q, &p) in part.iter().zip(piece).filter(|(q, p)| **q != 0 && **p != 0) {
        of_piece.entry(p).or_default().insert(q);
    }
    let size = |q: u32| mm2_of(parts.size(q) as u32);
    let sure = Fill::label(sure);
    let mut sure_of: BTreeSet<(u32, u32)> = BTreeSet::new();
    sure_of.extend(sure.piece_cells().iter().zip(piece).filter(|(q, p)| **q != 0 && **p != 0).map(|(&q, &p)| (p, q)));
    let whole = |id: u32| sure_of.range((id, 0)..=(id, u32::MAX)).count() == 1;
    let nearly = (1..=fill.pieces() as u32).filter(|&id| held[id as usize] && !whole(id) && fill.size(id) > 4).count();
    // Every other cell goes to the part nearest along the pour; `rim`: how far that is.
    let mut rim = vec![0u32; part.len()];
    let mut queue: VecDeque<usize> = (0..part.len()).filter(|&k| part[k] != 0).collect();
    while let Some(k) = queue.pop_front() {
        for n in step(k, EDGES) {
            if part[n] == 0 && piece[n] != 0 && piece[n] == piece[k] {
                part[n] = part[k];
                rim[n] = rim[k] + 1;
                queue.push_back(n);
            }
        }
    }
    let mut joined = vec![false; parts.pieces() + 1];
    for &p in &joints {
        let (i, j) = ((p.x - origin.x).div_euclid(REFILL_CELL), (p.y - origin.y).div_euclid(REFILL_CELL));
        if (0..nx).contains(&i) && (0..ny).contains(&j) {
            let k = (j * nx + i) as usize;
            step(k, ROUND).chain([k]).for_each(|n| joined[part[n] as usize] = true);
        }
    }
    // Necks: cells where two parts' ground meets, in connected runs per pair of parts.
    let mut meet: BTreeMap<usize, (u32, u32)> = BTreeMap::new();
    for k in (0..part.len()).filter(|&k| part[k] != 0) {
        if let Some(o) = step(k, EDGES).map(|n| part[n]).filter(|&o| o != 0 && o != part[k]).min() {
            meet.insert(k, (part[k].min(o), part[k].max(o)));
        }
    }
    let mut necks: BTreeMap<u32, Vec<Neck>> = BTreeMap::new();
    let mut done = BTreeSet::new();
    for (&k, &pair) in &meet {
        if !done.insert(k) {
            continue;
        }
        let mut run = vec![k];
        let mut n = 0;
        while n < run.len() {
            for o in step(run[n], ROUND) {
                if meet.get(&o) == Some(&pair) && done.insert(o) {
                    run.push(o);
                }
            }
            n += 1;
        }
        // The thin cells on from them: farther from the parts than their rounded rims.
        let mut along = run.clone();
        let mut got: HashSet<usize> = run.iter().copied().collect();
        let mut n = 0;
        while n < along.len() {
            for o in step(along[n], EDGES) {
                if i64::from(rim[o]) * REFILL_CELL > RIM && piece[o] == piece[k] && got.insert(o) {
                    along.push(o);
                }
            }
            n += 1;
        }
        necks.entry(piece[k]).or_default().push(Neck {
            across: run.into_iter().map(at).collect(),
            along: along.into_iter().map(at).collect(),
            part: size(pair.0).min(size(pair.1)),
            carries: joined[pair.0 as usize] && joined[pair.1 as usize],
        });
    }
    // Whether the copper round the centres `all` is more than a speck.
    let more = |all: &[Point]| {
        let n = half / REFILL_CELL + 1;
        let disc: Vec<(i64, i64)> = (-n..=n)
            .flat_map(|j| (-n..=n).map(move |i| (i, j)))
            .filter(|&(i, j)| (i * i + j * j) * REFILL_CELL * REFILL_CELL <= half * half)
            .collect();
        let mut on: HashSet<(i64, i64)> = HashSet::new();
        all.iter().any(|p| {
            on.extend(disc.iter().map(|&(i, j)| (p.x + i * REFILL_CELL, p.y + j * REFILL_CELL)));
            mm2_of(on.len() as u32) >= SPECK_MM2
        })
    };
    let mut thin = Vec::new();
    for id in (1..=fill.pieces() as u32).filter(|&id| held[id as usize]) {
        let count = of_piece.get(&id).map_or(0, BTreeSet::len);
        let area_mm2 = mm2_of(fill.size(id) as u32);
        let necks = match count {
            1 => continue,
            0 => {
                let all = fill.cells_of(id);
                if !more(&all) {
                    continue;
                }
                vec![Neck { across: all.clone(), along: all, part: area_mm2, carries: false }]
            }
            _ => necks.remove(&id).unwrap_or_default(),
        };
        thin.push(ThinPour { zone: ground.zone, net, layer: area.layer, area: area_mm2, parts: count, necks });
    }
    let piece: Vec<u32> = piece.iter().map(|&k| if held[k as usize] { k } else { 0 }).collect();
    let total = mm2_of(piece.iter().filter(|&&k| k != 0).count() as u32);
    Refilled { zone: ground.zone, net, layer: area.layer, total, thin, nearly, origin, nx, piece, half }
}
