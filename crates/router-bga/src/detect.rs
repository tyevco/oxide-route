//! Area-array (BGA) detection and ball classification.
//!
//! Detection runs per component in footprint-local coordinates:
//!
//! 1. **Pitch.** For every surface pad, the nearest neighbour in the same row (|Δy| small)
//!    and in the same column (|Δx| small) is found; the most common Δx / Δy are the column /
//!    row pitches. They are estimated independently, so dual-pitch grids work.
//! 2. **Lattice snap.** Pads are snapped to the lattice; pads more than 15 % of a pitch off
//!    it are reported and ignored. The populated cells' bounding box gives rows × cols.
//! 3. **Acceptance.** ≥ 4 × 4 cells, ≥ 12 balls, pitch ≤ the limit (1.27 mm) and at least
//!    30 % of the box populated. Sparse pin fields are rejected with a reason.
//! 4. **Topology.** Missing cells are flood-filled from outside the box: unreachable empty
//!    cells form interior holes (depopulated centres); empty corner cells are missing
//!    corners. Ring = distance to the box edge (ring 0 = perimeter). The escape side is
//!    that nearest edge (pinwheel tie-break on the diagonals — for square grids exactly the
//!    triangular quadrants), mapped through the placement transform to the board compass.
//! 5. **Names.** JEDEC ball names (`A1`, `AB12`, letters without I O Q S X Z) are compared
//!    with geometric positions under the best of the eight grid symmetries; balls whose
//!    name disagrees with their position are reported.

use std::collections::HashMap;

use router_core::board::{NetKind, Side as MountSide};
use router_core::fixtures::jedec_row_name;
use router_core::geom::{Point, Transform};
use router_core::ids::{ComponentId, NetId, PadId};
use router_core::units::Coord;
use router_core::{Board, LayerId};

/// Detection parameters.
#[derive(Clone, Debug, PartialEq)]
pub struct DetectOptions {
    /// Largest pitch treated as an area array.
    pub max_pitch: Coord,
    /// Minimum rows and columns.
    pub min_dim: usize,
    /// Minimum populated balls.
    pub min_balls: usize,
    /// Minimum populated fraction of the bounding grid.
    pub min_fill: f64,
    /// Extra nets to treat as power (e.g. `constraints.toml` power nets).
    pub power_nets: Vec<NetId>,
    /// Restrict detection to these components (all when `None`).
    pub components: Option<Vec<ComponentId>>,
}

impl Default for DetectOptions {
    fn default() -> Self {
        DetectOptions {
            max_pitch: 1_270_000,
            min_dim: 4,
            min_balls: 12,
            min_fill: 0.3,
            power_nets: Vec::new(),
            components: None,
        }
    }
}

/// Board compass direction a ball escapes towards.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum Side {
    /// +y.
    North,
    /// +x.
    East,
    /// −y.
    South,
    /// −x.
    West,
}

impl Side {
    /// All sides.
    pub const ALL: [Side; 4] = [Side::North, Side::East, Side::South, Side::West];

    /// Unit vector (board frame).
    pub fn vector(self) -> (i64, i64) {
        match self {
            Side::North => (0, 1),
            Side::East => (1, 0),
            Side::South => (0, -1),
            Side::West => (-1, 0),
        }
    }

    /// The side a vector points to (dominant axis; ties go to the vertical axis).
    pub fn of_vector(v: Point) -> Side {
        if v.y.abs() >= v.x.abs() {
            if v.y >= 0 { Side::North } else { Side::South }
        } else if v.x >= 0 {
            Side::East
        } else {
            Side::West
        }
    }

    /// One-letter label.
    pub fn letter(self) -> char {
        match self {
            Side::North => 'N',
            Side::East => 'E',
            Side::South => 'S',
            Side::West => 'W',
        }
    }
}

/// Electrical role of a ball.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum BallRole {
    /// Ground net.
    Ground,
    /// Supply net.
    Power,
    /// No net, or a net with no other pad (nothing to escape to).
    NoConnect,
    /// Signal.
    Signal,
}

/// A grid corner in the footprint-local frame (row 0 is the top, +y).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Corner {
    /// Row 0, column 0.
    TopLeft,
    /// Row 0, last column.
    TopRight,
    /// Last row, column 0.
    BottomLeft,
    /// Last row, last column.
    BottomRight,
}

/// Inclusive cell rectangle `rows r0..=r1`, `cols c0..=c1`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct CellRect {
    /// First row.
    pub r0: usize,
    /// First column.
    pub c0: usize,
    /// Last row.
    pub r1: usize,
    /// Last column.
    pub c1: usize,
}

/// One ball of a detected array.
#[derive(Clone, Debug, PartialEq)]
pub struct Ball {
    /// Pad.
    pub pad: PadId,
    /// Pin name.
    pub name: String,
    /// Row (0 = top in the footprint frame).
    pub row: usize,
    /// Column (0 = left in the footprint frame).
    pub col: usize,
    /// Concentric ring (0 = perimeter).
    pub ring: usize,
    /// Escape direction on the board.
    pub side: Side,
    /// Electrical role.
    pub role: BallRole,
    /// Net.
    pub net: Option<NetId>,
    /// Board position.
    pub position: Point,
}

/// A ball whose JEDEC name disagrees with its grid position.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct NameMismatch {
    /// Pad.
    pub pad: PadId,
    /// Its name.
    pub name: String,
    /// The name its position implies.
    pub expected: String,
}

/// Result of the JEDEC naming check.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct NamingCheck {
    /// Balls whose name matches their position.
    pub matched: usize,
    /// Balls whose name does not.
    pub mismatches: Vec<NameMismatch>,
}

/// A detected area array.
#[derive(Clone, Debug, PartialEq)]
pub struct BgaArray {
    /// Component.
    pub component: ComponentId,
    /// Reference designator.
    pub refdes: String,
    /// Grid rows.
    pub rows: usize,
    /// Grid columns.
    pub cols: usize,
    /// Column pitch (local x).
    pub pitch_x: Coord,
    /// Row pitch (local y).
    pub pitch_y: Coord,
    /// Footprint-local position of cell (0, 0).
    pub origin: Point,
    /// Footprint → board transform.
    pub transform: Transform,
    /// Populated balls, row-major.
    pub balls: Vec<Ball>,
    /// Empty cells of the grid, row-major.
    pub missing: Vec<(usize, usize)>,
    /// Interior empty regions (depopulated centres), as bounding rectangles.
    pub holes: Vec<CellRect>,
    /// Empty corner cells.
    pub missing_corners: Vec<Corner>,
    /// Layer carrying the balls.
    pub surface: LayerId,
    /// Smallest ball land dimension.
    pub ball_size: Coord,
    /// Pads more than 15 % of a pitch off the lattice (ignored).
    pub off_grid: Vec<PadId>,
    /// JEDEC naming check, when the names follow JEDEC.
    pub naming: Option<NamingCheck>,
}

impl BgaArray {
    /// Footprint-local position of a half-pitch lattice point (`i`, `j` in half pitches,
    /// cell centres at even values; `j` grows downwards like rows).
    pub fn local_lattice(&self, i: i64, j: i64) -> Point {
        Point::new(
            self.origin.x + (i as i128 * self.pitch_x as i128 / 2) as Coord,
            self.origin.y - (j as i128 * self.pitch_y as i128 / 2) as Coord,
        )
    }

    /// Board position of a half-pitch lattice point.
    pub fn lattice(&self, i: i64, j: i64) -> Point {
        self.transform.apply(self.local_lattice(i, j))
    }

    /// Ball at a cell.
    pub fn ball_at(&self, row: usize, col: usize) -> Option<&Ball> {
        self.balls.binary_search_by_key(&(row, col), |b| (b.row, b.col)).ok().map(|i| &self.balls[i])
    }

    /// Board direction of increasing lattice `i` / `j` as escape sides.
    pub fn axis_sides(&self) -> (Side, Side) {
        let o = self.transform.apply_vector(Point::new(1_000, 0));
        let d = self.transform.apply_vector(Point::new(0, -1_000));
        (Side::of_vector(o), Side::of_vector(d))
    }

    /// `true` when the grid is axis-aligned on the board (rotation a multiple of 90°).
    pub fn axis_aligned(&self) -> bool {
        self.transform.rotation_mdeg % 90_000 == 0
    }

    /// Number of balls per ring.
    pub fn ring_histogram(&self) -> Vec<usize> {
        let mut h = Vec::new();
        for b in &self.balls {
            if h.len() <= b.ring {
                h.resize(b.ring + 1, 0);
            }
            h[b.ring] += 1;
        }
        h
    }
}

/// A component with enough pads to be considered but not accepted as an array.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Rejection {
    /// Component.
    pub component: ComponentId,
    /// Reference designator.
    pub refdes: String,
    /// Why.
    pub reason: String,
}

/// Detection result.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Detection {
    /// Accepted arrays, in component order.
    pub arrays: Vec<BgaArray>,
    /// Candidates that were rejected.
    pub rejected: Vec<Rejection>,
}

fn div_round(n: i128, d: i128) -> i128 {
    let q = n / d;
    let r = n % d;
    if 2 * r.abs() >= d.abs() { q + n.signum() * d.signum() } else { q }
}

/// Most common value (ties → smallest).
fn mode(values: &[Coord]) -> Option<Coord> {
    let mut counts: HashMap<Coord, usize> = HashMap::new();
    for &v in values {
        *counts.entry(v).or_default() += 1;
    }
    counts.into_iter().max_by(|a, b| a.1.cmp(&b.1).then(b.0.cmp(&a.0))).map(|(v, _)| v)
}

/// Estimates the pitch along one axis: for each point, the nearest neighbour whose
/// cross-axis offset is within `tol`.
fn axis_pitch(pts: &[Point], tol: Coord, along_x: bool) -> Option<Coord> {
    let mut cands = Vec::new();
    for (i, p) in pts.iter().enumerate() {
        let mut best: Option<Coord> = None;
        for (j, q) in pts.iter().enumerate() {
            if i == j {
                continue;
            }
            let (d, cross) = if along_x { (q.x - p.x, q.y - p.y) } else { (q.y - p.y, q.x - p.x) };
            if d > 0 && cross.abs() <= tol && best.is_none_or(|b| d < b) {
                best = Some(d);
            }
        }
        cands.extend(best);
    }
    // Bin to 0.1 µm so nanometre noise does not split the histogram.
    let binned: Vec<Coord> = cands.iter().map(|&d| div_round(d as i128, 100) as Coord * 100).collect();
    mode(&binned)
}

/// Snaps coordinates to a lattice of spacing `pitch`: returns (index, residual) per value,
/// with indices shifted so the minimum is 0.
fn snap(values: &[Coord], pitch: Coord) -> Vec<(i64, Coord)> {
    let mut sorted = values.to_vec();
    sorted.sort_unstable();
    let reference = sorted[sorted.len() / 2];
    let raw = |r: Coord| -> Vec<(i64, Coord)> {
        values
            .iter()
            .map(|&v| {
                let k = div_round((v - r) as i128, pitch as i128) as i64;
                (k, v - r - k * pitch)
            })
            .collect()
    };
    // Centre the reference on the median residual so a single outlier cannot bias it.
    let mut res: Vec<Coord> = raw(reference).iter().map(|&(_, e)| e).collect();
    res.sort_unstable();
    let snapped = raw(reference + res[res.len() / 2]);
    let min = snapped.iter().map(|&(k, _)| k).min().unwrap_or(0);
    snapped.into_iter().map(|(k, e)| (k - min, e)).collect()
}

/// Decodes a JEDEC ball name (`A1`, `AB12`) into 0-based (row, col).
pub fn parse_jedec(name: &str) -> Option<(usize, usize)> {
    const LETTERS: &[u8] = router_core::fixtures::JEDEC_ROW_LETTERS;
    let split = name.find(|c: char| c.is_ascii_digit())?;
    let (letters, digits) = name.split_at(split);
    if letters.is_empty() || letters.len() > 2 || !digits.bytes().all(|b| b.is_ascii_digit()) {
        return None;
    }
    let mut acc = 0usize;
    for b in letters.bytes() {
        let pos = LETTERS.iter().position(|&l| l == b)?;
        acc = acc.checked_mul(LETTERS.len())?.checked_add(pos + 1)?;
    }
    let col: usize = digits.parse().ok()?;
    (col >= 1).then(|| (acc - 1, col - 1))
}

/// Escape quadrant in the local frame, as a local unit vector: the nearest grid edge (the
/// same distance that defines the ring), with pinwheel tie-breaking on the diagonals. For
/// square grids this is exactly the triangular partition by the box diagonals; for
/// rectangular grids it keeps every perimeter ball facing its own edge.
fn local_quadrant(row: usize, col: usize, rows: usize, cols: usize) -> Point {
    let dx = 2 * col as i64 - (cols as i64 - 1);
    let dy = (rows as i64 - 1) - 2 * row as i64;
    let dv = row.min(rows - 1 - row);
    let dh = col.min(cols - 1 - col);
    let (north, east, south, west) = (Point::new(0, 1), Point::new(1, 0), Point::new(0, -1), Point::new(-1, 0));
    match dv.cmp(&dh) {
        std::cmp::Ordering::Less => {
            if dy >= 0 {
                north
            } else {
                south
            }
        }
        std::cmp::Ordering::Greater => {
            if dx >= 0 {
                east
            } else {
                west
            }
        }
        std::cmp::Ordering::Equal => match (dx >= 0, dy >= 0) {
            (true, true) => north,
            (false, true) => west,
            (false, false) => south,
            (true, false) => east,
        },
    }
}

fn classify(board: &Board, net: Option<NetId>, power: &[NetId]) -> BallRole {
    let Some(n) = net else { return BallRole::NoConnect };
    let info = board.net(n);
    match info.kind {
        NetKind::Ground => BallRole::Ground,
        NetKind::Power => BallRole::Power,
        _ if power.contains(&n) => BallRole::Power,
        _ if info.pads.len() < 2 => BallRole::NoConnect,
        _ => BallRole::Signal,
    }
}

/// One of the eight symmetries of a `rows × cols` grid: `(row, col, last_row, last_col)`.
type GridMap = fn(i64, i64, i64, i64) -> (i64, i64);

/// JEDEC name check under the best grid symmetry.
fn naming_check(balls: &[Ball], rows: usize, cols: usize) -> Option<NamingCheck> {
    let parsed: Vec<Option<(usize, usize)>> = balls.iter().map(|b| parse_jedec(&b.name)).collect();
    let ok = parsed.iter().filter(|p| p.is_some()).count();
    if balls.is_empty() || ok * 5 < balls.len() * 4 {
        return None;
    }
    let (r, c) = (rows as i64 - 1, cols as i64 - 1);
    let maps: [GridMap; 8] = [
        |y, x, _, _| (y, x),
        |y, x, _, c| (y, c - x),
        |y, x, r, _| (r - y, x),
        |y, x, r, c| (r - y, c - x),
        |y, x, _, _| (x, y),
        |y, x, _, c| (c - x, y),
        |y, x, r, _| (x, r - y),
        |y, x, r, c| (c - x, r - y),
    ];
    let mut best: Option<(usize, usize, (i64, i64))> = None;
    for (mi, m) in maps.iter().enumerate() {
        let mut offsets: HashMap<(i64, i64), usize> = HashMap::new();
        for (b, p) in balls.iter().zip(&parsed) {
            if let Some((nr, nc)) = p {
                let (gr, gc) = m(b.row as i64, b.col as i64, r, c);
                *offsets.entry((*nr as i64 - gr, *nc as i64 - gc)).or_default() += 1;
            }
        }
        let (off, n) = offsets.into_iter().max_by(|a, b| a.1.cmp(&b.1).then(b.0.cmp(&a.0)))?;
        if best.is_none_or(|(bn, _, _)| n > bn) {
            best = Some((n, mi, off));
        }
    }
    let (matched, mi, (dr, dc)) = best?;
    if matched * 2 < ok {
        return None;
    }
    let mut mismatches = Vec::new();
    for (b, p) in balls.iter().zip(&parsed) {
        let Some((nr, nc)) = p else { continue };
        let (gr, gc) = maps[mi](b.row as i64, b.col as i64, r, c);
        let (er, ec) = (gr + dr, gc + dc);
        if (*nr as i64, *nc as i64) != (er, ec) && er >= 0 && ec >= 0 {
            mismatches.push(NameMismatch {
                pad: b.pad,
                name: b.name.clone(),
                expected: format!("{}{}", jedec_row_name(er as usize), ec + 1),
            });
        }
    }
    Some(NamingCheck { matched, mismatches })
}

/// A surface pad that may be a ball: its id, footprint-local offset and smaller side.
type Candidate = (PadId, Point, Coord);

/// The component's SMD pads on its busiest surface layer (ties: the lower layer id),
/// with their footprint-local offsets (pads are created in footprint pin order).
fn surface_pads(board: &Board, cid: ComponentId) -> Option<(LayerId, Vec<Candidate>)> {
    let comp = board.component(cid);
    let fp = board.footprint(comp.footprint);
    let mut layer_count: HashMap<LayerId, usize> = HashMap::new();
    for &pid in &comp.pads {
        let pad = board.pad(pid);
        if pad.is_smd() {
            if let Some(l) = pad.layers.first() {
                *layer_count.entry(l).or_default() += 1;
            }
        }
    }
    let (&surface, _) = layer_count.iter().max_by(|a, b| a.1.cmp(b.1).then(b.0.cmp(a.0)))?;
    let mut cand: Vec<Candidate> = Vec::new();
    for (k, &pid) in comp.pads.iter().enumerate() {
        let pad = board.pad(pid);
        if !pad.is_smd() || pad.layers.first() != Some(surface) {
            continue;
        }
        let size = pad.shape_on(surface).map_or(0, |s| {
            let b = s.bbox();
            b.width().min(b.height())
        });
        cand.push((pid, fp.pins[k].offset, size));
    }
    Some((surface, cand))
}

/// The ball grid the candidates were fitted to: pitches, smallest ball, the occupied
/// cells (absolute row, column → candidate index), their bounds, and the pads off it.
struct GridFit {
    pitch_x: Coord,
    pitch_y: Coord,
    ball_size: Coord,
    cells: HashMap<(usize, usize), usize>,
    rmin: usize,
    cmin: usize,
    rows: usize,
    cols: usize,
    off_grid: Vec<PadId>,
}

/// Fits the candidates' offsets to a rectangular grid and checks it is an area array
/// (`opts`: pitch, size, ball count and fill); the error says why not.
fn fit_grid(cand: &[Candidate], pts: &[Point], opts: &DetectOptions) -> Result<GridFit, String> {
    let ball_size = cand.iter().map(|c| c.2).filter(|&s| s > 0).min().unwrap_or(0);
    let tol = (ball_size / 4).max(1_000);
    let (Some(px), Some(py)) = (axis_pitch(pts, tol, true), axis_pitch(pts, tol, false)) else {
        return Err("pads do not form rows and columns".into());
    };
    if px.max(py) > opts.max_pitch {
        return Err(format!(
            "pitch {:.3} × {:.3} mm exceeds the {:.3} mm area-array limit",
            px as f64 / 1e6,
            py as f64 / 1e6,
            opts.max_pitch as f64 / 1e6
        ));
    }
    let xs = snap(&pts.iter().map(|p| p.x).collect::<Vec<_>>(), px);
    // Rows grow downwards (−y).
    let ys = snap(&pts.iter().map(|p| -p.y).collect::<Vec<_>>(), py);
    let mut cells: HashMap<(usize, usize), usize> = HashMap::new();
    let mut off_grid = Vec::new();
    for (k, ((cx, ex), (ry, ey))) in xs.iter().zip(&ys).enumerate() {
        if ex.abs() * 100 > px * 15 || ey.abs() * 100 > py * 15 {
            off_grid.push(cand[k].0);
            continue;
        }
        if cells.insert((*ry as usize, *cx as usize), k).is_some() {
            off_grid.push(cand[k].0);
        }
    }
    if off_grid.len() * 10 > cand.len() {
        return Err(format!("{} of {} pads are off the {} nm lattice", off_grid.len(), cand.len(), px));
    }
    let (rmin, rmax) = (cells.keys().map(|k| k.0).min().unwrap_or(0), cells.keys().map(|k| k.0).max().unwrap_or(0));
    let (cmin, cmax) = (cells.keys().map(|k| k.1).min().unwrap_or(0), cells.keys().map(|k| k.1).max().unwrap_or(0));
    let (rows, cols) = (rmax - rmin + 1, cmax - cmin + 1);
    let fill = cells.len() as f64 / (rows * cols) as f64;
    if rows < opts.min_dim || cols < opts.min_dim {
        return Err(format!("{rows} × {cols} grid is smaller than {0} × {0}", opts.min_dim));
    }
    if cells.len() < opts.min_balls {
        return Err(format!("only {} balls on the grid", cells.len()));
    }
    if fill < opts.min_fill {
        return Err(format!(
            "{} balls on a {rows} × {cols} {:.2} mm grid ({:.0} % populated) is too sparse for an area array",
            cells.len(),
            px as f64 / 1e6,
            fill * 100.0
        ));
    }
    Ok(GridFit { pitch_x: px, pitch_y: py, ball_size, cells, rmin, cmin, rows, cols, off_grid })
}

/// The balls of the fitted grid, in row-major order: grid position, ring, escape side
/// (from the board placement) and role.
fn make_balls(board: &Board, cand: &[Candidate], g: &GridFit, transform: Transform, opts: &DetectOptions) -> Vec<Ball> {
    let (rows, cols) = (g.rows, g.cols);
    let mut balls: Vec<Ball> = g
        .cells
        .iter()
        .map(|(&(r, c), &k)| {
            let (row, col) = (r - g.rmin, c - g.cmin);
            let pad = board.pad(cand[k].0);
            let side = Side::of_vector(transform.apply_vector(local_quadrant(row, col, rows, cols) * 1_000));
            Ball {
                pad: cand[k].0,
                name: pad.pin.clone(),
                row,
                col,
                ring: row.min(col).min(rows - 1 - row).min(cols - 1 - col),
                side,
                role: classify(board, pad.net, &opts.power_nets),
                net: pad.net,
                position: pad.position,
            }
        })
        .collect();
    balls.sort_by_key(|b| (b.row, b.col));
    balls
}

/// The empty cells of a `rows` × `cols` array, its holes (runs of empty cells not
/// reachable from outside the array, as bounding rectangles) and its missing corners.
fn gaps(balls: &[Ball], rows: usize, cols: usize) -> (Vec<(usize, usize)>, Vec<CellRect>, Vec<Corner>) {
    let occupied = |r: usize, c: usize| balls.binary_search_by_key(&(r, c), |b| (b.row, b.col)).is_ok();
    let mut missing = Vec::new();
    for r in 0..rows {
        for c in 0..cols {
            if !occupied(r, c) {
                missing.push((r, c));
            }
        }
    }
    let outside = outside_cells(rows, cols, &occupied);
    let w = cols + 2;
    let mut seen = vec![false; rows * cols];
    let mut holes = Vec::new();
    for &(r, c) in &missing {
        if outside[(r + 1) * w + c + 1] || seen[r * cols + c] {
            continue;
        }
        let mut rect = CellRect { r0: r, c0: c, r1: r, c1: c };
        let mut stack = vec![(r, c)];
        while let Some((y, x)) = stack.pop() {
            if seen[y * cols + x] || occupied(y, x) || outside[(y + 1) * w + x + 1] {
                continue;
            }
            seen[y * cols + x] = true;
            rect = CellRect { r0: rect.r0.min(y), c0: rect.c0.min(x), r1: rect.r1.max(y), c1: rect.c1.max(x) };
            if y > 0 {
                stack.push((y - 1, x));
            }
            if y + 1 < rows {
                stack.push((y + 1, x));
            }
            if x > 0 {
                stack.push((y, x - 1));
            }
            if x + 1 < cols {
                stack.push((y, x + 1));
            }
        }
        holes.push(rect);
    }
    let missing_corners = [
        (Corner::TopLeft, 0, 0),
        (Corner::TopRight, 0, cols - 1),
        (Corner::BottomLeft, rows - 1, 0),
        (Corner::BottomRight, rows - 1, cols - 1),
    ]
    .into_iter()
    .filter(|&(_, r, c)| !occupied(r, c))
    .map(|(k, _, _)| k)
    .collect();
    (missing, holes, missing_corners)
}

/// Cells reachable from outside the array without crossing a ball, on the array padded
/// by one cell all round (`(rows + 2) × (cols + 2)`, row-major).
fn outside_cells(rows: usize, cols: usize, occupied: &dyn Fn(usize, usize) -> bool) -> Vec<bool> {
    let (h, w) = (rows + 2, cols + 2);
    let mut outside = vec![false; h * w];
    let mut stack = vec![(0usize, 0usize)];
    while let Some((r, c)) = stack.pop() {
        if outside[r * w + c] {
            continue;
        }
        let in_grid = (1..=rows).contains(&r) && (1..=cols).contains(&c);
        if in_grid && occupied(r - 1, c - 1) {
            continue;
        }
        outside[r * w + c] = true;
        if r > 0 {
            stack.push((r - 1, c));
        }
        if r + 1 < h {
            stack.push((r + 1, c));
        }
        if c > 0 {
            stack.push((r, c - 1));
        }
        if c + 1 < w {
            stack.push((r, c + 1));
        }
    }
    outside
}

/// One component as an area array: its surface pads fitted to a grid ([`fit_grid`]),
/// the balls ([`make_balls`]), the gaps ([`gaps`]) and the naming check. `Ok(None)`: too
/// few pads to be one; `Err`: why it is not one.
fn detect_component(board: &Board, cid: ComponentId, opts: &DetectOptions) -> Result<Option<BgaArray>, String> {
    let Some((surface, cand)) = surface_pads(board, cid) else {
        return Ok(None);
    };
    if cand.len() < opts.min_balls {
        return Ok(None);
    }
    if cand.len() > 5_000 {
        return Err(format!("{} pads is more than the 5000 the detector handles", cand.len()));
    }
    let pts: Vec<Point> = cand.iter().map(|c| c.1).collect();
    let g = fit_grid(&cand, &pts, opts)?;
    let (px, py, rows, cols) = (g.pitch_x, g.pitch_y, g.rows, g.cols);
    // Origin: local position of cell (0, 0).
    let (k0, &first) = g.cells.iter().min_by_key(|(k, _)| **k).map(|(k, v)| (*k, v)).expect("non-empty");
    let p0 = pts[first];
    let origin = Point::new(p0.x - (k0.1 - g.cmin) as Coord * px, p0.y + (k0.0 - g.rmin) as Coord * py);
    let comp = board.component(cid);
    let transform = comp.placement.transform();
    let balls = make_balls(board, &cand, &g, transform, opts);
    let (missing, holes, missing_corners) = gaps(&balls, rows, cols);
    let naming = naming_check(&balls, rows, cols);
    Ok(Some(BgaArray {
        component: cid,
        refdes: comp.refdes.clone(),
        rows,
        cols,
        pitch_x: px,
        pitch_y: py,
        origin,
        transform,
        balls,
        missing,
        holes,
        missing_corners,
        surface,
        ball_size: g.ball_size,
        off_grid: g.off_grid,
        naming,
    }))
}

/// Detects area arrays on the board.
pub fn detect_bgas(board: &Board, opts: &DetectOptions) -> Detection {
    let mut out = Detection::default();
    for (cid, comp) in board.components() {
        if opts.components.as_ref().is_some_and(|only| !only.contains(&cid)) {
            continue;
        }
        match detect_component(board, cid, opts) {
            Ok(Some(a)) => out.arrays.push(a),
            Ok(None) => {}
            Err(reason) => out.rejected.push(Rejection { component: cid, refdes: comp.refdes.clone(), reason }),
        }
    }
    out
}

/// Side of the board the component is mounted on, as seen by the escape engine.
pub fn mount_side(board: &Board, a: &BgaArray) -> MountSide {
    board.component(a.component).placement.side
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn jedec_names() {
        assert_eq!(parse_jedec("A1"), Some((0, 0)));
        assert_eq!(parse_jedec("T16"), Some((15, 15)));
        assert_eq!(parse_jedec("R16"), Some((14, 15)));
        assert_eq!(parse_jedec("AA3"), Some((20, 2)));
        assert_eq!(parse_jedec("AB12"), Some((21, 11)));
        for (i, n) in [(0, "A"), (19, "Y"), (20, "AA"), (39, "AY"), (40, "BA")] {
            assert_eq!(jedec_row_name(i), n);
            assert_eq!(parse_jedec(&format!("{n}1")), Some((i, 0)));
        }
        for bad in ["I1", "O3", "1", "A", "A0", "Pad1", ""] {
            assert_eq!(parse_jedec(bad), None, "{bad}");
        }
    }

    #[test]
    fn snapping_tolerates_noise_and_outliers() {
        let v = [0, 800_000, 1_600_010, 2_399_990, 3_200_000, 410_000];
        let s = snap(&v, 800_000);
        assert_eq!(s.iter().map(|x| x.0).collect::<Vec<_>>(), [0, 1, 2, 3, 4, 1]);
        assert_eq!(s[2].1, 10);
        assert_eq!(s[5].1, -390_000);
        assert_eq!(mode(&[3, 1, 3, 1, 2]), Some(1));
    }
}
