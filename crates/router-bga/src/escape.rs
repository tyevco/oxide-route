//! Octilinear escape search on an array's half-pitch lattice.
//!
//! Lattice point `(i, j)` (half pitches, cell centres at even values, `j` growing with the
//! row index) maps to the board through [`BgaArray::lattice`]. A* runs over states
//! `(i, j, incoming direction)`:
//!
//! * moves go to the 8 neighbours; a move may turn by at most 45° from the incoming
//!   direction, so every bend has an interior angle ≥ 135° (no acid traps);
//! * a move is legal when the track segment it creates — at the neck-down width inside a
//!   neck-down courtyard, else the class width on that layer — clears the live board
//!   ([`Board::clearance_conflicts`], which applies the same neck-down rule as DRC);
//! * the goal is the first lattice line outside the ball grid on the requested side
//!   (or any side), where Phase 3 picks the connection up; a differential pair's second
//!   escape may be required to end next to its partner's ([`Goal::Near`]).

use std::cmp::Reverse;
use std::collections::{BinaryHeap, HashMap};

use router_core::board::ProbeKind;
use router_core::geom::{Point, Shape};
use router_core::ids::NetId;
use router_core::units::Coord;
use router_core::{Board, LayerId};

use crate::detect::{BgaArray, Side};

/// The 8 lattice moves, counter-clockwise from +i.
pub(crate) const DIRS: [(i64, i64); 8] = [(1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0), (-1, -1), (0, -1), (1, -1)];

/// Lattice bounds and helpers for one array.
#[derive(Clone)]
pub(crate) struct Lattice<'a> {
    pub array: &'a BgaArray,
    pub imin: i64,
    pub imax: i64,
    pub jmin: i64,
    pub jmax: i64,
    /// Board vector of each move.
    vec: [Point; 8],
    /// Board sides of +i and +j.
    side_i: Side,
    side_j: Side,
}

impl<'a> Lattice<'a> {
    pub fn new(array: &'a BgaArray) -> Self {
        let o = array.lattice(0, 0);
        let vec = DIRS.map(|(di, dj)| array.lattice(di, dj) - o);
        let (side_i, side_j) = array.axis_sides();
        Lattice {
            array,
            imin: -1,
            imax: 2 * (array.cols as i64 - 1) + 1,
            jmin: -1,
            jmax: 2 * (array.rows as i64 - 1) + 1,
            vec,
            side_i,
            side_j,
        }
    }

    pub fn pt(&self, i: i64, j: i64) -> Point {
        self.array.lattice(i, j)
    }

    pub fn contains(&self, i: i64, j: i64) -> bool {
        (self.imin..=self.imax).contains(&i) && (self.jmin..=self.jmax).contains(&j)
    }

    /// Lattice direction `(di, dj)` pointing towards a board side.
    pub fn towards(&self, s: Side) -> (i64, i64) {
        let opp = |a: Side, b: Side| a.vector().0 == -b.vector().0 && a.vector().1 == -b.vector().1;
        if s == self.side_i {
            (1, 0)
        } else if opp(s, self.side_i) {
            (-1, 0)
        } else if s == self.side_j {
            (0, 1)
        } else {
            (0, -1)
        }
    }

    /// The boundary line of a side: `(is_i_axis, value)`.
    pub fn goal_line(&self, s: Side) -> (bool, i64) {
        match self.towards(s) {
            (1, 0) => (true, self.imax),
            (-1, 0) => (true, self.imin),
            (0, 1) => (false, self.jmax),
            _ => (false, self.jmin),
        }
    }

    /// Ring of a lattice point in half pitches (−1 = outside line, 0 = outer ball row, …).
    pub fn half_ring(&self, i: i64, j: i64) -> i64 {
        let (cols, rows) = (2 * (self.array.cols as i64 - 1), 2 * (self.array.rows as i64 - 1));
        i.min(j).min(cols - i).min(rows - j)
    }

    /// This lattice with the outside line of each of `sides` moved `steps` further out.
    pub fn extended(&self, sides: &[Side], steps: i64) -> Self {
        let mut out = self.clone();
        for &s in sides {
            match self.towards(s) {
                (1, 0) => out.imax += steps,
                (-1, 0) => out.imin -= steps,
                (0, 1) => out.jmax += steps,
                _ => out.jmin -= steps,
            }
        }
        out
    }
}

/// What the search must reach.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Goal {
    /// The outside line of one side.
    Side(Side),
    /// The outside line of any side.
    Any,
    /// The outside line of one side, within `radius` lattice steps of `along` (the other
    /// coordinate): the second escape of a differential pair, ending beside the first.
    Near {
        /// Side whose outside line ends the escape.
        side: Side,
        /// Lattice coordinate along that line to end near.
        along: i64,
        /// Allowed distance from `along`, in lattice steps.
        radius: i64,
    },
}

/// Width rule for escape tracks.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Widths {
    /// Width inside the neck-down courtyard (`None` when neck-down does not apply).
    pub neck: Option<Coord>,
    /// Class width on the layer (already floored at the fabrication minimum).
    pub class: Coord,
}

impl Widths {
    pub fn for_net(board: &Board, net: NetId, layer: LayerId, neck_active: bool) -> Self {
        let lim = board.rules.limits;
        let class = board.rules.class(board.net(net).class).rule(layer).trace_width.max(lim.min_trace_width);
        let neck = match board.rules.neckdown {
            Some(nd) if neck_active => Some(nd.trace_width.max(lim.min_trace_width).min(class)),
            _ => None,
        };
        Widths { neck, class }
    }

    pub fn of(&self, board: &Board, a: Point, b: Point) -> Coord {
        match self.neck {
            Some(w) if board.in_neckdown_region(a) && board.in_neckdown_region(b) => w,
            _ => self.class,
        }
    }
}

/// `true` when a track `a → b` of the rule's width clears everything on `layer`.
pub(crate) fn segment_clear(board: &Board, layer: LayerId, net: NetId, w: &Widths, a: Point, b: Point) -> bool {
    let shape = Shape::track(a, b, w.of(board, a, b));
    board.clearance_conflicts(&shape, layer, Some(net), ProbeKind::Track).is_empty()
}

/// Turn allowed between two board vectors: ≤ 45° (cos ≥ 1/√2).
fn turn_ok(a: Point, b: Point) -> bool {
    let dot = a.x as i128 * b.x as i128 + a.y as i128 * b.y as i128;
    let na = a.x as i128 * a.x as i128 + a.y as i128 * a.y as i128;
    let nb = b.x as i128 * b.x as i128 + b.y as i128 * b.y as i128;
    dot > 0 && 2 * dot * dot >= na * nb - na * nb / 1_000_000
}

/// One escape search: which net, on which layer, at which widths, with what budget.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Request {
    pub layer: LayerId,
    pub net: NetId,
    pub widths: Widths,
    pub budget: usize,
}

/// Octilinear A* from lattice point `start` to `goal`. Returns the lattice path (including
/// the start) with collinear points removed.
pub(crate) fn search(
    board: &Board,
    lat: &Lattice<'_>,
    req: &Request,
    start: (i64, i64),
    goal: Goal,
) -> Option<Vec<(i64, i64)>> {
    let Request { layer, net, widths, budget } = *req;
    let half_i = lat.vec[0].x.abs().max(lat.vec[0].y.abs());
    let half_j = lat.vec[2].x.abs().max(lat.vec[2].y.abs());
    let lines: Vec<(bool, i64)> = match goal {
        Goal::Side(s) | Goal::Near { side: s, .. } => vec![lat.goal_line(s)],
        Goal::Any => Side::ALL.iter().map(|&s| lat.goal_line(s)).collect(),
    };
    // Window along the line (Near only): the other coordinate's allowed range.
    let window = match goal {
        Goal::Near { along, radius, .. } => Some((along - radius, along + radius)),
        _ => None,
    };
    let outside = |c: i64| window.map_or(0, |(lo, hi)| (lo - c).max(c - hi).max(0));
    let reached = |i: i64, j: i64| {
        lines.iter().any(|&(ax, v)| if ax { i == v && outside(j) == 0 } else { j == v && outside(i) == 0 })
    };
    let h = |i: i64, j: i64| -> i64 {
        lines
            .iter()
            .map(|&(ax, v)| {
                if ax {
                    (i - v).abs() * half_i + outside(j) * half_j
                } else {
                    (j - v).abs() * half_j + outside(i) * half_i
                }
            })
            .min()
            .unwrap_or(0)
    };
    let len: [i64; 8] = lat.vec.map(|v| ((v.x as f64).hypot(v.y as f64)).round() as i64);
    let turn_penalty = half_i.min(half_j) / 4;

    // State = (i, j, incoming dir 0..8, or 8 for the start).
    type State = (i64, i64, usize);
    let mut best: HashMap<State, i64> = HashMap::new();
    let mut parent: HashMap<State, State> = HashMap::new();
    let mut clear_cache: HashMap<(i64, i64, usize), bool> = HashMap::new();
    let mut heap = BinaryHeap::new();
    let s0 = (start.0, start.1, 8);
    best.insert(s0, 0);
    heap.push(Reverse((h(start.0, start.1), 0i64, s0)));
    let mut expanded = 0;
    while let Some(Reverse((_, g, st))) = heap.pop() {
        if best.get(&st).is_some_and(|&b| g > b) {
            continue;
        }
        let (i, j, din) = st;
        if reached(i, j) && st != s0 {
            let mut path = vec![(i, j)];
            let mut cur = st;
            while let Some(&p) = parent.get(&cur) {
                path.push((p.0, p.1));
                cur = p;
            }
            path.reverse();
            return Some(simplify(&path));
        }
        expanded += 1;
        if expanded > budget {
            return None;
        }
        for (d, &(di, dj)) in DIRS.iter().enumerate() {
            if din < 8 && !turn_ok(lat.vec[din], lat.vec[d]) {
                continue;
            }
            let (ni, nj) = (i + di, j + dj);
            if !lat.contains(ni, nj) {
                continue;
            }
            let ok = *clear_cache
                .entry((i, j, d))
                .or_insert_with(|| segment_clear(board, layer, net, &widths, lat.pt(i, j), lat.pt(ni, nj)));
            if !ok {
                continue;
            }
            let ng = g + len[d] + if din < 8 && din != d { turn_penalty } else { 0 };
            let ns = (ni, nj, d);
            if best.get(&ns).is_none_or(|&b| ng < b) {
                best.insert(ns, ng);
                parent.insert(ns, st);
                heap.push(Reverse((ng + h(ni, nj), ng, ns)));
            }
        }
    }
    None
}

/// Drops interior points of straight runs.
pub(crate) fn simplify(path: &[(i64, i64)]) -> Vec<(i64, i64)> {
    let mut out: Vec<(i64, i64)> = Vec::with_capacity(path.len());
    for &p in path {
        if out.len() >= 2 {
            let (a, b) = (out[out.len() - 2], out[out.len() - 1]);
            if (b.0 - a.0, b.1 - a.1) == (p.0 - b.0, p.1 - b.1) {
                out.pop();
            }
        }
        out.push(p);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn turns_and_simplification() {
        let v = |x, y| Point::new(x, y);
        assert!(turn_ok(v(1, 0), v(1, 0)));
        assert!(turn_ok(v(1, 0), v(1, 1)));
        assert!(!turn_ok(v(1, 0), v(0, 1)));
        assert!(!turn_ok(v(1, 0), v(-1, 1)));
        // Dual-pitch lattice: the "diagonal" is 51° from x, so x → diagonal is too sharp
        // but y → diagonal (39°) is fine.
        assert!(!turn_ok(v(500, 0), v(500, 625)));
        assert!(turn_ok(v(0, 625), v(500, 625)));
        assert_eq!(simplify(&[(0, 0), (1, 0), (2, 0), (3, 1), (4, 2), (4, 3)]), [(0, 0), (2, 0), (4, 2), (4, 3)]);
    }
}
