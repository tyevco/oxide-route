//! Reference-plane coverage: where a trace on a routable layer has continuous return copper
//! under it.
//!
//! A fast signal's return current flows in the plane next to the trace, right under it.
//! Over a split, slot or void the return detours around the gap: the loop grows, the
//! impedance jumps and the trace radiates (Ott, *EMC Engineering* pp 650–652; TI SPRAAR7J
//! pp 6–9). Near the plane's edge the fields fringe past it and the impedance rises too, so
//! a trace keeps a margin of three dielectric heights from the edge (Bogatin, *SI/PI
//! Simplified* p 337), and at least 1.5 trace widths from a void (TI p 9); a class may ask
//! for more (`NetClass::reference_margin`: 90 mil, TI p 9; 10H, Russ pp 162–166).
//!
//! [`ReferenceMap`] rasterises, per routable layer, the cells whose nearest return plane
//! ([`crate::layer::Stackup::return_planes`]) has no copper under them, widened by that
//! margin. Layers with no planes declared, planes that are whole-board fills, and plane
//! layers with no copper areas at all (nothing is known of them) have no gaps.

use crate::board::Board;
use crate::geom::{Point, Polygon};
use crate::layer::LayerId;
use crate::units::{Coord, UM};

/// Finest raster cell (nm).
const MIN_CELL: Coord = 100 * UM;
/// Largest raster (cells per layer); coarser cells beyond it.
const MAX_CELLS: i128 = 4_000_000;
/// Edge margin in dielectric heights to the reference.
const EDGE_HEIGHTS: Coord = 3;

/// Margin from a void in units of the trace's width (TI, *High-Speed Interface Layout
/// Guidelines* p 9: at least 1.5 W).
const VOID_WIDTHS: f64 = 1.5;

/// The largest margin the return-sensitive classes ask for on `l`: 1.5 times the
/// widest of their traces there, or a class's own `reference_margin`.
fn sensitive_margin(board: &Board, l: LayerId) -> Coord {
    let mut seen = std::collections::BTreeSet::new();
    let mut m = 0;
    for (id, _) in board.nets() {
        let class = board.net(id).class;
        if seen.contains(&class) || !board.return_sensitive(id) {
            continue;
        }
        seen.insert(class);
        let c = board.rules.class(class);
        let w = c.rule(l).trace_width.max(board.rules.limits.min_trace_width);
        m = m.max((VOID_WIDTHS * w as f64).round() as Coord).max(c.reference_margin.unwrap_or(0));
    }
    m
}

/// Per routable layer, the cells without reference copper under them.
#[derive(Clone, Debug, Default)]
pub struct ReferenceMap {
    origin: Point,
    cell: Coord,
    w: usize,
    h: usize,
    /// Indexed by layer; `None`: no gaps on that layer.
    gaps: Vec<Option<Vec<bool>>>,
}

impl ReferenceMap {
    /// Builds the map for `board`'s routable layers.
    pub fn new(board: &Board) -> ReferenceMap {
        let st = board.stackup();
        let bb = board.outline().bbox();
        let (bw, bh) = ((bb.max.x - bb.min.x).max(1), (bb.max.y - bb.min.y).max(1));
        let mut cell = MIN_CELL;
        while (bw / cell + 1) as i128 * (bh / cell + 1) as i128 > MAX_CELLS {
            cell *= 2;
        }
        let (w, h) = ((bw / cell + 1) as usize, (bh / cell + 1) as usize);
        let mut map = ReferenceMap { origin: bb.min, cell, w, h, gaps: vec![None; st.len()] };
        let areas = board.copper_areas();
        let inside = map.raster(std::slice::from_ref(board.outline()));
        for l in st.routable().iter() {
            let refs = st.return_planes(l);
            let z = st.layer_z(l);
            let Some(height) = refs.iter().map(|&r| (st.layer_z(r) - z).abs()).min() else {
                continue;
            };
            // The nearest planes carry the return; with two at the same height either does.
            let nearest: Vec<LayerId> = refs.into_iter().filter(|&r| (st.layer_z(r) - z).abs() == height).collect();
            let mut cover = vec![false; w * h];
            let mut known = false;
            let mut whole = false;
            for a in areas.iter().filter(|a| nearest.contains(&a.layer)) {
                known = true;
                if a.zone.is_none() {
                    whole = true;
                    break;
                }
                let mut polys = vec![a.outline.clone()];
                polys.extend(a.holes.iter().cloned());
                for (c, v) in cover.iter_mut().zip(map.raster(&polys)) {
                    *c |= v;
                }
            }
            if !known || whole {
                continue;
            }
            let seeds: Vec<bool> = inside.iter().zip(&cover).map(|(&i, &c)| i && !c).collect();
            if !seeds.iter().any(|&s| s) {
                continue;
            }
            let margin = (EDGE_HEIGHTS * height).max(sensitive_margin(board, l));
            let gaps = map.widen(&seeds, &inside, margin);
            map.gaps[l.idx()] = Some(gaps);
        }
        map
    }

    /// `true` if no layer has a gap.
    pub fn is_empty(&self) -> bool {
        self.gaps.iter().all(Option::is_none)
    }

    /// `true` if a trace at `p` on layer `l` lacks reference copper (or is within the edge
    /// margin of where it ends).
    pub fn gap_at(&self, l: LayerId, p: Point) -> bool {
        let Some(Some(g)) = self.gaps.get(l.idx()) else {
            return false;
        };
        let (cx, cy) = ((p.x - self.origin.x).div_euclid(self.cell), (p.y - self.origin.y).div_euclid(self.cell));
        if cx < 0 || cy < 0 || cx as usize >= self.w || cy as usize >= self.h {
            return false;
        }
        g[cy as usize * self.w + cx as usize]
    }

    /// Length (nm) of the segment `a`–`b` on layer `l` that runs over a gap (sampled at
    /// half a cell).
    pub fn gap_length(&self, l: LayerId, a: Point, b: Point) -> f64 {
        if !matches!(self.gaps.get(l.idx()), Some(Some(_))) {
            return 0.0;
        }
        let len = (b - a).length();
        let n = ((2.0 * len / self.cell as f64).ceil() as usize).max(1);
        let hits = (0..n)
            .filter(|&i| {
                let t = (i as f64 + 0.5) / n as f64;
                let p = Point::new(a.x + ((b.x - a.x) as f64 * t) as Coord, a.y + ((b.y - a.y) as f64 * t) as Coord);
                self.gap_at(l, p)
            })
            .count();
        len * hits as f64 / n as f64
    }

    /// Cells whose centre lies inside `polys` by the even-odd rule (an outline followed by
    /// its cut-outs).
    fn raster(&self, polys: &[Polygon]) -> Vec<bool> {
        let mut out = vec![false; self.w * self.h];
        let mut xs: Vec<f64> = Vec::new();
        for row in 0..self.h {
            let y = (self.origin.y + row as Coord * self.cell + self.cell / 2) as f64;
            xs.clear();
            for e in polys.iter().flat_map(Polygon::edges) {
                let (ay, by) = (e.a.y as f64, e.b.y as f64);
                if (ay <= y) != (by <= y) {
                    xs.push(e.a.x as f64 + (y - ay) * (e.b.x - e.a.x) as f64 / (by - ay));
                }
            }
            xs.sort_by(f64::total_cmp);
            for span in xs.chunks_exact(2) {
                let c0 = ((span[0] - (self.origin.x + self.cell / 2) as f64) / self.cell as f64).ceil().max(0.0);
                let c1 = ((span[1] - (self.origin.x + self.cell / 2) as f64) / self.cell as f64).floor();
                if c1 < c0 {
                    continue;
                }
                let (c0, c1) = (c0 as usize, (c1 as usize).min(self.w - 1));
                for c in c0..=c1 {
                    out[row * self.w + c] = true;
                }
            }
        }
        out
    }

    /// `seeds` plus every cell of `inside` within `margin` of one (chamfer distance).
    fn widen(&self, seeds: &[bool], inside: &[bool], margin: Coord) -> Vec<bool> {
        // 3-4 chamfer: 3 per axial step, 4 per diagonal (≈ euclidean within 6 %).
        const INF: u32 = u32::MAX / 2;
        let (w, h) = (self.w, self.h);
        let mut d: Vec<u32> = seeds.iter().map(|&s| if s { 0 } else { INF }).collect();
        let at = |x: usize, y: usize| y * w + x;
        for y in 0..h {
            for x in 0..w {
                let mut v = d[at(x, y)];
                if x > 0 {
                    v = v.min(d[at(x - 1, y)] + 3);
                }
                if y > 0 {
                    v = v.min(d[at(x, y - 1)] + 3);
                    if x > 0 {
                        v = v.min(d[at(x - 1, y - 1)] + 4);
                    }
                    if x + 1 < w {
                        v = v.min(d[at(x + 1, y - 1)] + 4);
                    }
                }
                d[at(x, y)] = v;
            }
        }
        for y in (0..h).rev() {
            for x in (0..w).rev() {
                let mut v = d[at(x, y)];
                if x + 1 < w {
                    v = v.min(d[at(x + 1, y)] + 3);
                }
                if y + 1 < h {
                    v = v.min(d[at(x, y + 1)] + 3);
                    if x + 1 < w {
                        v = v.min(d[at(x + 1, y + 1)] + 4);
                    }
                    if x > 0 {
                        v = v.min(d[at(x - 1, y + 1)] + 4);
                    }
                }
                d[at(x, y)] = v;
            }
        }
        // A cell is flagged when its centre is closer than `margin` to a gap cell's centre
        // (half a cell added: the gap reaches the edge of its cell).
        let limit = (3 * (margin + self.cell / 2)) as f64 / self.cell as f64;
        d.iter().zip(inside).map(|(&v, &i)| i && (v as f64) < limit).collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::board::Zone;
    use crate::geom::Rect;
    use crate::layer::{Layer, Stackup};
    use crate::rules::{LayerRule, NetClass, Rules};

    fn rules() -> Rules {
        Rules::new(NetClass::new("DEFAULT", LayerRule::new(100 * UM, 100 * UM)))
    }
    use crate::units::MM;

    fn rect(x0: Coord, y0: Coord, x1: Coord, y1: Coord) -> Polygon {
        Polygon::from_rect(&Rect::new(Point::new(x0, y0), Point::new(x1, y1)))
    }

    /// 40 × 20 mm four-layer board: F.Cu over a GND plane (In1) drawn as two zones with a
    /// 1 mm split at x = 20 mm and a 4 mm square void at (30, 10).
    fn split_board() -> Board {
        let st = Stackup::new(vec![
            Layer::signal("F.Cu").with_thickness_below(100 * UM),
            Layer::plane("In1.Cu", None),
            Layer::signal("In2.Cu"),
            Layer::signal("B.Cu"),
        ]);
        let mut b = Board::new("split", st, rules(), rect(0, 0, 40 * MM, 20 * MM));
        let gnd = b.add_net("GND", None).unwrap();
        let in1 = LayerId(1);
        b.add_zone(Zone {
            name: None,
            net: gnd,
            layer: in1,
            outline: rect(0, 0, 19_500 * UM, 20 * MM),
            priority: 0,
            holes: Vec::new(),
            thermal: None,
            hatched: false,
            clearance: None,
            min_thickness: None,
            remove_islands: None,
        })
        .unwrap();
        b.add_zone(Zone {
            name: None,
            net: gnd,
            layer: in1,
            outline: rect(20_500 * UM, 0, 40 * MM, 20 * MM),
            priority: 0,
            holes: vec![rect(28 * MM, 8 * MM, 32 * MM, 12 * MM)],
            thermal: None,
            hatched: false,
            clearance: None,
            min_thickness: None,
            remove_islands: None,
        })
        .unwrap();
        b
    }

    #[test]
    fn splits_voids_and_their_margin_are_gaps() {
        let b = split_board();
        let m = ReferenceMap::new(&b);
        let f = LayerId(0);
        let at = |x: Coord, y: Coord| m.gap_at(f, Point::new(x * UM, y * UM));
        // Over solid copper, away from every edge.
        assert!(!at(10_000, 10_000));
        assert!(!at(25_000, 4_000));
        // Over the split and the void.
        assert!(at(20_000, 10_000));
        assert!(at(30_000, 10_000));
        // Within 3 × 0.1 mm of the split's edge, and clear of it beyond.
        assert!(at(19_300, 10_000));
        assert!(!at(18_900, 10_000));
        // A trace straight across the split runs over 1 mm of gap plus two margins.
        let g = m.gap_length(f, Point::new(10 * MM, 5 * MM), Point::new(25 * MM, 5 * MM)) / 1e6;
        assert!((1.2..2.0).contains(&g), "{g}");
        // B.Cu's nearest plane is In1 too, much further away: a wider margin.
        assert!(m.gap_at(LayerId(3), Point::new(18_500 * UM, 10 * MM)));
    }

    #[test]
    fn return_sensitive_classes_widen_the_margin() {
        let f = LayerId(0);
        let near = Point::new(18_900 * UM, 10 * MM); // 0.6 mm from the split's edge
        let mut b = split_board();
        assert!(!ReferenceMap::new(&b).gap_at(f, near));
        // A 0.5 mm wide 50 Ω class keeps 1.5 W = 0.75 mm.
        let mut wide = NetClass::new("WIDE", LayerRule::new(500 * UM, 100 * UM));
        wide.impedance = Some(50.0);
        let wide = b.rules.add_class(wide);
        let clk = b.add_net("CLK", None).unwrap();
        b.set_net_class(clk, wide);
        assert!(ReferenceMap::new(&b).gap_at(f, near));
        assert!(!ReferenceMap::new(&b).gap_at(f, Point::new(18_600 * UM, 10 * MM)));
        // A class's own margin (an EMC figure) reaches further still.
        let mut b = split_board();
        let mut emc = NetClass::new("EMC", LayerRule::new(100 * UM, 100 * UM));
        emc.impedance = Some(50.0);
        emc.reference_margin = Some(2 * MM);
        let emc = b.rules.add_class(emc);
        let clk = b.add_net("CLK", None).unwrap();
        b.set_net_class(clk, emc);
        assert!(ReferenceMap::new(&b).gap_at(f, Point::new(18 * MM, 10 * MM)));
        // A net that is not return-sensitive asks for nothing.
        let mut b = split_board();
        let mut plain = NetClass::new("PLAIN", LayerRule::new(500 * UM, 100 * UM));
        plain.reference_margin = Some(2 * MM);
        let plain = b.rules.add_class(plain);
        let n = b.add_net("LED", None).unwrap();
        b.set_net_class(n, plain);
        assert!(!ReferenceMap::new(&b).gap_at(f, near));
    }

    #[test]
    fn whole_board_planes_and_plane_free_stackups_have_no_gaps() {
        let mut st = split_board().stackup().clone();
        st.layer_mut(LayerId(1)).plane_net = Some("GND".into());
        let mut b = Board::new("whole", st, rules(), rect(0, 0, 40 * MM, 20 * MM));
        b.add_net("GND", None).unwrap();
        assert!(ReferenceMap::new(&b).is_empty());
        let b = Board::new("none", Stackup::kicad_signal(4), rules(), rect(0, 0, 40 * MM, 20 * MM));
        assert!(ReferenceMap::new(&b).is_empty());
    }
}
