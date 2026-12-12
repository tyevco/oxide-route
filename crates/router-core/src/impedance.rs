//! Characteristic impedance of PCB transmission lines from a 2D field solution.
//!
//! Closed-form impedance formulas (the IPC microstrip / stripline approximations in
//! particular) are sensitivity tools, off by 10–25 % away from 50 Ω; a stack-up is signed
//! off with a 2D field solver (Bogatin, *Signal and Power Integrity — Simplified*, 3rd ed.,
//! §5.8, §7.16–7.17). This module is one: the cross-section (dielectric slabs over a
//! reference plane, an optional plane on top, rectangular conductors) is meshed on a graded
//! tensor grid, Laplace's equation is solved by finite elements (linear triangles, which on a
//! rectangular grid is the five-point stencil with the permittivity of each cell), and the
//! capacitance per length comes from the stored energy, `C = Σ ε (Δφ)² / V²`, which is
//! variational: its error is second order in the potential's.
//!
//! The line is TEM / quasi-TEM, so one solve with the dielectrics and one in vacuum give
//! everything: `εeff = C / C₀`, `Z₀ = 1 / (c √(C C₀))`, delay `√εeff / c`. A symmetric pair
//! is solved in its odd (+1 V / −1 V) and even (+1 V / +1 V) modes: `Zdiff = 2 Z_odd`,
//! `Zcommon = Z_even / 2`.
//!
//! Checked against the exact zero-thickness results (Cohn's stripline and edge-coupled
//! stripline, elliptic-integral forms) and Hammerstad–Jensen microstrip (≈0.2 %).

use crate::layer::{LayerId, Stackup};
use crate::units::{Coord, MM};

/// Speed of light in vacuum (m/s).
const C_LIGHT: f64 = 299_792_458.0;
/// Vacuum permittivity (F/m).
const EPS0: f64 = 8.854_187_812_8e-12;
/// Default copper thickness when the stackup does not give one (1 oz, 35 µm).
pub const DEFAULT_COPPER: Coord = 35_000;
/// Default dielectric constant when the stackup does not give one.
pub const DEFAULT_ER: f64 = 4.3;

/// A dielectric layer of a cross-section (metres).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Slab {
    /// Thickness (m).
    pub thickness: f64,
    /// Relative permittivity.
    pub er: f64,
}

/// A rectangular conductor (metres; `y = 0` is the bottom reference plane's surface). A
/// zero-thickness strip has `y0 == y1`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Conductor {
    /// Left edge.
    pub x0: f64,
    /// Right edge.
    pub x1: f64,
    /// Bottom.
    pub y0: f64,
    /// Top.
    pub y1: f64,
}

/// A transmission-line cross-section: slabs stacked on a ground plane at `y = 0`, an
/// optional ground plane on top of the last slab (stripline; otherwise air above, as for
/// microstrip), and the signal conductors.
#[derive(Clone, Debug, PartialEq)]
pub struct CrossSection {
    /// Dielectric slabs, bottom to top.
    pub slabs: Vec<Slab>,
    /// A ground plane on top of the last slab.
    pub top_plane: bool,
    /// Signal conductors.
    pub conductors: Vec<Conductor>,
}

/// One single-ended line's electrical parameters.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LineImpedance {
    /// Characteristic impedance (Ω).
    pub z0: f64,
    /// Effective dielectric constant.
    pub er_eff: f64,
    /// Propagation delay (ps/mm).
    pub ps_per_mm: f64,
    /// Capacitance per length (pF/m).
    pub c_pf_per_m: f64,
}

/// A symmetric pair's modal parameters.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PairImpedance {
    /// Differential impedance, `2 Z_odd` (Ω).
    pub z_diff: f64,
    /// Common-mode impedance, `Z_even / 2` (Ω).
    pub z_common: f64,
    /// Odd-mode impedance (Ω).
    pub z_odd: f64,
    /// Even-mode impedance (Ω).
    pub z_even: f64,
    /// Effective dielectric constant of the odd (differential) mode.
    pub er_eff_odd: f64,
    /// Effective dielectric constant of the even (common) mode.
    pub er_eff_even: f64,
    /// Differential-mode delay (ps/mm).
    pub ps_per_mm: f64,
}

/// Mesh refinement: smallest cell as a fraction of the smallest feature, cell growth ratio.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Mesh {
    /// Smallest feature / smallest cell.
    pub divisions: f64,
    /// Growth ratio between neighbouring cells.
    pub ratio: f64,
}

impl Default for Mesh {
    fn default() -> Self {
        Mesh { divisions: 20.0, ratio: 1.2 }
    }
}

/// Grid coordinates on one axis: every `critical` coordinate is a node, cells grow
/// geometrically (`ratio`) from `hmin` at each critical node up to `hmax`.
fn axis(critical: &[f64], hmin: f64, hmax: f64, ratio: f64) -> Vec<f64> {
    let mut crit: Vec<f64> = critical.to_vec();
    crit.sort_by(f64::total_cmp);
    crit.dedup_by(|a, b| (*a - *b).abs() <= hmin * 1e-6);
    let mut out = Vec::new();
    for w in crit.windows(2) {
        let (a, b) = (w[0], w[1]);
        out.push(a);
        let (mut lp, mut rp, mut sl, mut sr) = (a, b, hmin, hmin);
        let mut right = Vec::new();
        loop {
            let gap = rp - lp;
            let step = sl.max(sr);
            if gap <= step * 1.5 {
                break;
            }
            if sl <= sr {
                lp += sl;
                out.push(lp);
                sl = (sl * ratio).min(hmax);
            } else {
                rp -= sr;
                right.push(rp);
                sr = (sr * ratio).min(hmax);
            }
        }
        // What is left (under 1.5 steps) stays one cell; split it when it is long.
        let gap = rp - lp;
        let n = (gap / sl.max(sr)).ceil().max(1.0) as usize;
        for k in 1..n {
            out.push(lp + gap * k as f64 / n as f64);
        }
        out.extend(right.into_iter().rev());
    }
    out.push(*crit.last().expect("two critical coordinates"));
    out
}

/// A meshed cross-section, ready to solve for any conductor voltages.
struct Problem {
    x: Vec<f64>,
    y: Vec<f64>,
    /// Conductor index (or `PLANE`) of fixed nodes, `FREE` otherwise.
    fixed: Vec<u16>,
    /// Relative permittivity per cell `(nx − 1) × (ny − 1)`.
    eps: Vec<f64>,
}

const FREE: u16 = u16::MAX;
const PLANE: u16 = u16::MAX - 1;

impl Problem {
    fn new(cs: &CrossSection, mesh: Mesh) -> Problem {
        let height: f64 = cs.slabs.iter().map(|s| s.thickness).sum();
        let xs = || cs.conductors.iter().flat_map(|c| [c.x0, c.x1]);
        let (xmin, xmax) = (xs().fold(f64::INFINITY, f64::min), xs().fold(f64::NEG_INFINITY, f64::max));
        let span = (xmax - xmin).max(0.0);
        // Smallest feature: conductor widths and thicknesses, gaps between conductors,
        // slab thicknesses, conductor-to-interface distances.
        let mut feats: Vec<f64> = Vec::new();
        for c in &cs.conductors {
            feats.push(c.x1 - c.x0);
            feats.push(c.y1 - c.y0);
            feats.push(c.y0);
        }
        let mut cx: Vec<(f64, f64)> = cs.conductors.iter().map(|c| (c.x0, c.x1)).collect();
        cx.sort_by(|a, b| a.0.total_cmp(&b.0));
        for w in cx.windows(2) {
            feats.push(w[1].0 - w[0].1);
        }
        feats.extend(cs.slabs.iter().map(|s| s.thickness));
        let feature = feats.into_iter().filter(|&f| f > 0.0).fold(f64::INFINITY, f64::min);
        let hmin = feature / mesh.divisions;
        // Open sides (and the open top of a microstrip) far enough that the truncation
        // does not show: the fields fall off over a few dielectric heights.
        // The fringe fields decay over a few dielectric heights beyond the outer edges.
        let _ = span;
        let reach = 25.0 * height;
        let top = if cs.top_plane { height } else { height + reach };
        // Near-square cells keep the system well conditioned.
        let hmax = 2.0 * height;

        let mut xc = vec![xmin - reach, xmax + reach, (xmin + xmax) / 2.0];
        xc.extend(xs());
        let mut yc = vec![0.0, top];
        let mut acc = 0.0;
        for s in &cs.slabs {
            acc += s.thickness;
            yc.push(acc);
        }
        for c in &cs.conductors {
            yc.push(c.y0);
            yc.push(c.y1);
        }
        yc.retain(|&v| v <= top);
        let x = axis(&xc, hmin, hmax, mesh.ratio);
        let y = axis(&yc, hmin, hmax, mesh.ratio);
        let (nx, ny) = (x.len(), y.len());

        let tol = hmin * 1e-6;
        let mut fixed = vec![FREE; nx * ny];
        for (j, &yj) in y.iter().enumerate() {
            for (i, &xi) in x.iter().enumerate() {
                let k = j * nx + i;
                if j == 0 || (cs.top_plane && j == ny - 1) {
                    fixed[k] = PLANE;
                    continue;
                }
                for (ci, c) in cs.conductors.iter().enumerate() {
                    if xi >= c.x0 - tol && xi <= c.x1 + tol && yj >= c.y0 - tol && yj <= c.y1 + tol {
                        fixed[k] = ci as u16;
                    }
                }
            }
        }
        // Slab of each cell by its centre height; air above the last slab.
        let mut tops = Vec::new();
        let mut acc = 0.0;
        for s in &cs.slabs {
            acc += s.thickness;
            tops.push((acc, s.er));
        }
        let mut eps = vec![1.0; (nx - 1) * (ny - 1)];
        for j in 0..ny - 1 {
            let yc = (y[j] + y[j + 1]) / 2.0;
            let er = tops.iter().find(|(t, _)| yc < *t).map_or(1.0, |&(_, er)| er);
            for i in 0..nx - 1 {
                eps[j * (nx - 1) + i] = er;
            }
        }
        Problem { x, y, fixed, eps }
    }

    /// `Σ C_ij V_i V_j` (F/m) for conductor voltages `volts`, with the dielectrics or in
    /// vacuum.
    fn energy(&self, volts: &[f64], vacuum: bool) -> f64 {
        let (x, y) = (&self.x, &self.y);
        let (nx, ny) = (x.len(), y.len());
        let eps = |i: usize, j: usize| if vacuum { 1.0 } else { self.eps[j * (nx - 1) + i] };
        // Padded grid (a ghost ring of fixed zero nodes) so the stencil needs no bounds
        // checks: node (i, j) is at (i + 1) + (j + 1)·w.
        let w = nx + 2;
        let n = w * (ny + 2);
        let at = |i: usize, j: usize| (i + 1) + (j + 1) * w;
        // Edge coefficients: east (k → k + 1) and north (k → k + w).
        let mut ce = vec![0.0; n];
        let mut cn = vec![0.0; n];
        for j in 0..ny {
            for i in 0..nx {
                if i + 1 < nx {
                    let mut s = 0.0;
                    if j > 0 {
                        s += eps(i, j - 1) * (y[j] - y[j - 1]);
                    }
                    if j + 1 < ny {
                        s += eps(i, j) * (y[j + 1] - y[j]);
                    }
                    ce[at(i, j)] = s / (2.0 * (x[i + 1] - x[i]));
                }
                if j + 1 < ny {
                    let mut s = 0.0;
                    if i > 0 {
                        s += eps(i - 1, j) * (x[i] - x[i - 1]);
                    }
                    if i + 1 < nx {
                        s += eps(i, j) * (x[i + 1] - x[i]);
                    }
                    cn[at(i, j)] = s / (2.0 * (y[j + 1] - y[j]));
                }
            }
        }
        // Fixed potentials and the free nodes (in natural order).
        let mut fixed_v = vec![0.0; n];
        let mut free: Vec<usize> = Vec::new();
        for j in 0..ny {
            for i in 0..nx {
                match self.fixed[j * nx + i] {
                    FREE => free.push(at(i, j)),
                    PLANE => {}
                    c => fixed_v[at(i, j)] = volts[c as usize],
                }
            }
        }
        let mut diag = vec![0.0; n];
        let mut b = vec![0.0; n];
        for &k in &free {
            let (e, wc, nn, sc) = (ce[k], ce[k - 1], cn[k], cn[k - w]);
            diag[k] = e + wc + nn + sc;
            b[k] = e * fixed_v[k + 1] + wc * fixed_v[k - 1] + nn * fixed_v[k + w] + sc * fixed_v[k - w];
        }
        // Vectors are zero on fixed and ghost nodes, so the stencil sees only free nodes.
        let apply = |p: &[f64], q: &mut [f64]| {
            for &k in &free {
                q[k] =
                    diag[k] * p[k] - ce[k] * p[k + 1] - ce[k - 1] * p[k - 1] - cn[k] * p[k + w] - cn[k - w] * p[k - w];
            }
        };
        // SSOR preconditioner: forward sweep, diagonal scaling, backward sweep.
        const OMEGA: f64 = 1.6;
        let precond = |r: &[f64], z: &mut [f64]| {
            for &k in &free {
                z[k] = (r[k] + ce[k - 1] * z[k - 1] + cn[k - w] * z[k - w]) * OMEGA / diag[k];
            }
            for &k in &free {
                z[k] *= diag[k] / OMEGA;
            }
            for &k in free.iter().rev() {
                z[k] = (z[k] + ce[k] * z[k + 1] + cn[k] * z[k + w]) * OMEGA / diag[k];
            }
            for &k in &free {
                z[k] *= (2.0 - OMEGA) / OMEGA;
            }
        };
        let dot = |a: &[f64], c: &[f64]| free.iter().map(|&k| a[k] * c[k]).sum::<f64>();
        let mut phi = vec![0.0; n];
        let mut r = b.clone();
        let mut z = vec![0.0; n];
        precond(&r, &mut z);
        let mut p = z.clone();
        let mut q = vec![0.0; n];
        let mut rz = dot(&r, &z);
        let bn = dot(&b, &b).sqrt().max(f64::MIN_POSITIVE);
        for _ in 0..4 * free.len() + 10 {
            apply(&p, &mut q);
            let alpha = rz / dot(&p, &q);
            for &k in &free {
                phi[k] += alpha * p[k];
                r[k] -= alpha * q[k];
            }
            if dot(&r, &r).sqrt() / bn < 1e-7 {
                break;
            }
            precond(&r, &mut z);
            let rz2 = dot(&r, &z);
            let beta = rz2 / rz;
            rz = rz2;
            for &k in &free {
                p[k] = z[k] + beta * p[k];
            }
        }
        for k in 0..n {
            phi[k] += fixed_v[k];
        }
        // Stored energy: Σ_edges c (Δφ)² (ghost edges have c = 0).
        let mut u = 0.0;
        for k in 0..n - w {
            u += ce[k] * (phi[k] - phi[k + 1]).powi(2) + cn[k] * (phi[k] - phi[k + w]).powi(2);
        }
        u * EPS0
    }
}

/// `(C, C₀)` → (Z, εeff).
fn z_and_eff(c: f64, c0: f64) -> (f64, f64) {
    (1.0 / (C_LIGHT * (c * c0).sqrt()), c / c0)
}

/// Delay (ps/mm) at an effective dielectric constant.
fn ps_per_mm(er_eff: f64) -> f64 {
    er_eff.sqrt() / (C_LIGHT * 1e-9)
}

impl CrossSection {
    /// The single-ended parameters of the first conductor (any others grounded).
    pub fn line(&self, mesh: Mesh) -> LineImpedance {
        let pb = Problem::new(self, mesh);
        let mut v = vec![0.0; self.conductors.len()];
        v[0] = 1.0;
        let (c, c0) = (pb.energy(&v, false), pb.energy(&v, true));
        let (z0, er_eff) = z_and_eff(c, c0);
        LineImpedance { z0, er_eff, ps_per_mm: ps_per_mm(er_eff), c_pf_per_m: c * 1e12 }
    }

    /// The modal parameters of a symmetric pair (conductors 0 and 1).
    pub fn pair(&self, mesh: Mesh) -> PairImpedance {
        let pb = Problem::new(self, mesh);
        // Σ C_ij V_i V_j at (+1, −1) is 2 (C11 − C12) = 2 C_odd; at (+1, +1), 2 C_even.
        let mode = |v: [f64; 2]| (pb.energy(&v, false) / 2.0, pb.energy(&v, true) / 2.0);
        let (co, co0) = mode([1.0, -1.0]);
        let (ce, ce0) = mode([1.0, 1.0]);
        let (z_odd, er_eff_odd) = z_and_eff(co, co0);
        let (z_even, er_eff_even) = z_and_eff(ce, ce0);
        PairImpedance {
            z_diff: 2.0 * z_odd,
            z_common: z_even / 2.0,
            z_odd,
            z_even,
            er_eff_odd,
            er_eff_even,
            ps_per_mm: ps_per_mm(er_eff_odd),
        }
    }
}

/// The dielectric around one copper layer, from the stackup (nm and εr): what a trace on
/// it sees, oriented with its reference plane at the bottom.
#[derive(Clone, Debug, PartialEq)]
pub struct LayerGeometry {
    /// Copper thickness of the layer.
    pub copper: Coord,
    /// Dielectric slabs from the reference plane up to the trace.
    pub below: Vec<(Coord, f64)>,
    /// Dielectric slabs from the trace up to the reference plane above (stripline), or to
    /// the board surface (embedded microstrip); empty for an outer layer.
    pub above: Vec<(Coord, f64)>,
    /// There is a reference plane on top of `above` (stripline).
    pub top_plane: bool,
    /// Solder mask where `above` reaches the board surface.
    pub mask: Option<(Coord, f64)>,
}

impl LayerGeometry {
    /// What a trace on `layer` sees. Its references are the nearest plane layers above and
    /// below (`Plane` or `Mixed`, or the layer's own `reference_plane`); signal layers in
    /// between count as dielectric. A layer with a plane on one side only is an embedded
    /// microstrip (dielectric, then mask and air, on the other). A stackup that declares
    /// no planes at all takes the adjacent copper layers as references, as a fabricator's
    /// impedance model of a bare stack does. `None` when the stackup does not give the εr
    /// and thickness of the dielectrics involved (copper thickness defaults to
    /// [`DEFAULT_COPPER`]) or the layer has no reference.
    pub fn of(stackup: &Stackup, layer: LayerId) -> Option<LayerGeometry> {
        use crate::layer::LayerKind;
        let n = stackup.len();
        let i = layer.idx();
        if n < 2 || i >= n {
            return None;
        }
        let lay = |k: usize| stackup.layer(LayerId(k as u8));
        let copper = |k: usize| lay(k).copper_thickness.unwrap_or(DEFAULT_COPPER);
        // The dielectric alone between layer k and k + 1.
        let gap = |k: usize| -> Option<(Coord, f64)> {
            let l = lay(k);
            let er = l.dielectric_er?;
            let t = match l.dielectric_thickness {
                Some(t) => t,
                None => l.thickness_below? - copper(k) / 2 - copper(k + 1) / 2,
            };
            (t > 0).then_some((t, er))
        };
        let declared = stackup.ids().any(|l| {
            matches!(stackup.layer(l).kind, LayerKind::Plane | LayerKind::Mixed)
                || stackup.layer(l).reference_plane.is_some()
        });
        let own = lay(i).reference_plane.map(LayerId::idx);
        let is_ref =
            |k: usize| !declared || own == Some(k) || matches!(lay(k).kind, LayerKind::Plane | LayerKind::Mixed);
        // Walk from the trace one way: slabs (trace outward) and whether a reference closes
        // them (else they run to the surface).
        let walk = |down: bool| -> Option<(Vec<(Coord, f64)>, bool)> {
            let mut slabs = Vec::new();
            let mut k = i;
            loop {
                let next = if down { k + 1 } else { k.checked_sub(1)? };
                if next >= n {
                    return Some((slabs, false));
                }
                let g = gap(if down { k } else { next })?;
                slabs.push(g);
                if is_ref(next) {
                    return Some((slabs, true));
                }
                // A signal layer in between: its copper as dielectric of the gap just crossed.
                slabs.push((copper(next), g.1));
                k = next;
            }
        };
        let (down, up) = if i == 0 {
            (walk(true)?, (Vec::new(), false))
        } else if i == n - 1 {
            ((Vec::new(), false), walk(false)?)
        } else {
            (walk(true)?, walk(false)?)
        };
        // The reference side goes to the bottom of the cross-section; the other side is
        // open towards the top surface when the reference is below the trace.
        let open_up = down.1;
        let (mut below, (above, top_plane)) = match (down.1, up.1) {
            (true, _) => (down.0, up),
            (false, true) => (up.0, down),
            (false, false) => return None,
        };
        below.reverse();
        let mask = match (top_plane, open_up) {
            (true, _) => None,
            (false, true) => stackup.solder_mask_top,
            (false, false) => stackup.solder_mask_bottom,
        };
        Some(LayerGeometry { copper: copper(i), below, above, top_plane, mask: mask.map(|m| (m.thickness, m.er)) })
    }

    /// The cross-section of traces `width` wide on this layer: one trace, or a pair
    /// `gap` apart (edge to edge), centred on `x = 0`.
    pub fn cross_section(&self, width: Coord, gap: Option<Coord>) -> Option<CrossSection> {
        let m = |v: Coord| v as f64 * 1e-9;
        if self.below.is_empty() {
            return None;
        }
        let hb: Coord = self.below.iter().map(|s| s.0).sum();
        let t = self.copper.max(0);
        let (w, s) = (m(width), gap.map(m));
        let (y0, y1) = (m(hb), m(hb) + m(t));
        let conductors = match s {
            None => vec![Conductor { x0: -w / 2.0, x1: w / 2.0, y0, y1 }],
            Some(s) => vec![
                Conductor { x0: s / 2.0, x1: s / 2.0 + w, y0, y1 },
                Conductor { x0: -s / 2.0 - w, x1: -s / 2.0, y0, y1 },
            ],
        };
        let mut slabs: Vec<Slab> = self.below.iter().map(|&(t, er)| Slab { thickness: m(t), er }).collect();
        match self.above.first() {
            // Resin around the trace: the dielectric above's.
            Some(&(_, er)) => {
                slabs.push(Slab { thickness: m(t), er });
                slabs.extend(self.above.iter().map(|&(t, er)| Slab { thickness: m(t), er }));
                if let (false, Some((tm, erm))) = (self.top_plane, self.mask) {
                    slabs.push(Slab { thickness: m(tm), er: erm });
                }
            }
            // Outer layer: a mask conformal enough to model as a slab over the trace
            // height plus its own thickness; air above.
            None => {
                if let Some((tm, erm)) = self.mask {
                    slabs.push(Slab { thickness: m(t) + m(tm), er: erm });
                }
            }
        }
        Some(CrossSection { slabs, top_plane: self.top_plane, conductors })
    }

    /// Single-ended parameters of a `width` trace.
    pub fn line(&self, width: Coord) -> Option<LineImpedance> {
        Some(self.cross_section(width, None)?.line(Mesh::default()))
    }

    /// Pair parameters of `width` traces `gap` apart.
    pub fn pair(&self, width: Coord, gap: Coord) -> Option<PairImpedance> {
        Some(self.cross_section(width, Some(gap))?.pair(Mesh::default()))
    }

    /// The height that sets the scale of a line on this layer (the thinner reference
    /// dielectric).
    fn scale(&self) -> Coord {
        let b: Coord = self.below.iter().map(|s| s.0).sum();
        let a: Coord = self.above.iter().map(|s| s.0).sum();
        (if self.top_plane { b.min(a) } else { b }).max(10_000)
    }

    /// The width whose single-ended impedance is `z0` (between 10 µm and 5 mm, rounded to
    /// `step`), or `None` if out of that range.
    pub fn width_for(&self, z0: f64, step: Coord) -> Option<Coord> {
        // 50 Ω sits near w ≈ 2h (microstrip) or w ≈ h (stripline); impedance falls as w grows.
        let guess = (self.scale() as f64 * 1.8 * (-(z0 - 50.0) / 30.0).exp()) as Coord;
        bisect(|w| Some(self.cross_section(w, None)?.line(SYNTH_MESH).z0), z0, guess, step)
    }

    /// The gap at which `width` traces have differential impedance `z_diff`.
    pub fn gap_for(&self, width: Coord, z_diff: f64, step: Coord) -> Option<Coord> {
        bisect(|s| Some(self.cross_section(width, Some(s))?.pair(SYNTH_MESH).z_diff), z_diff, self.scale(), step)
    }

    /// The width at which a pair `gap` apart has differential impedance `z_diff`.
    pub fn pair_width_for(&self, gap: Coord, z_diff: f64, step: Coord) -> Option<Coord> {
        let guess = (self.scale() as f64 * 1.8 * (-(z_diff / 2.0 - 45.0) / 30.0).exp()) as Coord;
        bisect(|w| Some(self.cross_section(w, Some(gap))?.pair(SYNTH_MESH).z_diff), z_diff, guess, step)
    }
}

/// `x` in `[lo, hi]` with `f(x) = target`, `f` monotonic (either way), rounded to `step`.
/// Impedance is close to linear in `ln x`, so this is regula falsi on `ln x` (Illinois
/// variant, bracket kept): a handful of field solves instead of a bisection's dozen.
fn bisect(f: impl Fn(Coord) -> Option<f64>, target: f64, guess: Coord, step: Coord) -> Option<Coord> {
    let step = step.max(1);
    let (lim_lo, lim_hi) = (10_000.max(step), 5 * MM);
    let memo = std::cell::RefCell::new(Vec::<(Coord, f64)>::new());
    let g = |x: Coord| {
        if let Some(&(_, v)) = memo.borrow().iter().find(|(k, _)| *k == x) {
            return Some(v);
        }
        let v = f(x)? - target;
        memo.borrow_mut().push((x, v));
        Some(v)
    };
    // Bracket: from the guess, a factor 1.5 each way, widening ×2 until the sign changes.
    let guess = guess.clamp(lim_lo, lim_hi);
    let (mut lo, mut hi) = (((guess as f64) / 1.5) as Coord, ((guess as f64) * 1.5) as Coord);
    lo = lo.clamp(lim_lo, lim_hi);
    hi = hi.clamp(lim_lo, lim_hi);
    let (mut flo, mut fhi) = (g(lo)?, g(hi)?);
    if flo.signum() == fhi.signum() {
        // `f` is monotonic: the root, if any, lies beyond the end nearer the target, and
        // one solve at the limit there says whether it is in range at all.
        if flo.abs() < fhi.abs() {
            let f_lim = g(lim_lo)?;
            if lo == lim_lo || f_lim.signum() == flo.signum() {
                return None;
            }
            (hi, fhi) = (lo, flo);
            (lo, flo) = (lim_lo, f_lim);
        } else {
            let f_lim = g(lim_hi)?;
            if hi == lim_hi || f_lim.signum() == fhi.signum() {
                return None;
            }
            (lo, flo) = (hi, fhi);
            (hi, fhi) = (lim_hi, f_lim);
        }
    }
    let (mut a, mut b) = ((lo as f64).ln(), (hi as f64).ln());
    let (mut fa, mut fb) = (flo, fhi);
    let mut side = 0i8;
    let snap = |l: f64| ((l.exp() / step as f64).round() as Coord * step).clamp(lo, hi);
    for _ in 0..40 {
        let c = (a * fb - b * fa) / (fb - fa);
        let x = snap(c);
        // Done when the bracket is within a step.
        if snap(b) - snap(a) <= step {
            break;
        }
        let fc = g(x)?;
        if fc == 0.0 {
            return Some(x);
        }
        let c = (x as f64).ln();
        if fc.signum() == fa.signum() {
            (a, fa) = (c, fc);
            if side == -1 {
                fb /= 2.0;
            }
            side = -1;
        } else {
            (b, fb) = (c, fc);
            if side == 1 {
                fa /= 2.0;
            }
            side = 1;
        }
        if (b - a).abs() < 1e-12 {
            break;
        }
    }
    // The nearer bracket end on the step grid.
    let (xa, xb) = (snap(a), snap(b));
    if xa == xb {
        return Some(xa);
    }
    Some(if g(xa)?.abs() <= g(xb)?.abs() { xa } else { xb })
}

/// Width and gap searches run on a coarser mesh (Z₀ ≈0.35 % below the default mesh's):
/// four times cheaper per step; the result is then reported on the default mesh.
pub const SYNTH_MESH: Mesh = Mesh { divisions: 8.0, ratio: 1.3 };

/// εeff needs only a coarse mesh: the discretisation errors of the two capacitances
/// cancel in their ratio (±0.05 % against a fine mesh, where `Z₀` is off ≈1 %).
pub const EFF_MESH: Mesh = Mesh { divisions: 5.0, ratio: 1.4 };

/// Sets the `dk_eff` of every routable layer whose dielectrics the stackup gives from a
/// field solution for a `width` trace: microstrip under air and solder mask, stripline in
/// unlike prepreg and core. Layers without that data keep theirs. Returns the layers set.
pub fn derive_dk_eff(stackup: &mut Stackup, width: Coord) -> Vec<LayerId> {
    let mut set = Vec::new();
    for id in stackup.ids().collect::<Vec<_>>() {
        if stackup.layer(id).kind == crate::layer::LayerKind::Plane {
            continue;
        }
        let Some(g) = LayerGeometry::of(stackup, id) else { continue };
        let er0 = g.below[0].1;
        let homogeneous = g.top_plane && g.below.iter().chain(&g.above).all(|s| (s.1 - er0).abs() < 1e-9);
        let eff = if homogeneous {
            // A homogeneous stripline is pure TEM: εeff is εr exactly.
            er0
        } else {
            match g.cross_section(width, None) {
                Some(cs) => cs.line(EFF_MESH).er_eff,
                None => continue,
            }
        };
        stackup.layer_mut(id).dk_eff = Some((eff * 1000.0).round() / 1000.0);
        set.push(id);
    }
    set
}

/// Impedance targets of a net class: single-ended `Z₀` and differential `Zdiff` (Ω).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Targets {
    /// Single-ended impedance.
    pub z0: Option<f64>,
    /// Differential impedance.
    pub z_diff: Option<f64>,
}

/// A layer rule sized for impedance targets, with what it achieves.
#[derive(Clone, Debug, PartialEq)]
pub struct SolvedRule {
    /// The rule (width and gap solved, clearance unchanged).
    pub rule: crate::rules::LayerRule,
    /// Single-ended impedance at the solved width.
    pub z0: f64,
    /// Differential impedance at the solved width and gap (pairs only).
    pub z_diff: Option<f64>,
    /// Compromises made (fab minimums, conflicting targets).
    pub notes: Vec<String>,
}

/// Sizes `rule` on a layer for `targets`. The width comes from `Z₀` (or stays, unless the
/// pair needs it), the gap from `Zdiff` at that width; a gap the fab cannot make
/// (below `min_gap`) is held at `min_gap` and the width solved for `Zdiff` instead, so the
/// differential target wins over the single-ended one. `keep_width` / `keep_gap` hold
/// explicitly given values. Widths and gaps are multiples of `step` and never below
/// `min_width` / `min_gap`.
pub fn solve_rule(
    g: &LayerGeometry,
    rule: crate::rules::LayerRule,
    targets: Targets,
    (min_width, min_gap): (Coord, Coord),
    (keep_width, keep_gap): (bool, bool),
    step: Coord,
) -> Option<SolvedRule> {
    let um = |v: Coord| v as f64 / 1000.0;
    let mut notes = Vec::new();
    let mut r = rule;
    if let (Some(z), false) = (targets.z0, keep_width) {
        match g.width_for(z, step) {
            Some(w) if w >= min_width => r.trace_width = w,
            Some(w) => {
                notes.push(format!("{z} Ω needs {} µm, below the {} µm minimum", um(w), um(min_width)));
                r.trace_width = min_width;
            }
            None => notes.push(format!("{z} Ω is out of reach (10 µm – 5 mm); width kept")),
        }
    }
    let mut z_diff = None;
    if let Some(zd) = targets.z_diff {
        if !keep_gap {
            let gap = g.gap_for(r.trace_width, zd, step).filter(|&s| s >= min_gap);
            match gap {
                Some(s) => r.diff_pair_gap = Some(s),
                None if !keep_width => {
                    let s = r.diff_pair_gap.unwrap_or(min_gap).max(min_gap);
                    r.diff_pair_gap = Some(s);
                    match g.pair_width_for(s, zd, step) {
                        Some(w) if w >= min_width => {
                            if targets.z0.is_some() {
                                notes.push(format!(
                                    "{zd} Ω differential needs {} µm traces at the {} µm gap; single-ended target missed",
                                    um(w),
                                    um(s)
                                ));
                            }
                            r.trace_width = w;
                        }
                        _ => notes.push(format!("{zd} Ω differential is out of reach at a {} µm gap", um(s))),
                    }
                }
                None => notes.push(format!("{zd} Ω differential needs a gap below {} µm", um(min_gap))),
            }
        } else if !keep_width {
            let s = r.diff_pair_gap.unwrap_or(min_gap);
            match g.pair_width_for(s, zd, step) {
                Some(w) if w >= min_width => r.trace_width = w,
                _ => notes.push(format!("{zd} Ω differential is out of reach at the given {} µm gap", um(s))),
            }
        }
        z_diff = r.diff_pair_gap.and_then(|s| g.pair(r.trace_width, s)).map(|p| p.z_diff);
    }
    let z0 = g.line(r.trace_width)?.z0;
    Some(SolvedRule { rule: r, z0, z_diff, notes })
}

/// One net class on one routable layer: what its rule gives electrically.
#[derive(Clone, Debug, PartialEq, serde::Serialize)]
pub struct ReportRow {
    /// Class name.
    pub class: String,
    /// Layer name.
    pub layer: String,
    /// Nets in the class.
    pub nets: usize,
    /// Differential pairs routed with the class's rules.
    pub pairs: usize,
    /// Trace width (µm).
    pub trace_width_um: f64,
    /// Single-ended impedance (Ω).
    pub z0: f64,
    /// Effective dielectric constant of a single trace.
    pub er_eff: f64,
    /// Single-ended delay (ps/mm).
    pub ps_per_mm: f64,
    /// Pair gap (µm), for classes that route pairs.
    pub diff_pair_gap_um: Option<f64>,
    /// Differential impedance (Ω), for classes that route pairs.
    pub z_diff: Option<f64>,
    /// The class's single-ended target (Ω).
    pub target_z0: Option<f64>,
    /// The class's differential target (Ω).
    pub target_z_diff: Option<f64>,
    /// A target is missed by more than [`OFF_TARGET`].
    pub off_target: bool,
}

/// Relative miss at which a class is reported off target (fabricators quote ±10 %).
pub const OFF_TARGET: f64 = 0.10;

/// What every class in use gives on every routable layer whose dielectrics the stackup
/// describes: impedance, εeff and delay of its width, and for classes that route pairs the
/// differential impedance at its gap. Solved in parallel; identical geometries once.
pub fn class_report(board: &crate::board::Board) -> Vec<ReportRow> {
    use rayon::prelude::*;
    use std::collections::{BTreeMap, HashMap};
    let st = board.stackup();
    let rules = &board.rules;
    let mut nets: BTreeMap<crate::ids::NetClassId, usize> = BTreeMap::new();
    for (_, n) in board.nets() {
        *nets.entry(n.class).or_default() += 1;
    }
    let mut pairs: BTreeMap<crate::ids::NetClassId, usize> = BTreeMap::new();
    for (_, p) in board.diff_pairs() {
        *pairs.entry(p.class.unwrap_or(board.net(p.p).class)).or_default() += 1;
    }
    // Geometries per routable layer, with the dielectrics as quoted and, for each rise time
    // a class in use gives, at its knee frequency (classes with a rise time are judged
    // there, as they are sized).
    let mut rises: Vec<Option<u64>> = vec![None];
    for (cid, class) in rules.classes() {
        let used = nets.contains_key(&cid) || pairs.contains_key(&cid);
        if let Some(t) = class.rise_time_ps.filter(|_| used) {
            if !rises.contains(&Some(t.to_bits())) {
                rises.push(Some(t.to_bits()));
            }
        }
    }
    let mut geoms: Vec<(LayerId, LayerGeometry)> = Vec::new();
    let mut geom_rise: Vec<Option<u64>> = Vec::new();
    for &rise in &rises {
        let at = rise.map(|t| st.at_frequency(crate::loss::knee_ghz(f64::from_bits(t))));
        let s = at.as_ref().unwrap_or(st);
        for l in st.routable().iter() {
            if let Some(g) = LayerGeometry::of(s, l) {
                geoms.push((l, g));
                geom_rise.push(rise);
            }
        }
    }
    // (class, layer, width, gap if pairs) for every class in use.
    let mut jobs = Vec::new();
    for (cid, class) in rules.classes() {
        let (n, p) = (nets.get(&cid).copied().unwrap_or(0), pairs.get(&cid).copied().unwrap_or(0));
        if n == 0 && p == 0 {
            continue;
        }
        let rise = class.rise_time_ps.map(f64::to_bits);
        for (gi, (l, _)) in geoms.iter().enumerate().filter(|(gi, _)| geom_rise[*gi] == rise) {
            let r = class.rule(*l);
            let gap = r.diff_pair_gap.filter(|_| p > 0 || class.diff_impedance.is_some());
            jobs.push((cid, n, p, gi, r.trace_width, gap));
        }
    }
    let mut keys: Vec<(usize, Coord, Option<Coord>)> = jobs.iter().map(|j| (j.3, j.4, j.5)).collect();
    keys.sort_unstable();
    keys.dedup();
    type Solved = (Option<LineImpedance>, Option<PairImpedance>);
    let solved: HashMap<(usize, Coord, Option<Coord>), Solved> = keys
        .par_iter()
        .map(|&(gi, w, gap)| {
            let g = &geoms[gi].1;
            ((gi, w, gap), (g.line(w), gap.and_then(|s| g.pair(w, s))))
        })
        .collect();
    let um = |v: Coord| v as f64 / 1000.0;
    let miss =
        |z: Option<f64>, t: Option<f64>| matches!((z, t), (Some(z), Some(t)) if ((z - t) / t).abs() > OFF_TARGET);
    jobs.into_iter()
        .filter_map(|(cid, n, p, gi, w, gap)| {
            let (line, pair) = solved[&(gi, w, gap)];
            let line = line?;
            let class = rules.class(cid);
            let z_diff = pair.map(|p| p.z_diff);
            Some(ReportRow {
                class: class.name.clone(),
                layer: st.layer(geoms[gi].0).name.clone(),
                nets: n,
                pairs: p,
                trace_width_um: um(w),
                z0: line.z0,
                er_eff: line.er_eff,
                ps_per_mm: line.ps_per_mm,
                diff_pair_gap_um: gap.map(um),
                z_diff,
                target_z0: class.impedance,
                target_z_diff: class.diff_impedance,
                off_target: miss(Some(line.z0), class.impedance) || miss(z_diff, class.diff_impedance),
            })
        })
        .collect()
}

/// Complete elliptic integral of the first kind `K(k)` from `k` and `k' = √(1 − k²)`
/// (passed separately so values near 1 keep their precision), by the AGM.
pub fn ellip_k(kp: f64) -> f64 {
    let (mut a, mut b) = (1.0f64, kp);
    for _ in 0..64 {
        let (an, bn) = ((a + b) / 2.0, (a * b).sqrt());
        if (an - bn).abs() <= 1e-16 * an {
            a = an;
            break;
        }
        (a, b) = (an, bn);
    }
    std::f64::consts::PI / (2.0 * a)
}

/// Exact closed forms for zero-thickness lines, used to check the solver.
pub mod exact {
    use super::ellip_k;
    use std::f64::consts::PI;

    /// Impedance of free space (Ω).
    const ETA0: f64 = 376.730_313_668;

    /// Centred stripline, zero thickness, width `w`, plane spacing `b` (Cohn, 1954):
    /// `Z₀ = (η₀ / 4√εr) · K(k) / K(k')`, `k = sech(πw / 2b)`.
    pub fn stripline(w: f64, b: f64, er: f64) -> f64 {
        let x = PI * w / (2.0 * b);
        let (k, kp) = (1.0 / x.cosh(), x.tanh());
        ETA0 / (4.0 * er.sqrt()) * ellip_k(kp) / ellip_k(k)
    }

    /// Edge-coupled centred stripline, zero thickness (Cohn, 1955): `(Z_even, Z_odd)` with
    /// `Z = (η₀ / 4√εr) · K(k') / K(k)`, `k_e = tanh(πw/2b) tanh(π(w+s)/2b)`,
    /// `k_o = tanh(πw/2b) coth(π(w+s)/2b)`.
    pub fn coupled_stripline(w: f64, s: f64, b: f64, er: f64) -> (f64, f64) {
        let a = (PI * w / (2.0 * b)).tanh();
        let c = (PI * (w + s) / (2.0 * b)).tanh();
        let z = |k: f64| {
            let kp = (1.0 - k * k).sqrt();
            ETA0 / (4.0 * er.sqrt()) * ellip_k(k) / ellip_k(kp)
        };
        (z(a * c), z(a / c))
    }

    /// Microstrip, zero thickness, width `w` over height `h` (Hammerstad & Jensen, 1980;
    /// ≈0.01 % in vacuum, ≈0.2 % in εeff): `(Z₀, εeff)`.
    pub fn microstrip(w: f64, h: f64, er: f64) -> (f64, f64) {
        let u = w / h;
        let f = 6.0 + (2.0 * PI - 6.0) * (-(30.666 / u).powf(0.7528)).exp();
        let z_air = ETA0 / (2.0 * PI) * (f / u + (1.0 + (2.0 / u).powi(2)).sqrt()).ln();
        let a = 1.0
            + ((u.powi(4) + (u / 52.0).powi(2)) / (u.powi(4) + 0.432)).ln() / 49.0
            + (1.0 + (u / 18.1).powi(3)).ln() / 18.7;
        let b = 0.564 * ((er - 0.9) / (er + 3.0)).powf(0.053);
        let eff = (er + 1.0) / 2.0 + (er - 1.0) / 2.0 * (1.0 + 10.0 / u).powf(-a * b);
        (z_air / eff.sqrt(), eff)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: f64, b: f64, rel: f64) -> bool {
        ((a - b) / b).abs() <= rel
    }

    const MIL: f64 = 25.4e-6;
    /// Zero-thickness strips have an r^-1/2 edge singularity (error O(h)): finer edges.
    const FINE: Mesh = Mesh { divisions: 100.0, ratio: 1.2 };

    /// A zero-thickness strip `w` wide, `h` over the bottom plane.
    fn strip(w: f64, h: f64) -> Conductor {
        Conductor { x0: -w / 2.0, x1: w / 2.0, y0: h, y1: h }
    }

    #[test]
    fn elliptic_k() {
        // K(0) = π/2; K(1/√2) = Γ(1/4)² / (4√π) = 1.854 074 677 3…
        assert!((ellip_k(1.0) - std::f64::consts::FRAC_PI_2).abs() < 1e-15);
        assert!((ellip_k(0.5f64.sqrt()) - 1.854_074_677_301_372).abs() < 1e-12);
    }

    #[test]
    fn stripline_matches_cohn() {
        for &(w, b) in &[(5.0, 20.0), (10.0, 20.0), (20.0, 15.0)] {
            let (w, b) = (w * MIL, b * MIL);
            let cs = CrossSection {
                slabs: vec![Slab { thickness: b / 2.0, er: 4.0 }, Slab { thickness: b / 2.0, er: 4.0 }],
                top_plane: true,
                conductors: vec![strip(w, b / 2.0)],
            };
            let l = cs.line(FINE);
            let want = exact::stripline(w, b, 4.0);
            assert!(close(l.z0, want, 0.01), "w {w} b {b}: {} vs {want}", l.z0);
            assert!(close(l.er_eff, 4.0, 1e-9));
        }
    }

    #[test]
    fn coupled_stripline_matches_cohn() {
        let (w, s, b) = (5.0 * MIL, 5.0 * MIL, 20.0 * MIL);
        let cs = CrossSection {
            slabs: vec![Slab { thickness: b / 2.0, er: 3.5 }, Slab { thickness: b / 2.0, er: 3.5 }],
            top_plane: true,
            conductors: vec![
                Conductor { x0: s / 2.0, x1: s / 2.0 + w, y0: b / 2.0, y1: b / 2.0 },
                Conductor { x0: -s / 2.0 - w, x1: -s / 2.0, y0: b / 2.0, y1: b / 2.0 },
            ],
        };
        let p = cs.pair(FINE);
        let (ze, zo) = exact::coupled_stripline(w, s, b, 3.5);
        assert!(close(p.z_odd, zo, 0.01), "odd {} vs {zo}", p.z_odd);
        assert!(close(p.z_even, ze, 0.01), "even {} vs {ze}", p.z_even);
        assert!(close(p.z_diff, 2.0 * zo, 0.01));
    }

    #[test]
    fn microstrip_matches_hammerstad_jensen() {
        for &(u, er) in &[(0.5, 4.3), (2.0, 4.3), (1.0, 3.0), (4.0, 9.8)] {
            let h = 5.0 * MIL;
            let cs = CrossSection {
                slabs: vec![Slab { thickness: h, er }],
                top_plane: false,
                conductors: vec![strip(u * h, h)],
            };
            let l = cs.line(FINE);
            let (z, eff) = exact::microstrip(u * h, h, er);
            assert!(close(l.z0, z, 0.01), "u {u} er {er}: Z {} vs {z}", l.z0);
            assert!(close(l.er_eff, eff, 0.01), "u {u} er {er}: εeff {} vs {eff}", l.er_eff);
        }
    }

    #[test]
    fn thickness_lowers_impedance_a_little_and_mask_slows_microstrip() {
        let h = 100e-6;
        let mk = |t: f64, mask: bool| {
            let mut slabs = vec![Slab { thickness: h, er: 4.2 }];
            if mask {
                slabs.push(Slab { thickness: t + 20e-6, er: 3.8 });
            }
            CrossSection {
                slabs,
                top_plane: false,
                conductors: vec![Conductor { x0: -90e-6, x1: 90e-6, y0: h, y1: h + t }],
            }
            .line(Mesh::default())
        };
        let (thin, thick, masked) = (mk(0.0, false), mk(35e-6, false), mk(35e-6, true));
        assert!(thick.z0 < thin.z0 && thick.z0 > 0.9 * thin.z0, "{thin:?} {thick:?}");
        assert!(masked.z0 < thick.z0 && masked.er_eff > thick.er_eff, "{masked:?}");
    }

    #[test]
    fn synthesis_finds_the_width_and_gap() {
        let g =
            LayerGeometry { copper: 35_000, below: vec![(100_000, 4.2)], above: vec![], top_plane: false, mask: None };
        let w = g.width_for(50.0, 1_000).unwrap();
        assert!(close(g.line(w).unwrap().z0, 50.0, 0.01), "{w}");
        let s = g.gap_for(w, 90.0, 1_000).unwrap();
        assert!(close(g.pair(w, s).unwrap().z_diff, 90.0, 0.015), "{s}");
        // Tighter coupling, lower differential impedance.
        assert!(g.pair(w, s / 2).unwrap().z_diff < 90.0);
    }

    #[test]
    fn stackup_geometry_and_dk_eff() {
        use crate::layer::{Layer, SolderMask};
        // 4 layers: 0.1 mm prepreg (εr 4.0), 1.2 mm core (εr 4.6), 0.1 mm prepreg.
        let mut st = Stackup::kicad_signal(4);
        for (k, (t, er)) in [(100_000, 4.0), (1_200_000, 4.6), (100_000, 4.0)].into_iter().enumerate() {
            let l = st.layer_mut(LayerId(k as u8));
            l.copper_thickness = Some(35_000);
            l.dielectric_thickness = Some(t);
            l.dielectric_er = Some(er);
        }
        st.solder_mask_top = Some(SolderMask { thickness: 20_000, er: 3.5 });
        // No planes declared: the adjacent copper layers are the references.
        let g0 = LayerGeometry::of(&st, LayerId(0)).unwrap();
        assert_eq!(g0.below, vec![(100_000, 4.0)]);
        assert!(g0.above.is_empty() && !g0.top_plane && g0.mask.is_some());
        let g1 = LayerGeometry::of(&st, LayerId(1)).unwrap();
        assert_eq!(
            (&g1.below[..], &g1.above[..], g1.top_plane),
            (&[(1_200_000, 4.6)][..], &[(100_000, 4.0)][..], true)
        );
        assert!(LayerGeometry::of(&st, LayerId(3)).unwrap().mask.is_none());
        derive_dk_eff(&mut st, 150_000);
        let eff = |k: u8| st.layer(LayerId(k)).dk_eff.unwrap();
        // Microstrip between air and εr; the mask raises it; stripline between the two εr.
        assert!(eff(3) > 2.5 && eff(3) < 4.0 && eff(0) > eff(3), "{} {}", eff(0), eff(3));
        assert!(eff(1) > 4.0 && eff(1) < 4.6, "{}", eff(1));
        // With In1 declared a plane, In2 sees In1 above and nothing below but B.Cu's side:
        // an embedded microstrip (core, In… no: prepreg, then B.Cu as signal copper → surface).
        let mut planes = st.clone();
        planes.layer_mut(LayerId(1)).kind = crate::layer::LayerKind::Plane;
        let f = LayerGeometry::of(&planes, LayerId(0)).unwrap();
        assert_eq!(f.below, vec![(100_000, 4.0)], "F.Cu references In1");
        let g2 = LayerGeometry::of(&planes, LayerId(2)).unwrap();
        assert_eq!(g2.below, vec![(1_200_000, 4.6)], "In2 references In1 (above it), drawn at the bottom");
        assert_eq!(g2.above, vec![(100_000, 4.0), (35_000, 4.0)], "prepreg and B.Cu's copper to the surface");
        assert!(!g2.top_plane && g2.mask.is_none(), "bottom surface, no bottom mask");
        // B.Cu has In1 as its nearest plane, through In2 (signal copper counted as dielectric).
        let b = LayerGeometry::of(&planes, LayerId(3)).unwrap();
        assert_eq!(b.below, vec![(1_200_000, 4.6), (35_000, 4.0), (100_000, 4.0)]);
        // An explicit reference plane wins over the walk.
        let mut own = planes.clone();
        own.layer_mut(LayerId(2)).kind = crate::layer::LayerKind::Signal;
        own.layer_mut(LayerId(3)).reference_plane = Some(LayerId(1));
        assert_eq!(LayerGeometry::of(&own, LayerId(3)).unwrap().below.len(), 3);
        // No dielectric data: left alone.
        let mut bare = Stackup::new(vec![Layer::signal("A"), Layer::signal("B")]);
        assert!(derive_dk_eff(&mut bare, 150_000).is_empty());
    }

    #[test]
    fn rules_are_sized_for_targets_within_fab_limits() {
        use crate::rules::LayerRule;
        let g =
            LayerGeometry { copper: 35_000, below: vec![(100_000, 4.2)], above: vec![], top_plane: false, mask: None };
        let t = Targets { z0: Some(50.0), z_diff: Some(90.0) };
        let s = solve_rule(&g, LayerRule::new(100_000, 100_000), t, (75_000, 75_000), (false, false), 1_000).unwrap();
        assert!(close(s.z0, 50.0, 0.01) && close(s.z_diff.unwrap(), 90.0, 0.015), "{s:?}");
        assert!(s.notes.is_empty());
        // A gap the fab cannot make: held at the minimum, width solved for Zdiff instead.
        let t = Targets { z0: Some(50.0), z_diff: Some(70.0) };
        let s = solve_rule(&g, LayerRule::new(100_000, 100_000), t, (75_000, 150_000), (false, false), 1_000).unwrap();
        assert_eq!(s.rule.diff_pair_gap, Some(150_000));
        assert!(close(s.z_diff.unwrap(), 70.0, 0.015) && s.z0 < 49.0, "{s:?}");
        assert_eq!(s.notes.len(), 1);
        // Out of reach with the width held: said, and the rule kept.
        let t = Targets { z0: None, z_diff: Some(30.0) };
        let s = solve_rule(&g, LayerRule::diff(100_000, 100_000, 100_000), t, (75_000, 75_000), (true, false), 1_000)
            .unwrap();
        assert_eq!((s.rule.trace_width, s.rule.diff_pair_gap), (100_000, Some(100_000)));
        assert!(s.notes[0].contains("30 Ω differential"), "{:?}", s.notes);
        // An explicit width is kept.
        let t = Targets { z0: Some(50.0), z_diff: None };
        let s = solve_rule(&g, LayerRule::new(100_000, 100_000), t, (75_000, 75_000), (true, false), 1_000).unwrap();
        assert_eq!(s.rule.trace_width, 100_000);
    }
}
