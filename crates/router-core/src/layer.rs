//! Copper layers, layer sets and the physical stackup.

use serde::{Deserialize, Serialize};

use crate::units::{Coord, MM};

/// Maximum number of copper layers supported by [`LayerSet`].
pub const MAX_LAYERS: usize = 64;

/// Index of a copper layer in the stackup; 0 is the top (component side) layer.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub struct LayerId(pub u8);

impl LayerId {
    /// The index as `usize`.
    #[inline]
    pub fn idx(self) -> usize {
        self.0 as usize
    }
}

/// A set of copper layers (bitmask; up to [`MAX_LAYERS`]).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct LayerSet(pub u64);

impl LayerSet {
    /// The empty set.
    pub const EMPTY: LayerSet = LayerSet(0);

    /// A set containing a single layer.
    #[inline]
    pub fn single(l: LayerId) -> Self {
        LayerSet(1u64 << l.0)
    }

    /// All layers `0..n`.
    #[inline]
    pub fn all(n: usize) -> Self {
        if n >= 64 { LayerSet(u64::MAX) } else { LayerSet((1u64 << n) - 1) }
    }

    /// The inclusive span `a..=b` (order-insensitive), as used for via spans.
    #[inline]
    pub fn span(a: LayerId, b: LayerId) -> Self {
        let (lo, hi) = (a.0.min(b.0), a.0.max(b.0));
        LayerSet(Self::all(hi as usize + 1).0 & !Self::all(lo as usize).0)
    }

    /// Membership test.
    #[inline]
    pub fn contains(self, l: LayerId) -> bool {
        self.0 & (1u64 << l.0) != 0
    }

    /// Adds a layer.
    #[inline]
    pub fn insert(&mut self, l: LayerId) {
        self.0 |= 1u64 << l.0;
    }

    /// Removes a layer.
    #[inline]
    pub fn remove(&mut self, l: LayerId) {
        self.0 &= !(1u64 << l.0);
    }

    /// Set union.
    #[inline]
    pub fn union(self, o: LayerSet) -> LayerSet {
        LayerSet(self.0 | o.0)
    }

    /// Set intersection.
    #[inline]
    pub fn intersection(self, o: LayerSet) -> LayerSet {
        LayerSet(self.0 & o.0)
    }

    /// `true` when empty.
    #[inline]
    pub fn is_empty(self) -> bool {
        self.0 == 0
    }

    /// Number of layers in the set.
    #[inline]
    pub fn count(self) -> u32 {
        self.0.count_ones()
    }

    /// Lowest (top-most) layer in the set.
    #[inline]
    pub fn first(self) -> Option<LayerId> {
        (!self.is_empty()).then(|| LayerId(self.0.trailing_zeros() as u8))
    }

    /// Highest (bottom-most) layer in the set.
    #[inline]
    pub fn last(self) -> Option<LayerId> {
        (!self.is_empty()).then(|| LayerId(63 - self.0.leading_zeros() as u8))
    }

    /// Iterates layers from top to bottom.
    pub fn iter(self) -> impl Iterator<Item = LayerId> {
        let mut bits = self.0;
        std::iter::from_fn(move || {
            if bits == 0 {
                return None;
            }
            let i = bits.trailing_zeros();
            bits &= bits - 1;
            Some(LayerId(i as u8))
        })
    }
}

impl FromIterator<LayerId> for LayerSet {
    fn from_iter<I: IntoIterator<Item = LayerId>>(iter: I) -> Self {
        let mut s = LayerSet::EMPTY;
        for l in iter {
            s.insert(l);
        }
        s
    }
}

/// Electrical role of a copper layer.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum LayerKind {
    /// Routing layer.
    Signal,
    /// Solid reference / power plane (no routing).
    Plane,
    /// Routing layer that also carries plane fills.
    Mixed,
}

/// Default effective dielectric constant used when the stackup does not provide one.
pub const DEFAULT_DK_EFF: f64 = 4.0;

/// Speed of light in vacuum, in millimeters per picosecond.
pub const C_MM_PER_PS: f64 = 0.299_792_458;

/// One copper layer of the stackup.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Layer {
    /// Layer name as used by the EDA tool (e.g. `F.Cu`, `In2.Cu`).
    pub name: String,
    /// Electrical role.
    pub kind: LayerKind,
    /// Effective dielectric constant seen by a trace on this layer (microstrip vs stripline).
    pub dk_eff: Option<f64>,
    /// The plane layer that provides this layer's return path.
    pub reference_plane: Option<LayerId>,
    /// For planes: the net the plane is tied to (e.g. `GND`).
    pub plane_net: Option<String>,
    /// Distance from this layer to the next one down (nm): the dielectric between them,
    /// plus half of each copper layer when the stackup gives copper thickness. Unknown
    /// gaps share the rest of the board thickness equally.
    #[serde(default)]
    pub thickness_below: Option<Coord>,
    /// Copper thickness of this layer (nm), when the stackup gives it.
    #[serde(default)]
    pub copper_thickness: Option<Coord>,
    /// Thickness of the dielectric alone between this layer and the next one down (nm).
    #[serde(default)]
    pub dielectric_thickness: Option<Coord>,
    /// Relative permittivity of that dielectric (thickness-weighted over its plies).
    #[serde(default)]
    pub dielectric_er: Option<f64>,
    /// Loss tangent (Df) of that dielectric (thickness-weighted over its plies).
    #[serde(default)]
    pub dielectric_df: Option<f64>,
}

/// A solder-mask coating over an outer layer.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct SolderMask {
    /// Thickness (nm).
    pub thickness: Coord,
    /// Relative permittivity.
    pub er: f64,
}

impl Layer {
    /// A signal layer with no electrical metadata.
    pub fn signal(name: impl Into<String>) -> Self {
        Layer {
            name: name.into(),
            kind: LayerKind::Signal,
            dk_eff: None,
            reference_plane: None,
            plane_net: None,
            thickness_below: None,
            copper_thickness: None,
            dielectric_thickness: None,
            dielectric_er: None,
            dielectric_df: None,
        }
    }

    /// A plane layer tied to `net`.
    pub fn plane(name: impl Into<String>, net: Option<&str>) -> Self {
        Layer {
            name: name.into(),
            kind: LayerKind::Plane,
            dk_eff: None,
            reference_plane: None,
            plane_net: net.map(str::to_owned),
            thickness_below: None,
            copper_thickness: None,
            dielectric_thickness: None,
            dielectric_er: None,
            dielectric_df: None,
        }
    }

    /// Builder: sets the effective dielectric constant.
    pub fn with_dk(mut self, dk_eff: f64) -> Self {
        self.dk_eff = Some(dk_eff);
        self
    }

    /// Builder: sets the thickness of the dielectric below this layer (to the next copper).
    pub fn with_thickness_below(mut self, t: Coord) -> Self {
        self.thickness_below = Some(t);
        self
    }

    /// Builder: sets the reference plane.
    pub fn with_reference(mut self, plane: LayerId) -> Self {
        self.reference_plane = Some(plane);
        self
    }

    /// `true` if traces may be routed on this layer.
    #[inline]
    pub fn is_routable(&self) -> bool {
        matches!(self.kind, LayerKind::Signal | LayerKind::Mixed)
    }

    /// Effective Dk, falling back to [`DEFAULT_DK_EFF`].
    #[inline]
    pub fn effective_dk(&self) -> f64 {
        self.dk_eff.unwrap_or(DEFAULT_DK_EFF)
    }

    /// Propagation delay per millimeter on this layer: `sqrt(Dk_eff) / c`.
    #[inline]
    pub fn ps_per_mm(&self) -> f64 {
        self.effective_dk().sqrt() / C_MM_PER_PS
    }
}

/// Default finished board thickness when the stackup does not give one (1.6 mm).
pub const DEFAULT_BOARD_THICKNESS: Coord = 1_600_000;

/// The ordered copper stackup (index 0 = top).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Stackup {
    layers: Vec<Layer>,
    /// Finished board thickness (nm), used for unknown dielectric gaps.
    #[serde(default)]
    board_thickness: Option<Coord>,
    /// Dielectric constant seen by a via barrel (defaults to the largest layer Dk_eff).
    #[serde(default)]
    via_dk: Option<f64>,
    /// Frequency the dielectrics' εr are quoted at (GHz; default 1 GHz).
    #[serde(default)]
    dk_frequency_ghz: Option<f64>,
    /// RMS roughness of the copper foil (µm), for conductor loss; unset is smooth.
    #[serde(default)]
    copper_roughness_um: Option<f64>,
    /// Solder mask over the top layer.
    #[serde(default)]
    pub solder_mask_top: Option<SolderMask>,
    /// Solder mask over the bottom layer.
    #[serde(default)]
    pub solder_mask_bottom: Option<SolderMask>,
}

impl Stackup {
    /// Creates a stackup.
    ///
    /// # Panics
    /// If `layers` is empty, has more than [`MAX_LAYERS`] entries, or repeats a name.
    pub fn new(layers: Vec<Layer>) -> Self {
        assert!(!layers.is_empty() && layers.len() <= MAX_LAYERS, "1..=64 copper layers required");
        for (i, l) in layers.iter().enumerate() {
            assert!(layers[..i].iter().all(|o| o.name != l.name), "duplicate layer name {}", l.name);
        }
        Stackup {
            layers,
            board_thickness: None,
            via_dk: None,
            dk_frequency_ghz: None,
            copper_roughness_um: None,
            solder_mask_top: None,
            solder_mask_bottom: None,
        }
    }

    /// A plain all-signal stackup with the KiCad naming convention (`F.Cu`, `In1.Cu`, …, `B.Cu`).
    pub fn kicad_signal(n: usize) -> Self {
        assert!(n >= 1);
        let names = (0..n).map(|i| match i {
            0 => "F.Cu".to_owned(),
            i if i == n - 1 => "B.Cu".to_owned(),
            i => format!("In{i}.Cu"),
        });
        Stackup::new(names.map(Layer::signal).collect())
    }

    /// Number of copper layers.
    #[inline]
    pub fn len(&self) -> usize {
        self.layers.len()
    }

    /// Always `false` (a stackup has at least one layer).
    #[inline]
    pub fn is_empty(&self) -> bool {
        self.layers.is_empty()
    }

    /// Layer metadata.
    #[inline]
    pub fn layer(&self, id: LayerId) -> &Layer {
        &self.layers[id.idx()]
    }

    /// Mutable layer metadata (layer count and order cannot change).
    #[inline]
    pub fn layer_mut(&mut self, id: LayerId) -> &mut Layer {
        &mut self.layers[id.idx()]
    }

    /// Looks a layer up by name.
    pub fn by_name(&self, name: &str) -> Option<LayerId> {
        self.layers.iter().position(|l| l.name == name).map(|i| LayerId(i as u8))
    }

    /// All layer ids, top to bottom.
    pub fn ids(&self) -> impl Iterator<Item = LayerId> + '_ {
        (0..self.layers.len()).map(|i| LayerId(i as u8))
    }

    /// Top layer.
    #[inline]
    pub fn top(&self) -> LayerId {
        LayerId(0)
    }

    /// Bottom layer.
    #[inline]
    pub fn bottom(&self) -> LayerId {
        LayerId((self.layers.len() - 1) as u8)
    }

    /// All layers.
    #[inline]
    pub fn all(&self) -> LayerSet {
        LayerSet::all(self.layers.len())
    }

    /// Layers on which traces may be routed.
    pub fn routable(&self) -> LayerSet {
        self.ids().filter(|&l| self.layer(l).is_routable()).collect()
    }

    /// Mirrors a layer through the board thickness (top ↔ bottom), used when a footprint is
    /// placed on the back side.
    #[inline]
    pub fn flip(&self, l: LayerId) -> LayerId {
        LayerId((self.layers.len() - 1 - l.idx()) as u8)
    }

    /// Mirrors every layer of a set (see [`Stackup::flip`]).
    pub fn flip_set(&self, s: LayerSet) -> LayerSet {
        s.iter().map(|l| self.flip(l)).collect()
    }

    /// Propagation delay in picoseconds of a trace of `length` nm on layer `l`.
    #[inline]
    pub fn trace_delay_ps(&self, l: LayerId, length: f64) -> f64 {
        self.layer(l).ps_per_mm() * length / MM as f64
    }

    /// Propagation delay of a straight segment of integer length on layer `l`.
    #[inline]
    pub fn segment_delay_ps(&self, l: LayerId, a: crate::geom::Point, b: crate::geom::Point) -> f64 {
        self.trace_delay_ps(l, a.dist(b))
    }

    /// Converts a delay budget back into a physical length on layer `l` (nm).
    #[inline]
    pub fn length_for_delay(&self, l: LayerId, ps: f64) -> Coord {
        (ps / self.layer(l).ps_per_mm() * MM as f64).round() as Coord
    }

    /// Finished board thickness (nm).
    pub fn board_thickness(&self) -> Coord {
        self.board_thickness.unwrap_or(DEFAULT_BOARD_THICKNESS)
    }

    /// Sets the finished board thickness.
    pub fn set_board_thickness(&mut self, t: Option<Coord>) {
        self.board_thickness = t;
    }

    /// Loss tangent of the dielectric a trace on `l` runs in: the mean of the dielectrics
    /// next to it that the stackup describes (below, and above for inner layers), else
    /// `loss::DEFAULT_DF` (FR4).
    pub fn loss_tangent(&self, l: LayerId) -> f64 {
        let below = self.layer(l).dielectric_df.filter(|_| l != self.bottom());
        let above = (l.0 > 0).then(|| self.layer(LayerId(l.0 - 1)).dielectric_df).flatten();
        match (below, above) {
            (Some(a), Some(b)) if l != self.top() && l != self.bottom() => (a + b) / 2.0,
            (Some(a), _) | (_, Some(a)) => a,
            _ => crate::loss::DEFAULT_DF,
        }
    }

    /// Dielectric constant of a via barrel's surroundings.
    pub fn via_dk(&self) -> f64 {
        self.via_dk.unwrap_or_else(|| self.layers.iter().map(Layer::effective_dk).fold(DEFAULT_DK_EFF, f64::max))
    }

    /// A copy with one Dk on every layer and in the via barrels: its delays are lengths
    /// (copper plus barrels) at one velocity, for matching in length.
    pub fn uniform(&self, dk: f64) -> Stackup {
        let mut s = self.clone();
        for l in &mut s.layers {
            l.dk_eff = Some(dk);
        }
        s.via_dk = Some(dk);
        s
    }

    /// Sets the via barrel Dk.
    pub fn set_via_dk(&mut self, dk: Option<f64>) {
        self.via_dk = dk;
    }

    /// Sets the frequency the dielectrics' εr are quoted at (GHz).
    pub fn set_dk_frequency_ghz(&mut self, f: Option<f64>) {
        self.dk_frequency_ghz = f;
    }

    /// Sets the copper foil's RMS roughness (µm).
    pub fn set_copper_roughness_um(&mut self, r: Option<f64>) {
        self.copper_roughness_um = r;
    }

    /// The copper foil's RMS roughness (µm), where given.
    pub fn copper_roughness_um(&self) -> Option<f64> {
        self.copper_roughness_um
    }

    /// Frequency the dielectrics' εr are quoted at (GHz).
    pub fn dk_frequency_ghz(&self) -> f64 {
        self.dk_frequency_ghz.unwrap_or(crate::loss::DEFAULT_DK_FREQUENCY_GHZ)
    }

    /// This stackup with every dielectric's εr moved to `f_ghz` (`loss::dk_at`, with the
    /// dielectric's own loss tangent, else `loss::DEFAULT_DF`). Effective Dk given
    /// outright (`dk_eff`) and solder mask are left as they are.
    pub fn at_frequency(&self, f_ghz: f64) -> Stackup {
        let f0 = self.dk_frequency_ghz();
        let mut out = self.clone();
        for l in &mut out.layers {
            if let Some(er) = l.dielectric_er {
                l.dielectric_er =
                    Some(crate::loss::dk_at(er, l.dielectric_df.unwrap_or(crate::loss::DEFAULT_DF), f0, f_ghz));
            }
        }
        out.dk_frequency_ghz = Some(f_ghz);
        out
    }

    /// The planes carrying the return current of a trace on `l`: its own `reference_plane`
    /// when declared, else the nearest `Plane` / `Mixed` layer above and below (one for a
    /// microstrip, two for a stripline). Empty when the stackup declares no planes.
    pub fn return_planes(&self, l: LayerId) -> Vec<LayerId> {
        if let Some(r) = self.layer(l).reference_plane {
            return vec![r];
        }
        let plane = |i: usize| matches!(self.layers[i].kind, LayerKind::Plane | LayerKind::Mixed);
        let i = l.idx();
        let above = (0..i).rev().find(|&k| plane(k));
        let below = (i + 1..self.layers.len()).find(|&k| plane(k));
        above.into_iter().chain(below).map(|k| LayerId(k as u8)).collect()
    }

    /// `true` if a signal changing from layer `a` to `b` keeps a return plane: the return
    /// current then flows on through the antipad wall and needs no stitching via. With no
    /// planes declared nothing is known, and every change counts as a change of reference.
    pub fn shares_return_plane(&self, a: LayerId, b: LayerId) -> bool {
        let (ra, rb) = (self.return_planes(a), self.return_planes(b));
        a == b || ra.iter().any(|p| rb.contains(p))
    }

    /// What the stackup misses of the usual objectives for signal integrity and EMC (Ott,
    /// *EMC Engineering* pp 677–678; Sierra Circuits stack-up guide pp 20–26): every signal
    /// layer next to a plane, no two signal layers next to each other (broadside coupling),
    /// power planes next to a ground plane, a symmetric build (warp) and an even layer
    /// count. Advice, never an error: many good boards trade some of these away.
    pub fn advice(&self) -> Vec<String> {
        let n = self.layers.len();
        let mut out = Vec::new();
        if n < 2 {
            return out;
        }
        let plane = |i: usize| matches!(self.layers[i].kind, LayerKind::Plane | LayerKind::Mixed);
        let name = |i: usize| self.layers[i].name.as_str();
        if n % 2 == 1 {
            out.push(format!(
                "{n} copper layers: an odd count builds unbalanced (warp) and costs as much as {}",
                n + 1
            ));
        }
        if !(0..n).any(plane) {
            out.push("no plane layers: traces have no defined reference (impedance and return paths)".into());
            return out;
        }
        for i in 0..n {
            if plane(i) {
                continue;
            }
            let next_to = |j: Option<usize>| j.is_some_and(plane);
            if !next_to(i.checked_sub(1)) && !next_to((i + 1 < n).then_some(i + 1)) {
                out.push(format!("{} has no plane next to it: its return path is loose", name(i)));
            }
            // Two signal layers couple broadside only when they sit closer to each other
            // than to their planes; a thick core between them decouples them (with the
            // stackup's thicknesses known; without them, assume they couple).
            let z = |k: usize| self.layer_z(LayerId(k as u8));
            let to_plane = |k: usize| (0..n).filter(|&j| plane(j)).map(|j| (z(j) - z(k)).abs()).min().unwrap_or(0);
            let known = self.layers[i].thickness_below.is_some();
            let coupled = !known || i + 1 >= n || (z(i + 1) - z(i)).abs() < 2 * to_plane(i).max(to_plane(i + 1));
            if i + 1 < n && !plane(i + 1) && coupled {
                out.push(format!(
                    "{} and {} are adjacent signal layers: route them orthogonally (broadside coupling)",
                    name(i),
                    name(i + 1)
                ));
            }
        }
        let ground = |i: usize| {
            self.layers[i].plane_net.as_deref().is_some_and(|p| {
                let p = p.to_ascii_uppercase();
                p.contains("GND") || p.contains("VSS") || p.contains("GROUND")
            })
        };
        for (i, l) in self.layers.iter().enumerate() {
            if l.kind == LayerKind::Plane && l.plane_net.is_some() && !ground(i) {
                let beside = [i.checked_sub(1), (i + 1 < n).then_some(i + 1)].into_iter().flatten().any(ground);
                if !beside {
                    out.push(format!(
                        "power plane {} has no ground plane next to it: little plane capacitance",
                        name(i)
                    ));
                }
            }
        }
        let mirrored_kinds = (0..n / 2).all(|i| plane(i) == plane(n - 1 - i));
        let mirrored_gaps = (0..n.saturating_sub(1) / 2).all(|i| {
            match (self.layers[i].thickness_below, self.layers[n - 2 - i].thickness_below) {
                (Some(a), Some(b)) => (a - b).abs() * 10 <= a.max(b),
                _ => true,
            }
        });
        if !mirrored_kinds || !mirrored_gaps {
            out.push("the stackup is not symmetric about its centre: it may warp".into());
        }
        out
    }

    /// Length of via barrel left unused (nm): the barrel spans `span`, the signal enters and
    /// leaves it on `used`; the longer of the two ends beyond the outermost used layers is
    /// the stub. `0` when nothing uses the via.
    pub fn via_stub(&self, span: LayerSet, used: LayerSet) -> Coord {
        let (Some(s0), Some(s1), Some(u0), Some(u1)) = (span.first(), span.last(), used.first(), used.last()) else {
            return 0;
        };
        (self.layer_z(s1) - self.layer_z(u1.min(s1))).max(self.layer_z(u0.max(s0)) - self.layer_z(s0)).max(0)
    }

    /// Depth of a layer below the top copper (nm). Gaps without a known
    /// `thickness_below` share what is left of the board thickness equally.
    pub fn layer_z(&self, l: LayerId) -> Coord {
        let n = self.layers.len();
        if n < 2 {
            return 0;
        }
        let gaps = &self.layers[..n - 1];
        let known: Coord = gaps.iter().filter_map(|x| x.thickness_below).sum();
        let unknown = gaps.iter().filter(|x| x.thickness_below.is_none()).count() as Coord;
        let share = if unknown > 0 { (self.board_thickness() - known).max(0) / unknown } else { 0 };
        gaps.iter().take(l.idx()).map(|x| x.thickness_below.unwrap_or(share)).sum()
    }

    /// Propagation delay of a via barrel between layers `a` and `b` (ps):
    /// `|z(a) − z(b)| · sqrt(Dk_via) / c`.
    pub fn via_delay_ps(&self, a: LayerId, b: LayerId) -> f64 {
        let len = (self.layer_z(a) - self.layer_z(b)).abs() as f64;
        len / MM as f64 * self.via_dk().sqrt() / C_MM_PER_PS
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_uniform_stackup_measures_length_at_one_velocity() {
        let mut st = Stackup::new(vec![Layer::signal("F.Cu"), Layer::signal("In1.Cu"), Layer::signal("B.Cu")]);
        st.layer_mut(LayerId(0)).dk_eff = Some(3.0);
        st.layer_mut(LayerId(1)).dk_eff = Some(4.0);
        let u = st.uniform(3.0);
        let (a, b) = (LayerId(0), LayerId(1));
        assert_eq!(u.layer(a).ps_per_mm(), u.layer(b).ps_per_mm());
        // Barrels at the same rate: delay / rate is the barrel length.
        let mm = (u.layer_z(a) - u.layer_z(b)).abs() as f64 / 1e6;
        assert!((u.via_delay_ps(a, b) / u.layer(a).ps_per_mm() - mm).abs() < 1e-9);
        assert_ne!(st.layer(a).ps_per_mm(), st.layer(b).ps_per_mm());
    }

    #[test]
    fn stackup_advice_names_what_a_build_misses() {
        // A good six-layer build: S / GND / S / S / PWR / S with mirrored kinds.
        let six = Stackup::new(vec![
            Layer::signal("F.Cu"),
            Layer::plane("In1.Cu", Some("GND")),
            Layer::signal("In2.Cu"),
            Layer::signal("In3.Cu"),
            Layer::plane("In4.Cu", Some("VDD")),
            Layer::signal("B.Cu"),
        ]);
        let a = six.advice();
        assert!(a.iter().any(|m| m.contains("In2.Cu and In3.Cu are adjacent")), "{a:?}");
        assert!(a.iter().any(|m| m.contains("power plane In4.Cu has no ground plane")), "{a:?}");
        assert!(!a.iter().any(|m| m.contains("symmetric") || m.contains("no plane next")), "{a:?}");
        // Four signal layers, no planes.
        assert_eq!(Stackup::kicad_signal(4).advice().len(), 1);
        // S / S / GND: odd, a signal layer with no plane beside it, lopsided.
        let three = Stackup::new(vec![Layer::signal("A"), Layer::signal("B"), Layer::plane("C", Some("GND"))]);
        let a = three.advice();
        assert!(a.iter().any(|m| m.starts_with("3 copper layers")), "{a:?}");
        assert!(a.iter().any(|m| m.starts_with("A has no plane")), "{a:?}");
        assert!(a.iter().any(|m| m.contains("not symmetric")), "{a:?}");
    }

    #[test]
    fn via_stubs_are_the_unused_barrel_beyond_the_used_layers() {
        // Four layers, 1.6 mm, dielectrics 0.2 / 1.2 / 0.2 mm.
        let mut st = Stackup::kicad_signal(4);
        st.layer_mut(LayerId(0)).thickness_below = Some(200_000);
        st.layer_mut(LayerId(1)).thickness_below = Some(1_200_000);
        st.layer_mut(LayerId(2)).thickness_below = Some(200_000);
        let all = st.all();
        let set = |ls: &[u8]| ls.iter().map(|&l| LayerId(l)).collect::<LayerSet>();
        assert_eq!(st.via_stub(all, set(&[0, 3])), 0);
        // F.Cu → In1.Cu on a through via: 1.4 mm of barrel below In1.
        assert_eq!(st.via_stub(all, set(&[0, 1])), 1_400_000);
        // In1 → In2: 0.2 mm above and below; the longer end counts.
        assert_eq!(st.via_stub(all, set(&[1, 2])), 200_000);
        // A blind via F.Cu–In1.Cu used on both: no stub.
        assert_eq!(st.via_stub(set(&[0, 1]), set(&[0, 1])), 0);
        assert_eq!(st.via_stub(all, LayerSet::EMPTY), 0);
    }

    #[test]
    fn layer_changes_that_keep_a_return_plane() {
        // F / GND / In2 / In3 / PWR / B: microstrips over one plane, striplines between two.
        let st = Stackup::new(vec![
            Layer::signal("F.Cu"),
            Layer::plane("GND", Some("GND")),
            Layer::signal("In2.Cu"),
            Layer::signal("In3.Cu"),
            Layer::plane("PWR", Some("VDD")),
            Layer::signal("B.Cu"),
        ]);
        let l = LayerId;
        assert_eq!(st.return_planes(l(0)), [l(1)]);
        assert_eq!(st.return_planes(l(2)), [l(1), l(4)]);
        // Over and under one plane: the return current goes through the antipad wall.
        assert!(st.shares_return_plane(l(0), l(2)));
        assert!(st.shares_return_plane(l(3), l(5)));
        // Top to bottom changes plane (GND to PWR): a stitching via (or capacitor) is due.
        assert!(!st.shares_return_plane(l(0), l(5)));
        // A declared reference wins: In2 over GND only, In3 over PWR only.
        let mut st = st;
        st.layer_mut(l(2)).reference_plane = Some(l(1));
        st.layer_mut(l(3)).reference_plane = Some(l(4));
        assert!(!st.shares_return_plane(l(2), l(3)));
        // No planes declared: nothing is known, so every change counts.
        let bare = Stackup::kicad_signal(4);
        assert!(!bare.shares_return_plane(l(0), l(1)));
    }

    #[test]
    fn via_barrel_delay() {
        let mut st = Stackup::kicad_signal(6);
        // 1.6 mm over five gaps: 0.32 mm each.
        assert_eq!(st.layer_z(LayerId(0)), 0);
        assert_eq!(st.layer_z(LayerId(2)), 640_000);
        assert_eq!(st.layer_z(LayerId(5)), 1_600_000);
        // A known 0.1 mm prepreg under F.Cu; the rest is shared by the other four gaps.
        st.layer_mut(LayerId(0)).thickness_below = Some(100_000);
        assert_eq!(st.layer_z(LayerId(1)), 100_000);
        assert_eq!(st.layer_z(LayerId(2)), 100_000 + 375_000);
        // Through via at Dk 4: 1.6 mm · 2 / c ≈ 10.67 ps.
        let d = st.via_delay_ps(LayerId(0), LayerId(5));
        assert!((d - 1.6 * 2.0 / C_MM_PER_PS).abs() < 1e-9, "{d}");
        assert_eq!(st.via_delay_ps(LayerId(3), LayerId(3)), 0.0);
        st.set_via_dk(Some(4.41));
        assert!((st.via_delay_ps(LayerId(0), LayerId(1)) - 0.1 * 2.1 / C_MM_PER_PS).abs() < 1e-9);
    }

    #[test]
    fn layer_set_ops() {
        let s = LayerSet::span(LayerId(4), LayerId(1));
        assert_eq!(s.iter().map(|l| l.0).collect::<Vec<_>>(), vec![1, 2, 3, 4]);
        assert_eq!(s.first(), Some(LayerId(1)));
        assert_eq!(s.last(), Some(LayerId(4)));
        assert_eq!(s.count(), 4);
        assert!(s.contains(LayerId(3)) && !s.contains(LayerId(0)));
        let mut t = LayerSet::single(LayerId(0));
        t.insert(LayerId(63));
        assert_eq!(t.last(), Some(LayerId(63)));
        t.remove(LayerId(0));
        assert_eq!(t.count(), 1);
        assert_eq!(LayerSet::all(64).count(), 64);
        assert!(LayerSet::EMPTY.first().is_none());
        assert_eq!(s.intersection(LayerSet::all(3)).count(), 2);
    }

    #[test]
    fn kicad_names_and_flip() {
        let st = Stackup::kicad_signal(6);
        assert_eq!(st.layer(LayerId(0)).name, "F.Cu");
        assert_eq!(st.layer(LayerId(5)).name, "B.Cu");
        assert_eq!(st.by_name("In3.Cu"), Some(LayerId(3)));
        assert_eq!(st.flip(LayerId(0)), LayerId(5));
        assert_eq!(st.flip(LayerId(2)), LayerId(3));
        assert_eq!(st.flip_set(LayerSet::single(LayerId(0))), LayerSet::single(LayerId(5)));
    }

    #[test]
    fn propagation_delay() {
        let st = Stackup::new(vec![
            Layer::signal("F.Cu").with_dk(3.15),
            Layer::plane("In1.Cu", Some("GND")),
            Layer::signal("B.Cu").with_dk(4.2),
        ]);
        // Microstrip: sqrt(3.15)/c = 5.92 ps/mm; stripline: sqrt(4.2)/c = 6.84 ps/mm.
        assert!((st.layer(LayerId(0)).ps_per_mm() - 5.920).abs() < 1e-3);
        assert!((st.layer(LayerId(2)).ps_per_mm() - 6.836).abs() < 1e-3);
        let d = st.trace_delay_ps(LayerId(2), 10.0 * MM as f64);
        assert!((d - 68.36).abs() < 1e-2);
        assert_eq!(st.length_for_delay(LayerId(2), d), 10 * MM);
        assert_eq!(st.routable().iter().count(), 2);
    }
}
