//! Layer-aware design rules.
//!
//! Rules are resolved per `(NetClass, LayerId)`: a net class carries a default
//! [`LayerRule`] plus per-layer overrides, so a DDR net automatically narrows from its
//! microstrip width on `F.Cu` to its stripline width on `In2.Cu` when it changes layer.

use std::collections::HashMap;

use serde::{Deserialize, Serialize};
use slotmap::SlotMap;

use crate::ids::{NetClassId, PadstackId};
use crate::layer::{LayerId, LayerSet, MAX_LAYERS};
use crate::units::Coord;

/// Width / spacing rule for one net class on one layer.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct LayerRule {
    /// Nominal trace width (nm).
    pub trace_width: Coord,
    /// Minimum copper-to-copper clearance to other nets (nm).
    pub clearance: Coord,
    /// Edge-to-edge gap between the two legs of a differential pair (nm).
    pub diff_pair_gap: Option<Coord>,
}

impl LayerRule {
    /// Single-ended rule.
    pub const fn new(trace_width: Coord, clearance: Coord) -> Self {
        LayerRule { trace_width, clearance, diff_pair_gap: None }
    }

    /// Differential rule.
    pub const fn diff(trace_width: Coord, gap: Coord, clearance: Coord) -> Self {
        LayerRule { trace_width, clearance, diff_pair_gap: Some(gap) }
    }
}

/// A named set of layer-aware rules shared by a group of nets.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct NetClass {
    /// Class name (e.g. `DDR_SE_50OHM`).
    pub name: String,
    /// Rule used on layers without an override.
    pub default_rule: LayerRule,
    layer_rules: Vec<Option<LayerRule>>,
    /// Via padstack this class should use when changing layers.
    pub via_padstack: Option<PadstackId>,
    /// Maximum number of vias per connection.
    pub max_vias: Option<u32>,
    /// Maximum uncoupled breakout length for differential pairs (nm).
    pub max_uncoupled_length: Option<Coord>,
    /// Longest via stub allowed (nm): barrel beyond the outermost layer the net uses at a
    /// via (`Stackup::via_stub`). A stub resonates at c / (4 · L · √Dk); keeping that
    /// above about 1.4× the highest frequency of interest gives roughly 0.25 mm at 10 GHz
    /// in FR-4. `None`: unchecked (longer stubs need backdrilling).
    #[serde(default)]
    pub max_via_stub: Option<Coord>,
    /// Teardrops on the class's vias: `Some(true)` asks the EDA tool to generate them
    /// (KiCad: a `(teardrops …)` block on each written via; KiCad builds the copper on
    /// refill). Teardrops never relax annular-ring checks. `None`: no opinion.
    #[serde(default)]
    pub teardrops: Option<bool>,
    /// Crosstalk: longest total run (nm) a net of the class may share side by side with any
    /// one other net, counting segments within `parallel_gap` edge to edge. Coupled noise
    /// grows with that length until it saturates near half a rise time of travel; DRC warns
    /// past it (`drc::parallel_runs`). `None`: unchecked.
    #[serde(default)]
    pub max_parallel_length: Option<Coord>,
    /// Longest straight run (nm) a differential pair of the class may make along a glass
    /// weave axis (0° or 90°): there one leg can lie over glass and the other over resin,
    /// and their velocities differ (fibre-weave skew; `drc::weave_runs`). `None`: unchecked.
    #[serde(default)]
    pub max_weave_run: Option<Coord>,
    /// Distance (nm) from the board edge the class's copper keeps where it can: clocks and
    /// fast nets near the edge radiate (fields fringe past the planes). A preference, not a
    /// clearance: the router prices runs inside it and DRC warns (`drc::edge_margins`), so
    /// nets that start at edge connectors stay routable. `None`: no preference.
    #[serde(default)]
    pub edge_margin: Option<Coord>,
    /// Distance (nm) the class's copper keeps from the edge of its reference plane (a void,
    /// split or plane edge) where it can, beyond the 3 dielectric heights and 1.5 widths
    /// every return-sensitive net keeps (`reference::ReferenceMap`): for the EMC figures
    /// (90 mil, TI; 10H, Russ). Priced, not enforced. `None`: no more.
    #[serde(default)]
    pub reference_margin: Option<Coord>,
    /// Most insertion loss (dB) a net of the class may have at `loss_frequency_ghz` (the
    /// signal's Nyquist frequency), from its routed copper (`crate::loss`). A DRC warning.
    #[serde(default)]
    pub loss_budget_db: Option<f64>,
    /// Frequency (GHz) the loss budget is measured at.
    #[serde(default)]
    pub loss_frequency_ghz: Option<f64>,
    /// Loss (dB) of what the channel has besides board copper (connectors, packages),
    /// counted into the budget.
    #[serde(default)]
    pub loss_fixed_db: Option<f64>,
    /// Loss (dB) per via the net goes through, counted into the budget.
    #[serde(default)]
    pub loss_per_via_db: Option<f64>,
    /// Rise time (ps, 10–90 %) of the class's drivers: stubs off a net's main path longer
    /// than 20 % of it in delay are DRC warnings (`drc::topology_stubs`).
    #[serde(default)]
    pub rise_time_ps: Option<f64>,
    /// Edge-to-edge gap (nm) under which runs count for `max_parallel_length`.
    #[serde(default)]
    pub parallel_gap: Option<Coord>,
    /// Allowed intra-pair skew (ps).
    pub intra_pair_skew_tolerance_ps: Option<f64>,
    /// Allowed intra-pair skew as a length (nm; KiCad `skew (within_diff_pairs)` in mm):
    /// phase matching then matches the legs in KiCad's length model
    /// (`drc::kicad_lengths`) rather than in delay.
    #[serde(default)]
    pub intra_pair_skew_nm: Option<Coord>,
    /// A layer change must have a GND stitching via within this radius (nm).
    pub require_stitching_via_radius: Option<Coord>,
    /// Clearance between the two legs of a pair of this class where they are not running
    /// coupled (fans to pair vias, breakouts); `None`: the pair gap (KiCad's
    /// `AB.isCoupledDiffPair()` clearance rule).
    #[serde(default)]
    pub diff_pair_clearance: Option<Coord>,
    /// Single-ended impedance target (Ω), when the class has one.
    #[serde(default)]
    pub impedance: Option<f64>,
    /// Differential impedance target (Ω), when the class has one.
    #[serde(default)]
    pub diff_impedance: Option<f64>,
    /// The narrowest the class may be routed where its width does not fit (KiCad's
    /// `track_width` `min`); DRC enforces it. `None`: the class width, when class widths
    /// are minimums, else only the fabrication minimum.
    #[serde(default)]
    pub min_trace_width: Option<Coord>,
    /// Layers `min_trace_width` is declared for (`None`: every layer); DRC enforces it only
    /// there (a `(layer outer)` rule says nothing about inner layers).
    #[serde(default)]
    pub min_trace_width_layers: Option<LayerSet>,
    /// Declared limits of the pair gap (KiCad `diff_pair_gap` min / max), unscoped
    /// (`None`) or per layer: what a coupled section's gap must lie within when measuring
    /// uncoupled length. The layer's own entry wins.
    #[serde(default)]
    pub pair_gap_limits: Vec<(Option<LayerId>, Option<Coord>, Option<Coord>)>,
    /// Current the class's nets carry (A): no width the router uses is below what it
    /// needs (IPC-2221, `crate::current`).
    #[serde(default)]
    pub current_a: Option<f64>,
    /// Allowed temperature rise for `current_a` (°C; default `current::DEFAULT_RISE_C`).
    #[serde(default)]
    pub temperature_rise_c: Option<f64>,
    /// Cross-section multiplier (≥ 1) on the class's current widths, under every model
    /// (`current::Sizing::derate`); `None`: 1.
    #[serde(default)]
    pub current_derating: Option<f64>,
    /// Working voltage of the class's nets (V, DC or AC peak, to ground). Nets of classes
    /// that differ by ΔV keep at least the IPC-2221B spacing for ΔV ([`crate::voltage`]);
    /// classes without one count as 0 V when the other has one.
    #[serde(default)]
    pub voltage: Option<f64>,
}

impl NetClass {
    /// Creates a class with the given default rule.
    pub fn new(name: impl Into<String>, default_rule: LayerRule) -> Self {
        NetClass {
            name: name.into(),
            default_rule,
            layer_rules: Vec::new(),
            via_padstack: None,
            max_vias: None,
            max_uncoupled_length: None,
            max_via_stub: None,
            teardrops: None,
            max_parallel_length: None,
            max_weave_run: None,
            edge_margin: None,
            reference_margin: None,
            loss_budget_db: None,
            loss_fixed_db: None,
            loss_per_via_db: None,
            loss_frequency_ghz: None,
            rise_time_ps: None,
            parallel_gap: None,
            intra_pair_skew_tolerance_ps: None,
            intra_pair_skew_nm: None,
            require_stitching_via_radius: None,
            diff_pair_clearance: None,
            impedance: None,
            diff_impedance: None,
            min_trace_width: None,
            min_trace_width_layers: None,
            pair_gap_limits: Vec::new(),
            current_a: None,
            temperature_rise_c: None,
            current_derating: None,
            voltage: None,
        }
    }

    /// Builder: overrides the rule on one layer.
    pub fn with_layer_rule(mut self, layer: LayerId, rule: LayerRule) -> Self {
        self.set_layer_rule(layer, rule);
        self
    }

    /// Overrides the rule on one layer.
    pub fn set_layer_rule(&mut self, layer: LayerId, rule: LayerRule) {
        assert!(layer.idx() < MAX_LAYERS);
        if self.layer_rules.len() <= layer.idx() {
            self.layer_rules.resize(layer.idx() + 1, None);
        }
        self.layer_rules[layer.idx()] = Some(rule);
    }

    /// The rule in effect on `layer`.
    #[inline]
    pub fn rule(&self, layer: LayerId) -> LayerRule {
        self.layer_rules.get(layer.idx()).copied().flatten().unwrap_or(self.default_rule)
    }

    /// The declared (min, max) of the pair gap on `layer` (see `pair_gap_limits`).
    pub fn pair_gap_range(&self, layer: LayerId) -> (Option<Coord>, Option<Coord>) {
        let find = |l: Option<LayerId>| self.pair_gap_limits.iter().find(|e| e.0 == l).map(|e| (e.1, e.2));
        find(Some(layer)).or_else(|| find(None)).unwrap_or((None, None))
    }

    /// Gap a differential pair of this class keeps on `layer`: its `diff_pair_gap`, else
    /// the class clearance there (all DRC asks between the legs when no gap is declared,
    /// see `Board::required_clearance`), so a pair found by name still routes coupled.
    #[inline]
    pub fn pair_gap(&self, layer: LayerId) -> Coord {
        let r = self.rule(layer);
        r.diff_pair_gap.unwrap_or(r.clearance)
    }

    /// The per-layer override, if one is set.
    #[inline]
    pub fn layer_override(&self, layer: LayerId) -> Option<LayerRule> {
        self.layer_rules.get(layer.idx()).copied().flatten()
    }

    /// Width the class's current needs on `layer` (0 without a current), drawn wide
    /// enough that a trace etched `limits.etch_tolerance` narrower still carries it.
    pub fn current_width(
        &self,
        stackup: &crate::layer::Stackup,
        layer: LayerId,
        limits: &ManufacturingLimits,
    ) -> Coord {
        self.current_a.map_or(0, |a| {
            let rise = self.temperature_rise_c.unwrap_or(crate::current::DEFAULT_RISE_C);
            let sizing = crate::current::Sizing {
                model: limits.current_model,
                substrate_k: limits.substrate_k,
                derate: self.current_derating.unwrap_or(1.0),
            };
            let w = crate::current::layer_width_by(stackup, layer, a, rise, &sizing);
            let tol = limits.etch_tolerance.clamp(0.0, 0.5);
            ((w as f64 / (1.0 - tol) / 1000.0).ceil() as Coord) * 1000
        })
    }

    /// The narrowest track DRC accepts for this class on `layer`: the declared minimum (at
    /// most the layer's width), or the class width when class widths are minimums; never
    /// below `limits`.
    pub fn required_width(&self, layer: LayerId, width_is_minimum: bool, limits: &ManufacturingLimits) -> Coord {
        let declared = self.min_trace_width.filter(|_| self.min_trace_width_layers.is_none_or(|ls| ls.contains(layer)));
        let own = match declared {
            // A track at the layer's own width is always legal.
            Some(m) => m.min(self.rule(layer).trace_width),
            None if width_is_minimum => self.rule(layer).trace_width,
            None => 0,
        };
        own.max(limits.min_trace_width)
    }

    /// The width the router falls back to on `layer` where the class width does not fit:
    /// the declared minimum, never below the current's need or the fab minimum, never
    /// above the class width. Equal to the class width when there is nothing narrower.
    pub fn narrow_width(&self, stackup: &crate::layer::Stackup, layer: LayerId, limits: &ManufacturingLimits) -> Coord {
        let nominal = self.rule(layer).trace_width.max(limits.min_trace_width);
        match self.min_trace_width {
            Some(m) => m.max(self.current_width(stackup, layer, limits)).max(limits.min_trace_width).min(nominal),
            None => nominal,
        }
    }

    /// Largest clearance this class requires on any layer.
    pub fn max_clearance(&self) -> Coord {
        self.layer_rules.iter().flatten().map(|r| r.clearance).fold(self.default_rule.clearance, Coord::max)
    }

    /// `true` if this class defines a differential-pair gap on any layer.
    pub fn is_differential(&self) -> bool {
        self.default_rule.diff_pair_gap.is_some()
            || self.layer_rules.iter().flatten().any(|r| r.diff_pair_gap.is_some())
    }
}

/// Fabrication-house minimums.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct ManufacturingLimits {
    /// Minimum trace width (nm).
    pub min_trace_width: Coord,
    /// Minimum copper clearance (nm).
    pub min_clearance: Coord,
    /// Minimum finished via drill (nm).
    pub min_via_drill: Coord,
    /// Minimum via annular pad diameter (nm).
    pub min_via_pad: Coord,
    /// Minimum laser microvia drill (nm); applies to vias spanning two adjacent layers.
    pub min_microvia_drill: Coord,
    /// Minimum laser microvia pad diameter (nm).
    pub min_microvia_pad: Coord,
    /// Reject acute trace-to-pad exit angles (acid traps).
    pub enforce_obtuse_pad_exit: bool,
    /// Minimum gap between the walls of two drilled holes, of any nets (nm). Holes that
    /// overlap (co-located vias included) always violate, whatever this is.
    #[serde(default)]
    pub min_hole_to_hole: Coord,
    /// Minimum gap from copper to the wall of a hole of another net, or of an unplated
    /// hole (nm); `0` uses the clearance.
    #[serde(default)]
    pub min_hole_clearance: Coord,
    /// Minimum annular ring of a via, on every layer it has copper: from the drill wall to
    /// the nearest edge of its pad (nm); `0`: unchecked (KiCad `min_via_annular_width`).
    #[serde(default)]
    pub min_annular_ring: Coord,
    /// The same for plated through-hole pads of parts (nm); `0`: unchecked.
    #[serde(default)]
    pub min_pad_annular_ring: Coord,
    /// Largest drilled depth / drill diameter of a mechanically drilled via (through or
    /// buried); `0.0`: unchecked. Standard fab capability is about 10:1 (8:1 for buried
    /// vias); the default, 12:1, is what advanced fabs drill, so only vias no fab builds
    /// are flagged unless a design asks for the standard limit.
    #[serde(default = "default_aspect")]
    pub max_aspect_ratio: f64,
    /// Largest dielectric depth / drill diameter of a laser microvia; `0.0`: unchecked.
    /// About 0.75 preferred, 1.0 the usual maximum.
    #[serde(default = "default_micro_aspect")]
    pub max_microvia_aspect_ratio: f64,
    /// Most microvias stacked on one another (same net, same place, consecutive
    /// dielectrics); `0`: unlimited. Reliability data favours two at most; deeper stacks
    /// need fill and planarisation, or staggering.
    #[serde(default)]
    pub max_stacked_microvias: u32,
    /// Copper plated on via barrels (nm), for their current capacity (IPC-6012 class 3
    /// asks for 25 µm on average, class 2 for 20 µm).
    #[serde(default = "default_plating")]
    pub via_plating: Coord,
    /// How via barrels are rated for current (default IPC-2152's chart).
    #[serde(default)]
    pub via_current_model: crate::current::ViaCurrentModel,
    /// How trace widths are sized for a current (default IPC-2221).
    #[serde(default)]
    pub current_model: crate::current::CurrentModel,
    /// Whether the router prices vias whose plane voids would merge with other nets'
    /// (sidecar `[board] antipad_price`). `None`: only on boards without match groups or
    /// length windows (there it reshuffles routes the delay stages balance).
    #[serde(default)]
    pub antipad_price: Option<bool>,
    /// Substrate thermal conductivity (W/m·K) for IPC-2152 sizing.
    #[serde(default = "default_substrate_k")]
    pub substrate_k: f64,
    /// How much narrower than drawn an etched trace may come out (fraction, e.g. 0.2 for
    /// ±20 %): current-carrying widths are sized for the least-material width. Default 0.
    #[serde(default)]
    pub etch_tolerance: f64,
    /// How far a solder-mask opening extends past its pad (nm; KiCad
    /// `pad_to_mask_clearance`). Default 0: the fab adds its own.
    #[serde(default)]
    pub mask_expansion: Coord,
    /// Narrowest solder-mask web (dam) between openings the fab holds (nm; KiCad
    /// `solder_mask_min_width`). Default 4 mil, green mask (other colours need 5 mil).
    #[serde(default = "default_mask_web")]
    pub min_mask_web: Coord,
    /// Smallest distance from a drilled hole's wall to copper of another net on an inner
    /// layer the fab holds (nm); `0` (default) takes it from the core count
    /// (`drc::drill_to_copper`).
    #[serde(default)]
    pub min_drill_to_copper: Coord,
    /// Most sequential laminations (presses after the first) the build may need
    /// (`drc::lamination_cycles`); `0` (default) means 3.
    #[serde(default)]
    pub max_sequential_laminations: u32,
    /// Copper to board edge the fab requires on inner layers (nm), raising the design's
    /// edge clearance there for the router and DRC (`Board::edge_clearance`); `0`
    /// (default): only the design's, and DRC warns under [`FAB_INNER_EDGE_CLEARANCE`].
    #[serde(default)]
    pub min_inner_edge_clearance: Coord,
    /// The same on outer layers ([`FAB_OUTER_EDGE_CLEARANCE`]).
    #[serde(default)]
    pub min_outer_edge_clearance: Coord,
    /// Vias are filled by default (KiCad `setup` `filling`, sidecar `[board] vias_filled`).
    #[serde(default)]
    pub vias_filled: bool,
    /// Vias are plated over (capped) by default (KiCad `setup` `capping`).
    #[serde(default)]
    pub vias_capped: bool,
    /// Vias are left bare through the top solder mask (not tented) by default (KiCad
    /// `setup` `tenting`, sidecar `[board] vias_tented`).
    #[serde(default)]
    pub vias_open_top: bool,
    /// Vias are left bare through the bottom solder mask by default.
    #[serde(default)]
    pub vias_open_bottom: bool,
    /// Remove vias' non-functional inner pads after routing (`crate::nfp`; sidecar
    /// `[board] remove_unused_pads`).
    #[serde(default)]
    pub remove_unused_pads: bool,
    /// The fabricator rotates the artwork 10–35° on the panel (fibre-weave mitigation), so
    /// no trace runs along the weave (sidecar `[board] weave_rotated`).
    #[serde(default)]
    pub weave_rotated: bool,
}

/// Copper to board edge fabs recommend on inner layers, where delamination starts: 15 mil
/// (Sierra Circuits, *PCB Trace and Space Handbook* pp 8–9).
pub const FAB_INNER_EDGE_CLEARANCE: Coord = 381_000;

/// The same on outer layers: 10 mil (same source).
pub const FAB_OUTER_EDGE_CLEARANCE: Coord = 254_000;

fn default_mask_web() -> Coord {
    101_600
}

fn default_substrate_k() -> f64 {
    crate::current::DEFAULT_SUBSTRATE_K
}

fn default_plating() -> Coord {
    25_000
}

fn default_aspect() -> f64 {
    12.0
}

fn default_micro_aspect() -> f64 {
    1.0
}

impl Default for ManufacturingLimits {
    fn default() -> Self {
        ManufacturingLimits {
            min_trace_width: 75_000,
            min_clearance: 75_000,
            min_via_drill: 150_000,
            min_via_pad: 300_000,
            min_microvia_drill: 75_000,
            min_microvia_pad: 200_000,
            enforce_obtuse_pad_exit: true,
            min_hole_to_hole: 0,
            min_hole_clearance: 0,
            min_annular_ring: 0,
            min_pad_annular_ring: 0,
            max_aspect_ratio: default_aspect(),
            max_microvia_aspect_ratio: default_micro_aspect(),
            max_stacked_microvias: 0,
            via_plating: default_plating(),
            via_current_model: Default::default(),
            current_model: Default::default(),
            antipad_price: None,
            substrate_k: default_substrate_k(),
            etch_tolerance: 0.0,
            mask_expansion: 0,
            min_mask_web: default_mask_web(),
            min_drill_to_copper: 0,
            max_sequential_laminations: 0,
            min_inner_edge_clearance: 0,
            min_outer_edge_clearance: 0,
            vias_filled: false,
            vias_capped: false,
            vias_open_top: false,
            vias_open_bottom: false,
            remove_unused_pads: false,
            weave_rotated: false,
        }
    }
}

/// A clearance between the nets of two classes (or of one class and every class), over
/// the classes' own: crosstalk spacing (high-speed pairs from other signals, clocks from
/// everything).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct ClassClearance {
    /// One class.
    pub a: NetClassId,
    /// The other class; `None`: nets of every class (`a` included).
    pub b: Option<NetClassId>,
    /// Clearance (nm).
    pub clearance: Coord,
    /// Layers it applies on; `None`: all.
    pub layers: Option<LayerSet>,
}

impl ClassClearance {
    /// `true` if it applies between classes `x` and `y` on `layer`.
    pub fn applies(&self, layer: LayerId, x: NetClassId, y: NetClassId) -> bool {
        let pair = |p: NetClassId, q: NetClassId| p == self.a && self.b.is_none_or(|b| b == q);
        self.layers.is_none_or(|ls| ls.contains(layer)) && (pair(x, y) || pair(y, x))
    }
}

/// The clearance pours of some nets keep from other copper (or from some parts' pads).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PourClearance {
    /// Nets whose pours it covers (`None`: every pour).
    pub zone_nets: Option<Vec<crate::ids::NetId>>,
    /// Parts whose pads it covers (`None`: all copper).
    pub components: Option<Vec<crate::ids::ComponentId>>,
    /// Layers (`None`: every layer).
    pub layers: Option<crate::layer::LayerSet>,
    /// Classes of the other item's net (`None`: any).
    #[serde(default)]
    pub item_classes: Option<Vec<NetClassId>>,
    /// Conditions on the other item, any of (all of) (`None`: any item).
    #[serde(default)]
    pub item_conds: Option<Vec<Vec<crate::item_rule::ItemCond>>>,
    /// The clearance (nm).
    pub clearance: Coord,
}

/// Reduced width/clearance allowed inside neck-down regions (BGA courtyards).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct NeckDown {
    /// Minimum trace width inside the region (nm).
    pub trace_width: Coord,
    /// Minimum clearance inside the region (nm).
    pub clearance: Coord,
}

/// All design rules of a board.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Rules {
    classes: SlotMap<NetClassId, NetClass>,
    class_by_name: HashMap<String, NetClassId>,
    default_class: NetClassId,
    /// Fabrication minimums.
    pub limits: ManufacturingLimits,
    /// Neck-down rules applied inside courtyards of components flagged for neck-down.
    pub neckdown: Option<NeckDown>,
    /// Whether vias may be placed inside SMD pads (VIPPO).
    pub allow_via_in_pad: bool,
    /// Copper-to-board-edge clearance (nm).
    pub edge_clearance: Coord,
    /// Whether a net class's trace width is a minimum that DRC enforces (impedance-controlled
    /// designs, the default) or only the width new tracks get (KiCad semantics: only the
    /// fabrication minimum is enforced).
    pub class_width_is_minimum: bool,
    /// Coating and altitude, for voltage spacing on outer layers.
    #[serde(default)]
    pub voltage_env: crate::voltage::VoltageEnvironment,
    /// Clearances between classes over their own (`Rules::clearance` takes the largest).
    #[serde(default)]
    pub class_clearances: Vec<ClassClearance>,
    /// Clearances pours keep (KiCad rules on `A.Type == 'Zone'`): they shape the pour
    /// raster that judges connectivity, never routing. Later entries win.
    #[serde(default)]
    pub pour_clearances: Vec<PourClearance>,
    /// Clearances between items meeting two-item conditions (`.kicad_dru` rules on `A` and
    /// `B`); the last that matches wins. DRC applies them; the router keeps the class
    /// clearances (relaxing its probes with them made negotiation worse).
    #[serde(default)]
    pub pair_rules: Vec<crate::item_rule::PairRule>,
    /// Clearance between pads of one part (KiCad `A.Parent == B.Parent`): the land
    /// pattern's own spacing. Pads are never routed, so only DRC uses it.
    #[serde(default)]
    pub same_part_pad_clearance: Option<Coord>,
    /// Highest frequency of EMC concern (GHz): the perimeter via fence is spaced for it
    /// (`drc::via_fence`). Without it, the knee of the fastest class rise time.
    #[serde(default)]
    pub emc_frequency_ghz: Option<f64>,
}

impl Rules {
    /// Creates a rule set whose default class is `default_class`.
    pub fn new(default_class: NetClass) -> Self {
        let mut classes = SlotMap::with_key();
        let name = default_class.name.clone();
        let id = classes.insert(default_class);
        Rules {
            classes,
            class_by_name: HashMap::from([(name, id)]),
            default_class: id,
            limits: ManufacturingLimits::default(),
            neckdown: None,
            allow_via_in_pad: false,
            edge_clearance: 250_000,
            class_width_is_minimum: true,
            voltage_env: Default::default(),
            class_clearances: Vec::new(),
            pour_clearances: Vec::new(),
            pair_rules: Vec::new(),
            same_part_pad_clearance: None,
            emc_frequency_ghz: None,
        }
    }

    /// Adds (or replaces, by name) a net class.
    pub fn add_class(&mut self, class: NetClass) -> NetClassId {
        if let Some(&id) = self.class_by_name.get(&class.name) {
            self.classes[id] = class;
            return id;
        }
        let name = class.name.clone();
        let id = self.classes.insert(class);
        self.class_by_name.insert(name, id);
        id
    }

    /// The default class.
    #[inline]
    pub fn default_class(&self) -> NetClassId {
        self.default_class
    }

    /// Class by id.
    #[inline]
    pub fn class(&self, id: NetClassId) -> &NetClass {
        &self.classes[id]
    }

    /// Mutable class by id.
    #[inline]
    pub fn class_mut(&mut self, id: NetClassId) -> &mut NetClass {
        &mut self.classes[id]
    }

    /// Class by name.
    pub fn class_by_name(&self, name: &str) -> Option<NetClassId> {
        self.class_by_name.get(name).copied()
    }

    /// All classes in insertion order.
    pub fn classes(&self) -> impl Iterator<Item = (NetClassId, &NetClass)> {
        self.classes.iter()
    }

    /// Required clearance between two classes on a layer (the stricter of the two, never
    /// below the fabrication minimum).
    #[inline]
    pub fn clearance(&self, layer: LayerId, a: NetClassId, b: NetClassId) -> Coord {
        let own = self.classes[a].rule(layer).clearance.max(self.classes[b].rule(layer).clearance);
        self.class_clearances
            .iter()
            .filter(|c| c.applies(layer, a, b))
            .map(|c| c.clearance)
            .fold(own, Coord::max)
            .max(self.limits.min_clearance)
    }

    /// Largest clearance any class requires on any layer — the safe inflation radius for
    /// spatial candidate queries.
    pub fn max_clearance(&self) -> Coord {
        self.classes
            .values()
            .map(NetClass::max_clearance)
            .chain(self.class_clearances.iter().map(|c| c.clearance))
            .fold(self.limits.min_clearance, Coord::max)
            .max(self.max_voltage_spacing())
    }

    /// Spacing two nets of classes `a` and `b` need for the voltage between them
    /// (IPC-2221B); `0` unless either class declares a voltage.
    pub fn voltage_spacing(&self, a: NetClassId, b: NetClassId, external: bool) -> Coord {
        let (va, vb) = (self.classes[a].voltage, self.classes[b].voltage);
        if va.is_none() && vb.is_none() {
            return 0;
        }
        crate::voltage::spacing(va.unwrap_or(0.0) - vb.unwrap_or(0.0), external, self.voltage_env)
    }

    /// Largest voltage spacing any two classes need (outer layers, the larger column).
    pub fn max_voltage_spacing(&self) -> Coord {
        let vs: Vec<f64> = self.classes.values().filter_map(|c| c.voltage).collect();
        if vs.is_empty() {
            return 0;
        }
        let (lo, hi) = vs.iter().fold((0.0f64, 0.0f64), |(lo, hi), &v| (lo.min(v), hi.max(v)));
        crate::voltage::spacing(hi - lo, true, self.voltage_env)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn layer_aware_lookup() {
        let f = LayerId(0);
        let in2 = LayerId(2);
        let mut rules = Rules::new(NetClass::new("DEFAULT", LayerRule::new(120_000, 120_000)));
        let ddr = rules.add_class(
            NetClass::new("DDR_SE_50OHM", LayerRule::new(135_000, 150_000))
                .with_layer_rule(in2, LayerRule::new(95_000, 140_000)),
        );
        let def = rules.default_class();
        assert_eq!(rules.class(ddr).rule(f).trace_width, 135_000);
        assert_eq!(rules.class(ddr).rule(in2).trace_width, 95_000);
        assert_eq!(rules.class(ddr).rule(LayerId(5)).trace_width, 135_000);
        assert_eq!(rules.clearance(in2, def, ddr), 140_000);
        assert_eq!(rules.clearance(f, def, def), 120_000);
        assert_eq!(rules.max_clearance(), 150_000);
        assert_eq!(rules.class_by_name("DDR_SE_50OHM"), Some(ddr));
        assert!(!rules.class(ddr).is_differential());
    }

    #[test]
    fn fabrication_minimum_floors_clearance() {
        let mut rules = Rules::new(NetClass::new("TINY", LayerRule::new(50_000, 10_000)));
        rules.limits.min_clearance = 75_000;
        let d = rules.default_class();
        assert_eq!(rules.clearance(LayerId(0), d, d), 75_000);
    }

    #[test]
    fn replacing_class_by_name_keeps_id() {
        let mut rules = Rules::new(NetClass::new("DEFAULT", LayerRule::new(1, 1)));
        let a = rules.add_class(NetClass::new("X", LayerRule::new(2, 2)));
        let b = rules.add_class(NetClass::new("X", LayerRule::diff(3, 4, 5)));
        assert_eq!(a, b);
        assert!(rules.class(a).is_differential());
        assert_eq!(rules.classes().count(), 2);
    }
}
