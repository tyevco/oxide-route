//! `constraints.toml` sidecar: high-speed rules that KiCad strips from `.dsn` exports.
//!
//! The file is parsed with `deny_unknown_fields`, so a misspelt key (`clearence_nm`) is an
//! error rather than a silently ignored rule. Applying it to a [`Board`] never fails:
//! references to nets, layers or padstacks the board does not have become warnings, so one
//! sidecar can serve several revisions of a design.
//!
//! Net-class membership (an oxide-route extension): `nets = [...]` lists exact names and
//! `net_patterns = [...]` glob patterns (`*`, `?`). Patterns are applied first, then exact
//! names, then the `net_class` of each `[[diff_pairs]]` entry, so the more specific
//! assignment wins.

use std::collections::BTreeMap;
use std::path::Path;

use router_core::board::{MatchGroup, NetKind};
use router_core::ids::{NetClassId, NetId, PadstackId};
use router_core::impedance::{self, LayerGeometry, Targets};
use router_core::layer::{LayerKind, SolderMask};
use router_core::rules::{ClassClearance, LayerRule, ManufacturingLimits, NeckDown, NetClass};
use router_core::units::{Coord, to_um};
use router_core::{Board, LayerId, Point, Polygon, Shape};
use serde::Deserialize;

use crate::error::{Diagnostic, DsnError};

/// Parsed `constraints.toml`.
#[derive(Clone, Debug, Default, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Constraints {
    /// `[board]` fabrication limits.
    #[serde(default)]
    pub board: BoardSection,
    /// `[[stackup.layers]]`.
    #[serde(default)]
    pub stackup: StackupSection,
    /// `[bga.default]` and per-component `[bga.<REFDES>]` fanout settings.
    #[serde(default)]
    pub bga: BTreeMap<String, BgaSection>,
    /// `[net_classes.<NAME>]`.
    #[serde(default)]
    pub net_classes: BTreeMap<String, NetClassSection>,
    /// `[[diff_pairs]]`.
    #[serde(default)]
    pub diff_pairs: Vec<DiffPairSection>,
    /// `[[match_groups]]`.
    #[serde(default)]
    pub match_groups: Vec<MatchGroupSection>,
    /// `[neckdown]`: components whose courtyards are neck-down regions (fine-pitch
    /// connectors and other parts that are not detected as area arrays).
    #[serde(default)]
    pub neckdown: Option<NeckdownSection>,
    /// `[[class_clearance]]`: clearances between classes over their own.
    #[serde(default)]
    pub class_clearance: Vec<ClassClearanceSection>,
    /// `[components.<REFDES>]` (globs: `U*`): per-part settings.
    #[serde(default)]
    pub components: BTreeMap<String, ComponentSection>,
    /// `[[bend_areas]]`: where a flex circuit bends.
    #[serde(default)]
    pub bend_areas: Vec<BendAreaSection>,
    /// `[[partitions]]`: sections of a mixed-signal board.
    #[serde(default)]
    pub partitions: Vec<PartitionSection>,
    /// `[[bridges]]`: where a split ground is joined, for crossings between partitions.
    #[serde(default)]
    pub bridges: Vec<BridgeSection>,
    /// `[[waivers]]`: reviewed exceptions to DRC items.
    #[serde(default)]
    pub waivers: Vec<WaiverSection>,
    /// `[padstacks.<name>]`: per-padstack settings.
    #[serde(default)]
    pub padstacks: BTreeMap<String, PadstackSection>,
    /// `[drc]`: `skip = [...]` checks not to run, `as_errors = [...]` checks whose findings
    /// are violations (names from `router_core::drc::CHECKS`).
    #[serde(default)]
    pub drc: Option<router_core::drc::DrcOptions>,
}

/// `[padstacks.<name>]`: `plane_clearance_nm`, the antipad planes and pours keep from the
/// padstack's copper, for designs whose source carries none (DSN). The void is the larger
/// of it and the pour clearance; one below the class clearance changes nothing and warns.
#[derive(Clone, Debug, Default, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PadstackSection {
    /// Antipad clearance (nm) around the padstack's copper on plane and pour layers.
    pub plane_clearance_nm: Option<Coord>,
}

/// `[[waivers]]`: a reviewed exception. DRC items of `rule` (a warning or violation kind,
/// e.g. `"Corner90"`) on `net` within `radius_mm` (default 0.5) of `at_mm` are listed as
/// waived with `reason` instead of reported. `at_mm` is in the source tool's coordinates,
/// as DRC messages print them (KiCad: y down).
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct WaiverSection {
    /// Rule waived.
    pub rule: router_core::drc::ViolationKind,
    /// Net name.
    pub net: String,
    /// Position (mm, source coordinates).
    pub at_mm: [f64; 2],
    /// Radius around it (mm).
    pub radius_mm: Option<f64>,
    /// Why the item is accepted (required).
    pub reason: String,
}

/// `[[bridges]]`: `name` and `points_mm = [[x, y], …]` (board coordinates): where the
/// sections of a split ground are joined. Signals crossing between partitions are routed
/// over a bridge where they can; DRC warns of crossings elsewhere.
#[derive(Clone, Debug, Default, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BridgeSection {
    /// Name, for reports.
    pub name: String,
    /// Outline vertices (mm).
    pub points_mm: Vec<[f64; 2]>,
}

/// `[[partitions]]`: `name`, `points_mm = [[x, y], …]` (board coordinates, as for bend
/// areas) and `classes`, whose signals are routed only inside it; signals of classes no
/// partition names stay out of every partition. A name covers its `+rules` classes.
#[derive(Clone, Debug, Default, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PartitionSection {
    /// Name, for reports.
    pub name: String,
    /// Outline vertices (mm).
    pub points_mm: Vec<[f64; 2]>,
    /// Classes routed in this section.
    pub classes: Vec<String>,
}

/// `[[bend_areas]]`: `points_mm = [[x, y], …]` in board coordinates (y up, as the reports
/// print them; KiCad's y negated) and `axis_deg`, the direction of the fold line. Vias
/// keep 0.5 mm from it; DRC checks holes, track angles and solid pours across it.
#[derive(Clone, Debug, Default, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BendAreaSection {
    /// Name, for reports.
    pub name: Option<String>,
    /// Outline vertices (mm).
    pub points_mm: Vec<[f64; 2]>,
    /// Direction of the bend axis (degrees from +x).
    #[serde(default)]
    pub axis_deg: f64,
}

/// `[components.<REFDES>]`.
#[derive(Clone, Debug, Default, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ComponentSection {
    /// Power the part dissipates (W): sizes the thermal via array under its exposed pad.
    pub power_w: Option<f64>,
}

/// `[[class_clearance]]`: `classes = ["PCIE", "*"]` keeps nets of class `PCIE` this far
/// from nets of every class; two names apply between those two classes. A name also covers
/// the classes derived from it by KiCad rules (`<name>+rules[k]`).
#[derive(Clone, Debug, Default, PartialEq, Eq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ClassClearanceSection {
    /// Two class names; the second may be `*` (every class).
    pub classes: Vec<String>,
    /// Clearance (nm).
    pub clearance_nm: Coord,
    /// Layers it applies on (default: all).
    #[serde(default)]
    pub layers: Vec<String>,
}

/// `[neckdown]`.
#[derive(Clone, Debug, Default, PartialEq, Eq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct NeckdownSection {
    /// Reference designators (globs: `J4`, `J1?`, `J*`).
    #[serde(default)]
    pub components: Vec<String>,
    /// Neck-down trace width (nm); else `[bga.default]`'s, else the fabrication minimum.
    pub trace_width_nm: Option<Coord>,
    /// Neck-down clearance (nm); else `[bga.default]`'s, else the fabrication minimum.
    pub clearance_nm: Option<Coord>,
}

/// `[board]`.
#[derive(Clone, Debug, Default, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BoardSection {
    /// Minimum trace width (nm).
    pub min_trace_width_nm: Option<Coord>,
    /// Minimum copper clearance (nm).
    pub min_clearance_nm: Option<Coord>,
    /// Minimum via drill (nm).
    pub min_via_drill_nm: Option<Coord>,
    /// Minimum via pad diameter (nm).
    pub min_via_pad_nm: Option<Coord>,
    /// Minimum laser microvia drill (nm).
    pub min_microvia_drill_nm: Option<Coord>,
    /// Minimum laser microvia pad diameter (nm).
    pub min_microvia_pad_nm: Option<Coord>,
    /// Require obtuse trace-to-pad exits.
    pub enforce_obtuse_pad_exit: Option<bool>,
    /// Copper-to-edge clearance (nm).
    pub edge_clearance_nm: Option<Coord>,
    /// Allow vias inside SMD pads (VIPPO).
    pub allow_via_in_pad: Option<bool>,
    /// Minimum gap between hole walls, any nets (nm).
    pub min_hole_to_hole_nm: Option<Coord>,
    /// Minimum via annular ring, every layer (nm).
    pub min_annular_ring_nm: Option<Coord>,
    /// Minimum annular ring of plated through-hole pads (nm).
    pub min_pad_annular_ring_nm: Option<Coord>,
    /// Largest depth / drill of a mechanically drilled via (default 12; standard fabs 10).
    pub max_aspect_ratio: Option<f64>,
    /// Largest dielectric depth / drill of a laser microvia (default 1).
    pub max_microvia_aspect_ratio: Option<f64>,
    /// Most microvias stacked on one another (default: unlimited).
    pub max_stacked_microvias: Option<u32>,
    /// Most sequential laminations the build may need (default 3).
    pub max_sequential_laminations: Option<u32>,
    /// Copper to edge the fab requires on inner layers (nm): the router and DRC keep it.
    pub min_inner_edge_clearance_nm: Option<Coord>,
    /// The same on outer layers (nm).
    pub min_outer_edge_clearance_nm: Option<Coord>,
    /// Vias are filled (IPC-4761); KiCad 9 boards say so per via.
    pub vias_filled: Option<bool>,
    /// Vias are plated over (capped).
    pub vias_capped: Option<bool>,
    /// Vias are covered by solder mask on both sides (`false`: bare on both).
    pub vias_tented: Option<bool>,
    /// Remove vias' non-functional inner pads after routing.
    pub remove_unused_pads: Option<bool>,
    /// The fabricator rotates the artwork 10–35° on the panel: no fibre-weave checks.
    pub weave_rotated: Option<bool>,
    /// Copper plated on via barrels (nm, default 25 µm), for via current capacity.
    pub via_plating_nm: Option<Coord>,
    /// How via barrels are rated for current: `"ipc2152"` (default, IPC-2152's chart) or
    /// `"ipc2221_inner"` (IPC-2221's inner constant, about 0.55× as much).
    pub via_current_model: Option<router_core::current::ViaCurrentModel>,
    /// How trace widths are sized for a current: `"ipc2221"` (default) or `"ipc2152"`
    /// (IPC-2152's chart with plane, board, copper and substrate modifiers; boards smaller
    /// than 76 × 76 mm use IPC-2221's inner relation on every layer).
    pub current_model: Option<router_core::current::CurrentModel>,
    /// Price vias whose plane voids would merge with other nets' (`true`) or never
    /// (`false`). Unset: priced only on boards without match groups or length windows,
    /// where it does not cost delay matching or coupled pairs.
    pub antipad_price: Option<bool>,
    /// Substrate thermal conductivity (W/m·K, default 0.20), for IPC-2152 sizing.
    pub substrate_k_w_mk: Option<f64>,
    /// How much narrower than drawn a trace may etch (fraction, e.g. 0.2): current widths
    /// are sized for the least-material width. Default 0.
    pub etch_tolerance: Option<f64>,
    /// Highest frequency of EMC concern (GHz), for the perimeter via-fence spacing.
    pub emc_frequency_ghz: Option<f64>,
    /// Solder-mask expansion past pads (nm, may be negative).
    pub mask_expansion_nm: Option<Coord>,
    /// Narrowest solder-mask web the fab holds (nm; 4 mil green, 5 mil other colours).
    pub min_mask_web_nm: Option<Coord>,
    /// Smallest drilled-hole-wall to copper distance on inner layers (nm; default from the
    /// core count).
    pub min_drill_to_copper_nm: Option<Coord>,
    /// Outer-layer coating for voltage spacing: `none` (default), `polymer`, `conformal`.
    pub coating: Option<router_core::voltage::Coating>,
    /// Operated above 3050 m: bare outer conductors need more voltage spacing.
    pub above_3050_m: Option<bool>,
}

/// `[stackup]`.
#[derive(Clone, Debug, Default, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct StackupSection {
    /// Layers, top to bottom.
    #[serde(default)]
    pub layers: Vec<StackupLayer>,
    /// Finished board thickness (nm); dielectric gaps without `thickness_nm` share it.
    pub board_thickness_nm: Option<Coord>,
    /// Dielectric constant around via barrels (for via delay).
    pub via_dk: Option<f64>,
    /// Frequency the layers' `dielectric_er` are quoted at (GHz, default 1). Classes with
    /// a `rise_time_ps` are sized for impedance at their knee frequency (0.35 / t_r).
    pub dk_frequency_ghz: Option<f64>,
    /// RMS roughness of the copper foil (µm) for conductor loss (about 2 for standard
    /// foil, under 1 for very-low-profile); unset is smooth.
    pub copper_roughness_um: Option<f64>,
    /// Solder-mask thickness over both outer layers (nm), for impedance.
    pub solder_mask_thickness_nm: Option<Coord>,
    /// Solder-mask εr (default 3.5 when only the thickness is given).
    pub solder_mask_er: Option<f64>,
}

/// Layer type in the sidecar.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum StackupLayerType {
    /// Routing layer.
    Signal,
    /// Plane.
    Plane,
    /// Plane with routing.
    Mixed,
}

/// `[[stackup.layers]]`.
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct StackupLayer {
    /// Layer name (must match the DSN).
    pub name: String,
    /// Layer type.
    #[serde(rename = "type")]
    pub kind: Option<StackupLayerType>,
    /// Effective dielectric constant.
    pub dk_eff: Option<f64>,
    /// Reference plane layer name.
    pub reference_plane: Option<String>,
    /// Net poured on a plane layer.
    pub net: Option<String>,
    /// Dielectric thickness between this layer and the next one down (nm).
    pub thickness_nm: Option<Coord>,
    /// Copper thickness of this layer (nm), for impedance.
    pub copper_thickness_nm: Option<Coord>,
    /// The dielectric alone between this layer and the next (nm), when `thickness_nm` is
    /// copper centre to centre.
    pub dielectric_thickness_nm: Option<Coord>,
    /// εr of the dielectric between this layer and the next one down.
    pub dielectric_er: Option<f64>,
    /// Loss tangent (Df) of that dielectric, for loss budgets.
    pub dielectric_df: Option<f64>,
}

/// BGA fanout style.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum FanoutStyle {
    /// Chosen per array from the geometry and rules: dog-bones where a via fits between
    /// the balls, else via-in-pad microvias when the rules allow vias in pads.
    #[default]
    Auto,
    /// Dog-bone: short trace from the ball to an offset via.
    Dogbone,
    /// Via-in-pad, plated over, with span-limited microvias.
    VippoMicrovia,
}

/// `[bga.<name>]`.
#[derive(Clone, Debug, Default, PartialEq, Eq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BgaSection {
    /// Detect area arrays automatically.
    pub auto_detect: Option<bool>,
    /// Largest pitch treated as a BGA (nm).
    pub max_pitch_nm: Option<Coord>,
    /// Fanout style.
    pub fanout_style: Option<FanoutStyle>,
    /// Padstack for fanout vias.
    pub via_padstack: Option<String>,
    /// Nets dropped straight to planes.
    #[serde(default)]
    pub power_nets: Vec<String>,
    /// Drop power / ground balls before signal fanout.
    pub power_first_plane_drop: Option<bool>,
    /// Neck-down clearance inside the courtyard (nm).
    pub neckdown_clearance_nm: Option<Coord>,
    /// Neck-down trace width inside the courtyard (nm).
    pub neckdown_trace_width_nm: Option<Coord>,
}

/// `[net_classes.<NAME>]`.
#[derive(Clone, Debug, Default, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct NetClassSection {
    /// Default trace width (nm) for layers without an override.
    pub trace_width_nm: Option<Coord>,
    /// Default clearance (nm).
    pub clearance_nm: Option<Coord>,
    /// Default diff-pair gap (nm).
    pub diff_pair_gap_nm: Option<Coord>,
    /// Maximum vias per connection.
    pub max_vias: Option<u32>,
    /// Maximum uncoupled length of a pair (nm).
    pub max_uncoupled_length_nm: Option<Coord>,
    /// Longest via stub allowed (nm).
    pub max_via_stub_nm: Option<Coord>,
    /// Teardrops on the class's vias (written for the EDA tool to generate).
    pub teardrops: Option<bool>,
    /// Longest total run beside any one other net within `parallel_gap_nm` (nm): crosstalk,
    /// warned by DRC.
    pub max_parallel_length_nm: Option<Coord>,
    /// Longest straight run of a differential pair along a glass-weave axis (0°/90°, nm):
    /// longer runs are DRC warnings (fibre-weave skew).
    pub max_weave_run_nm: Option<Coord>,
    /// Distance from the board edge the class keeps where it can (nm): priced by the
    /// router, warned by DRC; nets starting at edge connectors stay routable.
    pub edge_margin_nm: Option<Coord>,
    /// Distance from the edge of the reference plane the class keeps where it can (nm).
    pub reference_margin_nm: Option<Coord>,
    /// Most insertion loss (dB) the class's nets may have at `loss_frequency_ghz`
    /// (DRC warning). Needs `loss_frequency_ghz`.
    pub loss_budget_db: Option<f64>,
    /// Frequency (GHz, usually the Nyquist frequency) the loss budget is measured at.
    pub loss_frequency_ghz: Option<f64>,
    /// Loss (dB) of the channel besides board copper (connectors, packages), counted in.
    pub loss_fixed_db: Option<f64>,
    /// Loss (dB) per via, counted in.
    pub loss_per_via_db: Option<f64>,
    /// Driver rise time (ps): stubs off a net's path over 20 % of it are DRC warnings.
    pub rise_time_ps: Option<f64>,
    /// Edge-to-edge gap under which runs count for `max_parallel_length_nm` (nm; default:
    /// the class clearance's double).
    pub parallel_gap_nm: Option<Coord>,
    /// Allowed intra-pair skew (ps).
    pub intra_pair_skew_tolerance_ps: Option<f64>,
    /// GND stitching via required within this radius of a layer change (nm).
    pub require_stitching_via_radius_nm: Option<Coord>,
    /// Via padstack for the class.
    pub via_padstack: Option<String>,
    /// Single-ended impedance target (Ω): widths are solved per layer from the stackup.
    pub impedance_ohm: Option<f64>,
    /// Differential impedance target (Ω): pair gaps (or widths) solved per layer.
    pub diff_impedance_ohm: Option<f64>,
    /// Narrowest width the router may fall back to where the class width does not fit
    /// (nm); DRC enforces it.
    pub min_trace_width_nm: Option<Coord>,
    /// Current the class's nets carry (A): widths are raised to what IPC-2221 needs.
    pub current_a: Option<f64>,
    /// Allowed temperature rise for `current_a` (°C, default 10).
    pub temperature_rise_c: Option<f64>,
    /// Cross-section multiplier (≥ 1) on current widths, under every model.
    pub current_derating: Option<f64>,
    /// Working voltage (V, DC or AC peak): IPC-2221B spacing to nets at other voltages.
    pub voltage_v: Option<f64>,
    /// Crosstalk spacing as a multiple of the trace width (edge to edge): the class
    /// clearance on each layer is raised to this many of its widths there (2 for Bogatin's
    /// 2W, 3 for the common "3W" taken edge to edge).
    pub clearance_widths: Option<f64>,
    /// Member nets (exact names).
    #[serde(default)]
    pub nets: Vec<String>,
    /// Member nets (glob patterns with `*` and `?`).
    #[serde(default)]
    pub net_patterns: Vec<String>,
    /// Per-layer overrides, keyed by layer name.
    #[serde(default)]
    pub layers: BTreeMap<String, LayerRuleSection>,
}

/// `[net_classes.<NAME>.layers."<LAYER>"]`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LayerRuleSection {
    /// Trace width (nm).
    pub trace_width_nm: Option<Coord>,
    /// Clearance (nm).
    pub clearance_nm: Option<Coord>,
    /// Diff-pair gap (nm).
    pub diff_pair_gap_nm: Option<Coord>,
}

/// `[[diff_pairs]]`.
#[derive(Clone, Debug, PartialEq, Eq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DiffPairSection {
    /// Pair name.
    pub name: String,
    /// Positive net.
    pub p_net: String,
    /// Negative net.
    pub n_net: String,
    /// Class assigned to both nets.
    pub net_class: Option<String>,
}

/// `[[match_groups]]`.
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MatchGroupSection {
    /// Group name.
    pub name: String,
    /// Net whose delay the others match.
    pub reference_net: Option<String>,
    /// Allowed deviation (ps).
    pub tolerance_ps: f64,
    /// Minimum serpentine leg gap as a multiple of the trace width (default 3).
    pub meander_gap_multiplier: Option<f64>,
    /// Member nets.
    pub nets: Vec<String>,
}
/// A sidecar validation failure.
fn bad(what: String) -> Result<(), DsnError> {
    Err(DsnError::Constraints(what))
}

/// `v`, when given, must be positive.
fn positive(name: &str, v: Option<Coord>) -> Result<(), DsnError> {
    match v {
        Some(v) if v <= 0 => bad(format!("{name} must be positive, got {v}")),
        _ => Ok(()),
    }
}

impl BoardSection {
    fn validate(&self) -> Result<(), DsnError> {
        let b = self;
        positive("board.min_trace_width_nm", b.min_trace_width_nm)?;
        positive("board.min_clearance_nm", b.min_clearance_nm)?;
        positive("board.min_via_drill_nm", b.min_via_drill_nm)?;
        positive("board.min_via_pad_nm", b.min_via_pad_nm)?;
        positive("board.min_microvia_drill_nm", b.min_microvia_drill_nm)?;
        positive("board.min_microvia_pad_nm", b.min_microvia_pad_nm)?;
        positive("board.min_annular_ring_nm", b.min_annular_ring_nm)?;
        positive("board.min_pad_annular_ring_nm", b.min_pad_annular_ring_nm)?;
        for (name, v) in
            [("max_aspect_ratio", b.max_aspect_ratio), ("max_microvia_aspect_ratio", b.max_microvia_aspect_ratio)]
        {
            if v.is_some_and(|v| !(v > 0.0 && v <= 100.0)) {
                return bad(format!("board.{name} must be in (0, 100]"));
            }
        }
        if b.substrate_k_w_mk.is_some_and(|k| !(0.05..=5.0).contains(&k)) {
            return bad("board.substrate_k_w_mk must be between 0.05 and 5 W/m·K".into());
        }
        if b.etch_tolerance.is_some_and(|t| t.is_nan() || !(0.0..=0.5).contains(&t)) {
            return bad("board.etch_tolerance must be between 0 and 0.5".into());
        }
        if b.emc_frequency_ghz.is_some_and(|f| !(f > 0.0 && f <= 1000.0)) {
            return bad("board.emc_frequency_ghz must be above 0 and at most 1000".into());
        }
        for (k, v) in [
            ("min_inner_edge_clearance_nm", b.min_inner_edge_clearance_nm),
            ("min_outer_edge_clearance_nm", b.min_outer_edge_clearance_nm),
        ] {
            if v.is_some_and(|t| !(0..=10_000_000).contains(&t)) {
                return bad(format!("board.{k} must be between 0 and 10 mm"));
            }
        }
        if b.min_drill_to_copper_nm.is_some_and(|t| t <= 0 || t > 1_000_000) {
            return bad("board.min_drill_to_copper_nm must be above 0 and at most 1 mm".into());
        }
        if b.min_mask_web_nm.is_some_and(|t| t <= 0 || t > 1_000_000) {
            return bad("board.min_mask_web_nm must be above 0 and at most 1 mm".into());
        }
        if b.mask_expansion_nm.is_some_and(|t| t.abs() > 1_000_000) {
            return bad("board.mask_expansion_nm must be within ±1 mm".into());
        }
        if b.via_plating_nm.is_some_and(|t| t <= 0 || t > 200_000) {
            return bad("board.via_plating_nm must be above 0 and at most 200 µm".into());
        }
        if b.max_stacked_microvias == Some(0) {
            return bad("board.max_stacked_microvias must be at least 1".into());
        }
        if b.edge_clearance_nm.is_some_and(|v| v < 0) {
            return bad("board.edge_clearance_nm must not be negative".into());
        }
        Ok(())
    }
}

impl StackupSection {
    fn validate(&self) -> Result<(), DsnError> {
        positive("stackup.board_thickness_nm", self.board_thickness_nm)?;
        if self.copper_roughness_um.is_some_and(|r| !(0.0..=20.0).contains(&r)) {
            return bad("stackup.copper_roughness_um must be 0 to 20".into());
        }
        if self.dk_frequency_ghz.is_some_and(|f| !(f > 0.0 && f <= 1000.0)) {
            return bad("stackup.dk_frequency_ghz must be above 0 and at most 1000".into());
        }
        if self.via_dk.is_some_and(|dk| !(1.0..=100.0).contains(&dk)) {
            return bad("stackup.via_dk must be between 1 and 100".into());
        }
        for l in &self.layers {
            positive(&format!("stackup layer {}: thickness_nm", l.name), l.thickness_nm)?;
            if l.dk_eff.is_some_and(|dk| !(1.0..=100.0).contains(&dk)) {
                return bad(format!("stackup layer {}: dk_eff must be between 1 and 100", l.name));
            }
            if l.dielectric_df.is_some_and(|df| df.is_nan() || !(0.0..1.0).contains(&df)) {
                return bad(format!("stackup layer {}: dielectric_df must be at least 0 and below 1", l.name));
            }
            if l.dielectric_er.is_some_and(|er| !(1.0..=100.0).contains(&er)) {
                return bad(format!("stackup layer {}: dielectric_er must be between 1 and 100", l.name));
            }
            positive(&format!("stackup layer {}: copper_thickness_nm", l.name), l.copper_thickness_nm)?;
            positive(&format!("stackup layer {}: dielectric_thickness_nm", l.name), l.dielectric_thickness_nm)?;
        }
        positive("stackup.solder_mask_thickness_nm", self.solder_mask_thickness_nm)?;
        if self.solder_mask_er.is_some_and(|er| !(1.0..=100.0).contains(&er)) {
            return bad("stackup.solder_mask_er must be between 1 and 100".into());
        }
        Ok(())
    }
}

impl BgaSection {
    fn validate(&self, name: &str) -> Result<(), DsnError> {
        positive(&format!("bga.{name}.max_pitch_nm"), self.max_pitch_nm)?;
        positive(&format!("bga.{name}.neckdown_clearance_nm"), self.neckdown_clearance_nm)?;
        positive(&format!("bga.{name}.neckdown_trace_width_nm"), self.neckdown_trace_width_nm)?;
        Ok(())
    }
}

impl ComponentSection {
    fn validate(&self, name: &str) -> Result<(), DsnError> {
        if self.power_w.is_some_and(|w| !(w > 0.0 && w <= 1e4)) {
            return bad(format!("components.{name}.power_w must be above 0 and at most 10000 W"));
        }
        Ok(())
    }
}

impl NetClassSection {
    fn validate(&self, name: &str) -> Result<(), DsnError> {
        let c = self;
        for (k, v) in [("impedance_ohm", c.impedance_ohm), ("diff_impedance_ohm", c.diff_impedance_ohm)] {
            if v.is_some_and(|z| !(1.0..=1000.0).contains(&z)) {
                return bad(format!("net_classes.{name}.{k} must be between 1 and 1000 Ω"));
            }
        }
        positive(&format!("net_classes.{name}.trace_width_nm"), c.trace_width_nm)?;
        positive(&format!("net_classes.{name}.min_trace_width_nm"), c.min_trace_width_nm)?;
        if c.current_a.is_some_and(|a| !(a > 0.0 && a <= 100.0)) {
            return bad(format!("net_classes.{name}.current_a must be above 0 and at most 100 A"));
        }
        if c.clearance_widths.is_some_and(|k| !(k > 0.0 && k <= 20.0)) {
            return bad(format!("net_classes.{name}.clearance_widths must be above 0 and at most 20"));
        }
        if c.voltage_v.is_some_and(|v| v.is_nan() || v.abs() > 100_000.0) {
            return bad(format!("net_classes.{name}.voltage_v must be within ±100 kV"));
        }
        if c.current_derating.is_some_and(|d| !(1.0..=10.0).contains(&d)) {
            return bad(format!("net_classes.{name}.current_derating must be between 1 and 10"));
        }
        if c.temperature_rise_c.is_some_and(|t| !(t > 0.0 && t <= 200.0)) {
            return bad(format!("net_classes.{name}.temperature_rise_c must be above 0 and at most 200 °C"));
        }
        positive(&format!("net_classes.{name}.clearance_nm"), c.clearance_nm)?;
        positive(&format!("net_classes.{name}.diff_pair_gap_nm"), c.diff_pair_gap_nm)?;
        positive(&format!("net_classes.{name}.max_uncoupled_length_nm"), c.max_uncoupled_length_nm)?;
        positive(&format!("net_classes.{name}.max_via_stub_nm"), c.max_via_stub_nm)?;
        positive(&format!("net_classes.{name}.max_parallel_length_nm"), c.max_parallel_length_nm)?;
        positive(&format!("net_classes.{name}.max_weave_run_nm"), c.max_weave_run_nm)?;
        positive(&format!("net_classes.{name}.parallel_gap_nm"), c.parallel_gap_nm)?;
        positive(&format!("net_classes.{name}.edge_margin_nm"), c.edge_margin_nm)?;
        positive(&format!("net_classes.{name}.reference_margin_nm"), c.reference_margin_nm)?;
        if [c.loss_fixed_db, c.loss_per_via_db].iter().flatten().any(|d| !(d.is_finite() && *d >= 0.0)) {
            return bad(format!("net_classes.{name}: loss_fixed_db and loss_per_via_db must be at least 0"));
        }
        if c.loss_budget_db.is_some_and(|d| d.is_nan() || d <= 0.0) {
            return bad(format!("net_classes.{name}.loss_budget_db must be positive"));
        }
        if c.loss_frequency_ghz.is_some_and(|f| f.is_nan() || f <= 0.0 || f > 200.0) {
            return bad(format!("net_classes.{name}.loss_frequency_ghz must be above 0 and at most 200"));
        }
        if c.rise_time_ps.is_some_and(|t| t.is_nan() || t <= 0.0 || t > 1e6) {
            return bad(format!("net_classes.{name}.rise_time_ps must be above 0 and at most 1e6"));
        }
        if c.loss_budget_db.is_some() != c.loss_frequency_ghz.is_some() {
            return bad(format!("net_classes.{name}: loss_budget_db and loss_frequency_ghz go together"));
        }
        positive(&format!("net_classes.{name}.require_stitching_via_radius_nm"), c.require_stitching_via_radius_nm)?;
        if c.intra_pair_skew_tolerance_ps.is_some_and(|v| v < 0.0) {
            return bad(format!("net_classes.{name}.intra_pair_skew_tolerance_ps must not be negative"));
        }
        for (layer, r) in &c.layers {
            let at = format!("net_classes.{name}.layers.\"{layer}\"");
            positive(&format!("{at}.trace_width_nm"), r.trace_width_nm)?;
            positive(&format!("{at}.clearance_nm"), r.clearance_nm)?;
            positive(&format!("{at}.diff_pair_gap_nm"), r.diff_pair_gap_nm)?;
        }
        Ok(())
    }
}

impl MatchGroupSection {
    fn validate(&self) -> Result<(), DsnError> {
        if self.tolerance_ps < 0.0 {
            return bad(format!("match group {}: tolerance_ps must not be negative", self.name));
        }
        if self.meander_gap_multiplier.is_some_and(|m| m < 1.0) {
            return bad(format!("match group {}: meander_gap_multiplier must be at least 1", self.name));
        }
        Ok(())
    }
}

/// Resolved BGA fanout settings (for Milestone 3).
#[derive(Clone, Debug, PartialEq)]
pub struct BgaConfig {
    /// Detect area arrays automatically.
    pub auto_detect: bool,
    /// Largest pitch treated as a BGA.
    pub max_pitch: Coord,
    /// Fanout style.
    pub fanout_style: FanoutStyle,
    /// Fanout via padstack (when it exists on the board).
    pub via_padstack: Option<PadstackId>,
    /// Nets dropped to planes (existing ones only).
    pub power_nets: Vec<NetId>,
    /// Drop power / ground balls before signal fanout.
    pub power_first_plane_drop: bool,
    /// Neck-down rule inside the courtyard.
    pub neckdown: Option<NeckDown>,
}

/// Result of [`Constraints::apply`].
#[derive(Clone, Debug, Default)]
pub struct AppliedConstraints {
    /// BGA settings keyed by section name (`default` or a reference designator).
    pub bga: BTreeMap<String, BgaConfig>,
    /// Nets assigned to each class by this sidecar.
    pub class_members: BTreeMap<String, usize>,
    /// References the board could not satisfy, suspicious values, …
    pub warnings: Vec<Diagnostic>,
    /// Rules sized for impedance targets, per class and layer.
    pub impedance: Vec<ImpedanceRow>,
}

/// A class rule sized for its impedance targets on one layer.
#[derive(Clone, Debug, PartialEq)]
pub struct ImpedanceRow {
    /// Class name.
    pub class: String,
    /// Layer name.
    pub layer: String,
    /// Solved trace width (nm).
    pub trace_width: Coord,
    /// Solved pair gap (nm), for a differential target.
    pub diff_pair_gap: Option<Coord>,
    /// Single-ended impedance at that width (Ω).
    pub z0: f64,
    /// Differential impedance at that width and gap (Ω).
    pub z_diff: Option<f64>,
}

/// Default largest BGA pitch (1.27 mm).
pub const DEFAULT_MAX_BGA_PITCH: Coord = 1_270_000;

pub use router_core::item_rule::glob_match;

impl Constraints {
    /// Parses and validates TOML text.
    pub fn from_toml(src: &str) -> Result<Self, DsnError> {
        let c: Constraints = toml::from_str(src).map_err(|e| DsnError::Constraints(e.to_string()))?;
        c.validate()?;
        Ok(c)
    }

    /// Reads a `constraints.toml` file.
    pub fn from_file(path: impl AsRef<Path>) -> Result<Self, DsnError> {
        let path = path.as_ref();
        let src = std::fs::read_to_string(path).map_err(|source| DsnError::Io { path: path.to_owned(), source })?;
        Self::from_toml(&src).map_err(|e| match e {
            DsnError::Constraints(m) => DsnError::Constraints(format!("{}: {m}", path.display())),
            other => other,
        })
    }

    /// Range checks of every section, in file order; the first failure is the error.
    fn validate(&self) -> Result<(), DsnError> {
        self.board.validate()?;
        self.stackup.validate()?;
        for (name, s) in &self.bga {
            s.validate(name)?;
        }
        for (name, c) in &self.components {
            c.validate(name)?;
        }
        for (name, c) in &self.net_classes {
            c.validate(name)?;
        }
        for g in &self.match_groups {
            g.validate()?;
        }
        Ok(())
    }

    /// Applies the sidecar to `board`: fabrication limits, stackup Dk / planes, layer-aware
    /// net classes and their membership, differential pairs, match groups and BGA neck-down.
    pub fn apply(&self, board: &mut Board) -> AppliedConstraints {
        let mut out = AppliedConstraints::default();
        let mut warnings = Vec::new();
        let mut warn = |m: String| warnings.push(Diagnostic::new(m));

        let limits = self.apply_board_section(board, &mut warn);
        self.apply_stackup(board, &mut warn);
        let class_ids = self.apply_net_classes(board, limits, &mut out, &mut warn);
        self.apply_diff_pairs(board, &class_ids, &mut warn);
        self.apply_match_groups(board, &mut warn);
        self.apply_bga(board, limits, &mut out, &mut warn);
        self.apply_class_clearance(board, &mut warn);
        self.apply_bend_areas(board, &mut warn);
        self.apply_partitions(board, &mut warn);
        self.apply_bridges(board, &mut warn);
        self.apply_waivers(board, &mut warn);
        self.apply_padstacks(board, &mut warn);
        if !self.bridges.is_empty() && self.partitions.is_empty() {
            warn("bridges given without [[partitions]]: nothing crosses between sections".into());
        }
        self.apply_neckdown(board, limits, &mut warn);
        self.apply_drc(board, &mut warn);
        out.warnings = warnings;
        out
    }

    /// Applies `[board]` and returns the fabrication limits it leaves.
    fn apply_board_section(&self, board: &mut Board, warn: &mut dyn FnMut(String)) -> ManufacturingLimits {
        let b = &self.board;
        let lim = &mut board.rules.limits;
        lim.min_trace_width = b.min_trace_width_nm.unwrap_or(lim.min_trace_width);
        lim.min_clearance = b.min_clearance_nm.unwrap_or(lim.min_clearance);
        lim.min_via_drill = b.min_via_drill_nm.unwrap_or(lim.min_via_drill);
        lim.min_via_pad = b.min_via_pad_nm.unwrap_or(lim.min_via_pad);
        lim.min_microvia_drill = b.min_microvia_drill_nm.unwrap_or(lim.min_microvia_drill);
        lim.min_microvia_pad = b.min_microvia_pad_nm.unwrap_or(lim.min_microvia_pad);
        lim.enforce_obtuse_pad_exit = b.enforce_obtuse_pad_exit.unwrap_or(lim.enforce_obtuse_pad_exit);
        board.rules.edge_clearance = b.edge_clearance_nm.unwrap_or(board.rules.edge_clearance);
        board.rules.emc_frequency_ghz = b.emc_frequency_ghz.or(board.rules.emc_frequency_ghz);
        board.rules.allow_via_in_pad = b.allow_via_in_pad.unwrap_or(board.rules.allow_via_in_pad);
        board.rules.limits.min_hole_to_hole = b.min_hole_to_hole_nm.unwrap_or(board.rules.limits.min_hole_to_hole);
        // IPC-2152's charts come from boards of 3 × 3 in and more.
        let small_board = {
            let bb = board.outline().bbox();
            bb.width().min(bb.height()) < 76_200_000
        };
        let lim = &mut board.rules.limits;
        lim.min_annular_ring = b.min_annular_ring_nm.unwrap_or(lim.min_annular_ring);
        lim.min_pad_annular_ring = b.min_pad_annular_ring_nm.unwrap_or(lim.min_pad_annular_ring);
        lim.max_aspect_ratio = b.max_aspect_ratio.unwrap_or(lim.max_aspect_ratio);
        lim.max_microvia_aspect_ratio = b.max_microvia_aspect_ratio.unwrap_or(lim.max_microvia_aspect_ratio);
        lim.max_stacked_microvias = b.max_stacked_microvias.unwrap_or(lim.max_stacked_microvias);
        lim.max_sequential_laminations = b.max_sequential_laminations.unwrap_or(lim.max_sequential_laminations);
        lim.min_inner_edge_clearance = b.min_inner_edge_clearance_nm.unwrap_or(lim.min_inner_edge_clearance);
        lim.min_outer_edge_clearance = b.min_outer_edge_clearance_nm.unwrap_or(lim.min_outer_edge_clearance);
        lim.vias_filled = b.vias_filled.unwrap_or(lim.vias_filled);
        lim.vias_capped = b.vias_capped.unwrap_or(lim.vias_capped);
        lim.remove_unused_pads = b.remove_unused_pads.unwrap_or(lim.remove_unused_pads);
        lim.weave_rotated = b.weave_rotated.unwrap_or(lim.weave_rotated);
        if let Some(t) = b.vias_tented {
            lim.vias_open_top = !t;
            lim.vias_open_bottom = !t;
        }
        lim.via_plating = b.via_plating_nm.unwrap_or(lim.via_plating);
        lim.via_current_model = b.via_current_model.unwrap_or(lim.via_current_model);
        lim.substrate_k = b.substrate_k_w_mk.unwrap_or(lim.substrate_k);
        if b.antipad_price.is_some() {
            lim.antipad_price = b.antipad_price;
        }
        if let Some(m) = b.current_model {
            // A smaller board takes IPC-2152's conservative chart (IPC-2221's inner
            // relation on every layer).
            lim.current_model = if m == router_core::current::CurrentModel::Ipc2152 && small_board {
                warn("board.current_model = \"ipc2152\": the board is smaller than 76 × 76 mm, so current widths use IPC-2221's inner relation on every layer (IPC-2152's conservative chart)".into());
                router_core::current::CurrentModel::Ipc2221Internal
            } else {
                m
            };
        }
        lim.mask_expansion = b.mask_expansion_nm.unwrap_or(lim.mask_expansion);
        lim.min_mask_web = b.min_mask_web_nm.unwrap_or(lim.min_mask_web);
        lim.min_drill_to_copper = b.min_drill_to_copper_nm.unwrap_or(lim.min_drill_to_copper);
        lim.etch_tolerance = b.etch_tolerance.unwrap_or(lim.etch_tolerance);
        let env = &mut board.rules.voltage_env;
        env.coating = b.coating.unwrap_or(env.coating);
        env.above_3050_m = b.above_3050_m.unwrap_or(env.above_3050_m);
        board.rules.limits
    }

    /// Applies `[[stackup.layers]]`.
    fn apply_stackup(&self, board: &mut Board, warn: &mut dyn FnMut(String)) {
        let mut seen = Vec::new();
        for (i, l) in self.stackup.layers.iter().enumerate() {
            let Some(id) = board.stackup().by_name(&l.name) else {
                warn(format!("stackup: layer `{}` is not in the design; ignored", l.name));
                continue;
            };
            if id.idx() != i && seen.len() == i {
                warn(format!(
                    "stackup: layer `{}` is listed at position {i} but is layer {} in the design",
                    l.name, id.0
                ));
            }
            seen.push(id);
            let reference = match &l.reference_plane {
                Some(r) => {
                    let found = board.stackup().by_name(r);
                    if found.is_none() {
                        warn(format!("stackup: layer `{}` references unknown plane `{r}`", l.name));
                    }
                    found
                }
                None => None,
            };
            if let Some(net) = l.net.as_ref().filter(|n| board.net_by_name(n).is_none()) {
                warn(format!("stackup: plane `{}` carries net `{net}`, which is not in the design", l.name));
            }
            let layer = board.stackup_mut().layer_mut(id);
            if let Some(kind) = l.kind {
                layer.kind = match kind {
                    StackupLayerType::Signal => LayerKind::Signal,
                    StackupLayerType::Plane => LayerKind::Plane,
                    StackupLayerType::Mixed => LayerKind::Mixed,
                };
            }
            if let Some(dk) = l.dk_eff {
                layer.dk_eff = Some(dk);
            }
            if reference.is_some() {
                layer.reference_plane = reference;
            }
            if let Some(net) = &l.net {
                layer.plane_net = Some(net.clone());
            }
            if l.thickness_nm.is_some() {
                layer.thickness_below = l.thickness_nm;
            }
            layer.copper_thickness = l.copper_thickness_nm.or(layer.copper_thickness);
            layer.dielectric_thickness = l.dielectric_thickness_nm.or(layer.dielectric_thickness);
            layer.dielectric_er = l.dielectric_er.or(layer.dielectric_er);
            layer.dielectric_df = l.dielectric_df.or(layer.dielectric_df);
        }
        if let Some(t) = self.stackup.solder_mask_thickness_nm {
            let mask = Some(SolderMask { thickness: t, er: self.stackup.solder_mask_er.unwrap_or(3.5) });
            board.stackup_mut().solder_mask_top = mask;
            board.stackup_mut().solder_mask_bottom = mask;
        }
        // Dk_eff from a field solution where the sidecar described the dielectrics and gave
        // no `dk_eff` of its own.
        let physical = self.stackup.solder_mask_thickness_nm.is_some()
            || self.stackup.layers.iter().any(|l| l.dielectric_er.is_some() || l.copper_thickness_nm.is_some());
        if physical {
            let explicit: Vec<LayerId> = self
                .stackup
                .layers
                .iter()
                .filter(|l| l.dk_eff.is_some())
                .filter_map(|l| board.stackup().by_name(&l.name))
                .collect();
            let width = board.rules.class(board.rules.default_class()).default_rule.trace_width;
            let mut st = board.stackup().clone();
            impedance::derive_dk_eff(&mut st, width);
            for id in st.ids() {
                if !explicit.contains(&id) {
                    board.stackup_mut().layer_mut(id).dk_eff = st.layer(id).dk_eff;
                }
            }
        }
        if self.stackup.board_thickness_nm.is_some() {
            board.stackup_mut().set_board_thickness(self.stackup.board_thickness_nm);
        }
        if self.stackup.via_dk.is_some() {
            board.stackup_mut().set_via_dk(self.stackup.via_dk);
        }
        if self.stackup.copper_roughness_um.is_some() {
            board.stackup_mut().set_copper_roughness_um(self.stackup.copper_roughness_um);
        }
        if self.stackup.dk_frequency_ghz.is_some() {
            board.stackup_mut().set_dk_frequency_ghz(self.stackup.dk_frequency_ghz);
        }
        if !self.stackup.layers.is_empty() {
            let missing: Vec<String> = board
                .stackup()
                .ids()
                .filter(|id| !seen.contains(id))
                .map(|id| board.stackup().layer(id).name.clone())
                .collect();
            if !missing.is_empty() {
                warn(format!("stackup: no entry for layer(s) {}; they keep their defaults", missing.join(", ")));
            }
        }
    }

    /// Applies `[net_classes.*]`.
    fn apply_net_classes(
        &self,
        board: &mut Board,
        limits: ManufacturingLimits,
        out: &mut AppliedConstraints,
        warn: &mut dyn FnMut(String),
    ) -> BTreeMap<&str, NetClassId> {
        let mut class_ids: BTreeMap<&str, NetClassId> = BTreeMap::new();
        let layer_names: Vec<String> = board.stackup().ids().map(|l| board.stackup().layer(l).name.clone()).collect();
        let mut solved = SolveCache::default();
        for (name, spec) in &self.net_classes {
            let id = class_for(board, name, spec, warn);
            let via = spec.via_padstack.as_ref().and_then(|v| {
                let found = board.padstack_by_name(v);
                if found.is_none() {
                    warn(format!("net class `{name}`: unknown via padstack `{v}`"));
                }
                found
            });
            let mut layer_rules: Vec<(LayerId, LayerRuleSection)> = Vec::new();
            for (lname, r) in &spec.layers {
                match board.stackup().by_name(lname) {
                    Some(l) => layer_rules.push((l, *r)),
                    None => warn(format!("net class `{name}`: layer `{lname}` is not in the design; ignored")),
                }
            }
            let sizing = Sizing {
                name,
                spec,
                id,
                limits,
                layer_names: &layer_names,
                layer_rules: &layer_rules,
                targets: Targets { z0: spec.impedance_ohm, z_diff: spec.diff_impedance_ohm },
            };
            let geoms = sizing.geometries(board);
            let mut unsolved: Vec<String> = Vec::new();
            // Classes a `.kicad_dru` derived from this one take the sidecar's settings too:
            // the sidecar is applied last and wins.
            for cid in std::iter::once(id).chain(derived_classes(board, name)) {
                let class = board.rules.class_mut(cid);
                spec.set_on(class, &layer_rules, via);
                sizing.impedance(class, cid, &geoms, &mut solved, &mut unsolved, out, warn);
            }
            let stackup = board.stackup().clone();
            for cid in std::iter::once(id).chain(derived_classes(board, name)) {
                let lims = board.rules.limits;
                sizing.current_and_spacing(board.rules.class_mut(cid), cid, &stackup, &lims, warn);
            }
            if !unsolved.is_empty() {
                warn(format!(
                    "net class `{name}`: impedance targets not solved on {} (the stackup gives no dielectric \
                     εr / thickness there); widths and gaps kept",
                    unsolved.join(", ")
                ));
            }
            warn_below_fab(board, name, id, limits, warn);
            class_ids.insert(name, id);
        }
        self.assign_members(board, &class_ids, out, warn);
        class_ids
    }

    /// Class membership: patterns, then exact names, then diff pairs (later wins).
    fn assign_members(
        &self,
        board: &mut Board,
        class_ids: &BTreeMap<&str, NetClassId>,
        out: &mut AppliedConstraints,
        warn: &mut dyn FnMut(String),
    ) {
        let all_nets: Vec<(NetId, String)> = board.nets().map(|(id, n)| (id, n.name.clone())).collect();
        let mut assigned: BTreeMap<NetId, &str> = BTreeMap::new();
        for (name, spec) in &self.net_classes {
            for pat in &spec.net_patterns {
                let mut hits = 0;
                for (id, net) in &all_nets {
                    if glob_match(pat, net) {
                        hits += 1;
                        if let Some(prev) = assigned.insert(*id, name).filter(|p| *p != name.as_str()) {
                            warn(format!(
                                "net `{net}` matches patterns of classes `{prev}` and `{name}`; using `{name}`"
                            ));
                        }
                    }
                }
                if hits == 0 {
                    warn(format!("net class `{name}`: pattern `{pat}` matches no net"));
                }
            }
        }
        for (name, spec) in &self.net_classes {
            let unknown: Vec<&str> =
                spec.nets.iter().filter(|n| board.net_by_name(n).is_none()).map(String::as_str).collect();
            if !unknown.is_empty() {
                warn(format!("net class `{name}`: {} unknown net(s) skipped: {}", unknown.len(), unknown.join(", ")));
            }
            for n in &spec.nets {
                if let Some(id) = board.net_by_name(n) {
                    assigned.insert(id, name);
                }
            }
        }
        for dp in &self.diff_pairs {
            let Some(class) = &dp.net_class else { continue };
            if !class_ids.contains_key(class.as_str()) && board.rules.class_by_name(class).is_none() {
                warn(format!("diff pair `{}`: unknown net class `{class}`", dp.name));
                continue;
            }
            for n in [&dp.p_net, &dp.n_net] {
                if let Some(id) = board.net_by_name(n) {
                    assigned.insert(id, class);
                }
            }
        }
        for (net, class) in &assigned {
            let id = class_ids.get(class).copied().or_else(|| board.rules.class_by_name(class)).expect("class exists");
            board.set_net_class(*net, id);
            *out.class_members.entry((*class).to_owned()).or_default() += 1;
        }
    }

    /// Applies `[[diff_pairs]]`.
    fn apply_diff_pairs(
        &self,
        board: &mut Board,
        class_ids: &BTreeMap<&str, NetClassId>,
        warn: &mut dyn FnMut(String),
    ) {
        for dp in &self.diff_pairs {
            let (p, n) = (board.net_by_name(&dp.p_net), board.net_by_name(&dp.n_net));
            let (Some(p), Some(n)) = (p, n) else {
                let missing: Vec<&str> = [(&dp.p_net, p), (&dp.n_net, n)]
                    .into_iter()
                    .filter(|(_, id)| id.is_none())
                    .map(|(name, _)| name.as_str())
                    .collect();
                warn(format!("diff pair `{}` skipped: net(s) {} not in the design", dp.name, missing.join(", ")));
                continue;
            };
            let class =
                dp.net_class.as_deref().and_then(|c| class_ids.get(c).copied().or(board.rules.class_by_name(c)));
            if let Err(e) = board.add_diff_pair(dp.name.clone(), p, n, class) {
                warn(format!("diff pair `{}` skipped: {e}", dp.name));
            }
        }
    }

    /// Applies `[[match_groups]]`.
    fn apply_match_groups(&self, board: &mut Board, warn: &mut dyn FnMut(String)) {
        for g in &self.match_groups {
            let reference = g.reference_net.as_ref().and_then(|r| {
                let id = board.net_by_name(r);
                if id.is_none() {
                    warn(format!("match group `{}`: reference net `{r}` is not in the design", g.name));
                }
                id
            });
            let (nets, unknown): (Vec<_>, Vec<_>) =
                g.nets.iter().map(|n| (n, board.net_by_name(n))).partition(|(_, id)| id.is_some());
            if !unknown.is_empty() {
                let names: Vec<&str> = unknown.iter().map(|(n, _)| n.as_str()).collect();
                warn(format!("match group `{}`: {} unknown net(s) skipped: {}", g.name, names.len(), names.join(", ")));
            }
            let nets: Vec<NetId> = nets.into_iter().filter_map(|(_, id)| id).collect();
            if nets.is_empty() {
                warn(format!("match group `{}` has no member nets in the design; skipped", g.name));
                continue;
            }
            // A sidecar group (in ps: matched in delay) replaces a `.kicad_dru` group of the
            // same name (in mm: matched in length).
            board.match_groups.retain(|m| m.name != g.name);
            board.match_groups.push(MatchGroup {
                name: g.name.clone(),
                reference,
                nets,
                tolerance_ps: g.tolerance_ps,
                meander_gap_multiplier: g.meander_gap_multiplier.unwrap_or(3.0),
                by_length: false,
            });
        }
    }

    /// Applies `[bga.*]`.
    fn apply_bga(
        &self,
        board: &mut Board,
        limits: ManufacturingLimits,
        out: &mut AppliedConstraints,
        warn: &mut dyn FnMut(String),
    ) {
        for (name, s) in &self.bga {
            if name != "default" && board.component_by_refdes(name).is_none() {
                warn(format!("bga.{name}: no component `{name}` in the design"));
            }
            let base = (name != "default").then(|| self.bga.get("default")).flatten();
            let pick = |f: fn(&BgaSection) -> Option<Coord>| f(s).or_else(|| base.and_then(f));
            let neckdown = match (pick(|s| s.neckdown_trace_width_nm), pick(|s| s.neckdown_clearance_nm)) {
                (None, None) => None,
                (w, c) => Some(NeckDown {
                    trace_width: w.unwrap_or(limits.min_trace_width),
                    clearance: c.unwrap_or(limits.min_clearance),
                }),
            };
            if let Some(nd) = neckdown {
                if nd.trace_width < limits.min_trace_width {
                    warn(format!(
                        "bga.{name}: neck-down trace width {} µm is below the fabrication minimum {} µm; \
                         the minimum applies",
                        to_um(nd.trace_width),
                        to_um(limits.min_trace_width)
                    ));
                }
                if nd.clearance < limits.min_clearance {
                    warn(format!(
                        "bga.{name}: neck-down clearance {} µm is below the fabrication minimum {} µm; \
                         the minimum applies",
                        to_um(nd.clearance),
                        to_um(limits.min_clearance)
                    ));
                }
            }
            let via_name = s.via_padstack.as_ref().or_else(|| base.and_then(|b| b.via_padstack.as_ref()));
            let via_padstack = via_name.and_then(|v| {
                let found = board.padstack_by_name(v);
                if found.is_none() {
                    warn(format!("bga.{name}: unknown via padstack `{v}`"));
                }
                found
            });
            let power_names =
                if s.power_nets.is_empty() { base.map_or(&s.power_nets, |b| &b.power_nets) } else { &s.power_nets };
            let mut power_nets = Vec::new();
            for n in power_names {
                match board.net_by_name(n) {
                    Some(id) => {
                        if board.net(id).kind == NetKind::Signal {
                            board.set_net_kind(id, NetKind::Power);
                        }
                        power_nets.push(id);
                    }
                    None => warn(format!("bga.{name}: power net `{n}` is not in the design")),
                }
            }
            if name == "default" {
                board.rules.neckdown = neckdown;
            }
            out.bga.insert(
                name.clone(),
                BgaConfig {
                    auto_detect: s.auto_detect.or_else(|| base.and_then(|b| b.auto_detect)).unwrap_or(true),
                    max_pitch: pick(|s| s.max_pitch_nm).unwrap_or(DEFAULT_MAX_BGA_PITCH),
                    fanout_style: s.fanout_style.or_else(|| base.and_then(|b| b.fanout_style)).unwrap_or_default(),
                    via_padstack,
                    power_nets,
                    power_first_plane_drop: s
                        .power_first_plane_drop
                        .or_else(|| base.and_then(|b| b.power_first_plane_drop))
                        .unwrap_or(true),
                    neckdown,
                },
            );
        }
    }

    /// Applies `[[class_clearance]]`.
    fn apply_class_clearance(&self, board: &mut Board, warn: &mut dyn FnMut(String)) {
        for (k, cc) in self.class_clearance.iter().enumerate() {
            let named = |n: &str| -> Vec<router_core::ids::NetClassId> {
                let prefix = format!("{n}+rules");
                board
                    .rules
                    .classes()
                    .filter(|(_, c)| c.name == n || c.name.starts_with(&prefix))
                    .map(|(id, _)| id)
                    .collect()
            };
            let [a, b] = cc.classes.as_slice() else {
                warn(format!("class_clearance[{k}]: `classes` needs two names (the second may be `*`); ignored"));
                continue;
            };
            let mut layers = router_core::LayerSet::EMPTY;
            for l in &cc.layers {
                match board.stackup().by_name(l) {
                    Some(id) => layers.insert(id),
                    None => warn(format!("class_clearance[{k}]: unknown layer `{l}`")),
                }
            }
            let layers = (!cc.layers.is_empty()).then_some(layers);
            let (xs, ys) = (named(a), if b == "*" { Vec::new() } else { named(b) });
            if xs.is_empty() || (b != "*" && ys.is_empty()) {
                warn(format!("class_clearance[{k}]: no class named `{}`; ignored", if xs.is_empty() { a } else { b }));
                continue;
            }
            for &x in &xs {
                if b == "*" {
                    board.rules.class_clearances.push(ClassClearance {
                        a: x,
                        b: None,
                        clearance: cc.clearance_nm,
                        layers,
                    });
                }
                for &y in &ys {
                    board.rules.class_clearances.push(ClassClearance {
                        a: x,
                        b: Some(y),
                        clearance: cc.clearance_nm,
                        layers,
                    });
                }
            }
        }
    }

    /// Applies `[[bend_areas]]`: flex bends, with a via keepout 0.5 mm beyond them.
    fn apply_bend_areas(&self, board: &mut Board, warn: &mut dyn FnMut(String)) {
        for (k, ba) in self.bend_areas.iter().enumerate() {
            let pts: Vec<Point> = ba
                .points_mm
                .iter()
                .map(|&[x, y]| Point::new((x * 1e6).round() as Coord, (y * 1e6).round() as Coord))
                .collect();
            let Some(outline) = Polygon::try_new(pts) else {
                warn(format!("bend_areas[{k}]: needs three or more points enclosing an area; ignored"));
                continue;
            };
            let name = ba.name.clone().unwrap_or_else(|| format!("bend {}", k + 1));
            let all = board.stackup().all();
            let keepout = router_core::board::Keepout {
                name: Some(name.clone()),
                shape: Shape {
                    core: router_core::geom::Core::Polygon(outline.clone()),
                    inflate: router_core::drc::BEND_HOLE_MARGIN,
                },
                layers: all,
                kind: router_core::board::KeepoutKind::Via,
                holes: Vec::new(),
                net: None,
            };
            if let Err(e) = board.add_keepout(keepout) {
                warn(format!("bend_areas[{k}]: {e}"));
                continue;
            }
            board.bend_areas.push(router_core::board::BendArea {
                name,
                outline,
                axis_mdeg: (ba.axis_deg * 1000.0).round() as i64,
            });
        }
    }

    /// Applies `[[partitions]]`.
    fn apply_partitions(&self, board: &mut Board, warn: &mut dyn FnMut(String)) {
        for (k, pt) in self.partitions.iter().enumerate() {
            let pts: Vec<Point> = pt
                .points_mm
                .iter()
                .map(|&[x, y]| Point::new((x * 1e6).round() as Coord, (y * 1e6).round() as Coord))
                .collect();
            let Some(outline) = Polygon::try_new(pts) else {
                warn(format!("partitions[{k}]: needs three or more points enclosing an area; ignored"));
                continue;
            };
            let mut classes = Vec::new();
            for n in &pt.classes {
                let prefix = format!("{n}+rules");
                let ids: Vec<_> = board
                    .rules
                    .classes()
                    .filter(|(_, c)| &c.name == n || c.name.starts_with(&prefix))
                    .map(|(id, _)| id)
                    .collect();
                if ids.is_empty() {
                    warn(format!("partitions[{k}]: no class named `{n}`"));
                }
                classes.extend(ids);
            }
            board.partitions.push(router_core::board::Partition { name: pt.name.clone(), outline, classes });
        }
    }

    /// Applies `[[bridges]]`: where the sections of a split ground are joined.
    fn apply_bridges(&self, board: &mut Board, warn: &mut dyn FnMut(String)) {
        for (k, br) in self.bridges.iter().enumerate() {
            let pts: Vec<Point> = br
                .points_mm
                .iter()
                .map(|&[x, y]| Point::new((x * 1e6).round() as Coord, (y * 1e6).round() as Coord))
                .collect();
            let Some(outline) = Polygon::try_new(pts) else {
                warn(format!("bridges[{k}]: needs three or more points enclosing an area; ignored"));
                continue;
            };
            board.bridges.push(router_core::board::Bridge { name: br.name.clone(), outline });
        }
    }

    /// Applies `[[waivers]]`: reviewed exceptions to DRC items (positions in the source's
    /// coordinates).
    fn apply_waivers(&self, board: &mut Board, warn: &mut dyn FnMut(String)) {
        for (k, w) in self.waivers.iter().enumerate() {
            if w.reason.trim().is_empty() {
                warn(format!("waivers[{k}]: a waiver needs a reason; ignored"));
                continue;
            }
            if board.net_by_name(&w.net).is_none() {
                warn(format!("waivers[{k}]: no net named {}; it waives nothing", w.net));
            }
            let [x, y] = w.at_mm;
            let y = if board.source_y_down { -y } else { y };
            board.waivers.push(router_core::board::Waiver {
                kind: w.rule,
                net: w.net.clone(),
                at: Point::new((x * 1e6).round() as Coord, (y * 1e6).round() as Coord),
                radius: (w.radius_mm.unwrap_or(0.5).max(0.0) * 1e6).round() as Coord,
                reason: w.reason.clone(),
            });
        }
    }

    /// Applies `[padstacks.<name>]`: antipad clearances for designs whose source has none.
    fn apply_padstacks(&self, board: &mut Board, warn: &mut dyn FnMut(String)) {
        for (name, spec) in &self.padstacks {
            // Every padstack of that name (a source may give several the same one).
            let ids: Vec<_> = board.padstacks().filter(|(_, p)| &p.name == name).map(|(id, _)| id).collect();
            if ids.is_empty() {
                warn(format!("padstacks.{name}: no such padstack; ignored"));
                continue;
            }
            if let Some(c) = spec.plane_clearance_nm {
                let dc = board.rules.class(board.rules.default_class());
                let class = board.stackup().ids().map(|l| dc.rule(l).clearance).min().unwrap_or(0);
                if c <= class {
                    warn(format!(
                        "padstacks.{name}: plane_clearance_nm {c} is not above the default class clearance ({class} nm); the void stays the pour clearance"
                    ));
                }
                for &ps in &ids {
                    board.set_plane_clearance(ps, Some(c));
                }
            }
        }
    }

    /// Applies `[neckdown]`: runs after `[bga.*]`, which may set the neck-down rule.
    fn apply_neckdown(&self, board: &mut Board, limits: ManufacturingLimits, warn: &mut dyn FnMut(String)) {
        if let Some(nd) = &self.neckdown {
            let base = board.rules.neckdown;
            let rule = NeckDown {
                trace_width: nd.trace_width_nm.or(base.map(|b| b.trace_width)).unwrap_or(limits.min_trace_width),
                clearance: nd.clearance_nm.or(base.map(|b| b.clearance)).unwrap_or(limits.min_clearance),
            };
            if base.is_some_and(|b| b != rule) {
                warn(format!(
                    "neckdown: {} µm width / {} µm clearance replace [bga.default]'s (one neck-down rule per board)",
                    to_um(rule.trace_width),
                    to_um(rule.clearance)
                ));
            }
            board.rules.neckdown = Some(rule);
            let comps: Vec<(router_core::ids::ComponentId, String, bool)> =
                board.components().map(|(id, c)| (id, c.refdes.clone(), c.courtyard.is_some())).collect();
            for pat in &nd.components {
                let hits: Vec<_> = comps.iter().filter(|(_, r, _)| glob_match(pat, r)).collect();
                if hits.is_empty() {
                    warn(format!("neckdown: no component matches `{pat}`"));
                }
                for (id, refdes, has_courtyard) in hits {
                    if *has_courtyard {
                        board.set_component_neckdown(*id, true);
                    } else {
                        warn(format!("neckdown: {refdes} has no courtyard; not a neck-down region"));
                    }
                }
            }
        }
        if !self.components.is_empty() {
            let comps: Vec<(router_core::ids::ComponentId, String)> =
                board.components().map(|(id, c)| (id, c.refdes.clone())).collect();
            for (pat, spec) in &self.components {
                let hits: Vec<_> = comps.iter().filter(|(_, r)| glob_match(pat, r)).collect();
                if hits.is_empty() {
                    warn(format!("components: no component matches `{pat}`"));
                }
                for (id, _) in hits {
                    if spec.power_w.is_some() {
                        board.set_component_power(*id, spec.power_w);
                    }
                }
            }
        }
    }

    /// Applies `[drc]`: unknown check names are dropped with a warning.
    fn apply_drc(&self, board: &mut Board, warn: &mut dyn FnMut(String)) {
        if let Some(d) = &self.drc {
            for name in d.unknown_checks() {
                warn(format!("drc: no check named `{name}`"));
            }
            let known = |n: &&String| router_core::drc::CHECKS.iter().any(|c| c.name == n.as_str());
            board.drc.skip.extend(d.skip.iter().filter(known).cloned());
            board.drc.as_errors.extend(d.as_errors.iter().filter(known).cloned());
        }
    }
}

/// Impedance solutions by (layer, rule before, kept width / gap): classes with the same
/// targets on the same layers solve once.
type SolveCache = Vec<((LayerId, LayerRule, (bool, bool)), Option<impedance::SolvedRule>)>;

/// The design's class called `name` (`default` is the default class), else a new one
/// from the section's class-wide values over the default class's.
fn class_for(board: &mut Board, name: &str, spec: &NetClassSection, warn: &mut dyn FnMut(String)) -> NetClassId {
    let existing = board
        .rules
        .class_by_name(name)
        .or_else(|| name.eq_ignore_ascii_case("default").then(|| board.rules.default_class()));
    if let Some(id) = existing {
        return id;
    }
    let base = board.rules.class(board.rules.default_class()).default_rule;
    let gap = spec.diff_pair_gap_nm.or_else(|| spec.layers.values().filter_map(|r| r.diff_pair_gap_nm).max());
    let rule = LayerRule {
        trace_width: spec.trace_width_nm.unwrap_or(base.trace_width),
        clearance: spec.clearance_nm.unwrap_or(base.clearance),
        diff_pair_gap: gap,
    };
    if spec.trace_width_nm.is_none() || spec.clearance_nm.is_none() {
        let uncovered: Vec<String> = board
            .stackup()
            .routable()
            .iter()
            .filter(|&l| !spec.layers.contains_key(&board.stackup().layer(l).name))
            .map(|l| board.stackup().layer(l).name.clone())
            .collect();
        if !uncovered.is_empty() {
            warn(format!(
                "net class `{name}` has no rule for {} and no class-wide width/clearance; \
                 using the default class values there",
                uncovered.join(", ")
            ));
        }
    }
    board.rules.add_class(NetClass::new(name.to_owned(), rule))
}

/// Classes a `.kicad_dru` derived from `name` (`NAME+rules`, `NAME+rules2`, …).
fn derived_classes(board: &Board, name: &str) -> Vec<NetClassId> {
    let stem = format!("{name}+rules");
    board
        .rules
        .classes()
        .filter(|(_, c)| c.name.strip_prefix(&stem).is_some_and(|k| k.chars().all(|ch| ch.is_ascii_digit())))
        .map(|(cid, _)| cid)
        .collect()
}

/// Warns about the class's rules below the fabrication minimums.
fn warn_below_fab(
    board: &Board,
    name: &str,
    id: NetClassId,
    limits: ManufacturingLimits,
    warn: &mut dyn FnMut(String),
) {
    let class = board.rules.class(id);
    let mut rules = vec![("default".to_owned(), class.default_rule)];
    rules.extend(
        board
            .stackup()
            .ids()
            .filter_map(|l| class.layer_override(l).map(|r| (board.stackup().layer(l).name.clone(), r))),
    );
    for (where_, r) in rules {
        if r.trace_width < limits.min_trace_width {
            warn(format!(
                "net class `{name}` ({where_}): trace width {} µm is below the fabrication minimum {} µm",
                to_um(r.trace_width),
                to_um(limits.min_trace_width)
            ));
        }
        if r.clearance < limits.min_clearance {
            warn(format!(
                "net class `{name}` ({where_}): clearance {} µm is below the fabrication minimum {} µm",
                to_um(r.clearance),
                to_um(limits.min_clearance)
            ));
        }
    }
}

impl NetClassSection {
    /// Writes the section's values into `class` (a value it does not give keeps the
    /// class's).
    fn set_on(&self, class: &mut NetClass, layer_rules: &[(LayerId, LayerRuleSection)], via: Option<PadstackId>) {
        if let Some(w) = self.trace_width_nm {
            class.default_rule.trace_width = w;
        }
        if let Some(c) = self.clearance_nm {
            class.default_rule.clearance = c;
        }
        if let Some(g) = self.diff_pair_gap_nm {
            class.default_rule.diff_pair_gap = Some(g);
        }
        for &(l, r) in layer_rules {
            let cur = class.rule(l);
            let rule = LayerRule {
                trace_width: r.trace_width_nm.unwrap_or(cur.trace_width),
                clearance: r.clearance_nm.unwrap_or(cur.clearance),
                diff_pair_gap: r.diff_pair_gap_nm.or(cur.diff_pair_gap),
            };
            class.set_layer_rule(l, rule);
        }
        class.max_vias = self.max_vias.or(class.max_vias);
        class.max_uncoupled_length = self.max_uncoupled_length_nm.or(class.max_uncoupled_length);
        class.max_via_stub = self.max_via_stub_nm.or(class.max_via_stub);
        class.teardrops = self.teardrops.or(class.teardrops);
        class.max_parallel_length = self.max_parallel_length_nm.or(class.max_parallel_length);
        class.max_weave_run = self.max_weave_run_nm.or(class.max_weave_run);
        class.parallel_gap = self.parallel_gap_nm.or(class.parallel_gap);
        class.edge_margin = self.edge_margin_nm.or(class.edge_margin);
        class.reference_margin = self.reference_margin_nm.or(class.reference_margin);
        class.loss_budget_db = self.loss_budget_db.or(class.loss_budget_db);
        class.loss_frequency_ghz = self.loss_frequency_ghz.or(class.loss_frequency_ghz);
        class.loss_fixed_db = self.loss_fixed_db.or(class.loss_fixed_db);
        class.loss_per_via_db = self.loss_per_via_db.or(class.loss_per_via_db);
        class.rise_time_ps = self.rise_time_ps.or(class.rise_time_ps);
        if class.max_parallel_length.is_some() && class.parallel_gap.is_none() {
            class.parallel_gap = Some(2 * class.max_clearance());
        }
        class.intra_pair_skew_tolerance_ps = self.intra_pair_skew_tolerance_ps.or(class.intra_pair_skew_tolerance_ps);
        // A sidecar delay tolerance replaces a `.kicad_dru` mm one for phase matching (as a
        // sidecar match group replaces an mm group); DRC still checks KiCad's own rule.
        if self.intra_pair_skew_tolerance_ps.is_some() {
            class.intra_pair_skew_nm = None;
        }
        class.require_stitching_via_radius =
            self.require_stitching_via_radius_nm.or(class.require_stitching_via_radius);
        class.via_padstack = via.or(class.via_padstack);
        if self.impedance_ohm.is_some() || self.diff_impedance_ohm.is_some() {
            class.impedance = self.impedance_ohm;
            class.diff_impedance = self.diff_impedance_ohm;
        }
    }
}

/// Sizing one sidecar class (and the classes derived from it) to its electrical targets.
struct Sizing<'s> {
    name: &'s str,
    spec: &'s NetClassSection,
    /// The class itself (reports and warnings are about it, not its derived copies).
    id: NetClassId,
    limits: ManufacturingLimits,
    layer_names: &'s [String],
    /// Per-layer values the section gives (kept over solved ones).
    layer_rules: &'s [(LayerId, LayerRuleSection)],
    targets: Targets,
}

impl Sizing<'_> {
    /// Geometry of every routable layer for impedance targets (none without targets). A
    /// class with a rise time is sized where its edges live: the dielectrics' εr at its
    /// knee frequency rather than where they were quoted.
    fn geometries(&self, board: &Board) -> Vec<(LayerId, Option<LayerGeometry>)> {
        if self.targets.z0.is_none() && self.targets.z_diff.is_none() {
            return Vec::new();
        }
        let rise = self.spec.rise_time_ps.or(board.rules.class(self.id).rise_time_ps);
        let st = match rise {
            Some(t) => std::borrow::Cow::Owned(board.stackup().at_frequency(router_core::loss::knee_ghz(t))),
            None => std::borrow::Cow::Borrowed(board.stackup()),
        };
        let st = st.as_ref();
        st.routable().iter().map(|l| (l, LayerGeometry::of(st, l))).collect()
    }

    /// Impedance targets: width / gap per routable layer from the stackup (values given
    /// for that layer in the sidecar are kept). Layers without dielectric data go to
    /// `unsolved`; the class's own solutions are reported.
    #[allow(clippy::too_many_arguments)]
    fn impedance(
        &self,
        class: &mut NetClass,
        cid: NetClassId,
        geoms: &[(LayerId, Option<LayerGeometry>)],
        cache: &mut SolveCache,
        unsolved: &mut Vec<String>,
        out: &mut AppliedConstraints,
        warn: &mut dyn FnMut(String),
    ) {
        let (name, limits, targets) = (self.name, self.limits, self.targets);
        for (l, g) in geoms {
            let Some(g) = g else {
                let lname = &self.layer_names[l.idx()];
                if !unsolved.contains(lname) {
                    unsolved.push(lname.clone());
                }
                continue;
            };
            let given = self.layer_rules.iter().find(|(k, _)| k == l).map(|(_, r)| *r).unwrap_or_default();
            let cur = class.rule(*l);
            let keep = (given.trace_width_nm.is_some(), given.diff_pair_gap_nm.is_some());
            let key = (*l, cur, keep);
            let solved = match cache.iter().find(|(k, _)| *k == key) {
                Some((_, v)) => v.clone(),
                None => {
                    let v = impedance::solve_rule(
                        g,
                        cur,
                        targets,
                        (limits.min_trace_width, limits.min_clearance),
                        keep,
                        1_000,
                    );
                    cache.push((key, v.clone()));
                    v
                }
            };
            let Some(solved) = solved else { continue };
            class.set_layer_rule(*l, solved.rule);
            if cid == self.id {
                let lname = &self.layer_names[l.idx()];
                out.impedance.push(ImpedanceRow {
                    class: name.to_owned(),
                    layer: lname.clone(),
                    trace_width: solved.rule.trace_width,
                    diff_pair_gap: solved.rule.diff_pair_gap.filter(|_| targets.z_diff.is_some()),
                    z0: solved.z0,
                    z_diff: solved.z_diff,
                });
                for note in &solved.notes {
                    warn(format!("net class `{name}` on {lname}: {note}"));
                }
            }
        }
    }

    /// Current and crosstalk, on the widths impedance left: no layer narrower than
    /// IPC-2221 asks for the class's current (it wins over impedance), then k widths of
    /// clearance edge to edge (`clearance_widths`).
    fn current_and_spacing(
        &self,
        class: &mut NetClass,
        cid: NetClassId,
        stackup: &router_core::Stackup,
        lims: &ManufacturingLimits,
        warn: &mut dyn FnMut(String),
    ) {
        let (spec, name) = (self.spec, self.name);
        let routable: Vec<LayerId> = stackup.routable().iter().collect();
        class.min_trace_width = spec.min_trace_width_nm.or(class.min_trace_width);
        class.current_a = spec.current_a.or(class.current_a);
        class.temperature_rise_c = spec.temperature_rise_c.or(class.temperature_rise_c);
        class.current_derating = spec.current_derating.or(class.current_derating);
        class.voltage = spec.voltage_v.or(class.voltage);
        let current = class.current_a.is_some();
        for &l in routable.iter().filter(|_| current) {
            let need = class.current_width(stackup, l, lims);
            let mut r = class.rule(l);
            if r.trace_width < need {
                if cid == self.id {
                    let um = |v: Coord| v as f64 / 1000.0;
                    warn(format!(
                        "net class `{name}` on {}: widened from {} µm to {} µm for {} A",
                        self.layer_names[l.idx()],
                        um(r.trace_width),
                        um(need),
                        class.current_a.unwrap_or(0.0)
                    ));
                }
                r.trace_width = need;
                class.set_layer_rule(l, r);
            }
        }
        if let Some(k) = spec.clearance_widths {
            for &l in &routable {
                let mut r = class.rule(l);
                let need = (r.trace_width as f64 * k).round() as Coord;
                if r.clearance < need {
                    r.clearance = need;
                    class.set_layer_rule(l, r);
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn glob() {
        assert!(glob_match("DDR_DQ?", "DDR_DQ7"));
        assert!(!glob_match("DDR_DQ?", "DDR_DQS0_P"));
        assert!(glob_match("DDR_*_N", "DDR_CLK0_N"));
        assert!(glob_match("*", ""));
        assert!(glob_match("a*b*c", "a__b__b_c"));
        assert!(!glob_match("a*b*c", "a__b__b_"));
        assert!(glob_match("USB_D?", "USB_D+"));
        assert!(!glob_match("", "x"));
    }

    #[test]
    fn unknown_keys_and_bad_values_are_errors() {
        let e = Constraints::from_toml("[board]\nmin_clearence_nm = 1\n").unwrap_err();
        assert!(e.to_string().contains("min_clearence_nm"), "{e}");
        let e = Constraints::from_toml("[net_classes.X.layers.\"F.Cu\"]\ntrace_width_nm = -5\n").unwrap_err();
        assert!(e.to_string().contains("must be positive"), "{e}");
        let e = Constraints::from_toml("[[stackup.layers]]\nname = \"F.Cu\"\ntype = \"wobble\"\n").unwrap_err();
        assert!(e.to_string().contains("wobble"), "{e}");
        assert_eq!(Constraints::from_toml("").unwrap(), Constraints::default());
        let e = Constraints::from_toml("[drc]\nskipp = []\n").unwrap_err();
        assert!(e.to_string().contains("skipp"), "{e}");
    }

    #[test]
    fn drc_section_sets_the_boards_check_options() {
        let c = Constraints::from_toml(
            "[drc]\nskip = [\"acute_angles\", \"no_such_check\"]\nas_errors = [\"parallel_runs\"]\n",
        )
        .unwrap();
        let mut board = router_core::fixtures::bga_ddr_board(&Default::default());
        let applied = c.apply(&mut board);
        assert!(applied.warnings.iter().any(|w| w.message.contains("no_such_check")), "{:?}", applied.warnings);
        assert_eq!(board.drc.skip, ["acute_angles".to_owned()].into());
        assert_eq!(board.drc.as_errors, ["parallel_runs".to_owned()].into());
    }

    /// A sidecar intra-pair tolerance in ps wins over a `.kicad_dru` mm one: the pair is
    /// then phase-matched in delay.
    #[test]
    fn sidecar_pair_skew_in_ps_replaces_an_mm_limit() {
        let mut board = router_core::fixtures::bga_ddr_board(&Default::default());
        let id = board.rules.class_by_name("DDR_DIFF_85OHM").expect("class");
        board.rules.class_mut(id).intra_pair_skew_nm = Some(100 * router_core::units::UM);
        Constraints::from_toml("[net_classes.OTHER]\nintra_pair_skew_tolerance_ps = 2.0\n").unwrap().apply(&mut board);
        assert_eq!(
            board.rules.class(id).intra_pair_skew_nm,
            Some(100 * router_core::units::UM),
            "other classes keep it"
        );
        Constraints::from_toml("[net_classes.DDR_DIFF_85OHM]\nintra_pair_skew_tolerance_ps = 2.0\n")
            .unwrap()
            .apply(&mut board);
        let class = board.rules.class(id);
        assert_eq!((class.intra_pair_skew_nm, class.intra_pair_skew_tolerance_ps), (None, Some(2.0)));
    }

    /// A waiver moves the DRC item it names (rule, net, place in the source's axes) into
    /// the waived list with its reason; others stay reported.
    #[test]
    fn waivers_accept_named_items() {
        use router_core::board::FixedState;
        use router_core::drc::ViolationKind;
        use router_core::rules::{LayerRule, NetClass, Rules};
        use router_core::{LayerId, Point, Polygon, Rect, Stackup};
        let rules = Rules::new(NetClass::new("default", LayerRule::new(100_000, 100_000)));
        let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(20_000_000, 20_000_000)));
        let mut b = Board::new("b", Stackup::kicad_signal(2), rules, outline);
        b.source_y_down = true;
        let n = b.add_net("SIG", None).unwrap();
        let mm = |x: i64, y: i64| Point::new(x * 1_000_000, y * 1_000_000);
        // Two square corners: (5, 5) and (5, 9) in board axes; (5, -5) and (5, -9) in the source's.
        for (a, c) in [(mm(1, 5), mm(5, 5)), (mm(5, 5), mm(5, 9)), (mm(5, 9), mm(9, 9))] {
            b.add_track(n, LayerId(0), a, c, 100_000, FixedState::Unfixed).unwrap();
        }
        let corners = |b: &Board| {
            router_core::drc::check(b).warnings.iter().filter(|w| w.kind == ViolationKind::Corner90).count()
        };
        assert_eq!(corners(&b), 2);
        let toml =
            "[[waivers]]\nrule = \"Corner90\"\nnet = \"SIG\"\nat_mm = [5.1, -5.0]\nreason = \"connector entry\"\n";
        let applied = Constraints::from_toml(toml).unwrap().apply(&mut b);
        assert!(applied.warnings.is_empty(), "{:?}", applied.warnings);
        let r = router_core::drc::check(&b);
        assert_eq!(r.warnings.iter().filter(|w| w.kind == ViolationKind::Corner90).count(), 1);
        assert_eq!(r.waived.len(), 1);
        assert_eq!(r.waived[0].1, "connector entry");
        assert!(
            Constraints::from_toml(
                "[[waivers]]\nrule = \"NoSuchRule\"\nnet = \"SIG\"\nat_mm = [0, 0]\nreason = \"x\"\n"
            )
            .is_err()
        );
    }

    #[test]
    fn antipad_price_is_opt_in() {
        use router_core::rules::{LayerRule, NetClass, Rules};
        use router_core::{Point, Polygon, Rect, Stackup};
        let rules = Rules::new(NetClass::new("default", LayerRule::new(100_000, 100_000)));
        let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(10_000_000, 10_000_000)));
        let mut b = Board::new("b", Stackup::kicad_signal(2), rules, outline);
        assert_eq!(b.rules.limits.antipad_price, None);
        Constraints::from_toml("[board]\nantipad_price = true\n").unwrap().apply(&mut b);
        assert_eq!(b.rules.limits.antipad_price, Some(true));
        Constraints::from_toml("[board]\nantipad_price = false\n").unwrap().apply(&mut b);
        assert_eq!(b.rules.limits.antipad_price, Some(false));
    }
}
