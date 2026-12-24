//! The board model: flat `slotmap` arenas plus a per-layer R*-tree that is kept in sync by
//! every mutating method.

use std::borrow::Cow;
use std::collections::HashMap;

use serde::{Deserialize, Serialize};
use slotmap::SlotMap;

use crate::geom::{Point, Polygon, Rect, Segment, Shape, Transform};
use crate::ids::*;
use crate::layer::{LayerId, LayerKind, LayerSet, Stackup};
use crate::rules::Rules;
use crate::shared::Shared;
use crate::spatial::SpatialIndex;
use crate::units::{Coord, MAX_COORD};

/// Errors raised while building or editing a board.
#[derive(Debug, thiserror::Error, PartialEq, Eq)]
pub enum BoardError {
    /// A component with this reference designator already exists.
    #[error("duplicate component reference designator `{0}`")]
    DuplicateRefdes(String),
    /// A net with this name already exists.
    #[error("duplicate net `{0}`")]
    DuplicateNet(String),
    /// A pad was assigned to two different nets.
    #[error("pad {pad} is already connected to net `{existing}`, cannot also connect it to `{requested}`")]
    PadAlreadyConnected {
        /// `REFDES-PIN`.
        pad: String,
        /// Net the pad already belongs to.
        existing: String,
        /// Net that was requested.
        requested: String,
    },
    /// Both nets of a differential pair must differ.
    #[error("differential pair `{0}` uses the same net for P and N")]
    DegenerateDiffPair(String),
    /// A net is already a member of another pair.
    #[error("net `{0}` already belongs to a differential pair")]
    NetAlreadyPaired(String),
    /// A via span references layers its padstack has no copper on.
    #[error("via padstack `{0}` has no copper on the requested span")]
    EmptyViaSpan(String),
    /// Geometry exceeds the supported coordinate range.
    #[error("coordinate outside the supported range of ±{MAX_COORD} nm")]
    OutOfRange,
    /// A layer index beyond the stackup.
    #[error("layer {0:?} is not in the stackup")]
    UnknownLayer(LayerId),
    /// A net id that is not on this board.
    #[error("unknown net")]
    UnknownNet,
}

/// Lock state of a routed item. Only [`FixedState::Unfixed`] items may be moved, shoved or
/// ripped up by the routing engine.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Default, Serialize, Deserialize)]
pub enum FixedState {
    /// Freely editable by the router.
    #[default]
    Unfixed,
    /// Locked by the user (pre-existing wiring marked fixed in the input).
    UserFixed,
    /// Synthesized BGA escape trace/via; later phases route *from* it.
    EscapeLocked,
    /// Never editable (e.g. imported "protect" wiring).
    System,
}

impl FixedState {
    /// `true` if routing may modify the item.
    #[inline]
    pub fn is_movable(self) -> bool {
        self == FixedState::Unfixed
    }
}

/// Electrical role of a net.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum NetKind {
    /// Ordinary signal.
    Signal,
    /// Supply rail.
    Power,
    /// Ground / return.
    Ground,
}

impl NetKind {
    /// Heuristic classification from a net name (`GND`, `VSS`, `VDD_DDR`, `+3V3`, `1V8`, …).
    pub fn classify(name: &str) -> NetKind {
        let n = name.trim_start_matches('/').to_ascii_uppercase();
        let n = n.trim_start_matches(['+', '-']);
        const GROUND: [&str; 6] = ["GND", "VSS", "AGND", "DGND", "PGND", "EARTH"];
        const POWER: [&str; 7] = ["VCC", "VDD", "VBAT", "VIN", "VBUS", "VPP", "PWR"];
        if GROUND.iter().any(|g| n.starts_with(g)) || n == "0V" {
            return NetKind::Ground;
        }
        if POWER.iter().any(|p| n.starts_with(p)) {
            return NetKind::Power;
        }
        // Rail names such as 3V3, 1V8, 12V, 5V0.
        let b = n.as_bytes();
        let digits = b.iter().take_while(|c| c.is_ascii_digit()).count();
        if digits > 0 && b.get(digits) == Some(&b'V') && b[digits + 1..].iter().all(u8::is_ascii_digit) {
            return NetKind::Power;
        }
        NetKind::Signal
    }

    /// `true` for power and ground nets.
    #[inline]
    pub fn is_supply(self) -> bool {
        self != NetKind::Signal
    }
}

/// A net.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Net {
    /// Net name.
    pub name: String,
    /// Design-rule class.
    pub class: NetClassId,
    /// Electrical role.
    pub kind: NetKind,
    /// Pads connected to this net, in connection order.
    pub pads: Vec<PadId>,
}

/// A padstack: per-layer copper shapes relative to the pad origin, plus an optional drill.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Padstack {
    /// Padstack name (must survive round-trips to `.ses`).
    pub name: String,
    /// Copper shape on each layer (local coordinates, front-side orientation).
    pub shapes: Vec<(LayerId, Shape)>,
    /// Plated drill diameter for through-hole pads / vias.
    pub drill: Option<Coord>,
    /// Whether a via may be placed inside this pad (VIPPO).
    pub allow_via_in_pad: bool,
    /// How the hole is drilled: `Some(true)` laser (a microvia), `Some(false)` mechanical
    /// (a through, blind or buried via), `None` by span (see [`Board::is_microvia`]).
    #[serde(default)]
    pub laser: Option<bool>,
    /// Declared antipad: the clearance planes and pours keep from this padstack's copper
    /// (sidecar `[padstacks.<name>] plane_clearance_nm`). The void is the larger of it and
    /// the pour clearance (`Board::plane_void`); `None`: the pour clearance alone.
    #[serde(default)]
    pub plane_clearance: Option<Coord>,
}

impl Padstack {
    /// SMD / single-layer padstack.
    pub fn smd(name: impl Into<String>, layer: LayerId, shape: Shape) -> Self {
        Padstack {
            name: name.into(),
            shapes: vec![(layer, shape)],
            drill: None,
            allow_via_in_pad: false,
            laser: None,
            plane_clearance: None,
        }
    }

    /// Through-hole padstack (same shape on every layer of `layers`).
    pub fn through(name: impl Into<String>, layers: LayerSet, shape: Shape, drill: Coord) -> Self {
        Padstack {
            name: name.into(),
            shapes: layers.iter().map(|l| (l, shape.clone())).collect(),
            drill: Some(drill),
            allow_via_in_pad: false,
            laser: None,
            plane_clearance: None,
        }
    }

    /// Layers with copper.
    pub fn layers(&self) -> LayerSet {
        self.shapes.iter().map(|(l, _)| *l).collect()
    }

    /// Shape on a layer.
    pub fn shape_on(&self, layer: LayerId) -> Option<&Shape> {
        self.shapes.iter().find(|(l, _)| *l == layer).map(|(_, s)| s)
    }
}

/// A pin of a footprint definition.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct FootprintPin {
    /// Pin name / number (`A1`, `12`).
    pub name: String,
    /// Padstack.
    pub padstack: PadstackId,
    /// Position relative to the footprint origin.
    pub offset: Point,
    /// Pad rotation relative to the footprint, in millidegrees.
    pub rotation_mdeg: i32,
}

/// A footprint (Specctra "image") definition.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Footprint {
    /// Footprint name.
    pub name: String,
    /// Pins.
    pub pins: Vec<FootprintPin>,
    /// Courtyard outline in local coordinates.
    pub courtyard: Option<Polygon>,
}

/// Board side a component is mounted on.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum Side {
    /// Top (component) side.
    Front,
    /// Bottom side: footprint is mirrored and its layers flipped.
    Back,
}

/// Where and how a component is placed.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct Placement {
    /// Footprint origin on the board.
    pub position: Point,
    /// Counter-clockwise rotation in millidegrees.
    pub rotation_mdeg: i32,
    /// Mounting side.
    pub side: Side,
}

impl Placement {
    /// Front-side placement.
    pub fn front(position: Point, rotation_mdeg: i32) -> Self {
        Placement { position, rotation_mdeg, side: Side::Front }
    }

    /// Back-side placement.
    pub fn back(position: Point, rotation_mdeg: i32) -> Self {
        Placement { position, rotation_mdeg, side: Side::Back }
    }

    /// Local → board transform.
    pub fn transform(&self) -> Transform {
        Transform::new(self.position, self.rotation_mdeg, self.side == Side::Back)
    }
}

/// A placed component.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Component {
    /// Reference designator (`U1`).
    pub refdes: String,
    /// Footprint definition.
    pub footprint: FootprintId,
    /// Placement.
    pub placement: Placement,
    /// Instantiated pads in footprint pin order.
    pub pads: Vec<PadId>,
    /// Courtyard in board coordinates.
    pub courtyard: Option<Polygon>,
    /// Neck-down rules apply inside this component's courtyard.
    pub neckdown: bool,
    /// Power the part dissipates (W), when given (sidecar `[components.<REFDES>]`):
    /// sizes the thermal via array under its exposed pad (`drc::thermal_vias`).
    #[serde(default)]
    pub power_w: Option<f64>,
    /// Optional part number.
    pub part_number: Option<String>,
}

/// A placed pad (component pin instance) with its absolute copper geometry.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Pad {
    /// Owning component.
    pub component: ComponentId,
    /// Pin name.
    pub pin: String,
    /// Connected net (`None` = not connected).
    pub net: Option<NetId>,
    /// Padstack definition.
    pub padstack: PadstackId,
    /// Absolute pad center.
    pub position: Point,
    /// Layers with copper.
    pub layers: LayerSet,
    /// Absolute copper shape per layer.
    pub shapes: Vec<(LayerId, Shape)>,
    /// Plated drill diameter (through-hole pads).
    pub drill: Option<Coord>,
    /// The pad's own thermal-relief settings (KiCad `zone_connect`, `thermal_bridge_width`).
    #[serde(default)]
    pub thermal: PadThermal,
    /// Solder-mask openings; `None`: open wherever it has copper on an outer layer.
    #[serde(default)]
    pub mask: Option<PadMask>,
}

impl Pad {
    /// Shape on a layer.
    pub fn shape_on(&self, layer: LayerId) -> Option<&Shape> {
        self.shapes.iter().find(|(l, _)| *l == layer).map(|(_, s)| s)
    }

    /// `true` for single-layer (surface-mount) pads.
    #[inline]
    pub fn is_smd(&self) -> bool {
        self.drill.is_none() && self.layers.count() == 1
    }
}

/// A straight track segment.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Track {
    /// Net.
    pub net: NetId,
    /// Copper layer.
    pub layer: LayerId,
    /// Centerline.
    pub seg: Segment,
    /// Full width (nm).
    pub width: Coord,
    /// Lock state.
    pub fixed: FixedState,
}

impl Track {
    /// Copper shape (capsule).
    #[inline]
    pub fn shape(&self) -> Shape {
        Shape::track(self.seg.a, self.seg.b, self.width)
    }
}

/// A via (through, blind, buried or micro).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Via {
    /// Net.
    pub net: NetId,
    /// Center.
    pub position: Point,
    /// Padstack definition.
    pub padstack: PadstackId,
    /// Layers spanned.
    pub layers: LayerSet,
    /// Absolute copper shape per spanned layer.
    pub shapes: Vec<(LayerId, Shape)>,
    /// Drill diameter.
    pub drill: Option<Coord>,
    /// Lock state.
    pub fixed: FixedState,
    /// Hole fill and capping (IPC-4761) where the via says (KiCad 9 `filling` /
    /// `capping`); unset, the board's (`limits.vias_filled` / `vias_capped`).
    #[serde(default)]
    pub finish: ViaFinish,
    /// Layers whose non-functional pad was removed: there the copper is the plated hole
    /// wall only (`crate::nfp`).
    #[serde(default)]
    pub pads_removed: LayerSet,
}

/// How a via's hole is finished, where the design says.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct ViaFinish {
    /// Filled (conductive or not).
    pub filled: Option<bool>,
    /// Plated over (capped).
    pub capped: Option<bool>,
    /// Covered by solder mask on the top side (KiCad 9 `tenting`).
    #[serde(default)]
    pub tented_top: Option<bool>,
    /// Covered by solder mask on the bottom side.
    #[serde(default)]
    pub tented_bottom: Option<bool>,
}

impl Via {
    /// Shape on a layer.
    pub fn shape_on(&self, layer: LayerId) -> Option<&Shape> {
        self.shapes.iter().find(|(l, _)| *l == layer).map(|(_, s)| s)
    }

    /// Shapes on the layers that keep a pad (not removed as non-functional).
    pub fn pad_shapes(&self) -> impl Iterator<Item = &(LayerId, Shape)> {
        self.shapes.iter().filter(|(l, _)| !self.pads_removed.contains(*l))
    }
}

/// What a keepout forbids.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum KeepoutKind {
    /// Tracks and vias.
    All,
    /// Tracks only.
    Track,
    /// Vias only.
    Via,
    /// Zone fills only: copper is laid across it as anywhere else (a rule area that keeps
    /// just pours out, [`Board::add_pour_area`]).
    Pour,
}

/// A copper zone: a pour or plane area of one net on one layer (KiCad `zone`).
///
/// Zones are refilled by the EDA tool around whatever copper is added, so they are
/// connectivity, not obstacles: copper of the zone's net that touches the outline joins
/// it, and other nets may route through it.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Zone {
    /// Optional name.
    pub name: Option<String>,
    /// Net the zone carries.
    pub net: NetId,
    /// Copper layer.
    pub layer: LayerId,
    /// Outline (the fill stays inside it).
    pub outline: Polygon,
    /// Fill priority (higher fills first where zones overlap).
    pub priority: u32,
    /// Cut-outs: no copper of the zone inside them.
    #[serde(default)]
    pub holes: Vec<Polygon>,
    /// Thermal-relief settings, when the source gives them.
    #[serde(default)]
    pub thermal: Option<ThermalRelief>,
    /// Poured as a cross-hatch rather than solid (KiCad `(fill (mode hatch))`).
    #[serde(default)]
    pub hatched: bool,
    /// The zone's own clearance to other nets' copper (KiCad `(connect_pads (clearance
    /// …))`): the void around an item is the larger of it and the pour clearance
    /// (`Board::plane_void`).
    #[serde(default)]
    pub clearance: Option<Coord>,
    /// Narrowest copper the EDA tool's fill keeps (KiCad `(min_thickness …)`): thinner
    /// pieces vanish when it refills. `None`: not given.
    #[serde(default)]
    pub min_thickness: Option<Coord>,
    /// Whether the EDA tool's fill removes islands (KiCad `island_removal_mode`: 0, the
    /// default, removes them; 1 keeps them; 2 removes those under an area). `None`: not
    /// given.
    #[serde(default)]
    pub remove_islands: Option<bool>,
}

/// A section of a mixed-signal board (sidecar `[[partitions]]`): the signals of its
/// classes are routed only inside it, and other signals stay out (`drc::partitions`).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Partition {
    /// Name (`ANALOG`).
    pub name: String,
    /// Outline.
    pub outline: Polygon,
    /// Classes whose signals belong here.
    pub classes: Vec<crate::ids::NetClassId>,
}

/// Where a split ground is joined (sidecar `[[bridges]]`): signals crossing between
/// partitions go over it; a crossing elsewhere is priced by the router and warned by DRC
/// (`drc::bridge_crossings`). Ott, *EMC Engineering* pp 684–688.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Bridge {
    /// Name, for reports.
    pub name: String,
    /// Outline.
    pub outline: Polygon,
}

/// A reviewed exception (sidecar `[[waivers]]`): DRC items of `kind` on `net` within
/// `radius` of `at` are listed as waived, with the reason, instead of reported.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Waiver {
    /// Rule waived.
    pub kind: crate::drc::ViolationKind,
    /// Net name.
    pub net: String,
    /// Where (board coordinates).
    pub at: Point,
    /// How far from `at` an item may be.
    pub radius: Coord,
    /// Why it is accepted.
    pub reason: String,
}

impl Board {
    /// The partitions containing `p` (indices into `partitions`, as a bit set).
    pub fn partition_set(&self, p: Point) -> u64 {
        self.partitions
            .iter()
            .enumerate()
            .take(64)
            .fold(0, |m, (k, pt)| if pt.outline.contains(p) { m | 1 << k } else { m })
    }

    /// `true` if `p` lies on a declared bridge.
    pub fn on_bridge(&self, p: Point) -> bool {
        self.bridges.iter().any(|b| b.outline.contains(p))
    }
}

/// Where a flex circuit bends (sidecar `[[bend_areas]]`): no holes, conductors across it
/// at right angles to the bend axis, planes cross-hatched (`drc::flex_bends`).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct BendArea {
    /// Name, for reports.
    pub name: String,
    /// Outline.
    pub outline: Polygon,
    /// Direction of the bend axis (the fold line), in millidegrees from +x.
    pub axis_mdeg: i64,
}

/// A named region that forbids nothing (a KiCad rule area with every keepout
/// allowed): custom rules select copper in it (`A.intersectsArea('NAME')`).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct RuleArea {
    /// The area's name.
    pub name: String,
    /// Outline.
    pub outline: Polygon,
}

/// A plain (non-plated) hole of a footprint; copper keeps away from it through a keepout,
/// and custom rules may ask for more (`hole_clearance` on that footprint).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PlainHole {
    /// Reference of the footprint it belongs to.
    pub refdes: String,
    /// Centre.
    pub at: Point,
    /// Drill diameter.
    pub drill: Coord,
}

/// A region where a custom rule relaxes the track width and / or the clearance (a KiCad
/// rule over courtyards or rule areas). Each region keeps its own rule's values and
/// layers: a width-only rule never relaxes clearance, a clearance-only rule never narrows.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct NeckRegion {
    /// The rule that made it, for reports.
    pub name: String,
    /// Outline (a courtyard or a rule area).
    pub outline: Polygon,
    /// Track width allowed inside (nm), if the rule gives one.
    pub width: Option<Coord>,
    /// Clearance allowed inside (nm), if the rule gives one.
    pub clearance: Option<Coord>,
    /// Layers the rule is limited to (`None`: every layer).
    pub layers: Option<LayerSet>,
}

impl NeckRegion {
    /// `true` if copper `shape` touches the region (KiCad `intersectsArea` /
    /// `intersectsCourtyard`: the whole item counts, whatever layer it is on).
    pub fn touches(&self, shape: &Shape) -> bool {
        self.outline.bbox().intersects(&shape.bbox()) && shape.touches_polygon(&self.outline)
    }
}

/// How a pour joins the pads of its net.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum ZoneConnection {
    /// Through thermal-relief spokes.
    Thermal,
    /// Solid (the pour runs into the pad).
    Solid,
    /// Not at all.
    None,
    /// Spokes on drilled pads, solid on surface pads.
    ThroughHoleThermal,
}

/// A pour's thermal-relief settings (vias always join solid).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct ThermalRelief {
    /// How pads join.
    pub connection: ZoneConnection,
    /// Width of each spoke (nm).
    pub spoke_width: Coord,
    /// Gap between pad and pour around the spokes (nm).
    pub gap: Coord,
}

/// Spokes a thermal relief has (KiCad and most tools draw four; fewer survive where
/// other copper blocks them).
pub const THERMAL_SPOKES: i64 = 4;

/// A pad's solder-mask openings.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct PadMask {
    /// Opening on the top side.
    pub top: bool,
    /// Opening on the bottom side.
    pub bottom: bool,
    /// The pad's own expansion (nm, may be negative), over `limits.mask_expansion`.
    pub margin: Option<Coord>,
    /// Solder paste on the top side (the pad is soldered there): its own paste layer or
    /// a paste-only pad of the same number in its footprint.
    #[serde(default)]
    pub paste_top: bool,
    /// Solder paste on the bottom side.
    #[serde(default)]
    pub paste_bottom: bool,
}

/// A pad's own thermal settings, over its pours'.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct PadThermal {
    /// Connection, when the pad sets one.
    pub connection: Option<ZoneConnection>,
    /// Spoke width (nm), when the pad sets one.
    pub spoke_width: Option<Coord>,
}

/// A copper area of one net on one layer: an explicit [`Zone`], or the whole-board fill of
/// a plane layer (`Layer::plane_net`).
#[derive(Clone, Debug, PartialEq)]
pub struct CopperArea {
    /// The zone, for explicit zones.
    pub zone: Option<ZoneId>,
    /// Net.
    pub net: NetId,
    /// Layer.
    pub layer: LayerId,
    /// Outline.
    pub outline: Polygon,
    /// Cut-outs inside the outline (a zone's holes; none for a plane layer).
    pub holes: Vec<Polygon>,
    /// One piece of the zone's pour, when the area stands for that piece only (see
    /// [`crate::fill`]): connectivity splits a zone into the pieces other copper leaves.
    /// `None`: the whole outline (plane layers, and zones before they are poured).
    pub piece: Option<crate::fill::Piece>,
}

impl CopperArea {
    /// `true` if `p` is on the area's copper: inside the outline, in no cut-out and, for
    /// a piece of a pour, on that piece.
    pub fn contains(&self, p: Point) -> bool {
        match &self.piece {
            Some(piece) => piece.fill.piece_at(p) == Some(piece.id),
            None => self.outline.contains(p) && !self.holes.iter().any(|h| h.contains(p)),
        }
    }

    /// `true` if `shape` touches the area's copper: it meets the outline's region and does
    /// not lie wholly inside a cut-out; for a piece of a pour, the piece reaches it.
    pub fn touches(&self, shape: &Shape) -> bool {
        match &self.piece {
            Some(piece) => piece.fill.pieces_touching(shape).contains(&piece.id),
            None => {
                Shape::polygon(self.outline.clone()).intersects(shape) && !self.holes.iter().any(|h| shape.within(h, 0))
            }
        }
    }
}

/// A keepout region.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Keepout {
    /// Optional name.
    pub name: Option<String>,
    /// Region.
    pub shape: Shape,
    /// Layers it applies to.
    pub layers: LayerSet,
    /// What it forbids.
    pub kind: KeepoutKind,
    /// Cut-outs of a region shape: copper wholly inside one is allowed (a rule area drawn
    /// as a ring).
    #[serde(default)]
    pub holes: Vec<Polygon>,
    /// Copper of this net may enter: the keepout is a clearance ring around that net's
    /// copper (a pad-scoped clearance rule), not a ban on everything.
    #[serde(default)]
    pub net: Option<NetId>,
}

/// `true` if holes spanning copper layers `a` and `b` drill a common dielectric: a stacked
/// microvia (L1–L2 over L2–L3) shares a copper layer but no dielectric, so it is not a
/// hole-to-hole clash.
fn drills_overlap(a: LayerSet, b: LayerSet) -> bool {
    match (a.first(), a.last(), b.first(), b.last()) {
        (Some(a0), Some(a1), Some(b0), Some(b1)) => a0.max(b0) < a1.min(b1),
        _ => false,
    }
}

impl Keepout {
    /// `true` if `shape` is in the forbidden region: it meets the keepout's shape and does
    /// not lie wholly inside a cut-out.
    pub fn blocks(&self, shape: &Shape) -> bool {
        self.shape.intersects(shape) && !self.holes.iter().any(|h| shape.within(h, 0))
    }

    /// `true` if copper of `net` is exempt (the keepout's own net).
    pub fn exempts(&self, net: Option<NetId>) -> bool {
        self.net.is_some() && self.net == net
    }
}

/// A coupled differential pair.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct DiffPair {
    /// Pair name (`DDR_CLK0`).
    pub name: String,
    /// Positive leg.
    pub p: NetId,
    /// Negative leg.
    pub n: NetId,
    /// Class override (falls back to the P net's class).
    pub class: Option<NetClassId>,
}

/// A propagation-delay match group.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct MatchGroup {
    /// Group name (`DDR_BYTE_LANE_0`).
    pub name: String,
    /// Reference net whose delay the others match.
    pub reference: Option<NetId>,
    /// Member nets.
    pub nets: Vec<NetId>,
    /// Allowed deviation from the reference (ps).
    pub tolerance_ps: f64,
    /// The limit is a length (KiCad `skew` in mm): members are matched in length (copper
    /// plus via barrels), not in delay. The tolerance is that length at the fastest
    /// routable layer's velocity.
    #[serde(default)]
    pub by_length: bool,
    /// Minimum gap between serpentine legs as a multiple of the trace width.
    pub meander_gap_multiplier: f64,
}

/// An absolute routed-length window for some nets (KiCad's `length` constraint): each
/// net's copper, via barrels included, should be at least `min` and at most `max` long.
/// Unlike a [`MatchGroup`] it is a length, not a delay, and it has no reference net.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LengthWindow {
    /// Rule name.
    pub name: String,
    /// Nets it applies to.
    pub nets: Vec<NetId>,
    /// Shortest allowed length (nm).
    pub min: Option<Coord>,
    /// Longest allowed length (nm).
    pub max: Option<Coord>,
}

/// A KiCad `skew` rule as KiCad's DRC applies it: over the nets whose last matching
/// `skew` rule this is (a later rule takes a net from an earlier one), measured in KiCad's
/// length model (`drc::kicad_lengths`). With `within_diff_pairs` each pair's two legs are
/// compared, else every net with the longest.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SkewRule {
    /// Rule name.
    pub name: String,
    /// Nets it applies to.
    pub nets: Vec<NetId>,
    /// Largest allowed difference from the longest net (nm).
    pub max: Coord,
    /// Compare the two legs of each differential pair only.
    pub within_diff_pairs: bool,
}

/// What kind of new copper a clearance probe represents (keepouts apply selectively).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ProbeKind {
    /// A track segment.
    Track,
    /// A via.
    Via,
}

/// Summary counts of a board.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct BoardStats {
    /// Copper layers.
    pub layers: usize,
    /// Components.
    pub components: usize,
    /// Pads.
    pub pads: usize,
    /// Pads with a net.
    pub connected_pads: usize,
    /// Nets.
    pub nets: usize,
    /// Net classes.
    pub net_classes: usize,
    /// Track segments.
    pub tracks: usize,
    /// Vias.
    pub vias: usize,
    /// Keepouts.
    pub keepouts: usize,
    /// Copper zones.
    pub zones: usize,
    /// Differential pairs.
    pub diff_pairs: usize,
    /// Match groups.
    pub match_groups: usize,
    /// Spatial index entries over all layers.
    pub index_entries: usize,
}

/// A printed circuit board.
#[derive(Clone, Debug)]
pub struct Board {
    /// Board / design name.
    pub name: String,
    /// The source format's y axis points down (KiCad): messages print y negated so
    /// positions read as in the source tool. Geometry is always y-up.
    pub source_y_down: bool,
    /// Design rules (mutable: rules do not affect the spatial index).
    pub rules: Rules,
    /// Propagation-delay match groups.
    pub match_groups: Vec<MatchGroup>,
    /// Absolute length windows.
    pub length_windows: Vec<LengthWindow>,
    /// KiCad `skew` rules in mm, each over the nets whose winning skew rule it is (DRC
    /// `SkewOutOfRange`).
    pub skew_rules: Vec<SkewRule>,
    /// Flex bend areas.
    pub bend_areas: Vec<BendArea>,
    /// Mixed-signal sections.
    pub partitions: Vec<Partition>,
    /// Bridges of a split ground (sidecar `[[bridges]]`).
    pub bridges: Vec<Bridge>,
    /// Reviewed exceptions to DRC items (sidecar `[[waivers]]`).
    pub waivers: Vec<Waiver>,
    /// Tracks that are chords of a curved track in the source (KiCad `(arc …)`): the
    /// design drew a curve, so the angle-grid rules do not judge its chords.
    pub arc_tracks: std::collections::HashSet<TrackId>,
    /// Tracks the length tuner or phase matching laid as meanders: the hairpin rule
    /// exempts these (and only these) turns.
    pub meander_tracks: std::collections::HashSet<TrackId>,
    /// Named regions custom rules refer to (they constrain nothing by themselves).
    pub rule_areas: Vec<RuleArea>,
    /// Regions no pour enters although copper may be laid there (rule areas that forbid
    /// pours, corners a zone's smoothing rounds off): `drc::tracks_in_own_pour` reads them,
    /// the raster fill does not, unless told to ([`Board::heed_pour_areas`]).
    pub pour_keepouts: Vec<Keepout>,
    /// Plain (non-plated) footprint holes.
    pub plain_holes: Vec<PlainHole>,
    /// Regions with their own relaxed width / clearance, besides the neck-down courtyards
    /// of `rules.neckdown`.
    pub neck_regions: Vec<NeckRegion>,
    /// Which DRC warning checks run and which count as errors (`drc::check` reads it).
    pub drc: crate::drc::DrcOptions,
    stackup: Stackup,
    outline: Polygon,
    /// Edge index of the outline (shared by clones: the outline never changes).
    outline_index: std::sync::Arc<crate::geom::EdgeIndex>,
    nets: Shared<SlotMap<NetId, Net>>,
    net_by_name: Shared<HashMap<String, NetId>>,
    padstacks: Shared<SlotMap<PadstackId, Padstack>>,
    footprints: Shared<SlotMap<FootprintId, Footprint>>,
    components: Shared<SlotMap<ComponentId, Component>>,
    pads: Shared<SlotMap<PadId, Pad>>,
    tracks: Shared<SlotMap<TrackId, Track>>,
    vias: Shared<SlotMap<ViaId, Via>>,
    keepouts: Shared<SlotMap<KeepoutId, Keepout>>,
    zones: Shared<SlotMap<ZoneId, Zone>>,
    /// Pads connected inside their component (jumpers, flow-through parts, net ties).
    pad_links: Vec<(PadId, PadId)>,
    diff_pairs: Shared<SlotMap<DiffPairId, DiffPair>>,
    pair_of_net: Shared<HashMap<NetId, DiffPairId>>,
    index: SpatialIndex,
}

/// What of a board the stages that only lay copper leave alone: its pads, nets, padstacks,
/// keepouts and zones, by identity (holding them keeps that identity from being reused).
/// Two boards with equal designs are copies of one board that differ in tracks and vias
/// (or in the plain fields: rules, stackup, …) only.
#[derive(Clone, Debug)]
pub(crate) struct Design {
    pads: Shared<SlotMap<PadId, Pad>>,
    nets: Shared<SlotMap<NetId, Net>>,
    padstacks: Shared<SlotMap<PadstackId, Padstack>>,
    keepouts: Shared<SlotMap<KeepoutId, Keepout>>,
    zones: Shared<SlotMap<ZoneId, Zone>>,
}

impl PartialEq for Design {
    fn eq(&self, o: &Self) -> bool {
        self.pads.same(&o.pads)
            && self.nets.same(&o.nets)
            && self.padstacks.same(&o.padstacks)
            && self.keepouts.same(&o.keepouts)
            && self.zones.same(&o.zones)
    }
}

fn check_rect(r: &Rect) -> Result<(), BoardError> {
    let ok = |c: Coord| (-MAX_COORD..=MAX_COORD).contains(&c);
    if ok(r.min.x) && ok(r.min.y) && ok(r.max.x) && ok(r.max.y) { Ok(()) } else { Err(BoardError::OutOfRange) }
}

impl Board {
    /// The board's [`Design`] as it stands.
    pub(crate) fn design(&self) -> Design {
        Design {
            pads: self.pads.clone(),
            nets: self.nets.clone(),
            padstacks: self.padstacks.clone(),
            keepouts: self.keepouts.clone(),
            zones: self.zones.clone(),
        }
    }

    /// Creates an empty board.
    pub fn new(name: impl Into<String>, stackup: Stackup, rules: Rules, outline: Polygon) -> Self {
        let index = SpatialIndex::new(stackup.len());
        Board {
            name: name.into(),
            source_y_down: false,
            rules,
            match_groups: Vec::new(),
            length_windows: Vec::new(),
            skew_rules: Vec::new(),
            bend_areas: Vec::new(),
            rule_areas: Vec::new(),
            pour_keepouts: Vec::new(),
            plain_holes: Vec::new(),
            neck_regions: Vec::new(),
            drc: Default::default(),
            partitions: Vec::new(),
            bridges: Vec::new(),
            waivers: Vec::new(),
            arc_tracks: Default::default(),
            meander_tracks: Default::default(),
            stackup,
            outline_index: std::sync::Arc::new(crate::geom::EdgeIndex::new(&outline)),
            outline,
            nets: Shared::new(SlotMap::with_key()),
            net_by_name: Shared::default(),
            padstacks: Shared::new(SlotMap::with_key()),
            footprints: Shared::new(SlotMap::with_key()),
            components: Shared::new(SlotMap::with_key()),
            pads: Shared::new(SlotMap::with_key()),
            tracks: Shared::new(SlotMap::with_key()),
            vias: Shared::new(SlotMap::with_key()),
            keepouts: Shared::new(SlotMap::with_key()),
            zones: Shared::new(SlotMap::with_key()),
            pad_links: Vec::new(),
            diff_pairs: Shared::new(SlotMap::with_key()),
            pair_of_net: Shared::default(),
            index,
        }
    }

    /// `y` in mm as the source tool shows it (see [`Board::source_y_down`]), for messages.
    pub fn report_y(&self, y: Coord) -> f64 {
        let mm = y as f64 / 1e6;
        if self.source_y_down { -mm } else { mm }
    }

    /// `p` as `(x, y) mm` in the source tool's coordinates, for messages.
    pub fn at_mm(&self, p: Point) -> String {
        format!("({:.3}, {:.3}) mm", p.x as f64 / 1e6, self.report_y(p.y))
    }

    // ----------------------------------------------------------------- structure

    /// The copper stackup.
    #[inline]
    pub fn stackup(&self) -> &Stackup {
        &self.stackup
    }

    /// Mutable stackup metadata (Dk, reference planes). The layer count cannot change.
    #[inline]
    pub fn stackup_mut(&mut self) -> &mut Stackup {
        &mut self.stackup
    }

    /// Board outline.
    #[inline]
    pub fn outline(&self) -> &Polygon {
        &self.outline
    }

    /// Copper-to-edge clearance on `layer`: the design's `edge_clearance`, raised to the
    /// fab's required minimum for an outer or inner layer where one is given
    /// (`limits.min_outer_edge_clearance` / `min_inner_edge_clearance`).
    pub fn edge_clearance(&self, layer: LayerId) -> Coord {
        let st = &self.stackup;
        let lim = &self.rules.limits;
        let fab = if layer == st.top() || layer == st.bottom() {
            lim.min_outer_edge_clearance
        } else {
            lim.min_inner_edge_clearance
        };
        self.rules.edge_clearance.max(fab)
    }

    /// The largest [`Board::edge_clearance`] over `layers` (a via's span).
    pub fn edge_clearance_over(&self, layers: LayerSet) -> Coord {
        layers.iter().map(|l| self.edge_clearance(l)).max().unwrap_or(self.rules.edge_clearance)
    }

    /// `true` if `p` is inside the outline and at least `clear` from every outline edge
    /// (exact; indexed, so cheap enough for every lattice node of a search).
    pub fn edge_ok(&self, p: Point, clear: Coord) -> bool {
        self.outline_index.clear_of_edges(p, clear)
    }

    /// `true` if the whole segment `a`–`b` is inside the outline and at least `clear`
    /// from every outline edge (exact). Both ends inside is not enough on a concave
    /// outline: a straight piece can cut across a notch between them.
    pub fn segment_edge_ok(&self, a: Point, b: Point, clear: Coord) -> bool {
        let seg = crate::geom::Segment::new(a, b);
        self.edge_ok(a, clear)
            && self.edge_ok(b, clear)
            && self
                .outline_index
                .polygon()
                .edges()
                .all(|e| crate::geom::segment::segment_segment_dist_cmp(&seg, &e, clear) != std::cmp::Ordering::Less)
    }

    /// Bounding box of the outline.
    #[inline]
    pub fn bbox(&self) -> Rect {
        self.outline.bbox()
    }

    /// The spatial index (read-only).
    #[inline]
    pub fn index(&self) -> &SpatialIndex {
        &self.index
    }

    // ----------------------------------------------------------------- library

    /// Adds a padstack definition.
    pub fn add_padstack(&mut self, ps: Padstack) -> PadstackId {
        self.padstacks.insert(ps)
    }

    /// `true` if `net` needs a continuous return path: a differential-pair net, a member or
    /// reference of a match group, or a net of a class with an impedance target.
    pub fn return_sensitive(&self, net: NetId) -> bool {
        let class = self.rules.class(self.net(net).class);
        class.impedance.is_some()
            || class.diff_impedance.is_some()
            || self.diff_pairs().any(|(_, p)| p.p == net || p.n == net)
            || self.match_groups.iter().any(|g| g.nets.contains(&net) || g.reference == Some(net))
    }

    /// Layers on which copper of a pad's net meets the pad: track ends on its copper and
    /// copper areas of the net at its centre.
    pub fn pad_layers_used(&self, id: PadId) -> LayerSet {
        let pad = self.pad(id);
        let Some(net) = pad.net else { return LayerSet::EMPTY };
        let mut used = LayerSet::EMPTY;
        for (l, s) in &pad.shapes {
            let hit = self.query_rect(*l, s.bbox()).any(|it| match it {
                ItemRef::Track(t) => {
                    let t = self.track(t);
                    t.net == net && (s.contains_point(t.seg.a) || s.contains_point(t.seg.b))
                }
                _ => false,
            });
            if hit {
                used.insert(*l);
            }
        }
        for a in self.areas_of(net) {
            if pad.layers.contains(a.layer) && a.contains(pad.position) {
                used.insert(a.layer);
            }
        }
        used
    }

    /// Unused barrel (nm) of a through-hole pad's pin when its net uses `used` layers
    /// there: the signal enters the pin on the component's side, so that layer counts as
    /// used too, and a trace leaving on the far side uses the whole barrel. 0 for
    /// surface-mount pads.
    pub fn pin_stub(&self, id: PadId, used: LayerSet) -> Coord {
        let pad = self.pad(id);
        if pad.drill.is_none() || pad.layers.count() < 2 {
            return 0;
        }
        let st = self.stackup();
        let mount = match self.component(pad.component).placement.side {
            Side::Front => st.top(),
            Side::Back => st.bottom(),
        };
        let mut used = used;
        used.insert(mount);
        st.via_stub(pad.layers, used)
    }

    /// Layers on which copper of the via's own net meets the via: track ends at its centre,
    /// pads under it, and copper areas (zones, plane layers) of the net at its centre.
    pub fn via_layers_used(&self, via: &Via) -> LayerSet {
        let mut used = LayerSet::EMPTY;
        for (l, s) in &via.shapes {
            let hit = self.query_rect(*l, s.bbox()).any(|it| match it {
                ItemRef::Track(t) => {
                    let t = self.track(t);
                    t.net == via.net && (t.seg.a == via.position || t.seg.b == via.position)
                }
                ItemRef::Pad(p) => {
                    let p = self.pad(p);
                    p.net == Some(via.net) && p.shape_on(*l).is_some_and(|ps| ps.intersects(s))
                }
                _ => false,
            });
            if hit {
                used.insert(*l);
            }
        }
        for a in self.areas_of(via.net) {
            if via.layers.contains(a.layer) && a.contains(via.position) {
                used.insert(a.layer);
            }
        }
        used
    }

    /// `true` if `via` is a laser microvia: its padstack says so, or (unspecified) it spans
    /// exactly one dielectric without being a through via (as it would be on a two-layer
    /// board). Microvias get the microvia fab limits.
    pub fn is_microvia(&self, via: &Via) -> bool {
        let st = self.stackup();
        let through = via.layers.first() == Some(st.top()) && via.layers.last() == Some(st.bottom());
        let one =
            via.layers.count() == 2 && via.layers.first().zip(via.layers.last()).is_some_and(|(a, b)| b.0 == a.0 + 1);
        !through && self.padstack(via.padstack).laser.unwrap_or(one)
    }

    /// Padstack by id.
    #[inline]
    pub fn padstack(&self, id: PadstackId) -> &Padstack {
        &self.padstacks[id]
    }

    /// Padstack by name.
    pub fn padstack_by_name(&self, name: &str) -> Option<PadstackId> {
        self.padstacks.iter().find(|(_, p)| p.name == name).map(|(id, _)| id)
    }

    /// All padstacks.
    pub fn padstacks(&self) -> impl Iterator<Item = (PadstackId, &Padstack)> {
        self.padstacks.iter()
    }

    /// Adds a footprint definition.
    pub fn add_footprint(&mut self, fp: Footprint) -> FootprintId {
        self.footprints.insert(fp)
    }

    /// Footprint by id.
    #[inline]
    pub fn footprint(&self, id: FootprintId) -> &Footprint {
        &self.footprints[id]
    }

    /// All footprints.
    pub fn footprints(&self) -> impl Iterator<Item = (FootprintId, &Footprint)> {
        self.footprints.iter()
    }

    // ----------------------------------------------------------------- nets

    /// Adds a net; its kind is classified from the name and the class defaults to the
    /// rule set's default class.
    pub fn add_net(&mut self, name: impl Into<String>, class: Option<NetClassId>) -> Result<NetId, BoardError> {
        let name = name.into();
        if self.net_by_name.contains_key(&name) {
            return Err(BoardError::DuplicateNet(name));
        }
        let id = self.nets.insert(Net {
            kind: NetKind::classify(&name),
            name: name.clone(),
            class: class.unwrap_or(self.rules.default_class()),
            pads: Vec::new(),
        });
        self.net_by_name.insert(name, id);
        Ok(id)
    }

    /// Net by id.
    #[inline]
    pub fn net(&self, id: NetId) -> &Net {
        &self.nets[id]
    }

    /// Net by name.
    #[inline]
    pub fn net_by_name(&self, name: &str) -> Option<NetId> {
        self.net_by_name.get(name).copied()
    }

    /// All nets in creation order.
    pub fn nets(&self) -> impl Iterator<Item = (NetId, &Net)> {
        self.nets.iter()
    }

    /// Number of nets.
    #[inline]
    pub fn net_count(&self) -> usize {
        self.nets.len()
    }

    /// Changes a net's class.
    pub fn set_net_class(&mut self, net: NetId, class: NetClassId) {
        self.nets[net].class = class;
    }

    /// Overrides a net's electrical kind.
    pub fn set_net_kind(&mut self, net: NetId, kind: NetKind) {
        self.nets[net].kind = kind;
    }

    /// Effective class of an optional net (unconnected copper uses the default class).
    #[inline]
    pub fn class_of(&self, net: Option<NetId>) -> NetClassId {
        net.map_or(self.rules.default_class(), |n| self.nets[n].class)
    }

    /// Required clearance between copper of two (optional) nets on a layer.
    #[inline]
    ///
    /// The two nets of a differential pair only need the pair's own gap on that layer
    /// (`LayerRule::diff_pair_gap` of the pair's class), never less than the fabrication
    /// minimum: the coupled legs run closer than the class clearance by design.
    pub fn required_clearance(&self, layer: LayerId, a: Option<NetId>, b: Option<NetId>) -> Coord {
        self.signal_clearance(layer, a, b).max(self.voltage_clearance(layer, a, b))
    }

    /// Spacing for the voltage between the nets of `a` and `b` (IPC-2221B, by the classes'
    /// `voltage`; internal or external column by layer). Neck-down never relaxes it.
    pub fn voltage_clearance(&self, layer: LayerId, a: Option<NetId>, b: Option<NetId>) -> Coord {
        if a.is_some() && a == b {
            return 0;
        }
        let st = self.stackup();
        let external = layer == st.top() || layer == st.bottom();
        self.rules.voltage_spacing(self.class_of(a), self.class_of(b), external)
    }

    /// [`Board::required_clearance`] without the voltage term.
    fn signal_clearance(&self, layer: LayerId, a: Option<NetId>, b: Option<NetId>) -> Coord {
        let base = self.rules.clearance(layer, self.class_of(a), self.class_of(b));
        if let (Some(a), Some(b)) = (a, b) {
            if a != b {
                if let Some(pid) = self.diff_pair_of(a).filter(|&p| self.diff_pair_of(b) == Some(p)) {
                    let pair = &self.diff_pairs[pid];
                    let class = pair.class.unwrap_or(self.nets[a].class);
                    let class = self.rules.class(class);
                    if let Some(legs) = class.diff_pair_clearance.or(class.rule(layer).diff_pair_gap) {
                        return base.min(legs.max(self.rules.limits.min_clearance));
                    }
                }
            }
        }
        base
    }

    // ----------------------------------------------------------------- components & pads

    /// Places a component, instantiating all of its pads in board coordinates.
    pub fn place_component(
        &mut self,
        refdes: impl Into<String>,
        footprint: FootprintId,
        placement: Placement,
    ) -> Result<ComponentId, BoardError> {
        let refdes = refdes.into();
        if self.components.values().any(|c| c.refdes == refdes) {
            return Err(BoardError::DuplicateRefdes(refdes));
        }
        let t = placement.transform();
        let back = placement.side == Side::Back;
        let fp = &self.footprints[footprint];
        let courtyard = fp.courtyard.as_ref().map(|c| c.transformed(&t));
        let mut new_pads = Vec::with_capacity(fp.pins.len());
        for pin in &fp.pins {
            let ps = &self.padstacks[pin.padstack];
            let pin_t = Transform::new(pin.offset, pin.rotation_mdeg, false);
            let shapes: Vec<(LayerId, Shape)> = ps
                .shapes
                .iter()
                .map(|(l, s)| {
                    let layer = if back { self.stackup.flip(*l) } else { *l };
                    (layer, s.transformed(&pin_t).transformed(&t))
                })
                .collect();
            for (_, s) in &shapes {
                check_rect(&s.bbox())?;
            }
            new_pads.push(Pad {
                component: ComponentId::default(),
                pin: pin.name.clone(),
                net: None,
                padstack: pin.padstack,
                position: t.apply(pin.offset),
                layers: shapes.iter().map(|(l, _)| *l).collect(),
                shapes,
                drill: ps.drill,
                thermal: PadThermal::default(),
                mask: None,
            });
        }
        let cid = self.components.insert(Component {
            refdes,
            footprint,
            placement,
            pads: Vec::new(),
            courtyard,
            neckdown: false,
            power_w: None,
            part_number: None,
        });
        let mut ids = Vec::with_capacity(new_pads.len());
        for mut pad in new_pads {
            pad.component = cid;
            let shapes = pad.shapes.clone();
            let id = self.pads.insert(pad);
            for (l, s) in shapes {
                self.index.insert(l, s.bbox(), ItemRef::Pad(id));
            }
            ids.push(id);
        }
        self.components[cid].pads = ids;
        Ok(cid)
    }

    /// Component by id.
    #[inline]
    pub fn component(&self, id: ComponentId) -> &Component {
        &self.components[id]
    }

    /// All components.
    pub fn components(&self) -> impl Iterator<Item = (ComponentId, &Component)> {
        self.components.iter()
    }

    /// Component by reference designator.
    pub fn component_by_refdes(&self, refdes: &str) -> Option<ComponentId> {
        self.components.iter().find(|(_, c)| c.refdes == refdes).map(|(id, _)| id)
    }

    /// Enables / disables neck-down rules inside a component's courtyard.
    pub fn set_component_neckdown(&mut self, id: ComponentId, enabled: bool) {
        self.components[id].neckdown = enabled;
    }

    /// Sets a pad's solder-mask openings.
    pub fn set_pad_mask(&mut self, id: PadId, mask: Option<PadMask>) {
        self.pads[id].mask = mask;
    }

    /// Sets how a via's hole is finished (fill, capping).
    pub fn set_via_finish(&mut self, id: ViaId, finish: ViaFinish) {
        self.vias[id].finish = finish;
    }

    /// Whether a via is filled and capped: its own finish, else the board's, and a via of
    /// a via-in-pad padstack (VIPPO) is unless it says otherwise.
    pub fn via_filled_and_capped(&self, v: &Via) -> bool {
        let vippo = self.padstack(v.padstack).allow_via_in_pad;
        let lim = &self.rules.limits;
        v.finish.filled.unwrap_or(vippo || lim.vias_filled) && v.finish.capped.unwrap_or(vippo || lim.vias_capped)
    }

    /// Whether a via is bare through the solder mask on one side (`top`, else bottom): its
    /// own tenting, else the board's (`limits.vias_open_top` / `vias_open_bottom`).
    pub fn via_mask_open(&self, v: &Via, top: bool) -> bool {
        let lim = &self.rules.limits;
        let tented = if top { v.finish.tented_top } else { v.finish.tented_bottom };
        tented.map_or(if top { lim.vias_open_top } else { lim.vias_open_bottom }, |t| !t)
    }

    /// Sets a pad's own thermal-relief settings.
    pub fn set_pad_thermal(&mut self, id: PadId, thermal: PadThermal) {
        self.pads[id].thermal = thermal;
    }

    /// Sets the power a component dissipates (W).
    pub fn set_component_power(&mut self, id: ComponentId, watts: Option<f64>) {
        self.components[id].power_w = watts;
    }

    /// Sets a component's part number.
    pub fn set_component_part_number(&mut self, id: ComponentId, pn: impl Into<String>) {
        self.components[id].part_number = Some(pn.into());
    }

    /// Pad by id.
    #[inline]
    pub fn pad(&self, id: PadId) -> &Pad {
        &self.pads[id]
    }

    /// All pads.
    pub fn pads(&self) -> impl Iterator<Item = (PadId, &Pad)> {
        self.pads.iter()
    }

    /// Number of pads.
    #[inline]
    pub fn pad_count(&self) -> usize {
        self.pads.len()
    }

    /// Pad by `refdes` and pin name.
    pub fn pad_by_pin(&self, refdes: &str, pin: &str) -> Option<PadId> {
        let c = self.component_by_refdes(refdes)?;
        self.components[c].pads.iter().copied().find(|&p| self.pads[p].pin == pin)
    }

    /// `REFDES-PIN` label of a pad.
    pub fn pad_label(&self, id: PadId) -> String {
        let p = &self.pads[id];
        format!("{}-{}", self.components[p.component].refdes, p.pin)
    }

    /// Connects a pad to a net. Re-connecting to the same net is a no-op; connecting a pad
    /// that already belongs to a different net is an error (a netlist short).
    pub fn connect_pad(&mut self, pad: PadId, net: NetId) -> Result<(), BoardError> {
        match self.pads[pad].net {
            Some(n) if n == net => Ok(()),
            Some(n) => Err(BoardError::PadAlreadyConnected {
                pad: self.pad_label(pad),
                existing: self.nets[n].name.clone(),
                requested: self.nets[net].name.clone(),
            }),
            None => {
                self.pads[pad].net = Some(net);
                self.nets[net].pads.push(pad);
                Ok(())
            }
        }
    }

    // ----------------------------------------------------------------- tracks & vias

    /// Adds a track segment.
    pub fn add_track(
        &mut self,
        net: NetId,
        layer: LayerId,
        a: Point,
        b: Point,
        width: Coord,
        fixed: FixedState,
    ) -> Result<TrackId, BoardError> {
        let t = Track { net, layer, seg: Segment::new(a, b), width, fixed };
        let bbox = t.shape().bbox();
        check_rect(&bbox)?;
        let id = self.tracks.insert(t);
        self.index.insert(layer, bbox, ItemRef::Track(id));
        Ok(id)
    }

    /// Removes a track segment.
    pub fn remove_track(&mut self, id: TrackId) -> Option<Track> {
        let t = self.tracks.remove(id)?;
        let removed = self.index.remove(t.layer, t.shape().bbox(), ItemRef::Track(id));
        debug_assert!(removed, "spatial index out of sync");
        Some(t)
    }

    /// Track by id.
    #[inline]
    pub fn track(&self, id: TrackId) -> &Track {
        &self.tracks[id]
    }

    /// Track by id, if it still exists.
    #[inline]
    pub fn get_track(&self, id: TrackId) -> Option<&Track> {
        self.tracks.get(id)
    }

    /// All tracks.
    pub fn tracks(&self) -> impl Iterator<Item = (TrackId, &Track)> {
        self.tracks.iter()
    }

    /// Number of track segments.
    #[inline]
    pub fn track_count(&self) -> usize {
        self.tracks.len()
    }

    /// Changes a track's lock state.
    pub fn set_track_fixed(&mut self, id: TrackId, fixed: FixedState) {
        self.tracks[id].fixed = fixed;
    }

    /// Via by id, if it still exists.
    #[inline]
    pub fn get_via(&self, id: ViaId) -> Option<&Via> {
        self.vias.get(id)
    }

    /// Changes a via's lock state.
    pub fn set_via_fixed(&mut self, id: ViaId, fixed: FixedState) {
        self.vias[id].fixed = fixed;
    }

    /// Adds a via. `span` restricts a padstack to a sub-range of layers (blind / buried /
    /// micro vias); `None` uses every layer the padstack has copper on.
    pub fn add_via(
        &mut self,
        net: NetId,
        position: Point,
        padstack: PadstackId,
        span: Option<(LayerId, LayerId)>,
        fixed: FixedState,
    ) -> Result<ViaId, BoardError> {
        let ps = &self.padstacks[padstack];
        let allowed = span.map_or(LayerSet::all(64), |(a, b)| LayerSet::span(a, b));
        let shapes: Vec<(LayerId, Shape)> =
            ps.shapes.iter().filter(|(l, _)| allowed.contains(*l)).map(|(l, s)| (*l, s.translated(position))).collect();
        if shapes.is_empty() {
            return Err(BoardError::EmptyViaSpan(ps.name.clone()));
        }
        for (_, s) in &shapes {
            check_rect(&s.bbox())?;
        }
        let via = Via {
            net,
            position,
            padstack,
            layers: shapes.iter().map(|(l, _)| *l).collect(),
            drill: ps.drill,
            shapes,
            fixed,
            finish: ViaFinish::default(),
            pads_removed: LayerSet::default(),
        };
        let entries: Vec<(LayerId, Rect)> = via.shapes.iter().map(|(l, s)| (*l, s.bbox())).collect();
        let id = self.vias.insert(via);
        for (l, bbox) in entries {
            self.index.insert(l, bbox, ItemRef::Via(id));
        }
        Ok(id)
    }

    /// Removes a via's pad on `layer` (a non-functional pad): its copper there becomes the
    /// plated hole wall, a circle of the drill. Ignored for a layer the via does not span,
    /// or a via without a drill.
    pub fn remove_via_pad(&mut self, id: ViaId, layer: LayerId) {
        let v = &self.vias[id];
        let Some(drill) = v.drill.filter(|&d| d > 0) else { return };
        let Some(k) = v.shapes.iter().position(|(l, _)| *l == layer) else { return };
        let old = v.shapes[k].1.bbox();
        let wall = Shape::circle(v.position, drill / 2);
        let removed = self.index.remove(layer, old, ItemRef::Via(id));
        debug_assert!(removed, "spatial index out of sync");
        self.index.insert(layer, wall.bbox(), ItemRef::Via(id));
        let v = &mut self.vias[id];
        v.shapes[k].1 = wall;
        v.pads_removed.insert(layer);
    }

    /// Removes a via.
    pub fn remove_via(&mut self, id: ViaId) -> Option<Via> {
        let v = self.vias.remove(id)?;
        for (l, s) in &v.shapes {
            let removed = self.index.remove(*l, s.bbox(), ItemRef::Via(id));
            debug_assert!(removed, "spatial index out of sync");
        }
        Some(v)
    }

    /// Via by id.
    #[inline]
    pub fn via(&self, id: ViaId) -> &Via {
        &self.vias[id]
    }

    /// All vias.
    pub fn vias(&self) -> impl Iterator<Item = (ViaId, &Via)> {
        self.vias.iter()
    }

    /// Number of vias.
    #[inline]
    pub fn via_count(&self) -> usize {
        self.vias.len()
    }

    /// Adds a keepout region.
    pub fn add_keepout(&mut self, k: Keepout) -> Result<KeepoutId, BoardError> {
        let bbox = k.shape.bbox();
        check_rect(&bbox)?;
        let layers = k.layers;
        let id = self.keepouts.insert(k);
        for l in layers.iter() {
            self.index.insert(l, bbox, ItemRef::Keepout(id));
        }
        Ok(id)
    }

    /// Adds a rule area that keeps only pours out of `outline` on `layers`: on the list of the
    /// design's own ([`Board::pour_keepouts`]) and, unlike those, as a keepout the pours'
    /// raster is cut by.
    pub fn add_pour_area(&mut self, name: &str, outline: Polygon, layers: LayerSet) -> Result<KeepoutId, BoardError> {
        let area = Keepout {
            name: Some(name.to_owned()),
            shape: Shape::polygon(outline),
            layers,
            kind: KeepoutKind::Pour,
            holes: Vec::new(),
            net: None,
        };
        let id = self.add_keepout(area.clone())?;
        self.pour_keepouts.push(area);
        Ok(id)
    }

    /// Lets the pours' raster be cut by the areas the design keeps pours out of (the named
    /// ones of [`Board::pour_keepouts`]), which it leaves out by default; how many it had not
    /// been cut by.
    pub fn heed_pour_areas(&mut self) -> usize {
        let there = |b: &Board, a: &Keepout| {
            b.keepouts.values().any(|k| {
                matches!(k.kind, KeepoutKind::All | KeepoutKind::Pour) && k.shape == a.shape && k.layers == a.layers
            })
        };
        let areas: Vec<Keepout> =
            self.pour_keepouts.iter().filter(|a| a.name.is_some() && !there(self, a)).cloned().collect();
        let mut n = 0;
        for a in areas {
            n += usize::from(self.add_keepout(Keepout { kind: KeepoutKind::Pour, ..a }).is_ok());
        }
        n
    }

    /// Takes off the keepouts this copy of `base` was given for a time. Its keepouts are
    /// then `base`'s own again (one [`Design`]), so what is remembered of one board
    /// (`memo`) still serves the other.
    pub fn restore_keepouts(&mut self, base: &Board) {
        let own: Vec<KeepoutId> = self.keepouts.keys().filter(|&k| !base.keepouts.contains_key(k)).collect();
        for k in own {
            self.remove_keepout(k);
        }
        debug_assert_eq!(self.keepouts.len(), base.keepouts.len(), "not a copy of the board");
        self.keepouts = base.keepouts.clone();
    }

    /// Removes a keepout region (and its index entries).
    pub fn remove_keepout(&mut self, id: KeepoutId) -> Option<Keepout> {
        let k = self.keepouts.remove(id)?;
        let bbox = k.shape.bbox();
        for l in k.layers.iter() {
            let removed = self.index.remove(l, bbox, ItemRef::Keepout(id));
            debug_assert!(removed, "spatial index out of sync");
        }
        Some(k)
    }

    /// Keepout by id.
    #[inline]
    pub fn keepout(&self, id: KeepoutId) -> &Keepout {
        &self.keepouts[id]
    }

    /// Adds a copper zone. Zones are not in the clearance index (they are refilled around
    /// new copper); they only take part in connectivity.
    pub fn add_zone(&mut self, z: Zone) -> Result<ZoneId, BoardError> {
        check_rect(&z.outline.bbox())?;
        if z.layer.idx() >= self.stackup.len() {
            return Err(BoardError::UnknownLayer(z.layer));
        }
        if !self.nets.contains_key(z.net) {
            return Err(BoardError::UnknownNet);
        }
        Ok(self.zones.insert(z))
    }

    /// Records that two pads are connected inside their component (a jumper pad group, a
    /// flow-through part, a net tie): connectivity treats them as one island.
    pub fn link_pads(&mut self, a: PadId, b: PadId) {
        if a != b && !self.pad_links.contains(&(a, b)) && !self.pad_links.contains(&(b, a)) {
            self.pad_links.push((a, b));
        }
    }

    /// Internally connected pad pairs.
    pub fn pad_links(&self) -> &[(PadId, PadId)] {
        &self.pad_links
    }

    /// Removes a zone.
    pub fn remove_zone(&mut self, id: ZoneId) -> Option<Zone> {
        self.zones.remove(id)
    }

    /// Zone by id.
    #[inline]
    pub fn zone(&self, id: ZoneId) -> &Zone {
        &self.zones[id]
    }

    /// All zones.
    pub fn zones(&self) -> impl Iterator<Item = (ZoneId, &Zone)> {
        self.zones.iter()
    }

    /// Every copper area: explicit zones plus the whole-board fill of each plane layer whose
    /// `plane_net` names a net of the board.
    pub fn copper_areas(&self) -> Vec<CopperArea> {
        let mut out: Vec<CopperArea> = self
            .zones
            .iter()
            .map(|(id, z)| CopperArea {
                zone: Some(id),
                net: z.net,
                layer: z.layer,
                outline: z.outline.clone(),
                holes: z.holes.clone(),
                piece: None,
            })
            .collect();
        for l in self.stackup.ids() {
            let layer = self.stackup.layer(l);
            if layer.kind == LayerKind::Signal {
                continue;
            }
            if let Some(net) = layer.plane_net.as_deref().and_then(|n| self.net_by_name(n)) {
                out.push(CopperArea {
                    zone: None,
                    net,
                    layer: l,
                    outline: self.outline.clone(),
                    holes: Vec::new(),
                    piece: None,
                });
            }
        }
        out
    }

    /// Copper areas of one net.
    pub fn areas_of(&self, net: NetId) -> Vec<CopperArea> {
        self.copper_areas().into_iter().filter(|a| a.net == net).collect()
    }

    /// All keepouts.
    pub fn keepouts(&self) -> impl Iterator<Item = (KeepoutId, &Keepout)> {
        self.keepouts.iter()
    }

    // ----------------------------------------------------------------- high-speed metadata

    /// Declares a differential pair.
    pub fn add_diff_pair(
        &mut self,
        name: impl Into<String>,
        p: NetId,
        n: NetId,
        class: Option<NetClassId>,
    ) -> Result<DiffPairId, BoardError> {
        let name = name.into();
        if p == n {
            return Err(BoardError::DegenerateDiffPair(name));
        }
        for net in [p, n] {
            if self.diff_pair_of(net).is_some() {
                return Err(BoardError::NetAlreadyPaired(self.nets[net].name.clone()));
            }
        }
        let id = self.diff_pairs.insert(DiffPair { name, p, n, class });
        self.pair_of_net.insert(p, id);
        self.pair_of_net.insert(n, id);
        Ok(id)
    }

    /// Differential pair by id.
    #[inline]
    pub fn diff_pair(&self, id: DiffPairId) -> &DiffPair {
        &self.diff_pairs[id]
    }

    /// Sets (or clears) a pair's class override: the rules its coupled routing follows
    /// instead of the P net's class.
    pub fn set_diff_pair_class(&mut self, id: DiffPairId, class: Option<NetClassId>) {
        self.diff_pairs[id].class = class;
    }

    /// All differential pairs.
    pub fn diff_pairs(&self) -> impl Iterator<Item = (DiffPairId, &DiffPair)> {
        self.diff_pairs.iter()
    }

    /// The KiCad `skew` rule a net is checked against: its last matching one (a later
    /// rule takes a net from an earlier one; [`Board::skew_rules`] keeps each net in that
    /// one only).
    pub fn skew_rule_of(&self, net: NetId) -> Option<&SkewRule> {
        self.skew_rules.iter().find(|r| r.nets.contains(&net))
    }

    /// The pair a net belongs to.
    pub fn diff_pair_of(&self, net: NetId) -> Option<DiffPairId> {
        self.pair_of_net.get(&net).copied()
    }

    /// The other net of `net`'s differential pair.
    pub fn pair_partner(&self, net: NetId) -> Option<NetId> {
        let d = &self.diff_pairs[self.diff_pair_of(net)?];
        Some(if d.p == net { d.n } else { d.p })
    }

    /// Infers differential pairs from naming conventions — suffix pairs `_P`/`_N`, `+`/`-`,
    /// `_DP`/`_DN` and `_T`/`_C` (DDR4 true/complement) — for nets not already paired.
    /// Returns the ids of the newly created pairs, in net order.
    pub fn infer_diff_pairs(&mut self) -> Vec<DiffPairId> {
        const SUFFIXES: [(&str, &str); 4] = [("_P", "_N"), ("+", "-"), ("_DP", "_DN"), ("_T", "_C")];
        let mut found = Vec::new();
        let names: Vec<(NetId, String)> = self.nets.iter().map(|(id, n)| (id, n.name.clone())).collect();
        for (p_id, name) in names {
            for (ps, ns) in SUFFIXES {
                let Some(stem) = name.strip_suffix(ps) else { continue };
                let Some(n_id) = self.net_by_name(&format!("{stem}{ns}")) else { continue };
                if self.diff_pair_of(p_id).is_none() && self.diff_pair_of(n_id).is_none() {
                    let stem = stem.trim_end_matches('_').to_owned();
                    if let Ok(id) = self.add_diff_pair(stem, p_id, n_id, None) {
                        found.push(id);
                    }
                }
                break;
            }
        }
        found
    }

    // ----------------------------------------------------------------- generic item access

    /// Layers an item occupies.
    pub fn item_layers(&self, item: ItemRef) -> LayerSet {
        match item {
            ItemRef::Pad(id) => self.pads[id].layers,
            ItemRef::Track(id) => LayerSet::single(self.tracks[id].layer),
            ItemRef::Via(id) => self.vias[id].layers,
            ItemRef::Keepout(id) => self.keepouts[id].layers,
        }
    }

    /// Shape of an item on a layer (`None` if it is not present there).
    pub fn item_shape(&self, item: ItemRef, layer: LayerId) -> Option<Cow<'_, Shape>> {
        match item {
            ItemRef::Pad(id) => self.pads[id].shape_on(layer).map(Cow::Borrowed),
            ItemRef::Track(id) => {
                let t = &self.tracks[id];
                (t.layer == layer).then(|| Cow::Owned(t.shape()))
            }
            ItemRef::Via(id) => self.vias[id].shape_on(layer).map(Cow::Borrowed),
            ItemRef::Keepout(id) => {
                let k = &self.keepouts[id];
                k.layers.contains(layer).then_some(Cow::Borrowed(&k.shape))
            }
        }
    }

    /// Net of an item (`None` for unconnected pads and keepouts).
    pub fn item_net(&self, item: ItemRef) -> Option<NetId> {
        match item {
            ItemRef::Pad(id) => self.pads[id].net,
            ItemRef::Track(id) => Some(self.tracks[id].net),
            ItemRef::Via(id) => Some(self.vias[id].net),
            ItemRef::Keepout(_) => None,
        }
    }

    /// Lock state of an item (pads and keepouts are always [`FixedState::System`]).
    pub fn item_fixed(&self, item: ItemRef) -> FixedState {
        match item {
            ItemRef::Track(id) => self.tracks[id].fixed,
            ItemRef::Via(id) => self.vias[id].fixed,
            ItemRef::Pad(_) | ItemRef::Keepout(_) => FixedState::System,
        }
    }

    /// `true` if the referenced item still exists.
    pub fn contains_item(&self, item: ItemRef) -> bool {
        match item {
            ItemRef::Pad(id) => self.pads.contains_key(id),
            ItemRef::Track(id) => self.tracks.contains_key(id),
            ItemRef::Via(id) => self.vias.contains_key(id),
            ItemRef::Keepout(id) => self.keepouts.contains_key(id),
        }
    }

    /// A representative location of an item (pad/via center, track midpoint, keepout bbox
    /// center).
    pub fn item_anchor(&self, item: ItemRef) -> Point {
        match item {
            ItemRef::Pad(id) => self.pads[id].position,
            ItemRef::Track(id) => {
                let s = self.tracks[id].seg;
                s.a.midpoint(s.b)
            }
            ItemRef::Via(id) => self.vias[id].position,
            ItemRef::Keepout(id) => self.keepouts[id].shape.bbox().center(),
        }
    }

    // ----------------------------------------------------------------- queries

    /// Candidate items whose bounding box touches `rect` on `layer`.
    pub fn query_rect(&self, layer: LayerId, rect: Rect) -> impl Iterator<Item = ItemRef> + '_ {
        self.index.query(layer, rect)
    }

    /// `true` if `p` is inside the courtyard of a component with neck-down enabled, or in
    /// a neck region.
    pub fn in_neckdown_region(&self, p: Point) -> bool {
        self.in_neck_courtyard(p) || self.neck_regions.iter().any(|r| r.outline.contains(p))
    }

    fn in_neck_courtyard(&self, p: Point) -> bool {
        self.rules.neckdown.is_some()
            && self.components.values().any(|c| c.neckdown && c.courtyard.as_ref().is_some_and(|cy| cy.contains(p)))
    }

    /// Regions containing both `a` and `b` on `layer`, with the value `f` picks.
    fn neck_value(
        &self,
        layer: LayerId,
        a: Point,
        b: Point,
        f: impl Fn(&NeckRegion) -> Option<Coord>,
    ) -> Option<Coord> {
        self.neck_regions
            .iter()
            .filter(|r| r.layers.is_none_or(|ls| ls.contains(layer)))
            .filter_map(|r| f(r).filter(|_| r.outline.contains(a) && r.outline.contains(b)))
            .min()
    }

    /// The relaxed track width between `a` and `b` on `layer`, if a neck-down courtyard or a
    /// neck region with a width holds both (the narrowest applies).
    pub fn neck_width(&self, layer: LayerId, a: Point, b: Point) -> Option<Coord> {
        let court = self.rules.neckdown.filter(|_| self.in_neck_courtyard(a) && self.in_neck_courtyard(b));
        let region = self.neck_value(layer, a, b, |r| r.width);
        court.map(|n| n.trace_width).into_iter().chain(region).min()
    }

    /// [`Board::neck_width`] for `net`'s tracks: never below the fab minimum, nor below the
    /// minimum width its class declares (a `track_width min` wins over a neck-down).
    pub fn neck_width_for(&self, net: NetId, layer: LayerId, a: Point, b: Point) -> Option<Coord> {
        let floor = self.rules.class(self.net(net).class).min_trace_width.unwrap_or(0);
        self.neck_width(layer, a, b).map(|w| w.max(self.rules.limits.min_trace_width).max(floor))
    }

    /// The width DRC accepts for `net`'s track `seg` on `layer` where a neck-down applies:
    /// a neck region with a width counts when the track touches it (KiCad: the whole
    /// item), a neck-down courtyard when it holds both ends. Never above what the router
    /// uses ([`Board::neck_width_for`]).
    pub fn drc_neck_width_for(&self, layer: LayerId, seg: Segment, width: Coord) -> Option<Coord> {
        let shape = Shape::track(seg.a, seg.b, width);
        let court = self.rules.neckdown.filter(|_| self.in_neck_courtyard(seg.a) && self.in_neck_courtyard(seg.b));
        let region = self
            .neck_regions
            .iter()
            .filter(|r| r.layers.is_none_or(|ls| ls.contains(layer)))
            .filter_map(|r| r.width.filter(|_| r.touches(&shape)))
            .min();
        // Floored at the fab minimum only: an area or courtyard rule is written after the
        // net's own and wins in KiCad (the router still floors at the class minimum).
        court.map(|n| n.trace_width).into_iter().chain(region).min().map(|w| w.max(self.rules.limits.min_trace_width))
    }

    /// The relaxed clearance between copper at `a` and `b` on `layer`, if a neck-down
    /// courtyard or a neck region with a clearance holds both (what router probes use: it
    /// never relaxes more than [`Board::neck_clearance_of`], so routed copper passes DRC).
    pub fn neck_clearance(&self, layer: LayerId, a: Point, b: Point) -> Option<Coord> {
        let court = self.rules.neckdown.filter(|_| self.in_neck_courtyard(a) && self.in_neck_courtyard(b));
        let region = self.neck_value(layer, a, b, |r| r.clearance);
        court.map(|n| n.clearance).into_iter().chain(region).min()
    }

    /// The relaxed clearance DRC grants copper shapes `sa` and `sb` on `layer`: a neck
    /// region with a clearance applies when either shape touches it (KiCad tests an area or
    /// courtyard condition on both items of the pair, whole items); a neck-down courtyard
    /// when it holds both anchors.
    pub fn neck_clearance_of(&self, layer: LayerId, sa: &Shape, sb: &Shape) -> Option<Coord> {
        // The anchor of a shape: a track's midpoint, a pad's centre.
        let at = |s: &Shape| match &s.core {
            crate::geom::Core::Point(p) => *p,
            crate::geom::Core::Segment(g) => g.a.midpoint(g.b),
            crate::geom::Core::Polygon(p) => p.bbox().center(),
        };
        let court = self.rules.neckdown.filter(|_| self.in_neck_courtyard(at(sa)) && self.in_neck_courtyard(at(sb)));
        let region = self
            .neck_regions
            .iter()
            .filter(|r| r.layers.is_none_or(|ls| ls.contains(layer)))
            .filter_map(|r| r.clearance.filter(|_| r.touches(sa) || r.touches(sb)))
            .min();
        court.map(|n| n.clearance).into_iter().chain(region).min()
    }

    /// Clearance router probes keep between copper of nets `a` and `b` on `layer` whose
    /// anchors are `pa` and `pb`: the layer-aware class clearance, relaxed to the
    /// neck-down clearance (never below the fabrication minimum) when both anchors lie in
    /// one neck-down region ([`Board::neck_clearance`]). It is never below what DRC
    /// requires ([`Board::drc_clearance`]), so routed copper is DRC-clean.
    pub fn effective_clearance(
        &self,
        layer: LayerId,
        a: Option<NetId>,
        b: Option<NetId>,
        pa: Point,
        pb: Point,
    ) -> Coord {
        self.relaxed(layer, a, b, self.neck_clearance(layer, pa, pb))
    }

    /// Clearance DRC requires between copper shapes `sa` (net `a`) and `sb` (net `b`) on
    /// `layer`: as [`Board::effective_clearance`], but a neck region relaxes the pair when
    /// either item touches it ([`Board::neck_clearance_of`], KiCad's semantics).
    pub fn drc_clearance(&self, layer: LayerId, a: Option<NetId>, b: Option<NetId>, sa: &Shape, sb: &Shape) -> Coord {
        if self.rules.neckdown.is_none() && self.neck_regions.is_empty() {
            return self.required_clearance(layer, a, b);
        }
        self.relaxed(layer, a, b, self.neck_clearance_of(layer, sa, sb))
    }

    fn relaxed(&self, layer: LayerId, a: Option<NetId>, b: Option<NetId>, neck: Option<Coord>) -> Coord {
        let required = self.required_clearance(layer, a, b);
        match neck {
            Some(c) => required.min(c.max(self.rules.limits.min_clearance)).max(self.voltage_clearance(layer, a, b)),
            None => required,
        }
    }

    /// What a two-item rule condition sees of `item` with copper `shape` (`None` for
    /// keepouts).
    pub fn item_view<'s>(&self, item: ItemRef, shape: &'s Shape) -> Option<crate::item_rule::ItemView<'s>> {
        use crate::item_rule::{ItemKind, ItemView};
        let (kind, pad) = match item {
            ItemRef::Track(_) => (ItemKind::Track, None),
            ItemRef::Via(_) => (ItemKind::Via, None),
            ItemRef::Pad(p) => (ItemKind::Pad, Some(p)),
            ItemRef::Keepout(_) => return None,
        };
        Some(ItemView { kind, net: self.item_net(item), pad, shape })
    }

    /// `true` if `v` meets condition `c` (KiCad semantics: enclosed = the whole item inside
    /// the area, intersects = any overlap).
    pub fn item_cond_holds(&self, c: &crate::item_rule::ItemCond, v: &crate::item_rule::ItemView<'_>) -> bool {
        use crate::item_rule::{ItemCond, glob_match};
        let pad = v.pad.map(|p| &self.pads[p]);
        match c {
            ItemCond::Kind(k) => v.kind == *k,
            ItemCond::NotKind(k) => v.kind != *k,
            ItemCond::SmdPad => pad.is_some_and(|p| p.drill.is_none_or(|d| d == 0)),
            ItemCond::PadNumber(g) => pad.is_some_and(|p| glob_match(g, &p.pin)),
            ItemCond::NotPadNumber(g) => !pad.is_some_and(|p| glob_match(g, &p.pin)),
            ItemCond::Footprint(cs) => pad.is_some_and(|p| cs.contains(&p.component)),
            // (Boxes first: an item is near few areas, and names are matched per item.)
            ItemCond::EnclosedBy(name) => self.rule_areas.iter().any(|a| {
                a.outline.bbox().intersects(&v.shape.bbox())
                    && glob_match(name, &a.name)
                    && v.shape.within(&a.outline, 0)
            }),
            ItemCond::Intersects(name) => self.rule_areas.iter().any(|a| {
                a.outline.bbox().intersects(&v.shape.bbox())
                    && glob_match(name, &a.name)
                    && v.shape.touches_polygon(&a.outline)
            }),
            ItemCond::Nets(ns) => v.net.is_some_and(|n| ns.contains(&n)),
            ItemCond::NotNets(ns) => !v.net.is_some_and(|n| ns.contains(&n)),
        }
    }

    /// The clearance the last matching two-item rule (`Rules::pair_rules`) sets between
    /// `x` and `y` on `layer`, either way round.
    pub fn pair_rule_clearance(
        &self,
        layer: LayerId,
        x: &crate::item_rule::ItemView<'_>,
        y: &crate::item_rule::ItemView<'_>,
    ) -> Option<Coord> {
        let all = |cs: &[crate::item_rule::ItemCond], v| cs.iter().all(|c| self.item_cond_holds(c, v));
        self.rules
            .pair_rules
            .iter()
            .rev()
            .filter(|r| r.layers.is_none_or(|ls| ls.contains(layer)))
            .find(|r| r.alternatives.iter().any(|(a, b)| (all(a, x) && all(b, y)) || (all(a, y) && all(b, x))))
            .map(|r| r.clearance)
    }

    /// The void `area` leaves around `item` of another net: the nets' clearance or the
    /// zone's own clearance, the larger winning, unless a pour rule
    /// (`Rules::pour_clearances`) matches: KiCad takes a zone's clearance as an implicit
    /// rule that custom rules override, so a matching rule replaces it (its fill keeps a
    /// rule's 0.09 mm from a track under a 0.25 mm zone clearance). A padstack's declared
    /// antipad is the floor either way. Fill and the antipad checks share it.
    pub fn plane_void(&self, area: &CopperArea, item: ItemRef) -> Coord {
        let clearance = match self.pour_rule(area.layer, area.net, item) {
            Some(rule) => rule,
            None => {
                self.required_clearance(area.layer, Some(area.net), self.item_net(item)).max(self.area_clearance(area))
            }
        };
        clearance.max(self.item_antipad(item))
    }

    /// The antipad an item's padstack declares (`Padstack::plane_clearance`; 0: none).
    pub fn item_antipad(&self, item: ItemRef) -> Coord {
        let ps = match item {
            ItemRef::Via(v) => self.vias[v].padstack,
            ItemRef::Pad(p) => self.pads[p].padstack,
            _ => return 0,
        };
        self.padstacks[ps].plane_clearance.unwrap_or(0)
    }

    /// Sets a padstack's declared antipad (`Padstack::plane_clearance`).
    pub fn set_plane_clearance(&mut self, ps: PadstackId, clearance: Option<Coord>) {
        self.padstacks[ps].plane_clearance = clearance;
    }

    /// The zone's own clearance for `area` (0 for plane layers and zones without one).
    pub fn area_clearance(&self, area: &CopperArea) -> Coord {
        area.zone.and_then(|z| self.zones[z].clearance).unwrap_or(0)
    }

    /// The clearance a pour of `zone_net` on `layer` keeps from `item` of another net: the
    /// nets' clearance, unless a pour rule (`Rules::pour_clearances`, the last that
    /// matches) says otherwise.
    pub fn pour_clearance(&self, layer: LayerId, zone_net: NetId, item: ItemRef) -> Coord {
        self.pour_rule(layer, zone_net, item)
            .unwrap_or_else(|| self.required_clearance(layer, Some(zone_net), self.item_net(item)))
    }

    /// The clearance the last pour rule (`Rules::pour_clearances`) matching a pour of
    /// `zone_net` on `layer` and `item` asks (at least the fab minimum), if one does.
    pub fn pour_rule(&self, layer: LayerId, zone_net: NetId, item: ItemRef) -> Option<Coord> {
        let comp = match item {
            ItemRef::Pad(p) => Some(self.pads[p].component),
            _ => None,
        };
        let rule = self.rules.pour_clearances.iter().rev().find(|r| {
            r.layers.is_none_or(|ls| ls.contains(layer))
                && r.zone_nets.as_ref().is_none_or(|ns| ns.contains(&zone_net))
                && r.components.as_ref().is_none_or(|cs| comp.is_some_and(|c| cs.contains(&c)))
                && r.item_classes.as_ref().is_none_or(|cs| cs.contains(&self.class_of(self.item_net(item))))
                && r.item_conds.as_ref().is_none_or(|alts| {
                    let shape = self.item_shape(item, layer);
                    let view = shape.as_deref().and_then(|s| self.item_view(item, s));
                    view.is_some_and(|v| alts.iter().any(|cs| cs.iter().all(|c| self.item_cond_holds(c, &v))))
                })
        });
        rule.map(|r| r.clearance.max(self.rules.limits.min_clearance))
    }

    /// Copper of nets other than `net` on `layer` closer than `limits.min_hole_clearance`
    /// to a drill of diameter `drill` at `p` (KiCad `hole_clearance`: it binds for vias
    /// too, wherever the pad clearance is below the hole clearance less the annular
    /// ring). Empty when the limit is 0.
    pub fn hole_copper_conflicts(&self, p: Point, drill: Coord, layer: LayerId, net: Option<NetId>) -> Vec<ItemRef> {
        let hc = self.rules.limits.min_hole_clearance;
        if hc <= 0 {
            return Vec::new();
        }
        let hole = Shape::circle(p, drill / 2);
        let r = drill / 2 + hc;
        self.index
            .query(layer, Rect::from_center(p, r, r))
            .filter(|&it| it.is_copper() && (net.is_none() || self.item_net(it) != net))
            .filter(|&it| self.item_shape(it, layer).is_some_and(|s| !hole.clearance_ok(&s, hc)))
            .collect()
    }

    /// `true` if a drill of diameter `drill` at `p` keeps `limits.min_hole_clearance` from
    /// other nets' copper on every copper layer of `layers` (KiCad `hole_clearance`).
    pub fn hole_clear(&self, p: Point, drill: Coord, layers: LayerSet, net: Option<NetId>) -> bool {
        layers.iter().all(|l| self.hole_copper_conflicts(p, drill, l, net).is_empty())
    }

    /// The drill of a drilled item of another net on `layer`, as (centre, diameter): the
    /// hole other copper keeps `min_hole_clearance` from.
    pub(crate) fn item_hole(&self, item: ItemRef) -> Option<(Point, Coord)> {
        match item {
            ItemRef::Via(v) => self.vias[v].drill.map(|d| (self.vias[v].position, d)),
            ItemRef::Pad(p) => self.pads[p].drill.filter(|&d| d > 0).map(|d| (self.pads[p].position, d)),
            _ => None,
        }
    }

    /// Drilled items (vias, drilled pads) whose hole is too close to a hole of
    /// diameter `drill` at `p` spanning `layers`: the walls closer than
    /// `limits.min_hole_to_hole`, or overlapping. Any net counts (drilling does not care);
    /// `skip` is left out. Sorted for determinism.
    pub fn hole_conflicts(&self, p: Point, drill: Coord, layers: LayerSet, skip: Option<ItemRef>) -> Vec<ItemRef> {
        let gap = self.rules.limits.min_hole_to_hole;
        if drill <= 0 {
            return Vec::new();
        }
        let max_other = self.padstacks.values().filter_map(|ps| ps.drill).fold(drill, Coord::max);
        let reach = drill / 2 + gap + max_other / 2;
        let mut out: Vec<ItemRef> = Vec::new();
        for l in layers.iter() {
            for it in self.index.query(l, Rect::from_center(p, reach, reach)) {
                if Some(it) == skip || out.contains(&it) {
                    continue;
                }
                let (q, d, span) = match it {
                    ItemRef::Via(v) => (self.vias[v].position, self.vias[v].drill, self.vias[v].layers),
                    ItemRef::Pad(id) => (self.pads[id].position, self.pads[id].drill, self.pads[id].layers),
                    _ => continue,
                };
                let Some(d) = d.filter(|&d| d > 0) else { continue };
                if !drills_overlap(layers, span) {
                    continue;
                }
                let need = (drill / 2 + d / 2 + gap) as i128;
                if (q - p).norm2() < need * need {
                    out.push(it);
                }
            }
        }
        out.sort();
        out
    }

    /// Items that a new piece of copper (`shape` on `layer`, belonging to `net`) would
    /// violate: other-net copper closer than the clearance of
    /// [`Board::effective_clearance`] (neck-down aware, anchored at the shape's centre),
    /// plus keepouts that forbid `kind`. Results are sorted for determinism.
    pub fn clearance_conflicts(
        &self,
        shape: &Shape,
        layer: LayerId,
        net: Option<NetId>,
        kind: ProbeKind,
    ) -> Vec<ItemRef> {
        let mut out: Vec<ItemRef> = self.conflict_iter(shape, layer, net, kind).collect();
        out.sort();
        out
    }

    /// `true` if [`Board::clearance_conflicts`] would report anything; stops at the first
    /// conflict and allocates nothing (the router's hot path).
    pub fn has_conflict(&self, shape: &Shape, layer: LayerId, net: Option<NetId>, kind: ProbeKind) -> bool {
        self.conflict_iter(shape, layer, net, kind).next().is_some()
    }

    /// [`Board::has_conflict`], ignoring the items for which `ignore` is `true` (for
    /// example the track a probe is meant to replace).
    pub fn has_conflict_except(
        &self,
        shape: &Shape,
        layer: LayerId,
        net: Option<NetId>,
        kind: ProbeKind,
        ignore: impl Fn(ItemRef) -> bool,
    ) -> bool {
        self.conflict_iter(shape, layer, net, kind).any(|it| !ignore(it))
    }

    fn conflict_iter<'s>(
        &'s self,
        shape: &'s Shape,
        layer: LayerId,
        net: Option<NetId>,
        kind: ProbeKind,
    ) -> impl Iterator<Item = ItemRef> + 's {
        let hc = self.rules.limits.min_hole_clearance;
        let reach = shape.bbox().inflate(self.rules.max_clearance().max(hc));
        let anchor = match &shape.core {
            crate::geom::Core::Point(p) => *p,
            crate::geom::Core::Segment(s) => s.a.midpoint(s.b),
            crate::geom::Core::Polygon(p) => p.bbox().center(),
        };
        let neck = (self.rules.neckdown.is_some() || !self.neck_regions.is_empty()) && self.in_neckdown_region(anchor);
        self.index.query(layer, reach).filter(move |&item| {
            let Some(other) = self.item_shape(item, layer) else { return false };
            if let ItemRef::Keepout(k) = item {
                let applies = match self.keepouts[k].kind {
                    KeepoutKind::All => true,
                    KeepoutKind::Track => kind == ProbeKind::Track,
                    KeepoutKind::Via => kind == ProbeKind::Via,
                    KeepoutKind::Pour => false,
                };
                return applies && !self.keepouts[k].exempts(net) && self.keepouts[k].blocks(shape);
            }
            let other_net = self.item_net(item);
            if net.is_some() && other_net == net {
                return false;
            }
            let required = if neck {
                self.effective_clearance(layer, net, other_net, anchor, self.item_anchor(item))
            } else {
                self.required_clearance(layer, net, other_net)
            };
            // A drill keeps the hole clearance whatever the pad clearance allows.
            let hole = |&(c, d): &(Point, Coord)| !shape.clearance_ok(&Shape::circle(c, d / 2), hc);
            !shape.clearance_ok(&other, required) || (hc > 0 && self.item_hole(item).as_ref().is_some_and(hole))
        })
    }

    /// The copper item on `layer` nearest to `p` (exact surface distance, approximated in
    /// `f64`), optionally ignoring one net. Uses the R*-tree's best-first traversal and stops
    /// as soon as bounding-box distances exceed the best exact distance found.
    pub fn nearest_copper(&self, layer: LayerId, p: Point, ignore_net: Option<NetId>) -> Option<(ItemRef, f64)> {
        let probe = Shape::circle(p, 0);
        let mut best: Option<(ItemRef, f64)> = None;
        for (item, box_d2) in self.index.nearest(layer, p) {
            if let Some((_, bd)) = best {
                if (box_d2 as f64) > bd.max(0.0).powi(2) {
                    break;
                }
            }
            if !item.is_copper() || (ignore_net.is_some() && self.item_net(item) == ignore_net) {
                continue;
            }
            let Some(s) = self.item_shape(item, layer) else { continue };
            let d = probe.gap(&s).max(0.0);
            if best.is_none_or(|(_, bd)| d < bd) {
                best = Some((item, d));
            }
        }
        best
    }

    /// Rebuilds the spatial index from scratch with bulk loading.
    pub fn rebuild_index(&mut self) {
        let mut entries = Vec::new();
        for (id, p) in self.pads.iter() {
            entries.extend(p.shapes.iter().map(|(l, s)| (*l, s.bbox(), ItemRef::Pad(id))));
        }
        for (id, t) in self.tracks.iter() {
            entries.push((t.layer, t.shape().bbox(), ItemRef::Track(id)));
        }
        for (id, v) in self.vias.iter() {
            entries.extend(v.shapes.iter().map(|(l, s)| (*l, s.bbox(), ItemRef::Via(id))));
        }
        for (id, k) in self.keepouts.iter() {
            let bbox = k.shape.bbox();
            entries.extend(k.layers.iter().map(|l| (l, bbox, ItemRef::Keepout(id))));
        }
        self.index = SpatialIndex::bulk_load(self.stackup.len(), entries);
    }

    /// Summary counts.
    pub fn stats(&self) -> BoardStats {
        BoardStats {
            layers: self.stackup.len(),
            components: self.components.len(),
            pads: self.pads.len(),
            connected_pads: self.pads.values().filter(|p| p.net.is_some()).count(),
            nets: self.nets.len(),
            net_classes: self.rules.classes().count(),
            tracks: self.tracks.len(),
            vias: self.vias.len(),
            keepouts: self.keepouts.len(),
            zones: self.zones.len(),
            diff_pairs: self.diff_pairs.len(),
            match_groups: self.match_groups.len(),
            index_entries: self.index.total_len(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rules::{LayerRule, NetClass};
    use crate::units::{MM, UM};

    pub(crate) fn tiny_board() -> Board {
        let stackup = Stackup::kicad_signal(4);
        let rules = Rules::new(NetClass::new("DEFAULT", LayerRule::new(100 * UM, 100 * UM)));
        let outline = Polygon::from_rect(&Rect::new(Point::ORIGIN, Point::new(20 * MM, 20 * MM)));
        Board::new("tiny", stackup, rules, outline)
    }

    #[test]
    fn segment_edge_ok_sees_a_notch_between_its_ends() {
        // A 20 mm square with a 2 mm wide, 10 mm deep notch cut down from the top.
        let pts = [(0, 0), (20, 0), (20, 20), (11, 20), (11, 10), (9, 10), (9, 20), (0, 20)];
        let outline = Polygon::new(pts.iter().map(|&(x, y)| Point::new(x * MM, y * MM)).collect());
        let b = Board::new("notch", Stackup::kicad_signal(2), tiny_board().rules.clone(), outline);
        let (a, c) = (Point::new(5 * MM, 15 * MM), Point::new(15 * MM, 15 * MM));
        assert!(b.edge_ok(a, 300 * UM) && b.edge_ok(c, 300 * UM));
        assert!(!b.segment_edge_ok(a, c, 300 * UM), "the straight piece crosses the notch");
        let (a2, c2) = (Point::new(5 * MM, 5 * MM), Point::new(15 * MM, 5 * MM));
        assert!(b.segment_edge_ok(a2, c2, 300 * UM));
        // Passing 1 mm under the notch's floor: clear at 0.3 mm, not at 1.5 mm.
        let (a3, c3) = (Point::new(5 * MM, 9 * MM), Point::new(15 * MM, 9 * MM));
        assert!(b.segment_edge_ok(a3, c3, 300 * UM));
        assert!(!b.segment_edge_ok(a3, c3, 1500 * UM));
    }

    #[test]
    fn net_kind_heuristics() {
        for (n, k) in [
            ("GND", NetKind::Ground),
            ("/AGND", NetKind::Ground),
            ("VSSQ", NetKind::Ground),
            ("VDD_DDR", NetKind::Power),
            ("+3V3", NetKind::Power),
            ("1V8", NetKind::Power),
            ("12V", NetKind::Power),
            ("VCC_IO", NetKind::Power),
            ("DDR_DQ0", NetKind::Signal),
            ("USB_D+", NetKind::Signal),
            ("3V3_EN", NetKind::Signal),
            ("V", NetKind::Signal),
        ] {
            assert_eq!(NetKind::classify(n), k, "{n}");
        }
    }

    #[test]
    fn place_component_front_and_back() {
        let mut b = tiny_board();
        let ps =
            b.add_padstack(Padstack::smd("rect", LayerId(0), Shape::rect(Rect::from_center(Point::ORIGIN, 100, 50))));
        let fp = b.add_footprint(Footprint {
            name: "R".into(),
            pins: vec![
                FootprintPin { name: "1".into(), padstack: ps, offset: Point::new(-500, 0), rotation_mdeg: 0 },
                FootprintPin { name: "2".into(), padstack: ps, offset: Point::new(500, 0), rotation_mdeg: 90_000 },
            ],
            courtyard: None,
        });
        b.place_component("R1", fp, Placement::front(Point::new(MM, MM), 0)).unwrap();
        b.place_component("R2", fp, Placement::back(Point::new(5 * MM, MM), 0)).unwrap();
        assert_eq!(
            b.place_component("R1", fp, Placement::front(Point::ORIGIN, 0)),
            Err(BoardError::DuplicateRefdes("R1".into()))
        );
        let r1p2 = b.pad(b.pad_by_pin("R1", "2").unwrap());
        assert_eq!(r1p2.position, Point::new(MM + 500, MM));
        // Pin rotated 90°: the 200x100 rect (half extents 100x50) becomes 100x200.
        let bb = r1p2.shape_on(LayerId(0)).unwrap().bbox();
        assert_eq!((bb.width(), bb.height()), (100, 200));
        // Back side: mirrored (pin 1 moves to +x) and flipped to B.Cu.
        let r2p1 = b.pad(b.pad_by_pin("R2", "1").unwrap());
        assert_eq!(r2p1.position, Point::new(5 * MM + 500, MM));
        assert_eq!(r2p1.layers, LayerSet::single(LayerId(3)));
        assert_eq!(b.index().total_len(), 4);
        assert_eq!(b.pad_label(b.pad_by_pin("R2", "1").unwrap()), "R2-1");
    }

    #[test]
    fn netlist_short_is_rejected() {
        let mut b = tiny_board();
        let ps = b.add_padstack(Padstack::smd("c", LayerId(0), Shape::circle(Point::ORIGIN, 100)));
        let fp = b.add_footprint(Footprint {
            name: "TP".into(),
            pins: vec![FootprintPin { name: "1".into(), padstack: ps, offset: Point::ORIGIN, rotation_mdeg: 0 }],
            courtyard: None,
        });
        b.place_component("TP1", fp, Placement::front(Point::new(MM, MM), 0)).unwrap();
        let gnd = b.add_net("GND", None).unwrap();
        let sig = b.add_net("SIG", None).unwrap();
        let pad = b.pad_by_pin("TP1", "1").unwrap();
        b.connect_pad(pad, gnd).unwrap();
        b.connect_pad(pad, gnd).unwrap();
        let err = b.connect_pad(pad, sig).unwrap_err();
        assert!(matches!(err, BoardError::PadAlreadyConnected { .. }));
        assert_eq!(b.net(gnd).pads.len(), 1);
        assert_eq!(b.add_net("GND", None), Err(BoardError::DuplicateNet("GND".into())));
        assert_eq!(b.net(gnd).kind, NetKind::Ground);
    }

    #[test]
    fn tracks_and_vias_keep_index_in_sync() {
        let mut b = tiny_board();
        let n = b.add_net("A", None).unwrap();
        let via_ps = b.add_padstack(Padstack::through(
            "via",
            LayerSet::all(4),
            Shape::circle(Point::ORIGIN, 150 * UM),
            150 * UM,
        ));
        let t = b
            .add_track(n, LayerId(0), Point::new(MM, MM), Point::new(5 * MM, MM), 100 * UM, FixedState::Unfixed)
            .unwrap();
        let v = b.add_via(n, Point::new(5 * MM, MM), via_ps, None, FixedState::EscapeLocked).unwrap();
        let micro =
            b.add_via(n, Point::new(8 * MM, MM), via_ps, Some((LayerId(0), LayerId(1))), FixedState::Unfixed).unwrap();
        assert_eq!(b.via(micro).layers.count(), 2);
        assert_eq!(b.index().total_len(), 1 + 4 + 2);
        assert_eq!(b.item_fixed(ItemRef::Via(v)), FixedState::EscapeLocked);
        assert!(!b.item_fixed(ItemRef::Via(v)).is_movable());
        let near = Rect::from_center(Point::new(3 * MM, MM), 10, 10);
        assert_eq!(b.query_rect(LayerId(0), near).collect::<Vec<_>>(), vec![ItemRef::Track(t)]);
        b.remove_track(t).unwrap();
        b.remove_via(v).unwrap();
        assert_eq!(b.index().total_len(), 2);
        assert_eq!(b.query_rect(LayerId(0), near).count(), 0);
        b.rebuild_index();
        assert_eq!(b.index().total_len(), 2);
    }

    #[test]
    fn clearance_conflicts_respect_nets_and_keepouts() {
        let mut b = tiny_board();
        let a = b.add_net("A", None).unwrap();
        let c = b.add_net("C", None).unwrap();
        b.add_track(a, LayerId(0), Point::new(MM, MM), Point::new(9 * MM, MM), 100 * UM, FixedState::Unfixed).unwrap();
        b.add_keepout(Keepout {
            name: None,
            shape: Shape::rect(Rect::new(Point::new(MM, 5 * MM), Point::new(3 * MM, 7 * MM))),
            layers: LayerSet::single(LayerId(0)),
            kind: KeepoutKind::Via,
            holes: Vec::new(),
            net: None,
        })
        .unwrap();
        // Parallel track of net C, 150 µm centerline distance => 50 µm gap < 100 µm.
        let probe = Shape::track(Point::new(2 * MM, MM + 150 * UM), Point::new(4 * MM, MM + 150 * UM), 100 * UM);
        assert_eq!(b.clearance_conflicts(&probe, LayerId(0), Some(c), ProbeKind::Track).len(), 1);
        // Same net never conflicts.
        assert!(b.clearance_conflicts(&probe, LayerId(0), Some(a), ProbeKind::Track).is_empty());
        // Exactly at clearance: 200 µm centerline => 100 µm gap.
        let ok = Shape::track(Point::new(2 * MM, MM + 200 * UM), Point::new(4 * MM, MM + 200 * UM), 100 * UM);
        assert!(b.clearance_conflicts(&ok, LayerId(0), Some(c), ProbeKind::Track).is_empty());
        // Keepout forbids vias but not tracks.
        let in_ko = Shape::circle(Point::new(2 * MM, 6 * MM), 100 * UM);
        assert!(b.clearance_conflicts(&in_ko, LayerId(0), Some(c), ProbeKind::Track).is_empty());
        assert_eq!(b.clearance_conflicts(&in_ko, LayerId(0), Some(c), ProbeKind::Via).len(), 1);
        // Nearest copper from a point above the track: 1 mm - 50 µm.
        let (item, d) = b.nearest_copper(LayerId(0), Point::new(5 * MM, 2 * MM), None).unwrap();
        assert!(matches!(item, ItemRef::Track(_)));
        assert!((d - 950_000.0).abs() < 1.0);
        assert!(b.nearest_copper(LayerId(0), Point::new(5 * MM, 2 * MM), Some(a)).is_none());
    }

    #[test]
    fn diff_pair_inference() {
        let mut b = tiny_board();
        for n in ["USB_D+", "USB_D-", "CLK_P", "CLK_N", "LONE_P", "ETH_TX_DP", "ETH_TX_DN"] {
            b.add_net(n, None).unwrap();
        }
        let found = b.infer_diff_pairs();
        let names: Vec<_> = found.iter().map(|&id| b.diff_pair(id).name.clone()).collect();
        assert_eq!(names, vec!["USB_D", "CLK", "ETH_TX"]);
        let p = b.net_by_name("CLK_P").unwrap();
        let pair = b.diff_pair(b.diff_pair_of(p).unwrap());
        assert_eq!(b.net(pair.n).name, "CLK_N");
        // Running again finds nothing new.
        assert!(b.infer_diff_pairs().is_empty());
        let usb = b.net_by_name("USB_D+").unwrap();
        assert!(matches!(b.add_diff_pair("X", usb, p, None), Err(BoardError::NetAlreadyPaired(_))));
    }
}
