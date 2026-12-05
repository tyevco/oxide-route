//! Typed Specctra design model.
//!
//! [`crate::parse_dsn`] turns the s-expression tree into a [`Design`] whose coordinates are
//! already `i64` nanometers but whose names (layers, padstacks, nets, pins) are still
//! strings, as in the file. [`crate::load_board`] then resolves the names and builds a
//! [`router_core::Board`]. Keeping the two steps apart lets tests and tools inspect what the
//! file *said* separately from how it was interpreted.

use router_core::board::{FixedState, KeepoutKind, Side};
use router_core::geom::Point;
use router_core::units::Coord;

use crate::error::{Diagnostic, Loc};
use crate::units::{DsnUnit, Resolution};

/// A geometric primitive as written in the file (nanometers).
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ShapeSpec {
    /// `(circle LAYER DIAMETER [X Y])`.
    Circle {
        /// Diameter.
        diameter: Coord,
        /// Centre.
        center: Point,
    },
    /// `(rect LAYER X1 Y1 X2 Y2)`.
    Rect {
        /// One corner.
        a: Point,
        /// Opposite corner.
        b: Point,
    },
    /// `(polygon LAYER APERTURE X Y …)`: the outline stroked with a round aperture.
    Polygon {
        /// Aperture (stroke) width.
        aperture: Coord,
        /// Vertices.
        points: Vec<Point>,
    },
    /// `(path LAYER WIDTH X Y …)`: a polyline stroked with a round aperture.
    Path {
        /// Stroke width.
        width: Coord,
        /// Vertices.
        points: Vec<Point>,
    },
}

/// A shape on a named layer (`F.Cu`, or the pseudo-layers `signal` / `pcb`).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct LayerShape {
    /// Layer name.
    pub layer: String,
    /// Geometry.
    pub shape: ShapeSpec,
    /// Where it was written.
    pub loc: Loc,
}

/// `(parser …)` settings.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ParserInfo {
    /// Quote character (`(string_quote ")`).
    pub string_quote: char,
    /// `(space_in_quoted_tokens on)`.
    pub space_in_quoted_tokens: bool,
    /// `(host_cad …)`.
    pub host_cad: Option<String>,
    /// `(host_version …)`.
    pub host_version: Option<String>,
}

impl Default for ParserInfo {
    fn default() -> Self {
        ParserInfo { string_quote: '"', space_in_quoted_tokens: true, host_cad: None, host_version: None }
    }
}

/// Specctra layer type.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum LayerType {
    /// Routing layer.
    Signal,
    /// Plane layer.
    Power,
    /// Plane with routing.
    Mixed,
    /// Jumper layer (treated as signal).
    Jumper,
}

/// `(layer NAME (type …) (property (index N)))`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct LayerSpec {
    /// Name.
    pub name: String,
    /// Type.
    pub kind: LayerType,
    /// `(property (index N))`, if present.
    pub index: Option<u32>,
    /// Location.
    pub loc: Loc,
}

/// `(keepout …)`, `(via_keepout …)` or `(wire_keepout …)`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct KeepoutSpec {
    /// Optional name.
    pub name: Option<String>,
    /// What is excluded.
    pub kind: KeepoutKind,
    /// Region.
    pub shape: LayerShape,
    /// `(window SHAPE)` cut-outs of the region.
    pub windows: Vec<LayerShape>,
}

/// `(plane NET SHAPE)`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct PlaneSpec {
    /// Net poured on the plane.
    pub net: String,
    /// Plane outline.
    pub shape: LayerShape,
    /// `(window SHAPE)` cut-outs of the outline.
    pub windows: Vec<LayerShape>,
}

/// `(rule (width W) (clearance C))`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct RuleSpec {
    /// Trace width.
    pub width: Option<Coord>,
    /// Default clearance.
    pub clearance: Option<Coord>,
}

/// One `(place REFDES X Y SIDE ROTATION (PN …))` entry.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct PlaceSpec {
    /// Image (footprint) name.
    pub image: String,
    /// Reference designator.
    pub refdes: String,
    /// Position; `None` for an unplaced component.
    pub position: Option<Point>,
    /// Mounting side.
    pub side: Side,
    /// Counter-clockwise rotation (millidegrees, normalised to `0..360_000`).
    pub rotation_mdeg: i32,
    /// `(PN …)` part number.
    pub part_number: Option<String>,
    /// Location.
    pub loc: Loc,
}

/// `(pin PADSTACK [(rotate R)] NAME X Y)`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct PinSpec {
    /// Padstack name.
    pub padstack: String,
    /// Pin name.
    pub name: String,
    /// Offset from the image origin.
    pub offset: Point,
    /// Pad rotation (millidegrees).
    pub rotation_mdeg: i32,
    /// Location.
    pub loc: Loc,
}

/// `(image NAME …)`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ImageSpec {
    /// Name.
    pub name: String,
    /// Pins.
    pub pins: Vec<PinSpec>,
    /// Keepouts in image coordinates.
    pub keepouts: Vec<KeepoutSpec>,
    /// Location.
    pub loc: Loc,
}

/// `(padstack NAME (shape …)* (attach on|off))`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct PadstackSpec {
    /// Name.
    pub name: String,
    /// Per-layer shapes.
    pub shapes: Vec<LayerShape>,
    /// `(attach on)`: vias may be placed inside the pad.
    pub attach: bool,
    /// Location.
    pub loc: Loc,
}

/// A pin reference such as `U1-A1` or `"J 1"-"Pad 1"`, kept in its lexical parts so the
/// component/pin split can honour quoting.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct PinRef {
    /// Adjacent tokens making up the reference: `(text, quoted)`.
    pub parts: Vec<(String, bool)>,
    /// Location.
    pub loc: Loc,
}

impl PinRef {
    /// The reference as one string (`U1-A1`).
    pub fn text(&self) -> String {
        self.parts.iter().map(|(t, _)| t.as_str()).collect()
    }
}

/// `(net NAME (pins …))`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct NetSpec {
    /// Net name.
    pub name: String,
    /// Connected pins.
    pub pins: Vec<PinRef>,
    /// Location.
    pub loc: Loc,
}

/// `(class NAME NET… (circuit (use_via V)) (rule …))`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ClassSpec {
    /// Class name.
    pub name: String,
    /// Member nets.
    pub nets: Vec<String>,
    /// `(use_via …)` padstack.
    pub via: Option<String>,
    /// Width / clearance.
    pub rule: RuleSpec,
    /// Location.
    pub loc: Loc,
}

/// A routed wire (`(wire (path …) (net …) (type …))`).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct WireSpec {
    /// Path geometry (always [`ShapeSpec::Path`]).
    pub shape: LayerShape,
    /// Net, when given.
    pub net: Option<String>,
    /// `(type protect|fix)` → [`FixedState::UserFixed`].
    pub fixed: FixedState,
    /// Location.
    pub loc: Loc,
}

/// A routed via (`(via PADSTACK X Y (net …) (type …))`).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ViaSpec {
    /// Padstack name.
    pub padstack: String,
    /// Centre.
    pub position: Point,
    /// Net, when given.
    pub net: Option<String>,
    /// Lock state.
    pub fixed: FixedState,
    /// Location.
    pub loc: Loc,
}

/// A parsed `.dsn` design.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Design {
    /// `(pcb NAME …)` — usually the original file name.
    pub name: String,
    /// `(parser …)`.
    pub parser: ParserInfo,
    /// `(resolution …)`; preserved for `.ses` output.
    pub resolution: Resolution,
    /// `(unit …)`: unit of the file's coordinates.
    pub unit: DsnUnit,
    /// Layers in file order.
    pub layers: Vec<LayerSpec>,
    /// `(boundary …)` shapes; the `pcb` one is the board outline.
    pub boundaries: Vec<LayerShape>,
    /// Board-level keepouts.
    pub keepouts: Vec<KeepoutSpec>,
    /// Plane assignments.
    pub planes: Vec<PlaneSpec>,
    /// `(via …)` padstack names usable for routing.
    pub vias: Vec<String>,
    /// Structure-level default rule.
    pub rule: RuleSpec,
    /// Component placements.
    pub placements: Vec<PlaceSpec>,
    /// Images.
    pub images: Vec<ImageSpec>,
    /// Padstacks.
    pub padstacks: Vec<PadstackSpec>,
    /// Nets.
    pub nets: Vec<NetSpec>,
    /// Net classes.
    pub classes: Vec<ClassSpec>,
    /// Pre-existing wires.
    pub wires: Vec<WireSpec>,
    /// Pre-existing vias.
    pub wire_vias: Vec<ViaSpec>,
    /// Non-fatal findings while parsing.
    pub warnings: Vec<Diagnostic>,
}
