//! [`Design`] → [`Board`].

use std::collections::{BTreeMap, HashMap};
use std::path::Path;

use router_core::board::{Footprint, FootprintPin, Keepout, Padstack, Placement, Zone};
use router_core::geom::{Core, Point, Polygon, Rect, Segment, Shape, Transform, orient};
use router_core::ids::{FootprintId, NetId, PadId, PadstackId};
use router_core::layer::{Layer, LayerKind, LayerSet, MAX_LAYERS, Stackup};
use router_core::rules::{LayerRule, NetClass, Rules};
use router_core::units::{Coord, MM, UM};
use router_core::{Board, BoardError, LayerId};

use crate::error::{Diagnostic, DsnError, Loc};
use crate::model::{Design, ImageSpec, LayerShape, LayerType, PadstackSpec, ParserInfo, PinRef, ShapeSpec};
use crate::parse_dsn;
use crate::units::{DsnUnit, Resolution, parse_scaled};

/// Margin added around an image's pads to form its courtyard (IPC-7351 nominal excess).
pub const COURTYARD_MARGIN: Coord = 250 * UM;
/// Trace width used when the DSN has no `(rule (width …))`.
pub const FALLBACK_WIDTH: Coord = 250 * UM;
/// Clearance used when the DSN has no `(rule (clearance …))`.
pub const FALLBACK_CLEARANCE: Coord = 200 * UM;

/// How strictly to interpret questionable input.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct LoadOptions {
    /// Downgrade netlist problems (a pad in two nets, unknown pins, duplicate nets) from
    /// errors to warnings. The first assignment wins.
    pub lenient: bool,
}

/// What a `.ses` writer needs to know about the design the board came from.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct DsnContext {
    /// `(pcb NAME …)` of the source design.
    pub design_name: String,
    /// Input `(resolution …)`, reused for `.ses` output.
    pub resolution: Resolution,
    /// Input `(unit …)`.
    pub unit: DsnUnit,
    /// Input `(parser …)` settings.
    pub parser: ParserInfo,
}

impl DsnContext {
    /// Context for boards that were not loaded from a DSN (KiCad conventions).
    pub fn kicad(design_name: impl Into<String>) -> Self {
        DsnContext {
            design_name: design_name.into(),
            resolution: Resolution::KICAD,
            unit: DsnUnit::Um,
            parser: ParserInfo {
                host_cad: Some("oxide-route".to_owned()),
                host_version: Some(env!("CARGO_PKG_VERSION").to_owned()),
                ..ParserInfo::default()
            },
        }
    }
}

/// A board built from a DSN, plus what is needed to write it back.
#[derive(Clone, Debug)]
pub struct LoadedBoard {
    /// The board.
    pub board: Board,
    /// Source-format context for `.ses` output.
    pub context: DsnContext,
    /// Parse and interpretation warnings.
    pub warnings: Vec<Diagnostic>,
}

/// Parses and loads DSN text.
pub fn read_dsn(src: &str, opts: &LoadOptions) -> Result<LoadedBoard, DsnError> {
    load_board(&parse_dsn(src)?, opts)
}

/// Reads, parses and loads a `.dsn` file.
pub fn read_dsn_file(path: impl AsRef<Path>, opts: &LoadOptions) -> Result<LoadedBoard, DsnError> {
    let path = path.as_ref();
    let src = std::fs::read_to_string(path).map_err(|source| DsnError::Io { path: path.to_owned(), source })?;
    read_dsn(&src, opts)
}

/// Resolves a layer name, including the pseudo-layers `signal` (all routing layers),
/// `power` (all plane layers) and `pcb` / `*.Cu` (every layer).
pub fn layer_set(stackup: &Stackup, name: &str) -> Option<LayerSet> {
    if let Some(id) = stackup.by_name(name) {
        return Some(LayerSet::single(id));
    }
    match name {
        "signal" => Some(stackup.routable()),
        "power" => Some(stackup.ids().filter(|&l| stackup.layer(l).kind == LayerKind::Plane).collect()),
        "pcb" | "*.Cu" | "*" => Some(stackup.all()),
        _ => None,
    }
}

/// Skeleton of a vertex list: a polygon, or the segment / point it degenerates into.
pub(crate) fn core_of(pts: &[Point]) -> Core {
    if let Some(p) = Polygon::try_new(pts.to_vec()) {
        return Core::Polygon(p);
    }
    let a = pts.iter().copied().min_by_key(|p| (p.x, p.y)).unwrap_or(Point::ORIGIN);
    let b = pts.iter().copied().max_by_key(|p| (p.x, p.y)).unwrap_or(Point::ORIGIN);
    if a == b { Core::Point(a) } else { Core::Segment(Segment::new(a, b)) }
}

/// Convex hull (counter-clockwise, collinear points dropped).
pub(crate) fn convex_hull(mut pts: Vec<Point>) -> Vec<Point> {
    pts.sort_by_key(|p| (p.x, p.y));
    pts.dedup();
    if pts.len() < 3 {
        return pts;
    }
    let mut hull: Vec<Point> = Vec::with_capacity(pts.len() * 2);
    for pass in [&pts[..], &pts.iter().rev().copied().collect::<Vec<_>>()[..]] {
        let start = hull.len();
        for &p in pass {
            while hull.len() >= start + 2 && orient(hull[hull.len() - 2], hull[hull.len() - 1], p) <= 0 {
                hull.pop();
            }
            hull.push(p);
        }
        hull.pop();
    }
    hull
}

fn core_points(c: &Core) -> Vec<Point> {
    match c {
        Core::Point(p) => vec![*p],
        Core::Segment(s) => vec![s.a, s.b],
        Core::Polygon(p) => p.points().to_vec(),
    }
}

/// Converts a file shape into the unified `core ⊕ radius` model. Returns a note when the
/// conversion had to approximate.
pub(crate) fn to_shape(spec: &ShapeSpec) -> (Shape, Option<&'static str>) {
    let r = |w: Coord| (w + 1) / 2;
    match spec {
        ShapeSpec::Circle { diameter, center } => (Shape::circle(*center, r(*diameter)), None),
        ShapeSpec::Rect { a, b } => {
            let rect = Rect::new(Point::new(a.x.min(b.x), a.y.min(b.y)), Point::new(a.x.max(b.x), a.y.max(b.y)));
            if rect.width() > 0 && rect.height() > 0 {
                (Shape::rect(rect), None)
            } else {
                (Shape { core: core_of(&[rect.min, rect.max]), inflate: 0 }, None)
            }
        }
        ShapeSpec::Polygon { aperture, points } => (Shape { core: core_of(points), inflate: r(*aperture) }, None),
        ShapeSpec::Path { width, points } => match points.len() {
            1 => (Shape::circle(points[0], r(*width)), None),
            2 => (Shape::track(points[0], points[1], *width), None),
            _ => (
                Shape { core: core_of(&convex_hull(points.clone())), inflate: r(*width) },
                Some("multi-segment path approximated by its convex hull"),
            ),
        },
    }
}

/// The exact shape of a KiCad rounded-rectangle pad. KiCad writes one as a polygon whose
/// corner points lie on a slightly larger radius, which leaves the whole pad a fraction of
/// a micrometre fat (and its long sides a nanometre off axis): pads drawn at exactly the
/// clearance from each other then read as violating it. The padstack's name carries the
/// pad's real size (`RoundRect[T]Pad_1550x300_75.285_um…`: width, height, the enlarged
/// radius), so when the polygon is that size but for the enlargement, the pad is rebuilt
/// as a rounded rectangle of the named size around the polygon's centre.
fn kicad_round_rect(name: &str, spec: &ShapeSpec) -> Option<Shape> {
    let ShapeSpec::Polygon { aperture: 0, points } = spec else { return None };
    let rest = name.strip_prefix("RoundRect[")?.split_once("]Pad_")?.1;
    let mut parts = rest.split('_');
    let (w, h) = parts.next()?.split_once('x')?;
    let (radius, unit) = (parts.next()?, DsnUnit::parse(parts.next()?)?);
    let nm = |s: &str| parse_scaled(s, unit.nm(), 1).filter(|&v| v > 0);
    let (w, h, radius) = (nm(w)?, nm(h)?, nm(radius)?);
    let (first, others) = points.split_first()?;
    let bbox = others.iter().fold(Rect::new(*first, *first), |b, &p| b.union(&Rect::new(p, p)));
    // The enlargement is the same all round and small: under 1 % of the pad, at most 2 um.
    let grow = bbox.width() - w;
    if grow < 0 || grow > (w.min(h) / 100).min(2 * UM) || (bbox.height() - h - grow).abs() > 2 {
        return None;
    }
    let c = bbox.center();
    let half = Point::new(w / 2, h / 2);
    Some(Shape::rounded_rect(Rect::new(c - half, c + half), (radius - grow / 2).max(0)))
}

/// Drill diameter encoded in a KiCad via padstack name (`Via[0-5]_300:150_um` → 150 µm).
pub fn kicad_via_drill(name: &str) -> Option<Coord> {
    let mut parts = name.rsplit('_');
    let unit = DsnUnit::parse(parts.next()?)?;
    let (_, drill) = parts.next()?.split_once(':')?;
    parse_scaled(drill, unit.nm(), 1).filter(|&d| d > 0)
}

struct Loader<'d> {
    d: &'d Design,
    opts: LoadOptions,
    warnings: Vec<Diagnostic>,
}

impl Loader<'_> {
    fn warn(&mut self, loc: Option<Loc>, msg: impl Into<String>) {
        self.warnings.push(Diagnostic { loc, message: msg.into() });
    }

    /// An error in strict mode, a warning in lenient mode.
    fn strict(&mut self, loc: Loc, msg: String) -> Result<(), DsnError> {
        if self.opts.lenient {
            self.warn(Some(loc), msg);
            Ok(())
        } else {
            Err(DsnError::invalid(loc, msg))
        }
    }

    fn stackup(&mut self) -> Result<Stackup, DsnError> {
        let d = self.d;
        let mut specs: Vec<_> = d.layers.iter().collect();
        if specs.is_empty() {
            return Err(DsnError::invalid(Loc::default(), "the design declares no layers"));
        }
        if specs.len() > MAX_LAYERS {
            return Err(DsnError::invalid(specs[MAX_LAYERS].loc, format!("more than {MAX_LAYERS} layers")));
        }
        if specs.iter().all(|l| l.index.is_some()) {
            specs.sort_by_key(|l| l.index);
        }
        let mut layers = Vec::with_capacity(specs.len());
        for (i, l) in specs.iter().enumerate() {
            if specs[..i].iter().any(|o| o.name == l.name) {
                return Err(DsnError::invalid(l.loc, format!("duplicate layer `{}`", l.name)));
            }
            layers.push(match l.kind {
                LayerType::Power => Layer::plane(l.name.clone(), None),
                LayerType::Mixed => Layer { kind: LayerKind::Mixed, ..Layer::signal(l.name.clone()) },
                LayerType::Signal | LayerType::Jumper => Layer::signal(l.name.clone()),
            });
        }
        Ok(Stackup::new(layers))
    }

    fn outline(&mut self) -> Result<Polygon, DsnError> {
        let d = self.d;
        let Some(b) = d.boundaries.iter().find(|b| b.layer == "pcb").or(d.boundaries.first()) else {
            let pts: Vec<Point> = d.placements.iter().filter_map(|p| p.position).collect();
            let bbox = Rect::from_points(pts).unwrap_or(Rect::from_point(Point::ORIGIN)).inflate(10 * MM);
            self.warn(None, "no `(boundary …)`; using the placement extent plus 10 mm as the board outline");
            return Ok(Polygon::from_rect(&bbox));
        };
        let poly = match &b.shape {
            ShapeSpec::Rect { a, b } => Polygon::try_new(vec![*a, Point::new(b.x, a.y), *b, Point::new(a.x, b.y)]),
            ShapeSpec::Polygon { points, .. } | ShapeSpec::Path { points, .. } => Polygon::try_new(points.clone()),
            ShapeSpec::Circle { .. } => None,
        };
        poly.ok_or_else(|| {
            DsnError::invalid(b.loc, "board boundary must be a non-degenerate rect, polygon or closed path")
        })
    }

    fn padstack(&mut self, stackup: &Stackup, spec: &PadstackSpec) -> Padstack {
        padstack_from_spec(stackup, spec, &mut self.warnings)
    }

    fn shape_on_layers(&mut self, stackup: &Stackup, s: &LayerShape, what: &str) -> Option<(Shape, LayerSet)> {
        let Some(layers) = layer_set(stackup, &s.layer) else {
            self.warn(Some(s.loc), format!("{what}: unknown layer `{}` ignored", s.layer));
            return None;
        };
        let (shape, note) = to_shape(&s.shape);
        if let Some(note) = note {
            self.warn(Some(s.loc), format!("{what}: {note}"));
        }
        Some((shape, layers))
    }

    /// The `(window …)` cut-outs of a keepout or plane as polygons. A window that is not a
    /// polygon or rectangle is ignored with a warning (the region is then solid there).
    fn windows(&mut self, stackup: &Stackup, windows: &[LayerShape], what: &str) -> Vec<Polygon> {
        let mut out = Vec::new();
        for w in windows {
            match self.shape_on_layers(stackup, w, what).map(|(s, _)| s.core) {
                Some(Core::Polygon(p)) => out.push(p),
                Some(_) => self.warn(Some(w.loc), format!("{what}: only polygon windows are supported; ignored")),
                None => {}
            }
        }
        out
    }
}

/// Converts a padstack definition, resolving layer names against `stackup`.
pub(crate) fn padstack_from_spec(stackup: &Stackup, spec: &PadstackSpec, warnings: &mut Vec<Diagnostic>) -> Padstack {
    let mut per_layer: BTreeMap<LayerId, Vec<Shape>> = BTreeMap::new();
    for s in &spec.shapes {
        let Some(set) = layer_set(stackup, &s.layer) else {
            warnings
                .push(Diagnostic::at(s.loc, format!("padstack `{}`: unknown layer `{}` ignored", spec.name, s.layer)));
            continue;
        };
        let (shape, note) = match kicad_round_rect(&spec.name, &s.shape) {
            Some(exact) => (exact, None),
            None => to_shape(&s.shape),
        };
        if let Some(note) = note {
            warnings.push(Diagnostic::at(s.loc, format!("padstack `{}`: {note}", spec.name)));
        }
        for l in set.iter() {
            per_layer.entry(l).or_default().push(shape.clone());
        }
    }
    let mut shapes = Vec::with_capacity(per_layer.len());
    for (l, mut v) in per_layer {
        let shape = if v.len() == 1 {
            v.remove(0)
        } else {
            warnings.push(Diagnostic::at(
                spec.loc,
                format!(
                    "padstack `{}`: {} shapes on layer {} merged into their convex hull",
                    spec.name,
                    v.len(),
                    stackup.layer(l).name
                ),
            ));
            let inflate = v.iter().map(|s| s.inflate).max().unwrap_or(0);
            let pts = v.iter().flat_map(|s| core_points(&s.core)).collect();
            Shape { core: core_of(&convex_hull(pts)), inflate }
        };
        shapes.push((l, shape));
    }
    if shapes.is_empty() {
        warnings.push(Diagnostic::at(spec.loc, format!("padstack `{}` has no copper on any known layer", spec.name)));
    }
    Padstack {
        name: spec.name.clone(),
        shapes,
        drill: kicad_via_drill(&spec.name),
        allow_via_in_pad: spec.attach,
        laser: None,
        plane_clearance: None,
    }
}

fn board_error(loc: Loc, e: BoardError) -> DsnError {
    DsnError::invalid(loc, e.to_string())
}

/// Splits a pin reference into component and pin, honouring quoting (`"U-1"-"A-2"`) and
/// otherwise trying every `-` until a known `REFDES-PIN` matches.
fn resolve_pin(pins: &HashMap<String, HashMap<String, PadId>>, r: &PinRef) -> Option<PadId> {
    if r.parts.len() > 1 && r.parts[0].1 {
        let rest: String = r.parts[1..].iter().map(|(t, _)| t.as_str()).collect();
        return pins.get(&r.parts[0].0)?.get(rest.strip_prefix('-')?).copied();
    }
    let text = r.text();
    text.match_indices('-').find_map(|(i, _)| pins.get(&text[..i])?.get(&text[i + 1..]).copied())
}

fn board_name(design_name: &str) -> String {
    let file = design_name.rsplit(['/', '\\']).next().unwrap_or(design_name);
    let stem = file.strip_suffix(".dsn").or_else(|| file.strip_suffix(".DSN")).unwrap_or(file);
    if stem.is_empty() { "board".to_owned() } else { stem.to_owned() }
}

/// Builds a [`Board`] from a parsed design.
///
/// * Layers follow `(property (index N))` order; `power` layers become planes.
/// * The structure `(rule …)` defines the default class (named after a `kicad_default`
///   class when present); DSN classes become net classes with their own width/clearance
///   and `use_via` padstack.
/// * Image courtyards are the pads' bounding box grown by [`COURTYARD_MARGIN`].
/// * Pre-existing wiring keeps its `(type protect)` lock as [`router_core::FixedState::UserFixed`].
pub fn load_board(d: &Design, opts: &LoadOptions) -> Result<LoadedBoard, DsnError> {
    let mut ld = Loader { d, opts: *opts, warnings: d.warnings.clone() };
    let stackup = ld.stackup()?;
    let outline = ld.outline()?;
    let (width, clearance, rules) = ld.default_rules();
    let mut board = Board::new(board_name(&d.name), stackup.clone(), rules, outline);
    let padstacks = ld.padstacks(&mut board, &stackup)?;
    ld.net_classes(&mut board, &padstacks, width, clearance);
    ld.relax_via_limits(&mut board, &stackup, &padstacks);
    let footprints = ld.footprints(&mut board, &padstacks)?;
    ld.place(&mut board, &stackup, &footprints)?;
    ld.netlist(&mut board)?;
    ld.class_members(&mut board);
    ld.planes(&mut board, &stackup)?;
    ld.board_keepouts(&mut board, &stackup)?;
    ld.wiring(&mut board, &stackup, &padstacks)?;
    let context =
        DsnContext { design_name: d.name.clone(), resolution: d.resolution, unit: d.unit, parser: d.parser.clone() };
    Ok(LoadedBoard { board, context, warnings: ld.warnings })
}

impl<'d> Loader<'d> {
    /// The structure `(rule …)`: the default class's width and clearance (with fallbacks)
    /// and the rules it starts; the default class is named after a `kicad_default` class
    /// when present.
    fn default_rules(&mut self) -> (Coord, Coord, Rules) {
        let d = self.d;
        let width = d.rule.width.unwrap_or_else(|| {
            self.warn(None, "no structure `(rule (width …))`; using 0.25 mm");
            FALLBACK_WIDTH
        });
        let clearance = d.rule.clearance.unwrap_or_else(|| {
            self.warn(None, "no structure `(rule (clearance …))`; using 0.2 mm");
            FALLBACK_CLEARANCE
        });
        let default_name = ["kicad_default", "default"]
            .into_iter()
            .find(|n| d.classes.iter().any(|c| c.name == *n))
            .unwrap_or("default");
        (width, clearance, Rules::new(NetClass::new(default_name, LayerRule::new(width, clearance))))
    }

    /// Padstacks, by name (the first definition of a name stands).
    fn padstacks(&mut self, board: &mut Board, stackup: &Stackup) -> Result<HashMap<&'d str, PadstackId>, DsnError> {
        let d = self.d;
        let mut padstacks: HashMap<&str, PadstackId> = HashMap::new();
        for (k, spec) in d.padstacks.iter().enumerate() {
            if padstacks.contains_key(spec.name.as_str()) {
                // The first definition stands. A repeat of it is harmless; a different shape
                // under the same name (KiCad names a custom pad by its size, so the two
                // halves of a solder jumper collide) puts the first one's copper on the
                // pins that meant the second: an error unless lenient.
                let first = d.padstacks[..k].iter().find(|p| p.name == spec.name);
                let same = |a: &[LayerShape], b: &[LayerShape]| {
                    a.len() == b.len() && a.iter().zip(b).all(|(x, y)| x.layer == y.layer && x.shape == y.shape)
                };
                if first.is_some_and(|f| same(&f.shapes, &spec.shapes) && f.attach == spec.attach) {
                    self.warn(Some(spec.loc), format!("padstack `{}` is defined twice", spec.name));
                } else {
                    self.strict(
                        spec.loc,
                        format!("duplicate padstack `{}` with a different shape (the first one is used)", spec.name),
                    )?;
                }
                continue;
            }
            let ps = self.padstack(stackup, spec);
            padstacks.insert(&spec.name, board.add_padstack(ps));
        }
        Ok(padstacks)
    }

    /// Net classes with their width / clearance (the structure rule's where a class gives
    /// none) and via; the default class takes the first structure via if it has none.
    fn net_classes(
        &mut self,
        board: &mut Board,
        padstacks: &HashMap<&'d str, PadstackId>,
        width: Coord,
        clearance: Coord,
    ) {
        let d = self.d;
        for c in &d.classes {
            let mut class = NetClass::new(
                c.name.clone(),
                LayerRule::new(c.rule.width.unwrap_or(width), c.rule.clearance.unwrap_or(clearance)),
            );
            if let Some(v) = &c.via {
                class.via_padstack = padstacks.get(v.as_str()).copied();
                if class.via_padstack.is_none() {
                    self.warn(Some(c.loc), format!("class `{}`: unknown via padstack `{v}`", c.name));
                }
            }
            board.rules.add_class(class);
        }
        let default_class = board.rules.default_class();
        if board.rules.class(default_class).via_padstack.is_none() {
            board.rules.class_mut(default_class).via_padstack =
                d.vias.iter().find_map(|v| padstacks.get(v.as_str()).copied());
        }
        for v in &d.vias {
            if !padstacks.contains_key(v.as_str()) {
                self.warn(None, format!("structure `(via …)` names unknown padstack `{v}`"));
            }
        }
    }

    /// A Specctra file carries no fabrication limits, and the vias it declares are the ones
    /// its designer allows: the default limits give way to them (a sidecar can still set
    /// its own), so the router's vias are not reported as below the fab minimum.
    fn relax_via_limits(&mut self, board: &mut Board, stackup: &Stackup, padstacks: &HashMap<&'d str, PadstackId>) {
        let d = self.d;
        let declared: Vec<PadstackId> = d
            .vias
            .iter()
            .filter_map(|v| padstacks.get(v.as_str()).copied())
            .chain(board.rules.classes().filter_map(|(_, c)| c.via_padstack))
            .collect();
        for ps in declared {
            let p = board.padstack(ps);
            let layers: Vec<LayerId> = p.shapes.iter().map(|(l, _)| *l).collect();
            let micro = layers.len() == 2 && layers[0].0.abs_diff(layers[1].0) == 1 && stackup.ids().count() > 2;
            let pad = p.shapes.iter().map(|(_, s)| s.bbox().width().min(s.bbox().height())).min();
            let (name, drill) = (p.name.clone(), p.drill);
            let limits = &mut board.rules.limits;
            let (min_drill, min_pad) = if micro {
                (&mut limits.min_microvia_drill, &mut limits.min_microvia_pad)
            } else {
                (&mut limits.min_via_drill, &mut limits.min_via_pad)
            };
            let before = (*min_drill, *min_pad);
            *min_drill = drill.map_or(*min_drill, |d| d.min(*min_drill));
            *min_pad = pad.map_or(*min_pad, |d| d.min(*min_pad));
            if (*min_drill, *min_pad) != before {
                self.warn(None, format!("via `{name}` is below the default fabrication limits: limits lowered to it"));
            }
        }
    }

    /// Images become footprints; courtyards are the pads' bounding box grown by
    /// [`COURTYARD_MARGIN`].
    #[allow(clippy::type_complexity)]
    fn footprints(
        &mut self,
        board: &mut Board,
        padstacks: &HashMap<&'d str, PadstackId>,
    ) -> Result<HashMap<&'d str, (FootprintId, &'d ImageSpec)>, DsnError> {
        let d = self.d;
        let mut footprints = HashMap::new();
        for img in &d.images {
            if footprints.contains_key(img.name.as_str()) {
                return Err(DsnError::invalid(img.loc, format!("duplicate image `{}`", img.name)));
            }
            let mut pins = Vec::with_capacity(img.pins.len());
            let mut bbox: Option<Rect> = None;
            for p in &img.pins {
                let Some(&ps) = padstacks.get(p.padstack.as_str()) else {
                    return Err(DsnError::invalid(
                        p.loc,
                        format!("image `{}`: unknown padstack `{}`", img.name, p.padstack),
                    ));
                };
                if pins.iter().any(|q: &FootprintPin| q.name == p.name) {
                    self.warn(Some(p.loc), format!("image `{}`: duplicate pin name `{}`", img.name, p.name));
                }
                let t = Transform::new(p.offset, p.rotation_mdeg, false);
                for (_, s) in &board.padstack(ps).shapes {
                    let b = s.transformed(&t).bbox();
                    bbox = Some(bbox.map_or(b, |acc| acc.union(&b)));
                }
                pins.push(FootprintPin {
                    name: p.name.clone(),
                    padstack: ps,
                    offset: p.offset,
                    rotation_mdeg: p.rotation_mdeg,
                });
            }
            let courtyard = bbox.map(|b| Polygon::from_rect(&b.inflate(COURTYARD_MARGIN)));
            footprints.insert(
                img.name.as_str(),
                (board.add_footprint(Footprint { name: img.name.clone(), pins, courtyard }), img),
            );
        }
        Ok(footprints)
    }

    /// Places the components, with their images' keepouts (mirrored for the back side).
    fn place(
        &mut self,
        board: &mut Board,
        stackup: &Stackup,
        footprints: &HashMap<&'d str, (FootprintId, &'d ImageSpec)>,
    ) -> Result<(), DsnError> {
        let d = self.d;
        for p in &d.placements {
            let Some(&(fp, img)) = footprints.get(p.image.as_str()) else {
                return Err(DsnError::invalid(
                    p.loc,
                    format!("component `{}` uses unknown image `{}`", p.refdes, p.image),
                ));
            };
            let Some(position) = p.position else {
                self.warn(Some(p.loc), format!("component `{}` is not placed; skipped", p.refdes));
                continue;
            };
            let placement = Placement { position, rotation_mdeg: p.rotation_mdeg, side: p.side };
            let cid = board.place_component(p.refdes.clone(), fp, placement).map_err(|e| board_error(p.loc, e))?;
            if let Some(pn) = &p.part_number {
                board.set_component_part_number(cid, pn.clone());
            }
            let t = placement.transform();
            for k in &img.keepouts {
                let what = format!("keepout of `{}`", p.refdes);
                if let Some((shape, layers)) = self.shape_on_layers(stackup, &k.shape, &what) {
                    let layers =
                        if p.side == router_core::board::Side::Back { stackup.flip_set(layers) } else { layers };
                    let k = Keepout {
                        name: k.name.clone(),
                        shape: shape.transformed(&t),
                        layers,
                        kind: k.kind,
                        holes: Vec::new(),
                        net: None,
                    };
                    board.add_keepout(k).map_err(|e| board_error(p.loc, e))?;
                }
            }
        }
        Ok(())
    }

    /// The network: nets and the pins they connect (shorts and unknown pins are errors
    /// unless lenient).
    fn netlist(&mut self, board: &mut Board) -> Result<(), DsnError> {
        let d = self.d;
        let mut pins: HashMap<String, HashMap<String, PadId>> = HashMap::new();
        for (id, pad) in board.pads() {
            let refdes = board.component(pad.component).refdes.clone();
            pins.entry(refdes).or_default().entry(pad.pin.clone()).or_insert(id);
        }
        for n in &d.nets {
            if n.name.is_empty() {
                continue;
            }
            let net = match board.add_net(n.name.clone(), None) {
                Ok(id) => id,
                Err(BoardError::DuplicateNet(name)) => {
                    self.strict(n.loc, format!("duplicate net `{name}`"))?;
                    board.net_by_name(&name).expect("duplicate net exists")
                }
                Err(e) => return Err(board_error(n.loc, e)),
            };
            for r in &n.pins {
                let Some(pad) = resolve_pin(&pins, r) else {
                    self.strict(r.loc, format!("net `{}`: unknown pin `{}`", n.name, r.text()))?;
                    continue;
                };
                match board.connect_pad(pad, net) {
                    Ok(()) => {}
                    Err(BoardError::PadAlreadyConnected { pad, existing, requested }) => {
                        if self.opts.lenient {
                            self.warn(
                                Some(r.loc),
                                format!("netlist short: pad {pad} stays in net `{existing}`, ignoring its listing in `{requested}`"),
                            );
                        } else {
                            return Err(DsnError::NetlistShort { loc: r.loc, pad, existing, requested });
                        }
                    }
                    Err(e) => return Err(board_error(r.loc, e)),
                }
            }
        }
        Ok(())
    }

    /// Class membership (a net in two classes takes the later).
    fn class_members(&mut self, board: &mut Board) {
        let d = self.d;
        let mut class_of: HashMap<NetId, &str> = HashMap::new();
        for c in &d.classes {
            let cid = board.rules.class_by_name(&c.name).expect("class registered above");
            for name in c.nets.iter().filter(|n| !n.is_empty()) {
                let Some(net) = board.net_by_name(name) else {
                    self.warn(Some(c.loc), format!("class `{}`: unknown net `{name}`", c.name));
                    continue;
                };
                if let Some(prev) = class_of.insert(net, &c.name) {
                    if prev != c.name {
                        self.warn(
                            Some(c.loc),
                            format!("net `{name}` is in classes `{prev}` and `{}`; using `{}`", c.name, c.name),
                        );
                    }
                }
                board.set_net_class(net, cid);
            }
        }
    }

    /// Planes. On a `power` layer a plane is the layer's net. On a signal layer it is a
    /// zone with its own outline (KiCad exports every zone as a plane, pours on routing
    /// layers included, several to a layer): taking those as whole-layer planes made the
    /// last one on a layer stand for all of them, over the whole board.
    fn planes(&mut self, board: &mut Board, stackup: &Stackup) -> Result<(), DsnError> {
        let d = self.d;
        for p in &d.planes {
            let Some(l) = stackup.by_name(&p.shape.layer) else {
                self.warn(Some(p.shape.loc), format!("plane `{}`: unknown layer `{}`", p.net, p.shape.layer));
                continue;
            };
            let net = board.net_by_name(&p.net);
            if net.is_none() {
                self.warn(Some(p.shape.loc), format!("plane on {}: unknown net `{}`", p.shape.layer, p.net));
            }
            let what = format!("plane `{}`", p.net);
            let outline = match self.shape_on_layers(stackup, &p.shape, &what).map(|(s, _)| s.core) {
                Some(Core::Polygon(poly)) => Some(poly),
                _ => None,
            };
            match (board.stackup().layer(l).kind, net, outline) {
                (LayerKind::Signal | LayerKind::Mixed, Some(net), Some(outline)) => {
                    let holes = self.windows(stackup, &p.windows, &what);
                    let zone = Zone {
                        name: None,
                        net,
                        layer: l,
                        outline,
                        priority: 0,
                        holes,
                        thermal: None,
                        hatched: false,
                        clearance: None,
                        min_thickness: None,
                        remove_islands: None,
                    };
                    board.add_zone(zone).map_err(|e| board_error(p.shape.loc, e))?;
                }
                _ => {
                    let layer = board.stackup_mut().layer_mut(l);
                    layer.plane_net = Some(p.net.clone());
                    if layer.kind == LayerKind::Signal {
                        layer.kind = LayerKind::Mixed;
                    }
                }
            }
        }
        Ok(())
    }

    /// Board keepouts (a keepout over connected pads is taken as a pour keep-out and not
    /// applied).
    fn board_keepouts(&mut self, board: &mut Board, stackup: &Stackup) -> Result<(), DsnError> {
        let d = self.d;
        for k in &d.keepouts {
            let what = format!("keepout `{}`", k.name.as_deref().unwrap_or(""));
            if let Some((shape, layers)) = self.shape_on_layers(stackup, &k.shape, &what) {
                let holes = self.windows(stackup, &k.windows, &what);
                let keepout = Keepout { name: k.name.clone(), shape, layers, kind: k.kind, holes, net: None };
                // A keepout for tracks cannot be meant to cover pins that have nets: nothing
                // could reach them. KiCad writes a rule area that only keeps copper pours out
                // (under a memory's pin rows, say) as a plain keepout, so one that covers
                // connected pads is taken as that and not applied.
                let covered = board
                    .pads()
                    .filter(|(_, p)| p.net.is_some() && p.layers.iter().any(|l| layers.contains(l)))
                    .filter(|(_, p)| keepout.blocks(&Shape::circle(p.position, 1)))
                    .count();
                if covered > 0 && keepout.kind != router_core::board::KeepoutKind::Via {
                    self.warn(
                        Some(k.shape.loc),
                        format!(
                            "{what} covers {covered} connected pads: taken as a pour keep-out, not applied to routing"
                        ),
                    );
                    continue;
                }
                board.add_keepout(keepout).map_err(|e| board_error(k.shape.loc, e))?;
            }
        }
        Ok(())
    }

    /// Pre-existing wiring (`(type protect)` keeps its lock).
    fn wiring(
        &mut self,
        board: &mut Board,
        stackup: &Stackup,
        padstacks: &HashMap<&'d str, PadstackId>,
    ) -> Result<(), DsnError> {
        let d = self.d;
        for w in &d.wires {
            let Some(net) = w.net.as_deref().and_then(|n| board.net_by_name(n)) else {
                self.warn(
                    Some(w.loc),
                    format!("wire with unknown or missing net `{}` skipped", w.net.as_deref().unwrap_or("")),
                );
                continue;
            };
            let Some(layer) = stackup.by_name(&w.shape.layer) else {
                self.warn(Some(w.loc), format!("wire on unknown layer `{}` skipped", w.shape.layer));
                continue;
            };
            let ShapeSpec::Path { width, points } = &w.shape.shape else { continue };
            if points.len() < 2 {
                self.warn(Some(w.loc), "single-point wire skipped");
            }
            for seg in points.windows(2).filter(|s| s[0] != s[1]) {
                board.add_track(net, layer, seg[0], seg[1], *width, w.fixed).map_err(|e| board_error(w.loc, e))?;
            }
        }
        for v in &d.wire_vias {
            let Some(&ps) = padstacks.get(v.padstack.as_str()) else {
                self.warn(Some(v.loc), format!("via with unknown padstack `{}` skipped", v.padstack));
                continue;
            };
            let Some(net) = v.net.as_deref().and_then(|n| board.net_by_name(n)) else {
                self.warn(
                    Some(v.loc),
                    format!("via with unknown or missing net `{}` skipped", v.net.as_deref().unwrap_or("")),
                );
                continue;
            };
            board.add_via(net, v.position, ps, None, v.fixed).map_err(|e| board_error(v.loc, e))?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use router_core::FixedState;
    use router_core::board::{KeepoutKind, Side};

    /// KiCad exports every zone as a `(plane …)` and an edge rule area as a board-sized
    /// keepout with a `(window …)`. On a signal layer a plane is a zone with its own
    /// outline and cut-outs (several to a layer); on a power layer it is the layer's net.
    /// A keepout's window is a hole in it, not ignored (which blocked the whole board).
    #[test]
    fn windows_are_holes_and_signal_layer_planes_are_zones() {
        let src = MINI
            .replace(
                "(via_keepout (rect F.Cu 5 -5 6 -6))",
                "(via_keepout (rect F.Cu 5 -5 6 -6))\n    (keepout \"\" (polygon F.Cu 0  -1 1  21 1  21 -11  -1 -11)\n      \
                 (window (polygon F.Cu 0  0.5 -0.5  19.5 -0.5  19.5 -9.5  0.5 -9.5)))",
            )
            .replace(
                "(plane GND (polygon In1.Cu 0  0 0  20 0  20 -10  0 -10))",
                "(plane GND (polygon In1.Cu 0  0 0  20 0  20 -10  0 -10))\n    \
                 (plane GND (polygon F.Cu 0  1 -6  8 -6  8 -9  1 -9) (window (polygon F.Cu 0  2 -7  3 -7  3 -8  2 -8)))\n    \
                 (plane Lone (polygon F.Cu 0  12 -6  19 -6  19 -9  12 -9))",
            );
        let lb = read_dsn(&src, &LoadOptions::default()).unwrap();
        let b = &lb.board;
        let mm = |x: f64, y: f64| Point::new((x * 1e6) as i64, (y * 1e6) as i64);
        // The power layer is still a whole-layer plane; F.Cu stays a routable signal layer
        // with two zones, the first with its window as a hole.
        let st = b.stackup();
        assert_eq!(st.layer(st.by_name("In1.Cu").unwrap()).plane_net.as_deref(), Some("GND"));
        let f = st.by_name("F.Cu").unwrap();
        assert_eq!((st.layer(f).kind, st.layer(f).plane_net.clone()), (LayerKind::Signal, None));
        let zones: Vec<_> = b.zones().map(|(_, z)| (b.net(z.net).name.clone(), z.layer, z.holes.len())).collect();
        assert_eq!(zones, [("GND".to_owned(), f, 1), ("Lone".to_owned(), f, 0)]);
        let gnd = b.copper_areas().into_iter().find(|a| a.zone.is_some() && b.net(a.net).name == "GND").unwrap();
        assert!(gnd.contains(mm(5.0, -8.0)) && !gnd.contains(mm(2.5, -7.5)) && !gnd.contains(mm(15.0, -8.0)));
        // The ring keepout blocks its rim and leaves the board inside its window free.
        let ring = b.keepouts().map(|(_, k)| k).find(|k| k.holes.len() == 1).expect("keepout with a window");
        let track = |a: Point, c: Point| Shape::track(a, c, 100 * UM);
        assert!(ring.blocks(&track(mm(-0.5, 0.5), mm(5.0, 0.5))));
        assert!(!ring.blocks(&track(mm(12.0, -3.0), mm(18.0, -3.0))));
    }

    const MINI: &str = r#"
(pcb "/home/me/mini.dsn"
  (parser (string_quote ") (space_in_quoted_tokens on) (host_cad "KiCad's Pcbnew") (host_version "8.0.0"))
  (resolution um 10)
  (unit mm)
  (structure
    (layer F.Cu (type signal) (property (index 0)))
    (layer B.Cu (type signal) (property (index 2)))
    (layer In1.Cu (type power) (property (index 1)))
    (boundary (path pcb 0  0 0  20 0  20 -10  0 -10  0 0))
    (keepout "MH" (circle signal 3 2 -2))
    (via_keepout (rect F.Cu 5 -5 6 -6))
    (plane GND (polygon In1.Cu 0  0 0  20 0  20 -10  0 -10))
    (via "Via[0-2]_600:300_um")
    (rule (width 0.2) (clearance 0.15))
  )
  (placement
    (component R0402 (place R1 5 -5 front 90 (PN "10k")) (place R2 10 -5 back 270))
    (component "Conn 2" (place "U-1" 15.25 -2.5))
  )
  (library
    (image R0402
      (pin Rect[T]Pad_500x600_um 1 -0.5 0)
      (pin Rect[T]Pad_500x600_um 2 0.5 0)
      (keepout "" (circle F.Cu 0.2 0 0))
    )
    (image "Conn 2"
      (pin Oval (rotate 90) "A-2" 0 0)
      (pin Poly 3 2.54 0)
    )
    (padstack Rect[T]Pad_500x600_um (shape (rect F.Cu -0.25 -0.3 0.25 0.3)) (attach off))
    (padstack Oval (shape (path F.Cu 1 -0.25 0 0.25 0)) (shape (path B.Cu 1 -0.25 0 0.25 0)))
    (padstack Poly (shape (polygon F.Cu 0.05 -0.5 -0.5 0.5 -0.5 0 0.5)) (attach on))
    (padstack "Via[0-2]_600:300_um" (shape (circle signal 0.6)) (attach off))
  )
  (network
    (net GND (pins R1-1 "U-1"-"A-2"))
    (net "Net (R1-2)" (pins R1-2 R2-1 U-1-3))
    (net Lone (pins R2-2))
    (class kicad_default "" GND Lone (circuit (use_via Via[0-2]_600:300_um)) (rule (width 0.25) (clearance 0.2)))
    (class HS "Net (R1-2)" Ghost (rule (width 0.1)))
  )
  (wiring
    (wire (path F.Cu 0.25 5.5 -5 10 -5 10 -2) (net "Net (R1-2)") (type protect))
    (via "Via[0-2]_600:300_um" 10 -2 (net "Net (R1-2)"))
  )
)
"#;

    fn mm(x: f64, y: f64) -> Point {
        Point::new((x * 1e6).round() as i64, (y * 1e6).round() as i64)
    }

    #[test]
    fn builds_board_from_every_section() {
        let lb = read_dsn(MINI, &LoadOptions::default()).unwrap();
        let b = &lb.board;
        assert_eq!(b.name, "mini");
        assert_eq!(lb.context.resolution, Resolution::KICAD);
        assert_eq!(lb.context.unit, DsnUnit::Mm);

        // Layers sorted by index; In1 is a plane carrying GND.
        let names: Vec<&str> = b.stackup().ids().map(|l| b.stackup().layer(l).name.as_str()).collect();
        assert_eq!(names, ["F.Cu", "In1.Cu", "B.Cu"]);
        let in1 = b.stackup().layer(LayerId(1));
        assert_eq!((in1.kind, in1.plane_net.as_deref()), (LayerKind::Plane, Some("GND")));
        assert_eq!(b.outline().bbox(), Rect::new(mm(0.0, -10.0), mm(20.0, 0.0)));

        // Classes: kicad_default takes its own rule; HS inherits the structure clearance.
        let def = b.rules.class(b.rules.default_class());
        assert_eq!(def.name, "kicad_default");
        assert_eq!((def.default_rule.trace_width, def.default_rule.clearance), (250_000, 200_000));
        assert_eq!(def.via_padstack, b.padstack_by_name("Via[0-2]_600:300_um"));
        let hs = b.rules.class_by_name("HS").unwrap();
        assert_eq!(b.rules.class(hs).default_rule, LayerRule::new(100_000, 150_000));
        let sig = b.net_by_name("Net (R1-2)").unwrap();
        assert_eq!(b.net(sig).class, hs);
        assert!(lb.warnings.iter().any(|w| w.message.contains("unknown net `Ghost`")), "{:?}", lb.warnings);

        // Padstacks: KiCad via drill from the name, signal pseudo-layer, aperture, attach.
        let via = b.padstack(b.padstack_by_name("Via[0-2]_600:300_um").unwrap());
        assert_eq!(via.drill, Some(300_000));
        assert_eq!(via.layers(), LayerSet::span(LayerId(0), LayerId(2)).intersection(b.stackup().routable()));
        let poly = b.padstack(b.padstack_by_name("Poly").unwrap());
        assert_eq!(poly.shapes[0].1.inflate, 25_000);
        assert!(poly.allow_via_in_pad);
        let oval = b.padstack(b.padstack_by_name("Oval").unwrap());
        assert_eq!(oval.layers().count(), 2);
        assert!(matches!(oval.shapes[0].1.core, Core::Segment(_)));

        // Placement: rotation, back side mirroring + layer flip, quoted refdes with dashes.
        let r1 = b.component(b.component_by_refdes("R1").unwrap());
        assert_eq!((r1.placement.rotation_mdeg, r1.part_number.as_deref()), (90_000, Some("10k")));
        assert_eq!(b.pad(b.pad_by_pin("R1", "1").unwrap()).position, mm(5.0, -5.5));
        let r2_1 = b.pad(b.pad_by_pin("R2", "1").unwrap());
        assert_eq!(b.component(r2_1.component).placement.side, Side::Back);
        assert_eq!(r2_1.position, mm(10.0, -5.5)); // mirror (-0.5,0)→(0.5,0), rotate 270° → (0,-0.5)
        assert_eq!(r2_1.layers, LayerSet::single(LayerId(2)));
        let courtyard = r1.courtyard.as_ref().unwrap().bbox();
        assert_eq!((courtyard.width(), courtyard.height()), (600_000 + 500_000, 1_500_000 + 500_000));

        // Network, including `"U-1"-"A-2"` and the unquoted `U-1-3`.
        let gnd = b.net_by_name("GND").unwrap();
        assert_eq!(b.net(gnd).pads.len(), 2);
        assert_eq!(b.pad(b.pad_by_pin("U-1", "A-2").unwrap()).net, Some(gnd));
        assert_eq!(b.net(sig).pads.len(), 3);
        assert_eq!(b.pad(b.pad_by_pin("U-1", "3").unwrap()).net, Some(sig));

        // Keepouts: 2 board-level + 1 per R0402 instance (flipped to B.Cu for R2).
        assert_eq!(b.keepouts().count(), 4);
        let ko: Vec<_> = b.keepouts().map(|(_, k)| (k.kind, k.layers)).collect();
        assert!(ko.contains(&(KeepoutKind::All, b.stackup().routable())));
        assert!(ko.contains(&(KeepoutKind::Via, LayerSet::single(LayerId(0)))));
        assert!(ko.contains(&(KeepoutKind::All, LayerSet::single(LayerId(2)))));

        // Wiring: a 3-point path becomes two locked segments; the via spans the stack.
        assert_eq!(b.track_count(), 2);
        assert!(b.tracks().all(|(_, t)| t.fixed == FixedState::UserFixed && t.width == 250_000 && t.net == sig));
        assert_eq!(b.via_count(), 1);
        let (_, v) = b.vias().next().unwrap();
        assert_eq!((v.position, v.fixed), (mm(10.0, -2.0), FixedState::Unfixed));
    }

    const SHORT: &str = r#"(pcb short.dsn (resolution um 10) (unit um)
  (structure (layer F.Cu (type signal)) (boundary (rect pcb 0 0 5000 5000)) (rule (width 200) (clearance 200)))
  (placement (component R (place R1 1000 1000 front 0) (place R2 3000 1000 front 0)))
  (library (image R (pin P 1 -500 0) (pin P 2 500 0)) (padstack P (shape (circle F.Cu 400))))
  (network
    (net GND (pins R1-1 R2-1))
    (net SIG (pins R1-2
               R1-1 R9-1))
  ))"#;

    /// The vias a Specctra design declares are the ones its designer allows: fabrication
    /// limits, which the format does not carry, give way to them.
    #[test]
    fn declared_vias_lower_the_default_fab_limits() {
        let lb = read_dsn(MINI, &LoadOptions::default()).unwrap();
        let defaults = router_core::rules::ManufacturingLimits::default();
        assert_eq!(lb.board.rules.limits, defaults, "a 0.6 / 0.3 mm via is within the defaults");
        let small = MINI.replace("600:300_um", "250:100_um").replace("(circle signal 0.6)", "(circle signal 0.25)");
        let lb = read_dsn(&small, &LoadOptions::default()).unwrap();
        let limits = lb.board.rules.limits;
        assert_eq!((limits.min_via_drill, limits.min_via_pad), (100 * UM, 250 * UM));
        assert_eq!(limits.min_trace_width, defaults.min_trace_width);
        assert!(lb.warnings.iter().any(|w| w.message.contains("limits lowered")), "{:?}", lb.warnings);
        let vias = router_core::drc::check(&lb.board).count(router_core::drc::ViolationKind::ViaSize);
        assert_eq!(vias, 0, "the design's own via is not below the fab minimum");
    }

    /// KiCad's polygon for a rounded-rectangle pad is a fraction of a micrometre fat; the
    /// pad is rebuilt at the size its padstack name gives.
    #[test]
    fn kicad_rounded_rectangle_pads_are_read_at_their_real_size() {
        let name = "RoundRect[T]Pad_1550.000000x300.000000_75.285000_um_0.000000_0";
        let polygon = "(polygon F.Cu 0  -0.775285 0.075  -0.769554 0.10381  -0.753235 0.128235  -0.72881 0.144554
            -0.699999 0.150284  0.7 0.150285  0.72881 0.144554  0.753235 0.128235
            0.769554 0.10381  0.775284 0.074999  0.775285 -0.075  0.769554 -0.10381
            0.753235 -0.128235  0.72881 -0.144554  0.699999 -0.150284  -0.7 -0.150285
            -0.72881 -0.144554  -0.753235 -0.128235  -0.769554 -0.10381  -0.775284 -0.074999
            -0.775285 0.075)";
        let src = MINI
            .replace("(shape (rect F.Cu -0.25 -0.3 0.25 0.3))", &format!("(shape {polygon})"))
            .replace("Rect[T]Pad_500x600_um", name);
        let lb = read_dsn(&src, &LoadOptions::default()).unwrap();
        let ps = lb.board.padstack(lb.board.padstack_by_name(name).unwrap());
        let shape = &ps.shapes[0].1;
        assert_eq!(shape.inflate, 75 * UM, "the corner radius, without KiCad's enlargement");
        assert_eq!((shape.bbox().width(), shape.bbox().height()), (1550 * UM, 300 * UM));
        // A polygon that is not the named size is kept as drawn.
        let other = src.replace("1550.000000x300.000000", "1400.000000x300.000000");
        let lb = read_dsn(&other, &LoadOptions::default()).unwrap();
        let name = name.replace("1550", "1400");
        let ps = lb.board.padstack(lb.board.padstack_by_name(&name).unwrap());
        assert_eq!(ps.shapes[0].1.inflate, 0);
    }

    /// KiCad writes a rule area that only keeps pours out as a plain keepout. One that
    /// covers connected pads cannot be meant for tracks: it is not applied.
    #[test]
    fn a_keepout_over_connected_pads_is_not_applied_to_routing() {
        let lb = read_dsn(MINI, &LoadOptions::default()).unwrap();
        let before = lb.board.keepouts().count();
        let ko = "(via_keepout (rect F.Cu 5 -5 6 -6))";
        // Over R1 (pads at 5 -4.5 and 5 -5.5, both on nets) ...
        let over = MINI.replacen(
            ko,
            &format!(
                "{ko}
    (keepout \"\" (rect F.Cu 4 -4 6 -6))"
            ),
            1,
        );
        let lb = read_dsn(&over, &LoadOptions::default()).unwrap();
        assert_eq!(lb.board.keepouts().count(), before);
        assert!(lb.warnings.iter().any(|w| w.message.contains("covers 2 connected pads")), "{:?}", lb.warnings);
        // ... and beside it.
        let beside = MINI.replacen(
            ko,
            &format!(
                "{ko}
    (keepout \"\" (rect F.Cu 1 -7 3 -9))"
            ),
            1,
        );
        let lb = read_dsn(&beside, &LoadOptions::default()).unwrap();
        assert_eq!(lb.board.keepouts().count(), before + 1);
    }

    /// A padstack defined twice: the same shape again is a warning; a different shape
    /// under one name is an error unless lenient, and the first definition is used.
    #[test]
    fn duplicate_padstacks() {
        let twice = "(padstack Oval (shape (path F.Cu 1 -0.25 0 0.25 0)) (shape (path B.Cu 1 -0.25 0 0.25 0)))";
        let again = MINI.replacen(
            twice,
            &format!(
                "{twice}
    {twice}"
            ),
            1,
        );
        assert_ne!(again, MINI);
        let lb = read_dsn(&again, &LoadOptions::default()).unwrap();
        assert!(lb.warnings.iter().any(|w| w.message.contains("`Oval` is defined twice")), "{:?}", lb.warnings);
        let other = MINI.replacen(
            twice,
            &format!(
                "{twice}
    (padstack Oval (shape (circle F.Cu 0.4)))"
            ),
            1,
        );
        let e = read_dsn(&other, &LoadOptions::default()).unwrap_err();
        assert!(e.to_string().contains("duplicate padstack `Oval`"), "{e}");
        let lb = read_dsn(&other, &LoadOptions { lenient: true }).unwrap();
        assert!(lb.warnings.iter().any(|w| w.message.contains("duplicate padstack `Oval`")));
        let oval = lb.board.padstack_by_name("Oval").unwrap();
        assert_eq!(lb.board.padstack(oval).shapes.len(), 2, "the first definition stands");
    }

    #[test]
    fn netlist_short_is_an_error_unless_lenient() {
        match read_dsn(SHORT, &LoadOptions::default()) {
            Err(DsnError::NetlistShort { loc, pad, existing, requested }) => {
                assert_eq!((loc.line, pad.as_str(), existing.as_str(), requested.as_str()), (8, "R1-1", "GND", "SIG"));
            }
            other => panic!("expected a netlist short, got {other:?}"),
        }
        let lb = read_dsn(SHORT, &LoadOptions { lenient: true }).unwrap();
        let b = &lb.board;
        let gnd = b.net_by_name("GND").unwrap();
        assert_eq!(b.pad(b.pad_by_pin("R1", "1").unwrap()).net, Some(gnd));
        assert_eq!(b.net(b.net_by_name("SIG").unwrap()).pads.len(), 1);
        let msgs: Vec<String> = lb.warnings.iter().map(ToString::to_string).collect();
        assert!(msgs.iter().any(|m| m.starts_with("8:") && m.contains("netlist short")), "{msgs:?}");
        assert!(msgs.iter().any(|m| m.contains("unknown pin `R9-1`")), "{msgs:?}");
    }

    #[test]
    fn unknown_pin_is_an_error_in_strict_mode() {
        let src = SHORT.replace("R1-1 R9-1", "R9-1");
        let e = read_dsn(&src, &LoadOptions::default()).unwrap_err();
        assert!(e.to_string().contains("unknown pin `R9-1`"), "{e}");
    }

    #[test]
    fn shape_conversion_and_helpers() {
        assert_eq!(kicad_via_drill("Via[0-5]_300:150_um"), Some(150_000));
        assert_eq!(kicad_via_drill("Via[0-1]_0.6:0.3_mm"), Some(300_000));
        assert_eq!(kicad_via_drill("Round[A]Pad_1524_um"), None);
        assert_eq!(kicad_via_drill("plain"), None);

        let hull =
            convex_hull(vec![mm(0.0, 0.0), mm(1.0, 0.0), mm(0.5, 0.2), mm(1.0, 1.0), mm(0.0, 1.0), mm(0.5, 0.0)]);
        assert_eq!(hull, [mm(0.0, 0.0), mm(1.0, 0.0), mm(1.0, 1.0), mm(0.0, 1.0)]);

        // Degenerate polygons collapse to segments / points instead of panicking.
        assert!(
            matches!(core_of(&[mm(0.0, 0.0), mm(1.0, 1.0), mm(2.0, 2.0)]), Core::Segment(s) if s.b == mm(2.0, 2.0))
        );
        assert!(matches!(core_of(&[mm(1.0, 1.0)]), Core::Point(_)));
        let (zero_rect, _) = to_shape(&ShapeSpec::Rect { a: mm(0.0, 0.0), b: mm(0.0, 1.0) });
        assert!(matches!(zero_rect.core, Core::Segment(_)));
        let (path, note) =
            to_shape(&ShapeSpec::Path { width: 100, points: vec![mm(0.0, 0.0), mm(1.0, 0.0), mm(1.0, 1.0)] });
        assert!(note.is_some());
        assert!(path.contains_point(mm(1.0, 0.5)) && path.inflate == 50);
        let (circle, _) = to_shape(&ShapeSpec::Circle { diameter: 301, center: Point::ORIGIN });
        assert_eq!(circle.inflate, 151, "odd diameters round up");
    }

    #[test]
    fn missing_sections_fall_back_with_warnings() {
        let lb = read_dsn(
            "(pcb x (structure (layer Top) (layer Bottom)) (placement (component A (place U1 0 0))) \
             (library (image A (pin P 1 0 0)) (padstack P (shape (circle Top 100)))))",
            &LoadOptions::default(),
        )
        .unwrap();
        let msgs: Vec<&str> = lb.warnings.iter().map(|w| w.message.as_str()).collect();
        assert!(msgs.iter().any(|m| m.contains("resolution")), "{msgs:?}");
        assert!(msgs.iter().any(|m| m.contains("boundary")), "{msgs:?}");
        assert!(msgs.iter().any(|m| m.contains("width")), "{msgs:?}");
        assert_eq!(lb.board.outline().bbox().width(), 20 * MM);
        assert_eq!(lb.board.pad_count(), 1);
    }
}
