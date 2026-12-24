//! KiCad `.kicad_pcb` reader (KiCad 8, 9 and 10 formats), with net classes and design
//! rules from the sibling `.kicad_pro`.
//!
//! The board is read straight from KiCad's own file, so no Specctra export (and no KiCad
//! installation) is needed. Conventions:
//!
//! * KiCad millimetres are converted to integer nanometres exactly; KiCad's y axis points
//!   down, ours up, so every y is negated. Angles are counter-clockwise in both frames.
//! * Copper layers are ordered physically (F.Cu, In1.Cu … InN.Cu, B.Cu). Layers of KiCad
//!   type `power` become plane layers (not routed); their nets come from zones.
//! * Footprints are placed as stored: KiCad already mirrors bottom-side footprints in the
//!   file, and pad angles are absolute (the pin rotation is pad angle − footprint angle).
//! * Pads: circle, rect, oval, roundrect, trapezoid and chamfered rects map exactly or to
//!   their bounding polygon; custom pads become the convex hull of their primitives. NPTH
//!   holes and interior board cutouts become keepouts (hole / edge clearance included).
//! * Zones with a net become [`Zone`]s (connectivity, not obstacles); rule areas that forbid
//!   tracks or vias become keepouts. Copper graphics without a net are obstacles.
//! * Existing tracks, arcs (as polylines) and vias are imported; locked ones are
//!   `UserFixed`, the rest `Unfixed` (the router replaces them when it re-routes a net).

use std::collections::HashMap;
use std::path::{Path, PathBuf};

use router_core::board::{
    Footprint, FootprintPin, Keepout, KeepoutKind, NetKind, PadMask, PadThermal, Padstack, Placement, RuleArea,
    ThermalRelief, ViaFinish, Zone, ZoneConnection,
};
use router_core::layer::{Layer, LayerKind, SolderMask};
use router_core::rules::{LayerRule, NetClass, Rules};
use router_core::units::{Coord, MM, UM};
use router_core::{Board, FixedState, LayerId, LayerSet, NetId, Point, Polygon, Rect, Shape, Stackup};

use crate::constraints::glob_match;
use crate::error::{Diagnostic, DsnError, Loc};
use crate::sexpr::{self, Atom, LineIndex, List};
use crate::units::parse_scaled;

/// Options for [`read_kicad`].
#[derive(Clone, Debug, Default)]
pub struct KicadOptions {
    /// Do not import existing unlocked tracks and vias (route from a clean board); locked
    /// copper is the design's and stays, `UserFixed`.
    pub strip_routing: bool,
    /// With `strip_routing`, drop locked tracks and vias too (benchmarks route the whole
    /// board from scratch).
    pub strip_locked: bool,
    /// Take an inner `signal` layer that a single zone covers and that carries no track in
    /// the file (while other layers do) for what the design uses it as: a reference plane
    /// of the zone's net, not to be cut up by routing. Off by default: every `signal`
    /// layer stays routable.
    pub infer_planes: bool,
    /// A net whose `.kicad_dru` width rules cover only the outer layers is given the
    /// current its outer width carries (IPC-2221), so inner layers are drawn wide enough
    /// for it too. Off by default.
    pub infer_current: bool,
}

/// What a writer needs to put routes back into the source file.
#[derive(Clone, Debug, Default)]
pub struct KicadContext {
    /// `(version …)` of the file.
    pub version: u32,
    /// KiCad layer name per copper layer, in [`LayerId`] order.
    pub layer_names: Vec<String>,
    /// Net codes (KiCad ≤ 9 files declare `(net CODE "NAME")`); empty for KiCad 10, which
    /// references nets by name.
    pub net_codes: HashMap<String, i64>,
    /// How many of `Board::pour_keepouts` the file gave: those after them are written as rule
    /// areas.
    pub pour_keepouts: usize,
}

/// A loaded KiCad board.
#[derive(Debug)]
pub struct KicadBoard {
    /// The board.
    pub board: Board,
    /// Source-format context.
    pub context: KicadContext,
    /// Interpretation warnings (approximated shapes, unknown layers, …).
    pub warnings: Vec<Diagnostic>,
    /// Tracks and vias the file contained (imported unless stripped).
    pub original_tracks: usize,
    /// Vias the file contained.
    pub original_vias: usize,
}

/// Reads a `.kicad_pcb` file and, when present, the `.kicad_pro` (rules, net classes) and
/// `.kicad_dru` (custom rules) next to it.
pub fn read_kicad_file(path: impl AsRef<Path>, opts: &KicadOptions) -> Result<KicadBoard, DsnError> {
    let path = path.as_ref();
    let io = |p: &Path, e| DsnError::Io { path: p.to_path_buf(), source: e };
    let src = std::fs::read_to_string(path).map_err(|e| io(path, e))?;
    let pro_path: PathBuf = path.with_extension("kicad_pro");
    let pro = std::fs::read_to_string(&pro_path).ok();
    let dru = std::fs::read_to_string(path.with_extension("kicad_dru")).ok();
    let mut kb = read_kicad_with_rules(&src, pro.as_deref(), dru.as_deref(), opts)?;
    // The board is named after its file, so outputs of different boards do not collide.
    if let Some(stem) = path.file_stem().and_then(|s| s.to_str()) {
        kb.board.name = stem.to_owned();
    }
    Ok(kb)
}

/// Reads `.kicad_pcb` text with optional `.kicad_pro` JSON.
pub fn read_kicad(src: &str, pro: Option<&str>, opts: &KicadOptions) -> Result<KicadBoard, DsnError> {
    read_kicad_with_rules(src, pro, None, opts)
}

/// Reads `.kicad_pcb` text with optional `.kicad_pro` JSON and `.kicad_dru` custom rules
/// (see [`crate::kicad_dru`] for what is applied; the rest becomes warnings).
pub fn read_kicad_with_rules(
    src: &str,
    pro: Option<&str>,
    dru: Option<&str>,
    opts: &KicadOptions,
) -> Result<KicadBoard, DsnError> {
    let root = sexpr::parse_kicad(src)?;
    let lines = LineIndex::new(src);
    let mut r = Reader { lines: &lines, warnings: Vec::new() };
    if root.head() != "kicad_pcb" {
        return Err(DsnError::invalid(r.loc_of(&root), "not a KiCad board (expected `(kicad_pcb …)`)"));
    }
    let version = root.child("version").and_then(|v| v.atom(0)).and_then(|a| a.text.parse().ok()).unwrap_or(0);

    let copper = copper_layers(&r, &root)?;
    let layer_names: Vec<String> = copper.iter().map(|(n, _)| n.clone()).collect();
    let mut stackup = Stackup::new(
        copper
            .iter()
            .map(|(n, kind)| if kind == "power" { Layer::plane(n.clone(), None) } else { Layer::signal(n.clone()) })
            .collect(),
    );
    r.read_stackup(&root, &mut stackup, &layer_names);

    // Rules from the project file.
    let project = match pro {
        Some(text) => match serde_json::from_str::<serde_json::Value>(text) {
            Ok(v) => Some(v),
            Err(e) => {
                r.warn(None, format!("cannot parse .kicad_pro: {e}"));
                None
            }
        },
        None => {
            r.warn(None, "no .kicad_pro next to the board: default 0.2 mm track / clearance rules");
            None
        }
    };
    let (rules, classes) = rules_from_project(project.as_ref(), &mut r.warnings);
    // Dk_eff from a field solution where the stackup gives the dielectrics (outer layers
    // under air and solder mask, inner ones between unlike prepreg and core), for the
    // default class width; the closed-form estimate above stays where it cannot.
    router_core::impedance::derive_dk_eff(&mut stackup, rules.class(rules.default_class()).default_rule.trace_width);

    // Outline and cutouts from Edge.Cuts (board and footprint graphics).
    let (outline, cutouts) = r.board_outline(&root);

    let mut board = Board::new(
        root.child("title_block")
            .and_then(|t| t.child("title"))
            .and_then(|t| t.atom(0))
            .map_or("kicad", |a| a.text)
            .to_owned(),
        stackup,
        rules,
        outline,
    );
    // KiCad's y axis points down; geometry was negated on the way in.
    board.source_y_down = true;
    if let Some(setup) = root.child("setup") {
        r.setup(setup, &mut board);
    }
    let mut ctx =
        KicadContext { version, layer_names: layer_names.clone(), net_codes: HashMap::new(), pour_keepouts: 0 };
    let layers = Layers { all: board.stackup().ids().collect(), names: layer_names };
    add_class_vias(&mut board, &classes, &layers);

    // Nets: declared (KiCad ≤ 9) and referenced (pads, tracks, zones).
    for n in root.children("net") {
        if let (Some(code), Some(name)) = (n.atom(0), n.atom(1)) {
            if !name.text.is_empty() {
                ctx.net_codes.insert(name.text.to_owned(), code.text.parse().unwrap_or(0));
            }
        }
    }
    let nets = Nets {
        ids: HashMap::new(),
        code_to_name: ctx.net_codes.iter().map(|(n, c)| (c.to_string(), n.clone())).collect(),
    };
    let default_clearance = board.rules.class(board.rules.default_class()).rule(LayerId(0)).clearance;
    let lim = board.rules.limits;
    let mut ing = Ingest {
        layers,
        nets,
        padstacks: HashMap::new(),
        refdes_seen: HashMap::new(),
        default_clearance,
        hole_clearance: lim.min_clearance.max(default_clearance).max(lim.min_hole_clearance),
    };

    for fp in root.children("footprint") {
        ing.footprint(&mut r, fp, &mut board);
    }
    ing.cutouts_and_graphics(&mut r, &root, cutouts, &mut board);
    let routing = ing.routing(&mut r, &root, opts, &mut board);

    // Zones and rule areas.
    for z in root.children("zone") {
        r.zone(z, &mut board, &ing.layers, &mut ing.nets, None);
    }
    // Vias that drop their unused inner pads (`remove_unused_layers`), now that the tracks
    // and zones that use them are in.
    for &id in &routing.strip_vias {
        for l in router_core::nfp::unused_via_layers(&board, id).iter() {
            board.remove_via_pad(id, l);
        }
    }
    if opts.infer_planes && routing.original_tracks > 0 {
        infer_planes(&mut r, &mut board, &ing.layers.names, &routing.tracks_on);
    }

    // Net classes, ground nets, differential pairs.
    assign_classes(&mut board, project.as_ref());
    mark_ground_nets(&mut board);
    board.infer_diff_pairs();
    if let Some(text) = dru {
        let custom = crate::kicad_dru::parse_custom_rules(text);
        r.warnings.extend(custom.warnings.iter().cloned());
        r.warnings.extend(crate::kicad_dru::apply_custom_rules_with(&mut board, &custom, opts.infer_current));
    }
    raise_class_vias(&mut r, &mut board, ing.layers.names.len());

    ctx.pour_keepouts = board.pour_keepouts.len();
    Ok(KicadBoard {
        board,
        context: ctx,
        warnings: r.warnings,
        original_tracks: routing.original_tracks,
        original_vias: routing.original_vias,
    })
}

/// A class via below the board's via minimums (project or custom rules) would be rejected
/// by KiCad's DRC: the router uses one that meets them.
fn raise_class_vias(r: &mut Reader<'_>, board: &mut Board, n_layers: usize) {
    let lim = board.rules.limits;
    let ids: Vec<_> = board.rules.classes().map(|(id, _)| id).collect();
    for id in ids {
        let Some(ps) = board.rules.class(id).via_padstack else { continue };
        let p = board.padstack(ps);
        let d = p.shapes.iter().map(|(_, s)| s.bbox().width()).max().unwrap_or(0);
        let drill = p.drill.unwrap_or(d / 2);
        let drill2 = drill.max(lim.min_via_drill);
        let d2 = d.max(lim.min_via_pad).max(drill2 + 2 * lim.min_annular_ring);
        if (d2, drill2) == (d, drill) {
            continue;
        }
        let name = board.rules.class(id).name.clone();
        r.warnings.push(Diagnostic {
            loc: None,
            message: format!(
                "class {name}: via {:.3}/{:.3} mm is below the board's via minimums; routing with {:.3}/{:.3} mm",
                d as f64 / MM as f64,
                drill as f64 / MM as f64,
                d2 as f64 / MM as f64,
                drill2 as f64 / MM as f64
            ),
        });
        let all: LayerSet = board.stackup().ids().collect();
        let np = board.add_padstack(Padstack::through(
            via_name(d2, drill2, 0, n_layers - 1),
            all,
            Shape::circle(Point::ORIGIN, d2 / 2),
            drill2,
        ));
        board.rules.class_mut(id).via_padstack = Some(np);
    }
}

/// Copper layers as (name, KiCad type), in physical order.
fn copper_layers(r: &Reader<'_>, root: &List<'_>) -> Result<Vec<(String, String)>, DsnError> {
    let layers_list = root.child("layers").ok_or_else(|| DsnError::invalid(r.loc_of(root), "missing `(layers …)`"))?;
    let mut copper: Vec<(String, String)> = Vec::new();
    for l in layers_list.lists() {
        let (Some(name), Some(kind)) = (l.atom(0), l.atom(1)) else { continue };
        if name.text.ends_with(".Cu") {
            copper.push((name.text.to_owned(), kind.text.to_owned()));
        }
    }
    let rank = |n: &str| match n {
        "F.Cu" => 0,
        "B.Cu" => 1_000,
        _ => n.trim_start_matches("In").trim_end_matches(".Cu").parse::<i32>().unwrap_or(500),
    };
    copper.sort_by_key(|(n, _)| rank(n));
    if copper.is_empty() {
        return Err(DsnError::invalid(r.loc_of(layers_list), "no copper layers"));
    }
    Ok(copper)
}

/// Via padstacks per class (from the project's class via sizes).
fn add_class_vias(board: &mut Board, classes: &[(String, Coord, Coord)], layers: &Layers) {
    for (name, via_d, via_drill) in classes {
        if let Some(id) = board.rules.class_by_name(name) {
            let ps = board.add_padstack(Padstack::through(
                via_name(*via_d, *via_drill, 0, layers.names.len() - 1),
                layers.all,
                Shape::circle(Point::ORIGIN, via_d / 2),
                *via_drill,
            ));
            board.rules.class_mut(id).via_padstack = Some(ps);
        }
    }
}

/// Reference planes drawn as zones on `signal` layers (KiCad's default layer type): an
/// inner layer the design routes nothing on, under one zone as large as the board.
fn infer_planes(r: &mut Reader<'_>, board: &mut Board, layer_names: &[String], tracks_on: &[usize]) {
    let board_box = board.outline().bbox();
    let area = |b: &Rect| b.width() as f64 * b.height() as f64;
    for l in 1..layer_names.len().saturating_sub(1) {
        let id = LayerId(l as u8);
        if tracks_on[l] > 0 || board.stackup().layer(id).kind != LayerKind::Signal {
            continue;
        }
        let cover: Vec<NetId> = board
            .zones()
            .filter(|(_, z)| z.layer == id)
            .filter(|(_, z)| {
                let zb = z.outline.bbox();
                let (x0, y0) = (zb.min.x.max(board_box.min.x), zb.min.y.max(board_box.min.y));
                let (x1, y1) = (zb.max.x.min(board_box.max.x), zb.max.y.min(board_box.max.y));
                x1 > x0 && y1 > y0 && (x1 - x0) as f64 * (y1 - y0) as f64 >= 0.9 * area(&board_box)
            })
            .map(|(_, z)| z.net)
            .collect();
        if let [net] = cover[..] {
            let name = board.net(net).name.clone();
            r.warn(
                None,
                format!(
                    "{}: taken as a {name} plane (covered by a zone, no tracks in the design); not routed on",
                    layer_names[l]
                ),
            );
            let layer = board.stackup_mut().layer_mut(id);
            layer.kind = LayerKind::Plane;
            layer.plane_net = Some(name);
        }
    }
}

/// Ground nets by name (`GND…`, `…GND`, `VSS`) or class (`Ground`, `GND`).
fn mark_ground_nets(board: &mut Board) {
    let names: Vec<(NetId, String)> = board.nets().map(|(id, n)| (id, n.name.clone())).collect();
    for (id, name) in names {
        let up = name.to_ascii_uppercase();
        let class = board.rules.class(board.net(id).class).name.to_ascii_uppercase();
        if up == "GND"
            || up.starts_with("GND")
            || up.ends_with("GND")
            || up == "VSS"
            || class == "GROUND"
            || class == "GND"
        {
            board.set_net_kind(id, NetKind::Ground);
        }
    }
}

/// Copper layers by KiCad name.
struct Layers {
    /// KiCad name per copper layer, in [`LayerId`] order.
    names: Vec<String>,
    all: LayerSet,
}

impl Layers {
    fn of(&self, name: &str) -> Option<LayerId> {
        self.names.iter().position(|n| n == name).map(|i| LayerId(i as u8))
    }

    /// The copper layers of a `(layers …)` list (`*.Cu`, `F&B.Cu` and names).
    fn set(&self, names: &[&str]) -> LayerSet {
        let mut s = LayerSet::default();
        for &n in names {
            match n {
                "*.Cu" => s = self.all,
                "F&B.Cu" => {
                    s.insert(LayerId(0));
                    s.insert(LayerId((self.names.len() - 1) as u8));
                }
                _ => {
                    if let Some(l) = self.of(n) {
                        s.insert(l);
                    }
                }
            }
        }
        s
    }
}

/// Nets as the file names them, created on first reference.
struct Nets {
    ids: HashMap<String, NetId>,
    /// Net code → name (KiCad ≤ 9 tracks and vias give only the code).
    code_to_name: HashMap<String, String>,
}

impl Nets {
    /// The net called `name` (created on first use); `None` for the empty name.
    fn id(&mut self, board: &mut Board, name: &str) -> Option<NetId> {
        if name.is_empty() {
            return None;
        }
        if let Some(&id) = self.ids.get(name) {
            return Some(id);
        }
        let id = board.add_net(name, None).ok()?;
        self.ids.insert(name.to_owned(), id);
        Some(id)
    }

    /// The net an item names, in any KiCad version's spelling.
    fn name(&self, l: &List<'_>) -> Option<String> {
        // Zones (≤ 9): `(net CODE) (net_name "NAME")`.
        if let Some(n) = l.child("net_name").and_then(|n| n.atom(0)) {
            return Some(n.text.to_owned()).filter(|s| !s.is_empty());
        }
        let n = l.child("net")?;
        let name = match (n.atom(0), n.atom(1)) {
            // Pads (≤ 9): `(net CODE "NAME")`.
            (_, Some(name)) => name.text.to_owned(),
            // KiCad 10: `(net "NAME")`.
            (Some(a), None) if a.quoted => a.text.to_owned(),
            // Tracks and vias (≤ 9): `(net CODE)`.
            (Some(code), None) => self.code_to_name.get(code.text)?.clone(),
            _ => return None,
        };
        Some(name).filter(|s| !s.is_empty())
    }

    /// The net an item names, created on first use.
    fn of(&mut self, board: &mut Board, l: &List<'_>) -> Option<NetId> {
        self.name(l).and_then(|n| self.id(board, &n))
    }
}

/// Existing routing as read.
struct Routing {
    original_tracks: usize,
    original_vias: usize,
    /// Tracks in the file per copper layer (stripped ones included).
    tracks_on: Vec<usize>,
    /// Vias that drop their unused inner pads once tracks and zones are in.
    strip_vias: Vec<router_core::ids::ViaId>,
}

/// State shared by the passes that fill the board: layers, nets and padstacks.
struct Ingest {
    layers: Layers,
    nets: Nets,
    /// Padstacks by shape key, shared by footprints and vias.
    padstacks: HashMap<String, router_core::ids::PadstackId>,
    refdes_seen: HashMap<String, usize>,
    default_clearance: Coord,
    /// Copper to non-plated hole walls.
    hole_clearance: Coord,
}

/// What a footprint's pads give besides its pins, one entry per pin.
#[derive(Default)]
struct PadExtras {
    nets: Vec<Option<String>>,
    thermals: Vec<PadThermal>,
    masks: Vec<PadMask>,
    /// Its clearance override, and per-layer ones from a KiCad 9 padstack.
    clearances: Vec<PadClearance>,
    /// Stroked primitives of custom pads: (pin index, polyline on the board, width, layers).
    strokes: Vec<(usize, Vec<Point>, Coord, LayerSet)>,
}

impl Ingest {
    /// One footprint: its pads become a placed component, its copper graphics obstacles,
    /// its rule areas zones.
    fn footprint(&mut self, r: &mut Reader<'_>, fp: &List<'_>, board: &mut Board) {
        let Some((fx, fy, frot)) = r.at(fp) else {
            r.warn(Some(fp), "footprint without position skipped");
            return;
        };
        let origin = Point::new(fx, -fy);
        let refdes = self.refdes(fp);
        let to_board = |p: Point| router_core::geom::Transform::new(origin, frot, false).apply(p);
        let (pins, extras) = self.footprint_pads(r, fp, board, &refdes, frot, &to_board);
        let courtyard = self.footprint_graphics(r, fp, board, &refdes, &to_board);
        let fid = board.add_footprint(Footprint {
            name: format!("{refdes}:{}", fp.atom(0).map_or("", |a| a.text)),
            pins,
            courtyard,
        });
        let cid = match board.place_component(refdes.clone(), fid, Placement::front(origin, frot)) {
            Ok(c) => c,
            Err(e) => {
                r.warn(Some(fp), format!("{refdes}: {e}"));
                return;
            }
        };
        let pads = board.component(cid).pads.clone();
        link_jumper_pads(fp, board, &pads);
        for (&pad, &m) in pads.iter().zip(&extras.masks) {
            board.set_pad_mask(pad, Some(m));
        }
        for (&pad, &t) in pads.iter().zip(&extras.thermals) {
            if t != PadThermal::default() {
                board.set_pad_thermal(pad, t);
            }
        }
        for (&pad, name) in pads.iter().zip(extras.nets) {
            if let Some(n) = name.and_then(|n| self.nets.id(board, &n)) {
                if let Err(e) = board.connect_pad(pad, n) {
                    r.warn(Some(fp), e.to_string());
                }
            }
        }
        pad_keepouts(r, fp, board, &refdes, &pads, &extras.strokes, &extras.clearances);
        // Rule areas inside footprints.
        for z in fp.children("zone") {
            r.zone(z, board, &self.layers, &mut self.nets, Some((origin, frot)));
        }
    }

    /// A footprint's reference, unique on the board (`R1#2` for a second `R1`).
    fn refdes(&mut self, fp: &List<'_>) -> String {
        let mut refdes = fp
            .children("property")
            .find(|p| p.atom(0).is_some_and(|a| a.text == "Reference"))
            .and_then(|p| p.atom(1))
            .or_else(|| {
                fp.children("fp_text")
                    .find(|t| t.atom(0).is_some_and(|a| a.text == "reference"))
                    .and_then(|t| t.atom(1))
            })
            .map_or_else(String::new, |a| a.text.to_owned());
        if refdes.is_empty() || refdes.contains('*') {
            refdes = "FP".to_owned();
        }
        let seen = self.refdes_seen.entry(refdes.clone()).or_insert(0);
        *seen += 1;
        if *seen > 1 {
            refdes = format!("{refdes}#{seen}");
        }
        refdes
    }

    /// A footprint's copper pads as pins (padstacks shared by shape); plain holes become
    /// keepouts.
    fn footprint_pads(
        &mut self,
        r: &mut Reader<'_>,
        fp: &List<'_>,
        board: &mut Board,
        refdes: &str,
        frot: i32,
        to_board: &dyn Fn(Point) -> Point,
    ) -> (Vec<FootprintPin>, PadExtras) {
        let local = |x: Coord, y: Coord| Point::new(x, -y);
        let mut pins = Vec::new();
        let mut extras = PadExtras::default();
        let fp_margin = r.len_child(fp, "solder_mask_margin");
        // Local clearance overrides (footprint, then pad): rings other copper keeps out of.
        let fp_clearance = r.local_clearance(fp);
        // Pad numbers with paste per side, paste-only aperture pads included.
        let mut pasted: std::collections::HashSet<(String, char)> = Default::default();
        for pad in fp.children("pad") {
            let Some(n) = pad.atom(0) else { continue };
            for l in pad.child("layers").map(|l| l.atoms().map(|a| a.text).collect::<Vec<_>>()).unwrap_or_default() {
                for side in ['F', 'B'] {
                    if l == format!("{side}.Paste") || l == "*.Paste" {
                        pasted.insert((n.text.to_owned(), side));
                    }
                }
            }
        }
        for pad in fp.children("pad") {
            let (Some(pname), Some(ptype), Some(pshape)) = (pad.atom(0), pad.atom(1), pad.atom(2)) else { continue };
            let Some((px, py, prot)) = r.at(pad) else { continue };
            let offset = local(px, py);
            let drill = pad.child("drill").and_then(|d| r.drill(d));
            if ptype.text == "np_thru_hole" {
                // A plain hole: keep copper away by the hole clearance.
                if let Some((dx, dy, _)) = drill {
                    let c = to_board(offset);
                    board.plain_holes.push(router_core::board::PlainHole {
                        refdes: refdes.to_owned(),
                        at: c,
                        drill: dx.max(dy),
                    });
                    let shape = Shape::circle(c, dx.max(dy) / 2 + self.hole_clearance);
                    let _ = board.add_keepout(Keepout {
                        name: Some(format!("{refdes} hole")),
                        shape,
                        layers: self.layers.all,
                        kind: KeepoutKind::All,
                        holes: Vec::new(),
                        net: None,
                    });
                }
                continue;
            }
            let names: Vec<&str> = pad.child("layers").map(|l| l.atoms().map(|a| a.text).collect()).unwrap_or_default();
            let layers = self.layers.set(&names);
            if layers.is_empty() {
                continue;
            }
            let Some(shape) = r.pad_shape(pad, pshape.text) else {
                r.warn(Some(pad), format!("{refdes} pad {}: unsupported shape `{}`", pname.text, pshape.text));
                continue;
            };
            // Stroked primitives of a custom pad (rings, lines, arcs): copper of the pad
            // kept as obstacles only its own net may cross (not part of its shape).
            if pshape.text == "custom" {
                let t = router_core::geom::Transform::new(to_board(offset), prot, false);
                for (pts, w) in r.pad_strokes(pad) {
                    extras.strokes.push((pins.len(), pts.into_iter().map(|q| t.apply(q)).collect(), w, layers));
                }
            }
            // Copper offset from the hole (`(drill … (offset x y))`).
            let shape = match drill.map(|d| d.2) {
                Some(o) if o != Point::ORIGIN => shape.translated(o),
                _ => shape,
            };
            let key = format!("{}|{:?}|{:?}|{:?}", pshape.text, shape, layers.iter().collect::<Vec<_>>(), drill);
            let ps = *self.padstacks.entry(key).or_insert_with(|| {
                let name = format!("kicad_pad_{}", board.padstacks().count());
                let mut p = Padstack {
                    name,
                    shapes: layers.iter().map(|l| (l, shape.clone())).collect(),
                    drill: drill.map(|d| d.0.min(d.1)),
                    allow_via_in_pad: false,
                    laser: None,
                    plane_clearance: None,
                };
                if p.shapes.is_empty() {
                    p.shapes.push((LayerId(0), shape.clone()));
                }
                board.add_padstack(p)
            });
            pins.push(FootprintPin { name: pname.text.to_owned(), padstack: ps, offset, rotation_mdeg: prot - frot });
            extras.nets.push(self.nets.name(pad));
            let per_layer: Vec<(String, Coord)> = pad
                .child("padstack")
                .into_iter()
                .flat_map(|ps| ps.children("layer"))
                .filter_map(|l| Some((l.atom(0)?.text.to_string(), r.len_child(l, "clearance").filter(|&c| c > 0)?)))
                .collect();
            extras.clearances.push((r.local_clearance(pad).or(fp_clearance).filter(|&c| c > 0), per_layer));
            extras.thermals.push(r.pad_thermal(pad, fp));
            let mask_layers: Vec<&str> =
                pad.child("layers").map(|l| l.atoms().map(|a| a.text).collect()).unwrap_or_default();
            let open = |side: &str| mask_layers.iter().any(|l| *l == format!("{side}.Mask") || *l == "*.Mask");
            extras.masks.push(PadMask {
                top: open("F"),
                bottom: open("B"),
                margin: r.len_child(pad, "solder_mask_margin").or(fp_margin).filter(|&m| m != 0),
                paste_top: pasted.contains(&(pname.text.to_owned(), 'F')),
                paste_bottom: pasted.contains(&(pname.text.to_owned(), 'B')),
            });
        }
        (pins, extras)
    }

    /// A footprint's graphics: copper ones become obstacles; returns the courtyard: the
    /// outline its graphics close (lines and arcs chained end to end), concave shapes kept;
    /// the bounding box only when they close nothing.
    fn footprint_graphics(
        &self,
        r: &mut Reader<'_>,
        fp: &List<'_>,
        board: &mut Board,
        refdes: &str,
        to_board: &dyn Fn(Point) -> Point,
    ) -> Option<Polygon> {
        let mut cy: Option<Rect> = None;
        let mut cy_open: Vec<Vec<Point>> = Vec::new();
        let mut cy_closed: Vec<Vec<Point>> = Vec::new();
        for g in fp.lists().filter(|g| g.head().starts_with("fp_")) {
            let on = g.child("layer").and_then(|l| l.atom(0)).map(|a| a.text);
            match on {
                Some("F.CrtYd") | Some("B.CrtYd") => {
                    let pts = r.graphic_points(g);
                    for &p in &pts {
                        cy = Some(cy.map_or(Rect::new(p, p), |c| c.union(&Rect::new(p, p))));
                    }
                    if matches!(g.head(), "fp_line" | "fp_arc") {
                        cy_open.push(pts);
                    } else {
                        cy_closed.push(pts);
                    }
                }
                Some(l) if l.ends_with(".Cu") => {
                    // Copper graphics of the footprint: obstacles.
                    if let Some(layer) = self.layers.of(l) {
                        let pts: Vec<Point> = r.graphic_points(g).into_iter().map(to_board).collect();
                        let w = g.child("stroke").and_then(|s| s.child("width")).or_else(|| g.child("width"));
                        let w = w.and_then(|w| w.atom(0)).and_then(|a| r.mm(a).ok()).unwrap_or(0);
                        add_copper_obstacle(board, layer, &pts, w, self.default_clearance, refdes);
                    }
                }
                _ => {}
            }
        }
        cy_closed.extend(close_loops(cy_open));
        let outline = cy_closed.into_iter().filter_map(Polygon::try_new).max_by_key(|p| p.signed_area2().abs());
        outline.or_else(|| cy.map(|c| Polygon::from_rect(&c)))
    }

    /// Interior cutouts (edge-clearance keepouts), board copper graphics and copper text
    /// (obstacles without a net).
    fn cutouts_and_graphics(&self, r: &mut Reader<'_>, root: &List<'_>, cutouts: Vec<Polygon>, board: &mut Board) {
        // Interior cutouts: keep copper the edge clearance away.
        for c in cutouts {
            let _ = board.add_keepout(Keepout {
                name: Some("board cutout".into()),
                shape: Shape { inflate: board.rules.edge_clearance, ..Shape::polygon(c) },
                layers: self.layers.all,
                kind: KeepoutKind::All,
                holes: Vec::new(),
                net: None,
            });
        }
        // Board-level copper graphics (no net): obstacles.
        for g in root.lists().filter(|g| g.head().starts_with("gr_") && g.head() != "gr_text") {
            let Some(l) = g.child("layer").and_then(|l| l.atom(0)).map(|a| a.text) else { continue };
            if let Some(layer) = l.ends_with(".Cu").then(|| self.layers.of(l)).flatten() {
                let pts = r.graphic_points(g);
                let w = g.child("stroke").and_then(|s| s.child("width")).or_else(|| g.child("width"));
                let w = w.and_then(|w| w.atom(0)).and_then(|a| r.mm(a).ok()).unwrap_or(0);
                add_copper_obstacle(board, layer, &pts, w, self.default_clearance, "board");
            }
        }
        // Text on a copper layer is copper without a net: nothing may be routed through it.
        // Its glyphs are not rendered; the box the text occupies is kept clear.
        for g in root.children("gr_text") {
            let Some(l) = g.child("layer").and_then(|l| l.atom(0)).map(|a| a.text) else { continue };
            let Some(layer) = l.ends_with(".Cu").then(|| self.layers.of(l)).flatten() else { continue };
            if let Some(corners) = r.text_box(g) {
                add_copper_obstacle(board, layer, &corners, 0, self.default_clearance, "text");
            }
        }
    }

    /// Existing tracks (segments and arcs) and vias; stripping removes the unlocked ones
    /// (and the locked ones with `strip_locked`), but they are still counted.
    fn routing(&mut self, r: &mut Reader<'_>, root: &List<'_>, opts: &KicadOptions, board: &mut Board) -> Routing {
        let mut out = Routing {
            original_tracks: 0,
            original_vias: 0,
            tracks_on: vec![0; self.layers.names.len()],
            strip_vias: Vec::new(),
        };
        let fixed = |l: &List<'_>| {
            let locked = l.atoms().any(|a| a.text == "locked")
                || l.child("locked").and_then(|x| x.atom(0)).is_some_and(|a| a.text == "yes");
            if locked { FixedState::UserFixed } else { FixedState::Unfixed }
        };
        for t in root.lists().filter(|t| t.head() == "segment" || t.head() == "arc") {
            out.original_tracks += 1;
            if let Some(l) = t.child("layer").and_then(|l| l.atom(0)).and_then(|a| self.layers.of(a.text)) {
                out.tracks_on[l.idx()] += 1;
            }
            // Stripping removes the unlocked routing only: locked copper is the design's.
            let f = fixed(t);
            if opts.strip_routing && (f == FixedState::Unfixed || opts.strip_locked) {
                continue;
            }
            let (Some(layer), Some(net)) =
                (t.child("layer").and_then(|l| l.atom(0)).and_then(|a| self.layers.of(a.text)), self.nets.of(board, t))
            else {
                continue;
            };
            let w = t.child("width").and_then(|w| w.atom(0)).and_then(|a| r.mm(a).ok()).unwrap_or(0);
            let pts = if t.head() == "arc" {
                match (r.point(t.child("start")), r.point(t.child("mid")), r.point(t.child("end"))) {
                    (Some(a), Some(m), Some(b)) => arc_points(a, m, b),
                    _ => continue,
                }
            } else {
                match (r.point(t.child("start")), r.point(t.child("end"))) {
                    (Some(a), Some(b)) => vec![a, b],
                    _ => continue,
                }
            };
            let arc = t.head() == "arc";
            for s in pts.windows(2).filter(|s| s[0] != s[1]) {
                match board.add_track(net, layer, s[0], s[1], w.max(1), f) {
                    Ok(id) if arc => {
                        board.arc_tracks.insert(id);
                    }
                    Ok(_) => {}
                    Err(e) => r.warn(Some(t), e.to_string()),
                }
            }
        }
        // Classes whose source vias ask for teardrops keep asking after a re-route.
        let mut teardrop_nets: Vec<NetId> = Vec::new();
        for v in root.children("via") {
            out.original_vias += 1;
            let enabled = v.child("teardrops").and_then(|t| t.child("enabled")).and_then(|e| e.atom(0));
            if enabled.is_some_and(|a| a.text == "yes")
                && let Some(n) = self.nets.of(board, v)
            {
                teardrop_nets.push(n);
            }
            if opts.strip_routing && (fixed(v) == FixedState::Unfixed || opts.strip_locked) {
                continue;
            }
            let (Some(at), Some(net)) = (r.point(v.child("at")), self.nets.of(board, v)) else {
                continue;
            };
            let d = v.child("size").and_then(|s| s.atom(0)).and_then(|a| r.mm(a).ok()).unwrap_or(0);
            let drill = v.child("drill").and_then(|s| s.atom(0)).and_then(|a| r.mm(a).ok()).unwrap_or(d / 2);
            let names: Vec<&str> = v.child("layers").map(|l| l.atoms().map(|a| a.text).collect()).unwrap_or_default();
            let span: Vec<LayerId> = self.layers.set(&names).iter().collect();
            let (Some(&lo), Some(&hi)) = (span.first(), span.last()) else { continue };
            // KiCad says how the hole is made: `(via micro …)` is laser drilled, `(via blind …)`
            // and KiCad 10's `(via buried …)` mechanical; a plain via is a through via.
            let laser = v.atoms().find_map(|a| match a.text {
                "micro" => Some(true),
                "blind" | "buried" => Some(false),
                _ => None,
            });
            let key = format!("via|{d}|{drill}|{}|{}|{laser:?}", lo.0, hi.0);
            let ps = *self.padstacks.entry(key).or_insert_with(|| {
                let mut p = Padstack::through(
                    via_name(d, drill, lo.idx(), hi.idx()),
                    LayerSet::span(lo, hi),
                    Shape::circle(Point::ORIGIN, d / 2),
                    drill,
                );
                p.laser = laser;
                board.add_padstack(p)
            });
            match board.add_via(net, at, ps, None, fixed(v)) {
                Ok(id) => {
                    if yes_no(v.child("remove_unused_layers")) == Some(true) {
                        out.strip_vias.push(id);
                    }
                    let (tented_top, tented_bottom) = tenting(v.child("tenting")).unwrap_or_default();
                    let finish = ViaFinish {
                        filled: yes_no(v.child("filling")),
                        capped: yes_no(v.child("capping")),
                        tented_top,
                        tented_bottom,
                    };
                    if finish != ViaFinish::default() {
                        board.set_via_finish(id, finish);
                    }
                }
                Err(e) => r.warn(Some(v), e.to_string()),
            }
        }
        for n in teardrop_nets {
            let c = board.net(n).class;
            let class = board.rules.class_mut(c);
            class.teardrops = class.teardrops.or(Some(true));
        }
        let legacy = root.child("general").and_then(|g| g.child("legacy_teardrops")).and_then(|l| l.atom(0));
        if legacy.is_some_and(|a| a.text == "yes") {
            r.warn(
                None,
                "legacy_teardrops yes: KiCad keeps the old teardrops on refill instead of rebuilding them for new routes",
            );
        }
        out
    }
}

/// Keepouts from a footprint's pads, once their nets are known: the stroked copper of
/// custom pads, and a ring around each pad whose clearance override exceeds its class's
/// (only the pad's own net may enter either).
fn pad_keepouts(
    r: &mut Reader<'_>,
    fp: &List<'_>,
    board: &mut Board,
    refdes: &str,
    pads: &[router_core::ids::PadId],
    strokes: &[(usize, Vec<Point>, Coord, LayerSet)],
    clearances: &[PadClearance],
) {
    for (k, pts, w, layers) in strokes {
        let p = board.pad(pads[*k]).clone();
        for l in layers.iter() {
            let cl = board.rules.class(board.class_of(p.net)).rule(l).clearance;
            for seg in pts.windows(2) {
                let _ = board.add_keepout(Keepout {
                    name: Some(format!("{refdes}-{} copper", p.pin)),
                    shape: Shape { inflate: (*w / 2).max(1) + cl, ..Shape::track(seg[0], seg[1], 0) },
                    layers: LayerSet::single(l),
                    kind: KeepoutKind::All,
                    holes: Vec::new(),
                    net: p.net,
                });
            }
        }
    }
    // A pad clearance above its class's becomes a ring only its own net may enter.
    for (&pad, (cl, per_layer)) in pads.iter().zip(clearances) {
        let p = board.pad(pad).clone();
        let st = board.stackup();
        let (top, bottom) = (st.top(), st.bottom());
        let names: Vec<String> = p.shapes.iter().map(|(l, _)| st.layer(*l).name.clone()).collect();
        for ((layer, shape), name) in p.shapes.iter().zip(&names) {
            // A padstack layer entry wins on its layer (`Inner`: every inner layer).
            let inner = *layer != top && *layer != bottom;
            let own = per_layer.iter().find(|(n, _)| n == name || (inner && n == "Inner")).map(|&(_, c)| c);
            let Some(cl) = own.or(*cl) else { continue };
            if cl <= board.rules.class(board.class_of(p.net)).rule(*layer).clearance {
                continue;
            }
            let k = Keepout {
                name: Some(format!("pad clearance: {refdes}-{}", p.pin)),
                shape: Shape { core: shape.core.clone(), inflate: shape.inflate + cl },
                layers: LayerSet::single(*layer),
                kind: KeepoutKind::All,
                holes: Vec::new(),
                net: p.net,
            };
            if let Err(e) = board.add_keepout(k) {
                r.warn(Some(fp), format!("{refdes}-{}: pad clearance: {e}", p.pin));
            }
        }
    }
}

/// Pads connected inside the part: explicit jumper groups, or duplicate numbers.
fn link_jumper_pads(fp: &List<'_>, board: &mut Board, pads: &[router_core::ids::PadId]) {
    let pin_names: Vec<String> = pads.iter().map(|&p| board.pad(p).pin.clone()).collect();
    let mut groups: Vec<Vec<String>> = fp
        .child("jumper_pad_groups")
        .map(|g| {
            g.lists().map(|l| l.items.iter().filter_map(|n| n.as_atom()).map(|a| a.text.to_owned()).collect()).collect()
        })
        .unwrap_or_default();
    if fp.child("duplicate_pad_numbers_are_jumpers").and_then(|d| d.atom(0)).is_some_and(|a| a.text == "yes") {
        let mut names = pin_names.clone();
        names.sort();
        names.dedup();
        groups.extend(names.into_iter().map(|n| vec![n]));
    }
    for g in &groups {
        let members: Vec<_> = pads.iter().zip(&pin_names).filter(|(_, n)| g.contains(n)).map(|(&p, _)| p).collect();
        for w in members.windows(2) {
            board.link_pads(w[0], w[1]);
        }
    }
}

/// File version of KiCad 8, the first with per-item `(teardrops …)` settings.
const KICAD_TEARDROPS: u32 = 20240108;
/// KiCad's default teardrop settings, enabled (`teardrop_parameters.h`).
const TEARDROPS: &str = "\n\t\t(teardrops\n\t\t\t(best_length_ratio 0.5)\n\t\t\t(max_length 1)\n\t\t\t(best_width_ratio 1)\n\t\t\t(max_width 2)\n\t\t\t(curved_edges no)\n\t\t\t(filter_ratio 0.9)\n\t\t\t(enabled yes)\n\t\t\t(allow_two_segments yes)\n\t\t\t(prefer_zone_connections yes)\n\t\t)";
/// File version of KiCad 10, the first with the `buried` via keyword.
const KICAD10: u32 = 20250926;
/// File version of KiCad 9, the first with per-via fill, capping and `(key yes)` flags.
const KICAD9: u32 = 20241229;

/// `(key yes)` / `(key no)`.
fn yes_no(node: Option<&List<'_>>) -> Option<bool> {
    match node?.atom(0)?.text {
        "yes" => Some(true),
        "no" => Some(false),
        _ => None,
    }
}

/// `(tenting (front yes) (back no))` (KiCad 9) or `(tenting front back)` (KiCad 8: the
/// sides listed are tented, the others bare) as (top, bottom).
fn tenting(node: Option<&List<'_>>) -> Option<(Option<bool>, Option<bool>)> {
    let node = node?;
    let atoms: Vec<&str> = node.atoms().map(|a| a.text).collect();
    if node.child("front").is_some() || node.child("back").is_some() {
        return Some((yes_no(node.child("front")), yes_no(node.child("back"))));
    }
    Some((Some(atoms.contains(&"front")), Some(atoms.contains(&"back"))))
}

/// KiCad-style via padstack name (`Via[0-3]_400:200_um`), so a `.ses` round-trips.
fn via_name(d: Coord, drill: Coord, lo: usize, hi: usize) -> String {
    format!("Via[{lo}-{hi}]_{}:{}_um", d / UM, drill / UM)
}

/// Copper graphics (polyline or polygon points) as a keepout inflated by the clearance.
fn add_copper_obstacle(board: &mut Board, layer: LayerId, pts: &[Point], width: Coord, clearance: Coord, owner: &str) {
    let shape = match pts.len() {
        0 => return,
        1 => Shape::circle(pts[0], width / 2),
        2 => Shape::track(pts[0], pts[1], width.max(1)),
        _ => match Polygon::try_new(pts.to_vec()).or_else(|| Polygon::try_new(convex_hull(pts))) {
            Some(p) => Shape { inflate: width / 2, ..Shape::polygon(p) },
            None => return,
        },
    };
    let _ = board.add_keepout(Keepout {
        name: Some(format!("{owner} copper")),
        shape: Shape { inflate: shape.inflate + clearance, ..shape },
        layers: LayerSet::single(layer),
        kind: KeepoutKind::All,
        holes: Vec::new(),
        net: None,
    });
}

/// Chains open polylines whose ends meet (within 1 µm) into closed loops; pieces that
/// close nothing are dropped.
fn close_loops(mut open: Vec<Vec<Point>>) -> Vec<Vec<Point>> {
    const TOL: i128 = 1_000;
    let near = |a: Point, b: Point| (a - b).norm2() <= TOL * TOL;
    open.retain(|p| p.len() >= 2);
    let mut loops = Vec::new();
    while let Some(mut cur) = open.pop() {
        loop {
            let (first, last) = (cur[0], *cur.last().expect("non-empty"));
            if cur.len() > 2 && near(first, last) {
                loops.push(cur);
                break;
            }
            let Some(k) = open.iter().position(|p| near(p[0], last) || near(*p.last().expect("non-empty"), last))
            else {
                break;
            };
            let mut next = open.swap_remove(k);
            if !near(next[0], last) {
                next.reverse();
            }
            cur.extend(next.into_iter().skip(1));
        }
    }
    loops
}

/// `true` for a stroked custom-pad primitive: a line or arc, or a circle / polygon /
/// rectangle drawn without fill.
fn is_stroke(g: &List<'_>) -> bool {
    let unfilled = g.child("fill").and_then(|f| f.atom(0)).is_some_and(|a| matches!(a.text, "no" | "none"));
    matches!(g.head(), "gr_line" | "gr_arc") || (unfilled && matches!(g.head(), "gr_circle" | "gr_poly" | "gr_rect"))
}

/// Rules and per-class via sizes from the project JSON.
fn rules_from_project(
    pro: Option<&serde_json::Value>,
    warnings: &mut Vec<Diagnostic>,
) -> (Rules, Vec<(String, Coord, Coord)>) {
    let nm = |v: Option<&serde_json::Value>| v.and_then(|x| x.as_f64()).map(|mm| (mm * MM as f64).round() as Coord);
    let classes =
        pro.and_then(|p| p.pointer("/net_settings/classes")).and_then(|c| c.as_array()).cloned().unwrap_or_default();
    let mk = |c: &serde_json::Value| -> (NetClass, Coord, Coord) {
        let name = c.get("name").and_then(|n| n.as_str()).unwrap_or("Default").to_owned();
        let width = nm(c.get("track_width")).unwrap_or(200 * UM);
        let clearance = nm(c.get("clearance")).unwrap_or(200 * UM);
        let rule = match nm(c.get("diff_pair_gap")) {
            Some(gap) => LayerRule::diff(width, gap, clearance),
            None => LayerRule::new(width, clearance),
        };
        let via_d = nm(c.get("via_diameter")).unwrap_or(600 * UM);
        let via_drill = nm(c.get("via_drill")).unwrap_or(300 * UM);
        (NetClass::new(name, rule), via_d, via_drill)
    };
    let default = classes
        .iter()
        .find(|c| c.get("name").and_then(|n| n.as_str()) == Some("Default"))
        .map(mk)
        .unwrap_or_else(|| (NetClass::new("Default", LayerRule::new(200 * UM, 200 * UM)), 600 * UM, 300 * UM));
    let mut out = vec![(default.0.name.clone(), default.1, default.2)];
    let mut rules = Rules::new(default.0);
    // KiCad class widths are what new tracks get, not minimums.
    rules.class_width_is_minimum = false;
    for c in &classes {
        if c.get("name").and_then(|n| n.as_str()) == Some("Default") {
            continue;
        }
        let (class, d, drill) = mk(c);
        out.push((class.name.clone(), d, drill));
        rules.add_class(class);
    }
    if let Some(r) = pro.and_then(|p| p.pointer("/board/design_settings/rules")) {
        let lim = &mut rules.limits;
        if let Some(v) = nm(r.get("min_track_width")).filter(|&v| v > 0) {
            lim.min_trace_width = v;
        }
        if let Some(v) = nm(r.get("min_clearance")).filter(|&v| v > 0) {
            lim.min_clearance = v;
        }
        if let Some(v) = nm(r.get("min_through_hole_diameter")).filter(|&v| v > 0) {
            lim.min_via_drill = v;
        }
        if let Some(v) = nm(r.get("min_via_diameter")).filter(|&v| v > 0) {
            lim.min_via_pad = v;
        }
        if let Some(v) = nm(r.get("min_microvia_drill")).filter(|&v| v > 0) {
            lim.min_microvia_drill = v;
        }
        if let Some(v) = nm(r.get("min_microvia_diameter")).filter(|&v| v > 0) {
            lim.min_microvia_pad = v;
        }
        if let Some(v) = nm(r.get("min_hole_to_hole")).filter(|&v| v > 0) {
            lim.min_hole_to_hole = v;
        }
        if let Some(v) = nm(r.get("min_hole_clearance")).filter(|&v| v > 0) {
            lim.min_hole_clearance = v;
        }
        if let Some(v) = nm(r.get("min_via_annular_width")).filter(|&v| v > 0) {
            lim.min_annular_ring = v;
        }
        if let Some(v) = nm(r.get("min_copper_edge_clearance")).filter(|&v| v > 0) {
            rules.edge_clearance = v;
        }
    } else if pro.is_some() {
        warnings.push(Diagnostic { loc: None, message: "project file has no design rules: defaults kept".into() });
    }
    (rules, out)
}

/// Net classes from explicit assignments, then patterns (first match wins).
fn assign_classes(board: &mut Board, pro: Option<&serde_json::Value>) {
    let Some(ns) = pro.and_then(|p| p.get("net_settings")) else { return };
    let patterns: Vec<(String, String)> = ns
        .get("netclass_patterns")
        .and_then(|p| p.as_array())
        .map(|a| {
            a.iter()
                .filter_map(|p| Some((p.get("pattern")?.as_str()?.to_owned(), p.get("netclass")?.as_str()?.to_owned())))
                .collect()
        })
        .unwrap_or_default();
    let explicit: HashMap<String, String> = ns
        .get("netclass_assignments")
        .and_then(|a| a.as_object())
        .map(|o| {
            o.iter()
                .filter_map(|(k, v)| {
                    let c =
                        v.as_str().map(str::to_owned).or_else(|| v.as_array()?.first()?.as_str().map(str::to_owned))?;
                    Some((k.clone(), c))
                })
                .collect()
        })
        .unwrap_or_default();
    let nets: Vec<(NetId, String)> = board.nets().map(|(id, n)| (id, n.name.clone())).collect();
    for (id, name) in nets {
        let class = explicit
            .get(&name)
            .cloned()
            .or_else(|| patterns.iter().find(|(p, _)| glob_match(p, &name)).map(|(_, c)| c.clone()));
        if let Some(cid) = class.and_then(|c| board.rules.class_by_name(&c)) {
            board.set_net_class(id, cid);
        }
    }
}

struct Reader<'s> {
    lines: &'s LineIndex<'s>,
    warnings: Vec<Diagnostic>,
}

impl Reader<'_> {
    /// `(setup …)`: IPC-4761 via protection defaults (KiCad 9: fill, capping, tenting) and
    /// the solder mask's expansion and minimum web (a web of 0 means none set).
    fn setup(&self, setup: &List<'_>, board: &mut Board) {
        if let Some(f) = yes_no(setup.child("filling")) {
            board.rules.limits.vias_filled = f;
        }
        if let Some(c) = yes_no(setup.child("capping")) {
            board.rules.limits.vias_capped = c;
        }
        if let Some((top, bottom)) = tenting(setup.child("tenting")) {
            board.rules.limits.vias_open_top = top == Some(false);
            board.rules.limits.vias_open_bottom = bottom == Some(false);
        }
        if let Some(v) = setup.child("pad_to_mask_clearance").and_then(|c| c.atom(0)).and_then(|a| self.mm(a).ok()) {
            board.rules.limits.mask_expansion = v;
        }
        if let Some(v) = setup.child("solder_mask_min_width").and_then(|c| c.atom(0)).and_then(|a| self.mm(a).ok()) {
            if v > 0 {
                board.rules.limits.min_mask_web = v;
            }
        }
    }

    fn loc_of(&self, l: &List<'_>) -> Loc {
        let (line, col) = self.lines.line_col(l.span.start);
        Loc { line, col }
    }

    fn warn(&mut self, at: Option<&List<'_>>, message: impl Into<String>) {
        let loc = at.map(|l| self.loc_of(l));
        self.warnings.push(Diagnostic { loc, message: message.into() });
    }

    fn mm(&self, a: &Atom<'_>) -> Result<Coord, DsnError> {
        parse_scaled(a.text, MM, 1).ok_or_else(|| {
            let (line, col) = self.lines.line_col(a.span.start);
            DsnError::invalid(Loc { line, col }, format!("bad number `{}`", a.text))
        })
    }

    /// A length child `(name v)` of `l`, in nm.
    fn len_child(&self, l: &List<'_>, name: &str) -> Option<Coord> {
        l.child(name).and_then(|c| c.atom(0)).and_then(|a| self.mm(a).ok())
    }

    /// The stroked primitives of a custom pad (lines, arcs, unfilled circles and
    /// polygons), as polylines in the pad's frame with their stroke width; closed shapes
    /// repeat their first point.
    fn pad_strokes(&self, pad: &List<'_>) -> Vec<(Vec<Point>, Coord)> {
        let Some(prims) = pad.child("primitives") else { return Vec::new() };
        prims
            .lists()
            .filter(|g| is_stroke(g))
            .filter_map(|g| {
                let w = g.child("width").and_then(|w| w.atom(0)).and_then(|a| self.mm(a).ok()).unwrap_or(0);
                let mut pts = self.graphic_points(g);
                if matches!(g.head(), "gr_circle" | "gr_poly" | "gr_rect") && pts.len() > 2 {
                    pts.push(pts[0]);
                }
                (pts.len() >= 2 && w > 0).then_some((pts, w))
            })
            .collect()
    }

    /// A footprint's or pad's local clearance override (`clearance`, older `local_clearance`).
    fn local_clearance(&self, l: &List<'_>) -> Option<Coord> {
        self.len_child(l, "clearance").or_else(|| self.len_child(l, "local_clearance"))
    }

    /// A zone's thermal-relief settings: `(connect_pads [yes|no|thru_hole_only] …)` and
    /// the fill's `thermal_gap` / `thermal_bridge_width` (KiCad's 0.5 mm defaults).
    fn zone_thermal(&self, z: &List<'_>) -> ThermalRelief {
        let connection = match z.child("connect_pads").and_then(|c| c.atom(0)).map(|a| a.text) {
            Some("yes") => ZoneConnection::Solid,
            Some("no") => ZoneConnection::None,
            Some("thru_hole_only") => ZoneConnection::ThroughHoleThermal,
            _ => ZoneConnection::Thermal,
        };
        let fill = z.child("fill");
        let get = |name: &str| fill.and_then(|f| self.len_child(f, name));
        ThermalRelief {
            connection,
            spoke_width: get("thermal_bridge_width").unwrap_or(MM / 2),
            gap: get("thermal_gap").unwrap_or(MM / 2),
        }
    }

    /// A pad's own thermal settings (`zone_connect`, `thermal_bridge_width` or KiCad 6's
    /// `thermal_width`), falling back to its footprint's `zone_connect`.
    fn pad_thermal(&self, pad: &List<'_>, fp: &List<'_>) -> PadThermal {
        let connect = |l: &List<'_>| match l.child("zone_connect").and_then(|c| c.atom(0)).map(|a| a.text) {
            Some("0") => Some(ZoneConnection::None),
            Some("1") => Some(ZoneConnection::Thermal),
            Some("2") => Some(ZoneConnection::Solid),
            Some("3") => Some(ZoneConnection::ThroughHoleThermal),
            _ => None,
        };
        PadThermal {
            connection: connect(pad).or_else(|| connect(fp)),
            spoke_width: self
                .len_child(pad, "thermal_bridge_width")
                .or_else(|| self.len_child(pad, "thermal_width"))
                .filter(|&w| w > 0),
        }
    }

    /// `(at x y [angle])` → (x, y in KiCad's frame, angle in millidegrees).
    fn at(&self, l: &List<'_>) -> Option<(Coord, Coord, i32)> {
        let at = l.child("at")?;
        let x = self.mm(at.atom(0)?).ok()?;
        let y = self.mm(at.atom(1)?).ok()?;
        let rot = at.atom(2).and_then(|a| parse_scaled(a.text, 1000, 1)).unwrap_or(0) as i32;
        Some((x, y, rot))
    }

    /// A `(xy x y)`-like child (`start`, `end`, `mid`, `at`, `center`) as a board point.
    fn point(&self, l: Option<&List<'_>>) -> Option<Point> {
        let l = l?;
        Some(Point::new(self.mm(l.atom(0)?).ok()?, -self.mm(l.atom(1)?).ok()?))
    }

    /// `(drill [oval] d1 [d2] [(offset x y)])` → (x size, y size, copper offset).
    fn drill(&self, d: &List<'_>) -> Option<(Coord, Coord, Point)> {
        let nums: Vec<Coord> = d.atoms().filter(|a| a.text != "oval").filter_map(|a| self.mm(a).ok()).collect();
        let dx = *nums.first()?;
        let dy = nums.get(1).copied().unwrap_or(dx);
        let off = d.child("offset").and_then(|o| self.point(Some(o))).unwrap_or(Point::ORIGIN);
        Some((dx, dy, off))
    }

    /// Pad copper in the pad's own frame (centred, unrotated).
    fn pad_shape(&mut self, pad: &List<'_>, kind: &str) -> Option<Shape> {
        let size = pad.child("size")?;
        let (w, h) = (self.mm(size.atom(0)?).ok()?, self.mm(size.atom(1)?).ok()?);
        let rect = Rect::new(Point::new(-w / 2, -h / 2), Point::new(w / 2, h / 2));
        Some(match kind {
            "circle" => Shape::circle(Point::ORIGIN, w / 2),
            "rect" => Shape::rect(rect),
            "oval" => {
                if w >= h {
                    Shape::oval(Point::new(-(w - h) / 2, 0), Point::new((w - h) / 2, 0), h)
                } else {
                    Shape::oval(Point::new(0, -(h - w) / 2), Point::new(0, (h - w) / 2), w)
                }
            }
            "roundrect" => {
                let ratio = pad
                    .child("roundrect_rratio")
                    .and_then(|r| r.atom(0))
                    .and_then(|a| parse_scaled(a.text, 1_000_000, 1))
                    .unwrap_or(250_000);
                let radius = (w.min(h) as i128 * ratio as i128 / 1_000_000) as Coord;
                Shape::rounded_rect(rect, radius)
            }
            "trapezoid" => {
                let delta = pad.child("rect_delta");
                let (dx, dy) = match delta {
                    Some(d) => (
                        d.atom(0).and_then(|a| self.mm(a).ok()).unwrap_or(0),
                        d.atom(1).and_then(|a| self.mm(a).ok()).unwrap_or(0),
                    ),
                    None => (0, 0),
                };
                let (hw, hh) = (w / 2, h / 2);
                // KiCad: dy widens the left/right edges, dx the top/bottom ones.
                let pts = vec![
                    Point::new(-hw - dy / 2, -hh + dx / 2),
                    Point::new(hw + dy / 2, -hh - dx / 2),
                    Point::new(hw - dy / 2, hh + dx / 2),
                    Point::new(-hw + dy / 2, hh - dx / 2),
                ];
                Polygon::try_new(pts).map_or(Shape::rect(rect), Shape::polygon)
            }
            "custom" => {
                let mut pts: Vec<Point> = Vec::new();
                let anchor =
                    pad.child("options").and_then(|o| o.child("anchor")).and_then(|a| a.atom(0)).map(|a| a.text);
                match anchor {
                    Some("circle") => pts.extend((0..16).map(|k| {
                        let t = k as f64 * std::f64::consts::TAU / 16.0;
                        Point::new((w as f64 / 2.0 * t.cos()) as Coord, (w as f64 / 2.0 * t.sin()) as Coord)
                    })),
                    _ => pts.extend([
                        rect.min,
                        Point::new(rect.max.x, rect.min.y),
                        rect.max,
                        Point::new(rect.min.x, rect.max.y),
                    ]),
                }
                let mut grow = 0;
                // One filled polygon holding the whole anchor is the pad's exact shape,
                // concave or not (the interlocking halves of a solder jumper: their
                // convex hulls overlap, which read as a short between its two nets).
                let prims: Vec<&List<'_>> = pad.child("primitives").map(|p| p.lists().collect()).unwrap_or_default();
                if let [g] = prims[..] {
                    let w = g.child("width").and_then(|w| w.atom(0)).and_then(|a| self.mm(a).ok()).unwrap_or(0);
                    let exact = (g.head() == "gr_poly").then(|| Polygon::try_new(self.graphic_points(g))).flatten();
                    if let Some(poly) = exact.filter(|p| pts.iter().all(|&a| p.contains(a))) {
                        return Some(Shape { inflate: w / 2, ..Shape::polygon(poly) });
                    }
                }
                let mut filled = 0;
                if let Some(prims) = pad.child("primitives") {
                    // Stroked primitives are not part of the shape (see `pad_strokes`).
                    for g in prims.lists().filter(|g| !is_stroke(g)) {
                        pts.extend(self.graphic_points(g));
                        let w = g.child("width").and_then(|w| w.atom(0)).and_then(|a| self.mm(a).ok()).unwrap_or(0);
                        grow = grow.max(w / 2);
                        filled += 1;
                    }
                }
                if filled == 0 {
                    // The anchor alone: exact.
                    return Some(Polygon::try_new(pts).map_or(Shape::rect(rect), Shape::polygon));
                }
                self.warn(Some(pad), "custom pad approximated by the convex hull of its primitives");
                let hull = convex_hull(&pts);
                Polygon::try_new(hull).map_or(Shape::rect(rect), |p| Shape { inflate: grow, ..Shape::polygon(p) })
            }
            _ => return None,
        })
    }

    /// Points of a graphic item (`*_line`, `*_rect`, `*_poly`, `*_circle`, `*_arc`), in the
    /// item's own frame (board frame for `gr_*`, footprint frame for `fp_*`, `y` negated).
    fn graphic_points(&self, g: &List<'_>) -> Vec<Point> {
        let kind = g.head().trim_start_matches("gr_").trim_start_matches("fp_");
        match kind {
            "line" => [self.point(g.child("start")), self.point(g.child("end"))].into_iter().flatten().collect(),
            "rect" => match (self.point(g.child("start")), self.point(g.child("end"))) {
                (Some(a), Some(b)) => vec![a, Point::new(b.x, a.y), b, Point::new(a.x, b.y)],
                _ => Vec::new(),
            },
            "circle" => match (self.point(g.child("center")), self.point(g.child("end"))) {
                (Some(c), Some(e)) => circle_points(c, (e - c).length()),
                _ => Vec::new(),
            },
            "arc" => match (self.point(g.child("start")), self.point(g.child("mid")), self.point(g.child("end"))) {
                (Some(a), Some(m), Some(b)) => arc_points(a, m, b),
                _ => Vec::new(),
            },
            "poly" => g.child("pts").map(|p| self.pts(p)).unwrap_or_default(),
            _ => Vec::new(),
        }
    }

    /// The box a `(gr_text "…" (at x y [angle]) (effects (font (size h w) (thickness t))
    /// (justify …)))` occupies, as four board points. Generous rather than exact: one
    /// glyph is taken as wide as the font's width and a line as 1.6 times its height.
    fn text_box(&self, g: &List<'_>) -> Option<Vec<Point>> {
        let text = g.atom(0)?.text;
        let (x, y, rot) = self.at(g)?;
        let effects = g.child("effects");
        let font = effects.and_then(|e| e.child("font"));
        let size = font.and_then(|f| f.child("size"));
        let h = size.and_then(|s| s.atom(0)).and_then(|a| self.mm(a).ok()).unwrap_or(MM);
        let w = size.and_then(|s| s.atom(1)).and_then(|a| self.mm(a).ok()).unwrap_or(h);
        let t = font.and_then(|f| f.child("thickness")).and_then(|t| t.atom(0)).and_then(|a| self.mm(a).ok());
        let t = t.unwrap_or(h / 8);
        // Lines are separated by an escaped newline, kept as written by the tokenizer.
        let lines: Vec<&str> = text.split("\\n").collect();
        let chars = lines.iter().map(|l| l.chars().count()).max().unwrap_or(0) as Coord;
        if chars == 0 {
            return None;
        }
        let (bw, bh) = (chars * w + t, lines.len() as Coord * h * 8 / 5 + t);
        let just: Vec<&str> =
            effects.and_then(|e| e.child("justify")).map(|j| j.atoms().map(|a| a.text).collect()).unwrap_or_default();
        let mirror = just.contains(&"mirror");
        // Local frame: x along the text, y down the page; the anchor is at the origin.
        let (x0, x1) = match (just.contains(&"left"), just.contains(&"right")) {
            (true, _) => (0, bw),
            (_, true) => (-bw, 0),
            _ => (-bw / 2, bw / 2),
        };
        let (x0, x1) = if mirror { (-x1, -x0) } else { (x0, x1) };
        let (y0, y1) = match (just.contains(&"top"), just.contains(&"bottom")) {
            (true, _) => (0, bh),
            (_, true) => (-bh, 0),
            _ => (-bh / 2, bh / 2),
        };
        let a = (rot as f64 / 1000.0).to_radians();
        let (s, c) = a.sin_cos();
        let corner = |lx: Coord, ly: Coord| {
            // KiCad angles turn anticlockwise on screen, where y points down.
            let (lx, ly) = (lx as f64, ly as f64);
            let (px, py) = (lx * c + ly * s, -lx * s + ly * c);
            Point::new(x + px.round() as Coord, -(y + py.round() as Coord))
        };
        Some(vec![corner(x0, y0), corner(x1, y0), corner(x1, y1), corner(x0, y1)])
    }

    /// The cut-outs of a zone or rule area (its polygons after the first). One that is not
    /// a simple polygon is left out with a warning: the area is then solid there.
    fn holes(&mut self, z: &List<'_>, rings: &[Vec<Point>], what: &str) -> Vec<Polygon> {
        let mut out = Vec::new();
        for ring in rings {
            match Polygon::try_new(ring.clone()) {
                Some(p) => out.push(p),
                None => self.warn(Some(z), format!("{what} cut-out is not a simple polygon: ignored")),
            }
        }
        out
    }

    /// `(pts (xy …) (arc (start …) (mid …) (end …)) …)`.
    fn pts(&self, pts: &List<'_>) -> Vec<Point> {
        let mut out = Vec::new();
        for item in pts.lists() {
            match item.head() {
                "xy" => out.extend(self.point(Some(item))),
                "arc" => {
                    if let (Some(a), Some(m), Some(b)) =
                        (self.point(item.child("start")), self.point(item.child("mid")), self.point(item.child("end")))
                    {
                        out.extend(arc_points(a, m, b));
                    }
                }
                _ => {}
            }
        }
        out.dedup();
        out
    }

    fn read_stackup(&mut self, root: &List<'_>, stackup: &mut Stackup, copper: &[String]) {
        if let Some(t) = root.child("general").and_then(|g| g.child("thickness")).and_then(|t| t.atom(0)) {
            if let Ok(v) = self.mm(t) {
                stackup.set_board_thickness(Some(v));
            }
        }
        let Some(su) = root.child("setup").and_then(|s| s.child("stackup")) else { return };
        // One dielectric between two copper layers: thickness (nm) and Σ εr·t over the plies
        // whose εr is known (with their thickness), so εr is thickness-weighted.
        #[derive(Clone, Copy, Default)]
        struct Gap {
            t: Coord,
            er_t: f64,
            t_er: f64,
            df_t: f64,
            t_df: f64,
        }
        impl Gap {
            fn er(self) -> Option<f64> {
                (self.t_er > 0.0).then(|| self.er_t / self.t_er)
            }
            fn df(self) -> Option<f64> {
                (self.t_df > 0.0).then(|| self.df_t / self.t_df)
            }
            fn add(&mut self, o: Gap) {
                self.t += o.t;
                self.er_t += o.er_t;
                self.t_er += o.t_er;
                self.df_t += o.df_t;
                self.t_df += o.t_df;
            }
        }
        // Copper layers in stackup order with their own thickness, and the gap below each.
        let n = copper.len();
        let mut cu_t: Vec<Coord> = vec![0; n];
        let mut gap_below: Vec<Gap> = vec![Gap::default(); n];
        let mut current: Option<usize> = None;
        let mut all = Gap::default();
        for l in su.children("layer") {
            let Some(name) = l.atom(0).map(|a| a.text) else { continue };
            let ty = l.child("type").and_then(|t| t.atom(0)).map_or("", |a| a.text);
            if let Some(i) = copper.iter().position(|c| c == name) {
                cu_t[i] = l.child("thickness").and_then(|t| t.atom(0)).and_then(|a| self.mm(a).ok()).unwrap_or(0);
                current = Some(i);
            } else if ty.contains("Solder Mask") {
                let t = l.child("thickness").and_then(|t| t.atom(0)).and_then(|a| self.mm(a).ok()).unwrap_or(0);
                let er = l.child("epsilon_r").and_then(|e| e.atom(0)).and_then(|a| a.text.parse::<f64>().ok());
                let mask = (t > 0).then(|| SolderMask { thickness: t, er: er.filter(|e| *e >= 1.0).unwrap_or(3.5) });
                if name.starts_with("B.") {
                    stackup.solder_mask_bottom = mask;
                } else {
                    stackup.solder_mask_top = mask;
                }
            } else if ty.contains("core") || ty.contains("prepreg") || ty.contains("dielectric") {
                // A multi-ply dielectric is one layer whose plies are separated by the atom
                // `addsublayer`, each with its own `(thickness …)` / `(epsilon_r …)`.
                let mut plies: Vec<(Coord, Option<f64>, Option<f64>)> = vec![(0, None, None)];
                for node in l.args() {
                    match node {
                        sexpr::Node::Atom(a) if a.text == "addsublayer" => plies.push((0, None, None)),
                        sexpr::Node::List(c) if c.head() == "thickness" => {
                            if let Some(t) = c.atom(0).and_then(|a| self.mm(a).ok()) {
                                plies.last_mut().expect("one ply").0 = t;
                            }
                        }
                        sexpr::Node::List(c) if c.head() == "epsilon_r" => {
                            plies.last_mut().expect("one ply").1 = c.atom(0).and_then(|a| a.text.parse::<f64>().ok());
                        }
                        sexpr::Node::List(c) if c.head() == "loss_tangent" => {
                            plies.last_mut().expect("one ply").2 = c.atom(0).and_then(|a| a.text.parse::<f64>().ok());
                        }
                        _ => {}
                    }
                }
                let mut g = Gap::default();
                for (t, er, df) in plies {
                    g.t += t;
                    if let Some(er) = er.filter(|e| e.is_finite() && *e >= 1.0) {
                        g.er_t += er * t as f64;
                        g.t_er += t as f64;
                    }
                    // KiCad writes 0 for "not set".
                    if let Some(df) = df.filter(|d| d.is_finite() && *d > 0.0 && *d < 1.0) {
                        g.df_t += df * t as f64;
                        g.t_df += t as f64;
                    }
                }
                all.add(g);
                if let Some(i) = current {
                    gap_below[i].add(g);
                }
            }
        }
        // Copper centre to the next copper centre: half of each copper plus the dielectric.
        for i in 0..n {
            let g = gap_below[i];
            let layer = stackup.layer_mut(LayerId(i as u8));
            if cu_t[i] > 0 {
                layer.copper_thickness = Some(cu_t[i]);
            }
            if i + 1 < n && g.t > 0 {
                layer.thickness_below = Some(cu_t[i] / 2 + g.t + cu_t[i + 1] / 2);
                layer.dielectric_thickness = Some(g.t);
                layer.dielectric_er = g.er();
                layer.dielectric_df = g.df();
            }
        }
        let round = |x: f64| (x * 100.0).round() / 100.0;
        for i in 0..n {
            // Outer layers are microstrip over the one dielectric they sit on; inner layers
            // stripline in the two dielectrics around them.
            let outer = i == 0 || i + 1 == n;
            let mut around = Gap::default();
            if i + 1 < n {
                around.add(gap_below[i]);
            }
            if i > 0 {
                around.add(gap_below[i - 1]);
            }
            let Some(er) = around.er() else { continue };
            let eff = if outer { (er + 1.0) / 2.0 + (er - 1.0) / 2.0 * 0.277 } else { er };
            stackup.layer_mut(LayerId(i as u8)).dk_eff = Some(round(eff));
        }
        if let Some(er) = all.er() {
            stackup.set_via_dk(Some(er));
        }
    }

    /// Outline (largest closed Edge.Cuts loop) and interior cutouts (the other loops).
    fn board_outline(&mut self, root: &List<'_>) -> (Polygon, Vec<Polygon>) {
        let mut open: Vec<Vec<Point>> = Vec::new();
        let mut loops: Vec<Vec<Point>> = Vec::new();
        let mut collect = |g: &List<'_>, xf: &dyn Fn(Point) -> Point, this: &Self| {
            if g.child("layer").and_then(|l| l.atom(0)).map(|a| a.text) != Some("Edge.Cuts") {
                return;
            }
            let pts: Vec<Point> = this.graphic_points(g).into_iter().map(xf).collect();
            if pts.len() < 2 {
                return;
            }
            let kind = g.head().trim_start_matches("gr_").trim_start_matches("fp_");
            if matches!(kind, "circle" | "rect" | "poly") { loops.push(pts) } else { open.push(pts) }
        };
        for g in root.lists().filter(|g| g.head().starts_with("gr_")) {
            collect(g, &|p| p, self);
        }
        for fp in root.children("footprint") {
            let Some((x, y, rot)) = self.at(fp) else { continue };
            let t = router_core::geom::Transform::new(Point::new(x, -y), rot, false);
            for g in fp.lists().filter(|g| g.head().starts_with("fp_")) {
                collect(g, &|p| t.apply(p), self);
            }
        }
        // Chain open pieces into loops.
        let tol: i128 = (2 * UM as i128).pow(2);
        while let Some(mut chain) = open.pop() {
            loop {
                let end = *chain.last().expect("nonempty");
                if chain.len() > 2 && end.dist2(chain[0]) <= tol {
                    chain.pop();
                    loops.push(chain);
                    break;
                }
                let next = open.iter().position(|p| p[0].dist2(end) <= tol || p[p.len() - 1].dist2(end) <= tol);
                match next {
                    Some(i) => {
                        let mut p = open.swap_remove(i);
                        if p[0].dist2(end) > tol {
                            p.reverse();
                        }
                        chain.extend(p.into_iter().skip(1));
                    }
                    None => {
                        self.warn(None, "open Edge.Cuts outline piece ignored");
                        break;
                    }
                }
            }
        }
        let mut polys: Vec<Polygon> = loops
            .into_iter()
            .filter_map(|mut l| {
                l.dedup();
                Polygon::try_new(l.clone()).or_else(|| Polygon::try_new(convex_hull(&l)))
            })
            .collect();
        polys.sort_by_key(|p| std::cmp::Reverse(p.signed_area2().abs()));
        if polys.is_empty() {
            self.warn(None, "no closed Edge.Cuts outline: using a 100 mm square");
            return (Polygon::from_rect(&Rect::new(Point::new(0, -100 * MM), Point::new(100 * MM, 0))), Vec::new());
        }
        let outline = polys.remove(0);
        (outline, polys)
    }

    /// A zone: copper zone of a net → [`Zone`] per layer; rule area → keepouts.
    #[allow(clippy::too_many_arguments)]
    fn zone(&mut self, z: &List<'_>, board: &mut Board, layers: &Layers, nets: &mut Nets, fp: Option<(Point, i32)>) {
        // Teardrops are generated by KiCad; they come back when the board is refilled.
        if z.child("attr").and_then(|a| a.child("teardrop")).is_some() {
            return;
        }
        let names: Vec<&str> = z
            .child("layers")
            .map(|l| l.atoms().map(|a| a.text).collect())
            .or_else(|| z.child("layer").map(|l| l.atoms().map(|a| a.text).collect()))
            .unwrap_or_default();
        let layers = layers.set(&names);
        if layers.is_empty() {
            return;
        }
        // The first polygon is the outline; KiCad stores holes as further polygons.
        let rings: Vec<Vec<Point>> = z
            .children("polygon")
            .filter_map(|p| p.child("pts"))
            .map(|p| {
                let pts = self.pts(p);
                match fp {
                    Some((origin, rot)) => {
                        let t = router_core::geom::Transform::new(origin, rot, false);
                        pts.into_iter().map(|q| t.apply(q)).collect()
                    }
                    None => pts,
                }
            })
            .collect();
        let Some(pts) = rings.first().cloned() else { return };
        let Some(outline) = Polygon::try_new(pts.clone()).or_else(|| Polygon::try_new(convex_hull(&pts))) else {
            self.warn(Some(z), "zone outline is not a simple polygon: skipped");
            return;
        };
        let name = z.child("name").and_then(|n| n.atom(0)).map(|a| a.text.to_owned()).filter(|n| !n.is_empty());
        if let Some(k) = z.child("keepout") {
            let forbids = |what: &str| k.child(what).and_then(|x| x.atom(0)).is_some_and(|a| a.text == "not_allowed");
            if forbids("copperpour") {
                // The pour stays out whatever else the area forbids.
                let holes = rings[1..].iter().filter_map(|r| Polygon::try_new(r.clone())).collect();
                board.pour_keepouts.push(Keepout {
                    name: name.clone(),
                    shape: Shape::polygon(outline.clone()),
                    layers,
                    kind: KeepoutKind::All,
                    holes,
                    net: None,
                });
            }
            let kind = match (forbids("tracks"), forbids("vias")) {
                (true, true) => KeepoutKind::All,
                (true, false) => KeepoutKind::Track,
                (false, true) => KeepoutKind::Via,
                (false, false) => {
                    // Pads / pours / footprints only: not a routing rule. A named one is
                    // kept for custom rules that select copper in it.
                    if let Some(name) = name {
                        board.rule_areas.push(RuleArea { name, outline });
                    }
                    return;
                }
            };
            if rings.len() > 1 {
                // A rule area with holes. The common one is a ring hugging the board edge,
                // which is an edge clearance; others are skipped (blocking the whole outer
                // area would be wrong).
                let ob = outline.bbox();
                let bb = board.outline().bbox();
                let hugs_edge = ob.min.x <= bb.min.x + MM
                    && ob.min.y <= bb.min.y + MM
                    && ob.max.x >= bb.max.x - MM
                    && ob.max.y >= bb.max.y - MM;
                if hugs_edge {
                    // How far inside the board the hole starts: the copper-to-edge distance.
                    let edge = board.outline().clone();
                    let width = rings[1..]
                        .iter()
                        .flatten()
                        .map(|&p| edge.edges().map(|e| e.dist_to_point(p)).fold(f64::INFINITY, f64::min))
                        .fold(f64::INFINITY, f64::min);
                    if width.is_finite() && width > 0.0 {
                        let w = width.round() as Coord;
                        board.rules.edge_clearance = board.rules.edge_clearance.max(w);
                        self.warn(
                            Some(z),
                            format!(
                                "rule area `{}` along the board edge applied as a {:.3} mm edge clearance",
                                name.as_deref().unwrap_or(""),
                                w as f64 / MM as f64
                            ),
                        );
                    }
                    return;
                }
            }
            let holes = self.holes(z, &rings[1..], "rule area");
            let _ = board.add_keepout(Keepout { name, shape: Shape::polygon(outline), layers, kind, holes, net: None });
            return;
        }
        let Some(net) = nets.of(board, z) else { return };
        let priority = z.child("priority").and_then(|p| p.atom(0)).and_then(|a| a.text.parse().ok()).unwrap_or(0);
        let holes = self.holes(z, &rings[1..], "zone");
        let thermal = Some(self.zone_thermal(z));
        // `(fill yes (mode hatch) …)`: a cross-hatched pour.
        let hatched =
            z.child("fill").and_then(|f| f.child("mode")).and_then(|m| m.atom(0)).is_some_and(|a| a.text == "hatch");
        // `(fill … (smoothing fillet|chamfer) (radius X))`: the fill leaves the outline's
        // corners off, no further than the radius from each.
        if let Some(r) =
            z.child("fill").filter(|f| f.child("smoothing").is_some()).and_then(|f| self.len_child(f, "radius"))
        {
            board.pour_keepouts.extend(outline.points().iter().chain(holes.iter().flat_map(|h| h.points())).map(
                |&p| {
                    let shape = Shape::circle(p, r);
                    Keepout { name: None, shape, layers, kind: KeepoutKind::All, holes: Vec::new(), net: None }
                },
            ));
        }
        // `(connect_pads … (clearance X))`: the zone's own clearance.
        let clearance = z.child("connect_pads").and_then(|c| self.len_child(c, "clearance")).filter(|&c| c > 0);
        // What KiCad's own fill drops when it refills: copper under `min_thickness`, and
        // islands unless `island_removal_mode` is 1 (0, the default, removes them all; 2
        // those under `island_area_min`, taken as removing).
        let min_thickness = self.len_child(z, "min_thickness").filter(|&c| c > 0);
        let mode = z.child("island_removal_mode").and_then(|m| m.atom(0)).map(|a| a.text.to_string());
        let remove_islands = Some(mode.as_deref() != Some("1"));
        for layer in layers.iter() {
            let zone = Zone {
                name: name.clone(),
                net,
                layer,
                outline: outline.clone(),
                priority,
                holes: holes.clone(),
                thermal,
                hatched,
                clearance,
                min_thickness,
                remove_islands,
            };
            if let Err(e) = board.add_zone(zone) {
                self.warn(Some(z), e.to_string());
            }
        }
    }
}

/// Polyline through a circular arc given by three points (chord error ≤ 5 µm).
pub(crate) fn arc_points(a: Point, m: Point, b: Point) -> Vec<Point> {
    let (ax, ay, mx, my, bx, by) = (a.x as f64, a.y as f64, m.x as f64, m.y as f64, b.x as f64, b.y as f64);
    let d = 2.0 * (ax * (my - by) + mx * (by - ay) + bx * (ay - my));
    if d.abs() < 1e-6 {
        return vec![a, b];
    }
    let sq = |x: f64, y: f64| x * x + y * y;
    let cx = (sq(ax, ay) * (my - by) + sq(mx, my) * (by - ay) + sq(bx, by) * (ay - my)) / d;
    let cy = (sq(ax, ay) * (bx - mx) + sq(mx, my) * (ax - bx) + sq(bx, by) * (mx - ax)) / d;
    let r = (ax - cx).hypot(ay - cy);
    let ang = |x: f64, y: f64| (y - cy).atan2(x - cx);
    let (t0, tm, t1) = (ang(ax, ay), ang(mx, my), ang(bx, by));
    // Sweep from t0 to t1 through tm.
    let norm = |t: f64| t.rem_euclid(std::f64::consts::TAU);
    let ccw = norm(tm - t0) < norm(t1 - t0);
    let sweep = if ccw { norm(t1 - t0) } else { -norm(t0 - t1) };
    let step = (2.0 * (1.0 - (5_000.0 / r).min(1.0)).acos()).clamp(0.02, 0.26);
    let n = (sweep.abs() / step).ceil().max(1.0) as usize;
    let mut out = vec![a];
    for k in 1..n {
        let t = t0 + sweep * k as f64 / n as f64;
        out.push(Point::new((cx + r * t.cos()).round() as Coord, (cy + r * t.sin()).round() as Coord));
    }
    out.push(b);
    out
}

/// Polygon approximating a circle (chord error ≤ 5 µm, at least 16 sides).
pub(crate) fn circle_points(c: Point, r: f64) -> Vec<Point> {
    let step = (2.0 * (1.0 - (5_000.0 / r.max(1.0)).min(1.0)).acos()).clamp(0.02, std::f64::consts::TAU / 16.0);
    let n = (std::f64::consts::TAU / step).ceil() as usize;
    (0..n)
        .map(|k| {
            let t = k as f64 * std::f64::consts::TAU / n as f64;
            Point::new(c.x + (r * t.cos()).round() as Coord, c.y + (r * t.sin()).round() as Coord)
        })
        .collect()
}

/// Convex hull (Andrew's monotone chain), counter-clockwise.
pub(crate) fn convex_hull(pts: &[Point]) -> Vec<Point> {
    let mut p: Vec<Point> = pts.to_vec();
    p.sort_by_key(|q| (q.x, q.y));
    p.dedup();
    if p.len() < 3 {
        return p;
    }
    let cross = |o: Point, a: Point, b: Point| {
        (a.x - o.x) as i128 * (b.y - o.y) as i128 - (a.y - o.y) as i128 * (b.x - o.x) as i128
    };
    let mut lower: Vec<Point> = Vec::new();
    for &q in &p {
        while lower.len() >= 2 && cross(lower[lower.len() - 2], lower[lower.len() - 1], q) <= 0 {
            lower.pop();
        }
        lower.push(q);
    }
    let mut upper: Vec<Point> = Vec::new();
    for &q in p.iter().rev() {
        while upper.len() >= 2 && cross(upper[upper.len() - 2], upper[upper.len() - 1], q) <= 0 {
            upper.pop();
        }
        upper.push(q);
    }
    lower.pop();
    upper.pop();
    lower.extend(upper);
    lower
}

/// Result of [`write_kicad`].
#[derive(Clone, Debug)]
pub struct KicadWrite {
    /// The new board file.
    pub text: String,
    /// Track segments written.
    pub segments: usize,
    /// Vias written.
    pub vias: usize,
    /// Routing items of the source file that were replaced.
    pub replaced: usize,
}

/// Writes `board`'s routing into a copy of the KiCad source it was read from. A top-level
/// `segment`, `arc` or `via` of `src` whose copper the board still has exactly (same net,
/// layer(s), geometry, size and lock state; an arc when every chord it was read as is
/// there) is kept byte for byte, UUID included; the others are dropped, and the board's
/// tracks and vias they do not account for are written after (in the file's own net
/// syntax). Everything else is kept byte for byte. Zones keep their old fill: refill them
/// in KiCad (`B`) after opening; teardrop zones go (KiCad rebuilds them).
pub fn write_kicad(board: &Board, ctx: &KicadContext, src: &str) -> Result<KicadWrite, DsnError> {
    let root = sexpr::parse_kicad(src)?;
    let lines = LineIndex::new(src);
    let r = Reader { lines: &lines, warnings: Vec::new() };
    let mut m = SourceMatch::new(board, ctx);
    let cut = cut_spans(src, &root, |l| m.keep(&r, l));
    let replaced = cut.len();
    let mut out = splice(src, &root, cut);
    let mut o = Out { board, ctx, serial: 0 };
    let segments = write_tracks(&mut out, &mut o, &m.kept_tracks);
    let vias = write_vias(&mut out, &mut o, &m.kept_vias);
    write_pour_areas(&mut out, &o, src);
    out.push_str("\n)\n");
    Ok(KicadWrite { text: out, segments, vias, replaced })
}

/// What a source track piece must match on the board: (net, layer, ends in order, width,
/// locked).
type TrackKey = (String, usize, (Coord, Coord), (Coord, Coord), Coord, bool);
/// What a source via must match: (net, position, size, drill, span, locked).
type ViaKey = (String, (Coord, Coord), Coord, Coord, usize, usize, bool);

fn track_key(net: &str, layer: usize, a: Point, b: Point, w: Coord, locked: bool) -> TrackKey {
    let (p, q) = if (a.x, a.y) <= (b.x, b.y) { (a, b) } else { (b, a) };
    (net.to_owned(), layer, (p.x, p.y), (q.x, q.y), w, locked)
}

/// The board's copper, by what a source routing item would have to match, and what the
/// source items kept so far have claimed.
struct SourceMatch<'a> {
    ctx: &'a KicadContext,
    code_to_name: HashMap<String, &'a str>,
    free_tracks: HashMap<TrackKey, Vec<router_core::ids::TrackId>>,
    free_vias: HashMap<ViaKey, Vec<router_core::ids::ViaId>>,
    kept_tracks: std::collections::HashSet<router_core::ids::TrackId>,
    kept_vias: std::collections::HashSet<router_core::ids::ViaId>,
}

impl<'a> SourceMatch<'a> {
    fn new(board: &Board, ctx: &'a KicadContext) -> Self {
        let code_to_name = ctx.net_codes.iter().map(|(n, c)| (c.to_string(), n.as_str())).collect();
        let via_size = |v: &router_core::board::Via| v.shapes.iter().map(|(_, s)| s.bbox().width()).max().unwrap_or(0);
        let via_drill =
            |v: &router_core::board::Via| v.drill.or(board.padstack(v.padstack).drill).unwrap_or(via_size(v) / 2);
        let mut free_tracks: HashMap<TrackKey, Vec<router_core::ids::TrackId>> = HashMap::new();
        for (id, t) in board.tracks() {
            let locked = t.fixed != FixedState::Unfixed;
            let k = track_key(&board.net(t.net).name, t.layer.idx(), t.seg.a, t.seg.b, t.width, locked);
            free_tracks.entry(k).or_default().push(id);
        }
        let mut free_vias: HashMap<ViaKey, Vec<router_core::ids::ViaId>> = HashMap::new();
        for (id, v) in board.vias() {
            let span: Vec<LayerId> = v.layers.iter().collect();
            let (Some(lo), Some(hi)) = (span.first(), span.last()) else { continue };
            let k = (
                board.net(v.net).name.clone(),
                (v.position.x, v.position.y),
                via_size(v),
                via_drill(v),
                lo.idx(),
                hi.idx(),
                v.fixed != FixedState::Unfixed,
            );
            free_vias.entry(k).or_default().push(id);
        }
        SourceMatch {
            ctx,
            code_to_name,
            free_tracks,
            free_vias,
            kept_tracks: Default::default(),
            kept_vias: Default::default(),
        }
    }

    /// A source item's net name, in any version's spelling.
    fn src_net(&self, l: &sexpr::List<'_>) -> Option<String> {
        let n = l.child("net")?;
        match (n.atom(0), n.atom(1)) {
            (_, Some(name)) => Some(name.text.to_owned()),
            (Some(a), None) if a.quoted => Some(a.text.to_owned()),
            (Some(code), None) => self.code_to_name.get(code.text).map(|s| (*s).to_owned()),
            _ => None,
        }
    }

    /// Whether a source routing item is still on the board as it is (claiming its copper).
    fn keep(&mut self, r: &Reader<'_>, l: &sexpr::List<'_>) -> bool {
        let ctx = self.ctx;
        let layer_idx = |name: &str| ctx.layer_names.iter().position(|n| n == name);
        let src_locked = |l: &sexpr::List<'_>| {
            l.child("locked").and_then(|x| x.atom(0)).is_some_and(|a| a.text == "yes")
                || l.atoms().any(|a| a.text == "locked")
        };
        let Some(net) = self.src_net(l) else { return false };
        let (free_tracks, free_vias) = (&mut self.free_tracks, &mut self.free_vias);
        let (kept_tracks, kept_vias) = (&mut self.kept_tracks, &mut self.kept_vias);
        let locked = src_locked(l);
        match l.head() {
            "segment" | "arc" => {
                let Some(layer) = l.child("layer").and_then(|x| x.atom(0)).and_then(|a| layer_idx(a.text)) else {
                    return false;
                };
                let Some(w) = l.child("width").and_then(|x| x.atom(0)).and_then(|a| r.mm(a).ok()) else {
                    return false;
                };
                let pts = if l.head() == "arc" {
                    match (r.point(l.child("start")), r.point(l.child("mid")), r.point(l.child("end"))) {
                        (Some(a), Some(m), Some(b)) => arc_points(a, m, b),
                        _ => return false,
                    }
                } else {
                    match (r.point(l.child("start")), r.point(l.child("end"))) {
                        (Some(a), Some(b)) => vec![a, b],
                        _ => return false,
                    }
                };
                let keys: Vec<TrackKey> = pts
                    .windows(2)
                    .filter(|s| s[0] != s[1])
                    .map(|s| track_key(&net, layer, s[0], s[1], w.max(1), locked))
                    .collect();
                if keys.is_empty() {
                    return false;
                }
                // Every piece must be there (counting repeats).
                let mut need: HashMap<&TrackKey, usize> = HashMap::new();
                for k in &keys {
                    *need.entry(k).or_default() += 1;
                }
                if need.iter().any(|(k, &n)| free_tracks.get(*k).map_or(0, |v| v.len()) < n) {
                    return false;
                }
                for k in &keys {
                    if let Some(id) = free_tracks.get_mut(k).and_then(|v| v.pop()) {
                        kept_tracks.insert(id);
                    }
                }
                true
            }
            "via" => {
                let (Some(at), Some(size)) =
                    (r.point(l.child("at")), l.child("size").and_then(|x| x.atom(0)).and_then(|a| r.mm(a).ok()))
                else {
                    return false;
                };
                let drill = l.child("drill").and_then(|x| x.atom(0)).and_then(|a| r.mm(a).ok()).unwrap_or(size / 2);
                let names: Vec<&str> =
                    l.child("layers").map(|x| x.atoms().map(|a| a.text).collect()).unwrap_or_default();
                let (Some(lo), Some(hi)) =
                    (names.first().and_then(|n| layer_idx(n)), names.last().and_then(|n| layer_idx(n)))
                else {
                    return false;
                };
                let k = (net, (at.x, at.y), size, drill, lo.min(hi), lo.max(hi), locked);
                match free_vias.get_mut(&k).and_then(|v| v.pop()) {
                    Some(id) => {
                        kept_vias.insert(id);
                        true
                    }
                    None => false,
                }
            }
            _ => false,
        }
    }
}

/// The spans of `src` to drop (with the indentation before them): routing items `keep`
/// refuses, and teardrop zones (they go with the old tracks; KiCad rebuilds them on
/// refill). Sorted.
fn cut_spans(src: &str, root: &sexpr::List<'_>, mut keep: impl FnMut(&sexpr::List<'_>) -> bool) -> Vec<(usize, usize)> {
    let teardrop_zone =
        |l: &sexpr::List<'_>| l.head() == "zone" && l.child("attr").and_then(|a| a.child("teardrop")).is_some();
    let mut cut: Vec<(usize, usize)> = root
        .lists()
        .filter(|l| (matches!(l.head(), "segment" | "arc" | "via") && !keep(l)) || teardrop_zone(l))
        .map(|l| {
            let start = src[..l.span.start].rfind(|c: char| !c.is_whitespace()).map_or(0, |i| i + 1);
            (start, l.span.end)
        })
        .collect();
    cut.sort_unstable();
    cut
}

/// `src` without the `cut` spans, up to (not including) the root's closing parenthesis,
/// trailing whitespace trimmed.
fn splice(src: &str, root: &sexpr::List<'_>, cut: Vec<(usize, usize)>) -> String {
    let end = root.span.end - 1; // the root's closing parenthesis
    let mut out = String::with_capacity(src.len());
    let mut at = 0;
    for (s, e) in cut {
        out.push_str(&src[at..s]);
        at = e;
    }
    out.push_str(&src[at..end]);
    while out.ends_with(char::is_whitespace) {
        out.pop();
    }
    out
}

/// How new routing items are written: numbers in mm, KiCad's y down, the file's own net
/// syntax and layer names, deterministic UUIDs.
struct Out<'a> {
    board: &'a Board,
    ctx: &'a KicadContext,
    serial: u64,
}

impl Out<'_> {
    fn mm(&self, v: Coord) -> String {
        let s = format!("{:.6}", v as f64 / MM as f64);
        let s = s.trim_end_matches('0').trim_end_matches('.');
        if s == "-0" { "0".to_owned() } else { s.to_owned() }
    }

    fn pt(&self, p: Point) -> String {
        format!("{} {}", self.mm(p.x), self.mm(-p.y))
    }

    fn net(&self, id: NetId) -> String {
        let name = &self.board.net(id).name;
        match self.ctx.net_codes.get(name) {
            Some(code) => format!("(net {code})"),
            None => format!("(net \"{}\")", name.replace('"', "\\\"")),
        }
    }

    fn layer_name(&self, l: LayerId) -> String {
        self.ctx.layer_names.get(l.idx()).cloned().unwrap_or_else(|| "F.Cu".into())
    }

    /// Deterministic, unique per file: "0e000000-…" namespace plus a counter.
    fn uuid(&mut self) -> String {
        self.serial += 1;
        format!("0e000000-0000-4000-8000-{:012x}", self.serial)
    }

    fn locked(f: FixedState) -> &'static str {
        if f == FixedState::Unfixed { "" } else { "\n\t\t(locked yes)" }
    }
}

/// Writes the board's tracks no kept source item accounts for, in a stable order;
/// returns how many.
fn write_tracks(
    out: &mut String,
    o: &mut Out<'_>,
    kept: &std::collections::HashSet<router_core::ids::TrackId>,
) -> usize {
    let board = o.board;
    let mut segments = 0;
    let mut tracks: Vec<_> = board.tracks().filter(|(id, _)| !kept.contains(id)).map(|(_, t)| t.clone()).collect();
    tracks.sort_by_key(|t| (board.net(t.net).name.clone(), t.layer.0, t.seg.a.x, t.seg.a.y, t.seg.b.x, t.seg.b.y));
    for t in &tracks {
        segments += 1;
        out.push_str(&format!(
            "\n\t(segment\n\t\t(start {})\n\t\t(end {})\n\t\t(width {})\n\t\t(layer \"{}\"){}\n\t\t{}\n\t\t(uuid \"{}\")\n\t)",
            o.pt(t.seg.a),
            o.pt(t.seg.b),
            o.mm(t.width),
            o.layer_name(t.layer),
            Out::locked(t.fixed),
            o.net(t.net),
            o.uuid()
        ));
    }
    segments
}

/// Writes the board's vias no kept source item accounts for, in a stable order (through,
/// micro, blind or buried as the file's version spells them); returns how many.
fn write_vias(out: &mut String, o: &mut Out<'_>, kept: &std::collections::HashSet<router_core::ids::ViaId>) -> usize {
    let board = o.board;
    let n_layers = board.stackup().len();
    let mut vias = 0;
    let mut list: Vec<_> = board.vias().filter(|(id, _)| !kept.contains(id)).map(|(_, v)| v.clone()).collect();
    list.sort_by_key(|v| (board.net(v.net).name.clone(), v.position.x, v.position.y));
    for v in &list {
        vias += 1;
        let span: Vec<LayerId> = v.layers.iter().collect();
        let (Some(&lo), Some(&hi)) = (span.first(), span.last()) else { continue };
        let kind = if lo.idx() == 0 && hi.idx() + 1 == n_layers {
            ""
        } else if board.is_microvia(v) {
            " micro"
        } else if o.ctx.version >= KICAD10 && lo.idx() != 0 && hi.idx() + 1 != n_layers {
            // KiCad 10 names a via reaching neither outer layer `buried`; older files call
            // every such mechanical via `blind`.
            " buried"
        } else {
            " blind"
        };
        let size = v.shapes.iter().map(|(_, s)| s.bbox().width()).max().unwrap_or(0);
        let drill = v.drill.or(board.padstack(v.padstack).drill).unwrap_or(size / 2);
        let teardrops =
            if o.ctx.version >= KICAD_TEARDROPS && board.rules.class(board.net(v.net).class).teardrops == Some(true) {
                TEARDROPS
            } else {
                ""
            };
        out.push_str(&format!(
            "\n\t(via{kind}\n\t\t(at {})\n\t\t(size {})\n\t\t(drill {})\n\t\t(layers \"{}\" \"{}\"){}{}{}\n\t\t{}\n\t\t(uuid \"{}\")\n\t)",
            o.pt(v.position),
            o.mm(size),
            o.mm(drill),
            o.layer_name(lo),
            o.layer_name(hi),
            Out::locked(v.fixed),
            teardrops,
            // KiCad 9 (file version 20241229) spells these as `(key yes)`; older files
            // keep the pads, which the routes were made around anyway.
            if o.ctx.version < KICAD9 { String::new() } else { format!(
                "{}{}{}",
                if v.pads_removed.is_empty() { "" } else { "\n\t\t(remove_unused_layers yes)\n\t\t(keep_end_layers yes)" },
                v.finish.capped.map_or(String::new(), |c| format!("\n\t\t(capping {})", if c { "yes" } else { "no" })),
                v.finish.filled.map_or(String::new(), |f| format!("\n\t\t(filling {})", if f { "yes" } else { "no" })),
            ) },
            o.net(v.net),
            o.uuid()
        ));
    }
    vias
}

/// Writes the areas without pours laid since the file was read (`Board::add_pour_area`) as rule
/// areas that forbid nothing else.
fn write_pour_areas(out: &mut String, o: &Out<'_>, src: &str) {
    // A file written before has areas of this kind already, with their own ids.
    let mut ids = (1u64..).map(|k| format!("0e000001-0000-4000-8000-{k:012x}")).filter(|id| !src.contains(id));
    for k in o.board.pour_keepouts.iter().skip(o.ctx.pour_keepouts) {
        let router_core::geom::Core::Polygon(outline) = &k.shape.core else { continue };
        let layers: Vec<String> = k.layers.iter().map(|l| format!("\"{}\"", o.layer_name(l))).collect();
        let layers = match layers.as_slice() {
            [one] => format!("(layer {one})"),
            many => format!("(layers {})", many.join(" ")),
        };
        let pts: String = outline.points().iter().map(|&p| format!("\n\t\t\t\t(xy {})", o.pt(p))).collect();
        // Before KiCad 10 every zone names its net, a rule area none.
        let net = if o.ctx.net_codes.is_empty() { "" } else { "\n\t\t(net 0)\n\t\t(net_name \"\")" };
        out.push_str(&format!(
            "\n\t(zone{net}\n\t\t{layers}\n\t\t(uuid \"{}\")\n\t\t(name \"{}\")\n\t\t(hatch edge 0.5)\n\t\t\
             (connect_pads\n\t\t\t(clearance 0)\n\t\t)\n\t\t(min_thickness 0.25)\n\t\t(keepout\n\t\t\t\
             (tracks allowed)\n\t\t\t(vias allowed)\n\t\t\t(pads allowed)\n\t\t\t(copperpour not_allowed)\n\t\t\t\
             (footprints allowed)\n\t\t)\n\t\t(fill\n\t\t\t(thermal_gap 0.5)\n\t\t\t(thermal_bridge_width 0.5)\n\t\t)\n\t\t\
             (polygon\n\t\t\t(pts{pts}\n\t\t\t)\n\t\t)\n\t)",
            ids.next().unwrap_or_default(),
            k.name.as_deref().unwrap_or("").replace('"', "\\\""),
        ));
    }
}

/// A pad's clearance override and its per-layer padstack ones (layer name, clearance).
type PadClearance = (Option<Coord>, Vec<(String, Coord)>);
