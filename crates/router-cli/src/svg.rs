//! Standalone SVG board renderer for step-by-step geometric debugging.
//!
//! Output conventions:
//! * SVG user units are **millimeters**; board y-up coordinates are flipped (`svg_y = -y`)
//!   here and nowhere else.
//! * Every copper primitive is drawn from its exact [`Shape`] form: circles as `<circle>`,
//!   segment cores (tracks, ovals) as round-capped `<line>`s whose stroke width is the
//!   diameter, polygon cores as `<polygon>` with a round-joined stroke of twice the
//!   inflation radius (the exact Minkowski sum).
//! * Each layer is its own `<g id="layer-…">` so layers can be toggled in Inkscape or the
//!   browser dev tools; pads, vias and violations carry `<title>` tooltips.
//! * Output is deterministic for a given board and options.

use std::fmt::Write as _;

use router_core::Board;
use router_core::board::{KeepoutKind, NetKind, Side};
use router_core::connectivity::{Ratsnest, ratsnest};
use router_core::drc::Violation;
use router_core::geom::{Core, Point, Rect, Shape};
use router_core::ids::{NetClassId, NetId, PadId};
use router_core::layer::{LayerId, LayerKind, LayerSet};
use router_core::units::{Coord, MM, to_mm};

/// How pads are colored.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum PadColoring {
    /// By copper layer (KiCad-like palette).
    Layer,
    /// By electrical function: ground, power, NC, and signal net class.
    #[default]
    Function,
}

/// Extra annotation drawn on top of the board (used by later phases, e.g. BGA ring maps).
#[derive(Clone, Debug, PartialEq)]
pub enum Overlay {
    /// Circle outline (optionally filled).
    Circle {
        /// Center.
        center: Point,
        /// Radius (nm).
        radius: Coord,
        /// Stroke color.
        stroke: String,
        /// Optional fill color.
        fill: Option<String>,
        /// Optional tooltip.
        label: Option<String>,
    },
    /// Polyline with a screen-space width.
    Polyline {
        /// Vertices.
        points: Vec<Point>,
        /// Stroke color.
        color: String,
        /// Width in screen pixels.
        width_px: f64,
        /// Dashed stroke.
        dashed: bool,
    },
    /// Text label.
    Text {
        /// Anchor (center of the text).
        at: Point,
        /// Content.
        text: String,
        /// Fill color.
        color: String,
        /// Font size (nm).
        size: Coord,
    },
}

/// Rendering options.
#[derive(Clone, Debug)]
pub struct SvgOptions {
    /// Region of the board to show (nm); defaults to the board outline plus a margin.
    pub window: Option<Rect>,
    /// Layers to draw; defaults to all.
    pub layers: Option<LayerSet>,
    /// Pad coloring mode.
    pub pad_coloring: PadColoring,
    /// Draw the ratsnest (air-wires between unconnected islands).
    pub ratsnest: bool,
    /// Draw reference designators.
    pub labels: bool,
    /// Draw pin names; `None` = automatically when the window is narrower than 30 mm.
    pub pin_names: Option<bool>,
    /// Draw component courtyards.
    pub courtyards: bool,
    /// Draw the legend panel.
    pub legend: bool,
    /// Output height in pixels (the SVG scales losslessly; this sets the default size).
    pub height_px: u32,
    /// Title shown in the legend (defaults to the board name).
    pub title: Option<String>,
    /// DRC violations to mark.
    pub violations: Vec<Violation>,
    /// Whether a DRC was run (so "0 violations" can be reported as clean).
    pub drc_ran: bool,
    /// Extra annotations.
    pub overlays: Vec<Overlay>,
    /// Nets to emphasize (others are dimmed).
    pub highlight_nets: Vec<NetId>,
}

impl Default for SvgOptions {
    fn default() -> Self {
        SvgOptions {
            window: None,
            layers: None,
            pad_coloring: PadColoring::Function,
            ratsnest: true,
            labels: true,
            pin_names: None,
            courtyards: true,
            legend: true,
            height_px: 1400,
            title: None,
            violations: Vec::new(),
            drc_ran: false,
            overlays: Vec::new(),
            highlight_nets: Vec::new(),
        }
    }
}

const BACKGROUND: &str = "#0b1220";
const BOARD_FILL: &str = "#12233a";
const EDGE_COLOR: &str = "#e3d64b";
const GROUND_COLOR: &str = "#2ec4b6";
const POWER_COLOR: &str = "#ff9f1c";
const NC_COLOR: &str = "#7a7f8a";
const DEFAULT_SIGNAL_COLOR: &str = "#d9d9d9";
const CLASS_PALETTE: [&str; 6] = ["#f72585", "#4cc9f0", "#b5e48c", "#ffd166", "#9b5de5", "#f15bb5"];
const INNER_LAYER_PALETTE: [&str; 8] =
    ["#7fc87f", "#ce7d2c", "#4fcbcb", "#db628b", "#a7a5c6", "#b39f3e", "#6d9d5f", "#c4a0e4"];
const VIA_THROUGH_COLOR: &str = "#d9d9d9";
const VIA_PARTIAL_COLOR: &str = "#c7a84f";
const VIOLATION_COLOR: &str = "#ff3b30";

/// KiCad-like color of a copper layer.
pub fn layer_color(board: &Board, l: LayerId) -> &'static str {
    let n = board.stackup().len();
    if l.idx() == 0 {
        "#c83434"
    } else if l.idx() == n - 1 {
        "#4d7fc4"
    } else {
        INNER_LAYER_PALETTE[(l.idx() - 1) % INNER_LAYER_PALETTE.len()]
    }
}

fn class_color(board: &Board, class: NetClassId) -> &'static str {
    if class == board.rules.default_class() {
        return DEFAULT_SIGNAL_COLOR;
    }
    let idx = board
        .rules
        .classes()
        .filter(|(id, _)| *id != board.rules.default_class())
        .position(|(id, _)| id == class)
        .unwrap_or(0);
    CLASS_PALETTE[idx % CLASS_PALETTE.len()]
}

fn net_color(board: &Board, net: Option<NetId>) -> &'static str {
    match net {
        None => NC_COLOR,
        Some(n) => {
            let net = board.net(n);
            match net.kind {
                NetKind::Ground => GROUND_COLOR,
                NetKind::Power => POWER_COLOR,
                NetKind::Signal => class_color(board, net.class),
            }
        }
    }
}

/// Formats a nanometer value as millimeters with at most 4 decimals.
fn n(v: Coord) -> String {
    let mut s = format!("{:.4}", v as f64 / MM as f64);
    if s.contains('.') {
        while s.ends_with('0') {
            s.pop();
        }
        if s.ends_with('.') {
            s.pop();
        }
    }
    if s == "-0" { "0".to_owned() } else { s }
}

/// Formats a board y coordinate (flipped).
fn ny(v: Coord) -> String {
    n(-v)
}

fn esc(s: &str) -> String {
    s.replace('&', "&amp;").replace('<', "&lt;").replace('>', "&gt;").replace('"', "&quot;")
}

fn points_attr(pts: &[Point]) -> String {
    pts.iter().map(|p| format!("{},{}", n(p.x), ny(p.y))).collect::<Vec<_>>().join(" ")
}

/// Path data of an outline with cut-outs, for `fill-rule="evenodd"`.
fn rings_attr(outline: &router_core::Polygon, holes: &[router_core::Polygon]) -> String {
    std::iter::once(outline)
        .chain(holes)
        .map(|ring| {
            let pts: Vec<String> = ring.points().iter().map(|p| format!("{},{}", n(p.x), ny(p.y))).collect();
            format!("M{}Z", pts.join(" L"))
        })
        .collect::<Vec<_>>()
        .join(" ")
}

/// SVG element for a shape filled with `color`; `extra` is appended verbatim inside the tag
/// and `title` becomes a tooltip.
fn shape_el(shape: &Shape, color: &str, class: &str, extra: &str, title: Option<&str>) -> String {
    let body = match &shape.core {
        Core::Point(p) => format!(
            r#"<circle class="{class}" cx="{}" cy="{}" r="{}" fill="{color}"{extra}"#,
            n(p.x),
            ny(p.y),
            n(shape.inflate)
        ),
        Core::Segment(s) => format!(
            r#"<line class="{class}" x1="{}" y1="{}" x2="{}" y2="{}" stroke="{color}" stroke-width="{}" stroke-linecap="round"{extra}"#,
            n(s.a.x),
            ny(s.a.y),
            n(s.b.x),
            ny(s.b.y),
            n(2 * shape.inflate)
        ),
        Core::Polygon(poly) if shape.inflate == 0 => {
            format!(r#"<polygon class="{class}" points="{}" fill="{color}"{extra}"#, points_attr(poly.points()))
        }
        Core::Polygon(poly) => format!(
            r#"<polygon class="{class}" points="{}" fill="{color}" stroke="{color}" stroke-width="{}" stroke-linejoin="round"{extra}"#,
            points_attr(poly.points()),
            n(2 * shape.inflate)
        ),
    };
    match title {
        Some(t) => format!("{body}><title>{}</title></{}>", esc(t), tag_of(&shape.core)),
        None => format!("{body}/>"),
    }
}

fn tag_of(core: &Core) -> &'static str {
    match core {
        Core::Point(_) => "circle",
        Core::Segment(_) => "line",
        Core::Polygon(_) => "polygon",
    }
}

fn pad_title(board: &Board, id: PadId) -> String {
    let pad = board.pad(id);
    match pad.net {
        Some(net) => {
            let net = board.net(net);
            format!("{} · {} · {}", board.pad_label(id), net.name, board.rules.class(net.class).name)
        }
        None => format!("{} · NC", board.pad_label(id)),
    }
}

/// Renders the board to an SVG document.
pub fn render(board: &Board, opts: &SvgOptions) -> String {
    let board_box = board.bbox();
    let window = opts.window.unwrap_or_else(|| {
        let m = (board_box.width().max(board_box.height()) / 40).max(MM / 2);
        board_box.inflate(m)
    });
    let visible = opts.layers.unwrap_or(board.stackup().all());
    let unit = window.height().max(window.width() / 2) / 60; // base font size
    let legend_w = if opts.legend { unit * 22 } else { 0 };
    let (vx, vy) = (window.min.x, -window.max.y);
    let (vw, vh) = (window.width() + legend_w, window.height());
    let height_px = opts.height_px.max(100) as f64;
    let width_px = (height_px * vw as f64 / vh as f64).round();
    let show_pins = opts.pin_names.unwrap_or(window.width() <= 30 * MM);

    let mut s = String::with_capacity(1 << 20);
    let _ = writeln!(s, r#"<?xml version="1.0" encoding="UTF-8"?>"#);
    let _ = writeln!(
        s,
        r#"<svg xmlns="http://www.w3.org/2000/svg" width="{width_px}" height="{height_px}" viewBox="{} {} {} {}" font-family="DejaVu Sans Mono, Menlo, Consolas, monospace">"#,
        n(vx),
        n(vy),
        n(vw),
        n(vh)
    );
    let _ = writeln!(s, "<title>{}</title>", esc(opts.title.as_deref().unwrap_or(&board.name)));
    let hatch = unit * 3 / 4;
    let _ = writeln!(
        s,
        r#"<defs><pattern id="hatch" patternUnits="userSpaceOnUse" width="{h}" height="{h}" patternTransform="rotate(45)"><line x1="0" y1="0" x2="0" y2="{h}" stroke="{VIOLATION_COLOR}" stroke-width="{w}" stroke-opacity="0.55"/></pattern></defs>"#,
        h = n(hatch),
        w = n(hatch / 4)
    );
    let _ =
        writeln!(s, r#"<rect x="{}" y="{}" width="{}" height="{}" fill="{BACKGROUND}"/>"#, n(vx), n(vy), n(vw), n(vh));
    // Clip board content to the window so zoomed renders do not spill into the legend.
    let _ = writeln!(
        s,
        r#"<clipPath id="win"><rect x="{}" y="{}" width="{}" height="{}"/></clipPath><g clip-path="url(#win)">"#,
        n(window.min.x),
        n(-window.max.y),
        n(window.width()),
        n(window.height())
    );

    let frame = Frame {
        window,
        visible,
        unit,
        show_pins,
        highlight: &opts.highlight_nets,
        rn: opts.ratsnest.then(|| ratsnest(board)),
    };
    for draw in GROUPS {
        draw(&mut s, board, opts, &frame);
    }
    let _ = writeln!(s, "</g>"); // clip group

    if opts.legend {
        legend(&mut s, board, opts, frame.rn.as_ref(), window, legend_w, unit, visible);
    }
    let _ = writeln!(s, "</svg>");
    s
}

/// What every group of one render shares.
struct Frame<'o> {
    /// The board area drawn.
    window: Rect,
    /// Layers drawn.
    visible: LayerSet,
    /// Base font size.
    unit: Coord,
    show_pins: bool,
    /// Highlighted nets (others are dimmed); empty: none dimmed.
    highlight: &'o [NetId],
    rn: Option<Ratsnest>,
}

impl Frame<'_> {
    /// Whether items of `net` are drawn dimmed (another net is highlighted).
    fn dim(&self, net: Option<NetId>) -> bool {
        !self.highlight.is_empty() && !net.is_some_and(|n| self.highlight.contains(&n))
    }
}

/// Draws one `<g>` group of the board view.
type Group = fn(&mut String, &Board, &SvgOptions, &Frame<'_>);

/// The board view's groups, bottom to top: each draws itself only when its options ask
/// for it. A new kind of overlay is a new entry here.
const GROUPS: [Group; 13] = [
    draw_outline,
    draw_zones,
    draw_keepouts,
    draw_copper,
    draw_vias,
    draw_drills,
    draw_function_pads,
    draw_courtyards,
    draw_ratsnest,
    draw_pin_names,
    draw_labels,
    draw_violations,
    draw_overlays,
];

/// Board outline.
fn draw_outline(s: &mut String, board: &Board, _opts: &SvgOptions, _f: &Frame<'_>) {
    let _ = writeln!(
        s,
        r#"<g id="outline"><polygon points="{}" fill="{BOARD_FILL}" stroke="{EDGE_COLOR}" stroke-width="1.5" vector-effect="non-scaling-stroke"/></g>"#,
        points_attr(board.outline().points())
    );
}

/// Copper zones (pours / plane areas): faint fill and dashed outline in the layer colour,
/// under everything else.
fn draw_zones(s: &mut String, board: &Board, _opts: &SvgOptions, f: &Frame<'_>) {
    let _ = writeln!(s, r#"<g id="zones">"#);
    for (_, z) in board.zones() {
        if !f.visible.contains(z.layer) {
            continue;
        }
        let color = layer_color(board, z.layer);
        let (tag, geometry) = if z.holes.is_empty() {
            ("polygon", format!(r#"points="{}""#, points_attr(z.outline.points())))
        } else {
            ("path", format!(r#"d="{}" fill-rule="evenodd""#, rings_attr(&z.outline, &z.holes)))
        };
        let _ = writeln!(
            s,
            r#"<{tag} {geometry} fill="{color}" fill-opacity="0.12" stroke="{color}" stroke-opacity="0.7" stroke-width="1" stroke-dasharray="6 3" vector-effect="non-scaling-stroke"><title>zone {} ({}) on {}</title></{tag}>"#,
            esc(z.name.as_deref().unwrap_or("")),
            esc(&board.net(z.net).name),
            esc(&board.stackup().layer(z.layer).name)
        );
    }
    let _ = writeln!(s, "</g>");
}

/// Keepouts.
fn draw_keepouts(s: &mut String, board: &Board, _opts: &SvgOptions, f: &Frame<'_>) {
    let _ = writeln!(s, r#"<g id="keepouts">"#);
    for (_, k) in board.keepouts() {
        if k.layers.intersection(f.visible).is_empty() {
            continue;
        }
        let kind = match k.kind {
            KeepoutKind::All => "tracks+vias",
            KeepoutKind::Track => "tracks",
            KeepoutKind::Via => "vias",
            KeepoutKind::Pour => "pours",
        };
        let title = format!("keepout {} ({kind})", k.name.as_deref().unwrap_or(""));
        let el = match &k.shape.core {
            // A region with cut-outs: one path, so the hatch leaves them open.
            Core::Polygon(p) if !k.holes.is_empty() && k.shape.inflate == 0 => format!(
                r#"<path class="keepout" d="{}" fill-rule="evenodd" fill="url(#hatch)" stroke-opacity="0.9" fill-opacity="1"><title>{}</title></path>"#,
                rings_attr(p, &k.holes),
                esc(&title)
            ),
            _ => {
                shape_el(&k.shape, "url(#hatch)", "keepout", r#" stroke-opacity="0.9" fill-opacity="1""#, Some(&title))
            }
        };
        // Outline drawn separately with a dashed non-scaling stroke.
        s.push_str(&el);
        s.push('\n');
        if let Core::Polygon(p) = &k.shape.core {
            let _ = writeln!(
                s,
                r#"<polygon points="{}" fill="none" stroke="{VIOLATION_COLOR}" stroke-width="1" stroke-dasharray="4 3" vector-effect="non-scaling-stroke"/>"#,
                points_attr(p.points())
            );
        } else if let Core::Point(c) = &k.shape.core {
            let _ = writeln!(
                s,
                r#"<circle cx="{}" cy="{}" r="{}" fill="none" stroke="{VIOLATION_COLOR}" stroke-width="1" stroke-dasharray="4 3" vector-effect="non-scaling-stroke"/>"#,
                n(c.x),
                ny(c.y),
                n(k.shape.inflate)
            );
        }
    }
    let _ = writeln!(s, "</g>");
}

/// Copper, bottom layer first so the top layer ends up on top.
fn draw_copper(s: &mut String, board: &Board, opts: &SvgOptions, f: &Frame<'_>) {
    let layers: Vec<LayerId> = board.stackup().ids().filter(|l| f.visible.contains(*l)).collect();
    for &l in layers.iter().rev() {
        let color = layer_color(board, l);
        let lname = &board.stackup().layer(l).name;
        let _ = writeln!(s, r#"<g id="layer-{}" opacity="0.85">"#, esc(lname));
        for (_, t) in board.tracks().filter(|(_, t)| t.layer == l) {
            let net = board.net(t.net);
            let title = format!("{} · {} · w={} mm · {:?}", net.name, lname, n(t.width), t.fixed);
            let extra = if f.dim(Some(t.net)) { r#" opacity="0.25""# } else { "" };
            s.push_str(&shape_el(&t.shape(), color, "track", extra, Some(&title)));
            s.push('\n');
        }
        if opts.pad_coloring == PadColoring::Layer {
            for (id, pad) in board.pads() {
                if let Some(shape) = pad.shape_on(l) {
                    let extra = if f.dim(pad.net) { r#" opacity="0.25""# } else { "" };
                    s.push_str(&shape_el(shape, color, "pad", extra, Some(&pad_title(board, id))));
                    s.push('\n');
                }
            }
        }
        let _ = writeln!(s, "</g>");
    }
}

/// Vias.
fn draw_vias(s: &mut String, board: &Board, _opts: &SvgOptions, f: &Frame<'_>) {
    let _ = writeln!(s, r#"<g id="vias">"#);
    let all = board.stackup().all();
    for (_, v) in board.vias() {
        let Some(l) = v.layers.intersection(f.visible).first() else { continue };
        let Some(shape) = v.shape_on(l) else { continue };
        let color = if v.layers == all { VIA_THROUGH_COLOR } else { VIA_PARTIAL_COLOR };
        let span = format!(
            "{}–{}",
            board.stackup().layer(v.layers.first().expect("non-empty")).name,
            board.stackup().layer(v.layers.last().expect("non-empty")).name
        );
        let title =
            format!("via {} · {} · {} · {:?}", board.padstack(v.padstack).name, board.net(v.net).name, span, v.fixed);
        let extra = if f.dim(Some(v.net)) { r#" opacity="0.25""# } else { "" };
        s.push_str(&shape_el(shape, color, "via", extra, Some(&title)));
        s.push('\n');
        if let Some(d) = v.drill {
            let _ = writeln!(
                s,
                r#"<circle cx="{}" cy="{}" r="{}" fill="{BACKGROUND}"/>"#,
                n(v.position.x),
                ny(v.position.y),
                n(d / 2)
            );
        }
    }
    let _ = writeln!(s, "</g>");
}

/// Drill holes of through-hole pads (function mode draws them with the pads).
fn draw_drills(s: &mut String, board: &Board, opts: &SvgOptions, f: &Frame<'_>) {
    if opts.pad_coloring == PadColoring::Layer {
        let _ = writeln!(s, r#"<g id="drills" fill="{BACKGROUND}">"#);
        for (_, pad) in board.pads() {
            if let (Some(d), false) = (pad.drill, pad.layers.intersection(f.visible).is_empty()) {
                let _ =
                    writeln!(s, r#"<circle cx="{}" cy="{}" r="{}"/>"#, n(pad.position.x), ny(pad.position.y), n(d / 2));
            }
        }
        let _ = writeln!(s, "</g>");
    }
}

/// Pads by function (drawn above all copper so the pin-out reads clearly).
fn draw_function_pads(s: &mut String, board: &Board, opts: &SvgOptions, f: &Frame<'_>) {
    if opts.pad_coloring == PadColoring::Function {
        let _ = writeln!(s, r#"<g id="pads">"#);
        let mut pads: Vec<(PadId, LayerId)> =
            board.pads().filter_map(|(id, p)| p.layers.intersection(f.visible).first().map(|l| (id, l))).collect();
        // Back-side pads first so front pads stay on top.
        pads.sort_by_key(|&(_, l)| std::cmp::Reverse(l));
        for (id, l) in pads {
            let pad = board.pad(id);
            let shape = pad.shape_on(l).expect("pad has copper on its first layer");
            let back_only = !pad.layers.contains(board.stackup().top());
            let mut extra = String::new();
            if f.dim(pad.net) {
                extra.push_str(r#" opacity="0.25""#);
            } else if back_only {
                extra.push_str(r#" opacity="0.7""#);
            }
            let color = net_color(board, pad.net);
            if pad.net.is_none() {
                // NC pads: dim gray with an X across the bounding box.
                let bb = shape.bbox();
                s.push_str(&shape_el(shape, NC_COLOR, "pad", r#" opacity="0.45""#, Some(&pad_title(board, id))));
                s.push('\n');
                let _ = writeln!(
                    s,
                    r#"<line x1="{}" y1="{}" x2="{}" y2="{}" stroke="{NC_COLOR}" stroke-width="1" vector-effect="non-scaling-stroke"/><line x1="{}" y1="{}" x2="{}" y2="{}" stroke="{NC_COLOR}" stroke-width="1" vector-effect="non-scaling-stroke"/>"#,
                    n(bb.min.x),
                    ny(bb.min.y),
                    n(bb.max.x),
                    ny(bb.max.y),
                    n(bb.min.x),
                    ny(bb.max.y),
                    n(bb.max.x),
                    ny(bb.min.y)
                );
            } else {
                s.push_str(&shape_el(shape, color, "pad", &extra, Some(&pad_title(board, id))));
                s.push('\n');
            }
            if pad.drill.is_some() {
                let _ = writeln!(
                    s,
                    r#"<circle cx="{}" cy="{}" r="{}" fill="{BACKGROUND}"/>"#,
                    n(pad.position.x),
                    ny(pad.position.y),
                    n(pad.drill.unwrap_or(0) / 2)
                );
            }
        }
        let _ = writeln!(s, "</g>");
    }
}

/// Courtyards.
fn draw_courtyards(s: &mut String, board: &Board, opts: &SvgOptions, _f: &Frame<'_>) {
    if opts.courtyards {
        let _ = writeln!(
            s,
            r#"<g id="courtyards" fill="none" stroke-width="1" stroke-dasharray="6 3" vector-effect="non-scaling-stroke">"#
        );
        for (_, c) in board.components() {
            if let Some(cy) = &c.courtyard {
                let color = if c.placement.side == Side::Front { "#ff26e2" } else { "#26e9ff" };
                let _ = writeln!(
                    s,
                    r#"<polygon points="{}" stroke="{color}" stroke-opacity="0.55" vector-effect="non-scaling-stroke"/>"#,
                    points_attr(cy.points())
                );
            }
        }
        let _ = writeln!(s, "</g>");
    }
}

/// Ratsnest: airwires of the connections still open (`SvgOptions::ratsnest`).
fn draw_ratsnest(s: &mut String, board: &Board, _opts: &SvgOptions, f: &Frame<'_>) {
    if let Some(rn) = &f.rn {
        let _ = writeln!(
            s,
            r##"<g id="ratsnest" stroke="#ffffff" stroke-width="0.8" vector-effect="non-scaling-stroke">"##
        );
        for a in &rn.airwires {
            let op = if f.dim(Some(a.net)) { 0.08 } else { 0.42 };
            let _ = writeln!(
                s,
                r#"<line class="airwire" x1="{}" y1="{}" x2="{}" y2="{}" stroke-opacity="{op}" vector-effect="non-scaling-stroke"><title>{}</title></line>"#,
                n(a.from.x),
                ny(a.from.y),
                n(a.to.x),
                ny(a.to.y),
                esc(&board.net(a.net).name)
            );
        }
        let _ = writeln!(s, "</g>");
    }
}

/// Pin names on the pads (zoomed views, or `SvgOptions::pin_names`).
fn draw_pin_names(s: &mut String, board: &Board, opts: &SvgOptions, f: &Frame<'_>) {
    if f.show_pins {
        let _ = writeln!(s, r#"<g id="pin-names" text-anchor="middle" dominant-baseline="central">"#);
        for (_, pad) in board.pads() {
            let Some(l) = pad.layers.intersection(f.visible).first() else { continue };
            let Some(shape) = pad.shape_on(l) else { continue };
            if !f.window.intersects(&shape.bbox()) {
                continue;
            }
            let bb = shape.bbox();
            let size = bb.width().min(bb.height()) * 2 / 5;
            let fill = if opts.pad_coloring == PadColoring::Function && pad.net.is_some() { "#111" } else { "#eee" };
            let _ = writeln!(
                s,
                r#"<text x="{}" y="{}" font-size="{}" fill="{fill}">{}</text>"#,
                n(pad.position.x),
                ny(pad.position.y),
                n(size),
                esc(&pad.pin)
            );
        }
        let _ = writeln!(s, "</g>");
    }
}

/// Reference designators.
fn draw_labels(s: &mut String, board: &Board, opts: &SvgOptions, f: &Frame<'_>) {
    if opts.labels {
        let _ = writeln!(s, r#"<g id="labels" text-anchor="middle" fill-opacity="0.9">"#);
        for (_, c) in board.components() {
            let bb = c.courtyard.as_ref().map_or_else(
                || {
                    Rect::from_points(c.pads.iter().map(|&p| board.pad(p).position))
                        .unwrap_or(Rect::from_point(c.placement.position))
                },
                |cy| cy.bbox(),
            );
            // Small parts get proportionally small labels so they do not cover neighbours.
            let size = (f.unit * 6 / 5).min(bb.height() * 3 / 5).min(bb.width() / 2);
            let color = if c.placement.side == Side::Front { "#eeeeee" } else { "#9fe8ff" };
            let _ = writeln!(
                s,
                r#"<text x="{}" y="{}" font-size="{}" fill="{color}">{}</text>"#,
                n(bb.center().x),
                ny(bb.max.y + size / 4),
                n(size),
                esc(&c.refdes)
            );
        }
        let _ = writeln!(s, "</g>");
    }
}

/// DRC violations.
fn draw_violations(s: &mut String, _board: &Board, opts: &SvgOptions, f: &Frame<'_>) {
    let _ = writeln!(s, r#"<g id="violations">"#);
    for v in &opts.violations {
        let r = (v.required * 3 / 2).max(f.unit / 2);
        let _ = writeln!(
            s,
            r#"<g class="violation"><title>{}</title><circle cx="{}" cy="{}" r="{}" fill="{VIOLATION_COLOR}" fill-opacity="0.25" stroke="{VIOLATION_COLOR}" stroke-width="2" vector-effect="non-scaling-stroke"/><path d="M{} {} L{} {} M{} {} L{} {}" stroke="{VIOLATION_COLOR}" stroke-width="2" vector-effect="non-scaling-stroke"/></g>"#,
            esc(&v.message),
            n(v.location.x),
            ny(v.location.y),
            n(r),
            n(v.location.x - r / 2),
            ny(v.location.y - r / 2),
            n(v.location.x + r / 2),
            ny(v.location.y + r / 2),
            n(v.location.x - r / 2),
            ny(v.location.y + r / 2),
            n(v.location.x + r / 2),
            ny(v.location.y - r / 2)
        );
    }
    let _ = writeln!(s, "</g>");
}

/// Overlays.
fn draw_overlays(s: &mut String, _board: &Board, opts: &SvgOptions, _f: &Frame<'_>) {
    let _ = writeln!(s, r#"<g id="overlays">"#);
    for o in &opts.overlays {
        match o {
            Overlay::Circle { center, radius, stroke, fill, label } => {
                let _ = write!(
                    s,
                    r#"<circle cx="{}" cy="{}" r="{}" fill="{}" stroke="{}" stroke-width="1.2" vector-effect="non-scaling-stroke">"#,
                    n(center.x),
                    ny(center.y),
                    n(*radius),
                    fill.as_deref().unwrap_or("none"),
                    esc(stroke)
                );
                if let Some(l) = label {
                    let _ = write!(s, "<title>{}</title>", esc(l));
                }
                let _ = writeln!(s, "</circle>");
            }
            Overlay::Polyline { points, color, width_px, dashed } => {
                let _ = writeln!(
                    s,
                    r#"<polyline points="{}" fill="none" stroke="{}" stroke-width="{width_px}"{} vector-effect="non-scaling-stroke"/>"#,
                    points_attr(points),
                    esc(color),
                    if *dashed { r#" stroke-dasharray="5 3""# } else { "" }
                );
            }
            Overlay::Text { at, text, color, size } => {
                let _ = writeln!(
                    s,
                    r#"<text x="{}" y="{}" font-size="{}" fill="{}" text-anchor="middle" dominant-baseline="central">{}</text>"#,
                    n(at.x),
                    ny(at.y),
                    n(*size),
                    esc(color),
                    esc(text)
                );
            }
        }
    }
    let _ = writeln!(s, "</g>");
}

#[allow(clippy::too_many_arguments)]
fn legend(
    s: &mut String,
    board: &Board,
    opts: &SvgOptions,
    rn: Option<&Ratsnest>,
    window: Rect,
    legend_w: Coord,
    unit: Coord,
    visible: LayerSet,
) {
    let x0 = window.max.x + unit;
    let mut y = window.max.y - unit * 2;
    let line = unit * 3 / 2;
    let _ = writeln!(
        s,
        r##"<g id="legend" font-size="{}" fill="#e6e6e6"><rect x="{}" y="{}" width="{}" height="{}" fill="#0f192b" stroke="#2a3a55" stroke-width="1" vector-effect="non-scaling-stroke"/>"##,
        n(unit),
        n(window.max.x),
        ny(window.max.y),
        n(legend_w),
        n(window.height())
    );
    let text = |s: &mut String, y: &mut Coord, x: Coord, size: Coord, color: &str, t: &str| {
        let _ = writeln!(
            s,
            r#"<text x="{}" y="{}" font-size="{}" fill="{color}">{}</text>"#,
            n(x),
            ny(*y),
            n(size),
            esc(t)
        );
        *y -= line * size / unit;
    };
    let title = opts.title.clone().unwrap_or_else(|| board.name.clone());
    let (head, sub) = title.split_once(" — ").unwrap_or((&title, ""));
    text(s, &mut y, x0, unit * 13 / 10, "#ffffff", head);
    if !sub.is_empty() {
        text(s, &mut y, x0, unit, "#ffd166", sub);
    }
    let st = board.stats();
    let bb = board.bbox();
    text(
        s,
        &mut y,
        x0,
        unit,
        "#b8c4d6",
        &format!("{:.1} × {:.1} mm · {} layers", to_mm(bb.width()), to_mm(bb.height()), st.layers),
    );
    text(s, &mut y, x0, unit, "#b8c4d6", &format!("{} parts · {} pads · {} nets", st.components, st.pads, st.nets));
    text(s, &mut y, x0, unit, "#b8c4d6", &format!("{} tracks · {} vias · {} pairs", st.tracks, st.vias, st.diff_pairs));
    if let Some(rn) = rn {
        text(
            s,
            &mut y,
            x0,
            unit,
            "#b8c4d6",
            &format!("{} air-wires · {}/{} nets open", rn.airwires.len(), rn.incomplete_nets, rn.routable_nets),
        );
    }
    if opts.drc_ran {
        let (c, t) = if opts.violations.is_empty() {
            ("#4cd964", "DRC: clean".to_owned())
        } else {
            (VIOLATION_COLOR, format!("DRC: {} violation(s)", opts.violations.len()))
        };
        text(s, &mut y, x0, unit, c, &t);
    }
    y -= line / 2;
    text(s, &mut y, x0, unit * 11 / 10, "#ffffff", "Layers");
    let sw = unit;
    for l in board.stackup().ids() {
        let layer = board.stackup().layer(l);
        let shown = visible.contains(l);
        let desc = match layer.kind {
            LayerKind::Plane => format!("plane {}", layer.plane_net.as_deref().unwrap_or("")),
            _ => layer.dk_eff.map_or_else(|| "signal".to_owned(), |dk| format!("Dk_eff {dk:.2}")),
        };
        let _ = writeln!(
            s,
            r#"<rect x="{}" y="{}" width="{}" height="{}" fill="{}" fill-opacity="{}"/>"#,
            n(x0),
            ny(y + sw * 4 / 5),
            n(sw),
            n(sw),
            layer_color(board, l),
            if shown { "0.9" } else { "0.2" }
        );
        let label = format!("{:<7} {desc}", layer.name);
        text(s, &mut y, x0 + sw * 3 / 2, unit, if shown { "#e6e6e6" } else { "#6b7686" }, &label);
    }
    let _ = writeln!(
        s,
        r#"<circle cx="{}" cy="{}" r="{}" fill="{VIA_THROUGH_COLOR}"/>"#,
        n(x0 + sw / 2),
        ny(y + sw * 3 / 10),
        n(sw / 2)
    );
    text(s, &mut y, x0 + sw * 3 / 2, unit, "#e6e6e6", "through via");
    let _ = writeln!(
        s,
        r#"<circle cx="{}" cy="{}" r="{}" fill="{VIA_PARTIAL_COLOR}"/>"#,
        n(x0 + sw / 2),
        ny(y + sw * 3 / 10),
        n(sw / 2)
    );
    text(s, &mut y, x0 + sw * 3 / 2, unit, "#e6e6e6", "blind / buried via");
    if opts.pad_coloring == PadColoring::Function {
        y -= line / 2;
        text(s, &mut y, x0, unit * 11 / 10, "#ffffff", "Pads");
        let mut entries: Vec<(String, &str)> =
            vec![("ground".into(), GROUND_COLOR), ("power".into(), POWER_COLOR), ("not connected".into(), NC_COLOR)];
        for (id, c) in board.rules.classes() {
            entries.push((format!("signal: {}", c.name), class_color(board, id)));
        }
        for (label, color) in entries {
            let _ = writeln!(
                s,
                r#"<circle cx="{}" cy="{}" r="{}" fill="{color}"/>"#,
                n(x0 + sw / 2),
                ny(y + sw * 3 / 10),
                n(sw / 2)
            );
            text(s, &mut y, x0 + sw * 3 / 2, unit, "#e6e6e6", &label);
        }
    }
    let _ = writeln!(s, "</g>");
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn number_formatting() {
        assert_eq!(n(800_000), "0.8");
        assert_eq!(n(-1_234_567), "-1.2346");
        assert_eq!(n(0), "0");
        assert_eq!(n(-10), "0");
        assert_eq!(n(25 * MM), "25");
        assert_eq!(ny(3 * MM), "-3");
    }

    #[test]
    fn shapes_render_as_exact_svg_primitives() {
        let c = shape_el(&Shape::circle(Point::new(MM, 2 * MM), 200_000), "#f00", "pad", "", None);
        assert_eq!(c, r##"<circle class="pad" cx="1" cy="-2" r="0.2" fill="#f00"/>"##);
        let t = shape_el(&Shape::track(Point::ORIGIN, Point::new(MM, MM), 100_000), "#0f0", "track", "", Some("a&b"));
        assert!(
            t.starts_with(r##"<line class="track" x1="0" y1="0" x2="1" y2="-1" stroke="#0f0" stroke-width="0.1""##)
        );
        assert!(t.ends_with("<title>a&amp;b</title></line>"));
        let rr = shape_el(
            &Shape::rounded_rect(Rect::from_center(Point::ORIGIN, MM, MM / 2), MM / 4),
            "#00f",
            "pad",
            "",
            None,
        );
        assert!(rr.contains(r#"stroke-width="0.5" stroke-linejoin="round""#), "{rr}");
    }
}
