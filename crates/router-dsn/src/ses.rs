//! Specctra `.ses` session files: writer (routes → KiCad) and reader (for round-trips and
//! for importing sessions produced by other routers).
//!
//! # What gets written
//!
//! * Coordinates use the input design's `(resolution …)` — never a different unit — and
//!   the same y-up orientation, so KiCad's importer scales them back exactly. Points that
//!   are not on the resolution grid are rounded and counted in [`SesOutput::off_grid`].
//! * Every via padstack referenced in `network_out` is declared in `(library_out …)`,
//!   including padstacks synthesised for blind / buried / micro vias that use only part of
//!   a padstack's layer span (named in KiCad's `Via[a-b]…` style). KiCad's importer drops
//!   vias whose padstack is not declared.
//! * Tracks are chained into polylines per (net, layer, width) and broken at junctions.
//! * Items the user locked in the input ([`FixedState::UserFixed`]) are omitted by default:
//!   KiCad keeps its locked tracks when importing a session, so writing them would
//!   duplicate them. Escape-locked fanout is written as ordinary routing.

use std::collections::{BTreeMap, HashMap, HashSet};
use std::fmt::Write as _;

use router_core::board::{FixedState, Side, Track, Via};
use router_core::geom::{Core, Point, Shape};
use router_core::ids::{NetId, PadstackId};
use router_core::layer::LayerSet;
use router_core::units::Coord;
use router_core::{Board, LayerId};

use crate::dsn::{parse_padstack, parse_parser, parse_placement, parse_resolution};
use crate::error::{Diagnostic, DsnError, Loc};
use crate::load::{DsnContext, padstack_from_spec};
use crate::model::{PadstackSpec, ParserInfo, PlaceSpec, ShapeSpec, ViaSpec, WireSpec};
use crate::reader::Reader;
use crate::sexpr;
use crate::units::{Resolution, format_ratio};

/// `.ses` writer options.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SesOptions {
    /// Write the `(placement …)` section (component positions as loaded).
    pub placement: bool,
    /// Also write user-locked wiring (as `(type protect)`).
    pub include_fixed: bool,
}

impl Default for SesOptions {
    fn default() -> Self {
        SesOptions { placement: true, include_fixed: false }
    }
}

/// A written session and what went into it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SesOutput {
    /// The `.ses` text.
    pub text: String,
    /// `(wire …)` polylines written.
    pub wires: usize,
    /// Track segments covered by those wires.
    pub segments: usize,
    /// Vias written.
    pub vias: usize,
    /// Padstacks declared in `(library_out …)`.
    pub declared_padstacks: Vec<String>,
    /// Coordinates that had to be rounded onto the resolution grid.
    pub off_grid: usize,
}

struct Fmt {
    quote: char,
    res: Resolution,
    off_grid: usize,
}

impl Fmt {
    /// Quotes a token when Specctra lexing requires it.
    fn tok(&self, s: &str) -> String {
        let needs =
            s.is_empty() || s.chars().any(|c| c.is_whitespace() || matches!(c, '(' | ')' | ';') || c == self.quote);
        if needs { format!("{q}{s}{q}", q = self.quote) } else { s.to_owned() }
    }

    fn n(&mut self, nm: Coord) -> i64 {
        if !self.res.is_exact(nm) {
            self.off_grid += 1;
        }
        self.res.to_counts(nm)
    }

    fn shape(&mut self, layer: &str, s: &Shape) -> String {
        let layer = self.tok(layer);
        let d = self.n(2 * s.inflate);
        match &s.core {
            Core::Point(p) => format!("(circle {layer} {d} {} {})", self.n(p.x), self.n(p.y)),
            Core::Segment(seg) => {
                format!(
                    "(path {layer} {d} {} {} {} {})",
                    self.n(seg.a.x),
                    self.n(seg.a.y),
                    self.n(seg.b.x),
                    self.n(seg.b.y)
                )
            }
            Core::Polygon(poly) => {
                let mut out = format!("(polygon {layer} {d}");
                for p in poly.points() {
                    let (x, y) = (self.n(p.x), self.n(p.y));
                    let _ = write!(out, " {x} {y}");
                }
                out.push(')');
                out
            }
        }
    }
}

/// `Some(protect)` if an item with this lock state is written.
fn written(fixed: FixedState, opts: &SesOptions) -> Option<bool> {
    match fixed {
        FixedState::Unfixed | FixedState::EscapeLocked => Some(false),
        FixedState::UserFixed | FixedState::System => opts.include_fixed.then_some(true),
    }
}

/// Name under which a via using `layers` of padstack `ps` is declared: the padstack's own
/// name when the via uses all of its layers, otherwise a KiCad-style `Via[a-b]…` name.
pub fn via_padstack_name(board: &Board, ps: PadstackId, layers: LayerSet) -> String {
    let p = board.padstack(ps);
    if layers == p.layers() {
        return p.name.clone();
    }
    let (a, b) = (layers.first().map_or(0, |l| l.0), layers.last().map_or(0, |l| l.0));
    let mut name = match p.name.strip_prefix("Via[").and_then(|r| r.split_once(']')) {
        Some((_, rest)) => format!("Via[{a}-{b}]{rest}"),
        None => format!("{}[{a}-{b}]", p.name),
    };
    // Never reuse the name of a different existing padstack.
    while board.padstack_by_name(&name).is_some_and(|other| board.padstack(other).layers() != layers) {
        name.push_str("_span");
    }
    name
}

type Xy = (i64, i64);

/// Chains segments into polylines, breaking at points whose degree is not 2.
fn chains(segs: &[(Xy, Xy)]) -> Vec<Vec<Xy>> {
    let mut adj: HashMap<Xy, Vec<usize>> = HashMap::new();
    for (i, &(a, b)) in segs.iter().enumerate() {
        adj.entry(a).or_default().push(i);
        adj.entry(b).or_default().push(i);
    }
    let walk = |start: Xy, first: usize, visited: &mut [bool]| {
        let mut pts = vec![start];
        let (mut cur, mut at) = (first, start);
        loop {
            visited[cur] = true;
            let (a, b) = segs[cur];
            let next = if a == at { b } else { a };
            pts.push(next);
            let around = &adj[&next];
            if around.len() != 2 {
                break;
            }
            match around.iter().copied().find(|&j| !visited[j]) {
                Some(j) => (cur, at) = (j, next),
                None => break,
            }
        }
        pts
    };
    let mut visited = vec![false; segs.len()];
    let mut out = Vec::new();
    for i in 0..segs.len() {
        for p in [segs[i].0, segs[i].1] {
            if !visited[i] && adj[&p].len() != 2 {
                out.push(walk(p, i, &mut visited));
            }
        }
    }
    for i in 0..segs.len() {
        if !visited[i] {
            out.push(walk(segs[i].0, i, &mut visited));
        }
    }
    out
}

fn file_name(path: &str) -> &str {
    path.rsplit(['/', '\\']).next().unwrap_or(path)
}

/// Writes the board's routing as a Specctra session.
pub fn write_ses(board: &Board, ctx: &DsnContext, opts: &SesOptions) -> SesOutput {
    let mut f = Fmt { quote: ctx.parser.string_quote, res: ctx.resolution, off_grid: 0 };
    let base = match file_name(&ctx.design_name) {
        "" => format!("{}.dsn", board.name),
        n => n.to_owned(),
    };
    let session = match base.rsplit_once('.') {
        Some((stem, _)) => format!("{stem}.ses"),
        None => format!("{base}.ses"),
    };
    let res_line = format!("(resolution {} {})", ctx.resolution.unit, ctx.resolution.per_unit);
    let layer_name = |l: LayerId| board.stackup().layer(l).name.as_str();

    let mut o = String::new();
    let _ = writeln!(o, "(session {}", f.tok(&session));
    let _ = writeln!(o, "  (base_design {})", f.tok(&base));
    if opts.placement {
        let _ = writeln!(o, "  (placement\n    {res_line}");
        for (fid, fp) in board.footprints() {
            let comps: Vec<_> = board.components().filter(|(_, c)| c.footprint == fid).collect();
            if comps.is_empty() {
                continue;
            }
            let _ = writeln!(o, "    (component {}", f.tok(&fp.name));
            for (_, c) in comps {
                let p = c.placement;
                let side = if p.side == Side::Back { "back" } else { "front" };
                let (x, y) = (f.n(p.position.x), f.n(p.position.y));
                let rot = format_ratio(i64::from(p.rotation_mdeg), 1000);
                let _ = writeln!(o, "      (place {} {x} {y} {side} {rot})", f.tok(&c.refdes));
            }
            o.push_str("    )\n");
        }
        o.push_str("  )\n");
    }
    o.push_str("  (was_is\n  )\n");
    let _ = writeln!(o, "  (routes\n    {res_line}\n    (parser");
    if let Some(h) = &ctx.parser.host_cad {
        let _ = writeln!(o, "      (host_cad {})", f.tok(h));
    }
    if let Some(v) = &ctx.parser.host_version {
        let _ = writeln!(o, "      (host_version {})", f.tok(v));
    }
    o.push_str("    )\n");

    // Vias and the padstacks they need.
    let mut library: BTreeMap<String, Vec<(LayerId, Shape)>> = BTreeMap::new();
    let mut vias_by_net: HashMap<NetId, Vec<(&Via, String, bool)>> = HashMap::new();
    for (_, v) in board.vias() {
        let Some(protect) = written(v.fixed, opts) else { continue };
        let name = via_padstack_name(board, v.padstack, v.layers);
        library.entry(name.clone()).or_insert_with(|| {
            board.padstack(v.padstack).shapes.iter().filter(|(l, _)| v.layers.contains(*l)).cloned().collect()
        });
        vias_by_net.entry(v.net).or_default().push((v, name, protect));
    }
    o.push_str("    (library_out\n");
    for (name, shapes) in &library {
        let _ = writeln!(o, "      (padstack {}", f.tok(name));
        for (l, s) in shapes {
            let shape = f.shape(layer_name(*l), s);
            let _ = writeln!(o, "        (shape\n          {shape}\n        )");
        }
        o.push_str("        (attach off)\n      )\n");
    }
    o.push_str("    )\n");

    // Wires.
    let mut tracks_by_net: HashMap<NetId, Vec<(&Track, bool)>> = HashMap::new();
    for (_, t) in board.tracks() {
        if let Some(protect) = written(t.fixed, opts) {
            tracks_by_net.entry(t.net).or_default().push((t, protect));
        }
    }
    let (mut wires, mut segments, mut vias) = (0, 0, 0);
    o.push_str("    (network_out\n");
    for (nid, net) in board.nets() {
        let tracks = tracks_by_net.remove(&nid).unwrap_or_default();
        let net_vias = vias_by_net.remove(&nid).unwrap_or_default();
        if tracks.is_empty() && net_vias.is_empty() {
            continue;
        }
        let _ = writeln!(o, "      (net {}", f.tok(&net.name));
        let mut groups: BTreeMap<(LayerId, Coord, bool), Vec<(Xy, Xy)>> = BTreeMap::new();
        for (t, protect) in tracks {
            let a = (f.n(t.seg.a.x), f.n(t.seg.a.y));
            let b = (f.n(t.seg.b.x), f.n(t.seg.b.y));
            if a != b {
                groups.entry((t.layer, t.width, protect)).or_default().push((a, b));
                segments += 1;
            }
        }
        for ((layer, width, protect), segs) in groups {
            for path in chains(&segs) {
                wires += 1;
                let _ = writeln!(o, "        (wire\n          (path {} {}", f.tok(layer_name(layer)), f.n(width));
                for (x, y) in path {
                    let _ = writeln!(o, "            {x} {y}");
                }
                o.push_str("          )\n");
                if protect {
                    o.push_str("          (type protect)\n");
                }
                o.push_str("        )\n");
            }
        }
        for (v, name, protect) in net_vias {
            vias += 1;
            let (x, y) = (f.n(v.position.x), f.n(v.position.y));
            let ty = if protect { " (type protect)" } else { "" };
            let _ = writeln!(o, "        (via {} {x} {y}{ty})", f.tok(&name));
        }
        o.push_str("      )\n");
    }
    o.push_str("    )\n  )\n)\n");
    SesOutput {
        text: o,
        wires,
        segments,
        vias,
        declared_padstacks: library.into_keys().collect(),
        off_grid: f.off_grid,
    }
}

/// Routing of one net in a session.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SesNet {
    /// Net name.
    pub name: String,
    /// Wires (their `net` field is the enclosing net).
    pub wires: Vec<WireSpec>,
    /// Vias.
    pub vias: Vec<ViaSpec>,
    /// Location.
    pub loc: Loc,
}

/// A parsed `.ses` file (coordinates in nanometers).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Session {
    /// `(session NAME …)`.
    pub name: String,
    /// `(base_design …)`.
    pub base_design: Option<String>,
    /// `(placement …)` entries.
    pub placements: Vec<PlaceSpec>,
    /// `(routes (resolution …))`.
    pub resolution: Resolution,
    /// `(routes (parser …))`.
    pub parser: ParserInfo,
    /// `(library_out …)` padstacks.
    pub padstacks: Vec<PadstackSpec>,
    /// `(network_out …)` routing.
    pub nets: Vec<SesNet>,
}

/// Parses a `.ses` session.
pub fn parse_ses(src: &str) -> Result<Session, DsnError> {
    let doc = sexpr::parse(src)?;
    let mut r = Reader::new(src, 1, 1);
    match doc.head() {
        "session" => {}
        "pcb" => return Err(r.err(doc.span, "this is a `.dsn` design, not a `.ses` session")),
        other => return Err(r.err(doc.span, format!("expected `(session …)`, found `({other} …)`"))),
    }
    let placements = match doc.child("placement") {
        Some(p) => {
            let res = p.child("resolution").map(|l| parse_resolution(&r, l)).transpose()?.unwrap_or(Resolution::KICAD);
            r.set_scale(res.unit.nm(), res.per_unit);
            parse_placement(&r, p)?
        }
        None => Vec::new(),
    };
    let routes = doc.child("routes").ok_or_else(|| r.err(doc.span, "missing `(routes …)` section"))?;
    let resolution =
        routes.child("resolution").map(|l| parse_resolution(&r, l)).transpose()?.unwrap_or(Resolution::KICAD);
    r.set_scale(resolution.unit.nm(), resolution.per_unit);
    let padstacks = match routes.child("library_out") {
        Some(lib) => lib.children("padstack").map(|p| parse_padstack(&r, p)).collect::<Result<Vec<_>, _>>()?,
        None => Vec::new(),
    };
    let mut nets = Vec::new();
    if let Some(net_out) = routes.child("network_out") {
        for n in net_out.children("net") {
            let name = r.text(n, 0, "net name")?;
            let wires = n
                .children("wire")
                .map(|w| r.wire(w).map(|w| WireSpec { net: Some(name.clone()), ..w }))
                .collect::<Result<Vec<_>, _>>()?;
            let vias = n
                .children("via")
                .map(|v| r.via(v).map(|v| ViaSpec { net: Some(name.clone()), ..v }))
                .collect::<Result<Vec<_>, _>>()?;
            nets.push(SesNet { name, wires, vias, loc: r.loc(n.span) });
        }
    }
    Ok(Session {
        name: doc.atom(0).map(|a| a.text.to_owned()).unwrap_or_default(),
        base_design: doc.child("base_design").and_then(|b| b.atom(0)).map(|a| a.text.to_owned()),
        placements,
        resolution,
        parser: parse_parser(routes.child("parser")),
        padstacks,
        nets,
    })
}

/// How to merge a session into a board.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ApplyOptions {
    /// Skip (with a warning) session nets that the board does not have, instead of failing.
    pub lenient: bool,
    /// Remove the board's existing unlocked routing first (KiCad's import semantics).
    pub replace_routes: bool,
}

impl Default for ApplyOptions {
    fn default() -> Self {
        ApplyOptions { lenient: false, replace_routes: true }
    }
}

/// What [`apply_session`] changed.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct SessionStats {
    /// Tracks removed before importing.
    pub removed_tracks: usize,
    /// Vias removed before importing.
    pub removed_vias: usize,
    /// Track segments added.
    pub tracks: usize,
    /// Vias added.
    pub vias: usize,
    /// Padstacks added from `(library_out …)`.
    pub padstacks_added: Vec<String>,
    /// Non-fatal findings.
    pub warnings: Vec<Diagnostic>,
}

/// Imports a session's routing into `board`. Placement differences are reported but not
/// applied (routing never moves components).
pub fn apply_session(board: &mut Board, s: &Session, opts: &ApplyOptions) -> Result<SessionStats, DsnError> {
    let mut st = SessionStats::default();
    let bad = |loc: Loc, e: router_core::BoardError| DsnError::invalid(loc, e.to_string());

    for p in &s.placements {
        let Some(cid) = board.component_by_refdes(&p.refdes) else {
            st.warnings.push(Diagnostic::at(p.loc, format!("session places unknown component `{}`", p.refdes)));
            continue;
        };
        let have = board.component(cid).placement;
        if p.position != Some(have.position) || p.rotation_mdeg != have.rotation_mdeg || p.side != have.side {
            st.warnings.push(Diagnostic::at(
                p.loc,
                format!("session moves component `{}`; placement changes are not applied", p.refdes),
            ));
        }
    }

    if opts.replace_routes {
        let replaceable = |f: FixedState| matches!(f, FixedState::Unfixed | FixedState::EscapeLocked);
        let tracks: Vec<_> = board.tracks().filter(|(_, t)| replaceable(t.fixed)).map(|(id, _)| id).collect();
        let vias: Vec<_> = board.vias().filter(|(_, v)| replaceable(v.fixed)).map(|(id, _)| id).collect();
        st.removed_tracks = tracks.len();
        st.removed_vias = vias.len();
        for id in tracks {
            board.remove_track(id);
        }
        for id in vias {
            board.remove_via(id);
        }
    }
    // Identical items already on the board (locked wiring written with `include_fixed`).
    let mut have_tracks: HashSet<(NetId, LayerId, Point, Point, Coord)> = HashSet::new();
    for (_, t) in board.tracks() {
        have_tracks.insert((t.net, t.layer, t.seg.a, t.seg.b, t.width));
        have_tracks.insert((t.net, t.layer, t.seg.b, t.seg.a, t.width));
    }
    let mut have_vias: HashSet<(NetId, Point, PadstackId)> =
        board.vias().map(|(_, v)| (v.net, v.position, v.padstack)).collect();

    for spec in &s.padstacks {
        match board.padstack_by_name(&spec.name) {
            Some(id) => {
                let ps = padstack_from_spec(board.stackup(), spec, &mut st.warnings);
                if ps.layers() != board.padstack(id).layers() {
                    st.warnings.push(Diagnostic::at(
                        spec.loc,
                        format!("session padstack `{}` differs from the design's; keeping the design's", spec.name),
                    ));
                }
            }
            None => {
                let ps = padstack_from_spec(board.stackup(), spec, &mut st.warnings);
                board.add_padstack(ps);
                st.padstacks_added.push(spec.name.clone());
            }
        }
    }

    for n in &s.nets {
        let Some(net) = board.net_by_name(&n.name) else {
            let msg = format!("session net `{}` is not in the design", n.name);
            if opts.lenient {
                st.warnings.push(Diagnostic::at(n.loc, msg));
                continue;
            }
            return Err(DsnError::invalid(n.loc, msg));
        };
        for w in &n.wires {
            let layer = board
                .stackup()
                .by_name(&w.shape.layer)
                .ok_or_else(|| DsnError::invalid(w.loc, format!("wire on unknown layer `{}`", w.shape.layer)))?;
            let ShapeSpec::Path { width, points } = &w.shape.shape else { continue };
            for seg in points.windows(2).filter(|s| s[0] != s[1]) {
                if have_tracks.insert((net, layer, seg[0], seg[1], *width)) {
                    have_tracks.insert((net, layer, seg[1], seg[0], *width));
                    board.add_track(net, layer, seg[0], seg[1], *width, w.fixed).map_err(|e| bad(w.loc, e))?;
                    st.tracks += 1;
                }
            }
        }
        for v in &n.vias {
            let ps = board.padstack_by_name(&v.padstack).ok_or_else(|| {
                DsnError::invalid(
                    v.loc,
                    format!("via padstack `{}` is neither in the design nor in library_out", v.padstack),
                )
            })?;
            if have_vias.insert((net, v.position, ps)) {
                board.add_via(net, v.position, ps, None, v.fixed).map_err(|e| bad(v.loc, e))?;
                st.vias += 1;
            }
        }
    }
    Ok(st)
}

/// Reads a `.ses` file.
pub fn read_ses_file(path: impl AsRef<std::path::Path>) -> Result<Session, DsnError> {
    let path = path.as_ref();
    let src = std::fs::read_to_string(path).map_err(|source| DsnError::Io { path: path.to_owned(), source })?;
    parse_ses(&src)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn chaining_breaks_at_junctions_and_closes_loops() {
        let p = |x: i64, y: i64| (x, y);
        // A T: (0,0)-(1,0)-(2,0) with a branch (1,0)-(1,1).
        let t = [(p(0, 0), p(1, 0)), (p(1, 0), p(2, 0)), (p(1, 0), p(1, 1))];
        assert_eq!(chains(&t), vec![vec![p(0, 0), p(1, 0)], vec![p(1, 0), p(2, 0)], vec![p(1, 0), p(1, 1)]]);
        // A polyline given out of order.
        let line = [(p(1, 0), p(2, 0)), (p(0, 0), p(1, 0)), (p(2, 0), p(2, 5))];
        assert_eq!(chains(&line), vec![vec![p(0, 0), p(1, 0), p(2, 0), p(2, 5)]]);
        // A closed square.
        let sq = [(p(0, 0), p(1, 0)), (p(1, 0), p(1, 1)), (p(1, 1), p(0, 1)), (p(0, 1), p(0, 0))];
        assert_eq!(chains(&sq), vec![vec![p(0, 0), p(1, 0), p(1, 1), p(0, 1), p(0, 0)]]);
    }

    #[test]
    fn quoting() {
        let f = Fmt { quote: '"', res: Resolution::KICAD, off_grid: 0 };
        assert_eq!(f.tok("GND"), "GND");
        assert_eq!(f.tok("Net (U1-2)"), "\"Net (U1-2)\"");
        assert_eq!(f.tok(""), "\"\"");
        assert_eq!(f.tok("Via[0-5]_300:150_um"), "Via[0-5]_300:150_um");
    }

    #[test]
    fn rejects_dsn_input() {
        let e = parse_ses("(pcb x)").unwrap_err();
        assert!(e.to_string().contains(".dsn"), "{e}");
    }
}
