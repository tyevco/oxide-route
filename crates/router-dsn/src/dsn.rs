//! `.dsn` → [`Design`].

use router_core::board::{KeepoutKind, Side};
use router_core::geom::Point;

use crate::error::{Diagnostic, DsnError};
use crate::model::{
    ClassSpec, Design, ImageSpec, KeepoutSpec, LayerSpec, LayerType, NetSpec, PadstackSpec, ParserInfo, PinRef,
    PinSpec, PlaceSpec, PlaneSpec, RuleSpec,
};
use crate::reader::{Reader, Res, switch_on};
use crate::sexpr::{self, Atom, List};
use crate::units::{DsnUnit, Resolution};

/// Parses a Specctra `.dsn` document into a [`Design`].
///
/// Coordinates are converted to nanometers using `(unit …)` (or the resolution unit when
/// `(unit …)` is absent). Unknown sections are ignored; problems that do not prevent
/// interpretation are collected in [`Design::warnings`].
pub fn parse_dsn(src: &str) -> Result<Design, DsnError> {
    let doc = sexpr::parse(src)?;
    let mut r = Reader::new(src, 1, 1);
    match doc.head() {
        "pcb" => {}
        "session" => return Err(r.err(doc.span, "this is a `.ses` session file, not a `.dsn` design")),
        other => return Err(r.err(doc.span, format!("expected `(pcb …)`, found `({other} …)`"))),
    }
    let mut warnings = Vec::new();

    let parser = parse_parser(doc.child("parser"));
    let resolution = match doc.child("resolution") {
        Some(l) => parse_resolution(&r, l)?,
        None => {
            warnings.push(Diagnostic::at(r.loc(doc.span), "no `(resolution …)`; assuming KiCad's `um 10`"));
            Resolution::KICAD
        }
    };
    let unit = match doc.child("unit") {
        Some(l) => parse_unit(&r, r.atom(l, 0, "unit")?)?,
        None => resolution.unit,
    };
    r.set_scale(unit.nm(), 1);

    let mut d = Design {
        name: doc.atom(0).map(|a| a.text.to_owned()).unwrap_or_default(),
        parser,
        resolution,
        unit,
        layers: Vec::new(),
        boundaries: Vec::new(),
        keepouts: Vec::new(),
        planes: Vec::new(),
        vias: Vec::new(),
        rule: RuleSpec::default(),
        placements: Vec::new(),
        images: Vec::new(),
        padstacks: Vec::new(),
        nets: Vec::new(),
        classes: Vec::new(),
        wires: Vec::new(),
        wire_vias: Vec::new(),
        warnings,
    };

    if let Some(s) = doc.child("structure") {
        parse_structure(&r, s, &mut d)?;
    } else {
        return Err(r.err(doc.span, "missing `(structure …)` section"));
    }
    if let Some(p) = doc.child("placement") {
        d.placements = parse_placement(&r, p)?;
    }
    if let Some(lib) = doc.child("library") {
        parse_library(&r, lib, &mut d)?;
    }
    if let Some(n) = doc.child("network") {
        parse_network(&r, n, &mut d)?;
    }
    if let Some(w) = doc.child("wiring") {
        for l in w.lists() {
            match l.head() {
                "wire" => match r.wire(l) {
                    Ok(wire) => d.wires.push(wire),
                    Err(e) => d.warnings.push(Diagnostic::new(format!("skipped wire: {e}"))),
                },
                "via" => d.wire_vias.push(r.via(l)?),
                _ => {}
            }
        }
    }
    Ok(d)
}

pub(crate) fn parse_parser(l: Option<&List<'_>>) -> ParserInfo {
    let mut p = ParserInfo::default();
    let Some(l) = l else { return p };
    if let Some(c) = l.child("string_quote").and_then(|q| q.atom(0)).and_then(|a| a.text.chars().next()) {
        p.string_quote = c;
    }
    if let Some(s) = l.child("space_in_quoted_tokens") {
        p.space_in_quoted_tokens = switch_on(Some(s));
    }
    p.host_cad = l.child("host_cad").and_then(|h| h.atom(0)).map(|a| a.text.to_owned());
    p.host_version = l.child("host_version").and_then(|h| h.atom(0)).map(|a| a.text.to_owned());
    p
}

pub(crate) fn parse_unit(r: &Reader<'_>, a: &Atom<'_>) -> Res<DsnUnit> {
    DsnUnit::parse(a.text).ok_or_else(|| r.err(a.span, format!("unknown unit `{}`", a.text)))
}

pub(crate) fn parse_resolution(r: &Reader<'_>, l: &List<'_>) -> Res<Resolution> {
    let unit = parse_unit(r, r.atom(l, 0, "unit")?)?;
    let n = r.atom(l, 1, "steps per unit")?;
    let per_unit = r.int(n)?;
    if per_unit <= 0 {
        return Err(r.err(n.span, "resolution must be positive"));
    }
    Ok(Resolution { unit, per_unit })
}

fn parse_rule(r: &Reader<'_>, l: &List<'_>) -> Res<RuleSpec> {
    let width = l.child("width").map(|w| r.length(r.atom(w, 0, "width")?)).transpose()?;
    // The untyped clearance is the default; typed ones (`default_smd`, `smd_smd`) refine it.
    let clearance = l
        .children("clearance")
        .find(|c| c.child("type").is_none())
        .or_else(|| l.child("clearance"))
        .map(|c| r.length(r.atom(c, 0, "clearance")?))
        .transpose()?;
    Ok(RuleSpec { width, clearance })
}

fn parse_keepout(r: &Reader<'_>, l: &List<'_>) -> Res<KeepoutSpec> {
    let kind = match l.head() {
        "via_keepout" => KeepoutKind::Via,
        "wire_keepout" => KeepoutKind::Track,
        _ => KeepoutKind::All,
    };
    let name = l.atom(0).map(|a| a.text.to_owned()).filter(|s| !s.is_empty());
    Ok(KeepoutSpec { name, kind, shape: r.find_shape(l)?, windows: windows(r, l)? })
}

/// The `(window SHAPE)` cut-outs of a keepout or plane.
fn windows(r: &Reader<'_>, l: &List<'_>) -> Res<Vec<crate::model::LayerShape>> {
    l.children("window").map(|w| r.find_shape(w)).collect()
}

fn is_keepout(head: &str) -> bool {
    matches!(head, "keepout" | "via_keepout" | "wire_keepout")
}

fn parse_structure(r: &Reader<'_>, s: &List<'_>, d: &mut Design) -> Res<()> {
    for l in s.lists() {
        match l.head() {
            "layer" => {
                let kind = match l.child("type").and_then(|t| t.atom(0)).map(|a| a.text) {
                    None | Some("signal") => LayerType::Signal,
                    Some("power") => LayerType::Power,
                    Some("mixed") => LayerType::Mixed,
                    Some("jumper") => LayerType::Jumper,
                    Some(other) => return Err(r.err(l.span, format!("unknown layer type `{other}`"))),
                };
                let index = match l.child("property").and_then(|p| p.child("index")) {
                    Some(i) => Some(
                        u32::try_from(r.int(r.atom(i, 0, "index")?)?)
                            .map_err(|_| r.err(i.span, "layer index must be non-negative"))?,
                    ),
                    None => None,
                };
                d.layers.push(LayerSpec { name: r.text(l, 0, "layer name")?, kind, index, loc: r.loc(l.span) });
            }
            "boundary" => d.boundaries.push(r.find_shape(l)?),
            h if is_keepout(h) => d.keepouts.push(parse_keepout(r, l)?),
            "plane" => d.planes.push(PlaneSpec {
                net: r.text(l, 0, "net name")?,
                shape: r.find_shape(l)?,
                windows: windows(r, l)?,
            }),
            "via" => d.vias.extend(l.atoms().map(|a| a.text.to_owned())),
            "rule" => d.rule = parse_rule(r, l)?,
            _ => {}
        }
    }
    Ok(())
}

pub(crate) fn parse_placement(r: &Reader<'_>, p: &List<'_>) -> Res<Vec<PlaceSpec>> {
    let mut out = Vec::new();
    for comp in p.children("component") {
        let image = r.text(comp, 0, "image name")?;
        for place in comp.children("place") {
            let refdes = r.text(place, 0, "reference designator")?;
            let atoms: Vec<&Atom<'_>> = place.atoms().collect();
            let position = match atoms.get(1..3) {
                Some([x, y]) => Some(Point::new(r.coord(x)?, r.coord(y)?)),
                _ => None,
            };
            let side = match atoms.get(3).map(|a| a.text) {
                None | Some("front") => Side::Front,
                Some("back") => Side::Back,
                Some(other) => return Err(r.err(atoms[3].span, format!("unknown side `{other}`"))),
            };
            let rotation_mdeg = atoms.get(4).map(|a| r.angle(a)).transpose()?.unwrap_or(0);
            let part_number = place.child("PN").and_then(|pn| pn.atom(0)).map(|a| a.text.to_owned());
            out.push(PlaceSpec {
                image: image.clone(),
                refdes,
                position,
                side,
                rotation_mdeg,
                part_number,
                loc: r.loc(place.span),
            });
        }
    }
    Ok(out)
}

pub(crate) fn parse_padstack(r: &Reader<'_>, l: &List<'_>) -> Res<PadstackSpec> {
    let shapes = l.children("shape").map(|s| r.find_shape(s)).collect::<Res<Vec<_>>>()?;
    Ok(PadstackSpec {
        name: r.text(l, 0, "padstack name")?,
        shapes,
        attach: switch_on(l.child("attach")),
        loc: r.loc(l.span),
    })
}

fn parse_library(r: &Reader<'_>, lib: &List<'_>, d: &mut Design) -> Res<()> {
    for l in lib.lists() {
        match l.head() {
            "image" => {
                let mut img = ImageSpec {
                    name: r.text(l, 0, "image name")?,
                    pins: Vec::new(),
                    keepouts: Vec::new(),
                    loc: r.loc(l.span),
                };
                for c in l.lists() {
                    match c.head() {
                        "pin" => {
                            let atoms: Vec<&Atom<'_>> = c.atoms().collect();
                            let [ps, name, x, y] = atoms[..] else {
                                return Err(r.err(c.span, "expected `(pin PADSTACK [(rotate R)] NAME X Y)`"));
                            };
                            let rotation_mdeg = match c.child("rotate") {
                                Some(rot) => r.angle(r.atom(rot, 0, "angle")?)?,
                                None => 0,
                            };
                            img.pins.push(PinSpec {
                                padstack: ps.text.to_owned(),
                                name: name.text.to_owned(),
                                offset: Point::new(r.coord(x)?, r.coord(y)?),
                                rotation_mdeg,
                                loc: r.loc(c.span),
                            });
                        }
                        h if is_keepout(h) => img.keepouts.push(parse_keepout(r, c)?),
                        _ => {}
                    }
                }
                d.images.push(img);
            }
            "padstack" => d.padstacks.push(parse_padstack(r, l)?),
            _ => {}
        }
    }
    Ok(())
}

/// Groups the atoms of a `(pins …)` list into pin references: tokens that touch (no
/// whitespace between them, as in `"J 1"-"Pad 1"`) belong to the same reference.
fn pin_refs(r: &Reader<'_>, l: &List<'_>) -> Vec<PinRef> {
    let mut refs: Vec<PinRef> = Vec::new();
    let mut last_end = None;
    for a in l.atoms() {
        if last_end == Some(a.span.start) {
            if let Some(cur) = refs.last_mut() {
                cur.parts.push((a.text.to_owned(), a.quoted));
            }
        } else {
            refs.push(PinRef { parts: vec![(a.text.to_owned(), a.quoted)], loc: r.loc(a.span) });
        }
        last_end = Some(a.span.end);
    }
    refs
}

fn parse_network(r: &Reader<'_>, n: &List<'_>, d: &mut Design) -> Res<()> {
    for l in n.lists() {
        match l.head() {
            "net" => {
                let pins = l.children("pins").flat_map(|p| pin_refs(r, p)).collect();
                d.nets.push(NetSpec { name: r.text(l, 0, "net name")?, pins, loc: r.loc(l.span) });
            }
            "class" => {
                let name = r.text(l, 0, "class name")?;
                let nets = l.atoms().skip(1).map(|a| a.text.to_owned()).collect();
                let via = l
                    .child("circuit")
                    .and_then(|c| c.child("use_via"))
                    .and_then(|u| u.atom(0))
                    .map(|a| a.text.to_owned());
                let rule = l.child("rule").map(|ru| parse_rule(r, ru)).transpose()?.unwrap_or_default();
                d.classes.push(ClassSpec { name, nets, via, rule, loc: r.loc(l.span) });
            }
            _ => {}
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::ShapeSpec;
    use router_core::board::FixedState;

    const MINI: &str = r#"
(pcb "mini.dsn"
  (parser (string_quote ") (space_in_quoted_tokens on) (host_cad "KiCad's Pcbnew") (host_version "8.0.0"))
  (resolution um 10)
  (unit mm)
  (structure
    (layer F.Cu (type signal) (property (index 0)))
    (layer In1.Cu (type power) (property (index 1)))
    (layer B.Cu (type signal) (property (index 2)))
    (boundary (path pcb 0  0 0  20 0  20 -10  0 -10  0 0))
    (keepout "MH" (circle signal 3 2 -2))
    (via_keepout (rect F.Cu 5 -5 6 -6))
    (plane GND (polygon In1.Cu 0  0 0  20 0  20 -10  0 -10))
    (via "Via[0-2]_600:300_um" "Via[0-1]_300:150_um")
    (rule (width 0.2) (clearance 0.15) (clearance 0.1 (type smd_smd)))
  )
  (placement
    (component R0402 (place R1 5 -5 front 90.5 (PN "10k")) (place R2 10 -5 back 270))
    (component "Conn 2" (place J1 15.25 -2.5))
  )
  (library
    (image R0402
      (pin Rect[T]Pad_500x600_um 1 -0.5 0)
      (pin Rect[T]Pad_500x600_um (rotate 45) 2 0.5 0)
      (keepout "" (circle F.Cu 0.2 0 0))
    )
    (image "Conn 2"
      (pin Oval (rotate 90) "Pad 1" 0 0)
      (pin Poly 2 2.54 0)
    )
    (padstack Rect[T]Pad_500x600_um (shape (rect F.Cu -0.25 -0.3 0.25 0.3)) (attach off))
    (padstack Oval (shape (path F.Cu 1 -0.25 0 0.25 0)) (shape (path B.Cu 1 -0.25 0 0.25 0)))
    (padstack Poly (shape (polygon F.Cu 0.05 -0.5 -0.5 0.5 -0.5 0 0.5)) (attach on))
  )
  (network
    (net GND (pins R1-1 "J1"-"Pad 1"))
    (net "Net (R1-2)" (pins R1-2 R2-1 J1-2))
    (class kicad_default "" GND "Net (R1-2)" (circuit (use_via Via[0-2]_600:300_um)) (rule (width 0.25) (clearance 0.2)))
  )
  (wiring
    (wire (path F.Cu 0.25 5.5 -5 10 -5 10 -2) (net "Net (R1-2)") (type protect))
    (wire (qarc F.Cu 0.25 0 0 1 1 0 1) (net GND))
    (via "Via[0-2]_600:300_um" 10 -2 (net "Net (R1-2)"))
  )
)
"#;

    #[test]
    fn parses_every_section() {
        let d = parse_dsn(MINI).unwrap();
        assert_eq!(d.name, "mini.dsn");
        assert_eq!(d.parser.host_cad.as_deref(), Some("KiCad's Pcbnew"));
        assert_eq!(d.resolution, Resolution::KICAD);
        assert_eq!(d.unit, DsnUnit::Mm);
        assert_eq!(d.layers.len(), 3);
        assert_eq!(d.layers[1].kind, LayerType::Power);
        assert_eq!(d.layers[2].index, Some(2));
        assert_eq!(d.boundaries[0].layer, "pcb");
        assert!(matches!(&d.boundaries[0].shape, ShapeSpec::Path { points, .. } if points.len() == 5));
        assert_eq!(d.keepouts.len(), 2);
        assert_eq!(d.keepouts[0].name.as_deref(), Some("MH"));
        assert_eq!(d.keepouts[1].kind, KeepoutKind::Via);
        assert_eq!(d.planes[0].net, "GND");
        assert_eq!(d.vias, ["Via[0-2]_600:300_um", "Via[0-1]_300:150_um"]);
        assert_eq!(d.rule, RuleSpec { width: Some(200_000), clearance: Some(150_000) });

        assert_eq!(d.placements.len(), 3);
        let r1 = &d.placements[0];
        assert_eq!(
            (r1.refdes.as_str(), r1.position, r1.rotation_mdeg),
            ("R1", Some(Point::new(5_000_000, -5_000_000)), 90_500)
        );
        assert_eq!(r1.part_number.as_deref(), Some("10k"));
        assert_eq!(d.placements[1].side, Side::Back);
        assert_eq!(d.placements[2].image, "Conn 2");
        assert_eq!(d.placements[2].position, Some(Point::new(15_250_000, -2_500_000)));

        assert_eq!(d.images.len(), 2);
        assert_eq!(d.images[0].pins[1].rotation_mdeg, 45_000);
        assert_eq!(d.images[0].keepouts.len(), 1);
        assert_eq!(d.images[1].pins[0].name, "Pad 1");
        assert_eq!(d.padstacks.len(), 3);
        assert!(d.padstacks[2].attach && !d.padstacks[0].attach);
        assert!(matches!(d.padstacks[2].shapes[0].shape, ShapeSpec::Polygon { aperture: 50_000, .. }));

        assert_eq!(d.nets[0].pins.len(), 2);
        assert_eq!(
            d.nets[0].pins[1].parts,
            [("J1".to_owned(), true), ("-".to_owned(), false), ("Pad 1".to_owned(), true)]
        );
        assert_eq!(d.nets[1].name, "Net (R1-2)");
        assert_eq!(d.nets[1].pins.iter().map(PinRef::text).collect::<Vec<_>>(), ["R1-2", "R2-1", "J1-2"]);
        assert_eq!(d.classes[0].nets, ["", "GND", "Net (R1-2)"]);
        assert_eq!(d.classes[0].via.as_deref(), Some("Via[0-2]_600:300_um"));
        assert_eq!(d.classes[0].rule.width, Some(250_000));

        assert_eq!(d.wires.len(), 1, "the qarc wire is skipped");
        assert_eq!(d.wires[0].fixed, FixedState::UserFixed);
        assert!(d.warnings.iter().any(|w| w.message.contains("qarc")), "{:?}", d.warnings);
        assert_eq!(d.wire_vias[0].position, Point::new(10_000_000, -2_000_000));
        assert_eq!(d.wire_vias[0].fixed, FixedState::Unfixed);
    }

    #[test]
    fn reports_locations() {
        let e = parse_dsn("(pcb x (structure (layer F.Cu (type wibble))))").unwrap_err();
        assert!(e.to_string().starts_with("1:19:"), "{e}");
        let e = parse_dsn("(pcb x\n (unit um)\n (structure\n  (boundary (rect pcb 0 0 1e30 1))))").unwrap_err();
        assert!(e.to_string().starts_with("4:"), "{e}");
        let e = parse_dsn("(session x)").unwrap_err();
        assert!(e.to_string().contains(".ses"), "{e}");
        let e = parse_dsn("(pcb x (unit furlong) (structure))").unwrap_err();
        assert!(e.to_string().contains("furlong"), "{e}");
    }
}
