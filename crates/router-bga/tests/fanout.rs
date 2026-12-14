//! Fanout: the synthetic 16×16 fixture (dog-bone and 0.5 mm via-in-pad), rotated and
//! back-side arrays, and the DSN fixture end to end through a `.ses` round trip.

use std::collections::BTreeSet;
use std::path::PathBuf;

use router_bga::{
    ArrayFanout, BallEscape, BallRole, DetectOptions, EscapeKind, FanoutOptions, FanoutStyle, Side, detect_bgas, fanout,
};
use router_core::board::{Footprint, FootprintPin, Padstack, Placement};
use router_core::fixtures::{self, BgaFixtureSpec};
use router_core::rules::{LayerRule, NetClass, Rules};
use router_core::units::{MM, UM};
use router_core::{Board, FixedState, LayerId, LayerSet, Point, Polygon, Rect, Shape, Stackup, drc};

/// (net, layer, a, b, width) of a track.
type TrackKey = (String, u8, (i64, i64), (i64, i64), i64);

/// Every escape is a connected chain from the ball to its terminal with no bend sharper
/// than 45° (interior angle ≥ 135°, no acid traps).
fn check_escape(board: &Board, e: &BallEscape) {
    let ball = board.pad(e.pad).position;
    let segs: Vec<_> = e.tracks.iter().map(|&t| board.track(t).clone()).collect();
    let mut at = ball;
    let mut prev: Option<(LayerId, Point)> = None;
    for (n, t) in segs.iter().enumerate() {
        if n == 1 {
            if let EscapeKind::DogBone { via, .. } = e.kind {
                at = board.via(via).position;
                prev = None;
            }
        }
        assert_eq!(t.seg.a, at, "{}: track {n} is not connected", e.name);
        let v = t.seg.b - t.seg.a;
        if let Some((l, pv)) = prev {
            if l == t.layer {
                let dot = pv.x as i128 * v.x as i128 + pv.y as i128 * v.y as i128;
                let n2 = (pv.x as i128 * pv.x as i128 + pv.y as i128 * pv.y as i128)
                    * (v.x as i128 * v.x as i128 + v.y as i128 * v.y as i128);
                assert!(dot > 0 && 2 * dot * dot >= n2 - n2 / 1_000_000, "{}: bend sharper than 45°", e.name);
            }
        }
        assert_eq!(t.fixed, FixedState::EscapeLocked);
        prev = Some((t.layer, v));
        at = t.seg.b;
    }
    if let Some(term) = e.terminal {
        if !segs.is_empty() {
            assert_eq!(term.point, at, "{}: terminal is not the end of the escape", e.name);
        }
    }
}

fn complete(f: &ArrayFanout) -> bool {
    f.escapes.iter().all(|e| !matches!(e.kind, EscapeKind::Failed(_) | EscapeKind::ViaOnly { .. }))
}

#[test]
fn synthetic_fixture_fans_out_completely_and_drc_clean() {
    let mut fx = fixtures::bga_ddr_fixture(&BgaFixtureSpec::default());
    let det = detect_bgas(&fx.board, &DetectOptions::default());
    let res = fanout(&mut fx.board, &det.arrays, &FanoutOptions::default());
    let b = &fx.board;
    let report = drc::check(b);
    assert!(report.is_clean(), "{:#?}", &report.violations[..report.violations.len().min(10)]);
    assert_eq!(res.len(), 2);
    for f in &res {
        assert!(
            complete(f),
            "{}: {:?}",
            f.refdes,
            f.escapes.iter().filter(|e| matches!(e.kind, EscapeKind::Failed(_))).collect::<Vec<_>>()
        );
        for e in &f.escapes {
            check_escape(b, e);
        }
    }
    // Every track and via on the board belongs to an escape and is escape-locked.
    let tracks: usize = res.iter().map(|f| f.escapes.iter().map(|e| e.tracks.len()).sum::<usize>()).sum();
    assert_eq!(b.track_count(), tracks);
    assert!(b.vias().all(|(_, v)| v.fixed == FixedState::EscapeLocked));

    let (u1, a1) = (&res[0], &det.arrays[0]);
    let s = u1.stats(b);
    assert_eq!((s.surface, s.dogbone, s.plane_drops, s.no_connect), (98, 68, 67, 4));
    let (in1, in2, in3, in4) = (LayerId(1), LayerId(2), LayerId(3), LayerId(4));
    let centre = b.component(a1.component).placement.position;
    let edge = 6_400 * UM; // outer ball centre (6.0 mm) + half a pitch
    let (mut on_side, mut ring2_in2, mut ring2, mut ring3_in3, mut ring3) = (0, 0, 0, 0, 0);
    for e in &u1.escapes {
        match (&e.role, &e.kind) {
            (BallRole::Signal, EscapeKind::Surface) => assert!(e.ring < 2, "{}", e.name),
            (BallRole::Signal, EscapeKind::DogBone { layer, .. }) => {
                assert!(e.ring >= 2, "{}", e.name);
                if e.ring == 2 {
                    ring2 += 1;
                    ring2_in2 += usize::from(*layer == in2);
                }
                if e.ring == 3 {
                    ring3 += 1;
                    ring3_in3 += usize::from(*layer == in3);
                }
            }
            (BallRole::Ground, EscapeKind::PlaneDrop { plane, .. }) => assert_eq!(*plane, Some(in1)),
            (BallRole::Power, EscapeKind::PlaneDrop { plane, .. }) => {
                let net = &b.net(e.net.unwrap()).name;
                assert_eq!(*plane, (net == "VDD_DDR").then_some(in4), "{net}");
            }
            (BallRole::NoConnect, EscapeKind::NoConnect) => {}
            other => panic!("{}: unexpected {other:?}", e.name),
        }
        if let Some(t) = e.terminal {
            // Terminals sit on the lattice line half a pitch outside the grid.
            let d = t.point - centre;
            assert!(d.x.abs().max(d.y.abs()) == edge && d.x.abs() <= edge && d.y.abs() <= edge, "{}: {d:?}", e.name);
            let (sx, sy) = e.side.vector();
            on_side += usize::from(d.x * sx + d.y * sy == edge);
        }
    }
    assert_eq!(on_side, 166, "every signal escapes towards its own side");
    assert!(
        ring2_in2 * 10 >= ring2 * 8 && ring3_in3 * 10 >= ring3 * 8,
        "ring→layer {ring2_in2}/{ring2} {ring3_in3}/{ring3}"
    );

    // Ring-1 surface escapes squeeze between perimeter balls at the neck-down width.
    let neck = b.rules.neckdown.unwrap().trace_width.max(b.rules.limits.min_trace_width);
    assert!(b.tracks().any(|(_, t)| t.width == neck));
    assert!(b.component(a1.component).neckdown);
}

#[test]
fn fanout_is_deterministic() {
    let run = || {
        let mut fx = fixtures::bga_ddr_fixture(&BgaFixtureSpec::default());
        let det = detect_bgas(&fx.board, &DetectOptions::default());
        fanout(&mut fx.board, &det.arrays, &FanoutOptions::default());
        let t: Vec<_> = fx.board.tracks().map(|(_, t)| (t.net, t.layer, t.seg, t.width)).collect();
        let v: Vec<_> = fx.board.vias().map(|(_, v)| (v.net, v.position, v.layers)).collect();
        (t, v)
    };
    assert_eq!(run(), run());
}

#[test]
fn via_in_pad_microvias_at_half_millimetre_pitch() {
    let spec = BgaFixtureSpec { pitch: 500 * UM, ball_diameter: 250 * UM, ..BgaFixtureSpec::default() };
    let mut fx = fixtures::bga_ddr_fixture(&spec);
    fx.board.rules.allow_via_in_pad = true;
    let det = detect_bgas(&fx.board, &DetectOptions { components: Some(vec![fx.soc]), ..DetectOptions::default() });
    let opts = FanoutOptions { style: FanoutStyle::ViaInPad, ..FanoutOptions::default() };
    let res = fanout(&mut fx.board, &det.arrays, &opts);
    let b = &fx.board;
    let report = drc::check(b);
    assert!(report.is_clean(), "{:#?}", &report.violations[..report.violations.len().min(10)]);
    assert!(complete(&res[0]));
    let s = res[0].stats(b);
    assert_eq!((s.surface, s.via_in_pad, s.plane_drops), (98, 68, 67));
    for e in &res[0].escapes {
        check_escape(b, e);
        let ball = b.pad(e.pad).position;
        match &e.kind {
            EscapeKind::ViaInPad { vias, layer } => {
                // A stack in the pad: a laser microvia over the 0.1 mm top dielectric, then
                // the dielectrics too deep for a laser drilled as one buried via.
                let spans: Vec<LayerSet> = vias.iter().map(|&v| b.via(v).layers).collect();
                assert!(vias.iter().all(|&v| b.via(v).position == ball));
                assert_eq!(spans[0], LayerSet::span(LayerId(0), LayerId(1)));
                assert!(b.is_microvia(b.via(vias[0])));
                if layer.0 > 1 {
                    assert_eq!(spans[1..], [LayerSet::span(LayerId(1), *layer)]);
                    assert!(!b.is_microvia(b.via(vias[1])));
                }
            }
            EscapeKind::PlaneDrop { vias, plane: Some(p) } => assert_eq!(vias.len(), (p.0 as usize).min(2)),
            _ => {}
        }
    }
    // At 0.8 mm the style falls back to dog-bones with a diagnostic.
    let mut fx = fixtures::bga_ddr_fixture(&BgaFixtureSpec::default());
    fx.board.rules.allow_via_in_pad = true;
    let det = detect_bgas(&fx.board, &DetectOptions { components: Some(vec![fx.soc]), ..DetectOptions::default() });
    let res = fanout(&mut fx.board, &det.arrays, &opts);
    assert!(res[0].diagnostics.iter().any(|d| d.contains("via-in-pad limit")), "{:?}", res[0].diagnostics);
    assert_eq!(res[0].stats(&fx.board).dogbone, 68);
}

/// The synthetic SoC at `pitch` (balls half the pitch), fanned out with the default
/// (automatic) style; `vippo` allows vias in pads.
fn auto_fanout(pitch_um: i64, vippo: bool) -> (Board, ArrayFanout) {
    let spec = BgaFixtureSpec { pitch: pitch_um * UM, ball_diameter: pitch_um * UM / 2, ..BgaFixtureSpec::default() };
    let mut fx = fixtures::bga_ddr_fixture(&spec);
    fx.board.rules.allow_via_in_pad = vippo;
    let det = detect_bgas(&fx.board, &DetectOptions { components: Some(vec![fx.soc]), ..DetectOptions::default() });
    let res = fanout(&mut fx.board, &det.arrays, &FanoutOptions::default()).remove(0);
    (fx.board, res)
}

#[test]
fn automatic_style_follows_the_geometry() {
    // 0.8 mm: vias fit between the balls with an escape channel: dog-bones, as before.
    let (b, f) = auto_fanout(800, true);
    let s = f.stats(&b);
    assert_eq!((s.surface, s.dogbone, s.via_in_pad, s.failed), (98, 68, 0, 0));

    // 0.5 mm: a dog-bone via would leave no escape channel between neighbouring vias, so
    // the inner balls get via-in-pad microvia stacks; ring 1 still escapes on the surface.
    let (b, f) = auto_fanout(500, true);
    let s = f.stats(&b);
    assert!(
        complete(&f),
        "{:?}",
        f.escapes.iter().filter(|e| matches!(e.kind, EscapeKind::Failed(_))).collect::<Vec<_>>()
    );
    assert_eq!((s.surface, s.dogbone, s.via_in_pad), (98, 0, 68));
    assert!(f.diagnostics.iter().any(|d| d.contains("using via-in-pad")), "{:?}", f.diagnostics);
    let report = drc::check(&b);
    assert!(report.is_clean(), "{:#?}", &report.violations[..report.violations.len().min(10)]);
    for e in &f.escapes {
        check_escape(&b, e);
    }

    // 0.4 mm: no trace fits between two balls, so only ring 0 escapes on the surface; every
    // other signal ball goes through a microvia stack in its pad.
    let (b, f) = auto_fanout(400, true);
    let s = f.stats(&b);
    assert!(complete(&f));
    assert!(f.escapes.iter().filter(|e| matches!(e.kind, EscapeKind::Surface)).all(|e| e.ring == 0));
    assert_eq!(s.surface + s.via_in_pad, 166);
    assert!(f.diagnostics.iter().any(|d| d.contains("only ring 0")), "{:?}", f.diagnostics);
    assert!(drc::check(&b).is_clean());
    // Both balls of a pair drop to one layer, as with dog-bones.
    let layer_of = |net| {
        f.escapes.iter().find(|e| e.net == Some(net)).and_then(|e| match e.kind {
            EscapeKind::ViaInPad { layer, .. } => Some(layer),
            _ => None,
        })
    };
    let mut pairs = 0;
    for (_, d) in b.diff_pairs() {
        if let (Some(lp), Some(ln)) = (layer_of(d.p), layer_of(d.n)) {
            assert_eq!(lp, ln, "{}", d.name);
            pairs += 1;
        }
    }
    assert!(pairs > 0, "some pair escapes through microvias at 0.4 mm");

    // 0.5 mm without via-in-pad: the fanout says why it cannot complete.
    let (_, f) = auto_fanout(500, false);
    assert!(f.diagnostics.iter().any(|d| d.contains("via-in-pad is not allowed")), "{:?}", f.diagnostics);
}

/// Perimeter power balls drop their vias one pitch outside the grid, in a row between the
/// escape terminals and open ground. A gap in that row passes one track on the array's own
/// grid. With the routing lattice aligned to the 0.8 mm arrays every gap has a lattice line
/// and the escapes end where they always did; aligned to a 0.65 mm SoC, the 0.8 mm DRAM's
/// gaps mostly have none, and the escapes that would be stuck behind the row are continued
/// through it.
#[test]
fn escapes_continue_past_outside_vias_the_routing_lattice_cannot_thread() {
    let run = |pitch_um: i64, with_lattice: bool| {
        let spec =
            BgaFixtureSpec { pitch: pitch_um * UM, ball_diameter: pitch_um * UM / 2, ..BgaFixtureSpec::default() };
        let mut fx = fixtures::bga_ddr_fixture(&spec);
        fx.board.rules.allow_via_in_pad = true;
        let det = detect_bgas(&fx.board, &DetectOptions::default());
        let lattice = router_bga::routing_lattice(&det.arrays, 200 * UM, 100).expect("lattice");
        let opts = FanoutOptions { routing_lattice: with_lattice.then_some(lattice), ..FanoutOptions::default() };
        let res = fanout(&mut fx.board, &det.arrays, &opts);
        let report = drc::check(&fx.board);
        assert!(report.is_clean(), "{pitch_um}: {:#?}", report.violations);
        // The DRAM: the array that is not the SoC.
        let (dram, out) = det.arrays.iter().zip(&res).find(|(a, _)| a.component != fx.soc).expect("DRAM array");
        assert_eq!(dram.pitch_x, 800 * UM);
        assert!(complete(out), "{pitch_um}: {:?}", out.diagnostics);
        for e in &out.escapes {
            check_escape(&fx.board, e);
        }
        // Terminals more than three quarters of a pitch outside the ball grid are past
        // the via row (the plain outside line is half a pitch out).
        let xs = dram.balls.iter().map(|b| b.position.x);
        let ys = dram.balls.iter().map(|b| b.position.y);
        let (x0, x1) = (xs.clone().min().unwrap(), xs.max().unwrap());
        let (y0, y1) = (ys.clone().min().unwrap(), ys.max().unwrap());
        let past = |p: Point| {
            let d = (x0 - p.x).max(p.x - x1).max(y0 - p.y).max(p.y - y1);
            d > dram.pitch_x * 3 / 4
        };
        let name = |e: &BallEscape| e.net.map(|n| fx.board.net(n).name.clone()).unwrap_or_default();
        out.escapes.iter().filter(|e| e.terminal.is_some_and(|t| past(t.point))).map(name).collect::<BTreeSet<_>>()
    };
    // Aligned lattice, or no lattice given: nothing changes.
    assert!(run(800, true).is_empty());
    assert!(run(650, false).is_empty());
    // Foreign lattice: some escapes go through, both legs of a pair together.
    let past = run(650, true);
    assert!(!past.is_empty());
    assert!(past.contains("DDR_DQS0_P") && past.contains("DDR_DQS0_N"), "{past:?}");
}

#[test]
fn routing_lattice_divides_the_finest_half_pitch() {
    // (array pitch µm, lattice pitch nm): the largest divisor of the half pitch ≤ 0.2 mm.
    for (pitch, want) in [(800, 200_000), (650, 162_500), (500, 125_000), (400, 200_000)] {
        let spec = BgaFixtureSpec { pitch: pitch * UM, ball_diameter: pitch * UM / 2, ..BgaFixtureSpec::default() };
        let fx = fixtures::bga_ddr_fixture(&spec);
        let det = detect_bgas(&fx.board, &DetectOptions::default());
        let (g, origin) = router_bga::routing_lattice(&det.arrays, 200 * UM, 100).expect("lattice");
        assert_eq!(g, want, "{pitch}");
        // Every ball of the finest array (the SoC) is a lattice node.
        let soc = det.arrays.iter().min_by_key(|a| a.pitch_x).unwrap();
        for ball in &soc.balls {
            let d = ball.position - origin;
            assert!(d.x % g == 0 && d.y % g == 0, "{pitch}: {} off the lattice", ball.name);
        }
    }
}

/// 6×6 0.8 mm array whose balls each connect to a far-away test pad; the four corner
/// balls share a GND net.
fn small_board(placement: Placement) -> Board {
    let mut rules = Rules::new(NetClass::new("default", LayerRule::new(100 * UM, 100 * UM)));
    rules.limits.min_via_pad = 300 * UM;
    let outline = Polygon::from_rect(&Rect::new(Point::new(-30 * MM, -30 * MM), Point::new(30 * MM, 30 * MM)));
    let mut b = Board::new("small", Stackup::kicad_signal(4), rules, outline);
    let all = b.stackup().all();
    let via =
        b.add_padstack(Padstack::through("Via[0-3]_400:200_um", all, Shape::circle(Point::ORIGIN, 200 * UM), 200 * UM));
    let default = b.rules.default_class();
    b.rules.class_mut(default).via_padstack = Some(via);
    let ball = b.add_padstack(Padstack::smd("ball", LayerId(0), Shape::circle(Point::ORIGIN, 200 * UM)));
    let tp = b.add_padstack(Padstack::smd("tp", LayerId(0), Shape::circle(Point::ORIGIN, 300 * UM)));
    let mut pins = Vec::new();
    for r in 0..6 {
        for c in 0..6 {
            let (x, y) = ((2 * c - 5) * 400 * UM, (5 - 2 * r) * 400 * UM);
            pins.push(FootprintPin {
                name: format!("{}{}", fixtures::jedec_row_name(r as usize), c + 1),
                padstack: ball,
                offset: Point::new(x, y),
                rotation_mdeg: 0,
            });
        }
    }
    let courtyard = Some(Polygon::from_rect(&Rect::from_center(Point::ORIGIN, 3 * MM, 3 * MM)));
    let fp = b.add_footprint(Footprint { name: "BGA36".into(), pins, courtyard });
    let tps = Footprint {
        name: "TP".into(),
        pins: (0..36)
            .map(|k| FootprintPin {
                name: format!("{k}"),
                padstack: tp,
                offset: Point::new((k - 18) * MM, 0),
                rotation_mdeg: 0,
            })
            .collect(),
        courtyard: None,
    };
    let tfp = b.add_footprint(tps);
    let u = b.place_component("U1", fp, placement).unwrap();
    let j = b.place_component("J1", tfp, Placement::front(Point::new(0, 22 * MM), 0)).unwrap();
    let gnd = b.add_net("GND", None).unwrap();
    let (upads, jpads) = (b.component(u).pads.clone(), b.component(j).pads.clone());
    for (k, (&pu, &pj)) in upads.iter().zip(&jpads).enumerate() {
        let corner = [0, 5, 30, 35].contains(&k);
        let net = if corner { gnd } else { b.add_net(format!("S{k}"), None).unwrap() };
        b.connect_pad(pu, net).unwrap();
        b.connect_pad(pj, net).unwrap();
    }
    b
}

#[test]
fn rotated_and_back_side_arrays() {
    for placement in [Placement::front(Point::new(MM, -2 * MM), 90_000), Placement::back(Point::new(-MM, MM), 270_000)]
    {
        let mut b = small_board(placement);
        let det = detect_bgas(&b, &DetectOptions::default());
        assert_eq!(det.arrays.len(), 1, "{:?}", det.rejected);
        let a = det.arrays[0].clone();
        let res = fanout(&mut b, &det.arrays, &FanoutOptions::default());
        let report = drc::check(&b);
        assert!(report.is_clean(), "{placement:?}: {:#?}", report.violations);
        assert!(complete(&res[0]), "{placement:?}: {:?}", res[0].escapes);
        let s = res[0].stats(&b);
        assert_eq!((s.surface, s.dogbone, s.plane_drops), (28, 4, 4), "{placement:?}");
        assert!(res[0].escapes.iter().all(|e| !matches!(e.kind, EscapeKind::PlaneDrop { plane: Some(_), .. })));
        for e in &res[0].escapes {
            check_escape(&b, e);
            // Each escape heads towards the board side the detector assigned.
            let Some(t) = e.terminal else {
                assert!(matches!(e.kind, EscapeKind::PlaneDrop { .. }), "{}: no terminal", e.name);
                continue;
            };
            let d = t.point - b.pad(e.pad).position;
            let (sx, sy) = e.side.vector();
            assert!(d.x * sx + d.y * sy > 0, "{placement:?} {}: {:?} → {d:?}", e.name, e.side);
            if matches!(e.kind, EscapeKind::Surface) {
                assert_eq!(t.layer, a.surface);
            }
        }
        if placement.side == router_core::board::Side::Back {
            assert_eq!(a.surface, LayerId(3));
            // Inner escapes use the layer nearest the bottom first.
            assert!(res[0].escapes.iter().any(|e| matches!(e.kind, EscapeKind::DogBone { layer: LayerId(2), .. })));
        }
        let _ = Side::ALL;
    }
}

#[test]
fn dsn_fixture_fanout_round_trips_through_ses() {
    use router_dsn::{
        ApplyOptions, Constraints, LoadOptions, SesOptions, apply_session, parse_ses, read_dsn_file, write_ses,
    };
    let dir = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../tests/fixtures");
    let load = || {
        let mut lb = read_dsn_file(dir.join("bga_ddr_fixture.dsn"), &LoadOptions::default()).unwrap();
        let applied = Constraints::from_file(dir.join("constraints.toml")).unwrap().apply(&mut lb.board);
        (lb, applied)
    };
    let (mut lb, applied) = load();
    let cfg = &applied.bga["default"];
    let det = detect_bgas(
        &lb.board,
        &DetectOptions { power_nets: cfg.power_nets.clone(), max_pitch: cfg.max_pitch, ..DetectOptions::default() },
    );
    let opts = FanoutOptions { via_padstack: cfg.via_padstack, ..FanoutOptions::default() };
    let res = fanout(&mut lb.board, &det.arrays, &opts);
    let report = drc::check(&lb.board);
    assert!(report.is_clean(), "{:#?}", report.violations);
    assert!(complete(&res[0]));
    let s = res[0].stats(&lb.board);
    assert_eq!((s.plane_drops, s.no_connect), (7, 240 - 12 - 7));
    assert_eq!(s.surface + s.dogbone, 12);

    let out = write_ses(&lb.board, &lb.context, &SesOptions::default());
    assert_eq!(out.declared_padstacks, ["Via[0-5]_300:150_um"]);
    assert_eq!(out.off_grid, 0, "escape geometry lies on the 0.1 µm session grid");
    let (mut fresh, _) = load();
    apply_session(&mut fresh.board, &parse_ses(&out.text).unwrap(), &ApplyOptions::default()).unwrap();
    let key = |b: &Board| -> BTreeSet<TrackKey> {
        b.tracks()
            .map(|(_, t)| {
                (b.net(t.net).name.clone(), t.layer.0, (t.seg.a.x, t.seg.a.y), (t.seg.b.x, t.seg.b.y), t.width)
            })
            .collect()
    };
    // Chaining may reverse a polyline; compare undirected.
    let undirected = |s: BTreeSet<TrackKey>| -> BTreeSet<TrackKey> {
        s.into_iter().map(|(n, l, a, b, w)| (n, l, a.min(b), a.max(b), w)).collect()
    };
    assert_eq!(undirected(key(&fresh.board)), undirected(key(&lb.board)));
    assert_eq!(fresh.board.via_count(), lb.board.via_count());
}

/// Both balls of a differential pair escape together: one side, one layer, the same kind
/// of escape (through vias if either ball is past the surface rings), ending side by side
/// (within one pitch on the side's outside line). On the synthetic board the DRAM's pairs
/// mix ring-1 and ring-2 balls, and its DQS1 pair straddles two sides.
#[test]
fn diff_pairs_escape_side_by_side() {
    let mut fx = fixtures::bga_ddr_fixture(&BgaFixtureSpec::default());
    let det = detect_bgas(&fx.board, &DetectOptions::default());
    let fo = fanout(&mut fx.board, &det.arrays, &FanoutOptions::default());
    let b = &fx.board;
    let mut checked = 0;
    for (a, arr) in fo.iter().zip(&det.arrays) {
        let pitch = arr.pitch_x.max(arr.pitch_y);
        let by_net: std::collections::HashMap<_, _> = a.escapes.iter().filter_map(|e| e.net.map(|n| (n, e))).collect();
        for (_, d) in b.diff_pairs() {
            let (Some(p), Some(n)) = (by_net.get(&d.p), by_net.get(&d.n)) else { continue };
            let (tp, tn) = (p.terminal.expect("P escaped"), n.terminal.expect("N escaped"));
            assert_eq!(p.side, n.side, "{} {}: one side", a.refdes, d.name);
            assert_eq!(tp.layer, tn.layer, "{} {}: one layer", a.refdes, d.name);
            let kind = |e: &BallEscape| matches!(e.kind, EscapeKind::Surface);
            assert_eq!(kind(p), kind(n), "{} {}: one kind of escape", a.refdes, d.name);
            let gap = (tp.point - tn.point).length();
            assert!(gap > 0.0 && gap <= pitch as f64 + 1.0, "{} {}: terminals {gap} nm apart", a.refdes, d.name);
            checked += 1;
        }
    }
    // DQS0, DQS1, CLK0 at both ends, plus USB at the BGA.
    assert_eq!(checked, 7);
}
