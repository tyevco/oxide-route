//! `.ses` round-trip: board → SES → parse → apply to a fresh board → identical routing,
//! and the second-generation SES is byte-identical to the first.

use std::collections::BTreeSet;
use std::path::PathBuf;

use router_core::units::UM;
use router_core::{Board, FixedState, LayerId, Point};
use router_dsn::{
    ApplyOptions, Constraints, LoadOptions, LoadedBoard, Resolution, SesOptions, apply_session, parse_ses,
    read_dsn_file, write_ses,
};

fn fixture(name: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../tests/fixtures").join(name)
}

fn load() -> LoadedBoard {
    let mut lb = read_dsn_file(fixture("bga_ddr_fixture.dsn"), &LoadOptions::default()).unwrap();
    let c = Constraints::from_file(fixture("constraints.toml")).unwrap();
    c.apply(&mut lb.board);
    lb
}

fn pad(b: &Board, refdes: &str, pin: &str) -> Point {
    b.pad(b.pad_by_pin(refdes, pin).unwrap()).position
}

fn um(x: i64, y: i64) -> Point {
    Point::new(x * UM, y * UM)
}

/// Adds a little of everything: a polyline, a layer change, a blind via, a T-junction,
/// escape-locked fanout and a user-locked track.
fn route(b: &mut Board) {
    let (f, in2) = (LayerId(0), LayerId(2));
    let via = b.padstack_by_name("Via[0-5]_300:150_um").unwrap();
    let net = |b: &Board, n: &str| b.net_by_name(n).unwrap();

    // DDR_DQ0: F.Cu polyline (inserted out of order), through via, then In2.
    let dq0 = net(b, "DDR_DQ0");
    let p0 = pad(b, "U1", "F14");
    let (p1, p2, p3) = (p0 + um(400, 400), p0 + um(400 + 2_000, 400), um(36_000, -20_000));
    b.add_track(dq0, f, p1, p2, 135 * UM, FixedState::Unfixed).unwrap();
    b.add_track(dq0, f, p0, p1, 135 * UM, FixedState::Unfixed).unwrap();
    b.add_via(dq0, p2, via, None, FixedState::Unfixed).unwrap();
    b.add_track(dq0, in2, p2, p3, 95 * UM, FixedState::Unfixed).unwrap();

    // DDR_DQ1: escape-locked dog-bone to a blind F.Cu→In2.Cu via.
    let dq1 = net(b, "DDR_DQ1");
    let q0 = pad(b, "U1", "F15");
    let q1 = q0 + um(400, -400);
    b.add_track(dq1, f, q0, q1, 65 * UM, FixedState::EscapeLocked).unwrap();
    b.add_via(dq1, q1, via, Some((f, in2)), FixedState::EscapeLocked).unwrap();

    // DDR_DQ2: a T-junction on F.Cu.
    let dq2 = net(b, "DDR_DQ2");
    let t = um(30_000, -40_000);
    for end in [um(29_000, -40_000), um(31_000, -40_000), um(30_000, -41_000)] {
        b.add_track(dq2, f, t, end, 135 * UM, FixedState::Unfixed).unwrap();
    }

    // A user-locked GND track (KiCad keeps these itself; not written by default).
    let gnd = net(b, "GND");
    b.add_track(gnd, f, um(2_000, -2_000), um(4_000, -2_000), 300 * UM, FixedState::UserFixed).unwrap();
}

type TrackKey = (String, u8, (i64, i64), (i64, i64), i64);

fn tracks(b: &Board, include_user_fixed: bool) -> BTreeSet<TrackKey> {
    b.tracks()
        .filter(|(_, t)| include_user_fixed || t.fixed != FixedState::UserFixed)
        .map(|(_, t)| {
            let (a, c) = ((t.seg.a.x, t.seg.a.y), (t.seg.b.x, t.seg.b.y));
            (b.net(t.net).name.clone(), t.layer.0, a.min(c), a.max(c), t.width)
        })
        .collect()
}

fn vias(b: &Board) -> BTreeSet<(String, (i64, i64), u64)> {
    b.vias().map(|(_, v)| (b.net(v.net).name.clone(), (v.position.x, v.position.y), v.layers.0)).collect()
}

#[test]
fn ses_round_trip_is_lossless() {
    let mut lb = load();
    route(&mut lb.board);
    let out = write_ses(&lb.board, &lb.context, &SesOptions::default());
    let text = &out.text;

    // Header, preserved resolution and placement in resolution steps.
    assert!(text.starts_with("(session bga_ddr_fixture.ses\n  (base_design bga_ddr_fixture.dsn)"), "{text}");
    assert_eq!(text.matches("(resolution um 10)").count(), 2);
    assert!(text.contains("(place U1 150000 -250000 front 0)"), "{text}");
    assert!(text.contains("(host_cad \"KiCad's Pcbnew\")"));
    assert_eq!(out.off_grid, 0);

    // The blind via's padstack is synthesised and declared with only its three layers.
    assert_eq!(out.declared_padstacks, ["Via[0-2]_300:150_um", "Via[0-5]_300:150_um"]);
    let decl = &text[text.find("(padstack Via[0-2]_300:150_um").unwrap()..];
    let decl = &decl[..decl.find("(attach off)").unwrap()];
    assert_eq!(decl.matches("(circle ").count(), 3, "{decl}");
    for l in ["F.Cu", "In1.Cu", "In2.Cu"] {
        assert!(decl.contains(&format!("(circle {l} 3000 0 0)")), "{decl}");
    }

    // Wires: DQ0 F.Cu chain + DQ0 In2 + DQ1 escape + 3 T-arms; the locked GND track is omitted.
    assert_eq!((out.wires, out.segments, out.vias), (6, 7, 2));
    assert!(!text.contains("(net GND"), "{text}");
    assert!(!text.contains("(type protect)"));

    // Parse and apply to a freshly loaded board.
    let session = parse_ses(text).unwrap();
    assert_eq!(session.resolution, Resolution::KICAD);
    assert_eq!(session.placements.len(), 2);
    let mut fresh = load();
    let stats = apply_session(&mut fresh.board, &session, &ApplyOptions::default()).unwrap();
    assert!(stats.warnings.is_empty(), "{:?}", stats.warnings);
    assert_eq!((stats.tracks, stats.vias), (7, 2));
    assert_eq!(stats.padstacks_added, ["Via[0-2]_300:150_um"]);

    assert_eq!(tracks(&fresh.board, true), tracks(&lb.board, false));
    assert_eq!(vias(&fresh.board), vias(&lb.board));
    let blind = fresh.board.padstack(fresh.board.padstack_by_name("Via[0-2]_300:150_um").unwrap());
    assert_eq!(blind.drill, Some(150 * UM), "drill recovered from the KiCad-style name");

    // Second generation is byte-identical.
    let again = write_ses(&fresh.board, &fresh.context, &SesOptions::default());
    assert_eq!(again.text, out.text);
}

#[test]
fn applying_a_session_replaces_unlocked_routing_only() {
    let mut lb = load();
    route(&mut lb.board);
    let before = tracks(&lb.board, true);

    // include_fixed writes the GND track as protected; re-applying must not duplicate it.
    let out = write_ses(&lb.board, &lb.context, &SesOptions { include_fixed: true, ..SesOptions::default() });
    assert!(out.text.contains("(net GND") && out.text.contains("(type protect)"));
    let session = parse_ses(&out.text).unwrap();
    let stats = apply_session(&mut lb.board, &session, &ApplyOptions::default()).unwrap();
    assert_eq!((stats.removed_tracks, stats.removed_vias), (7, 2));
    assert_eq!(stats.tracks, 7, "the protected GND track already exists");
    assert_eq!(tracks(&lb.board, true), before);
    let locked = lb.board.tracks().filter(|(_, t)| t.fixed == FixedState::UserFixed).count();
    assert_eq!(locked, 1);
}

#[test]
fn session_problems_are_reported() {
    let lb = load();
    let ses = "(session s (placement (resolution um 10) (component X (place U1 0 0 front 0)))
      (routes (resolution um 10) (network_out (net NOPE (wire (path F.Cu 1000 0 0 10000 0))))))";
    let session = parse_ses(ses).unwrap();
    let mut b = lb.board.clone();
    let e = apply_session(&mut b, &session, &ApplyOptions::default()).unwrap_err();
    assert!(e.to_string().contains("NOPE"), "{e}");
    let stats = apply_session(&mut b, &session, &ApplyOptions { lenient: true, ..ApplyOptions::default() }).unwrap();
    let msgs: Vec<String> = stats.warnings.iter().map(ToString::to_string).collect();
    assert!(msgs.iter().any(|m| m.contains("moves component `U1`")), "{msgs:?}");
    assert!(msgs.iter().any(|m| m.contains("NOPE")), "{msgs:?}");

    // Off-grid coordinates are rounded and counted.
    let mut b = lb.board.clone();
    let gnd = b.net_by_name("GND").unwrap();
    b.add_track(
        gnd,
        LayerId(0),
        Point::new(1_000_050, -1_000_000),
        Point::new(2_000_000, -1_000_000),
        200_000,
        FixedState::Unfixed,
    )
    .unwrap();
    let out = write_ses(&b, &lb.context, &SesOptions::default());
    assert_eq!(out.off_grid, 1);
    assert!(out.text.contains("10001 -10000"), "1.00005 mm rounds half away from zero");
}
