//! The pipeline runs the same code as calling the stages by hand, and its extension points
//! (custom stages, observers, errors) behave.

use router_bga::{DetectOptions, FanoutOptions};
use router_core::Board;
use router_core::fixtures::{self, BgaFixtureSpec};
use router_engine::RouteOptions;
use router_pipeline::{
    CleanHeld, Context, Fanout, Lattice, Observer, Pipeline, Route, StageError, StageReport, StageRun,
};

const NETS: [&str; 3] = ["DDR_DQ0", "DDR_DQ1", "DDR_DM0"];

fn board() -> Board {
    fixtures::bga_ddr_fixture(&BgaFixtureSpec::default()).board
}

/// Tracks and vias, in arena order, as comparable values.
fn copper(b: &Board) -> (Vec<String>, Vec<String>) {
    (
        b.tracks().map(|(_, t)| format!("{:?} {:?} {:?} {}", t.net, t.layer, t.seg, t.width)).collect(),
        b.vias().map(|(_, v)| format!("{:?} {:?} {:?}", v.net, v.position, v.layers)).collect(),
    )
}

#[test]
fn same_result_as_the_stages_by_hand() {
    // By hand: fan out on the router's lattice, then route on it.
    let mut a = board();
    let nets: Vec<_> = NETS.iter().map(|n| a.net_by_name(n).unwrap()).collect();
    let d = RouteOptions::default();
    let lattice = router_bga::board_lattice(&a, d.pitch, 100).unwrap_or((d.pitch, d.grid_origin));
    let det = router_bga::detect_bgas(&a, &DetectOptions::default());
    for arr in &det.arrays {
        let o = FanoutOptions { routing_lattice: Some(lattice), ..FanoutOptions::default() };
        router_bga::fanout(&mut a, std::slice::from_ref(arr), &o);
    }
    let (pitch, grid_origin) = router_bga::board_lattice(&a, d.pitch, 100).unwrap_or((d.pitch, d.grid_origin));
    let by_hand = router_engine::route_board(
        &mut a,
        &RouteOptions { nets: Some(nets.clone()), pitch, grid_origin, snap: 100, ..RouteOptions::default() },
    );

    // The pipeline.
    let mut b = board();
    let run = Pipeline::new(100)
        .fanout(Fanout::default())
        .route(Route { options: RouteOptions { nets: Some(nets), ..RouteOptions::default() } })
        .run(&mut b)
        .unwrap();
    assert_eq!(run.stages.iter().map(|s| s.name.as_str()).collect::<Vec<_>>(), ["fanout", "route"]);
    let r = run.route().unwrap();
    assert_eq!((r.converged, r.tracks, r.vias), (by_hand.converged, by_hand.tracks, by_hand.vias));
    assert!(r.connections.iter().all(|c| c.routed), "{:?}", r.failed);
    assert_eq!(copper(&a), copper(&b));
}

/// A custom stage: counts tracks, or fails when asked to.
struct CountTracks {
    fail: bool,
}

impl router_pipeline::Stage for CountTracks {
    fn name(&self) -> &str {
        "count_tracks"
    }
    fn run(&mut self, board: &mut Board, ctx: &Context) -> Result<StageReport, StageError> {
        if self.fail {
            return Err(format!("refused at snap {}", ctx.snap).into());
        }
        Ok(StageReport::Custom(Box::new(board.tracks().count())))
    }
}

#[derive(Default)]
struct Events(Vec<String>);

impl Observer for Events {
    fn stage_started(&mut self, name: &str, _: &Board) {
        self.0.push(format!("start {name}"));
    }
    fn stage_finished(&mut self, run: &StageRun, board: &Board) {
        self.0.push(format!("done {} ({} tracks)", run.name, board.tracks().count()));
    }
}

#[test]
fn custom_stages_and_observers_see_the_board_between_stages() {
    let mut b = board();
    let before = b.tracks().count();
    let mut ev = Events::default();
    let run = Pipeline::new(100)
        .lattice(Lattice::Fixed { pitch: 200_000, origin: router_core::Point::ORIGIN })
        .stage(CountTracks { fail: false })
        .fanout(Fanout::default())
        .stage(CountTracks { fail: false })
        .run_observed(&mut b, &mut ev)
        .unwrap();
    let counts: Vec<usize> = run
        .stages
        .iter()
        .filter_map(|s| match &s.report {
            StageReport::Custom(c) => c.downcast_ref::<usize>().copied(),
            _ => None,
        })
        .collect();
    let after = b.tracks().count();
    assert!(after > before);
    assert_eq!(counts, [before, after]);
    assert_eq!(
        ev.0,
        [
            "start count_tracks".to_owned(),
            format!("done count_tracks ({before} tracks)"),
            "start fanout".to_owned(),
            format!("done fanout ({after} tracks)"),
            "start count_tracks".to_owned(),
            format!("done count_tracks ({after} tracks)"),
        ]
    );
    assert!(run.fanout().is_some_and(|f| f.arrays.len() == f.detection.arrays.len()));
}

#[test]
fn a_failing_stage_stops_the_pipeline_and_names_itself() {
    let mut b = board();
    let before = b.tracks().count();
    let e = Pipeline::new(100)
        .stage(CountTracks { fail: true })
        .fanout(Fanout::default())
        .run(&mut b)
        .err()
        .expect("the stage fails");
    assert_eq!(e.stage, "count_tracks");
    assert_eq!(e.to_string(), "stage count_tracks: refused at snap 100");
    assert_eq!(b.tracks().count(), before, "later stages did not run");
}

/// Counts the unlocked tracks the stage sees (and fails if asked to).
struct CountUnfixed {
    fail: bool,
}

impl router_pipeline::Stage for CountUnfixed {
    fn name(&self) -> &str {
        "count_unfixed"
    }
    fn run(&mut self, board: &mut Board, _: &Context) -> Result<StageReport, StageError> {
        let n = unfixed(board);
        if self.fail {
            return Err("refused".into());
        }
        Ok(StageReport::Custom(Box::new(n)))
    }
}

fn unfixed(b: &Board) -> usize {
    b.tracks().filter(|(_, t)| t.fixed == router_core::FixedState::Unfixed).count()
}

#[test]
fn held_copper_is_locked_for_later_stages_and_released_after() {
    let mut b = fixtures::primitives_showcase();
    let before = unfixed(&b);
    assert!(before > 0, "the showcase has unlocked tracks");
    let keep = b.tracks().next().map(|(_, t)| t.net).unwrap();
    let kept = b.tracks().filter(|(_, t)| t.net == keep && t.fixed == router_core::FixedState::Unfixed).count();
    let run = Pipeline::new(100)
        .stage(CountUnfixed { fail: false })
        .hold(vec![keep])
        .stage(CountUnfixed { fail: false })
        .run(&mut b)
        .unwrap();
    let seen: Vec<usize> = run
        .stages
        .iter()
        .map(|s| match &s.report {
            StageReport::Custom(x) => *x.downcast_ref::<usize>().unwrap(),
            _ => unreachable!(),
        })
        .collect();
    assert_eq!(seen, [before, kept], "only the routed net's copper stays movable after the hold");
    assert_eq!(unfixed(&b), before, "released when the run ends");

    // A failing stage still releases what was held.
    let e = Pipeline::new(100).hold(Vec::new()).stage(CountUnfixed { fail: true }).run(&mut b);
    assert!(e.is_err());
    assert_eq!(unfixed(&b), before);
}

/// A board whose pairs meet their limits is not touched by the pair limits stage.
#[test]
fn pair_limits_leaves_pairs_within_their_limits_alone() {
    let mut b = board();
    let was = copper(&b);
    let run = Pipeline::new(100).pair_limits(router_pipeline::PairLimits::default()).run(&mut b).unwrap();
    assert_eq!(run.stages[0].name, "pair_limits");
    assert!(run.pair_limits().is_some_and(|r| *r == Default::default()));
    assert_eq!(copper(&b), was);
}

/// The last clean-up reports what it routed again; a board without router copper has
/// nothing for it to move.
#[test]
fn clean_joins_leaves_a_board_without_router_copper_alone() {
    let mut b = board();
    let was = copper(&b);
    let run = Pipeline::new(100).clean_joins().run(&mut b).unwrap();
    assert_eq!(run.stages[0].name, "clean_joins");
    assert!(matches!(run.stages[0].report, StageReport::CleanJoins(0)));
    assert_eq!(copper(&b), was);
}

/// A board without copper of the run inside its pours is left as it is.
#[test]
fn own_pour_stage_leaves_a_board_without_router_copper_alone() {
    let mut b = board();
    let was = copper(&b);
    let run = Pipeline::new(100).own_pour(Default::default()).run(&mut b).unwrap();
    assert_eq!(run.stages[0].name, "own_pour");
    assert!(matches!(run.stages[0].report, StageReport::OwnPour(0)));
    assert_eq!(copper(&b), was);
}

/// Two GND pads in one GND pour, joined by a track inside it that the run did not lay.
fn poured(fixed: router_core::FixedState) -> Board {
    use router_core::board::{Footprint, FootprintPin, Padstack, Placement, ThermalRelief, Zone, ZoneConnection};
    use router_core::rules::{LayerRule, NetClass, Rules};
    use router_core::units::{MM, UM};
    use router_core::{LayerId, Point, Polygon, Rect, Shape, Stackup};
    let (top, at) = (LayerId(0), |x: i64, y: i64| Point::new(x * MM, y * MM));
    let rules = Rules::new(NetClass::new("default", LayerRule::new(150 * UM, 150 * UM)));
    let edge = Polygon::from_rect(&Rect::new(Point::ORIGIN, at(20, 10)));
    let mut b = Board::new("t", Stackup::kicad_signal(2), rules, edge);
    let gnd = b.add_net("GND", None).unwrap();
    let pad = Shape::rect(Rect::from_center(Point::ORIGIN, 400 * UM, 400 * UM));
    let ps = b.add_padstack(Padstack::smd("p", top, pad));
    let pin = FootprintPin { name: "1".into(), padstack: ps, offset: Point::ORIGIN, rotation_mdeg: 0 };
    let fp = b.add_footprint(Footprint { name: "p".into(), pins: vec![pin], courtyard: None });
    for (name, x) in [("A", 5), ("B", 15)] {
        let c = b.place_component(name, fp, Placement::front(at(x, 5), 0)).unwrap();
        b.connect_pad(b.component(c).pads[0], gnd).unwrap();
    }
    b.add_zone(Zone {
        name: None,
        net: gnd,
        layer: top,
        outline: Polygon::from_rect(&Rect::new(at(1, 1), at(19, 9))),
        priority: 0,
        holes: Vec::new(),
        thermal: Some(ThermalRelief { connection: ZoneConnection::Thermal, spoke_width: 300 * UM, gap: 250 * UM }),
        hatched: false,
        clearance: None,
        min_thickness: Some(200 * UM),
        remove_islands: None,
    })
    .unwrap();
    b.add_track(gnd, top, at(5, 5), at(15, 5), 150 * UM, fixed).unwrap();
    b
}

/// The design's own covered tracks go although the run holds them, unless asked to keep
/// them; ones the design locks never do. What is left is held again for later stages.
#[test]
fn own_pour_stage_takes_held_tracks_but_not_locked_ones() {
    use router_core::FixedState::{Unfixed, UserFixed};
    use router_pipeline::OwnPour;
    for (fixed, held, left) in [(Unfixed, true, 0), (Unfixed, false, 1), (UserFixed, true, 1)] {
        let mut b = poured(fixed);
        let other = b.add_net("S", None).unwrap();
        let far = |x| router_core::Point::new(x * router_core::units::MM, 500_000);
        b.add_track(other, router_core::LayerId(1), far(2), far(4), 150_000, Unfixed).unwrap();
        let run = Pipeline::new(100)
            .hold(Vec::new())
            .own_pour(OwnPour { held })
            .stage(CountUnfixed { fail: false })
            .run(&mut b)
            .unwrap();
        assert!(matches!(run.stages[0].report, StageReport::OwnPour(n) if n == 1 - left), "{fixed:?} {held}");
        let StageReport::Custom(seen) = &run.stages[1].report else { unreachable!() };
        assert_eq!(seen.downcast_ref::<usize>(), Some(&0), "held again after the stage");
        assert_eq!(b.tracks().count(), left + 1);
        assert!(b.tracks().all(|(_, t)| t.fixed == if t.net == other { Unfixed } else { fixed }), "released");
    }
}

/// The clean-up of existing copper reaches held tracks of a power net, never a pair's, nor
/// locked ones; nothing of it happens unless its stage is asked for.
#[test]
fn clean_held_reshapes_plain_nets_only_and_on_request() {
    use router_core::FixedState::{Unfixed, UserFixed};
    use router_core::{LayerId, Point};
    let at = |x: i64, y: i64| Point::new(x * 1_000_000, y * 500_000);
    for (fixed, asked, cleaned) in [(Unfixed, true, true), (Unfixed, false, false), (UserFixed, true, false)] {
        let mut b = poured(Unfixed);
        let round = router_core::Shape::circle(Point::ORIGIN, 225_000);
        let ps = router_core::board::Padstack::through("v", b.stackup().all(), round, 200_000);
        let ps = b.add_padstack(ps);
        let [vcc, p, n] = ["VCC", "D_P", "D_N"].map(|n| b.add_net(n, None).unwrap());
        b.add_diff_pair("D", p, n, None).unwrap();
        for (k, net) in [vcc, p, n].into_iter().enumerate() {
            let y = 4 + 4 * k as i64;
            // Drawn twice between two vias, the second a little short.
            for x in [2, 9] {
                b.add_via(net, at(x, y), ps, None, UserFixed).unwrap();
            }
            b.add_track(net, LayerId(1), at(2, y), at(9, y), 150_000, fixed).unwrap();
            b.add_track(net, LayerId(1), at(2, y), at(8, y), 150_000, fixed).unwrap();
        }
        let of = |b: &Board, net| -> Vec<_> {
            b.tracks().filter(|(_, t)| t.net == net).map(|(i, t)| (i, t.clone())).collect()
        };
        let was = b.clone();
        let pipeline = Pipeline::new(100).hold(Vec::new());
        let pipeline = if asked { pipeline.clean_held(CleanHeld { own_pour: true }) } else { pipeline };
        pipeline.stage(CountUnfixed { fail: false }).run(&mut b).unwrap();
        assert_eq!(of(&b, vcc).len(), if cleaned { 1 } else { 2 }, "{fixed:?} {asked}");
        assert!(of(&b, vcc).iter().all(|(_, t)| t.fixed == fixed), "locks as they were");
        for net in [p, n] {
            assert_eq!(of(&b, net), of(&was, net));
        }
    }
}

/// The stages that reshape pours reach the design's unlocked ground vias although the run holds
/// them, and only where asked for.
#[test]
fn pour_shape_stages_take_held_copper_on_request() {
    use router_core::FixedState::{Unfixed, UserFixed};
    use router_core::{Point, Polygon, Rect, Shape};
    let at = |x: i64, y: i64| Point::new(x * 100_000, y * 100_000);
    for (fixed, asked, gone) in [(Unfixed, true, 1), (Unfixed, false, 0), (UserFixed, true, 0)] {
        // Ground over the board and a rail over its right half, with a pad of each.
        let small = poured(Unfixed);
        let edge = Polygon::from_rect(&Rect::new(at(0, 0), at(300, 200)));
        let mut b = Board::new("t", small.stackup().clone(), small.rules.clone(), edge);
        let zone = small.zones().next().unwrap().1.clone();
        let round = Shape::circle(Point::ORIGIN, 225_000);
        let ps = b.add_padstack(router_core::board::Padstack::through("v", b.stackup().all(), round, 200_000));
        for (k, (name, x)) in [("GND", 1), ("VCC", 100)].into_iter().enumerate() {
            let net = b.add_net(name, None).unwrap();
            let outline = Polygon::from_rect(&Rect::new(at(x, 1), at(299, 199)));
            b.add_zone(router_core::board::Zone { net, priority: k as u32, outline, ..zone.clone() }).unwrap();
            let pin = router_core::board::FootprintPin {
                name: "1".into(),
                padstack: ps,
                offset: Point::ORIGIN,
                rotation_mdeg: 0,
            };
            let fp = router_core::board::Footprint { name: name.into(), pins: vec![pin], courtyard: None };
            let fp = b.add_footprint(fp);
            let place = router_core::board::Placement::front(at(x + 50, 100), 0);
            let c = b.place_component(format!("U{k}"), fp, place).unwrap();
            b.connect_pad(b.component(c).pads[0], net).unwrap();
        }
        let gnd = b.nets().find(|(_, n)| n.name == "GND").unwrap().0;
        for (p, fixed) in [(at(80, 90), UserFixed), (at(80, 110), UserFixed), (at(96, 100), fixed)] {
            b.add_via(gnd, p, ps, None, fixed).unwrap();
        }
        let pipeline = Pipeline::new(100).hold(Vec::new());
        let pipeline = if asked { pipeline.clear_pour_edges().cover_slivers() } else { pipeline };
        let run = pipeline.stage(CountUnfixed { fail: false }).run(&mut b).unwrap();
        assert_eq!(b.vias().count(), 3 - gone, "{fixed:?} {asked}");
        assert!(b.pour_keepouts.is_empty(), "nothing thin");
        if asked {
            assert_eq!((&*run.stages[0].name, &*run.stages[1].name), ("clear_pour_edges", "cover_slivers"));
            assert!(matches!(&run.stages[0].report, StageReport::ClearPourEdges(e) if e.removed == gone));
        }
    }
}
