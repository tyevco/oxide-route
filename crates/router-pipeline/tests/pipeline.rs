//! The pipeline runs the same code as calling the stages by hand, and its extension points
//! (custom stages, observers, errors) behave.

use router_bga::{DetectOptions, FanoutOptions};
use router_core::Board;
use router_core::fixtures::{self, BgaFixtureSpec};
use router_engine::RouteOptions;
use router_pipeline::{Context, Fanout, Lattice, Observer, Pipeline, Route, StageError, StageReport, StageRun};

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
    let run = Pipeline::new(100).own_pour().run(&mut b).unwrap();
    assert_eq!(run.stages[0].name, "own_pour");
    assert!(matches!(run.stages[0].report, StageReport::OwnPour(0)));
    assert_eq!(copper(&b), was);
}
