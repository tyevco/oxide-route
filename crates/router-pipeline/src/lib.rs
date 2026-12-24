//! The routing pipeline: the stages that turn a loaded [`Board`] into a routed one, in
//! order, as one library call.
//!
//! Front ends (DSN, KiCad, fixtures) build a `Board`; a [`Pipeline`] runs stages over it;
//! back ends write it out. The CLI, the benchmark and embedders all run the same code, so
//! a stage's order and inputs are decided in one place.
//!
//! ```no_run
//! # use router_pipeline::{Pipeline, Lattice};
//! # fn demo(board: &mut router_core::Board) -> Result<(), router_pipeline::PipelineError> {
//! let report = Pipeline::new(100) // snap: the design's resolution step, nm
//!     .fanout(Default::default())
//!     .route(Default::default())
//!     .optimize()
//!     .tune(Default::default())
//!     .run(board)?;
//! println!("converged: {:?}", report.route().map(|r| r.converged));
//! # Ok(()) }
//! ```
//!
//! Customisation: every built-in stage takes the engine's own options; [`Lattice`] picks
//! the routing grid; [`Pipeline::stage`] inserts any [`Stage`] of your own (a placement
//! tweak, a custom check, an export between stages); and an [`Observer`] sees every stage
//! start and finish with the board as it stands (progress logs, snapshots, rendering).
//! [`Pipeline::hold`] keeps copper the run must not touch locked for the later stages.

#![forbid(unsafe_code)]

use std::any::Any;
use std::collections::BTreeMap;
use std::time::{Duration, Instant};

use router_bga::{ArrayFanout, DetectOptions, Detection, FanoutOptions};
use router_core::ids::NetId;
use router_core::units::Coord;
use router_core::{Board, Point};
use router_engine::{
    OptimizeReport, PairLimitsReport, RouteOptions, RouteReport, SkewReport, TuneOptions, TuneReport, WindowTune,
};

/// The lattice the board is routed on. The fanout asks for it before the router does, so
/// escapes end where the router can pick them up.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum Lattice {
    /// Aligned to the finest BGA ([`router_bga::board_lattice`], at most the router's default
    /// pitch, on the snap grid), else the router's default pitch and origin.
    #[default]
    Auto,
    /// This pitch and origin.
    Fixed { pitch: Coord, origin: Point },
}

impl Lattice {
    /// The (pitch, origin) this lattice gives on `board`.
    pub fn resolve(&self, board: &Board, snap: Coord) -> (Coord, Point) {
        match *self {
            Lattice::Fixed { pitch, origin } => (pitch, origin),
            Lattice::Auto => {
                let d = RouteOptions::default();
                router_bga::board_lattice(board, d.pitch, snap).unwrap_or((d.pitch, d.grid_origin))
            }
        }
    }
}

/// What the run shares with every stage.
#[derive(Clone, Debug)]
pub struct Context {
    /// Output grid (nm): computed geometry is snapped to it, so a writer reproduces it
    /// exactly (the design's resolution step).
    pub snap: Coord,
    /// The routing lattice.
    pub lattice: Lattice,
}

/// One step of the pipeline. Built-in stages are [`Fanout`], [`Route`], [`Optimize`],
/// [`Tune`], [`SkewRules`], [`PairLimits`], [`Thermals`], [`CleanJoins`], [`LeavePours`],
/// [`OwnPour`], [`ViaBudgets`], [`OwnPour`] again and [`RemoveUnusedPads`] (in that order
/// when built by the CLI or `bench`); anything else implementing this runs the same way.
pub trait Stage: Send {
    /// Short name for reports and logs.
    fn name(&self) -> &str;
    /// Runs the stage over the board.
    fn run(&mut self, board: &mut Board, ctx: &Context) -> Result<StageReport, StageError>;
    /// Whether the stage may change the copper the run holds ([`Pipeline::hold`]): it then
    /// sees that copper unlocked. Copper the design itself locks stays locked.
    fn takes_held(&self) -> bool {
        false
    }
    /// Whether the stage may reshape the copper the run holds of power and plain signal nets
    /// only: it runs inside [`router_engine::reshape_plain`], which unlocks just that, locks
    /// everything else and undoes the stage if it touched any of it. Wins over
    /// [`Stage::takes_held`].
    fn reshapes_plain(&self) -> bool {
        false
    }
}

/// An error a stage reports; the pipeline stops there.
pub type StageError = Box<dyn std::error::Error + Send + Sync>;

/// A stage failed.
#[derive(Debug, thiserror::Error)]
#[error("stage {stage}: {source}")]
pub struct PipelineError {
    pub stage: String,
    #[source]
    pub source: StageError,
}

/// What a stage produced.
pub enum StageReport {
    Fanout(FanoutRun),
    Route(RouteReport),
    Optimize(OptimizeReport),
    Tune(TuneRun),
    /// KiCad skew rules met where they still failed.
    Skew(SkewReport),
    /// Pairs past a KiCad pair limit routed again.
    PairLimits(PairLimitsReport),
    /// Non-functional via pads removed.
    UnusedPads(usize),
    /// Starved thermal pads relieved: nets routed again, stubs laid.
    Thermals(ThermalsRun),
    /// Nets routed again out of other nets' supply pours.
    LeavePours(usize),
    /// Signal nets brought within their via budget.
    ViaBudgets(usize),
    /// Pieces of nets routed again without strict tees or jogs.
    CleanJoins(usize),
    /// Tracks inside their own net's pour removed.
    OwnPour(usize),
    /// Changes to existing copper of power and plain signal nets kept, and tracks inside
    /// their own pour removed.
    CleanHeld(usize),
    /// Ground vias cleared off supply pours' edges.
    ClearPourEdges(router_engine::EdgeVias),
    /// Thin places of the pours widened or covered.
    CoverSlivers(router_engine::Slivers),
    /// A custom stage's own report.
    Custom(Box<dyn Any + Send>),
}

/// The BGA fanout: what was detected and what each array got.
#[derive(Debug)]
pub struct FanoutRun {
    pub detection: Detection,
    /// One per `detection.arrays`, in the same order.
    pub arrays: Vec<ArrayFanout>,
}

/// What the thermals stage did.
#[derive(Clone, Copy, Debug, Default)]
pub struct ThermalsRun {
    /// Reroutes kept (`router_engine::relieve_settled`).
    pub relieved: usize,
    /// Stubs laid (`router_engine::stub_starved_thermals`).
    pub stubs: usize,
}

/// Delay matching: match groups, then length windows.
#[derive(Debug, Default)]
pub struct TuneRun {
    pub groups: TuneReport,
    pub windows: Vec<WindowTune>,
}

/// One finished stage.
pub struct StageRun {
    pub name: String,
    pub report: StageReport,
    pub elapsed: Duration,
}

/// Everything a run produced, stage by stage.
#[derive(Default)]
pub struct PipelineReport {
    pub stages: Vec<StageRun>,
}

impl PipelineReport {
    fn find<T>(&self, f: impl Fn(&StageReport) -> Option<&T>) -> Option<&T> {
        self.stages.iter().rev().find_map(|s| f(&s.report))
    }
    /// The (last) fanout's report.
    pub fn fanout(&self) -> Option<&FanoutRun> {
        self.find(|r| if let StageReport::Fanout(x) = r { Some(x) } else { None })
    }
    /// The (last) routing's report.
    pub fn route(&self) -> Option<&RouteReport> {
        self.find(|r| if let StageReport::Route(x) = r { Some(x) } else { None })
    }
    /// The (last) optimisation's report.
    pub fn optimize(&self) -> Option<&OptimizeReport> {
        self.find(|r| if let StageReport::Optimize(x) = r { Some(x) } else { None })
    }
    /// The (last) tuning's report.
    pub fn tune(&self) -> Option<&TuneRun> {
        self.find(|r| if let StageReport::Tune(x) = r { Some(x) } else { None })
    }

    pub fn skew(&self) -> Option<&SkewReport> {
        self.find(|r| if let StageReport::Skew(x) = r { Some(x) } else { None })
    }
    pub fn pair_limits(&self) -> Option<&PairLimitsReport> {
        self.find(|r| if let StageReport::PairLimits(x) = r { Some(x) } else { None })
    }
    /// How long the named stage took (the last one of that name).
    pub fn elapsed(&self, name: &str) -> Option<Duration> {
        self.stages.iter().rev().find(|s| s.name == name).map(|s| s.elapsed)
    }
}

/// Sees the pipeline as it runs. Both methods default to doing nothing.
pub trait Observer {
    /// A stage is about to run.
    fn stage_started(&mut self, _name: &str, _board: &Board) {}
    /// A stage finished; `board` is the board after it.
    fn stage_finished(&mut self, _run: &StageRun, _board: &Board) {}
    /// [`Pipeline::hold`] locked `items` tracks and vias for the stages that follow.
    fn copper_held(&mut self, _items: usize) {}
}

impl Observer for () {}

/// An ordered list of stages over one board.
pub struct Pipeline {
    ctx: Context,
    stages: Vec<Box<dyn Stage>>,
    /// Hold copper from this stage index on: every unlocked track and via whose net is
    /// not in the list (an empty list: all of it).
    hold: Option<(usize, Vec<NetId>)>,
}

impl Pipeline {
    /// An empty pipeline on output grid `snap` (nm) and the automatic lattice.
    pub fn new(snap: Coord) -> Self {
        Pipeline { ctx: Context { snap, lattice: Lattice::Auto }, stages: Vec::new(), hold: None }
    }

    /// Holds copper the run must keep for every stage appended after this call: each
    /// unlocked track and via whose net is not in `nets` (empty: every one) is locked
    /// ([`router_engine::hold_other_nets`]) before the next stage runs, so no stage moves,
    /// reshapes or deletes it, and unlocked again when the run ends (also when a stage
    /// fails) and for a stage that takes held copper ([`Stage::takes_held`]). Routing only some nets, or only what is still open, keeps the rest as it
    /// is this way.
    pub fn hold(mut self, nets: Vec<NetId>) -> Self {
        self.hold = Some((self.stages.len(), nets));
        self
    }

    /// Routes on `lattice` (default [`Lattice::Auto`]).
    pub fn lattice(mut self, lattice: Lattice) -> Self {
        self.ctx.lattice = lattice;
        self
    }

    /// Appends any stage.
    pub fn stage(mut self, stage: impl Stage + 'static) -> Self {
        self.stages.push(Box::new(stage));
        self
    }

    /// Appends the BGA fanout.
    pub fn fanout(self, f: Fanout) -> Self {
        self.stage(f)
    }

    /// Appends routing.
    pub fn route(self, r: Route) -> Self {
        self.stage(r)
    }

    /// Appends post-route optimisation (mitres, redundant vias, acute junctions) over every
    /// net.
    pub fn optimize(self) -> Self {
        self.stage(Optimize::default())
    }

    /// Appends delay matching (match groups, then length windows).
    pub fn tune(self, t: Tune) -> Self {
        self.stage(t)
    }

    /// Appends the KiCad skew rules stage ([`SkewRules`]).
    pub fn skew_rules(self, s: SkewRules) -> Self {
        self.stage(s)
    }

    /// Appends the reroute of pairs past a KiCad pair limit ([`PairLimits`]).
    pub fn pair_limits(self, p: PairLimits) -> Self {
        self.stage(p)
    }

    /// Appends the starved-thermal fixes ([`Thermals`]).
    pub fn thermals(self, t: Thermals) -> Self {
        self.stage(t)
    }

    /// Appends the reroute of nets that hurt other nets' supply pours ([`LeavePours`]).
    pub fn leave_pours(self, l: LeavePours) -> Self {
        self.stage(l)
    }

    /// Appends the reroute of signal nets over their via budget ([`ViaBudgets`]).
    pub fn via_budgets(self, v: ViaBudgets) -> Self {
        self.stage(v)
    }

    /// Appends the last clean-up of strict tees and jogs over every net ([`CleanJoins`]).
    pub fn clean_joins(self) -> Self {
        self.stage(CleanJoins)
    }

    /// Appends the removal of tracks lying inside their own net's pour ([`OwnPour`]).
    pub fn own_pour(self, o: OwnPour) -> Self {
        self.stage(o)
    }

    /// Appends the clearing of ground vias off supply pours' edges ([`ClearPourEdges`]).
    pub fn clear_pour_edges(self) -> Self {
        self.stage(ClearPourEdges)
    }

    /// Appends the covering of pours' thin places ([`CoverSlivers`]).
    pub fn cover_slivers(self) -> Self {
        self.stage(CoverSlivers)
    }

    /// Appends the clean-up of existing power and plain signal copper ([`CleanHeld`]).
    pub fn clean_held(self, clean: CleanHeld) -> Self {
        self.stage(clean)
    }

    /// Appends removal of vias' non-functional inner pads.
    pub fn remove_unused_pads(self) -> Self {
        self.stage(RemoveUnusedPads)
    }

    /// The names of the stages, in order.
    pub fn stage_names(&self) -> Vec<&str> {
        self.stages.iter().map(|s| s.name()).collect()
    }

    /// Runs every stage in order.
    pub fn run(self, board: &mut Board) -> Result<PipelineReport, PipelineError> {
        self.run_observed(board, &mut ())
    }

    /// Runs every stage in order, telling `observer` as each starts and finishes.
    pub fn run_observed(
        mut self,
        board: &mut Board,
        observer: &mut dyn Observer,
    ) -> Result<PipelineReport, PipelineError> {
        let mut report = PipelineReport::default();
        let mut held = None;
        for (i, stage) in self.stages.iter_mut().enumerate() {
            if let Some((_, nets)) = self.hold.as_ref().filter(|(at, _)| *at == i) {
                let h = router_engine::hold_other_nets(board, nets);
                observer.copper_held(h.len());
                held = Some(h);
            }
            let name = stage.name().to_owned();
            observer.stage_started(&name, board);
            let t = Instant::now();
            let ran = match &held {
                _ if stage.reshapes_plain() => {
                    router_engine::reshape_plain(board, held.as_ref(), |b| stage.run(b, &self.ctx))
                        .unwrap_or_else(|| Err("it touched copper it may not reshape".into()))
                }
                Some(h) if stage.takes_held() => h.unlocked(board, |b| stage.run(b, &self.ctx)),
                _ => stage.run(board, &self.ctx),
            };
            let r = match ran {
                Ok(r) => r,
                Err(source) => {
                    if let Some(h) = held {
                        h.release(board);
                    }
                    return Err(PipelineError { stage: name, source });
                }
            };
            let run = StageRun { name, report: r, elapsed: t.elapsed() };
            observer.stage_finished(&run, board);
            report.stages.push(run);
        }
        if let Some(h) = held {
            h.release(board);
        }
        Ok(report)
    }
}

/// BGA detection and fanout. Each detected array is fanned out with its component's
/// options (else `options`), ending its escapes on the pipeline's lattice.
#[derive(Clone, Debug, Default)]
pub struct Fanout {
    pub detect: DetectOptions,
    /// Options for every array without its own entry in `per_component`.
    pub options: FanoutOptions,
    /// Options by reference designator.
    pub per_component: BTreeMap<String, FanoutOptions>,
}

impl Stage for Fanout {
    fn name(&self) -> &str {
        "fanout"
    }

    fn run(&mut self, board: &mut Board, ctx: &Context) -> Result<StageReport, StageError> {
        let lattice = ctx.lattice.resolve(board, ctx.snap);
        let detection = router_bga::detect_bgas(board, &self.detect);
        let mut arrays = Vec::with_capacity(detection.arrays.len());
        for a in &detection.arrays {
            let mut opts = self.per_component.get(&a.refdes).unwrap_or(&self.options).clone();
            opts.routing_lattice = Some(lattice);
            arrays.extend(router_bga::fanout(board, std::slice::from_ref(a), &opts));
        }
        Ok(StageReport::Fanout(FanoutRun { detection, arrays }))
    }
}

/// PathFinder routing. `options.pitch`, `grid_origin` and `snap` are taken from the
/// pipeline (lattice and snap); everything else is the engine's [`RouteOptions`].
#[derive(Clone, Debug, Default)]
pub struct Route {
    pub options: RouteOptions,
}

impl Stage for Route {
    fn name(&self) -> &str {
        "route"
    }

    fn run(&mut self, board: &mut Board, ctx: &Context) -> Result<StageReport, StageError> {
        let (pitch, grid_origin) = ctx.lattice.resolve(board, ctx.snap);
        let opts = RouteOptions { pitch, grid_origin, snap: ctx.snap, ..self.options.clone() };
        Ok(StageReport::Route(router_engine::route_board(board, &opts)))
    }
}

/// Post-route optimisation of `nets` (empty: every net).
#[derive(Clone, Debug, Default)]
pub struct Optimize {
    pub nets: Vec<NetId>,
}

impl Stage for Optimize {
    fn name(&self) -> &str {
        "optimize"
    }

    fn run(&mut self, board: &mut Board, ctx: &Context) -> Result<StageReport, StageError> {
        let nets = (!self.nets.is_empty()).then_some(self.nets.as_slice());
        // The lattice lets branches the simple routes cannot move be searched pad to pad.
        let lattice = ctx.lattice.resolve(board, ctx.snap);
        Ok(StageReport::Optimize(router_engine::optimize_on(board, nets, ctx.snap, Some(lattice))))
    }
}

/// Delay matching with serpentines: match groups (`options.groups` picks some), then
/// length windows (every window). `options.snap` is the pipeline's.
#[derive(Clone, Debug, Default)]
pub struct Tune {
    pub options: TuneOptions,
}

impl Stage for Tune {
    fn name(&self) -> &str {
        "tune"
    }

    fn run(&mut self, board: &mut Board, ctx: &Context) -> Result<StageReport, StageError> {
        let opts = TuneOptions { snap: ctx.snap, ..self.options.clone() };
        let groups = router_engine::tune_match_groups(board, &opts);
        let windows = router_engine::tune_length_windows(board, &opts);
        Ok(StageReport::Tune(TuneRun { groups, windows }))
    }
}

/// The design's own KiCad `skew` rules (`Board::skew_rules`) met where they still fail
/// after the other stages (`router_engine::match_skew_rules`): pairs re-phased to their
/// `within_diff_pairs` rule, and, with `groups`, failing lane groups tuned. A no-op on
/// boards without skew rules or whose rules all pass. Runs after optimise and tune, before
/// [`Thermals`] (which relieves what its meanders starve).
#[derive(Clone, Debug)]
pub struct SkewRules {
    pub options: TuneOptions,
    pub groups: bool,
}

impl Default for SkewRules {
    fn default() -> Self {
        SkewRules { options: TuneOptions::default(), groups: true }
    }
}

impl Stage for SkewRules {
    fn name(&self) -> &str {
        "skew"
    }

    fn run(&mut self, board: &mut Board, ctx: &Context) -> Result<StageReport, StageError> {
        let opts = TuneOptions { snap: ctx.snap, ..self.options.clone() };
        // Judged by whole-board DRC runs on copies that differ in a few nets.
        let report = router_core::memo::with_memo(|| router_engine::match_skew_rules(board, &opts, self.groups));
        Ok(StageReport::Skew(report))
    }
}

/// Pairs the other stages leave past their uncoupled limit or `skew` rule (KiCad's measures)
/// routed again, with the few plain nets in their way (`router_engine::meet_pair_limits`,
/// transactional: no connection, rule, pour or DRC kind gets worse); with `groups`, the pairs
/// of a lane group no tuning can meet too. [`SkewRules`] does what it can without moving a
/// pair to another way; this comes right after it, before the stages that settle
/// the plain nets and pours round the pairs: after those far fewer pairs find another way. A
/// no-op where every pair is within its limits. `options.pitch`, `grid_origin` and both snaps are the pipeline's.
#[derive(Clone, Debug)]
pub struct PairLimits {
    pub options: RouteOptions,
    pub tune: TuneOptions,
    pub groups: bool,
}

impl Default for PairLimits {
    fn default() -> Self {
        PairLimits { options: RouteOptions::default(), tune: TuneOptions::default(), groups: true }
    }
}

impl Stage for PairLimits {
    fn name(&self) -> &str {
        "pair_limits"
    }

    fn run(&mut self, board: &mut Board, ctx: &Context) -> Result<StageReport, StageError> {
        let (pitch, grid_origin) = ctx.lattice.resolve(board, ctx.snap);
        let opts = RouteOptions { pitch, grid_origin, snap: ctx.snap, ..self.options.clone() };
        let tune = TuneOptions { snap: ctx.snap, ..self.tune.clone() };
        // Judged by whole-board DRC runs on copies that differ in a few nets.
        let report = router_core::memo::with_memo(|| router_engine::meet_pair_limits(board, &opts, &tune, self.groups));
        Ok(StageReport::PairLimits(report))
    }
}

/// Starved thermal pads on the finished board: with `relieve`, the run's nets whose
/// copper blocks a pad's spokes are routed again clear of them and re-optimised
/// (`router_engine::relieve_settled`, transactional); with `stubs`, each pad still
/// starved by the run's own copper gets a
/// track from its centre across the relief onto the pour
/// (`router_engine::stub_starved_thermals`), which KiCad counts as a spoke.
/// `options.pitch`, `grid_origin` and `snap` are taken from the pipeline.
#[derive(Clone, Debug, Default)]
pub struct Thermals {
    pub options: RouteOptions,
    pub relieve: bool,
    pub stubs: bool,
}

impl Stage for Thermals {
    fn name(&self) -> &str {
        "thermals"
    }

    fn run(&mut self, board: &mut Board, ctx: &Context) -> Result<StageReport, StageError> {
        let (pitch, grid_origin) = ctx.lattice.resolve(board, ctx.snap);
        let opts = RouteOptions { pitch, grid_origin, snap: ctx.snap, ..self.options.clone() };
        // Judged by whole-board DRC runs on copies that differ in a few nets.
        let run = router_core::memo::with_memo(|| ThermalsRun {
            relieved: if self.relieve { router_engine::relieve_settled(board, &opts) } else { 0 },
            stubs: if self.stubs { router_engine::stub_starved_thermals(board, ctx.snap) } else { 0 },
        });
        Ok(StageReport::Thermals(run))
    }
}

/// Plain nets whose traces hurt another net's supply pour (`router_core::drc::traces_in_pours`)
/// routed again alone round the pours (`router_engine::leave_pours`, transactional: no DRC
/// kind grows and no pour, ground's included, is cut apart). After [`CleanJoins`],
/// so the board it judges is the one every other stage has finished and none of their work is
/// undone. `options.pitch`, `grid_origin` and `snap` are taken from the pipeline.
#[derive(Clone, Debug, Default)]
pub struct LeavePours {
    pub options: RouteOptions,
}

impl Stage for LeavePours {
    fn name(&self) -> &str {
        "leave_pours"
    }

    fn run(&mut self, board: &mut Board, ctx: &Context) -> Result<StageReport, StageError> {
        let (pitch, grid_origin) = ctx.lattice.resolve(board, ctx.snap);
        let opts = RouteOptions { pitch, grid_origin, snap: ctx.snap, ..self.options.clone() };
        Ok(StageReport::LeavePours(router_engine::leave_pours(board, &opts)))
    }
}

/// Plain signal nets still over their via budget (DRC `ViaBudget`) routed again within it
/// (`router_engine::keep_via_budgets`, transactional: no DRC kind grows, no pour is cut
/// apart and no net loses a connection or width). After [`LeavePours`] and [`OwnPour`], so
/// the pours and joins it is judged on are the finished ones and it has the room of the
/// tracks taken off; [`OwnPour`] runs once more after it, for tracks it left covered. `options.pitch`, `grid_origin` and `snap`
/// are taken from the pipeline.
#[derive(Clone, Debug, Default)]
pub struct ViaBudgets {
    pub options: RouteOptions,
    /// A thermal pad a change starves gets a stub, as [`Thermals::stubs`] gives one.
    pub stubs: bool,
}

impl Stage for ViaBudgets {
    fn name(&self) -> &str {
        "keep_via_budgets"
    }

    fn run(&mut self, board: &mut Board, ctx: &Context) -> Result<StageReport, StageError> {
        let (pitch, grid_origin) = ctx.lattice.resolve(board, ctx.snap);
        let opts = RouteOptions { pitch, grid_origin, snap: ctx.snap, ..self.options.clone() };
        Ok(StageReport::ViaBudgets(router_engine::keep_via_budgets(board, &opts, self.stubs)))
    }
}

/// Strict tees and jogs left on plain signal nets of the finished board, routed again
/// piece by piece (`router_engine::clean_reroute`, transactional: no DRC kind grows).
/// After [`Thermals`], so what it keeps is judged on the board as it is written.
#[derive(Clone, Copy, Debug, Default)]
pub struct CleanJoins;

impl Stage for CleanJoins {
    fn name(&self) -> &str {
        "clean_joins"
    }

    fn run(&mut self, board: &mut Board, ctx: &Context) -> Result<StageReport, StageError> {
        let (pitch, origin) = ctx.lattice.resolve(board, ctx.snap);
        let nets: Vec<NetId> = board.nets().map(|(id, _)| id).collect();
        Ok(StageReport::CleanJoins(router_engine::clean_reroute(board, &nets, ctx.snap, pitch, origin)))
    }
}

/// Unlocked tracks that lie wholly inside their own net's pour, taken off the finished
/// board (`router_engine::remove_own_pour_tracks`, transactional: no net falls apart, no
/// DRC kind grows). After every stage that lays copper, so the pours are as they will be.
#[derive(Clone, Copy, Debug)]
pub struct OwnPour {
    /// The design's own unlocked tracks too, where the run holds them ([`Pipeline::hold`]):
    /// their pour carries what they did. Off, only tracks the run laid go.
    pub held: bool,
}

impl Default for OwnPour {
    fn default() -> Self {
        OwnPour { held: true }
    }
}

impl Stage for OwnPour {
    fn name(&self) -> &str {
        "own_pour"
    }

    fn run(&mut self, board: &mut Board, _ctx: &Context) -> Result<StageReport, StageError> {
        // Judged by whole-board DRC runs on copies that differ in a few nets.
        let removed = router_core::memo::with_memo(|| router_engine::remove_own_pour_tracks(board));
        Ok(StageReport::OwnPour(removed))
    }

    fn takes_held(&self) -> bool {
        self.held
    }
}

/// Existing copper of power and plain signal nets cleaned up: off-angle runs, doubled and
/// dangling copper, branches between pads (`router_engine::clean_held`, transactional: no net
/// carries less, no pour is cut, no DRC kind grows). Opt-in, the one stage that reshapes the
/// design's own copper: which nets of it is for `router_engine::keeps_shape` alone to say
/// (never pairs, match groups, length windows, skew rules, impedance or rise time classes,
/// clocks), and nothing the design locks. After every other copper stage.
#[derive(Clone, Copy, Debug)]
pub struct CleanHeld {
    /// Also take tracks lying wholly inside their own net's pour off these nets, as
    /// [`OwnPour`] does: new ones, where copper was laid anew, and old ones a run went on from.
    pub own_pour: bool,
}

impl Stage for CleanHeld {
    fn name(&self) -> &str {
        "clean_held"
    }

    fn run(&mut self, board: &mut Board, ctx: &Context) -> Result<StageReport, StageError> {
        Ok(StageReport::CleanHeld(router_engine::clean_held(board, ctx.snap, self.own_pour)))
    }

    fn reshapes_plain(&self) -> bool {
        true
    }
}

/// Ground vias that supply pours' edges bend round (`PourEdgeWrap`), taken off where nothing
/// needs them or slid clear (`router_engine::clear_pour_edges`, transactional: ground stays as
/// joined and as densely stitched, no pour loses copper, no DRC kind grows). Opt-in, since most
/// are the design's own: like [`CleanHeld`] it never touches what the design locks, nor vias
/// that serve a high-speed net, a capacitor, a thermal pad or the board edge's fence.
#[derive(Clone, Copy, Debug, Default)]
pub struct ClearPourEdges;

impl Stage for ClearPourEdges {
    fn name(&self) -> &str {
        "clear_pour_edges"
    }

    fn run(&mut self, board: &mut Board, ctx: &Context) -> Result<StageReport, StageError> {
        Ok(StageReport::ClearPourEdges(router_engine::clear_pour_edges(board, ctx.snap)))
    }

    fn reshapes_plain(&self) -> bool {
        true
    }
}

/// Slivers and necks of the pours as the EDA tool refills them (`PourSliver`): a plain track
/// beside one is shoved off, else a rule area that keeps pours out is laid over the thin copper
/// (`router_engine::cover_slivers`, transactional: no island, no starved thermal, no DRC kind
/// up, never on a reference plane). Opt-in, as it draws areas into the design. After every
/// stage that moves copper.
#[derive(Clone, Copy, Debug, Default)]
pub struct CoverSlivers;

impl Stage for CoverSlivers {
    fn name(&self) -> &str {
        "cover_slivers"
    }

    fn run(&mut self, board: &mut Board, ctx: &Context) -> Result<StageReport, StageError> {
        Ok(StageReport::CoverSlivers(router_engine::cover_slivers(board, ctx.snap)))
    }

    fn reshapes_plain(&self) -> bool {
        true
    }
}

/// Removes vias' non-functional inner-layer pads (`router_core::nfp`).
#[derive(Clone, Copy, Debug, Default)]
pub struct RemoveUnusedPads;

impl Stage for RemoveUnusedPads {
    fn name(&self) -> &str {
        "remove_unused_pads"
    }

    fn run(&mut self, board: &mut Board, _ctx: &Context) -> Result<StageReport, StageError> {
        Ok(StageReport::UnusedPads(router_core::nfp::remove_unused_pads(board)))
    }
}
