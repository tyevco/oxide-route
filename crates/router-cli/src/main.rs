//! `oxide-route` — headless CLI.

#![forbid(unsafe_code)]

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::time::Instant;

use anyhow::{Context, Result, bail};
use clap::{Args, Parser, Subcommand, ValueEnum};
use tracing::{info, warn};

use router_bga::{EscapeKind, FanoutStyle};
use router_cli::report::{
    ArrayFanoutSummary, BgaSummary, DrcSummary, FanoutSummary, InputSummary, OptimizeSummary, RatsnestSummary,
    RouteSummary, RunSummary, SesSummary, TuneSummary,
};
use router_cli::svg::{self, Overlay, PadColoring, SvgOptions};
use router_core::connectivity::ratsnest;
use router_core::fixtures::{self, BgaFixtureSpec};
use router_core::geom::{Point, Rect};
use router_core::layer::LayerSet;
use router_core::units::{Coord, MM, mm};
use router_core::{Board, NetId, drc};
use router_dsn::constraints::BgaConfig;
use router_dsn::{ApplyOptions, Constraints, LoadOptions, SesOptions};
use router_pipeline::{Lattice, Observer, Pipeline, StageReport, StageRun};

#[derive(Parser, Debug)]
#[command(name = "oxide-route", version, about = "BGA-first, high-speed PCB autorouter (headless)")]
struct Cli {
    /// Log format on stderr.
    #[arg(long, value_enum, default_value_t = LogFormat::Pretty, global = true)]
    log_format: LogFormat,
    /// Increase log verbosity (-v debug, -vv trace).
    #[arg(short, long, action = clap::ArgAction::Count, global = true)]
    verbose: u8,
    /// Print a machine-readable JSON run summary on stdout.
    #[arg(long, global = true)]
    json: bool,
    #[command(subcommand)]
    command: Command,
}

#[derive(Copy, Clone, Debug, PartialEq, Eq, ValueEnum)]
enum LogFormat {
    Pretty,
    Json,
}

#[derive(Subcommand, Debug)]
enum Command {
    /// Generate a synthetic test board, run DRC and render SVG snapshots.
    Fixture {
        #[command(subcommand)]
        kind: FixtureKind,
    },
    /// Load a Specctra `.dsn` (plus an optional `constraints.toml`), run DRC, render SVG
    /// and optionally write the routing as a `.ses` session.
    Load(Box<LoadArgs>),
    /// Route the benchmark boards (repository fixtures plus external KiCad boards) and print
    /// per-board quality metrics, optionally against a saved baseline.
    Bench(BenchArgs),
}

#[derive(Args, Debug)]
struct BenchArgs {
    /// Extra KiCad boards: files or directories searched recursively for `.kicad_pcb`.
    /// `$OXIDE_KICAD_BOARDS` (a path list: `:`-separated, `;` on Windows) is added to these.
    #[arg(long, value_delimiter = ',')]
    boards: Vec<PathBuf>,
    /// Repository fixture directory (default: `tests/fixtures` of the source tree).
    #[arg(long)]
    fixtures: Option<PathBuf>,
    /// Run only cases whose name contains one of these strings.
    #[arg(long, value_delimiter = ',')]
    only: Vec<String>,
    /// Compare against a baseline written by `--save`.
    #[arg(long)]
    baseline: Option<PathBuf>,
    /// Write the results as JSON (a baseline for later runs).
    #[arg(long)]
    save: Option<PathBuf>,
    /// Exit with an error if any case regresses against the baseline (connections, open
    /// nets, router DRC, coupled pairs, pair skew, match-group miss, convergence).
    #[arg(long)]
    fail_on_regression: bool,
    /// Cases run in parallel (times are only comparable at 1).
    #[arg(long, default_value_t = 1)]
    jobs: usize,
}

#[derive(Args, Debug)]
struct LoadArgs {
    /// Board to load: a Specctra design (`.dsn`) or a KiCad board (`.kicad_pcb`, KiCad 8–10;
    /// net classes and rules come from the `.kicad_pro` next to it).
    dsn: PathBuf,
    /// Remove existing unlocked tracks and vias before anything else (route from scratch).
    /// Without it, existing copper is kept exactly as it is and only what is still open
    /// is routed.
    #[arg(long)]
    strip_routing: bool,
    /// With `--strip-routing`, remove locked tracks and vias too (route the whole board).
    #[arg(long, requires = "strip_routing")]
    strip_locked: bool,
    /// KiCad boards: take inner layers the design keeps as reference planes (one zone over
    /// the whole layer, no tracks on it) as planes, and do not route on them. By default
    /// every `signal` layer is routable.
    #[arg(long)]
    infer_planes: bool,
    /// KiCad boards: a net whose custom width rules cover only the outer layers carries
    /// the current its outer width implies (IPC-2221), so inner layers get a width for
    /// it too.
    #[arg(long)]
    infer_current: bool,
    /// Write the routed board as a KiCad `.kicad_pcb` (a copy of the input with its tracks
    /// and vias replaced by the board's; refill zones in KiCad after opening).
    #[arg(long)]
    kicad_out: Option<PathBuf>,
    /// Sidecar `constraints.toml` with layer-aware rules, stackup, pairs and match groups.
    #[arg(long)]
    constraints: Option<PathBuf>,
    /// Downgrade netlist errors (a pad in two nets, unknown pins) to warnings.
    #[arg(long)]
    lenient: bool,
    /// Import routing from a `.ses` session before analysis.
    #[arg(long)]
    import_ses: Option<PathBuf>,
    /// Write the board's routing as a `.ses` session.
    #[arg(long)]
    ses: Option<PathBuf>,
    /// Do not infer differential pairs from net names (`_P`/`_N`, `+`/`-`, …).
    #[arg(long)]
    no_infer_pairs: bool,
    /// Report each net class's impedance on every routable layer (2D field solution from
    /// the stackup): single-ended Z0, εeff and delay of its width, differential impedance
    /// at its pair gap, and misses of the class's targets.
    #[arg(long)]
    impedance: bool,
    /// Also render a zoomed view of these components (`<name>_<REFDES>.svg`).
    #[arg(long, value_delimiter = ',')]
    zoom: Vec<String>,
    #[command(flatten)]
    fanout: FanoutArgs,
    #[command(flatten)]
    route: RouteArgs,
    #[command(flatten)]
    render: RenderArgs,
}

#[derive(Subcommand, Debug)]
enum FixtureKind {
    /// 16×16 0.8 mm BGA (depopulated centre) + DDR4 DRAM + I/O headers, 6 layers.
    Bga(Box<BgaArgs>),
    /// Small board exercising every shape/via/keepout kind plus one deliberate DRC error.
    Primitives(Box<RenderArgs>),
}

#[derive(Args, Debug)]
struct BgaArgs {
    /// Ball rows.
    #[arg(long, default_value_t = 16)]
    rows: usize,
    /// Ball columns.
    #[arg(long, default_value_t = 16)]
    cols: usize,
    /// Ball pitch in mm.
    #[arg(long, default_value_t = 0.8)]
    pitch_mm: f64,
    /// Ball land diameter in mm (default: half the pitch, 0.4 mm at 0.8 mm pitch).
    #[arg(long)]
    ball_mm: Option<f64>,
    /// Side of the depopulated centre square, in balls (0 = full array).
    #[arg(long, default_value_t = 4)]
    center_depop: usize,
    /// Keep all four corner balls.
    #[arg(long)]
    keep_corners: bool,
    /// Also write a zoomed render of the BGA (`<name>_bga_zoom.svg`).
    #[arg(long, default_value_t = true, action = clap::ArgAction::Set)]
    zoom: bool,
    #[command(flatten)]
    fanout: FanoutArgs,
    #[command(flatten)]
    route: RouteArgs,
    #[command(flatten)]
    render: RenderArgs,
}

#[derive(Args, Debug)]
struct RouteArgs {
    /// Route the board after any fanout: PathFinder negotiated congestion, coupled
    /// differential pairs, GND stitching vias and phase matching (Milestone 4).
    #[arg(long)]
    route: bool,
    /// Route only these nets (default: every net not carried by a plane).
    #[arg(long, value_delimiter = ',')]
    route_nets: Vec<String>,
    /// Route only the nets listed in this file, one name per line (names may contain
    /// commas; blank lines and lines starting with `#` are skipped). Adds to `--route-nets`.
    #[arg(long)]
    route_nets_file: Option<PathBuf>,
    /// Route only nets whose name starts with this prefix.
    #[arg(long)]
    route_prefix: Option<String>,
    /// Maximum negotiation passes.
    #[arg(long, default_value_t = 30)]
    max_iterations: usize,
    /// Routing lattice pitch in mm (default: 0.2, or the largest pitch up to 0.2 that divides
    /// the finest BGA's half pitch, aligned to its ball grid).
    #[arg(long)]
    grid_mm: Option<f64>,
    /// Never change a coupled pair's layer mid-route (pair vias): one layer per pair, as
    /// before.
    #[arg(long)]
    no_pair_vias: bool,
    /// Keep low-speed signals within their via budget (two vias plus one per pad past
    /// the second) while negotiating too: vias over the budget cost more (and so do other
    /// nets' pours, so no via is bought with a pour crossing). Off by default: it moves
    /// the rest of the routing unpredictably. Nets left over it are routed again once
    /// routing is settled either way (see `--no-cleanup-via-budgets`).
    #[arg(long)]
    via_budgets: bool,
    /// Leave nets over their via budget as routed: by default, once routing is settled,
    /// each is routed again alone within it where that loses nothing, cuts no other
    /// net's pour and starves no thermal pad.
    #[arg(long)]
    no_cleanup_via_budgets: bool,
    /// After the via budget pass, route a few other plain signal nets again to make room
    /// for a net still over its via budget: each such net whose within-budget route a few
    /// other nets' routes wall in is routed within it and those nets again round it, kept
    /// only where nothing gets worse (slow; on dense boards it rarely finds a move). Tried
    /// again on the finished board, after its via budget stage's other rounds.
    #[arg(long)]
    budget_ripup: bool,
    /// Leave multi-pad signal nets as the router's spanning trees: no daisy-chain
    /// reroute of nets with a strict tee (a pad or via with a third track end).
    #[arg(long)]
    no_daisy_chains: bool,
    /// Route again the nets whose routed copper starves a thermal pad of its spokes, with
    /// the spokes kept clear (each kept only if fewer pads are starved and no warning kind
    /// grows). Opt-in: a kept reroute can still end with an extra bend after optimising.
    #[arg(long)]
    thermal_relief: bool,
    /// Price routes that would take a thermal spoke a pad cannot spare (a move across one
    /// costs as much as a ten times longer one). Opt-in: fewer starved pads, but the
    /// negotiation moves and other warnings can grow.
    #[arg(long)]
    price_spokes: bool,
    /// Price ground vias placed inside, or within their radius plus 0.45 mm of, another
    /// net's zone (where a supply pour's edge would wrap round them). Opt-in: on a full
    /// re-route it moves the negotiation enough to grow other warnings.
    #[arg(long)]
    wrap_vias: bool,
    /// GND stitching via within this radius (mm) of every router via of a differential
    /// pair or impedance-controlled class that declares no `require_stitching_via_radius`.
    #[arg(long)]
    stitch_radius_mm: Option<f64>,
    /// Stitch every layer change, also those between layers that share a return plane
    /// (with no `--stitch-radius-mm`, within 1 mm).
    #[arg(long)]
    stitch_all: bool,
    /// Plan rails (nets other than ground that have a pour on a routable layer and no
    /// plane) on their pours: only pads the pours do not reach get tracks (rails carried
    /// by pours rather than a tree of narrow tracks). Routes may cut the pours; the pour
    /// repair must then reconnect them, which can leave connections open.
    #[arg(long)]
    plan_on_supply_pours: bool,
    /// Do not detour match-group members that are short of their group's target delay
    /// (by default they are re-routed through bumps that land just under it).
    #[arg(long)]
    no_detours: bool,
    /// Post-route optimisation: mitre 90° corners to 45° and remove redundant vias.
    #[arg(long)]
    optimize: bool,
    /// Length-match the match groups on propagation delay (ps) with serpentine meanders,
    /// shoving neighbouring tracks aside where needed (Milestone 5).
    #[arg(long)]
    tune: bool,
    /// Tune only these match groups (default: all).
    #[arg(long, value_delimiter = ',')]
    tune_groups: Vec<String>,
    /// Largest meander amplitude in mm.
    #[arg(long, default_value_t = 3.0)]
    max_meander_mm: f64,
    /// Never shove other nets' tracks to make room for meanders.
    #[arg(long)]
    no_shove: bool,
    /// Leave the design's own KiCad `skew` rules (`.kicad_dru`) as the other stages left
    /// them: by default, after routing / optimising / tuning, pairs outside their
    /// `within_diff_pairs` rule are re-phased and failing lane groups are tuned.
    #[arg(long)]
    no_skew_rules: bool,
    /// Leave pairs past their uncoupled limit or `skew` rule where they are: by default,
    /// with `--route`, those (and the pairs of a lane group no tuning can meet) are routed
    /// again after the skew rules stage, with the few plain nets in their way (each kept only
    /// if no rule, pour or warning kind gets worse).
    #[arg(long)]
    no_pair_limits: bool,
    /// Remove vias' non-functional inner-layer pads after the other stages (also set by
    /// the sidecar's `[board] remove_unused_pads`).
    #[arg(long)]
    remove_unused_pads: bool,
    /// Lay no thermal stubs: by default, after the other copper stages, each thermal pad
    /// the run's own copper still starves gets a track of its pour's net from its centre
    /// across the relief onto the pour (KiCad counts it as a spoke).
    #[arg(long)]
    no_thermal_stubs: bool,
    /// Route no nets again for starved thermals: by default, after the other copper
    /// stages, the run's nets whose copper starves a thermal pad are routed again clear of
    /// its spokes and optimised (each kept only if fewer pads are starved and no warning
    /// kind grows), before any stubs are laid.
    #[arg(long)]
    no_relieve_thermals: bool,
    /// Leave strict tees and jogs the optimiser could not take out: by default, with
    /// `--optimize`, the pieces of plain signal nets that hold them are routed again at
    /// the very end (each kept only if no warning kind grows).
    #[arg(long)]
    no_clean_joins: bool,
    /// Leave traces in other nets' supply pours where they are: by default, with
    /// `--optimize`, plain nets whose trace squeezes or slots such a pour (`TraceInPour`)
    /// are routed again round it (each kept only if no warning kind grows).
    #[arg(long)]
    no_leave_pours: bool,
    /// Leave plain signal nets over their via budget (`ViaBudget`) as they are: by
    /// default, with `--optimize`, each is routed again within it on the finished board
    /// (kept only if no warning kind grows and no pour is cut apart).
    #[arg(long)]
    no_keep_via_budgets: bool,
    /// Keep tracks that lie wholly inside their own net's pour: by default, with
    /// `--optimize`, unlocked ones are taken off at the end (they add no copper, only
    /// tees and jogs), only where the net stays joined and no warning kind grows.
    #[arg(long)]
    no_own_pour: bool,
    /// Of the tracks inside their own net's pour, take off only those this run laid: by
    /// default the design's own go too, unless they are locked in the design.
    #[arg(long)]
    keep_held_in_pour: bool,
    /// Clean up the design's existing unlocked copper too, at the very end, on power and
    /// plain signal nets only: off-angle runs, doubled, folded-back and dangling copper,
    /// branches between pads (each change kept only if the net stays joined and carries as
    /// much, and no pour or warning kind gets worse). Pairs, match groups, length windows,
    /// skew rules, classes with an impedance target or rise time, clocks, and anything the
    /// design locks are never touched. Off by default: existing copper is the design's.
    #[arg(long)]
    clean_held: bool,
    /// Clear ground vias, the design's unlocked ones included, off the edges of supply pours,
    /// which bend round them: free stitching vias are taken off where ground stays stitched as
    /// closely as λ/20 asks, others slide to a place near by, drops along their stub. Vias that
    /// serve a high-speed net's via, a capacitor, a thermal pad or the board edge's fence stay
    /// (each change kept only if ground stays joined and no pour or warning kind gets worse).
    /// Off by default: existing copper is the design's.
    #[arg(long)]
    clear_pour_edges: bool,
    /// Get rid of places where a pour is narrower than 0.4 mm as KiCad refills it: a plain
    /// unlocked track beside one is shoved off, else a rule area that only keeps pours out
    /// (named `NO_POUR_SLIVER_n`, written with `--kicad-out`) is laid over the thin copper.
    /// Never on a reference plane or beside a high-speed trace, and only where no island,
    /// starved thermal pad or other warning results. Off by default: it draws into the design.
    #[arg(long)]
    cover_slivers: bool,
}

#[derive(Args, Debug)]
struct FanoutArgs {
    /// Detect BGAs and synthesise plane drops, dog-bones and escape traces (Milestone 3).
    #[arg(long)]
    fanout: bool,
    /// Only fan out these components (default: every detected area array).
    #[arg(long, value_delimiter = ',')]
    bga: Vec<String>,
    /// Rings (from the perimeter) escaped on the surface layer without vias.
    #[arg(long, default_value_t = 2)]
    surface_rings: usize,
    /// Fanout style (default: from constraints.toml, else auto: dog-bones where a via fits
    /// between the balls, else via-in-pad when vias in pads are allowed).
    #[arg(long, value_enum)]
    fanout_style: Option<StyleArg>,
    /// Permit vias inside SMD pads (needed for `--fanout-style via-in-pad` unless the
    /// constraints already allow it).
    #[arg(long)]
    allow_via_in_pad: bool,
}

#[derive(Copy, Clone, Debug, PartialEq, Eq, ValueEnum)]
enum StyleArg {
    Auto,
    Dogbone,
    ViaInPad,
}

#[derive(Args, Debug)]
struct RenderArgs {
    /// Output directory.
    #[arg(long, default_value = "out")]
    out_dir: PathBuf,
    /// Write every DRC violation and warning to this file, one per line (`error` or
    /// `warning`, kind, message; positions in the source tool's coordinates).
    #[arg(long)]
    drc_out: Option<PathBuf>,
    /// Fail the run (non-zero exit, after the outputs are written) if any DRC violation or
    /// warning of these kinds is left unwaived, e.g. `AngleGrid,SelfCrossing,Dangling,MidTrackTee`.
    #[arg(long, value_delimiter = ',')]
    fail_on: Vec<String>,
    /// Base file name (defaults to the board name).
    #[arg(long)]
    name: Option<String>,
    /// Window to render, in mm: `x0,y0,x1,y1` (board coordinates, y up).
    #[arg(long, value_parser = parse_window, allow_hyphen_values = true)]
    window: Option<Rect>,
    /// Comma-separated layer names to show (default: all).
    #[arg(long, value_delimiter = ',')]
    layers: Vec<String>,
    /// Pad coloring.
    #[arg(long, value_enum, default_value_t = ColorBy::Function)]
    color_by: ColorBy,
    /// Hide the ratsnest.
    #[arg(long)]
    no_ratsnest: bool,
    /// Force pin names on (default: automatic for windows narrower than 30 mm).
    #[arg(long)]
    pin_names: bool,
    /// Output height in pixels.
    #[arg(long, default_value_t = 1400)]
    height_px: u32,
    /// Comma-separated nets to emphasise (everything else is dimmed): full net names,
    /// differential pairs (both legs), or the last segment of hierarchical names.
    #[arg(long, value_delimiter = ',')]
    highlight: Vec<String>,
    /// Comma-separated DRC warning checks not to run (added to a sidecar's `[drc] skip`).
    #[arg(long, value_delimiter = ',')]
    drc_skip: Vec<String>,
    /// Comma-separated DRC warning checks whose findings count as violations (added to a
    /// sidecar's `[drc] as_errors`).
    #[arg(long, value_delimiter = ',')]
    drc_error: Vec<String>,
}

/// The board's DRC options plus the command line's.
fn drc_options(board: &Board, args: &RenderArgs) -> Result<drc::DrcOptions> {
    let mut o = board.drc.clone();
    o.skip.extend(args.drc_skip.iter().cloned());
    o.as_errors.extend(args.drc_error.iter().cloned());
    let unknown = o.unknown_checks();
    if !unknown.is_empty() {
        let names: Vec<&str> = drc::CHECKS.iter().map(|c| c.name).collect();
        anyhow::bail!("unknown DRC check(s) {}; checks are: {}", unknown.join(", "), names.join(", "));
    }
    Ok(o)
}

#[derive(Copy, Clone, Debug, PartialEq, Eq, ValueEnum)]
enum ColorBy {
    Layer,
    Function,
}

fn parse_window(s: &str) -> Result<Rect, String> {
    let v: Vec<f64> =
        s.split(',').map(|t| t.trim().parse::<f64>().map_err(|e| format!("{t:?}: {e}"))).collect::<Result<_, _>>()?;
    match v.as_slice() {
        [x0, y0, x1, y1] => Ok(Rect::new(Point::new(mm(*x0), mm(*y0)), Point::new(mm(*x1), mm(*y1)))),
        _ => Err("expected four comma-separated numbers: x0,y0,x1,y1".into()),
    }
}

fn init_logging(cli: &Cli) {
    use tracing_subscriber::EnvFilter;
    let level = match cli.verbose {
        0 => "info",
        1 => "debug",
        _ => "trace",
    };
    let filter = EnvFilter::try_from_default_env().unwrap_or_else(|_| EnvFilter::new(level));
    let builder = tracing_subscriber::fmt().with_env_filter(filter).with_writer(std::io::stderr);
    match cli.log_format {
        LogFormat::Json => builder.json().with_current_span(false).init(),
        LogFormat::Pretty => builder.with_target(false).compact().init(),
    }
}

fn svg_options(board: &Board, args: &RenderArgs) -> Result<SvgOptions> {
    let layers = if args.layers.is_empty() {
        None
    } else {
        let mut set = LayerSet::EMPTY;
        for name in &args.layers {
            let id = board.stackup().by_name(name).with_context(|| format!("unknown layer {name:?}"))?;
            set.insert(id);
        }
        Some(set)
    };
    Ok(SvgOptions {
        window: args.window,
        layers,
        pad_coloring: match args.color_by {
            ColorBy::Layer => PadColoring::Layer,
            ColorBy::Function => PadColoring::Function,
        },
        ratsnest: !args.no_ratsnest,
        pin_names: args.pin_names.then_some(true),
        height_px: args.height_px,
        highlight_nets: args
            .highlight
            .iter()
            .map(|n| highlight_nets(board, n))
            .collect::<Result<Vec<Vec<NetId>>>>()?
            .into_iter()
            .flatten()
            .collect(),
        ..SvgOptions::default()
    })
}

/// Nets named by one `--highlight` entry: an exact net name, else a differential pair (both
/// legs), else the last segment of a hierarchical name (`H2_D0_P` for
/// `/Bridge: …, straight through/H2_D0_P`, whose comma `--highlight` would split), which
/// must be unambiguous.
fn highlight_nets(board: &Board, name: &str) -> Result<Vec<NetId>> {
    if let Some(n) = board.net_by_name(name) {
        return Ok(vec![n]);
    }
    let last = |s: &str| s.rsplit('/').next().unwrap_or(s).to_owned();
    let pairs: Vec<Vec<NetId>> = board
        .diff_pairs()
        .filter(|(_, d)| d.name == name || last(&d.name) == name)
        .map(|(_, d)| vec![d.p, d.n])
        .collect();
    let nets: Vec<Vec<NetId>> = board.nets().filter(|(_, n)| last(&n.name) == name).map(|(id, _)| vec![id]).collect();
    match (pairs.len(), nets.len()) {
        (1, _) => Ok(pairs.into_iter().flatten().collect()),
        (0, 1) => Ok(nets.into_iter().flatten().collect()),
        (0, 0) => bail!("--highlight: no net or differential pair {name:?}"),
        _ => bail!("--highlight: {name:?} matches more than one net or pair; give the full name"),
    }
}

fn write_svg(path: &Path, board: &Board, opts: &SvgOptions) -> Result<String> {
    let t = Instant::now();
    let doc = svg::render(board, opts);
    std::fs::write(path, &doc).with_context(|| format!("writing {}", path.display()))?;
    info!(
        phase = "render",
        file = %path.display(),
        bytes = doc.len(),
        elapsed_ms = t.elapsed().as_secs_f64() * 1e3,
        "wrote SVG"
    );
    Ok(path.display().to_string())
}

/// Runs DRC + ratsnest, renders the requested views and returns the run summary.
fn analyze_and_render(
    command: &str,
    board: &Board,
    args: &RenderArgs,
    extra_windows: &[(&str, Rect)],
    overlays: Vec<Overlay>,
) -> Result<RunSummary> {
    let t = Instant::now();
    let stats = board.stats();
    info!(
        phase = "load",
        board = %board.name,
        layers = stats.layers,
        components = stats.components,
        pads = stats.pads,
        nets = stats.nets,
        tracks = stats.tracks,
        vias = stats.vias,
        index_entries = stats.index_entries,
        "board ready"
    );

    let drc_opts = drc_options(board, args)?;
    let td = Instant::now();
    let report = drc::check_with(board, &drc_opts);
    let drc_ms = td.elapsed().as_secs_f64() * 1e3;
    info!(
        phase = "drc",
        violations = report.violations.len(),
        items = report.items_checked,
        pairs = report.pairs_checked,
        elapsed_ms = drc_ms,
        "DRC complete"
    );
    for v in report.violations.iter().take(20) {
        warn!(phase = "drc", kind = ?v.kind, "{}", v.message);
    }
    // KiCad's skew rules are a pass / fail of their own: say so when any is not met.
    let skew = report.warnings.iter().filter(|v| v.kind == drc::ViolationKind::SkewOutOfRange).count();
    if skew > 0 {
        warn!(phase = "drc", nets = skew, "nets outside their KiCad skew rule (SkewOutOfRange)");
    }
    if let Some(path) = &args.drc_out {
        let mut text = String::new();
        for (sev, list) in [("error", &report.violations), ("warning", &report.warnings)] {
            for v in list {
                text.push_str(&format!("{sev}\t{:?}\t{}\n", v.kind, v.message));
            }
        }
        for (v, why) in &report.waived {
            text.push_str(&format!("waived\t{:?}\t{} (waived: {why})\n", v.kind, v.message));
        }
        std::fs::write(path, text).with_context(|| format!("writing {}", path.display()))?;
        info!(phase = "drc", file = %path.display(), "wrote DRC report");
    }
    let rn = ratsnest(board);
    info!(
        phase = "ratsnest",
        airwires = rn.airwires.len(),
        routable_nets = rn.routable_nets,
        incomplete_nets = rn.incomplete_nets,
        "connectivity analysed"
    );
    for a in rn.airwires.iter().take(20) {
        warn!(
            phase = "ratsnest",
            net = %board.net(a.net).name,
            "open: {:?} at {} to {:?} at {}",
            a.from_item,
            board.at_mm(a.from),
            a.to_item,
            board.at_mm(a.to)
        );
    }

    std::fs::create_dir_all(&args.out_dir).with_context(|| format!("creating {}", args.out_dir.display()))?;
    let base = args.name.clone().unwrap_or_else(|| board.name.clone());
    let mut opts = svg_options(board, args)?;
    opts.violations = report.violations.clone();
    opts.drc_ran = true;
    opts.overlays = overlays;

    let mut summary = RunSummary::new(command, board, DrcSummary::new(&report, drc_ms), RatsnestSummary::from(&rn));
    summary.outputs.push(write_svg(&args.out_dir.join(format!("{base}.svg")), board, &opts)?);
    for (suffix, window) in extra_windows {
        let zoom =
            SvgOptions { window: Some(*window), title: Some(format!("{} — {suffix}", board.name)), ..opts.clone() };
        summary.outputs.push(write_svg(&args.out_dir.join(format!("{base}_{suffix}.svg")), board, &zoom)?);
    }
    summary.elapsed_ms = t.elapsed().as_secs_f64() * 1e3;
    if !args.fail_on.is_empty() {
        let names: Vec<String> = args.fail_on.iter().map(|s| s.trim().to_owned()).collect();
        let failing: Vec<&drc::Violation> = report
            .violations
            .iter()
            .chain(&report.warnings)
            .filter(|v| names.contains(&format!("{:?}", v.kind)))
            .collect();
        if !failing.is_empty() {
            for v in failing.iter().take(50) {
                tracing::error!(phase = "drc", kind = ?v.kind, "{}", v.message);
            }
            bail!("{} unwaived DRC item(s) of a --fail-on kind ({})", failing.len(), names.join(", "));
        }
    }
    Ok(summary)
}

/// What the routing stages produced, for the run summary and the SVG overlays.
#[derive(Default)]
struct Stages {
    fanout: Option<FanoutSummary>,
    overlays: Vec<Overlay>,
    route: Option<RouteSummary>,
    optimize: Option<OptimizeSummary>,
    tune: Option<TuneSummary>,
}

/// The lattice `--grid-mm` asks for, else the automatic one.
fn lattice(args: &RouteArgs) -> Result<Lattice> {
    Ok(match args.grid_mm {
        Some(g) if g <= 0.0 => bail!("--grid-mm must be positive"),
        Some(g) => Lattice::Fixed { pitch: mm(g), origin: Point::ORIGIN },
        None => Lattice::Auto,
    })
}

/// The pipeline the command line asks for (`--fanout`, `--route`, `--optimize`, `--tune`,
/// unused-pad removal), checking its names against the board. Copper the run must keep is
/// held for every stage after the fanout: with `keep_existing` (a loaded board not
/// stripped), all existing unlocked copper, and only what is still open is routed;
/// otherwise, when only some nets are routed, the other nets' copper.
fn build_pipeline(
    board: &mut Board,
    fan: &FanoutArgs,
    args: &RouteArgs,
    cfg: &BTreeMap<String, BgaConfig>,
    snap: Coord,
    keep_existing: bool,
) -> Result<Pipeline> {
    let mut p = Pipeline::new(snap).lattice(lattice(args)?);
    if fan.fanout {
        if fan.allow_via_in_pad {
            board.rules.allow_via_in_pad = true;
        }
        let mut only = Vec::new();
        for refdes in &fan.bga {
            only.push(board.component_by_refdes(refdes).with_context(|| format!("--bga: no component {refdes:?}"))?);
        }
        if only.is_empty() && cfg.get("default").is_some_and(|d| !d.auto_detect) {
            // Auto-detection off: only components with their own `[bga.<REFDES>]` section.
            only = cfg.keys().filter_map(|k| board.component_by_refdes(k)).collect();
        }
        let style = fan.fanout_style.map(|s| match s {
            StyleArg::Auto => FanoutStyle::Auto,
            StyleArg::Dogbone => FanoutStyle::DogBone,
            StyleArg::ViaInPad => FanoutStyle::ViaInPad,
        });
        p = p.fanout(router_cli::plan::fanout(cfg, (!only.is_empty()).then_some(only), style, fan.surface_rings));
    }
    let nets = routed_nets(board, args)?;
    if args.route || args.optimize || args.tune || args.clean_held || args.clear_pour_edges || args.cover_slivers {
        if keep_existing {
            p = p.hold(Vec::new());
        } else if !nets.is_empty() {
            p = p.hold(nets.clone());
        }
    }
    let route_opts = router_engine::RouteOptions {
        nets: (!nets.is_empty()).then(|| nets.clone()),
        max_iterations: args.max_iterations,
        delay_detours: !args.no_detours,
        pair_vias: !args.no_pair_vias,
        via_budgets: args.via_budgets,
        cleanup_via_budgets: !args.no_cleanup_via_budgets,
        budget_ripup: args.budget_ripup,
        daisy_chains: !args.no_daisy_chains,
        thermal_relief: args.thermal_relief,
        price_spokes: args.price_spokes,
        wrap_vias: args.wrap_vias,
        // `--stitch-all` alone stitches pairs and impedance classes within 1 mm.
        stitch_radius: args
            .stitch_radius_mm
            .or(args.stitch_all.then_some(DEFAULT_STITCH_RADIUS_MM))
            .map(|mm| (mm * 1e6).round() as i64),
        stitch_all: args.stitch_all,
        plan_on_supply_pours: args.plan_on_supply_pours,
        remove_existing: !keep_existing,
        ..router_engine::RouteOptions::default()
    };
    if args.route {
        p = p.route(router_pipeline::Route { options: route_opts.clone() });
    }
    if args.optimize {
        p = p.stage(router_pipeline::Optimize { nets: nets.clone() });
    }
    if args.tune {
        for g in &args.tune_groups {
            if !board.match_groups.iter().any(|m| &m.name == g) {
                bail!("--tune-groups: no match group {g:?}");
            }
        }
        if args.max_meander_mm <= 0.0 {
            bail!("--max-meander-mm must be positive");
        }
        p = p.tune(router_pipeline::Tune {
            options: router_engine::TuneOptions {
                snap,
                max_amplitude: mm(args.max_meander_mm),
                groups: (!args.tune_groups.is_empty()).then(|| args.tune_groups.clone()),
                shove: !args.no_shove,
            },
        });
    }
    // The design's own skew rules are KiCad's pass / fail, not an opt-in: met by default
    // wherever routing or optimising changed copper (a no-op where every rule passes).
    if (args.route || args.optimize || args.tune) && !args.no_skew_rules && !board.skew_rules.is_empty() {
        if args.max_meander_mm <= 0.0 {
            bail!("--max-meander-mm must be positive");
        }
        p = p.skew_rules(router_pipeline::SkewRules {
            options: router_engine::TuneOptions {
                snap,
                max_amplitude: mm(args.max_meander_mm),
                groups: None,
                shove: !args.no_shove,
            },
            groups: true,
        });
    }
    // What the redraw and the tuner left outside those limits needs another way, while
    // the plain nets have not settled round them (on the finished board far fewer find one).
    if args.route && !args.no_pair_limits && board.diff_pairs().next().is_some() {
        p = p.pair_limits(router_pipeline::PairLimits {
            options: route_opts.clone(),
            tune: router_engine::TuneOptions {
                snap,
                max_amplitude: mm(args.max_meander_mm),
                groups: None,
                shove: !args.no_shove,
            },
            groups: !args.no_skew_rules,
        });
    }
    // Starved thermal pads, after every other stage that lays copper (skew meanders
    // included) so what they starve is relieved too.
    if (args.route || args.optimize) && (!args.no_thermal_stubs || !args.no_relieve_thermals) {
        p = p.thermals(router_pipeline::Thermals {
            options: route_opts.clone(),
            relieve: !args.no_relieve_thermals,
            stubs: !args.no_thermal_stubs,
        });
    }
    // On the finished board, so no other stage moves what they judged.
    if args.optimize && !args.no_clean_joins {
        p = p.clean_joins();
    }
    // It lets no warning kind grow past what the clean-up left.
    if args.optimize && !args.no_leave_pours {
        p = p.leave_pours(router_pipeline::LeavePours { options: route_opts.clone() });
    }
    // Tracks inside their own pour go before the last stage that lays copper, which has their
    // room then, and again after it for what it left covered.
    let own_pour = router_pipeline::OwnPour { held: !args.keep_held_in_pour };
    if args.optimize && !args.no_own_pour {
        p = p.own_pour(own_pour);
    }
    // Existing copper is cleaned up first: the via budgets have the room it leaves.
    if args.clean_held {
        p = p.clean_held(router_pipeline::CleanHeld { own_pour: !args.no_own_pour && !args.keep_held_in_pour });
    }
    // Last to lay copper: the fewest vias the finished pours and joins allow.
    if args.optimize && !args.no_keep_via_budgets {
        p = p.via_budgets(router_pipeline::ViaBudgets { options: route_opts, stubs: !args.no_thermal_stubs });
        if !args.no_own_pour {
            p = p.own_pour(own_pour);
        }
    }
    // After the copper that could still use their room.
    if args.clear_pour_edges {
        p = p.clear_pour_edges();
    }
    // On the pours as they will be.
    if args.cover_slivers {
        p = p.cover_slivers();
    }
    if args.remove_unused_pads || board.rules.limits.remove_unused_pads {
        p = p.remove_unused_pads();
    }
    Ok(p)
}

/// Runs the pipeline the command line asks for, logging each stage as it finishes.
fn run_stages(
    board: &mut Board,
    fan: &FanoutArgs,
    args: &RouteArgs,
    cfg: &BTreeMap<String, BgaConfig>,
    snap: Coord,
    keep_existing: bool,
) -> Result<Stages> {
    let pipeline = build_pipeline(board, fan, args, cfg, snap, keep_existing)?;
    let mut log = StageLog { lattice: lattice(args)?, snap };
    let run = pipeline.run_observed(board, &mut log)?;
    let mut out = Stages::default();
    for s in &run.stages {
        let ms = s.elapsed.as_secs_f64() * 1e3;
        match &s.report {
            StageReport::Fanout(f) => {
                let mut summary = FanoutSummary {
                    rejected: f.detection.rejected.iter().map(|r| format!("{}: {}", r.refdes, r.reason)).collect(),
                    elapsed_ms: ms,
                    ..FanoutSummary::default()
                };
                for (a, res) in f.detection.arrays.iter().zip(&f.arrays) {
                    summary.arrays.push(ArrayFanoutSummary::new(board, a, res));
                    out.overlays.extend(fanout_overlays(board, a, res));
                }
                out.fanout = Some(summary);
            }
            StageReport::Route(r) => out.route = Some(RouteSummary::new(r, ms)),
            StageReport::Optimize(r) => out.optimize = Some(OptimizeSummary::new(r, ms)),
            StageReport::Tune(t) => {
                let mut summary = TuneSummary::new(&t.groups, ms);
                summary.windows =
                    t.windows.iter().map(|w| (w.net.clone(), w.before_mm, w.after_mm, w.meanders)).collect();
                out.tune = Some(summary);
            }
            StageReport::Skew(_)
            | StageReport::PairLimits(_)
            | StageReport::UnusedPads(_)
            | StageReport::Thermals(_)
            | StageReport::LeavePours(_)
            | StageReport::ViaBudgets(_)
            | StageReport::CleanJoins(_)
            | StageReport::OwnPour(_)
            | StageReport::CleanHeld(_)
            | StageReport::ClearPourEdges(_)
            | StageReport::CoverSlivers(_)
            | StageReport::Custom(_) => {}
        }
    }
    Ok(out)
}

/// SVG markers for an array's failed and via-only escapes and its terminals.
fn fanout_overlays(board: &Board, a: &router_bga::BgaArray, res: &router_bga::ArrayFanout) -> Vec<Overlay> {
    let mut overlays = Vec::new();
    for e in &res.escapes {
        let ball = board.pad(e.pad).position;
        match &e.kind {
            EscapeKind::Failed(why) => overlays.push(Overlay::Circle {
                center: ball,
                radius: a.ball_size / 2 + 120_000,
                stroke: "#ff3b30".into(),
                fill: None,
                label: Some(format!("{}: {why}", e.name)),
            }),
            EscapeKind::ViaOnly { .. } => overlays.push(Overlay::Circle {
                center: ball,
                radius: a.ball_size / 2 + 120_000,
                stroke: "#ff9f0a".into(),
                fill: None,
                label: Some(format!("{}: via placed, escape blocked", e.name)),
            }),
            _ => {}
        }
        if let Some(term) = e.terminal {
            overlays.push(Overlay::Circle {
                center: term.point,
                radius: 70_000,
                stroke: svg::layer_color(board, term.layer).into(),
                fill: Some("#ffffff".into()),
                label: Some(format!("{} terminal ({})", e.name, board.stackup().layer(term.layer).name)),
            });
        }
    }
    overlays
}

/// Logs each pipeline stage (structured `tracing` events, one `phase` per stage).
struct StageLog {
    lattice: Lattice,
    snap: Coord,
}

impl Observer for StageLog {
    fn copper_held(&mut self, items: usize) {
        if items > 0 {
            info!(phase = "route", items, "existing copper held as it is");
        }
    }

    fn stage_started(&mut self, name: &str, board: &Board) {
        if name == "route" && self.lattice == Lattice::Auto {
            let d = router_engine::RouteOptions::default().pitch;
            if let Some((p, o)) = router_bga::board_lattice(board, d, self.snap) {
                info!(
                    phase = "route",
                    pitch_mm = p as f64 / MM as f64,
                    origin = %format!("({:.4}, {:.4}) mm", o.x as f64 / MM as f64, o.y as f64 / MM as f64),
                    "routing lattice aligned to the finest BGA"
                );
            }
        }
    }

    fn stage_finished(&mut self, run: &StageRun, board: &Board) {
        let ms = run.elapsed.as_secs_f64() * 1e3;
        match &run.report {
            StageReport::Fanout(f) => log_fanout(board, f, ms),
            StageReport::Route(r) => log_route(r, ms),
            StageReport::Optimize(r) => {
                let s = OptimizeSummary::new(r, ms);
                info!(
                    phase = "optimize",
                    corners_mitred = s.corners_mitred,
                    corners_kept = s.corners_kept,
                    vias_removed = s.vias_removed,
                    acute_fixed = s.acute_fixed,
                    widened = s.widened,
                    elapsed_ms = s.elapsed_ms,
                    "post-route optimisation complete"
                );
            }
            StageReport::Tune(t) => log_tune(board, t),
            StageReport::Skew(s) => log_skew(s, ms),
            StageReport::PairLimits(p) => {
                info!(
                    phase = "pair_limits",
                    rerouted = p.rerouted.len(),
                    left = p.left.len(),
                    over_before = p.over_before,
                    over_after = p.over_after,
                    skew_before_mm = p.skew_before_mm,
                    skew_after_mm = p.skew_after_mm,
                    elapsed_ms = ms,
                    "pairs past their limits routed again"
                );
                for (pairs, why) in &p.left {
                    info!(phase = "pair_limits", ?pairs, "left outside a limit: {why}");
                }
            }
            StageReport::UnusedPads(n) => info!(phase = "nfp", pads_removed = n, "non-functional via pads removed"),
            StageReport::Thermals(t) => info!(
                phase = "thermals",
                relieved = t.relieved,
                stubs = t.stubs,
                elapsed_ms = ms,
                "starved thermals relieved"
            ),
            StageReport::LeavePours(n) => {
                info!(phase = "leave_pours", rerouted = n, elapsed_ms = ms, "nets routed again out of supply pours")
            }
            StageReport::ViaBudgets(n) => {
                info!(phase = "keep_via_budgets", kept = n, elapsed_ms = ms, "nets brought within their via budget")
            }
            StageReport::CleanJoins(n) => {
                info!(phase = "clean", rerouted = n, elapsed_ms = ms, "strict tees and jogs routed again")
            }
            StageReport::OwnPour(n) => {
                info!(phase = "own_pour", removed = n, elapsed_ms = ms, "tracks inside their own pour removed")
            }
            StageReport::CleanHeld(n) => {
                info!(
                    phase = "clean_held",
                    changes = n,
                    elapsed_ms = ms,
                    "existing power and plain signal copper cleaned up"
                )
            }
            StageReport::ClearPourEdges(e) => info!(
                phase = "clear_pour_edges",
                removed = e.removed,
                moved = e.slid + e.drops,
                elapsed_ms = ms,
                "ground vias cleared off supply pours' edges"
            ),
            StageReport::CoverSlivers(s) => info!(
                phase = "cover_slivers",
                shoved = s.shoved,
                areas = s.areas,
                thin_before = s.before,
                thin_left = s.after,
                elapsed_ms = ms,
                "thin places of the pours widened or covered"
            ),
            StageReport::Custom(_) => info!(phase = %run.name, elapsed_ms = ms, "stage complete"),
        }
    }
}

fn log_fanout(board: &Board, f: &router_pipeline::FanoutRun, ms: f64) {
    for r in &f.detection.rejected {
        info!(phase = "bga", component = %r.refdes, "not an area array: {}", r.reason);
    }
    for (a, res) in f.detection.arrays.iter().zip(&f.arrays) {
        info!(
            phase = "bga",
            component = %a.refdes,
            grid = %format!("{}x{}", a.rows, a.cols),
            pitch_um = a.pitch_x / 1_000,
            balls = a.balls.len(),
            holes = a.holes.len(),
            "area array detected"
        );
        if let Some(n) = &a.naming {
            for m in &n.mismatches {
                warn!(phase = "bga", component = %a.refdes, "ball {} sits at grid position {}", m.name, m.expected);
            }
        }
        let s = ArrayFanoutSummary::new(board, a, res);
        info!(
            phase = "fanout",
            component = %a.refdes,
            surface = s.surface,
            dogbone = s.dogbone,
            via_in_pad = s.via_in_pad,
            plane_drops = s.plane_drops,
            incomplete = s.incomplete.len(),
            "fanout complete"
        );
        for d in &res.diagnostics {
            warn!(phase = "fanout", "{d}");
        }
    }
    info!(phase = "fanout", arrays = f.arrays.len(), elapsed_ms = ms, "fanout stage complete");
}

/// The nets `--route-nets` / `--route-nets-file` / `--route-prefix` name (empty: every net).
fn routed_nets(board: &Board, args: &RouteArgs) -> Result<Vec<router_core::ids::NetId>> {
    let mut nets = Vec::new();
    for name in &args.route_nets {
        nets.push(board.net_by_name(name).with_context(|| format!("--route-nets: no net {name:?}"))?);
    }
    if let Some(path) = &args.route_nets_file {
        let text = std::fs::read_to_string(path).with_context(|| format!("reading {}", path.display()))?;
        for name in text.lines().map(str::trim).filter(|l| !l.is_empty() && !l.starts_with('#')) {
            nets.push(
                board
                    .net_by_name(name)
                    .with_context(|| format!("--route-nets-file {}: no net {name:?}", path.display()))?,
            );
        }
    }
    if let Some(prefix) = &args.route_prefix {
        nets.extend(board.nets().filter(|(_, n)| n.name.starts_with(prefix.as_str())).map(|(id, _)| id));
    }
    nets.sort();
    nets.dedup();
    Ok(nets)
}

fn log_route(report: &router_engine::RouteReport, ms: f64) {
    for it in &report.iterations {
        tracing::debug!(
            phase = "route",
            iteration = it.iteration,
            rerouted = it.rerouted,
            conflicts = it.conflicts,
            elapsed_ms = it.ms,
            "negotiation pass"
        );
    }
    for p in &report.pairs {
        info!(
            phase = "route",
            pair = %p.name,
            coupled = p.coupled,
            skew_ps = p.skew_ps,
            skew_mm = p.skew_mm,
            bumps = p.bumps,
            "differential pair"
        );
        if let Some(n) = &p.note {
            warn!(phase = "route", pair = %p.name, "{n}");
        }
        // Unequal via counts convert modes (TI p 12): a fault, not only a figure.
        if p.leg_vias[0] != p.leg_vias[1] {
            warn!(phase = "route", pair = %p.name, "unequal via counts on the legs: P {}, N {}", p.leg_vias[0], p.leg_vias[1]);
        }
    }
    for d in &report.detours {
        info!(
            phase = "route",
            net = %d.net,
            group = %d.group,
            short_ps = d.short_ps,
            added_ps = d.added_ps,
            "delay detour"
        );
    }
    for f in &report.failed {
        warn!(phase = "route", "unrouted: {f}");
    }
    let s = RouteSummary::new(report, ms);
    info!(
        phase = "route",
        converged = s.converged,
        routed = s.routed,
        failed = s.failed.len(),
        tracks = s.tracks,
        vias = s.vias,
        stitching_vias = s.stitching_vias,
        narrowed = s.narrowed.len(),
        elapsed_ms = s.elapsed_ms,
        "routing complete"
    );
}

/// Logs the tuner's results on the board it left (held copper still locked, so a member
/// whose copper is held is reported as such).
fn log_tune(board: &Board, t: &router_pipeline::TuneRun) {
    for g in &t.groups.groups {
        info!(
            phase = "tune",
            group = %g.name,
            target_ps = g.target_ps,
            spread_before_ps = g.spread_before_ps,
            spread_after_ps = g.spread_after_ps,
            within = g.within,
            "match group"
        );
        for n in g.nets.iter().filter(|n| (g.target_ps - n.after_ps).abs() > g.tolerance_ps) {
            let off = g.target_ps - n.after_ps;
            // The tuner only lengthens movable copper: say why a member was not tried.
            let id = board.net_by_name(&n.net);
            let tracks = |movable: bool| {
                id.is_some_and(|id| {
                    board
                        .tracks()
                        .any(|(_, t)| t.net == id && (!movable || t.fixed == router_core::FixedState::Unfixed))
                })
            };
            let why = if off < 0.0 {
                format!("{:.1} ps over the target (the tuner only adds delay)", -off)
            } else if !tracks(false) {
                format!("{off:.1} ps short of the target: it is not routed")
            } else if !tracks(true) {
                format!("{off:.1} ps short of the target: its copper is locked, so it was not tuned")
            } else if n.meanders == 0 && n.pair {
                format!("{off:.1} ps short of the target: no coupled section with room beside it for a meander")
            } else if n.meanders == 0 {
                format!("{off:.1} ps short of the target: no room beside its movable tracks for a meander")
            } else {
                format!("{off:.1} ps short of the target after {} meander cycles (no room for more)", n.meanders)
            };
            warn!(phase = "tune", group = %g.name, net = %n.net, "{why}");
        }
    }
    // Length windows (KiCad `length` rules): nets under their minimum are lengthened.
    for w in &t.windows {
        info!(
            phase = "tune",
            window = %w.window,
            net = %w.net,
            pair = w.pair,
            before_mm = w.before_mm,
            after_mm = w.after_mm,
            meanders = w.meanders,
            "lengthened to its length window"
        );
    }
}

/// Logs what the skew rules stage changed.
fn log_skew(s: &router_engine::SkewReport, ms: f64) {
    for p in &s.redrawn {
        info!(
            phase = "skew",
            pair = %p.pair,
            corners = p.corners,
            uncoupled_before_mm = p.uncoupled_before_mm,
            uncoupled_after_mm = p.uncoupled_after_mm,
            "pair redrawn with fewer turns"
        );
    }
    for p in &s.pairs {
        info!(
            phase = "skew",
            rule = %p.rule,
            pair = %p.pair,
            before_mm = p.before_mm,
            after_mm = p.after_mm,
            meanders = p.meanders,
            "pair re-phased to its KiCad skew rule"
        );
    }
    for g in &s.groups {
        info!(
            phase = "skew",
            group = %g.name,
            spread_before_ps = g.spread_before_ps,
            spread_after_ps = g.spread_after_ps,
            "lane group tuned to its KiCad skew rule"
        );
    }
    if s.tees_cleared > 0 {
        info!(phase = "skew", tees = s.tees_cleared, "strict tees cleared at redrawn pair ends");
    }
    info!(
        phase = "skew",
        failing_before = s.failing_before,
        failing_after = s.failing_after,
        elapsed_ms = ms,
        "KiCad skew rules"
    );
}

/// Reads a `.kicad_pcb` (with its `.kicad_pro`) into the same shape as a loaded DSN. The
/// synthetic DSN context uses KiCad's own export resolution (`um 10`).
fn read_kicad_as_loaded(
    path: &std::path::Path,
    strip: bool,
    strip_locked: bool,
    infer_planes: bool,
    infer_current: bool,
) -> Result<(router_dsn::LoadedBoard, router_dsn::KicadContext)> {
    let kb = router_dsn::read_kicad_file(
        path,
        &router_dsn::KicadOptions { strip_routing: strip, strip_locked, infer_planes, infer_current },
    )
    .with_context(|| format!("loading {}", path.display()))?;
    info!(
        phase = "kicad",
        version = kb.context.version,
        tracks = kb.original_tracks,
        vias = kb.original_vias,
        stripped = strip,
        "KiCad board read"
    );
    let loaded = router_dsn::LoadedBoard {
        board: kb.board,
        context: router_dsn::DsnContext {
            design_name: path.file_stem().map_or_else(|| "board".into(), |s| s.to_string_lossy().into_owned()),
            resolution: router_dsn::Resolution::KICAD,
            unit: router_dsn::DsnUnit::Um,
            parser: Default::default(),
        },
        warnings: kb.warnings,
    };
    Ok((loaded, kb.context))
}

fn load(a: &LoadArgs) -> Result<RunSummary> {
    let t = Instant::now();
    let (mut lb, kicad_ctx) = read_input(a)?;
    let mut input = loaded_summary(a, &lb, t);
    let mut bga_cfg: BTreeMap<String, BgaConfig> = BTreeMap::new();
    if let Some(path) = &a.constraints {
        bga_cfg = apply_constraints(path, &mut lb.board, &mut input)?;
    }
    if !a.no_infer_pairs {
        input.inferred_pairs = lb.board.infer_diff_pairs().len();
    }
    input.stackup_advice = lb.board.stackup().advice();
    for m in &input.stackup_advice {
        info!(phase = "stackup", "{m}");
    }
    if a.impedance {
        input.impedance = impedance_report(&lb.board);
    }
    if let Some(path) = &a.import_ses {
        import_session(&mut lb.board, path, a.lenient)?;
        input.imported_ses = Some(path.display().to_string());
    }
    let windows = zoom_windows(&lb.board, &a.zoom)?;
    // Route on the design's own resolution grid so the `.ses` reproduces it exactly.
    let snap = lb.context.resolution.nm_per_count().unwrap_or(1);
    let mut st = run_stages(&mut lb.board, &a.fanout, &a.route, &bga_cfg, snap, !a.strip_routing)?;
    if let Some(r) = &mut st.route {
        r.remeasure_pairs(&lb.board);
    }
    let mut summary = analyze_and_render("load", &lb.board, &a.render, &windows, st.overlays)?;
    summary.fanout = st.fanout;
    summary.route = st.route;
    summary.optimize = st.optimize;
    summary.tune = st.tune;
    if let Some(path) = &a.ses {
        write_ses_output(path, &lb, &mut summary)?;
    }
    if let (Some(out), Some(ctx)) = (&a.kicad_out, &kicad_ctx) {
        write_kicad_output(out, ctx, &a.dsn, &lb.board, &mut summary)?;
    }
    summary.input = Some(input);
    summary.elapsed_ms = t.elapsed().as_secs_f64() * 1e3;
    Ok(summary)
}

/// `load`'s input: a `.kicad_pcb` (with its context, for `--kicad-out`) or a DSN, with
/// `--strip-routing` applied to a DSN here (the KiCad reader strips its own).
fn read_input(a: &LoadArgs) -> Result<(router_dsn::LoadedBoard, Option<router_dsn::KicadContext>)> {
    let opts = LoadOptions { lenient: a.lenient };
    let kicad = a.dsn.extension().is_some_and(|e| e == "kicad_pcb");
    let mut kicad_ctx = None;
    let mut lb = if kicad {
        let (lb, ctx) = read_kicad_as_loaded(&a.dsn, a.strip_routing, a.strip_locked, a.infer_planes, a.infer_current)?;
        kicad_ctx = Some(ctx);
        lb
    } else {
        router_dsn::read_dsn_file(&a.dsn, &opts).with_context(|| format!("loading {}", a.dsn.display()))?
    };
    if a.kicad_out.is_some() && !kicad {
        bail!("--kicad-out needs a .kicad_pcb input");
    }
    if a.strip_routing && !kicad {
        let tracks: Vec<_> =
            lb.board.tracks().filter(|(_, t)| t.fixed == router_core::FixedState::Unfixed).map(|(id, _)| id).collect();
        let vias: Vec<_> =
            lb.board.vias().filter(|(_, v)| v.fixed == router_core::FixedState::Unfixed).map(|(id, _)| id).collect();
        tracks.into_iter().for_each(|id| {
            lb.board.remove_track(id);
        });
        vias.into_iter().for_each(|id| {
            lb.board.remove_via(id);
        });
    }
    Ok((lb, kicad_ctx))
}

/// Logs the loaded design and starts the run's input summary.
fn loaded_summary(a: &LoadArgs, lb: &router_dsn::LoadedBoard, t: Instant) -> InputSummary {
    info!(
        phase = "dsn",
        file = %a.dsn.display(),
        resolution = %lb.context.resolution,
        unit = %lb.context.unit,
        warnings = lb.warnings.len(),
        elapsed_ms = t.elapsed().as_secs_f64() * 1e3,
        "design loaded"
    );
    for w in lb.warnings.iter().take(50) {
        warn!(phase = "dsn", "{w}");
    }
    InputSummary {
        dsn: a.dsn.display().to_string(),
        resolution: lb.context.resolution.to_string(),
        unit: lb.context.unit.to_string(),
        warnings: lb.warnings.iter().map(ToString::to_string).collect(),
        ..InputSummary::default()
    }
}

/// Applies the `constraints.toml` sidecar at `path`; returns its BGA sections (fanout
/// options).
fn apply_constraints(
    path: &std::path::Path,
    board: &mut Board,
    input: &mut InputSummary,
) -> Result<BTreeMap<String, BgaConfig>> {
    let c = Constraints::from_file(path)?;
    let applied = c.apply(board);
    info!(
        phase = "constraints",
        file = %path.display(),
        classes = applied.class_members.len(),
        pairs = board.diff_pairs().count(),
        match_groups = board.match_groups.len(),
        warnings = applied.warnings.len(),
        "constraints applied"
    );
    for w in &applied.warnings {
        warn!(phase = "constraints", "{w}");
    }
    input.constraints = Some(path.display().to_string());
    input.constraint_warnings = applied.warnings.iter().map(ToString::to_string).collect();
    input.class_members = applied.class_members;
    Ok(applied.bga)
}

/// `--impedance`: solves every class on every routable layer, prints the table and logs it.
fn impedance_report(board: &Board) -> Vec<router_core::impedance::ReportRow> {
    let t = Instant::now();
    let rows = router_core::impedance::class_report(board);
    if rows.is_empty() {
        warn!(phase = "impedance", "the stackup gives no dielectric εr / thickness: nothing to solve");
    }
    eprintln!("{}", router_cli::report::impedance_table(&rows));
    info!(
        phase = "impedance",
        rows = rows.len(),
        off_target = rows.iter().filter(|r| r.off_target).count(),
        elapsed_ms = t.elapsed().as_secs_f64() * 1e3,
        "impedance solved"
    );
    rows
}

/// `--import-ses`: applies a Specctra session to the board.
fn import_session(board: &mut Board, path: &std::path::Path, lenient: bool) -> Result<()> {
    let session = router_dsn::read_ses_file(path).with_context(|| format!("reading {}", path.display()))?;
    let stats = router_dsn::apply_session(board, &session, &ApplyOptions { lenient, ..ApplyOptions::default() })
        .with_context(|| format!("applying {}", path.display()))?;
    info!(phase = "ses", file = %path.display(), tracks = stats.tracks, vias = stats.vias, "session imported");
    for w in &stats.warnings {
        warn!(phase = "ses", "{w}");
    }
    Ok(())
}

/// `--zoom`: a window around each named component (its courtyard, else 5 mm square, plus
/// half a millimetre).
fn zoom_windows<'z>(board: &Board, zoom: &'z [String]) -> Result<Vec<(&'z str, Rect)>> {
    let mut windows = Vec::new();
    for refdes in zoom {
        let cid = board.component_by_refdes(refdes).with_context(|| format!("--zoom: no component {refdes:?}"))?;
        let c = board.component(cid);
        let bbox = c
            .courtyard
            .as_ref()
            .map(|p| p.bbox())
            .unwrap_or_else(|| Rect::from_center(c.placement.position, 5 * MM, 5 * MM));
        windows.push((refdes.as_str(), bbox.inflate(MM / 2)));
    }
    Ok(windows)
}

/// `--ses`: writes the board's routing as a Specctra session at `path`.
fn write_ses_output(path: &std::path::Path, lb: &router_dsn::LoadedBoard, summary: &mut RunSummary) -> Result<()> {
    let out = router_dsn::write_ses(&lb.board, &lb.context, &SesOptions::default());
    if let Some(dir) = path.parent().filter(|d| !d.as_os_str().is_empty()) {
        std::fs::create_dir_all(dir).with_context(|| format!("creating {}", dir.display()))?;
    }
    std::fs::write(path, &out.text).with_context(|| format!("writing {}", path.display()))?;
    info!(
        phase = "ses",
        file = %path.display(),
        wires = out.wires,
        vias = out.vias,
        padstacks = out.declared_padstacks.len(),
        off_grid = out.off_grid,
        "session written"
    );
    summary.outputs.push(path.display().to_string());
    summary.ses = Some(SesSummary {
        path: path.display().to_string(),
        wires: out.wires,
        segments: out.segments,
        vias: out.vias,
        declared_padstacks: out.declared_padstacks,
        off_grid: out.off_grid,
    });
    Ok(())
}

/// `--kicad-out`: writes the board's routing into a copy of the KiCad source `src_path`.
fn write_kicad_output(
    out: &std::path::Path,
    ctx: &router_dsn::KicadContext,
    src_path: &std::path::Path,
    board: &Board,
    summary: &mut RunSummary,
) -> Result<()> {
    let src = std::fs::read_to_string(src_path).with_context(|| format!("reading {}", src_path.display()))?;
    let w = router_dsn::write_kicad(board, ctx, &src)?;
    if let Some(dir) = out.parent().filter(|d| !d.as_os_str().is_empty()) {
        std::fs::create_dir_all(dir).with_context(|| format!("creating {}", dir.display()))?;
    }
    std::fs::write(out, &w.text).with_context(|| format!("writing {}", out.display()))?;
    info!(
        phase = "kicad",
        file = %out.display(),
        segments = w.segments,
        vias = w.vias,
        replaced = w.replaced,
        "routed KiCad board written"
    );
    summary.outputs.push(out.display().to_string());
    summary.kicad = Some(router_cli::report::KicadSummary {
        path: out.display().to_string(),
        segments: w.segments,
        vias: w.vias,
        replaced: w.replaced,
    });
    Ok(())
}

fn run(cli: &Cli) -> Result<RunSummary> {
    match &cli.command {
        Command::Bench(_) => bail!("bench is handled in main"),
        Command::Load(a) => load(a),
        Command::Fixture { kind } => match kind {
            FixtureKind::Bga(a) => {
                if a.rows < 6 || a.cols < 6 || a.center_depop + 6 > a.rows.min(a.cols) {
                    bail!("need rows, cols >= 6 and center_depop <= min(rows, cols) - 6");
                }
                let spec = BgaFixtureSpec {
                    rows: a.rows,
                    cols: a.cols,
                    pitch: mm(a.pitch_mm),
                    ball_diameter: mm(a.ball_mm.unwrap_or(a.pitch_mm / 2.0)),
                    center_depop: a.center_depop,
                    depopulate_corners: !a.keep_corners,
                };
                if spec.ball_diameter >= spec.pitch {
                    bail!("ball diameter must be smaller than the pitch");
                }
                let t = Instant::now();
                let mut fx = fixtures::bga_ddr_fixture(&spec);
                info!(phase = "fixture", elapsed_ms = t.elapsed().as_secs_f64() * 1e3, "generated BGA fixture");
                let soc = fx.board.component(fx.soc);
                let zoom = soc
                    .courtyard
                    .as_ref()
                    .map(|c| c.bbox().inflate(MM / 2))
                    .unwrap_or_else(|| Rect::from_center(soc.placement.position, 8 * MM, 8 * MM));
                let windows: Vec<(&str, Rect)> = if a.zoom { vec![("bga_zoom", zoom)] } else { vec![] };
                let mut st = run_stages(&mut fx.board, &a.fanout, &a.route, &BTreeMap::new(), 100, false)?;
                if let Some(r) = &mut st.route {
                    r.remeasure_pairs(&fx.board);
                }
                let mut summary = analyze_and_render("fixture bga", &fx.board, &a.render, &windows, st.overlays)?;
                summary.bga = Some(BgaSummary::from(&fx));
                summary.fanout = st.fanout;
                summary.route = st.route;
                summary.optimize = st.optimize;
                summary.tune = st.tune;
                Ok(summary)
            }
            FixtureKind::Primitives(r) => {
                let board = fixtures::primitives_showcase();
                analyze_and_render("fixture primitives", &board, r, &[], Vec::new())
            }
        },
    }
}

/// `oxide-route bench`: runs the cases, prints the table (or JSON with `--json`), saves
/// and compares baselines. Returns whether a regression was found.
fn bench(cli: &Cli, a: &BenchArgs) -> Result<bool> {
    use rayon::prelude::*;
    use router_cli::bench::{Metrics, default_cases, find_boards, regressions, repo_fixtures, run_case, table};
    let mut paths = a.boards.clone();
    if let Ok(env) = std::env::var("OXIDE_KICAD_BOARDS") {
        paths.extend(std::env::split_paths(&env).filter(|p| !p.as_os_str().is_empty()));
    }
    let fixtures = a.fixtures.clone().unwrap_or_else(repo_fixtures);
    let mut cases = default_cases(&fixtures, &find_boards(&paths));
    if !a.only.is_empty() {
        cases.retain(|c| a.only.iter().any(|o| c.name.contains(o.as_str())));
    }
    if cases.is_empty() {
        bail!("no benchmark cases selected");
    }
    let baseline: Option<Vec<Metrics>> = match &a.baseline {
        Some(p) => Some(
            serde_json::from_str(&std::fs::read_to_string(p).with_context(|| format!("reading {}", p.display()))?)
                .with_context(|| format!("parsing {}", p.display()))?,
        ),
        None => None,
    };
    let run_one = |c: &router_cli::bench::Case| {
        let m = run_case(c);
        info!(
            phase = "bench",
            case = %m.name,
            routed = m.routed,
            connections = m.connections,
            open_nets = m.open_nets,
            router_drc = m.router_drc,
            route_s = m.route_s,
            "case done"
        );
        if let Some(e) = &m.error {
            warn!(phase = "bench", case = %m.name, "{e}");
        }
        m
    };
    let results: Vec<Metrics> = if a.jobs > 1 {
        rayon::ThreadPoolBuilder::new()
            .num_threads(a.jobs)
            .build()
            .context("building the thread pool")?
            .install(|| cases.par_iter().map(run_one).collect())
    } else {
        cases.iter().map(run_one).collect()
    };
    if let Some(p) = &a.save {
        if let Some(dir) = p.parent().filter(|d| !d.as_os_str().is_empty()) {
            std::fs::create_dir_all(dir).with_context(|| format!("creating {}", dir.display()))?;
        }
        std::fs::write(p, serde_json::to_string_pretty(&results)?)
            .with_context(|| format!("writing {}", p.display()))?;
        info!(phase = "bench", file = %p.display(), "results saved");
    }
    if cli.json {
        println!("{}", serde_json::to_string_pretty(&results)?);
    } else {
        print!("{}", table(&results, baseline.as_deref()));
        for m in results.iter().filter(|m| !m.groups.is_empty()) {
            let g: Vec<String> = m
                .groups
                .iter()
                .map(|g| format!("{} {:.1} ps{}", g.name, g.spread_ps, if g.within { " ✓" } else { "" }))
                .collect();
            println!("{} match groups (spread after tuning): {}", m.name, g.join(", "));
        }
        for m in results.iter().filter(|m| m.window_nets > 0) {
            println!("{} length windows: {} of {} nets outside", m.name, m.window_misses, m.window_nets);
        }
    }
    let regressed = baseline.as_ref().is_some_and(|b| {
        results.iter().any(|m| b.iter().find(|o| o.name == m.name).is_some_and(|o| !regressions(m, o).is_empty()))
    });
    Ok(regressed)
}

/// Stitching radius `--stitch-all` uses when no `--stitch-radius-mm` is given (mm).
const DEFAULT_STITCH_RADIUS_MM: f64 = 1.0;

fn main() -> std::process::ExitCode {
    let cli = Cli::parse();
    init_logging(&cli);
    if let Command::Bench(a) = &cli.command {
        return match bench(&cli, a) {
            Ok(regressed) if regressed && a.fail_on_regression => {
                eprintln!("error: regressions against the baseline");
                std::process::ExitCode::FAILURE
            }
            Ok(_) => std::process::ExitCode::SUCCESS,
            Err(e) => {
                eprintln!("error: {e:#}");
                std::process::ExitCode::FAILURE
            }
        };
    }
    let result = run(&cli).and_then(|summary| {
        if cli.json {
            println!("{}", serde_json::to_string_pretty(&summary)?);
        } else {
            for o in &summary.outputs {
                info!("output: {o}");
            }
        }
        Ok(())
    });
    match result {
        Ok(()) => std::process::ExitCode::SUCCESS,
        Err(e) => {
            // `{:#}` prints the context chain on one line, without a backtrace.
            if cli.log_format == LogFormat::Json {
                tracing::error!("{e:#}");
            } else {
                eprintln!("error: {e:#}");
            }
            std::process::ExitCode::FAILURE
        }
    }
}
