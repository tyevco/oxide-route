//! `oxide-route` — headless CLI.

#![forbid(unsafe_code)]

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::time::Instant;

use anyhow::{Context, Result, bail};
use clap::{Args, Parser, Subcommand, ValueEnum};
use tracing::{info, warn};

use router_bga::{DetectOptions, EscapeKind, FanoutOptions, FanoutStyle};
use router_cli::report::{
    ArrayFanoutSummary, BgaSummary, DrcSummary, FanoutSummary, InputSummary, OptimizeSummary, RatsnestSummary,
    RouteSummary, RunSummary, SesSummary, TuneSummary,
};
use router_cli::svg::{self, Overlay, PadColoring, SvgOptions};
use router_core::connectivity::ratsnest;
use router_core::fixtures::{self, BgaFixtureSpec};
use router_core::geom::{Point, Rect};
use router_core::layer::LayerSet;
use router_core::units::{MM, mm};
use router_core::{Board, NetId, drc};
use router_dsn::constraints::{BgaConfig, FanoutStyle as SidecarStyle};
use router_dsn::{ApplyOptions, Constraints, LoadOptions, SesOptions};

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
    /// GND stitching via within this radius (mm) of every router via of a differential
    /// pair or impedance-controlled class that declares no `require_stitching_via_radius`.
    #[arg(long)]
    stitch_radius_mm: Option<f64>,
    /// Stitch every layer change, also those between layers that share a return plane
    /// (with no `--stitch-radius-mm`, within 1 mm).
    #[arg(long)]
    stitch_all: bool,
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
    /// Remove vias' non-functional inner-layer pads after the other stages (also set by
    /// the sidecar's `[board] remove_unused_pads`).
    #[arg(long)]
    remove_unused_pads: bool,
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

/// Detects BGAs, fans them out and returns the summary plus SVG overlays (escape
/// terminals, and red rings around balls without a complete escape).
fn run_fanout(
    board: &mut Board,
    args: &FanoutArgs,
    cfg: &BTreeMap<String, BgaConfig>,
    lattice: (router_core::units::Coord, Point),
) -> Result<(FanoutSummary, Vec<Overlay>)> {
    let t = Instant::now();
    if args.allow_via_in_pad {
        board.rules.allow_via_in_pad = true;
    }
    let default = cfg.get("default");
    let mut only = Vec::new();
    for refdes in &args.bga {
        only.push(board.component_by_refdes(refdes).with_context(|| format!("--bga: no component {refdes:?}"))?);
    }
    if only.is_empty() && default.is_some_and(|d| !d.auto_detect) {
        // Auto-detection off: only components with their own `[bga.<REFDES>]` section.
        only = cfg.keys().filter_map(|k| board.component_by_refdes(k)).collect();
    }
    let det_opts = DetectOptions {
        max_pitch: default.map_or(DetectOptions::default().max_pitch, |d| d.max_pitch),
        power_nets: cfg.values().flat_map(|c| c.power_nets.iter().copied()).collect(),
        components: (!only.is_empty()).then_some(only),
        ..DetectOptions::default()
    };
    let det = router_bga::detect_bgas(board, &det_opts);
    let mut summary = FanoutSummary {
        rejected: det.rejected.iter().map(|r| format!("{}: {}", r.refdes, r.reason)).collect(),
        ..FanoutSummary::default()
    };
    for r in &det.rejected {
        info!(phase = "bga", component = %r.refdes, "not an area array: {}", r.reason);
    }
    let mut overlays = Vec::new();
    for a in &det.arrays {
        let c = cfg.get(&a.refdes).or(default);
        let style = match (args.fanout_style, c.map(|c| c.fanout_style)) {
            (Some(StyleArg::ViaInPad), _) | (None, Some(SidecarStyle::VippoMicrovia)) => FanoutStyle::ViaInPad,
            (Some(StyleArg::Dogbone), _) | (None, Some(SidecarStyle::Dogbone)) => FanoutStyle::DogBone,
            _ => FanoutStyle::Auto,
        };
        let opts = FanoutOptions {
            surface_rings: args.surface_rings,
            style,
            via_padstack: c.and_then(|c| c.via_padstack),
            routing_lattice: Some(lattice),
            ..FanoutOptions::default()
        };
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
        let tf = Instant::now();
        let res = router_bga::fanout(board, std::slice::from_ref(a), &opts).remove(0);
        let s = ArrayFanoutSummary::new(board, a, &res);
        info!(
            phase = "fanout",
            component = %a.refdes,
            surface = s.surface,
            dogbone = s.dogbone,
            via_in_pad = s.via_in_pad,
            plane_drops = s.plane_drops,
            incomplete = s.incomplete.len(),
            elapsed_ms = tf.elapsed().as_secs_f64() * 1e3,
            "fanout complete"
        );
        for d in &res.diagnostics {
            warn!(phase = "fanout", "{d}");
        }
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
        summary.arrays.push(s);
    }
    summary.elapsed_ms = t.elapsed().as_secs_f64() * 1e3;
    Ok((summary, overlays))
}

/// The lattice the board is routed on: `--grid-mm` at the origin, else aligned to the
/// finest BGA, else the default. The fanout asks before the router does, so that escapes
/// end where this lattice can pick them up.
fn routing_lattice(
    board: &Board,
    args: &RouteArgs,
    snap: router_core::units::Coord,
    log: bool,
) -> Result<(router_core::units::Coord, Point)> {
    Ok(match args.grid_mm {
        Some(g) if g <= 0.0 => bail!("--grid-mm must be positive"),
        Some(g) => (mm(g), Point::ORIGIN),
        None => {
            let default = router_engine::RouteOptions::default().pitch;
            let lattice = router_bga::board_lattice(board, default, snap);
            if let (true, Some((p, o))) = (log, lattice) {
                info!(
                    phase = "route",
                    pitch_mm = p as f64 / MM as f64,
                    origin = %format!("({:.4}, {:.4}) mm", o.x as f64 / MM as f64, o.y as f64 / MM as f64),
                    "routing lattice aligned to the finest BGA"
                );
            }
            lattice.unwrap_or((default, Point::ORIGIN))
        }
    })
}

/// The nets `--route-nets` / `--route-prefix` name (empty: every net).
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

/// Route and phase 4. Copper the run must keep is held locked for the whole run (no stage
/// may move, reshape or delete it) and released before anything is written: with
/// `keep_existing` (a loaded board not stripped), all existing unlocked copper, and only
/// what is still open is routed; otherwise, when only some nets are routed, the other
/// nets' copper.
#[allow(clippy::type_complexity)]
fn run_route_and_post(
    board: &mut Board,
    args: &RouteArgs,
    snap: router_core::units::Coord,
    keep_existing: bool,
) -> Result<(Option<RouteSummary>, Option<OptimizeSummary>, Option<TuneSummary>)> {
    let nets = routed_nets(board, args)?;
    let active = args.route || args.optimize || args.tune;
    let held = if keep_existing && active {
        Some(router_engine::hold_other_nets(board, &[]))
    } else {
        (!nets.is_empty() && active).then(|| router_engine::hold_other_nets(board, &nets))
    };
    if let Some(h) = held.as_ref().filter(|h| !h.is_empty()) {
        info!(phase = "route", items = h.len(), "existing copper held as it is");
    }
    let result = (|| {
        let route = if args.route { Some(run_route(board, args, snap, !keep_existing)?) } else { None };
        let (optimize, tune) = run_post(board, args, snap, &nets)?;
        Ok((route, optimize, tune))
    })();
    if let Some(h) = held {
        h.release(board);
    }
    result
}

/// Routes the board and logs the negotiation.
fn run_route(
    board: &mut Board,
    args: &RouteArgs,
    snap: router_core::units::Coord,
    remove_existing: bool,
) -> Result<RouteSummary> {
    let t = Instant::now();
    let nets = routed_nets(board, args)?;
    let (pitch, grid_origin) = routing_lattice(board, args, snap, true)?;
    let opts = router_engine::RouteOptions {
        nets: (!nets.is_empty()).then_some(nets),
        max_iterations: args.max_iterations,
        pitch,
        grid_origin,
        snap,
        delay_detours: !args.no_detours,
        pair_vias: !args.no_pair_vias,
        // `--stitch-all` alone stitches pairs and impedance classes within 1 mm.
        stitch_radius: args
            .stitch_radius_mm
            .or(args.stitch_all.then_some(DEFAULT_STITCH_RADIUS_MM))
            .map(|mm| (mm * 1e6).round() as i64),
        stitch_all: args.stitch_all,
        remove_existing,
        ..router_engine::RouteOptions::default()
    };
    let report = router_engine::route_board(board, &opts);
    // Passes were logged as they ran; the summary is for debugging only.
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
    let s = RouteSummary::new(&report, t.elapsed().as_secs_f64() * 1e3);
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
    Ok(s)
}

/// Phase 4 after routing: optional corner mitring / via clean-up, then delay matching.
fn run_post(
    board: &mut Board,
    args: &RouteArgs,
    snap: router_core::units::Coord,
    nets: &[router_core::ids::NetId],
) -> Result<(Option<OptimizeSummary>, Option<TuneSummary>)> {
    let optimize = if args.optimize {
        let t = Instant::now();
        let r = router_engine::optimize(board, (!nets.is_empty()).then_some(nets), snap);
        let s = OptimizeSummary::new(&r, t.elapsed().as_secs_f64() * 1e3);
        info!(
            phase = "optimize",
            corners_mitred = s.corners_mitred,
            corners_kept = s.corners_kept,
            vias_removed = s.vias_removed,
            acute_fixed = s.acute_fixed,
            elapsed_ms = s.elapsed_ms,
            "post-route optimisation complete"
        );
        Some(s)
    } else {
        None
    };
    let tune = if args.tune {
        for g in &args.tune_groups {
            if !board.match_groups.iter().any(|m| &m.name == g) {
                bail!("--tune-groups: no match group {g:?}");
            }
        }
        if args.max_meander_mm <= 0.0 {
            bail!("--max-meander-mm must be positive");
        }
        let t = Instant::now();
        let opts = router_engine::TuneOptions {
            snap,
            max_amplitude: mm(args.max_meander_mm),
            groups: (!args.tune_groups.is_empty()).then(|| args.tune_groups.clone()),
            shove: !args.no_shove,
        };
        let r = router_engine::tune_match_groups(board, &opts);
        for g in &r.groups {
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
        let windows = router_engine::tune_length_windows(board, &opts);
        for w in &windows {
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
        let mut summary = TuneSummary::new(&r, t.elapsed().as_secs_f64() * 1e3);
        summary.windows = windows.iter().map(|w| (w.net.clone(), w.before_mm, w.after_mm, w.meanders)).collect();
        Some(summary)
    } else {
        None
    };
    if args.remove_unused_pads || board.rules.limits.remove_unused_pads {
        let n = router_core::nfp::remove_unused_pads(board);
        info!(phase = "nfp", pads_removed = n, "non-functional via pads removed");
    }
    Ok((optimize, tune))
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
    let mut input = InputSummary {
        dsn: a.dsn.display().to_string(),
        resolution: lb.context.resolution.to_string(),
        unit: lb.context.unit.to_string(),
        warnings: lb.warnings.iter().map(ToString::to_string).collect(),
        ..InputSummary::default()
    };
    let mut bga_cfg: BTreeMap<String, BgaConfig> = BTreeMap::new();
    if let Some(path) = &a.constraints {
        let c = Constraints::from_file(path)?;
        let applied = c.apply(&mut lb.board);
        info!(
            phase = "constraints",
            file = %path.display(),
            classes = applied.class_members.len(),
            pairs = lb.board.diff_pairs().count(),
            match_groups = lb.board.match_groups.len(),
            warnings = applied.warnings.len(),
            "constraints applied"
        );
        for w in &applied.warnings {
            warn!(phase = "constraints", "{w}");
        }
        input.constraints = Some(path.display().to_string());
        input.constraint_warnings = applied.warnings.iter().map(ToString::to_string).collect();
        input.class_members = applied.class_members;
        bga_cfg = applied.bga;
    }
    if !a.no_infer_pairs {
        input.inferred_pairs = lb.board.infer_diff_pairs().len();
    }
    input.stackup_advice = lb.board.stackup().advice();
    for m in &input.stackup_advice {
        info!(phase = "stackup", "{m}");
    }
    if a.impedance {
        let t = Instant::now();
        let rows = router_core::impedance::class_report(&lb.board);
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
        input.impedance = rows;
    }
    if let Some(path) = &a.import_ses {
        let session = router_dsn::read_ses_file(path).with_context(|| format!("reading {}", path.display()))?;
        let stats = router_dsn::apply_session(
            &mut lb.board,
            &session,
            &ApplyOptions { lenient: a.lenient, ..ApplyOptions::default() },
        )
        .with_context(|| format!("applying {}", path.display()))?;
        info!(phase = "ses", file = %path.display(), tracks = stats.tracks, vias = stats.vias, "session imported");
        for w in &stats.warnings {
            warn!(phase = "ses", "{w}");
        }
        input.imported_ses = Some(path.display().to_string());
    }

    let mut windows = Vec::new();
    for refdes in &a.zoom {
        let cid = lb.board.component_by_refdes(refdes).with_context(|| format!("--zoom: no component {refdes:?}"))?;
        let c = lb.board.component(cid);
        let bbox = c
            .courtyard
            .as_ref()
            .map(|p| p.bbox())
            .unwrap_or_else(|| Rect::from_center(c.placement.position, 5 * MM, 5 * MM));
        windows.push((refdes.as_str(), bbox.inflate(MM / 2)));
    }
    // Route on the design's own resolution grid so the `.ses` reproduces it exactly.
    let snap = lb.context.resolution.nm_per_count().unwrap_or(1);
    let (fanout, overlays) = if a.fanout.fanout {
        let lattice = routing_lattice(&lb.board, &a.route, snap, false)?;
        let (f, o) = run_fanout(&mut lb.board, &a.fanout, &bga_cfg, lattice)?;
        (Some(f), o)
    } else {
        (None, Vec::new())
    };
    let (mut route, optimize, tune) = run_route_and_post(&mut lb.board, &a.route, snap, !a.strip_routing)?;
    if let Some(r) = &mut route {
        r.remeasure_pairs(&lb.board);
    }
    let mut summary = analyze_and_render("load", &lb.board, &a.render, &windows, overlays)?;
    summary.fanout = fanout;
    summary.route = route;
    summary.optimize = optimize;
    summary.tune = tune;
    if let Some(path) = &a.ses {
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
    }
    if let (Some(out), Some(ctx)) = (&a.kicad_out, &kicad_ctx) {
        let src = std::fs::read_to_string(&a.dsn).with_context(|| format!("reading {}", a.dsn.display()))?;
        let w = router_dsn::write_kicad(&lb.board, ctx, &src)?;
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
    }
    summary.input = Some(input);
    summary.elapsed_ms = t.elapsed().as_secs_f64() * 1e3;
    Ok(summary)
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
                let (fanout, overlays) = if a.fanout.fanout {
                    let lattice = routing_lattice(&fx.board, &a.route, 100, false)?;
                    let (f, o) = run_fanout(&mut fx.board, &a.fanout, &BTreeMap::new(), lattice)?;
                    (Some(f), o)
                } else {
                    (None, Vec::new())
                };
                let (mut route, optimize, tune) = run_route_and_post(&mut fx.board, &a.route, 100, false)?;
                if let Some(r) = &mut route {
                    r.remeasure_pairs(&fx.board);
                }
                let mut summary = analyze_and_render("fixture bga", &fx.board, &a.render, &windows, overlays)?;
                summary.bga = Some(BgaSummary::from(&fx));
                summary.fanout = fanout;
                summary.route = route;
                summary.optimize = optimize;
                summary.tune = tune;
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
