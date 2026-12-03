//! `oxide-route` — headless CLI.

#![forbid(unsafe_code)]

use std::path::{Path, PathBuf};
use std::time::Instant;

use anyhow::{Context, Result, bail};
use clap::{Args, Parser, Subcommand, ValueEnum};
use tracing::{info, warn};

use router_cli::report::{BgaSummary, DrcSummary, RatsnestSummary, RunSummary};
use router_cli::svg::{self, PadColoring, SvgOptions};
use router_core::connectivity::ratsnest;
use router_core::fixtures::{self, BgaFixtureSpec};
use router_core::geom::{Point, Rect};
use router_core::layer::LayerSet;
use router_core::units::{MM, mm};
use router_core::{Board, drc};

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
}

#[derive(Subcommand, Debug)]
enum FixtureKind {
    /// 16×16 0.8 mm BGA (depopulated centre) + DDR4 DRAM + I/O headers, 6 layers.
    Bga(BgaArgs),
    /// Small board exercising every shape/via/keepout kind plus one deliberate DRC error.
    Primitives(RenderArgs),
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
    /// Ball land diameter in mm.
    #[arg(long, default_value_t = 0.4)]
    ball_mm: f64,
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
    render: RenderArgs,
}

#[derive(Args, Debug)]
struct RenderArgs {
    /// Output directory.
    #[arg(long, default_value = "out")]
    out_dir: PathBuf,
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
        ..SvgOptions::default()
    })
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

    let td = Instant::now();
    let report = drc::check(board);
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
    let rn = ratsnest(board);
    info!(
        phase = "ratsnest",
        airwires = rn.airwires.len(),
        routable_nets = rn.routable_nets,
        incomplete_nets = rn.incomplete_nets,
        "connectivity analysed"
    );

    std::fs::create_dir_all(&args.out_dir).with_context(|| format!("creating {}", args.out_dir.display()))?;
    let base = args.name.clone().unwrap_or_else(|| board.name.clone());
    let mut opts = svg_options(board, args)?;
    opts.violations = report.violations.clone();
    opts.drc_ran = true;

    let mut summary = RunSummary::new(command, board, DrcSummary::new(&report, drc_ms), RatsnestSummary::from(&rn));
    summary.outputs.push(write_svg(&args.out_dir.join(format!("{base}.svg")), board, &opts)?);
    for (suffix, window) in extra_windows {
        let zoom =
            SvgOptions { window: Some(*window), title: Some(format!("{} — {suffix}", board.name)), ..opts.clone() };
        summary.outputs.push(write_svg(&args.out_dir.join(format!("{base}_{suffix}.svg")), board, &zoom)?);
    }
    summary.elapsed_ms = t.elapsed().as_secs_f64() * 1e3;
    Ok(summary)
}

fn run(cli: &Cli) -> Result<RunSummary> {
    match &cli.command {
        Command::Fixture { kind } => match kind {
            FixtureKind::Bga(a) => {
                if a.rows < 6 || a.cols < 6 || a.center_depop + 6 > a.rows.min(a.cols) {
                    bail!("need rows, cols >= 6 and center_depop <= min(rows, cols) - 6");
                }
                let spec = BgaFixtureSpec {
                    rows: a.rows,
                    cols: a.cols,
                    pitch: mm(a.pitch_mm),
                    ball_diameter: mm(a.ball_mm),
                    center_depop: a.center_depop,
                    depopulate_corners: !a.keep_corners,
                };
                if spec.ball_diameter >= spec.pitch {
                    bail!("ball diameter must be smaller than the pitch");
                }
                let t = Instant::now();
                let fx = fixtures::bga_ddr_fixture(&spec);
                info!(phase = "fixture", elapsed_ms = t.elapsed().as_secs_f64() * 1e3, "generated BGA fixture");
                let soc = fx.board.component(fx.soc);
                let zoom = soc
                    .courtyard
                    .as_ref()
                    .map(|c| c.bbox().inflate(MM / 2))
                    .unwrap_or_else(|| Rect::from_center(soc.placement.position, 8 * MM, 8 * MM));
                let windows: Vec<(&str, Rect)> = if a.zoom { vec![("bga_zoom", zoom)] } else { vec![] };
                let mut summary = analyze_and_render("fixture bga", &fx.board, &a.render, &windows)?;
                summary.bga = Some(BgaSummary::from(&fx));
                Ok(summary)
            }
            FixtureKind::Primitives(r) => {
                let board = fixtures::primitives_showcase();
                analyze_and_render("fixture primitives", &board, r, &[])
            }
        },
    }
}

fn main() -> Result<()> {
    let cli = Cli::parse();
    init_logging(&cli);
    let summary = run(&cli)?;
    if cli.json {
        println!("{}", serde_json::to_string_pretty(&summary)?);
    } else {
        for o in &summary.outputs {
            info!("output: {o}");
        }
    }
    Ok(())
}
