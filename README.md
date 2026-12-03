# oxide-route

A clean-room, headless-first PCB autorouter in Rust, built BGA-first: deterministic BGA escape
routing, coupled differential pairs, layer-aware impedance rules and picosecond length matching
are core primitives, not add-ons. See [`CLAUDE.md`](CLAUDE.md) for the full architecture and
[`docs/algorithms.md`](docs/algorithms.md) for the solver math.

## Status

| Milestone | Scope | State |
|-----------|-------|-------|
| 1 | Workspace, `i64` nm geometry, R*-tree index, DRC, synthetic BGA fixture, SVG renderer | **done** |
| 2 | Specctra `.dsn` parser, `constraints.toml` loader, `.ses` round-trip | next |
| 3 | BGA detector, power-via drop, ring/quadrant dog-bone fanout, MCMF escape | — |
| 4 | Coupled diff-pair ribbon router, PathFinder negotiated congestion | — |
| 5 | Octilinear push-and-shove, ps-delay serpentine tuner | — |

## Workspace

| Crate | Contents |
|-------|----------|
| `router-core` | `i64` nanometer units, exact geometry (`Shape = core ⊕ radius` for circles, capsules, ovals, (rounded) rects, polygons), transforms, per-layer `rstar` index, stackup with Dk_eff / ps-per-mm, layer-aware net classes, `slotmap` board arenas, parallel DRC, connectivity / ratsnest, synthetic fixtures. `#![forbid(unsafe_code)]`. |
| `router-dsn` | Specctra DSN / SES and sidecar constraints (Milestone 2). |
| `router-bga` | BGA topology and escape routing (Milestone 3). |
| `router-engine` | Diff-pair, PathFinder, push-and-shove, length tuning (Milestones 4–5). |
| `router-cli` | `oxide-route` binary (`clap`, `tracing` JSON logs) and the SVG board renderer. |

## Quick start

```bash
cargo test --workspace
cargo clippy --workspace --all-targets -- -D warnings

# Synthetic 16×16 0.8 mm depopulated BGA + DDR4 DRAM board → out/*.svg
cargo run -p router-cli --release -- fixture bga --out-dir out
# Geometry primitives showcase (one deliberate clearance violation)
cargo run -p router-cli --release -- fixture primitives --out-dir out

# Variants and render options
cargo run -p router-cli --release -- fixture bga --rows 20 --cols 20 --pitch-mm 1.0 --center-depop 6
cargo run -p router-cli --release -- fixture bga --window -7,-7,7,7 --layers F.Cu --color-by layer --pin-names
# Machine-readable output: JSON log lines on stderr, run summary on stdout
cargo run -p router-cli --release -- --log-format json --json fixture bga
```

The SVGs use millimetres with y pointing up like the board. Each layer is its own `<g id="layer-…">`
group, and pads, tracks and vias carry `<title>` tooltips (pin, net, net class), so they can
be inspected in a browser.

## Conventions

- Internal coordinates are `i64` nanometers, y-up, within `±2^30 nm`; geometric predicates are
  exact (`i128`).
- Board state is mutated only through `Board` methods so the spatial index stays in sync;
  `Board: Clone` for speculative and parallel evaluation.
- Design rules are resolved per `(NetClass, LayerId)`.
- Routers may only move items whose `FixedState` is `Unfixed`.
