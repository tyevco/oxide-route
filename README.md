# oxide-route

A clean-room, headless-first PCB autorouter in Rust, built BGA-first: deterministic BGA escape
routing, coupled differential pairs, layer-aware impedance rules and picosecond length matching
are core primitives, not add-ons. See [`CLAUDE.md`](CLAUDE.md) for the full architecture,
[`docs/algorithms.md`](docs/algorithms.md) for the solver math and
[`docs/architecture.md`](docs/architecture.md) for how the code stays general (zones, file
formats, optional stages), the real-board scorecard and the ranked list of known gaps.

## Status

| Milestone | Scope | State |
|-----------|-------|-------|
| 1 | Workspace, `i64` nm geometry, R*-tree index, DRC, synthetic BGA fixture, SVG renderer | **done** |
| 2 | Specctra `.dsn` parser, `constraints.toml` loader, `.ses` round-trip | **done** |
| 3 | BGA detector, power-via drop, ring/quadrant dog-bone fanout, MCMF escape | **done** |
| 4 | Coupled diff-pair ribbon router, PathFinder negotiated congestion | **done** |
| 5 | Octilinear push-and-shove, ps-delay serpentine tuner, post-route mitring / via clean-up | **done** |

## Workspace

| Crate | Contents |
|-------|----------|
| `router-core` | `i64` nanometer units, exact geometry (`Shape = core ⊕ radius` for circles, capsules, ovals, (rounded) rects, polygons), transforms, per-layer `rstar` index, stackup with Dk_eff / ps-per-mm, layer-aware net classes, `slotmap` board arenas, parallel DRC, connectivity / ratsnest, synthetic fixtures. `#![forbid(unsafe_code)]`. |
| `router-dsn` | KiCad `.kicad_pcb` reader (KiCad 8–10, rules and net classes from `.kicad_pro`) and routed-board writer; `winnow` s-expression reader, Specctra `.dsn` → `Board` loader (exact decimal → nm, KiCad quirks, strict netlist checks with `line:col` errors), `.ses` writer / reader / importer (input resolution preserved, `library_out` via declarations, blind-via padstack synthesis), `constraints.toml` sidecar (`deny_unknown_fields`, layer-aware classes, glob net membership, pairs, match groups, BGA neck-down). |
| `router-bga` | Area-array detection (dual pitch, depopulated centres, missing corners, JEDEC name check), rings / escape sides / roles, min-cost-flow via-site and layer assignment, plane drops, 45° dog-bones or stacked via-in-pad microvias, octilinear A* escapes with neck-down widths — all `EscapeLocked`, with terminals for Phase 3. |
| `router-engine` | PathFinder negotiated-congestion router (weighted multi-layer octilinear A*, delay-weighted costs, layer direction bias, via and stitching costs), coupled differential-pair ribbons with layer-aware gap, bounded breakouts and pin-to-pin phase-matching bumps, GND stitching vias; octilinear push-and-shove (exact integer shifts, sliding corners, push-ahead, transactional); picosecond delay model with via-barrel spans; serpentine length matching for match groups (≥ 3w leg gap, coupled-pair accordions with unchanged skew, shove for room); 45° corner mitring and redundant-via removal; delay-aware routing (short match-group members detour through bumps that land them just under their group's target, negotiated inside PathFinder). |
| `router-pipeline` | The stage pipeline (`Pipeline`: fanout, route, optimise, tune, skew rules, pair limits, thermals, clean joins, leave pours, own-pour removal, clean-up of existing copper (opt-in), via budgets, own-pour removal again, clearing of pour edges and covering of slivers (each opt-in), unused-pad removal, plus any custom `Stage`) over one `Board`, with an `Observer` for progress; what the CLI, the benchmark and embedders run. |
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

# Load a KiCad DSN with the high-speed sidecar, import a session, render, write a .ses
cargo run -p router-cli --release -- load tests/fixtures/bga_ddr_fixture.dsn \
    --constraints tests/fixtures/constraints.toml \
    --import-ses tests/fixtures/bga_ddr_fixture_sample.ses \
    --ses out/bga_ddr_fixture.ses --zoom U1,U2
# BGA fanout (plane drops, dog-bones, escapes) on the synthetic board and on the DSN fixture
cargo run -p router-cli --release -- fixture bga --fanout
cargo run -p router-cli --release -- load tests/fixtures/bga_ddr_fixture.dsn \
    --constraints tests/fixtures/constraints.toml --fanout --zoom U1 --ses out/fanout.ses
# 0.5 mm pitch with stacked via-in-pad microvias
cargo run -p router-cli --release -- fixture bga --pitch-mm 0.5 --ball-mm 0.25 --fanout \
    --fanout-style via-in-pad --allow-via-in-pad
# Full flow: fanout + PathFinder routing + coupled pairs + stitching, then a .ses for KiCad
cargo run -p router-cli --release -- fixture bga --fanout --route
cargo run -p router-cli --release -- load tests/fixtures/bga_ddr_fixture.dsn \
    --constraints tests/fixtures/constraints.toml --fanout --route --ses out/routed.ses
# Emphasise some nets in the render
cargo run -p router-cli --release -- fixture bga --fanout --route --highlight DDR_DQS0_P,DDR_DQS0_N
# Phase 4: mitre corners, then delay-match the match groups with serpentines (shoving
# neighbours aside where needed); the JSON summary reports every group's spread in ps
cargo run -p router-cli --release -- fixture bga --fanout --route --optimize --tune
LANE0=DDR_DQ0,DDR_DQ1,DDR_DQ2,DDR_DQ3,DDR_DQ4,DDR_DQ5,DDR_DQ6,DDR_DQ7,DDR_DM0,DDR_DQS0_P,DDR_DQS0_N
cargo run -p router-cli --release -- fixture bga --fanout --route --route-nets $LANE0 \
    --optimize --tune --tune-groups DDR_BYTE_LANE_0 --highlight $LANE0
cargo run -p router-cli --release -- load tests/fixtures/bga_ddr_fixture.dsn \
    --constraints tests/fixtures/constraints.toml --fanout --route --optimize --tune --ses out/tuned.ses
# Delay-aware detours are on by default (route.detours in the JSON summary); turn them off with
cargo run -p router-cli --release -- fixture bga --fanout --route --optimize --tune --no-detours
# KiCad boards directly (no Specctra export, no KiCad install): route from scratch and write a
# routed copy to open in KiCad (refill zones there with B)
cargo run -p router-cli --release -- load my_board.kicad_pcb --strip-routing --route --optimize \
    --kicad-out out/my_board_routed.kicad_pcb
# Netlist problems are errors by default; --lenient downgrades them to warnings
cargo run -p router-cli --release -- load tests/fixtures/quirks/netlist_short.dsn --lenient
# Benchmark: route the fixtures (and any KiCad boards listed in OXIDE_KICAD_BOARDS) and print
# a per-board quality table, with "old → new" cells and verdicts against a saved baseline
cargo run -p router-cli --release -- bench --baseline bench/baseline.json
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
