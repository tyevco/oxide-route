# Test fixtures

| File | Purpose |
|------|---------|
| `bga_ddr_fixture.dsn` | Hand-written KiCad-8-style Specctra DSN: 16×16 0.8 mm BGA (`U1`, 240 balls, centre G7–K10 depopulated), partial DDR4 DRAM (`U2`, 16 pads), 6-layer stack with two `power` planes, `(resolution um 10)`, polygon pad shape. Loads strictly with no warnings and is DRC-clean. |
| `kicad/mini.kicad_pcb`, `kicad/mini_v9.kicad_pcb` (+ `.kicad_pro`) | Small hand-written KiCad board in KiCad 10 and KiCad 9 syntax for the native KiCad reader / writer tests: rotated footprints, every pad kind, THT / NPTH, zones, rule areas (incl. an edge ring), arcs, vias, jumper pad groups, net classes and patterns. |
| `constraints.toml` | Sidecar high-speed constraints (fab limits, stackup Dk / thicknesses / via Dk for ps delay, layer-aware net classes, diff pairs, match groups, BGA fanout options) that KiCad strips from `.dsn`. |
| `bga_ddr_fixture_sample.ses` | Hand-written FreeRouting-style session routing `DDR_DQ0` (In2) and `DDR_DQ1` (In3) from U1 to U2 through dog-bones and through vias. DRC-clean on the fixture; used to test `--import-ses` and the render of imported routing. |
| `quirks/netlist_short.dsn` | Pad `U2-D1` listed in both `GND` and `DDR_DQ7`. Strict loading fails with a `line:col` error; `--lenient` keeps it in `GND` and warns. |
| `quirks/misplaced_ball.dsn` | 4×4 BGA whose ball `C4` sits at row D's position and `D4` is missing. Loads verbatim; the BGA detector reports `C4→D4`. |
| `quirks/sparse_bga.dsn` | The original fixture's 36-ball sparse BGA image (with `R16` at row T's position). Loads verbatim; the BGA detector rejects it as too sparse (14 % of a 16×16 grid). |

The fully populated synthetic board used for visual checks is generated in code:
`router_core::fixtures::bga_ddr_fixture()` (see `oxide-route fixture bga`).

```bash
cargo run -p router-cli -- load tests/fixtures/bga_ddr_fixture.dsn \
    --constraints tests/fixtures/constraints.toml \
    --import-ses tests/fixtures/bga_ddr_fixture_sample.ses \
    --ses out/bga_ddr_fixture.ses --zoom U1,U2
```

## Changes from the originally supplied files

`bga_ddr_fixture.dsn` was corrected; each original defect is preserved as a `quirks/` file:

1. **Netlist short:** `U2-D1` was in both `GND` and `DDR_DQ7`. It now belongs to `DDR_DQ7` only.
2. **`R16` coordinate:** with JEDEC row letters (A B C D E F G H J K L M N P R T at 0.8 mm), row
   `R` is at y = −5200 µm; the original placed `R16` at −6000 µm (row `T`).
3. **Sparse array:** the original declared 36 of the 240 balls. The image now lists all 240.

`constraints.toml` changes:

* `[net_classes.DDR_SE_50OHM]` gained `nets` / `net_patterns` (an oxide-route extension).
  The original assigned no nets to it, so `DDR_DQ*` stayed in the default class.
* The `enforce_obtuse_pad_exit` comment said "< 90 deg"; it now matches `CLAUDE.md`
  (obtuse, ≥ 135° exits).

## Known remaining quirks (intentional)

* `Pad_DRAM_Poly` is a 360 × 280 µm rectangle given as a 4-vertex polygon, despite the
  "octagonal" comment.
* `constraints.toml` references nets the DSN does not contain (`DDR_DM0`, `DDR_DQS1_P/N`, all
  of `DDR_ADDR_CMD`, `VDD_CORE`, `VCC_IO`). The loader warns and skips them.
* The sidecar's neck-down (65 µm width / clearance) is below its own fabrication minimum
  (75 µm). The loader warns; DRC applies the 75 µm minimum.
