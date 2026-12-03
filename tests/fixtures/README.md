# Test fixtures

| File | Purpose |
|------|---------|
| `bga_ddr_fixture.dsn` | Hand-written KiCad-8-style Specctra DSN: sparse 16×16 0.8 mm BGA (`U1`), partial DDR4 DRAM (`U2`), 6-layer stack, `(resolution um 10)`, polygon pad shape. Integration input for the Milestone 2 parser. |
| `constraints.toml` | Sidecar high-speed constraints (stackup Dk, layer-aware net classes, diff pairs, match groups, BGA fanout options) that KiCad strips from `.dsn`. |

The fully populated synthetic board used for visual checks is generated in code:
`router_core::fixtures::bga_ddr_fixture()` (see `oxide-route fixture bga`).

## Known quirks in `bga_ddr_fixture.dsn`

These are kept on purpose (the parser must cope with or report them). Fix them only if the tests
are updated to match.

1. **Netlist short:** `U2-D1` appears in both `GND` and `DDR_DQ7`. `Board::connect_pad` rejects
   this with `BoardError::PadAlreadyConnected`. The DSN loader should surface it as an error, or
   as a warning under a lenient mode.
2. **`R16` coordinate:** with JEDEC row letters (A B C D E F G H J K L M N P R T at 0.8 mm),
   row `R` is at y = −5200 µm. The file places `R16` at −6000 µm, which is row `T`.
3. **Sparse array:** only 36 of the 240 balls a depopulated 16×16 array would have are
   declared, and the DRAM image is a 2×8 block. Neither would pass a "≥ 4×4 area array"
   detector on its own.
4. **`Pad_DRAM_Poly`** is a 360 × 280 µm rectangle given as a 4-vertex polygon, despite the
   "octagonal" comment.
5. **Constraints vs. netlist:** `constraints.toml` references nets the DSN does not contain
   (`DDR_DM0`, `DDR_DQS1_P/N`, all of `DDR_ADDR_CMD`). The sidecar loader must warn about and
   skip unknown nets rather than fail.
6. **Acid-trap angle:** `constraints.toml` comments `enforce_obtuse_pad_exit` as "< 90 deg",
   while `CLAUDE.md` requires ≥ 135° exits. The implementation follows `CLAUDE.md`.
