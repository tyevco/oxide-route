# External validation harness: KiCad judges oxide-route

`oxide-route bench` (see `crates/router-cli/src/bench.rs`, `bench/baseline.json`) scores
boards with the router's own connectivity and DRC. This directory is the independent
check: real open-source KiCad boards are stripped, routed by `oxide-route`, and then
**KiCad itself** decides whether the result is connected and clean (`kicad-cli pcb drc`,
the `pcbnew` Python API, KiCad's own Specctra import).

```text
fetch_corpus.py      corpus.toml + corpus.lock.json  ->  corpus/<id>/           (downloads)
prepare_fixtures.py  corpus/<id>/*.kicad_pcb         ->  fixtures/<id>/         (KiCad)
run_benchmarks.py    fixtures/<id>/ + oxide-route    ->  results/report.json    (KiCad judges)
```

`corpus/`, `fixtures/` and `results/` are git-ignored. Third-party board files are never
committed; only their URL, pinned commit, licence and SHA-256 are.

## Setup

* **Python 3.11 or newer**, standard library only (the scripts use `tomllib`).
* **KiCad 8 or newer** (developed and run against KiCad 10.0.8): `kicad-cli` and a Python
  interpreter that can `import pcbnew`.
* **An `oxide-route` binary**: `cargo build --release -p router-cli`. The runner never
  guesses where it is: pass `--oxide-route <path>` or set `OXIDE_ROUTE`.
* Network access for `fetch_corpus.py` only (plain anonymous HTTPS; the requests carry a
  generic user agent and nothing else).

### Finding KiCad

The scripts run under any Python and start KiCad's tools as subprocesses. Everything that
needs `pcbnew` lives in one worker script (`oxbench/pcb_worker.py`) that is run under
KiCad's interpreter. Search order:

| | `kicad-cli` | Python with `pcbnew` |
|---|---|---|
| override | `KICAD_CLI=<path>` | `KICAD_PYTHON=<path>` |
| Windows | `PATH`, then `C:\Program Files\KiCad\<version>\bin\kicad-cli.exe` (newest version first) | `python.exe` beside `kicad-cli.exe` (KiCad bundles it) |
| macOS | `PATH`, then `/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli` | `…/KiCad.app/Contents/Frameworks/Python.framework/Versions/Current/bin/python3` |
| Linux | `PATH` | the interpreter running the script, then `python3` (distribution packages install `pcbnew` for the system Python) |

### Headless use

* **Windows**: nothing to do. KiCad's bundled Python runs `pcbnew` without a window; the
  Windows equivalent of `xvfb-run` is simply not needed. Run the scripts from PowerShell or
  Git Bash with any Python: `python benchmarks\run_benchmarks.py …`.
* **Linux**: `kicad-cli` is headless by itself. `pcbnew`'s Specctra export and zone filler
  create wxWidgets objects, which on some builds need a display. With no `DISPLAY` /
  `WAYLAND_DISPLAY`, the harness wraps the worker in `xvfb-run -a` automatically when
  `xvfb-run` is installed (`sudo apt install xvfb`). `OXBENCH_XVFB=1` forces the wrapper,
  `OXBENCH_XVFB=0` disables it. Wrapping the whole script works too:
  `xvfb-run -a python3 benchmarks/run_benchmarks.py …`.
* **macOS**: no X server is involved; use KiCad's Python as found above. Over SSH without a
  window server session the zone filler may refuse to start; run from a logged-in session.

Two KiCad quirks the worker works around (both seen with KiCad 10.0.8 on Windows):

* `pcbnew.LoadBoard` reports load warnings through wxWidgets' log. Without a wxApp the
  default log target is a dialog, which crashes the interpreter (access violation) on
  KiCad 4/5 boards ("Legacy zone fill strategy is not supported anymore"). The worker
  turns wx logging off.
* `pcbnew.LoadBoard` also crashes when a KiCad 4/5 `.pro` project sits beside the board
  (legacy project migration). The fixture's private copy of a board therefore gets only
  `.kicad_pro` and `.kicad_dru` sidecars; KiCad 4/5 keep their rules in the board file.

### KiCad runs with a private configuration

By default the harness gives KiCad's tools their own, initially empty configuration
directory (`benchmarks/.kicad-config`, git-ignored) through `KICAD_CONFIG_HOME`:

* results do not depend on your library tables and settings, and your settings are not
  rewritten by every `kicad-cli` run;
* with your global footprint library table, `kicad-cli pcb drc` loads every installed
  footprint library for its library-parity checks (1.4 to 1.8 GB of memory with the stock
  KiCad 10 libraries). On a busy machine that step was seen to stall for minutes at no CPU
  use in one run and finish in seconds in the next. With the private configuration there
  is no table to load and the DRC of a small board takes half a second. The parity checks
  then flag every footprint's library as missing (`lib_footprint_issues`, a warning), on
  the reference and on the routed board alike, so they cancel in every comparison.

`OXBENCH_KICAD_CONFIG=user` runs KiCad with your own configuration instead,
`OXBENCH_KICAD_CONFIG=<dir>` with another directory, and a `KICAD_CONFIG_HOME` that is
already set is respected. `baseline.json` and `report.json` record which was used; fixtures
are rebuilt when it changes. Independently, a DRC run that exceeds `--drc-timeout` seconds
(default 600) is killed and tried again, up to three times.

## 1. Fetch the corpus

```bash
python benchmarks/fetch_corpus.py --list          # manifest: tier, status, licence, pin
python benchmarks/fetch_corpus.py                 # everything fetchable
python benchmarks/fetch_corpus.py --tier 2        # or --board <substring>[,…]
python benchmarks/fetch_corpus.py --update-lock   # after editing corpus.toml
python benchmarks/fetch_corpus.py --offline       # verify the cache, download nothing
```

`corpus.toml` lists every board with its source URL, pinned commit (or archive SHA-256),
licence and the files to take. `corpus.lock.json` records the SHA-256 of each downloaded
file; a fetch that would produce different bytes fails. Re-running downloads nothing that
is cached and intact.

Statuses: `resolved` (the requested board, verified), `stand-in` (the request named a kind
of board; one that fits was chosen and can be replaced), `unresolved` and `excluded` (not
fetched; the reason is in the manifest and printed by `--list`). Boards whose licence
could not be confirmed (`licence_ok = false`) are fetched only with `--allow-unlicensed`.

To add a board: add a `[[board]]` entry (full commit hash, licence, `files` relative to
`base`), run `fetch_corpus.py --board <id> --update-lock`, commit the manifest and lock.

## 2. Prepare fixtures

```bash
python benchmarks/prepare_fixtures.py                          # every fetched board
python benchmarks/prepare_fixtures.py --tier 2 --constraints-template
python benchmarks/prepare_fixtures.py --pcb tests/fixtures/kicad/mini.kicad_pcb --id mini
```

Per board, in `fixtures/<id>/`:

| File | What |
|---|---|
| `src/<id>.kicad_pcb` | private copy of the original (KiCad never opens the cached file) |
| `<id>_reference.kicad_pcb` | the original re-saved by the installed KiCad, zones refilled |
| `reference_drc.json` | `kicad-cli pcb drc --format json` of the reference |
| `baseline.json` | reference metrics and DRC status ([schema](schemas/baseline.schema.json)) |
| `<id>_unrouted.kicad_pcb` | tracks, arcs, vias and teardrops removed, zones unfilled; footprints, pad nets, `Edge.Cuts`, rule areas, net classes and rules kept (`.kicad_pro` / `.kicad_dru` beside it) |
| `<id>.dsn` | `pcbnew.ExportSpecctraDSN()` of the unrouted board |
| `constraints.template.toml` | with `--constraints-template`: fabrication minimums, class widths / clearances / pair gaps and name-inferred pairs in oxide-route's sidecar format |

`baseline.json` holds total wirelength (mm), vias split into through / blind-buried /
micro, per-layer track length and share, net completion, per-net length and via count,
and per-differential-pair and per-bus length and skew. Pairs and buses are inferred from
net names (`_P/_N`, `+/-`, `DP/DM`; `D0..D7`), since KiCad boards do not store them.

The reference is judged the same way routed boards are (same KiCad, zones refilled by the
same filler), so legacy boards whose stored fills or rules predate the installed KiCad
compare like for like. `--no-refill` keeps the stored fills. Re-running skips fixtures
whose original file and KiCad version are unchanged; `--force` rebuilds.

To use a hand-edited sidecar, copy `constraints.template.toml` to `constraints.toml` in the
fixture directory and pass `--use-constraints` to the runner.

## 3. Run

```bash
python benchmarks/run_benchmarks.py --oxide-route target/release/oxide-route            # DSN mode
python benchmarks/run_benchmarks.py --oxide-route … --mode both --tier 2
python benchmarks/run_benchmarks.py --oxide-route … --board stm32,ice40 --timeout 900
python benchmarks/run_benchmarks.py --oxide-route … --baseline-report main/report.json   # gate
```

Two modes, both ending in the same KiCad judgement:

* `--mode dsn` (default, the Specctra round trip): `oxide-route load <id>.dsn --route
  --optimize --ses <id>.ses`, then `pcbnew.ImportSpecctraSES()` into the unrouted board.
* `--mode kicad` (oxide-route's native reader and writer): `oxide-route load
  <id>_unrouted.kicad_pcb --route --optimize --kicad-out …`.
* `--mode both` runs the two on every board: the same board through both front ends is a
  check of each.

Then, for either mode: zones are refilled with `ZONE_FILLER`, the board is saved as
`results/<id>/<mode>/<id>_routed.kicad_pcb` with the fixture's project and custom rules
beside it, and `kicad-cli pcb drc --format json` runs on it.

`--reuse-routes` keeps the router output already in the results directory and redoes only
KiCad's part (import, zone fill, DRC, comparison), which is what to use after changing the
harness or the KiCad version.

Routes run one at a time. `--timeout` bounds each `oxide-route` run (default 1800 s; the
process tree is killed), `--router-threads N` sets `RAYON_NUM_THREADS` for it, and
`--router-arg=--fanout` (repeatable) adds router options; per-board options come from
`router_args` in `corpus.toml`. Wall time and peak resident memory of the router process
are measured by the harness; phase timings come from `oxide-route --json`.

Output: a Markdown table on stdout (also `results/report.md`) and `results/report.json`
([schema](schemas/report.schema.json)). `--render a/report.json b/report.json` prints the
merged table of saved reports without routing anything. Columns:

* **Completion (KiCad)**: `1 - unconnected / connections`, both with zones filled:
  `connections` is the ratsnest of the stripped board after its zones are filled (what is
  left for tracks to do), `unconnected` is what KiCad's DRC reports on the routed, refilled
  board. An unrouted board scores 0 whatever its pours connect by themselves.
* **Open per router**: connections oxide-route itself reports as unrouted. Where KiCad
  counts more, the router believed something connected (through a zone, usually) that
  KiCad's filled copper does not connect.
* **DRC errors (ref -> routed)** and **New errors (routing)**: KiCad's error-severity
  violations. Reference boards are rarely clean under a newer KiCad (library mismatches,
  courtyards, silkscreen), so the number that matters is the per-type increase over the
  reference; the figure in parentheses counts only types routing can cause (clearance,
  shorts, widths, dangling tracks, …). `report.json` has the delta for every type.
* **Wirelength / Vias** with ratios against the reference routing.
* **Pair skew**: worst length difference inside a differential pair, reference -> routed,
  over pairs KiCad reports as fully connected. Bus spreads are in `report.json`.
* **Router s / Peak RSS MB**: the `oxide-route` process only.

Specctra-only fixtures (`kind = "dsn-only"`, e.g. Freerouting's test designs) have no
KiCad board to import into: they are routed in DSN mode and reported with the router's own
numbers in parentheses, as a load-and-route check of the strict DSN reader.

### Regression gate

`--baseline-report <report.json>` compares each board and mode with an earlier report and
exits 1 when, beyond the thresholds:

| Check | Flag | Default |
|---|---|---|
| completion dropped | `--max-completion-drop` | 0 |
| new KiCad DRC errors (per type, summed) | `--max-new-drc-errors`, `--drc-routing-only` | 0 |
| wirelength grew | `--max-wirelength-increase` | 5 % |
| via count grew | `--max-via-increase`, `--via-slack` | 10 % + 2 |
| worst pair skew / bus spread grew | `--max-pair-skew-increase-mm`, `--max-bus-skew-increase-mm` | off |
| router time grew | `--max-runtime-increase` | off |
| board missing from the new run | `--require-all` | off |
| a board that ran now fails | always | |

Wirelength and vias are not held against a run whose completion improved. `--thresholds
file.json` sets them per board: `{"default": {…}, "boards": {"<id>": {…}, "<id>:kicad":
{…}}}` with the flag names in snake case. Exit status: 0 fine, 1 regression, 2 setup
problem (no KiCad, no binary, no fixtures), 3 with `--strict` when a board did not run to
the end.

## Tests

```bash
python -m unittest discover -s benchmarks/tests -v
```

* `test_offline.py`: no network, no KiCad. Manifest and lock, corpus fetch against a fake
  server (pinning, caching, tamper detection, archive extraction), DRC report parsing,
  pair / bus inference, comparison and every regression threshold, both JSON schemas, the
  constraints template (also checked against the fields in
  `crates/router-dsn/src/constraints.rs`), process timing and memory, tool discovery.
* `test_kicad_smoke.py`: the whole pipeline on `tests/fixtures/kicad/mini.kicad_pcb` in
  both modes, then the regression gate. Skips without KiCad; the routing part skips
  without a binary (`OXIDE_ROUTE`, else `target/release/oxide-route`).

## Layout

```text
benchmarks/
  corpus.toml  corpus.lock.json      manifest and pins
  fetch_corpus.py  prepare_fixtures.py  run_benchmarks.py
  oxbench/                           shared code (standard library only)
    pcb_worker.py                    the only file that imports pcbnew
  schemas/baseline.schema.json  schemas/report.schema.json
  tests/
  corpus/  fixtures/  results/  .kicad-config/     git-ignored
```

## Limits worth knowing

* Lengths are track copper only (no via barrels, no pad-to-die), so pair and bus skew are
  millimetres of track, not delay. oxide-route's own picosecond figures are in
  `router.own` of each result.
* KiCad's DSN export carries what Specctra can express: zones become `(plane …)`, rule
  areas `(keepout …)`, classes lose per-layer rules and custom `.kicad_dru` rules. The two
  modes therefore start from different information, which is part of what comparing them
  shows.
* The reference DRC is taken with the installed KiCad's rules for the board's own project
  file. Designs made with other fab rules in mind can have many reference errors; compare
  deltas, not totals.
* KiCad stops reporting a violation type at an internal limit (199 per type with KiCad
  10.0.8). A count at the limit is a lower bound, and a delta between two capped counts
  says nothing; the per-type table in `report.json` shows when that is the case.
* Connections are counted the way KiCad's ratsnest counts them. A Specctra design has no
  zones, only `(plane …)` outlines, so oxide-route's own connection count in DSN mode
  (`router.own`) can differ from KiCad's for the same board.
