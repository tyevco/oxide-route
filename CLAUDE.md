# Project: `oxide-route` — High-Speed, BGA-First PCB Autorouter in Rust

## 1. Mission & Core Architecture
Build a clean-room, headless-first PCB autorouter in Rust that improves upon FreeRouting by making **deterministic BGA escape routing**, **coupled differential-pair routing**, **layer-aware impedance control**, and **spatial R*-tree indexing** first-class primitives.

### Workspace Structure
Organize the project as a Cargo workspace:
- `router-core`: `i64` nanometer coordinate math, geometric primitives (circles, rounded rects, polygons, capsules), `rstar` R*-tree spatial index, stackup model, and DRC engine. (`#![forbid(unsafe_code)]`)
- `router-dsn`: Specctra `.dsn` parser and `.ses` serializer (`winnow` or `nom`), plus `constraints.toml` sidecar loader (`serde` + `toml`).
- `router-bga`: Topological BGA grid detector, power/ground plane-drop solver, ring/quadrant classifier, dog-bone & VIPPO microvia synthesizer, and network-flow escape router.
- `router-engine`: Coupled differential-pair ribbon router, PathFinder negotiated-congestion A* router, octilinear push-and-shove, and propagation-delay serpentine length tuner.
- `router-pipeline`: the stage pipeline (`Pipeline` of `Stage`s: fanout, route, optimise, tune, skew rules, pair limits, thermals, clean joins, leave pours, own-pour removal, clean-up of existing copper (opt-in), via budgets, own-pour removal again, clearing of pour edges and covering of slivers (each opt-in), unused-pad removal, custom stages) over one `Board`, observable stage by stage; the one place the stage order and inputs are decided.
- `router-cli`: Headless CLI (`clap`), structured JSON progress logs (`tracing`), and a standalone SVG board visualizer for step-by-step geometric debugging.

### Data-Oriented Design & Precision
- **Fixed-Point Nanometers (`i64`):** Convert all `.dsn` units into integer nanometers (`nm`) immediately upon ingestion to eliminate floating-point drift during 45°/90° push-and-shove operations.
- **Flat Arenas:** Store board objects (pads, tracks, vias, zones, nets) in `slotmap` arenas rather than cyclic object graphs so board state can be cloned or evaluated in parallel via `rayon`.

---

## 2. Multi-Stage Routing Pipeline

Execute routing as a deterministic 4-phase pipeline rather than naive sequential net-by-net A*:

### Phase 1: Board Analysis, Stackup & BGA Topology
- Ingest `.dsn` geometry and merge with `constraints.toml` (which supplies missing high-speed rules that KiCad strips from `.dsn` exports).
- Detect area-array footprints (BGAs) using spatial nearest-neighbor graphs ($\ge 4 \times 4$ pad clusters, pitch $\le 1.27\text{ mm}$).
- Partition BGA balls into concentric rings (Ring 0 = perimeter) and 4 escape quadrants (N, S, E, W).
- Identify `GND` and power balls (via net name patterns or `constraints.toml` power classes) and drop them straight to internal planes via local vias *before* routing any signal escapes.

### Phase 2: Global BGA Escape Routing (Fanout Engine)
- **Outer Rings (Ring 0–1):** Route directly outward on the component's surface layer without vias where clearance permits.
- **Inner Rings (Ring 2+):** Synthesize 45° dog-bone traces (enforcing obtuse $\ge 135^\circ$ pad exits to prevent acid traps) and drop vias—using span-limited microvias (e.g., `L1->L2`, `L2->L3`) when configured for $\le 0.5\text{ mm}$ pitch.
- **Layer Distribution:** Map deeper concentric rings to progressively deeper internal signal layers so escape traces do not choke a single layer.
- **Lock Escapes:** Mark all synthesized escape traces and vias as `FixedState::EscapeLocked` so Phase 3 routes *from the fanout vias* rather than thrashing inside the BGA courtyard.

### Phase 3: Coupled Diff-Pair & Negotiated-Congestion Routing
- **Layer-Aware Net Classes:** Look up `(NetClass, LayerId) -> { trace_width, clearance, diff_pair_gap }` dynamically on every layer transition so traces resize automatically between outer microstrip and inner stripline layers.
- **Coupled Differential Pairs:** Route `_P`/`_N` pairs simultaneously as a dual-track corridor maintaining constant `diff_pair_gap`. Allow uncoupled single-ended breakouts only within `max_uncoupled_length` at pin escapes, and inject intra-pair phase-matching bumps immediately at the BGA fanout exit.
- **PathFinder Congestion Loop:** Run a via-cost-aware, layer-biased octilinear A* router with PathFinder negotiated congestion (incrementally raising the traversal cost of over-subscribed routing resources across iterations until DRC violations = 0).
- **Octilinear Push-and-Shove:** Nudge existing unfixed tracks aside at 45°/90° angles before resorting to rip-up.

### Phase 4: Propagation-Delay Length Matching & Cleanup
- **Electrical Delay Matching:** Compute cumulative propagation delay ($t_{pd}$ in picoseconds) using per-layer velocity ($v = c / \sqrt{D_{eff}}$) and via barrel delay—never match raw physical length across mixed microstrip/stripline layers.
- **Serpentine Meander Synthesizer:** Tune match groups (e.g., DDR byte lanes `DQ[0..7]` to `DQS`) by inserting serpentine accordions into open channels. Enforce a strict minimum gap of $\ge 3\times$ trace width between parallel meander legs to prevent self-coupling crosstalk.
- **Post-Route Optimization:** Remove redundant vias, miter corners to 45°, run a full DRC verification pass, and export `.ses`.

---

## 3. Mandatory EDA & Manufacturing Safeguards
1. **KiCad `.dsn` / `.ses` Quirks:**
   - Parse `(polygon ...)` and `(path ...)` custom pad shapes alongside circles and rectangles.
   - Preserve the input `.dsn` `(resolution ...)` unit multiplier and coordinate orientation when writing `.ses`.
   - Explicitly declare any newly created via padstacks in the `.ses` `(library_out ...)` section so KiCad's importer does not silently drop them.
2. **Irregular BGAs:** Never assume solid $N \times N$ matrices; support depopulated centers, missing corner balls, and dual-pitch grids.
3. **Return Path Integrity:** Penalize high-speed layer transitions that lack a nearby `GND` stitching via, and treat reference plane splits as high-cost obstacles.

---

## 4. Incremental Execution Milestones
Build and verify in strict order—**do not skip visual verification**:
1. **Milestone 1:** Workspace setup, `i64` geometry primitives, R*-tree index, and an SVG board renderer in `router-cli`.
2. **Milestone 2:** Specctra `.dsn` parser, `constraints.toml` loader, and `.ses` round-trip exporter with unit tests.
3. **Milestone 3:** BGA detector + power-via drop + quadrant/ring dog-bone fanout engine verified via SVG output on a synthetic 256-ball (16×16, 0.8 mm pitch, depopulated center) test board.
4. **Milestone 4:** Coupled diff-pair router + PathFinder negotiated-congestion engine.
5. **Milestone 5:** Octilinear push-and-shove + picosecond serpentine length-matching tuner.

---

## 5. Repository Conventions (for agents working in this repo)

### Commands
```bash
cargo build --workspace
cargo test --workspace                     # unit + integration tests (fast, < 30 s)
cargo clippy --workspace --all-targets -- -D warnings
cargo fmt --all
# Visual check of the synthetic BGA/DDR fixture (writes SVGs into out/):
cargo run -p router-cli --release -- fixture bga --out-dir out
cargo run -p router-cli --release -- fixture primitives --out-dir out
# Load a DSN + sidecar, import a session, render and write a .ses (strict; add --lenient to
# downgrade netlist errors to warnings):
cargo run -p router-cli --release -- load tests/fixtures/bga_ddr_fixture.dsn \
    --constraints tests/fixtures/constraints.toml --import-ses tests/fixtures/bga_ddr_fixture_sample.ses \
    --ses out/bga_ddr_fixture.ses --zoom U1,U2 --out-dir out
# BGA detection + fanout (Milestone 3), with terminal / failure overlays in the SVGs:
cargo run -p router-cli --release -- fixture bga --fanout --out-dir out
cargo run -p router-cli --release -- load tests/fixtures/bga_ddr_fixture.dsn \
    --constraints tests/fixtures/constraints.toml --fanout --zoom U1 --out-dir out
# Routing (Milestone 4) after fanout; --highlight emphasises nets in the SVG:
cargo run -p router-cli --release -- fixture bga --fanout --route --out-dir out
# Phase 4 (Milestone 5): mitre / via clean-up and ps delay matching with serpentines:
cargo run -p router-cli --release -- fixture bga --fanout --route --optimize --tune --out-dir out
cargo run -p router-cli --release -- fixture bga --fanout --route --optimize --tune \
    --route-nets DDR_DQ0,DDR_DQ1,DDR_DQ2,DDR_DQ3,DDR_DQ4,DDR_DQ5,DDR_DQ6,DDR_DQ7,DDR_DM0,DDR_DQS0_P,DDR_DQS0_N \
    --tune-groups DDR_BYTE_LANE_0 --out-dir out
# Every DRC violation and warning (layout-review rules included), one per line:
cargo run -p router-cli --release -- fixture bga --fanout --route --optimize --drc-out out/drc.txt --out-dir out
# Whole-board routing benchmark (slow in debug):
cargo test --release -p router-engine --test fixture -- --ignored
# Per-board quality table against the committed baseline (fixtures, plus real KiCad boards
# when OXIDE_KICAD_BOARDS lists them); run it before and after routing changes, and refresh
# the baseline (--save bench/baseline.json) when a change is accepted; DRC warnings are
# counted by kind and any kind that grows is a regression (OXIDE_KICAD_BOARDS is a
# path list: `:`-separated, `;` on Windows; record baselines on Linux, where CI runs):
OXIDE_KICAD_BOARDS=/path/to/boards cargo run -p router-cli --release -- bench \
    --baseline bench/baseline.json [--fail-on-regression] [--only kvm] [--jobs 4]
# KiCad boards: load, route from scratch, write a routed .kicad_pcb:
cargo run -p router-cli --release -- load board.kicad_pcb --strip-routing --route --optimize \
    --kicad-out out/board_routed.kicad_pcb --out-dir out
# Same, keeping zone-covered inner layers free of tracks (reference planes drawn as zones):
cargo run -p router-cli --release -- load board.kicad_pcb --strip-routing --infer-planes \
    --route --optimize --out-dir out
# Clean up the design's existing power and plain signal copper too (opt-in; alone, or last
# after the other stages); pairs, high-speed nets, clocks and locked copper are never touched:
cargo run -p router-cli --release -- load board.kicad_pcb --infer-planes --clean-held \
    --kicad-out out/board_clean.kicad_pcb --drc-out out/drc.txt --out-dir out
# Take ground vias off supply pours' edges and thin copper out of the pours (each opt-in; both
# change the design's own unlocked copper, the second adds rule areas without pours):
cargo run -p router-cli --release -- load board.kicad_pcb --infer-planes --clear-pour-edges \
    --cover-slivers --kicad-out out/board_pours.kicad_pcb --drc-out out/drc.txt --out-dir out
# Impedance of every class on every routable layer (2D field solution from the stackup):
cargo run -p router-cli --release -- load board.kicad_pcb --infer-planes --impedance --out-dir out
# Reader check on real KiCad boards outside the repo (connected + DRC-clean as designed):
OXIDE_KICAD_BOARDS=/path/to/boards cargo test --release -p router-dsn --test kicad_external -- --ignored --nocapture
```

### Modelling invariants (do not break)
- All internal coordinates are `i64` **nanometers**, **y-axis up** (Specctra convention). The SVG
  renderer is the only place that flips y.
- Board coordinates must stay within `±router_core::units::MAX_COORD` (2^30 nm ≈ 1.07 m) so the
  exact `i128` geometric predicates cannot overflow.
- Every copper primitive is a `Shape { core, inflate }` — a point / segment / simple polygon core
  Minkowski-inflated by a radius. Circles, capsule tracks, ovals, rects and rounded rects are all
  this one type, so clearance tests reduce to one exact core-distance predicate.
- Board arenas are private; mutate only through `Board` methods so the per-layer R*-tree stays in
  sync. `Board` is `Clone` for speculative / parallel evaluation.
- Design rules are looked up per `(NetClass, LayerId)` via `NetClass::rule(layer)`; never cache a
  single width per net.
- Routing code may only move items whose `FixedState` is `Unfixed`. The one exception is
  the optimiser's tidy and mitre (below), which may split `EscapeLocked` tracks, trim an
  escape's stub left dangling past the point where the route joined it (or bypassed by
  a router via in its own pad), remove a supply net's drop via that reaches no other
  layer, plane or zone of its net (with its dog-bone), and shorten an escape's free end
  for a mitre; never user-locked or system copper (the tidy never splits or merges it).
  The router's own pair escape tidy (`optimize::tidy_pair_escapes`, in `finish_pair`
  before phase matching, coupled pairs only) may do the same where a leg runs back
  along its own escape to a breakout via on it: split the escape at joins, drop the
  router's copy of the doubled piece and trim the stub past the via (never merging, so
  ribbon tracks stay; kept only with no island added). A
  run that routes only some nets (`--route-nets`, `--route-nets-file` for names with
  commas, `--route-prefix`) holds every other net's unlocked copper locked for the run
  (`router_engine::hold_other_nets`, released before output), and a loaded board not
  `--strip-routing`ed holds all its existing copper and routes only what is open: that
  copper is the design's to keep, and no stage may move, reshape, re-angle or delete it,
  but for its unlocked tracks lying wholly inside their own net's pour, which the own-pour
  stage takes off (below), and, only where the user asks for it (`--clean-held`, off by
  default), the unlocked tracks of power and plain signal nets, which the `CleanHeld` stage
  reshapes, and likewise (`--clear-pour-edges`, `--cover-slivers`) the free ground vias and
  drops, and the plain tracks beside a neck, which the pour stages move (below). Which nets those are is `router_engine::keeps_shape`'s alone to say (`scope`):
  never a pair's, a match group's (its reference included), one with a length window or in a
  skew rule, one of a class with an impedance target, rise time or other high-speed rule, nor
  a clock (told by the name of the net or class, since no board file says: `CLK`, `CLOCK`,
  `XTAL`, `OSC` anywhere, a word such as `CK`, `XIN`, or one ending in `SCK`, `SCL`; rather
  one net too many). `router_engine::reshape_plain` (the pipeline runs a stage with
  `Stage::reshapes_plain` inside it) unlocks just those, locks every other net's unlocked
  copper, and undoes the whole stage if any track or via out of bounds, or locked by the
  design on any net, is not exactly as it was, or a net out of bounds has any more.
  A held via that its island's copper joins on one layer only (a kept fan-out escape:
  pad, stub, via) is where that island is routed from, on the via's other layers
  (`access::open_held_vias`; loose track ends of the island stay accessible too), so
  routes continue the escape instead of reaching the pad another way and leaving it
  dangling.
  `write_kicad` keeps every source `segment` / `arc` / `via` whose copper the board still
  has exactly (net, layers, geometry, size, lock) byte for byte, UUID included, and writes
  only the rest, so an unchanged board writes its source back.
- DSN/SES numbers are converted with exact rational arithmetic (`router_dsn::units`), never
  `f64`. `.ses` output must use the input DSN's `(resolution …)` (`DsnContext`) and declare
  every via padstack it references in `(library_out …)`.
- The DSN loader is strict by default: netlist shorts, unknown pins and duplicate nets are
  errors with `line:col`. Only `LoadOptions { lenient: true }` turns them into warnings.
- `constraints.toml` is parsed with `deny_unknown_fields`; applying it never fails (unknown
  nets/layers become warnings).
- Clearance probes and DRC share one rule (`Board::effective_clearance`, neck-down aware);
  routers must probe with `Board::clearance_conflicts` so anything they place is DRC-clean.
  DRC alone applies KiCad's item semantics for neck regions (`Board::drc_clearance`,
  `drc_neck_width_for`: a region relaxes a pair when either whole item touches it); probes
  need both anchors inside, which is never looser, so routed copper still passes.
  Two-item `.kicad_dru` rules (`B.Type`, `X.enclosedByArea`, `B.intersectsArea`,
  `X.Pad_Type`, `X.Pad_Number !=`, …) become `Rules::pair_rules`
  (`router_core::item_rule`: per alternative, conditions on each item, matched either way
  round, last match wins) that DRC applies; the router keeps class clearances there, and
  zone rules carry such `B` conditions as `PourClearance::item_conds`.
- Everything the fanout places is `FixedState::EscapeLocked`; Phase 3 routes from the
  reported `Terminal`s. Escape bends never exceed 45° (interior angle ≥ 135°). Both balls
  of a differential pair in one array escape to one side, on one layer, the same way
  (vias if either is past the surface rings), ending within one pitch of each other.
- Escapes end on the array's outside line (half a pitch beyond the outer balls), except
  where `FanoutOptions::routing_lattice` shows the router could not get past the array's
  own perimeter vias from there: those are continued through the via row on the array's
  grid. Callers that route afterwards pass the lattice they will route on.
- Fanout style defaults to `Auto` (`fanout::room`): dog-bones only where a via and an
  escape channel fit between balls, else via-in-pad when the rules allow it; no channel
  between balls means only ring 0 escapes on the surface. Explicit styles still win.
- The routing lattice is aligned to the finest BGA (`router_bga::routing_lattice`, ≤ 0.2 mm,
  on the design's resolution) unless `--grid-mm` is given; grid code must go through
  `Grid::pt` / `nearest` / `snap` (nodes are `origin + k·pitch`, not multiples of the pitch),
  and node budgets are scaled by `Tune::lattice_scale`.
- The router never commits conflicting copper: when negotiation does not converge,
  conflicts the shove cannot fix are dropped (reported unrouted), so router DRC stays 0.
- A via is a laser microvia when its padstack says so (`Padstack::laser`, KiCad `via micro` /
  `via blind`), else when it spans one dielectric and is not through (`Board::is_microvia`);
  microvias use the microvia fab limits. DRC checks annular rings per layer (vias:
  `min_annular_ring`, KiCad `min_via_annular_width`; plated pads: `min_pad_annular_ring`),
  drilled depth / drill (`max_aspect_ratio`, default 12; microvias over their dielectric,
  `max_microvia_aspect_ratio`, default 1) and microvia stack depth
  (`max_stacked_microvias`). Fanout stacks drill dielectrics too deep for a laser as one
  buried mechanical via (`fanout::add_stack`).
- The two nets of a differential pair only need the pair's `diff_pair_gap` between them
  (`Board::required_clearance`); every other pair of nets needs the class clearance. A
  pair whose class declares no gap is routed coupled at the class clearance
  (`NetClass::pair_gap`).
- Pair breakouts keep `Board::required_clearance` of their layer from the partner's copper
  (a hard rule); a ribbon end counts only once its breakouts are routed, and is priced on
  geometry (length, vias, pin-to-pin skew, `max_uncoupled_length`), not congestion. Pair
  copper is pre-chamfered so the optimiser's mitres cannot undo phase matching.
- A coupled pair changes layer only through a pair via (`pair::pair_via_legs`: mirrored 45°
  fans to two vias at the pair clearance, axis-aligned headings, no added skew). A ribbon
  starts and ends on the layer it was searched for; work off that layer has its own budget
  so it never starves the single-layer search. Breakout overlaps are priced against other
  *pairs'* copper only (single-ended nets make way). `--no-pair-vias` turns the move off.
- `commit` never lays a segment exactly on a track the net already has (no doubled copper).
- A job whose searches ran out of budget from both ends is routed at once at a capped
  present factor (`FALLBACK_PF`), so it holds a route and its blockers see a conflict; it
  still steps the retry ladder (other end, more budget), which bounds the fallback.
  A pair's ribbon budget grows with the ladder too (`RIBBON_RETRY_MAX`). Jobs given up
  before convergence get one transactional second chance on the settled board (without
  the antipad price), kept only if it converges with more connections and no fewer
  coupled pairs (`Negotiation::routed_and_coupled`: routed pairs that are coupled; a
  given-up pair is not one). Pairs still uncoupled
  at the end search again with a larger ribbon budget (`RECOUPLE_RIBBON_SCALE`) and the
  board renegotiates around them, kept only if it converges with no connection lost and
  more pairs coupled.
- A long pad no lattice node reaches directly (a fine-pitch row off the lattice) is left
  through its exits (`Access::exits`, `Env::exit_landings`): straight along the pad's long
  axis to just past its end, then onto the lattice. Exits are a fallback only, so pads the
  lattice reaches keep their routes. A pair whose ribbon search is stuck on every layer
  (no start or no goal end broke out) searches again with breakouts that, when the first
  leg walls the second in, leave through the exits (`BreakoutCtx::exits`, `Env::prefer_exits`), the first leg keeping
  clear of the partner's exit stubs: side-by-side long pads leave the same way, at their
  own pitch.
- A finished coupled candidate whose legs overlap (crossed at a pair via) is always
  refused; in full it can be checked whole (`pair::legs_clash`: the soft index's
  clearance between the two nets and each drill's hole clearance) and refused if its legs
  clash; a breakout via's own drill keeps the hole clearance from the partner's copper
  (`Env::avoid_hole_ok`, for partner copper only: `Env::avoid_other_net`). The whole-pair
  check runs only where nothing negotiates afterwards (`Env::strict_legs`, exit-mode
  retries): elsewhere refusing candidates cost connections. "No ribbon path" says how
  many ends broke out and how close the search came. Jobs dropped at commit are searched
  again alone on the committed board (hard obstacles), kept only if DRC finds nothing new;
  the outcome is appended to the job's reason. The optimiser removes a short tee only if
  the net stays as connected both with pours and without zone pours
  (`connectivity::copper_islands`: a pour's fill is only modelled). Message positions use the source's axes (`Board::at_mm`,
  `Board::source_y_down`).
- Search guides (`router_engine::guide`) use only fixed copper and the outline (cached per
  run) plus per-pass history; single-ended searches use them only after failing from both
  ends (they overestimate, so they cost path quality).
- The router keeps tentative copper in its own soft index and commits `Unfixed` tracks/vias
  at the end; computed geometry is snapped to `RouteOptions::snap` (the design's resolution
  step) so `.ses` output reproduces it exactly. Shove, tuner and optimiser keep every
  vertex on that grid too (exact integer intersections; no float rounding of offsets).
- DRC warning checks are registered in `drc::CHECKS` (one `fn(&Board) -> Vec<Violation>` each,
  in the `drc/` module of their concern); they run in parallel, so a check never depends on
  another. `drc::check` honours `Board::drc` (sidecar `[drc] skip` / `as_errors`); the hard
  checks always run and alone decide `is_clean` unless a check is promoted to an error.
- Delays are always compared in ps from `router_engine::net_delays` (layer `ps/mm` plus
  via barrels between the layers actually used, clipped to each via's own span so a
  stacked microvia counts once, from `Stackup::layer_z`), never raw length;
  intra-pair skew is pin-to-pin (escapes included). The exception is a `.kicad_dru` mm
  `skew` group (`MatchGroup::by_length`): it is matched in KiCad's length model (copper
  plus barrels) by tuning on `Stackup::uniform` at the fastest layer's velocity; a sidecar
  `[[match_groups]]` of the same name replaces it and is matched in delay. Likewise a
  pair whose class has a `.kicad_dru` mm `skew (within_diff_pairs)`
  (`NetClass::intra_pair_skew_nm`) is phase-matched in that length model
  (`drc::kicad_lengths`), not in delay; a sidecar `intra_pair_skew_tolerance_ps` for
  the class replaces it and is matched in delay. DRC `SkewOutOfRange` (`drc::skew_out_of_range`)
  mirrors KiCad's `skew_out_of_range` over `Board::skew_rules`: each net is checked
  against its last matching `skew` rule only (KiCad's precedence: a later lane-group rule
  takes the pair rule's nets), and lengths are KiCad's: copper plus the via barrels used
  (an outer layer's copper in full, an inner one's to its middle), where a run of one
  layer's tracks that ends on a via's or pad's centre counts, inside that copper, as the
  straight way from the centre to where the run first leaves it (a turn hidden in a via
  counts for less than is drawn); an end off the centre is not clipped. The tuner measures
  `by_length` groups the same way.
  A pair whose nets a later lane-group rule takes is phase matched in that length model
  to a quarter of the group's limit (or its class's pair limit if tighter), since the
  group compares its legs too; per-layer phase bumps may not take a length-held pair
  past its limit. The design's skew rules are met by default after optimise and tune,
  before the thermals stage
  (`router_pipeline::SkewRules`, `router_engine::match_skew_rules`, `--no-skew-rules`;
  the CLI adds it whenever it routes, optimises or tunes a board with skew rules, and
  `bench` on such boards): only where a rule still fails, pairs outside a
  `within_diff_pairs` rule get serpentines on their shorter leg and failing lane groups
  are tuned, each on a clone kept only if its rule's excess shrinks (a lane group's by
  over 0.5 µm), no rule's grows and no pair within its uncoupled limit goes past it;
  held copper is never lengthened, and a board whose rules pass, with every pair within
  its uncoupled limit, is untouched. Before that the stage redraws pairs with fewer
  turns (`router_engine::respan`; the pairs of each failing lane group together, then
  each other pair past its uncoupled limit), since a routed ribbon's staircase of turns,
  not its breakouts, is what uses up `diff_pair_uncoupled` on a dense board:
  `straighten_pair` replaces a stretch between two places where the legs run side by
  side on one layer by a straight run or one or two 45° turns where that fits
  (`Unfixed` full-width copper, phase bumps inside included), `rephase` matches the
  legs again in the length model with square bumps (four chamfers, about 0.6 mm of
  coupled length per mm added against 2.4 for `pair::phase_bumps`' trapezoids), on the
  layers where the leg is short first, and the group is tuned. Each group or pair is one
  clone, kept only if a rule's excess or the pairs' uncoupled excess shrinks and no
  rule's excess, no pair's limit, no pour's islands and no `drc::check` kind gets worse
  (plain nets the moved copper lets run straighter are optimised first); pairs matched
  in delay (a sidecar tolerance or match group) or held in a length window
  (`skew::length_held` is `None`) are never redrawn. A stretch may also start or end at
  two side-by-side vias or pads, drawn anew there (`respan::ends`: straight out, then onto
  the spacing outside their copper): a pair whose turns the route stage slid out of its
  vias has no side-by-side stretch near them. Each redrawn line is checked whole, track
  remainders included, and never adds a hairpin (`Leg::curls_more`) or a `LayerSkew`
  (`balance_layers`). A redraw that leaves its group outside the rule, or adds a DRC item,
  is tried with one pair at a time another way (`skew::Way`, at most `DRC_ROUNDS`), not
  thrown away. A coupled bump that does not fit a pair's uncoupled limit is tried as one
  trapezoid (half the turns), and only where nets still fall short may the tuner take
  pairs that were already past their limit past it again
  (`tune_match_groups_spending`), if more nets come inside the rule than pairs go past.
  Where pairs were redrawn, `skew::clear_pair_ends` last draws pair ends still in a
  `StrictTee` anew out of their vias and pads, kept only with every limit, rule, pour and
  `drc::check` kind no worse. Held legs are never touched.
  A pair is re-phased by phase bumps beside its partner first (`pair::phase_bumps`, at
  most twice the gap high), serpentines on its shorter leg only for what they leave.
  When per-layer bumps leave a length-held pair outside its length limit at route time,
  its length matching is tried again without them and the closer result is kept.
  The tuner takes back a coupled bump that takes a pair within its uncoupled limit past
  it (every bump's turns cost about 3.3 pair pitches of coupled length), then tries the
  least that brings the pair within tolerance; a pair already past it is tuned as before.
- What the skew rules stage leaves past a KiCad pair limit is routed again on the settled board
  (`router_engine::meet_pair_limits`, the pipeline's `PairLimits` stage: right after the skew
  rules, since once the later stages have settled the plain nets round the pairs far fewer find
  another way; with `--route`, on by default, `--no-pair-limits`; log target `pair_limits`): the
  pairs of a lane group whose `skew` rule fails together, then each pair past its uncoupled
  limit or its `within_diff_pairs` rule. A unit's `Unfixed` copper (of a branched pair only each
  leg's longest piece between pads) comes off, the plain signal nets of the run that may move go
  to the soft index, everything else is hard; ribbons are searched to every layer with their
  uncoupled copper priced (`Tune::uncoupled_price`: breakouts, turns, pair vias), under a few
  price sets (some price other nets' pours), then finished as the router finishes a pair, mitred
  (`ease_corners` where a step is too short for a mitre), redrawn and tuned. The first of its
  two sweeps moves no other net for a pair alone, so one pair's hard way does not take another's
  easy one; in the second, candidates have at most `MAX_MOVED` plain nets in the way routed
  again round them within their via budgets. New layer changes get the return vias `stitch`
  gives them while routing (a candidate leaving more of them without one is refused). Candidates
  are judged best first and kept only if a limit or rule is met more nearly and no
  connection, rule's excess, pair's limit, pour, `drc::check` kind (`TraceInPour` counted
  for its own pairs only) or moved net's width gets worse (moved nets' copper up by ≤ 50 % + 2 mm). Where refused candidates cut a pour, the next
  round prices those places (`PourCuts`). Pairs with locked or held copper, matched in delay or
  held in a length window are never touched, nor is a board whose pairs are within their limits.
- Push-and-shove only moves `Unfixed` single-ended tracks (never diff-pair legs, pads, vias
  or locked copper), stays octilinear, and runs on a board clone (transactional).
- Meanders keep ≥ `meander_gap_multiplier` widths between parallel legs, never enter
  neck-down courtyards, never cross themselves or a track of their net (or the partner)
  except at a shared end, and a shove made for a meander may not push another group
  member past `target + tolerance/2` nor leave a shoved net with a new self-crossing or
  acute junction.
- Front ends (DSN, KiCad) only build a `Board`; stages and back ends never depend on the
  source format. KiCad input: y negated, copper layers in physical order, `power` layers
  are planes, pad angles absolute, class widths are defaults (`class_width_is_minimum =
  false`), holed rule areas hugging the edge become edge clearance. Layer kinds are taken
  as declared; `KicadOptions::infer_planes` (`--infer-planes`, off by default) also takes an
  inner signal layer under one board-sized zone, with no tracks in the design, as a plane.
- KiCad custom rules (`.kicad_dru`, `router_dsn::kicad_dru`) never fail a load: what is not
  understood becomes a warning. Pair rules land in a class derived from the pair's own
  (`DiffPair::class`); the nets keep their class. KiCad's `diff_pair_uncoupled` is the whole
  pair's, ours is per end (half of it), and it is a ceiling only: breakouts stay local
  (`LOCAL_REACH`) however lax it is. A rule with `(layer …)` touches only those layers
  (an outer pair gap never reaches stripline). Width / clearance rules land in a class
  derived from the net's; derived classes are named `<base>+rules[k]` and the sidecar's
  `[net_classes.<base>]` settings apply to them too (sidecar last, it wins). A clearance
  rule that is not understood and exceeds every class clearance warns `UNENFORCED
  CLEARANCE`; a pad-scoped clearance becomes a ring keepout (`Keepout::net`: its own net
  may enter), and so does a KiCad pad / footprint local clearance above the class's. A
  `track_width` / `clearance` rule over courtyards (`A.intersectsCourtyard('REF')`) or over
  named rule areas that forbid nothing (`A.intersectsArea('NAME')`, `Board::rule_areas`)
  becomes one `NeckRegion` per outline carrying only that rule's width / clearance and
  `(layer …)` scope (`Board::neck_width_for`, `neck_clearance`): a width-only rule never
  relaxes clearance, a clearance-only rule never narrows, and a class `min_trace_width` or
  the fab minimum still floors the width. An area clearance above every class clearance
  stays `UNENFORCED CLEARANCE`. Neck-down only relaxes (DRC requires `min(neck width,
  class requirement)`), never tightens; DRC floors a region's width at the fab minimum
  only (the area rule comes later and wins in KiCad). A layer-scoped width rule's `min`
  is enforced only on its layers (`NetClass::min_trace_width_layers`). Zone rules
  (`A.Type == 'Zone'`, optionally `A.NetName != 'X'`, `B` a footprint, pad or
  `B.hasNetclass('C')`) become `Rules::pour_clearances` (used by `fill`), and `A.Parent ==
  B.Parent` pad rules `Rules::same_part_pad_clearance`. A `hole_clearance` rule on
  footprints / pads rings their drills (plated pads, and `Board::plain_holes` for NPTH;
  `A.NetName == ''` selects pads without a net) with a keepout of `drill/2 + value` on its
  layers; a `B.NetName != 'X'` exclusion makes X the ring's own net (one net at most).
  One between items of the same part is a relaxation DRC already grants. Board-wide
  (or `A.Type == 'Via'`) `via_diameter` / `hole_size` minimums raise the fab via limits
  (microvias too, as KiCad checks every via), and any class via below the board's via
  minimums is enlarged for routing with a warning; DRC `ViaSize` takes a via's drill from
  its padstack when the via has none of its own. With
  `KicadOptions::infer_current` (`--infer-current`) a net whose width rules cover only
  outer layers is drawn, on every routable layer, at the IPC-2221 width of its outer
  width's current (at most 3× the outer width; logged per net); no current is claimed, so
  a connection that does not fit falls back to the declared minimum.
- The router's antipad price (`Env::antipad_crowding`, single-ended nets only) runs on
  boards without match groups or length windows unless the sidecar's `[board]
  antipad_price` (`ManufacturingLimits::antipad_price`) says otherwise: there it trades
  delay matching and coupled pairs for plane integrity, so it is the user's call.
- Teardrops are the EDA tool's to build: a class's `teardrops` (sidecar, or a KiCad source
  via's `(teardrops … (enabled yes))`) puts KiCad's default `(teardrops …)` block on each
  written via of its nets (files from KiCad 8 on); the source's teardrop zones are read as
  nothing and dropped when routing is written (KiCad rebuilds them on refill), and
  `legacy_teardrops yes` warns. Teardrops never relax annular-ring checks.
- KiCad courtyards are the outline their graphics close (`close_loops`: lines and arcs
  chained, concave kept); the bounding box only when nothing closes.
- DRC clearance compares with KiCad's 0.5 µm epsilon (`drc::DRC_EPSILON`); probes do not.
- `--strip-routing` removes unlocked tracks and vias only; locked KiCad copper stays
  `UserFixed`. `--strip-locked` (`KicadOptions::strip_locked`) removes it too; `bench`
  strips it on external boards so they are routed whole, as their baselines were.
- Holes of any nets keep `limits.min_hole_to_hole` between walls and never overlap
  (`Board::hole_conflicts`, DRC `HoleToHole`); stacked microvias drill different
  dielectrics and do not clash. Router via probes, stitching and commit check it, and
  tentative same-net vias of different connections are negotiated apart
  (`SoftIndex::hole_clashes`); a connection's own vias (a pair leg's breakouts and ribbon
  vias included) are checked with `Path::hole_clash`, and a candidate that clashes is
  rejected. Drills keep `limits.min_hole_clearance` (KiCad `hole_clearance`) from other
  nets' copper: `Board::hole_copper_conflicts` in via probes, fanout, stitching and via
  arrays, the drills of fixed and tentative vias / pads in clearance probes, and DRC
  `HoleClearance`. The via probe counts tentative copper only the hole reaches (copper
  its pad already overlaps is counted once). Pair breakouts and legs keep it from the
  partner's vias too (`astar::Avoid` carries each via pad's drill; a new via's own drill
  keeps it from the partner's copper, `Env::avoid_hole_ok`), and pair vias are
  spaced so each drill keeps it from the partner's pad. Inside neck-down
  regions whose clearance plus a via's ring is under it, vias cost `HOLE_NECK_COST` more
  (`Env::hole_binds`). A `.kicad_dru` `AB.isCoupledDiffPair()` clearance is the
  pair's leg-to-leg clearance (`NetClass::diff_pair_clearance`), never a net clearance.
- Length windows (`Board::length_windows`) are lengths in mm (copper plus via barrels), not
  delays: measured with `router_engine::length_windows`, met from below by
  `tune_length_windows` (after match groups) and from above by the length repair after
  convergence (pairs: bounded ribbon search; single-ended nets: cheap vias). The repair, like any stage that
  re-negotiates a settled board, is transactional: kept only if no connection or coupled
  pair is lost and the over-length shrinks.
- Zones are copper areas (connectivity, never obstacles); plane layers are whole-board
  areas. A zone's own clearance (`Zone::clearance`, KiCad `connect_pads (clearance …)`)
  sizes its voids with the nets' clearance, the larger winning, unless a `.kicad_dru`
  zone rule (`Rules::pour_clearances`, `Board::pour_rule`) matches the item: KiCad takes
  the zone's clearance as an implicit rule that custom rules override, so the rule's
  value stands (`Board::plane_void`): fill, antipad DRC and the router's crowding price
  all use it; so does a padstack's
  declared antipad (`Padstack::plane_clearance`, sidecar `[padstacks.<name>]`). A KiCad
  9 padstack layer's `(clearance)` is a pad clearance on that layer (`Inner`: all inner). Cut-outs live on the area (`Zone::holes`, `Keepout::holes`), never in a `Shape`:
  use `CopperArea::contains` / `touches` and `Keepout::blocks`, not the outline alone.
- A zone joins only what its pour reaches: `connectivity::net_islands` pours each zone
  (`router_core::fill`, a 0.1 mm raster around other nets' copper) and an island holds
  the pieces its items touch. Routing is planned with `planning_islands`, which does not
  count pours on routable layers (routing cuts them; `RouteOptions::trust_pours` is for
  the repair rounds), and the result is always judged with `net_islands`. A route that
  starts from a pour starts at `Fill::anchor`, a point on the piece, never at the
  outline's centre. A pad is entered at its centre unless a track end cannot sit there
  (keepout or another net's clearance): then at the free points of the pad itself
  (`access::pad_points`). Nets with areas are routed: islands not touching an area connect to it (via drop
  on plane layers). On a net whose areas are all zones, a pour on a routable layer that
  a capacitor pad sits over from the other side is planned as a node only capacitors
  reach at their distance (others pay `POUR_JOIN_PENALTY`), so each capacitor drops to
  it by its own via (`access::decap_pours`); transactional (`RouteOptions::decap_drops`):
  a board left open is routed again without, and the run with fewer open connections
  is kept. Pads linked inside a part (`Board::link_pads`) need no copper.
- Impedance comes from `router_core::impedance` (2D field solution, `docs/algorithms.md`
  §H), never a closed-form formula. A trace's references are the nearest `Plane`/`Mixed`
  layers (or its `reference_plane`); with no planes declared, the adjacent copper. Dk_eff
  is field-solved wherever the stackup gives the dielectrics (εr and thickness); a
  sidecar `dk_eff` wins. Sidecar `impedance_ohm` / `diff_impedance_ohm` size a class per
  routable layer, never below fab minimums; per-layer sidecar widths / gaps are kept.
  εr are quoted at `[stackup] dk_frequency_ghz` (default 1 GHz); a class with a rise time
  is sized and reported at its knee frequency (`Stackup::at_frequency`, `loss::dk_at`).
  Solver tests must stay fast in debug (the coarse `SYNTH_MESH` / `EFF_MESH` exist for that).
- A class's `min_trace_width` (KiCad `min` with a larger `opt`, sidecar
  `min_trace_width_nm`) is what DRC enforces (`NetClass::required_width`). A single-ended
  connection that fails at its class width retries at once at `NetClass::narrow_width`
  (declared minimum, never below the IPC-2221 width for the class's `current_a`, nor the
  fab minimum) and keeps it; pairs never narrow. A sidecar `current_a` widens the class to
  its IPC-2221 width on every routable layer (`router_core::current`), over impedance;
  `[board] current_model = "ipc2152"` sizes it from IPC-2152's chart and modifiers
  instead (opt-in, clamped conservative, IPC-2221 outside the charts, the conservative
  chart on boards under 76 × 76 mm), and a class's `current_derating` multiplies the
  cross-section under either model.
- Router vias of a `current_a` net without copper areas get parallel vias after commit
  (`via_array::reinforce`: same padstack and span, joined on every layer the net uses,
  only where clear) until each group carries the current (`drc::via_currents`). Barrels
  are rated from IPC-2152's universal chart (`current::ipc2152_universal_current`, no
  modifiers; IPC-2221 inner outside its range); sidecar `[board] via_current_model =
  "ipc2221_inner"` selects the conservative IPC-2221 inner rating (`ViaCurrentModel`).
- A class's `max_vias` is a hard limit on the router vias of one connection (escape vias
  are the fanout's; a pair counts per leg, breakouts and pair vias included; a detour
  counts all its legs). `astar::route_search` searches without counting first and counts
  vias only when that path has too many, so where the limit does not bind results are
  unchanged.
- `TraceInPour` (`drc::traces_in_pours` over `drc::pour_traces`) judges other nets' traces in
  each supply pour (zones of nets that are not ground: ground pours on routed layers are there
  to flow round traces). A trace within `POUR_ESCAPE` (2 mm) of its own pads in the zone is
  the escape they need and is not counted. A net warns, once per zone, when its trace
  bounds or cuts a neck between the pour's own pads and vias (widest ways over the pour's
  raster, as filled and with the foreign traces taken out) that ends under what it needs
  (the rail's class width on that layer, or `POUR_NECK`, 1 mm, where the class says
  nothing of its own; never more than the pads and vias on the lesser side are wide
  together) and has lost two raster cells or more to traces or is cut apart, or when it runs
  `POUR_RUN` (10 mm) or more in the pour. A pad or via joins the pour as wide as the pour
  touches it anywhere round it (`Raster::under`), not at its centre: a trace along one side of
  a long pad squeezes nothing, and a via on the pour's edge can still be cut off. Held copper is reported like the router's. Every other stage's "no kind
  may grow" judge leaves this kind out (`router_engine::judged`), since that later stage works
  it off: counting it there cost pairs their skew.
  `router_engine::leave_pours` (the pipeline's `LeavePours` stage, after the clean joins, with
  `--optimize`, on by default, `--no-leave-pours`) routes each flagged plain net of the run
  (nets `clean_reroute` may move as signals; no pairs, match groups, length windows, areas or
  return paths) again alone: its runs in pours one at a time, then whole, by the clean search
  with supply pours priced, then the router's own (`RouteOptions::supply_pour_price`, for
  this pass only). Kept only if the net runs ≥ 1 mm and 10 % less in supply pours or squeezes
  them less, and neither more, on `clean_reroute`'s terms (connectivity, width, via budget,
  copper, no strict tee or jog more), no DRC kind above its count when the pass began, no
  track end more off a via's centre, and other nets' pours in no more islands also when
  poured at the zones' `min_thickness` and half of it (`clean::pours::Thin`: `fill` keeps
  ways the EDA tool drops). Islands do not see an outer ground pour cut up (its parts stay
  joined through the planes by their vias), so every other net's pour, ground's included, is
  also judged by the pieces the EDA tool's refill leaves (`router_core::pieces::PourPieces`:
  the zone's minimum width, thermal reliefs and spokes, zones that fill first; re-poured
  only round changed tracks and vias), always against the board as the pass began, so all kept
  reroutes together count (`clean::pours::Whole`): no piece in two parts of 10 mm² or more
  each (a tenth of the largest piece on small pours), and neither the largest piece nor the
  whole pour down by over 2 % (or 4 mm², up to 10 %). Where a route would, the clean search
  runs once more with the places it cut priced (`PourCuts`) and, in one price set, ground
  copper (`Preferences::ground`). Its judge runs the cheap tests first, then the DRC checks
  that refuse most (`drc::judge_part`), then the others (`drc::judge_rest`). Only `Unfixed`
  copper moves: the net's, and where its leaving lets plain nets beside its old copper run
  straighter (`ExtraBends` up) theirs is straightened with it, judged as one change
  (`clean::beside`, as in `clean_reroute`); log target `leave_pours`.
- Stage order and inputs live in `router_pipeline` only: the CLI (`build_pipeline`), `bench`
  and embedders build a `Pipeline`; never sequence fanout / route / optimise / tune by hand in
  a front end. The CLI and `bench` order them fanout, route, optimise, tune, skew rules,
  pair limits, thermals (after the other copper stages so it relieves what any of them starves),
  clean joins (transactional over every DRC kind, on the finished board), leave pours, own-pour
  removal, the clean-up of existing copper where asked for, via budgets (last to lay new
  routes; after those two, whose tracks were in its way), own-pour removal again (for what
  that left covered), the pour edge and sliver stages where asked for, unused-pad removal.
  Sidecar BGA sections become fanout options in
  `router_cli::plan::fanout`.
- See `docs/architecture.md` for the layering and the ranked list of known gaps; update it
  when one closes.
- Delay detours (`router_engine::elongate`) only lengthen single-ended members that are
  short of their group's target, never past `target − tolerance/10`; members that set or
  meet a target stay frozen during the delay stage, so targets never move. Candidate delays
  are exact whole-net delays (escapes and via spans), and detour corners are pre-chamfered.
  Members further short get priority (lower present-overlap price, `tolerance / shortfall`);
  a member that would overshoot its ceiling takes top priority for its plain route.
- Coupled pairs short of their group's target (`elongate::pair_detours`) are searched
  again through waypoints (`pair::ribbon_via`: a stage in the ribbon search state, the
  centre passing each within `WAYPOINT_REACH` pitches; no waypoints, no change) that
  make square bumps beside the old centre line, at the first pass's present factor
  scaled by `tolerance / shortfall`. Only pairs the tuner leaves outside tolerance are
  tried, only candidates landing in the window count, and a detour is frozen while what
  it overlaps renegotiates; it is kept only if that converges with nothing lost and the
  board, committed on a copy and tuned (`tuned_outside`, `bench`'s measure), ends less
  far outside tolerance. Displaced members are judged after tuning, never by shortfall.
- A class's `max_via_stub` bounds the unused barrel of every via of its nets
  (`Stackup::via_stub` over `Board::via_layers_used`; DRC `ViaStub`). The search never
  takes a layer change that would exceed it, and a pair leg is checked whole
  (`Path::max_stub`).
- A class's `max_via_stub` covers through-hole pins too (`Board::pin_stub`: the barrel
  beyond the layers the net uses, the component's side counted as used); routes attach to
  such pins only on layers that keep it (`access::pin_layers`), and DRC checks it.
- A class's `edge_margin` is a preference, never a clearance: the router prices moves
  ending inside it and DRC warns, so nets from edge connectors stay routable.
- Class-to-class clearances (`Rules::class_clearances`, sidecar `[[class_clearance]]`,
  `*` for every class, optional layers) raise `Rules::clearance` between those classes'
  nets; a name covers its `+rules` derived classes too.
- Nets of classes at different `voltage`s (sidecar `voltage_v`) keep the IPC-2221B spacing
  for the difference (`router_core::voltage`: internal column inside the board, outer
  column by `[board] coating` / `above_3050_m`), inside `Board::required_clearance`, so
  router and DRC share it; neck-down never relaxes it, and `max_clearance` covers it.
- Split-ground bridges come from the sidecar (`[[bridges]]`, `Board::bridges`): jobs
  whose ends are in different partitions pay `BRIDGE_COST` per crossing between
  partitions off every bridge (sampled along each move; a price, never an obstacle), and
  DRC `BridgeCrossing` reports such crossings. Nothing changes without declared bridges.
- Reference-plane gaps come from `router_core::reference::ReferenceMap` (per routable
  layer: where its nearest return plane has no copper, widened by 3 dielectric heights).
  Only return-sensitive jobs (pairs, match-group members, classes with an impedance
  target) price moves over it (`REF_GAP_COST`); the route report lists their mm over gaps.
  Whole-board planes and plane-free stackups have no gaps.
- A pair leg whose breakout via and ribbon via clash hole-to-hole (a drop, then a hop) is
  merged into one via when both are the same padstack (`Path::merge_clashing_vias`: the
  link moves to the layer the second via led to); otherwise the candidate is rejected.
- Layout-review rules are DRC warnings (`drc::layout`): `AngleGrid` / `AngleDrift`
  (off 0/45/90° by over 0.5°; drift under 10°; chords of a source arc,
  `Board::arc_tracks`, are not judged), `SelfCrossing`, `Hairpin`,
  `ExtraBends`, `Corner90`, `MidTrackTee`, `BranchOffPad`, `PowerBranch`,
  `DuplicateSegment`, `ViaBudget`, `Dangling`, `PourEdgeWrap`, `PourSliver` (`Hairpin` on
  every net, exempting only the tuner's / phase matching's tagged `Board::meander_tracks`; acute corners
  stay `AcuteAngle`), each with net, layer and a source-axis position. Pours are judged
  as the EDA tool refills them: `PourSliver` skips pieces under `Zone::min_thickness`
  and, when `Zone::remove_islands` (KiCad `island_removal_mode` 0 / absent: yes; 1: no),
  islands; `PourEdgeWrap` is the board checker's `POUR_EDGE_WRAP`: per kept fill piece
  (≥ 0.05 mm²) of a zone whose net is not ground, each ground via of any span whose centre
  lies inside the piece's outer outline (holes included: a closed outline is at distance 0
  inside) or within its radius plus `POUR_EDGE_MARGIN` of it (`Fill::outer_near`); the
  optimiser's move right after `trim_anchor_stubs` (`wrap::slide_wrapped_drops`) slides each `Unfixed` ground drop
  (a via joined on one layer only, by a plain stub from a pad of its net, or in the pad
  with no track; a via in a pad that a track leaves links that pad and stays)
  that sits inside or within that margin of a non-ground zone outline (any layer) along a
  straight octilinear stub from the pad to the nearest legal site clear of them (same
  padstack and span, the net's areas still reached, no other net's pour cut into more
  pieces), kept only if the whole board's DRC has fewer `PourEdgeWrap` and no kind more
  and no ground net has more islands, with pours or without (all moves judged together,
  else one by one, at most `MAX_JUDGED` DRC runs); the search can also price such sites (`Env::wraps_pour`, `POUR_WRAP_COST` vias; a plane
  drop so priced is kept only once no cheaper state is left), opt-in
  (`RouteOptions::wrap_vias`, `--wrap-vias`: on a real board's full re-route it cut more
  wraps but moved the negotiation enough to grow antipad webs and strict tees);
  `StrictTee` (own check `strict_tees`) mirrors the board checker's strict tee rule
  (tees off pads / vias on any net, a signal net with ≥ 3 track ends on one pad or via,
  splits under 45°); a late optimiser pass (`optimize::trim_anchor_stubs`, plain
  signal nets) rebuilds a chain end whose last turn sits inside a via's copper by a simple
  route turning outside it, else (nets whose delay is not measured) moves the via onto
  that turn (`shift_via`: the via fits there as the router's probes require, its other
  joins rebuilt to the new centre by simple routes), and drops stubs lying wholly in a
  pad and dead-end steps from a via's centre inside its pad, per step kept only if
  nothing else of the net (nor nearby pours) gets worse; via joins stay at the centre.
  `drc::layout::route_legal` refuses a route turning inside the pad of a via it ends on
  (`turns_in_via`, signal nets), so the straightening, dejog and branch rejoins never
  lay one and `ExtraBends` does not count it as a simpler route.
  Before that, `pathfinder::chain_reroute` (end of `route_board`,
  `RouteOptions::daisy_chains`, default on, `--no-daisy-chains`) routes each plain signal net
  (`access::daisy_chainable`: not a strict-tee supply, no areas, pair, match group,
  length window or rise time) with a `StrictTee` again alone as one open chain of its
  islands (`access::chain_order`, `RouteOptions::plan_daisy`), kept only with its tees
  down, connectivity and open connections kept, no net's shape warning (per kind), its
  topology rules, edge / antipad advice or held-pour cuts up, ≤ 50 % + 2 mm more copper,
  and no more vias unless one per tee removed within `layout::via_budget`.
  What the optimiser's local passes still leave, `clean::clean_reroute` (the
  pipeline's `CleanJoins` stage, with `--optimize`, on by default, `--no-clean-joins`;
  after the thermals stage, whose relief would otherwise judge and move other copper
  than it does without the pass) routes again: each plain signal net (daisy-chainable,
  no delay or return path to keep) flagged `StrictTee` or `Jogs`, first the piece of a run round a
  fault (cut on lattice nodes inside straight `Unfixed` tracks, 1 / 3 / 8 mm out), then a
  whole run between two anchors or the whole net as one chain where that adds ≤ 2 mm, then
  the first pieces led to another anchor of the net where they ran to their run's end, or
  into its pad off the centre (`Phase::Ends`, `ends_near`), then whole runs again within
  the copper bound (supplies after the signals), by a search with the
  joins' shapes in its state (45° turns only, none inside a pad or via of the net, a
  jog priced as `JOG_COST` of track). Each change is kept only if the net has fewer of
  those faults and more of neither, no copper thinner (nor a larger share of it under
  its class width), connectivity kept, other nets'
  pours whole, no more vias past the budget, copper up by ≤ 50 % of the piece replaced + 2 mm
  (`clean::affordable`; none on a converter's
  switch node, told by name: `clean::switch_node`) and no
  `drc::check` kind up on the whole board (at most `MAX_JUDGED` runs). Only `Unfixed`
  copper of the net moves; log target `clean_reroute`. Supplies may branch at pads and
  vias, so of theirs only tees elsewhere (and jogs) are taken: `clean::stars` moves a
  branch, or all but the one leading there, onto a pad or via of the net near the tee by
  simple routes as wide as the copper they replace (else puts a via at the tee where it
  reaches a plane or pour of the net), and only where every two anchors stay joined by
  tracks as wide as before (`stars::carries`). The price sets of one attempt search one
  board, so they share what the board alone answers (`clean::Ground`: legal moves, via
  sites): the first is searched alone, the rest in parallel, and all are judged in order.
  `TrackInOwnPour` (own check `own_pour_tracks`, `drc::tracks_in_own_pour`): a track whose
  copper, each edge less `EDGE_SLACK` (20 µm) and without its round ends, lies wholly inside
  one zone's fill of its own net, so it adds none. Judged from exact distances on the safe
  side, not from the raster: the outline, cut-outs, board edge, `plane_void`s, drills,
  keepouts and `Board::pour_keepouts` (rule areas that forbid pours, corners a zone's
  smoothing rounds off; read by this check only), what the minimum width prunes
  (`PourTest::holds_final` with no slack), and never near the outline of a zone that fills
  first (another net's fill keeps off the track and would take its room). Over a thermal
  relief it must lie on a spoke of a pad with `MIN_RESOLVED_SPOKES` kept without it. A
  partly covered track is not one: it leads where the pour does not reach. Hatched zones, plane
  layers without a zone and zones without fill settings (`Zone::thermal` / `min_thickness`
  `None`: every DSN zone) cover nothing. `own_pour::remove_own_pour_tracks` (the
  pipeline's `OwnPour` stage, with `--optimize`, on by default, `--no-own-pour`; after
  leave pours, and again after the via budgets) takes unlocked ones off, the run's own and by default the design's
  (`OwnPour::held`, `Stage::takes_held`: the pipeline unlocks held copper for this stage
  only; `--keep-held-in-pour` keeps it; tracks the design locks always stay), where covered to their full width
  (slack 0, so no path gets narrower); pairs, match groups, length windows, meanders and arc
  chords stay. A removal never bares a track end that stays: in a pad, on a via's centre or
  on a track's centre line before means so after (`held`, `without_bared_ends`), so a run
  goes whole down to its pads, vias and tees, and one with a piece that is not covered (or
  held, or refused) stays whole rather than leave a stub in the pour. All are tried at
  once, then without the runs beside what got worse, then by halves of the runs, never
  splitting one (at most `MAX_JUDGED` whole-board DRC runs), kept only with no net in more
  islands and no DRC kind up. What stays is reported. Stages judge their changes with `drc::judge`, which is
  `drc::check` without this check: a stub into the net's own pour (a drop slid off a pour
  edge) is no reason to refuse a change, as the own-pour stage takes it off.
  `clean::clean_held` (the pipeline's `CleanHeld` stage, `--clean-held`, off by default, after
  own-pour removal; alone on a loaded board too) reshapes the existing `Unfixed` tracks of the
  nets `keeps_shape` lets it (above), net by net, those with the fewest faults first: the
  optimiser's passes over the whole net, each kept or not as one change, then fault by fault
  the changes that may take it away (`reshape::candidates`: a run or track taken off; a piece
  of a run laid again by a simple route between its ends, or to a pad, via or track within
  1.5 mm of an end; a branch moved to a pad or via, `stars::trials`), the least copper
  changed first. A change is kept only if the net has fewer faults (`net_faults`), its vias
  are untouched, no track is thinner than its thinnest was and `stars::carries` holds,
  islands are no more with pours and without, no loose end more and none held worse
  (`bared`: an end on nothing but a pour leaves its run cut), every pad a track led to still
  has one (KiCad counts it as a spoke), KiCad's `track_not_centered_on_via` count over the
  board is no higher (`off_centre`: tracks ending in a via off its centre on a layer where
  none ends at it), other nets' pours stay whole (as leave pours judges), copper grows by at
  most half the length replaced + 1 mm (not at all on a switch node), no `drc::check` kind
  ends above its count when the stage began, `TrackInOwnPour` included, and the net carries
  as much (`capacity::carries_as_much`: round the change its copper is rastered before and
  after, and between any two of the pads, vias and window edges it is fed at, and between
  sides of them where they are few, the largest flow may be less than when the pass began
  only by the raster's error: so true parallel strands stay and doubled copper counts once).
  `heal` puts tracks a trial only split back whole, so untouched copper is written back byte
  for byte. Covered tracks are taken off after each
  round, at most `ROUNDS`; a fault is tried again only when copper within 3 mm of it changed.
  Arc chords and meanders stay. Log target `clean_held` (debug: what stays; trace: why).
  `clear_pour_edges` (the pipeline's `ClearPourEdges` stage, `--clear-pour-edges`, off by
  default, after `CleanHeld`) works off `PourEdgeWrap`, those at a pour's outer edge before those
  in mid-pour (`drc::layout::at_pour_edge`, told by the message; the check counts both, as the
  board checker does). Only a ground via whose `pour_edges::Role` is `Stitching` (unlocked, in no
  pad, no track on it) is taken off, or slid within 2 mm, and only a `Drop` (a via on one stub
  from a pad) is slid as `slide_wrapped_drops` does; never one within 1.6 mm (or the class's
  stitching radius) of a via of a net `keeps_shape` names, nor the nearest to one, within 1 mm of
  a capacitor's ground pad or its nearest, within 2.5 mm of the board's edge, in a pad with
  others, or within 1 mm of a pad that can spare no thermal spoke (`tight_pads`: a pour that
  fills the room may take one, and the raster misjudges a spoke now and then). A stitch goes only where every place of its ground pours (planes aside) within half of
  `drc::widest_stitching` (λ/20) of it has another in the same piece as near; one slid 1 mm or
  less from where it first stood still serves what it served there, and no steps take one farther than
  2 mm from there. Judged in one batch, then by halves: islands, `clean::pours::Whole`,
  no pour down by over 0.2 mm², no `drc::check` kind up, fewer wraps.
  `cover_slivers` (the `CoverSlivers` stage, `--cover-slivers`, off by default, after it) works on
  the pours as the EDA tool refills them (`router_core::pieces::refilled`: `PourPieces` on a
  0.05 mm raster, zones that fill first by the copper they pour and not their outline), and first
  heeds the design's own rule areas without pours (`Board::heed_pour_areas`). A piece with a
  neck under 0.4 mm gets a plain track beside it shoved off, else an area without pours
  (`KeepoutKind::Pour`, `Board::add_pour_area`, named `NO_POUR_SLIVER_n`: cuts pours, never
  tracks or vias) over the neck, and one thin all over an area over all of it; at most
  `MAX_NECKS` per piece and `MAX_AREAS` in all, never on a reference plane, inner ground, by a
  track of a net that keeps its shape, nor over a supply's neck, nor where it would cut a
  speck off or come within 1 mm of a pad with at most one spoke to spare; kept only with fewer thin
  pieces and none more that a width 0.05 mm above would find, no island more, no pour in more
  pieces of 10 mm² or more, none losing
  more than the area covers, no `drc::check` kind up. `write_kicad` writes the areas laid since
  the file was read (`KicadContext::pour_keepouts`) as rule areas that forbid only pours.
  Both report what they leave by cause (log targets `pour_edges`, `slivers`).
  `PourEdgeAngle` (own check `pour_edge_angles`) flags outline / cut-out edges off
  0/45/90° by over 0.5°, runs of gently turning chords within an arc sagitta (flattened arcs) exempt.
  `drc::starved_thermals` (`StarvedThermal`, KiCad `starved_thermal`) counts as KiCad
  9/10's filler and DRC do (`drc::thermal_pads`): four spokes on the pad's axes
  (diagonals when round), width clamped to the pad's smaller size, none under the zone's
  `min_thickness`, tested at the pad's box plus the gap, `SPOKE_EPSILON` and half the
  minimum width; a spoke is kept when that end lies in the pour's minimum-width opening
  (`PourTest::holds`: exact distances to `plane_void`s, out of every thermal relief and
  of higher-priority other-net zones' fills less their islands, `POUR_SLACK` for KiCad's
  polygon slack) or on a facing spoke of another pad, and still crosses the relief gap
  at the minimum width; each track or via joined to the pad with one end within half the
  gap and the other on the pour (or a kept spoke) adds one; a pad with no kept spoke is
  left to connectivity, and fewer than `MIN_RESOLVED_SPOKES` (2) warns.
  On request the search prices spokes a pad cannot spare (`drc::SpokeGuard`, taken as
  `route_board` starts: every kept spoke of a pad reaching its pour through at most
  `MIN_RESOLVED_SPOKES` spokes and tracks; `RouteOptions::price_spokes`,
  `--price-spokes`, off by default: on a real board's full re-route it halved the
  starved pads but moved the negotiation enough to grow other kinds and open a
  connection): another net's move across one, or into the room its end needs, costs
  `SPOKE_FACTOR` times its length, a via there that many vias more. `simpler_route`
  (so `ExtraBends` and `straighten`) always refuses a route taking a guarded spoke, so a
  detour round one is neither flagged nor undone.
  `router_engine::relieve_starved_thermals` (`RouteOptions::thermal_relief`,
  `--thermal-relief`, off by default: on a real board's full re-route one kept reroute
  ended with an `ExtraBends` after the optimiser), at the end of `route_board`: each net (single-ended, of the
  run, no areas, pairs, groups or windows) whose `Unfixed` copper alone blocks spokes of
  a starved pad that would then reach the minimum is routed again alone with those
  spokes under temporary keepouts (the pad's net exempt), kept only with no connection
  lost, islands not up, fewer starved pads and no `drc::check` kind up (both boards as
  routed, before the optimiser, the net straightened on each) and no `Hairpin` /
  `ExtraBends` on the rerouted net (`drc::layout::net_chain_rules`).
  After the copper stages (skew rules included) the pipeline's thermals stage
  (`router_pipeline::Thermals`, on by default; `--no-relieve-thermals`, `--no-thermal-stubs`) works on the finished board:
  `router_engine::relieve_settled` routes again, per starved pad, the run's nets
  (`movable_net`) whose `Unfixed` copper alone blocks the fewest spokes it needs, with
  those spokes under temporary keepouts, then optimises them (`optimize_on` on those
  nets), kept only with every connection routed, islands not up, other nets' pours not
  cut (`pours_whole`), fewer starved pads, no `drc::check` kind up, ≤ 50 % + 2 mm more
  copper and no more vias; then `router_engine::stub_starved_thermals` gives each pad
  the run's own (`Unfixed`) copper still starves a stub of its pour's net (a held pour's
  net too: it adds, it moves nothing): a straight octilinear track at the class width
  from the pad's centre (or a via of the net in it) across the relief onto the pour,
  never along a kept spoke, clear of other nets, keepouts and the edge, touching no other
  copper of its net, judged on the pad (`thermal_pads_in` round the pad's centre) and
  taken off again near any DRC kind that grew with it; KiCad counts it as a spoke. Pads
  locked or held copper starves are the design's and get nothing.
  The optimiser's
  tidy (`optimize::tidy`, before and after the acute fix, transactional per net, pair nets
  excluded) splits tracks at same-net joins and exact crossings, drops duplicates (the
  locked copy stays), breaks loops, strips what dangles (escape stubs included) and merges
  straight pieces again. `optimize::straighten` (rule 7, after the tidy, before mitres)
  rebuilds `drc::layout::plain_chains` with more bends than their ends need by
  `drc::layout::simpler_route` (straight, one 45° bend, two: splits or a trapezoid hump;
  clearance-probed, off the edge, crossing no copper of the net, ends meeting other
  copper at 90°, 45° anywhere on a pad / via): unfixed chains of one width at least the
  class width, no partitions, net connectivity kept, other nets' pours nearby not cut
  apart (more pieces in the dejog's window by `pours::window_shape`, and more islands of their net)
  and no thermal pad nearby starved (`drc::starved_thermals_in`). `ExtraBends` is reported only where
  `simpler_route_off_pads` finds such a route (one turning inside a signal net's pad would
  trade the bend for a `StrictTee`) (the rule's "unless no legal simpler route
  exists"). `optimize::rejoin_branches` (rule 11, before the straightening) takes the
  shortest branch from a free-point or via junction to a pad off and joins that pad to
  the nearest pad of its net by a simple route (plain nets, unfixed copper, ≤ 1.5× the
  branch + 0.5 mm), kept only with connectivity unchanged, fewer branch warnings and no
  other layout warning up but jogs. Given the routing lattice (`optimize_on`; the
  pipeline's optimise stage passes it), what the simple routes leave goes to
  `branches::reroute_branches`: the branch is taken off and its pad searched on the
  lattice, on the branch's layer only (no via), to the pads of the piece the branch hung
  from (never a via or free end; the net's other copper is an `Env::avoid` clipped round
  the end pads, committed copper hard), plain nets without copper areas, ≤ 2× the branch
  + 2 mm; judged with `route_shape_rules`, `drc::layout::net_topology_rules` (per-net
  `SelfCrossing` / `DuplicateSegment` / `MidTrackTee` / `Dangling`), acute junctions and
  per-net jogs after `straighten` (never `drc::check` in the loop), kept only with
  connectivity unchanged, the net's branch warnings down, none of those up and the
  board's `FabEdgeClearance` / `AntipadWeb` counts not up. `pathfinder::cleanup_reroute` (`RouteOptions::cleanup`,
  on by default, at the end of `route_board`) routes each net without copper areas (not
  pairs or length-window nets) that has a `Hairpin`, `BranchOffPad`, `PowerBranch` or
  `ViaBudget` warning again alone on the finished board, kept only with connectivity
  kept, those warnings down (no other net's up), the board's `FabEdgeClearance` /
  `AntipadWeb` counts not up, no more vias and ≤ 10 % + 1 mm more copper; a match-group
  member (whose detour it may drop) instead only if the board, tuned on a copy, ends no
  further outside tolerance (the tuner then lays tagged meanders); it judges with
  `drc::layout::route_shape_rules` (no pours, no `ExtraBends` search) to stay cheap.
  `--drc-out FILE` writes every violation and warning (waived
  ones with their reason). Sidecar `[[waivers]]` (`rule`, `net`, `at_mm` in the source's
  axes, `radius_mm` default 0.5, `reason` required) move matching items to
  `DrcReport::waived` (`Board::waivers`, applied in `drc::check`); `--fail-on KINDS`
  makes a run exit non-zero when an unwaived item of those kinds is left (opt-in).
- `ViaBudget` is the board checker's `SIGNAL_VIA_BUDGET` (`drc::layout::via_budget`): all
  of a low-speed signal net's vias against 2 + 1 per pad past the second; supplies (by
  kind, or named / classed as rails, globbed on the whole name and its last path
  element: `*VCC*`, `*VDD*`, `*VBUS*`, `*VIN*`, `*VSYS*`, `V[0-9]*`, `+*`; classes
  `*POWER*` / `*PWR*`), pairs and delay / impedance / length nets are exempt; DRC and
  `layout_rules` report it so. The router's own judges (`route_shape_rules`,
  `net_review_rules`, `router_layout_rules`: cleanup reroute, branch rejoin / reroute,
  overlap repair) keep the older per-piece count (`link_via_budgets`: per piece of
  copper, two vias per pad-to-pad link) while negotiating and in the first cleanup. Once
  routing is settled (after the held-pour sparing and the daisy chains), `budget_reroute`
  (`RouteOptions::cleanup_via_budgets`, on by default, `--no-cleanup-via-budgets`) routes
  each plain net over the checker's budget again alone within it (`via_budget_cap`), kept
  on the cleanup reroute's terms with the checker's count (≤ 10 % + 1 mm more copper,
  plus `BUDGET_VIA_LENGTH` per via saved) and only where no other net's pour, held or
  not, is cut into more pieces (`pours_whole`, `connectivity::net_islands`) and no more
  thermal pads are starved; negotiation, the first cleanup and the sparing are untouched,
  so nothing else moves. It runs twice: first keeping only routes within the budget,
  then any with fewer vias (and no more `Hairpin` / `BranchOffPad` / `PowerBranch` on
  the net: the second round never trades the `ViaBudget` warning for one); both also refuse a route that leaves more pour warnings
  near its changed copper (`more_pour_warnings`: `PourSliver`, and `PourEdgeWrap` only at
  its own vias, a wrap round a ground via being the via's) or more `Jogs` / `ExtraBends` on it or
  on the plain nets beside its changed copper once the optimiser's shape passes ran on
  them (`more_bends`; in the first round one more, the `ViaBudget` warning it removes
  traded for it). Its search within the budget gets `CAPPED_BUDGET_SCALE` times
  the expansions (counting vias multiplies the states). `budget_ripup`
  (`RouteOptions::budget_ripup`, opt-in `--budget-ripup`) then routes a net still over
  budget within it on a board without the other plain nets' router copper and the few
  (≤ `RIPUP_MAX_BLOCKERS`) it clashes with again round it, transactionally
  (`RipupJudge`). What is left is worked off on the finished board by
  `router_engine::keep_via_budgets` (the pipeline's `ViaBudgets` stage, with `--optimize`,
  on by default, `--no-keep-via-budgets`; the last to lay copper): each plain signal net of
  the run still over it is searched as one chain of its islands by the clean search with no
  more vias than its budget, led by what each lattice node still costs to the goal with the
  vias it has left (`clean::budget::Rest`, worked out per net past committed copper; a net
  that cannot do with so few is left at once). A way is kept only if the net is no longer
  over (or less), nothing is less connected, thinner or off a via's centre, copper is up by
  ≤ 50 % + 2 mm plus `BUDGET_VIA_LENGTH` per via saved, every other net's pour stays whole as
  `leave_pours` judges it (`Whole`, `Thin`, islands), its traces that hurt a supply pour
  (`TraceInPour`, counted once per net and zone) run no further there (over 1 mm and 10 %)
  nor squeeze it more (`pours::hurts_more`; no later stage takes them out), no thermal pad
  is left on one spoke into a piece nothing else of its net joins (`PourPieces::cut_off`,
  KiCad's "connected to isolated island", which `StarvedThermal` misses where a track joins
  the pad) and no DRC kind is up (`drc::judge`);
  where a refusal shows is priced and the net searched again. Neighbours are only
  straightened, by routes that do not turn inside a pad (`optimize::straighten_off_pads`);
  a thermal pad a change starves gets the thermals stage's stub, if it ends on copper the
  refilled pour keeps (unless `--no-thermal-stubs`). With `--budget-ripup` a last round also moves the plain nets in the
  way, each within the vias it had, judged as one change. Outcomes of all are logged at
  target `via_budget`. The search also honours the budget while negotiating on
  request (`RouteOptions::via_budgets`, `--via-budgets`, off by default): each
  single-ended connection gets the net's budget less its board vias and its other
  connections' vias (`Env::via_budget`); a path over it is searched again with vias
  `BUDGET_VIA_SCALE` dearer and moves over other nets' pours dearer by the same scale
  (`Preferences::budget_pours`), kept if it has fewer vias and runs no further over other
  nets' pours (`over_pours`, one sample of slack); the cleanup reroute then picks and
  judges nets by the checker's count, searches one still over it again within it, and
  keeps pours whole as `budget_reroute` does. Never a hard limit, so no connection is
  lost to it; held-pour sparing runs without it. Negotiation stays opt-in: on a real
  board it still moved pairs' neighbours, supply pours and the optimiser's work enough
  to leave a connection open.
- The optimiser leaves no acute junction (`drc::acute_angles`, DRC warnings) it can
  reshape: corners of two movable tracks with nothing else at the point, and T-joins or
  locked-leg corners whose stub is movable; diff-pair nets are never reshaped. Coupled
  pairs clean their own joins instead, once on the settled routes before commit and phase
  matching (`pair::clean_route` → `astar::clean_joins`; then `pair::balance_route`: at an
  end where one leg's breakout hops a layer and the other's does not, the other leaves
  through a layer change of its own beside the partner's vias, kept only with equal
  counts, no acute corner, the via / stub / hole limits, clear of other copper, its
  delay within `BALANCE_SLACK_PS` of the partner's breakout and no more plane voids
  crowded than the partner's hop; `clean_joins`: vias that change no layer dropped,
  self-crossing loops cut (again after the folds), off-grid links (a pair via's fan
  joined straight to a ribbon turning at once) replaced by the corner of their
  neighbours' lines, doubled-back segments folded (across width steps, the longer
  piece's width kept), U-turns (an axis run back beside itself within four widths, no
  via in it) replaced by one 45° step across, ribbon vertices sliding to it, acute corners cut by a chord or an octilinear shortcut, square corners off the ribbon chamfered by a chord, a run curling into a via
  (`drc::layout::hairpins`, DRC's measure) cut short into it along one of its own
  segments with a 45° turn (`shortcut_curls`; not on `pair_delay_detours` pairs), the
  partner kept at the pair clearance; directions are judged within DRC's 0.5° since
  offset ribbon diagonals are a snap step off exact). It only runs on settled routes:
  changing leg copper during the search (e.g. in `join_fan`) moves negotiation and can
  cost connections. Ribbon vertices are never removed and a shortened ribbon segment
  moves its vertex in `PairRoute::legs`, which phase matching finds tracks by.
  Last (`pair_anchors::clear_finished`, after the balance, still before commit) the legs'
  turns inside the pads and vias they end on (a pair via's fan is shorter than the via's
  radius; legs converge inside a row of long pads) are slid out along the leg: straight
  out of the centre past the copper, then the same 45° step onto the old line, so no
  strict tee is left there. Per anchor kept only if that anchor's tee is gone, the pair
  clearance and everything else's kept (every other route's as it is by then, cleaned,
  balanced and slid: the soft index still has them as negotiated), never at less than the
  width due there, and no other layout warning of the net up; per
  pair kept only if the pair, phase matched on a copy of the board with every other
  route, ends no further past its uncoupled limit, skew tolerance and length windows'
  ceilings and with no more
  breakout warnings than the untouched route (all slides, then those within the
  limit, then with room kept back for the bumps, then those that cost nothing). A slide
  splits the ribbon only exactly on its own line: KiCad counts only exactly parallel
  legs as coupled.
- Return planes come from `Stackup::return_planes` (a layer's `reference_plane`, else the
  nearest planes on each side); a via joining layers that share one keeps its return path
  and gets no stitching via (`stitch`). `--stitch-radius-mm` gives return-sensitive
  classes (pairs, impedance targets) that declare no radius one; `--stitch-all` stitches
  every layer change (alone, within 1 mm).
- Every inferred pair is in `RouteReport::pairs`: a branched pair whose nets have equal
  connection counts (≤ `MAX_PAIR_SEGMENTS`), each P segment beside an N one, is routed as
  one coupled job per segment (phase matched once, on its last); others are routed
  single-ended and listed `coupled: false` with the reason. Unequal leg via counts warn.
  A pair's uncoupled length is also measured as KiCad does (`drc::uncoupled_length`:
  `max(P, N)` length minus, from P's side, the clipped length of every parallel N segment
  on its layer (parallel to KiCad's 1.2e-4 rad: a short 45° leg a snap step off is uncoupled) whose
  gap is within the pair's declared `diff_pair_gap` min / max
  (`NetClass::pair_gap_limits`) with nothing between at the stretch's start (as KiCad
  probes; copper that only touches is not between); reported per pair
  on the finished board, `uncoupled_total_mm`, and DRC warning `PairUncoupled` above twice
  the per-end limit).
  Each pair end's breakouts (pad, or the end of the locked escape, to the nearest point
  coupled at the declared gap limits or, undeclared, within a width of
  `NetClass::pair_gap`; tagged phase bumps' added length left out) are judged by
  `drc::pair_breakout_lengths` (`PairBreakoutLength`: over the 45° convergence + pad exit
  + via drops + `BREAKOUT_SLACK`, capped by `max_uncoupled_length`, or legs splayed wider
  than the pads) and `drc::pair_breakout_asymmetry` (`PairBreakoutAsymmetry`: via count,
  layer order, or length beyond what the pads force); inferred definitions, report only.
- A custom pad's shape is its anchor plus filled primitives; stroked primitives (rings,
  lines, arcs, unfilled shapes) become keepouts only the pad's net may cross.
- Board-edge tests use `Board::edge_ok` (exact, indexed outline). Caches that live across
  negotiation passes may only remember outcomes congestion cannot change (e.g. a search
  that ran out of states, never one that ran out of budget), so speed-ups keep results
  identical; check with `bench` that every board's numbers are unchanged.
- The optimiser's judges re-pour only what changed, with results identical to pouring
  afresh: `optimize_on`, the router's settled-board passes (cleanup, daisy-chain and
  via budget reroutes) and the skew-rules, thermals and clean-joins stages run inside
  `router_core::memo::with_memo` (a zone's pour, its pour warnings and its thermal pads are
  reused while everything they read compares equal in full: tracks and vias by id and
  value, no hashes; pads, nets, padstacks, keepouts and zones by the identity of their
  copy-on-write arenas, `board::Design`; rules are not compared, so a stage inside it must
  not change them, and temporary keepouts are taken off with `Board::restore_keepouts`,
  which gives the copy its board's arena back). A pour that is not remembered is made from
  the most alike remembered one of the zone, poured again only round the copper that
  differs (`fill::Poured::patched`). The memo is the calling thread's: `drc::check` takes
  it along to its parallel checks (`memo::handle`, `Handle::enter`; without one its checks
  share one for the run), and any other work handed to threads must do the same to use it
  (`memo::join` judges two boards at once). So a whole-board `drc::check` of a copy that
  differs in one net costs a fraction of a fresh one and gives the same report (a random
  edit test compares them); `pours::PourCache` (trim of anchor stubs) keeps each zone's
  raster for the board as it stands and re-pours a candidate only round the copper it
  changes (`FillMask::patched`: the changed items' voids' cells, against every item near
  them), as `dejog` does for its windows; judges that only count use `pours_count` /
  `Fill::sliver_parts`. Per-candidate board clones stay: undoing by re-adding removed
  copper gives it new ids, which changes iteration order and so the output.
  Clones are cheap instead: the arenas and each layer's index tree are copy-on-write
  (`router_core::shared::Shared`), so only what a clone changes is copied.
- The searches of one connection (`astar::route_search`: plain, dearer vias, within the
  via limit) share what the space itself answers (`astar::Space`: nodes, overlaps, via
  sites; only what neither the via count nor the via price changes). Expansion order,
  the expansion count the budget is checked against (superseded queue entries included)
  and the order costs are summed in are part of the output: a faster search keeps them.
- Vias the fanout or router drill into a soldered SMD pad are specified filled and capped
  (`drc::seal_vias_in_pads`); DRC `OpenViaInPad` flags any other open via in a pasted pad.
  Non-functional inner via pads are removed only on request (`router_core::nfp`,
  `--remove-unused-pads`): the copper left there is the drill circle (`Via::pads_removed`).
- The tuner fills free room with variable-height (skyline) bumps first, uniform accordions
  (with shove) only as a fallback; members are tuned largest need first, and a member left
  short by under half the lowest bump's gain is not bumped (it would overshoot more).

### Fixtures
- `tests/fixtures/bga_ddr_fixture.dsn` — hand-written KiCad-style DSN (240-ball BGA + partial
  DDR4 DRAM); loads strictly and is DRC-clean. See `tests/fixtures/README.md`.
- `tests/fixtures/constraints.toml` — sidecar high-speed constraints for the DDR fixture.
- `tests/fixtures/bga_ddr_fixture_sample.ses` — FreeRouting-style session routing DQ0/DQ1.
- `tests/fixtures/quirks/*.dsn` — negative fixtures (netlist short, misplaced ball, sparse BGA)
  preserving the original fixture's defects.
- `router_core::fixtures::bga_ddr_board()` — synthetic 16×16 0.8 mm BGA + DDR4 DRAM + headers,
  built in code (deterministic) for Milestone 1/3/4 testing.
- `tests/fixtures/kicad/mini.kicad_pcb` (+ `mini_v9`, `.kicad_pro`) — hand-written KiCad 10 /
  KiCad 9 board covering rotations, every pad kind, holes, zones, rule areas, arcs, vias,
  jumper pad groups and net classes.
- `docs/architecture.md` — layering, generality concepts, real-board scorecard, known gaps.
- `docs/handover.md` — working setup (gate, detached bench, baseline policy), standing
  decisions, layout-review rule status, open field-test issues and ranked next steps.
- `docs/reference-coverage.md` — layout rules from the PCB references (cited) and how far each is
  covered; update a row when a rule lands.
- `docs/algorithms.md` — solver blueprints (MCMF escape, coupled diff-pair A*, delay model,
  push-and-shove, serpentine tuner, delay-aware detours).
