# Open-issue research and recommendations (2026-12-15)

Analysis of open issues #2 and #4–#12, with web research. Each section gives what the code does
today, what industry practice and the references say (cited), the recommended option, an
implementation sketch, and the test / bench plan. Every routing change is checked with `bench`
against `bench/baseline.json` before the baseline is refreshed.

## Summary

| # | Topic | Recommendation | Size | Bench impact |
|---|---|---|---|---|
| 8 | Via current rating | **Option 2**, done with a published IPC-2152 universal-chart fit (not an ad-hoc factor); keep IPC-2221 inner as a selectable model | S | via counts on `current_a` boards only (none in bench) |
| 11 | IPC-2152 corrections | **Unblocked.** Opt-in `current_model = "ipc2152"` with plane, board and copper modifiers, plus a per-class `current_derating` (option 2) under both models; IPC-2221 stays the default | M | none under default |
| 12 | Acute joins on pair copper | **Option 1**: clean joins in the pair router before phase matching | S | `AcuteAngle` falls; skew unchanged |
| 9 | Equal pair via counts | **Hybrid**: symmetric "split end" layer change at crossed ends first, opt-in dummy via as a fallback; polarity swap only as a future SerDes-only flag | M | `PairViaCount` 1 → 0 |
| 7 | Pair delay without meanders | **Option 1 + guard from option 2**: pair delay detours in `elongate`, target capped at what the reference pair can reach; then lift the gate one preference at a time | L | ADDR_CMD `outside_ps` must not grow |
| 4 | Padstack antipads | **Hybrid**: keep the clearance-around-copper model (KiCad's own model) and add an optional per-layer override from KiCad padstacks / sidecar, in one shared `plane_void` rule | M | only boards that declare clearances |
| 5 | Split-ground bridge | **Option 2 now** (sidecar bridge, priced plus a DRC check), auto-derived suggestion later behind a flag | S → M | none (no bench board has partitions) |
| 6 | Decoupling on pour-only boards | **Option 1** as a transactional pre-stage: one drop via per capacitor pad into the opposite pour | M | `SharedDecouplingVia` 2 → 0 on bench_display |
| 10 | Teardrops | **Option 1**: the syntax is now verified, and KiCad regenerates teardrops on every zone refill | S (vias) / needs #2 (pads) | none |
| 2 | KiCad project parser | Largely **stale**: phase 2 is done and phase 3 half done. Grow the existing span tree into a CST, re-scope the issue, soften "byte-for-byte" | L | none |

Suggested order: #8 → #12 → #9 → #10 (vias) → #5 → #11 → #4 → #6 → #7 → #2 (continuing).
Small and local changes come first. #12 and #9 come before #7 because they change the
reference pairs' delays and skews. #4 lands before #6 because both move plane voids and vias.

**Status (2026-12-16).**
- **#8 done:** vias are rated from the IPC-2152 universal-chart fit; `[board]
  via_current_model = "ipc2221_inner"` keeps the old rating.
- **#12 done for pair nets:** `pair::clean_route` cleans each coupled route once before
  commit. Running it inside negotiation changed how congested boards settled, so it runs
  only on settled routes. Bench: `AcuteAngle` drops on synthetic-bga, dsn-fixture and
  three kvm variants; skews hold. The single-ended T-joins that remain are routes running
  back over their own escape past its bend (a separate issue).
- **#10 done for vias:** written vias carry the class's teardrop intent; old teardrop zones
  are dropped; `legacy_teardrops yes` warns. Pads wait for #2.
- **#5 done (option 2):** sidecar `[[bridges]]`, priced crossings off them, DRC
  `BridgeCrossing`. The auto-bridge suggestion is still open.
- **#9 partly done:** a post-settlement step (`pair::balance_route`) gives the leg
  without a hop a layer change of its own at a crossed end, when it fits without
  crowding plane voids more than the partner's hop or adding skew phase matching
  cannot absorb: kvm-bridge 3 → 2 PairViaCount. Where every candidate crowds the BGA's
  voids (synthetic DQS0) the warning stays; a mirrored split end remains open.
- **#6 done:** capacitors over a pour of their net on the other side drop to it by
  their own vias (a pour node in planning, transactional); caliper slider shared vias
  3 → 1, off-the-end drops 6 → 4; bench_display falls back (its drops left a net open).
- **#4 done:** zone clearances, a sidecar padstack antipad and KiCad 9 per-layer
  padstack clearances, shared by fill, antipad DRC and the router's crowding price
  (`Board::plane_void`).
- **#7 step 3 tried:** lifting the fab-edge gate alone hurt the kvm-hop boards (length
  windows, a coupled pair); it stays gated until pair delay detours land.
- **#7 antipad gate re-tested** after #4, #6 and #9: web warnings fall (synthetic-bga
  162 → 118, kvm+planes 489 → 324), but synthetic ADDR_CMD again goes 1 → 39 ps outside
  and kvm+planes loses 3 connections and a coupled pair. With the price on, the address
  lines lengthen round antipads, the group target rises 184 → 193 ps, and the CLK pair
  ends at 140 ps: the tuner cannot add the last 53 ps. The CLK pair is what a pair
  detour has to fix (about 94 ps, some 14 mm, before tuning).
- **#7 pair detours, first attempt (not landed):** after the single-ended detours, each
  short coupled pair is searched again with a wall across the middle of its ribbon
  (shapes no track may cross), the board renegotiating around the frozen detour
  (transactional). Findings:
  - Unbounded, the ribbon takes whole other corridors, so its delay jumps (DQS0:
    109 → 125 ps around a 117–122 ps window; CLK: 650 ps for 180).
  - A partial detour is worse than none: it takes the room the tuner would have
    meandered in (byte lane 0 spread 1.6 → 14 ps). Only detours landing in the
    window can be kept.
  - Kept to a corridor (old route widened by three lattice pitches plus a bump box)
    with the wall reaching into the box, the short pair (DQS0) gets clean in-window
    candidates. With the gate lifted one is kept, but the group spreads end the same.
  - The CLK pair's candidates stay at 110–125 ps whatever the wall height. Either it
    gets past the wall cheaply, or the DDR area has no room for a 7 mm bump. It probably
    needs several bumps along the ribbon, or a ribbon search through waypoints (a stage
    index in the search state).
  - A U-turn round the wall's tip can bring the legs too close: candidates need the
    whole-pair leg check (`Env::strict_legs`).
- **#7 pair detours, waypoint ribbon search (not landed):** the ribbon search takes
  waypoints as a stage in its state (it passes each within two pitches; goals count once
  all are passed; the cost-to-go runs through the rest). With none the search is
  unchanged (bench identical). A detour is one to three square bumps beside the old centre
  line (feet and corners as waypoints; corners alone are cut diagonally and add only
  about 0.4 h a side). Findings on the synthetic board:
  - Searched at the settled present factor, every bump search floods (other DDR nets fill
    the room beside the ribbon). At the first pass's factor, scaled like single-ended
    members (`tolerance / shortfall`), delays come out smooth and many candidates land in
    the window (CLK: about ten between 171 and 182 ps).
  - The candidates cross 18–50 pieces of other copper; renegotiating round the frozen
    detour converges. But crossed nets go round the bump, and when they are other
    groups' members they raise those groups' targets (ADDR_CMD 184 → 217 ps, byte
    lane 0 122 → 218 ps). Re-routed single-ended members also lose their own delay
    detours, so total shortfall is the wrong measure. What works as acceptance: the
    pair's shortfall drops, no group target rises by more than a tenth of its
    tolerance, and no other group falls further short by more than its tolerance.
  - With the antipad gate lifted, one CLK detour converges with targets steady:
    ADDR_CMD lands inside tolerance (57 → 13.8 ps spread, outside 39 → 18 ps) but
    byte lane 1 goes 3.0 → 23.6 ps (its members were re-routed). The other-group
    guard rejects that detour. With other groups' copper kept as obstacles in the
    search, no CLK candidate lands in the window with breakouts inside the class's
    uncoupled limit. On this board the CLK bump fits only by moving byte lane 1.
  - Saved outside the repo as a patch; it adds about 13 s per synthetic run for no bench
    change, so it is not merged. Next options: tune displaced members as part of the
    acceptance, or let the CLK bump take another layer through pair vias.
- **#7 pair detours landed (judged after tuning):** a detour is kept only if the board,
  committed on a copy and tuned, ends less far outside tolerance than before (the
  measure `bench` reports), and only pairs the tuner leaves outside tolerance are tried
  (synthetic run time +1.6 s). Every bench board is unchanged with the antipad gate on.
  With the gate lifted, synthetic-bga goes from 39 to 18 ps outside (the CLK detour is
  kept; ADDR_CMD 57 → 13.8 ps spread, byte lane 1 3.0 → 23.6 ps). The gate stays until
  the kvm+planes connection loss under the price is understood.
- **#7 closed as opt-in:** `[board] antipad_price = true | false` overrides the gate per
  board (unset: today's behaviour), so plane integrity can win where the user wants it.
- **#7 kvm+planes loss understood:** with the price on, single-ended nets avoid vias
  (258 → 211) and crowd the bridge's channels; the H1_D1 pair and H1_SDA run out of
  retries. The second chance (now run without the price) recovers both, but another
  pair loses its coupling (9 → 8), so it is rolled back; allowing it would still leave
  the board a coupled pair short of the gated run. The gate stays. Found on the way:
  the transactional stages counted a given-up pair as coupled, so a second chance that
  brought one back single-ended looked like losing a pair (fixed; bench unchanged).
- **#11 done (opt-in):** `[board] current_model = "ipc2152"` with the copper, board,
  plane and substrate modifiers; per-class `current_derating`; IPC-2221 stays the
  default. Olson's example lands at about 232 mil² (within 4 % of 224).
- **Writer bug and reader gap below: fixed** (`buried` vias for KiCad 10 files).

Found along the way:

- **Writer bug.** `write_kicad` (`kicad.rs` ~1586) writes `via blind` for every via that is
  neither through nor micro. KiCad 10 (format 20250926) has a separate `buried` keyword.
- **Reader gap.** The reader recognises only `micro` and `blind`, not `buried`.
- **Stale docs.** `docs/architecture.md` gap 7 says area conditions are not read; they are
  (`kicad_dru.rs`, `intersectsArea`).

---

## #8 Via current rating

**Today.** `current::via_current` rates the barrel π·t·(d+t) with IPC-2221's inner constant
(k = 0.024). This gives about 0.55× the IPC-2152 value at every temperature rise. For a 13 mil
via with 25 µm plating at a 40 °C rise, we give 1.87 A; the references give ~3–3.2 A.

**Findings.**
- **IPC-2152's via rule** is that a via should have at least the cross-section of the
  conductor it carries. Brooks & Adam call this "extremely conservative"
  ([PCD&F](https://pcdandf.com/pcdesign/index.php/editorial/menu-features/10338-thermal-management-1510)).
- **Vias run cooler than an equal-area trace.** In Brooks & Adam's simulations and
  measurements, the via's temperature follows the traces attached to it. A short barrel in
  FR-4 is heat-sunk by those traces
  ([SI Journal, "Vias are cooler than we think"](https://signalintegrityjournal.com/articles/1459-vias-are-cooler-than-we-think);
  [Altium summary](https://resources.altium.com/p/pcb-current-carrying-capacity-how-hot-too-hot)).
- **A published, checkable fit to the IPC-2152 charts exists.** G. Hunter's calculator page
  is CC BY 4.0, and its coefficients are in the page's JS
  ([mbedded.ninja](https://blog.mbedded.ninja/pcb-design/how-to-calculate-maximum-track-current/)).
  The universal chart (Fig 5-2) is fitted as:
  `A_mil² = (I / (0.089710902134·ΔT^0.39379253898))^(1 / (0.50382053698·ΔT^0.038495772461))`,
  valid for I ≤ 26 A and ΔT 1–100 °C.
- **Checked against the 13 mil via.** For 13 mil / 25 µm / 40 °C this fit gives 3.42 A.

**Recommendation: option 2, using the fit.**
- Add `ipc2152_universal_current(area_mil2, rise)` and its inverse to `current.rs`.
- `via_current` uses it with **no modifiers**:
  - the copper modifier (~0.9 at 1 oz) and the board-thickness modifier (~1.09 at 1.6 mm)
    roughly cancel;
  - the barrel is heat-sunk, so the free-air chart is an upper bound on its temperature.
- Outside the chart's range, fall back to IPC-2221 inner.
- Sidecar `[board] via_current_model = "ipc2152" | "ipc2221_inner"`, default `ipc2152`.
- Keep `via_plating_nm` as the conservative lever: IPC-6012 class 2 asks for a 20 µm
  average plating.
- Don't adopt the equal-area rule: it would add vias.

**Tests.**
- Replace `ipc2221_against_ipc2152_reference_points` with a 13 mil / 25 µm / 40 °C via
  within 0.9–1.2× of 3.2 A.
- A 0.3 mm via with 25 µm plating at 10 °C gives 1.68 ± 0.05 A.
- The legacy model still gives 0.95 A.
- Re-derive the via counts in the DRC and `tests/route.rs` current tests.

## #11 IPC-2152 corrections for trace sizing

**The issue is unblocked.** The same fit publishes the modifiers (units: mil, mil², A, °C):

| Modifier | Fit | Valid range |
|---|---|---|
| Board thickness | `24.929779905·t^−0.75501997929` | 0.72–2.36 mm |
| Plane | `0.0031298662911·d + 0.40450883823` | 0.144–2.4 mm |
| Thermal conductivity | `−1.4210148167·(κ/1.73) + 1.1958174134` | κ 0.18–0.34 W/m·K |
| Copper weight | a 6×4 polynomial table (in the JS) | 0.5–3 oz |

Checked against Jack Olson's worked example, read off the charts in
[IPC-2152 how-to](https://frontdoor.biz/PCBportal/HowTo2152.pdf) (10 A, 20 °C, 1 oz, plane at
20 mil, 62 mil board):

| Quantity | Fit | Olson |
|---|---|---|
| Universal area | 518 mil² | 520 |
| Copper modifier | 0.843 | 0.84 |
| Plane modifier | 0.467 | 0.47 |
| Board modifier | 1.105 | 1.08 |

Olson's caveats:
- The plane credit needs a solid plane of at least 3×3 in under the trace.
- The universal chart applies to boards larger than 3×3 in.
- Derate a little (he uses 1.05).
- IPC-2152's "conservative chart" is the old IPC-2221 internal chart.

**Recommendation: hybrid of options 1 and 2, opt-in.**
- **Default stays IPC-2221.** Silently narrowing a safety rule is the wrong default, and it
  keeps the baselines stable.
- **`[board] current_model = "ipc2152"`** sizes widths with
  `A = A_unadj · m_cu · m_board · m_plane · m_κ · derate`, in `layer_width_for_current`.
  - The plane distance is |`layer_z(l)` − `layer_z(p)`| to the nearest whole-board plane from
    `Stackup::return_planes`.
- **Clamp every input toward the conservative side:**
  - plane farther than 2.4 mm → no plane credit;
  - board thinner than 0.72 mm, or ΔT outside the chart → IPC-2221;
  - board outline smaller than 76×76 mm → the conservative chart on every layer.
- **New sidecar keys:**
  - `[board] substrate_k_w_mk` (default 0.20);
  - per-class `current_derating` (≥ 1, an area multiplier). It applies under both models, so
    option 2 is available even with IPC-2221.
- **Reporting.** Report the model and modifiers used.
- **Attribution.** Credit the CC BY source in the module doc.

**Tests.**
- Olson's example: final area 224 ± 10 mil².
- The calculator's default: 1 A, 40 °C, 35 µm, 1.6 mm board, plane at 1.6 mm → 0.0588 mm.
- Each conservative clamp.
- `bench` unchanged under the default model.

**Risks.**
- Digitisation error of 2–5%.
- The 5th-order polynomials are unsafe outside their ranges, which the clamps handle.
- The plane credit over split planes is non-conservative. Later, disable it where
  `ReferenceMap` shows gaps.

## #12 Acute corners and stubs at pair breakout joins

**Today.** `pair::finish` joins breakout, leg and breakout, then runs `astar::chamfer` per leg.
No step removes spikes or stubs. `optimize::fix_acute` skips pair nets. Synthetic-bga's
baseline has 8 `AcuteAngle` warnings.

**Findings.**
- Acid traps are a manufacturing defect to scan for after routing
  ([Autodesk](https://www.autodesk.com/products/fusion-360/blog/top-10-manufacturing-mistakes/)).
- KiCad's PNS router cleans pair geometry inside its pair code, not in the generic optimiser:
  `OPTIMIZER::Optimize(DIFF_PAIR*)` → `mergeDpSegments`, `coupledBypass`, `DP_PAD_EXITS`
  ([KiCad doxygen](https://docs.kicad.org/doxygen/classPNS_1_1OPTIMIZER.html)).
  This is precedent for option 1.

**Recommendation: option 1.**
- Add `astar::clean_joins`, called in `pair::finish` per leg right after `chamfer`, before
  `finish_pair` and phase matching. Phase matching then sees the final geometry, and pair
  nets stay out of the single-ended optimiser.
- Rules:
  - trim 0° reversals back to the turn point;
  - fold 90° stubs shorter than about 4 × snap into the exact octilinear intersection of
    their neighbours, skipping any fold whose intersection is off the snap grid;
  - fold breakout/leg T-joins into one obtuse corner.
- Re-probe each changed segment with `clearance_conflicts` / `edge_ok`, with the partner kept
  at the pair clearance.
- Keep `legs` in sync so `phase_match` still finds its tracks.

**Tests.**
- Spike, stub and T fixtures: no acute rays, still connected.
- Bench: `AcuteAngle` on pair nets → ~0, `worst_skew_ps` unchanged (~0.09 ps).

## #9 Equal via counts on both legs of a pair

**Today.** Crossed ribbon ends are priced (`CROSSOVER_PENALTY`). Breakouts treat the partner's
copper as hard, so one leg hops a layer. `pair_via_legs` rejects side swaps. Synthetic-bga
DQS0 ends up with 4 vias on one leg against 2 on the other. `docs/architecture.md` already
plans to "uncross ends with a pair via on both legs".

**Findings.**
- **Equal counts.** TI asks for the same via count on each member of a pair, placed
  symmetrically ([SPRAAR7J](https://ti.com/document-viewer/lit/html/SPRAAR7J/GUID-5ABE5D06-4B58-4920-BDB1-DCEEA59BF3FC)).
- **Asymmetry costs.** Via and stub asymmetry drives differential-to-common-mode conversion
  ([IEEE EMC design tip](https://ewh.ieee.org/soc/emcs/acstrial/newsletters/winter11/DesignTips.html)).
- **Polarity swap is protocol-dependent.**
  - PCIe tolerates P/N inversion
    ([Teledyne LeCroy](https://teledynelecroy.com/doc/understanding-lane-reversal-and-polarity)).
  - DDR4 DQS and CK cannot be swapped
    ([Intel EMIF](https://intel.com/content/www/us/en/docs/programmable/817467/current/ddr4-address-and-command-and-clk-lane.html),
    [AMD PG313](https://docs.amd.com/r/en-US/pg313-network-on-chip/DDR4-Pin-Rules)).
  - So option 2 cannot fix the bench's case.
- **Crossing a pair.** The common practice is a layer change on both legs
  ([US6930888](https://patents.google.com/patent/US6930888)).
- **Dummy vias.** No source endorses a dummy via, which changes no layer and adds a
  capacitive stub.

**Recommendation: hybrid.**
- **(a) Split end.** At a crossed end, both breakouts change layer once, onto different
  layers, with mirrored vias at the ribbon end. This is a new `BreakoutCtx::route` mode.
  Accept it only if:
  - the via counts are equal;
  - `max_via_stub`, `max_vias` and `Path::hole_clash` pass.

  Phase matching then absorbs the small barrel-delay difference.
- **(b) Dummy via, fallback only.** Opt-in per class, only where `max_via_stub` holds and
  skew does not grow. It is marked so via clean-up and NFP removal keep it.
- **(c) Polarity swap.** Only as a future sidecar flag (`polarity_invertible`) for SerDes
  classes.
- **Keep the DRC warning** for whatever remains.

**Tests.**
- A crossed-ends unit test: equal leg vias, skew within tolerance.
- Bench: `PairViaCount` 1 → 0, skew and `outside_ps` no worse.

## #7 Pair delay without meanders (lift the antipad / fab-edge gate)

**Today.** `Env::new` (`astar.rs:371`) sets `quiet = no match groups && no length windows`.
When `quiet` is false, `fab_edge` and the antipad planes are zeroed.

Both `elongate::shortfalls` and the tuner take the group target as the maximum over all
units. `elongate` lengthens single-ended members only, so a single-ended member can set a
target the CLK pair can reach only with tuner bumps.

**Findings.**
- Match tools bring members up to the longest
  ([Altium matched lengths](https://altium.com/documentation/altium-designer/pcb-high-speed-rule-matched-lengths?version=18)).
- DDR4 address/command is matched to CK at each SDRAM
  ([TI SPRACU1A](https://www.ti.com/document-viewer/lit/html/SPRACU1A/GUID-4A1A5AE7-CD6B-4BD0-B53A-0E7502E1CFC8)).
- Experienced practice: shorten the longest first, then set the clock to suit
  ([PCD&F, Burkhert](https://pcdandf.com/pcdesign/index.php/current-issue/241-designer-s-notebook/16441-length-matching-routing-for-pcb-busses)).
- Allegro's auto delay tune needs pairs phased first
  ([Cadence forum](https://community.cadence.com/cadence_technology_forums/pcb-design/f/pcb-design/26141/auto-interactive-delay-tune-not-working-in-allegro-16-6-007)).

**Recommendation: option 1 plus a reachability guard from option 2.**
1. **Pair detours.** `shortfalls` emits pair units. A new `plan_pair` / `try_shape_pair` runs
   the ribbon search through the same bump waypoints on the ribbon centre line.
   - Score each candidate by exact `net_delays` of both legs: aim at `target − tol/2`, with a
     ceiling of `target − tol/10`.
   - Breakouts are reused and copper stays pre-chamfered.
   - Give it a budget like `RECOUPLE_RIBBON_SCALE`.
2. **Guard.** Cap the target at the reference pair's reachable delay: its current delay plus
   `length_room`. Members over the cap go to the existing length repair. This is
   transactional, with no lost connections or coupled pairs.
3. **Lift the gate in stages.** Turn on `fab_edge` first (a pure preference), then
   `antipad_crowding`. Keep each only if no group's `outside_ps` grows on synthetic-bga and
   the KVM boards.

**Tests.**
- A CLK pair below target reaches `target − tol/2` with skew no worse.
- Full bench.

## #4 Padstack antipads

**Today.**
- `Padstack` has no clearance field.
- `fill`, `drc::antipad_sizes` / `antipad_webs` and `Env::antipad_crowding` all grow the
  item's copper by `required_clearance`.
- The KiCad reader ignores a pad's `(clearance …)`, per-layer padstack entries and the
  zone's `(connect_pads (clearance …))`.

**Findings.**
- **Sizing.** Typical antipad sizing is the finished hole + 20 mil, or the pad + 12 mil
  ([Proto Express](https://www.protoexpress.com/kb/what-are-antipads/)).
- **Signal integrity.** For SI, antipad size is tuned with a field solver for via impedance
  ([TI SPRAAR7J](https://www.ti.com/document-viewer/lit/html/SPRAAR7J/GUID-543AB84E-EDC1-485E-97D9-30AF8CA010B8),
  [Intel AN 766](https://intel.com/content/www/us/en/docs/programmable/683132/current/the-impact-of-via-height-and-via-anti.html)).
- **Swiss cheese.** Merged antipads cut return paths
  ([Altium](https://resources.altium.com/p/how-antipads-affect-signal-integrity-your-multilayer-pcb)).
- **KiCad has no separate antipad.** A plane void is the zone clearance around copper.
  - Pads may carry `(padstack (mode front_inner_back|custom) (layer "In1.Cu" … (clearance X)
    (zone_connect N)))`.
  - Via padstacks carry only per-layer `(size)`
    ([KiCad writer](https://gitlab.com/kicad/code/kicad/-/raw/master/pcbnew/pcb_io/kicad_sexpr/pcb_io_kicad_sexpr.cpp)).
  - When clearances compete, the largest wins.
- **Other tools.** Allegro has a real per-layer antipad for negative planes. Altium uses a
  Power Plane Clearance rule
  ([Altium docs](https://www.altium.com/documentation/altium-designer/pcb/design-rule-types/plane)).

**Recommendation: hybrid.**
- **Keep the current model.** It is KiCad's own.
- **Add an override.** Add optional `Padstack::plane_clearance: Vec<(LayerId, Coord)>`, filled
  from:
  - KiCad per-layer and pad-level `(clearance)`;
  - zone `(connect_pads (clearance …))` into `Zone`;
  - sidecar `[padstacks.<name>] antipad_nm` for DSN / Allegro designs.
- **One rule.** Add `Board::plane_void(item, area)` = max(class / zone clearance, declared
  antipad), matching KiCad's "largest wins". It is used by `fill`, both DRC checks and the
  router's crowding price, so router and DRC still share one rule.
- **Warn on smaller antipads.** A declared antipad smaller than the pour clearance warns
  rather than shrinking the void; this keeps option 2's check.

**Tests.**
- A `mini_v9` pad with a custom padstack.
- A `plane_void` agreement test across fill, DRC and the router.
- Bench. Expect `AntipadWeb` to move only on boards that declare clearances, and to need a
  baseline refresh.

## #5 Split ground: plan the bridge

**Findings.**
- **Modern consensus.** Use one ground partitioned by placement. If it is split, join it at
  one bridge under the converter and route every crossing over it
  ([ADI Analog Dialogue](https://www.analog.com/en/resources/analog-dialogue/articles/what-are-the-basic-guidelines-for-layout-design-of-mixed-signal-pcbs.html),
  [ADI MT-031](https://wcm-cce.cldnet.analog.com/media/en/training-seminars/tutorials/mt-031.pdf),
  [TI SLYT512](https://ti.com/lit/pdf/SLYT512),
  [TI E2E FAQ](https://e2e.ti.com/support/data-converters/f/data-converters-forum/755516/faq-pcb-layout-guidelines-and-grounding-recommendations-for-high-resolution-adcs)).
- **Several converters.** With more than one converter, picking star points automatically
  risks ground loops
  ([Arrow](https://www.arrow.com/en/research-and-events/articles/principles-of-grounding-for-mixed-signal-designs)).
- **Commercial tools check but don't plan.** Allegro has a return-path DRC; others say
  "route around or stitch".

**Recommendation: option 2 now, option 1 later behind a flag.**
- **Sidecar bridges.** Add `[[bridges]]` (`rect_mm` or `points_mm`, plus `partitions = [..]`)
  → `Board::bridges`.
- **Pricing.** `astar::Sections` gains `bridges`. A crossing outside a bridge, by a job whose
  ends are in different sections, gets a high **price, not an obstacle**, so nets stay
  routable.
- **DRC.** New DRC `BridgeCrossing`, reusing the partition walk.
- **Auto-bridge (later, `--auto-bridge`).**
  - Suggest the union of the courtyards of parts that straddle two partitions, as an info
    line.
  - With several candidates, pick none and warn.
- **Tests.** A synthetic two-section board with an ADC on the boundary and three crossing
  nets: every crossing lies inside the bridge, and DRC is clean.

## #6 Decoupling on pour-only boards

**Findings.**
- **No shared vias.** Never share power or return vias between decoupling capacitors
  (Bogatin and Hartley in
  [iConnect007](https://iconnect007.com/article/128378/ask-the-experts-tying-vias/128381/design)).
- **Via placement.** Vias at the side of the pad, close together, minimise mounting
  inductance ([Intel PDN](https://www.intel.com/content/www/us/en/docs/programmable/683073/current/mounting-inductance.html)).
- **Tool practice.** Altium Situs runs a "fan out to plane" pass for SMD pads on plane nets
  ([Situs docs](https://www.altium.com/documentation/altium-circuitmaker/automated-board-layout-situs-topological-autorouter?version=7.2)).

**Recommendation: option 1, as a transactional pre-stage `router_engine::pour_drop`.**
- **Which pads.** Capacitor pads on a net with a zone on the opposite routable layer.
- **Placement.** One via beside each pad (side, not end; reuse the `Env::decap` geometry),
  probed with `clearance_conflicts`, `hole_conflicts` and `antipad_crowding`.
- **Planning.** Plan those pads with that zone as a trusted area goal: a per-zone trust set in
  `planning_islands` (`islands_where`).
- **Judging.** Judge the result with `net_islands`. The existing pour repair reconnects any
  piece a route cuts off.
- **Acceptance.** Keep the stage only if no connection is lost and `SharedDecouplingVia` does
  not grow; else roll back (the board is `Clone`).

**Tests and risks.**
- Two adjacent 0402 capacitors on a 2-layer board → two distinct vias, connected, zero
  warnings.
- bench_display: 2 → 0, no open nets.
- Risk: new vias perforate the opposite pour. Watch `AntipadWeb` and hole-to-hole.

## #10 Teardrops

**Verified KiCad syntax** (KiCad 8+, written inside `(pad …)` and `(via …)` only when
non-default;
[writer](https://gitlab.com/kicad/code/kicad/-/raw/master/pcbnew/pcb_io/kicad_sexpr/pcb_io_kicad_sexpr.cpp),
[defaults](https://gitlab.com/kicad/code/kicad/-/raw/master/pcbnew/teardrop/teardrop_parameters.h)):

```
(teardrops (best_length_ratio 0.5) (max_length 1) (best_width_ratio 1) (max_width 2)
  (curved_edges no) (filter_ratio 0.9) (enabled yes) (allow_two_segments yes)
  (prefer_zone_connections yes))
```

- **Teardrop zones.** These are `(zone … (attr (teardrop (type padvia|track_end))))`.
- **Board flag.** The board-level flag is `(general … (legacy_teardrops yes|no))`.
- **Project settings.** `.kicad_pro` holds `board.design_settings.teardrop_options` /
  `teardrop_parameters`.
- **KiCad rebuilds teardrops on every refill.** `FillAllZones` deletes and rebuilds every
  teardrop zone from these settings on 8.0, 9.0 and master, unless `legacy_teardrops` is set
  ([zone_filler_tool.cpp 9.0](https://raw.githubusercontent.com/KiCad/kicad-source-mirror/9.0/pcbnew/tools/zone_filler_tool.cpp)).
  So does headless `kicad-cli` with refill (checked on master only).

**Recommendation: option 1.**
- Add `NetClass::teardrops: Option<TeardropSpec>` in `router-core` (sidecar keys too), so
  stages stay format-free.
- **Writer:**
  - emit the block on written vias now (format ≥ 20240108, boolean syntax), and on pads once
    #2's in-footprint edits exist;
  - **drop the source's teardrop zones** when routing is replaced, since they belong to the
    old tracks and KiCad rebuilds them;
  - warn if `legacy_teardrops yes`.
- **Reader:** read `(teardrops (enabled yes))` so an existing intent survives a re-route. Keep
  ignoring teardrop zones for connectivity.
- **DRC:**
  - teardrops never relax annular-ring checks (IPC-2221 requires the ring for every class);
  - warn when a class marked class 3 or flex has teardrops off
    ([Altium on IPC-6012 class 3](https://resources.altium.com/p/meeting-standards-ipc-6012-class-3-annular-ring)).
- **Option 2 rejected.** It would duplicate KiCad's generator and gives `.ses` nothing.

**Tests.**
- A written via carries the block.
- A round trip of a fixture with teardrops.
- An ignored `kicad-cli pcb drc --refill-zones` test.

## #2 KiCad project parser

**The issue is partly stale.**
- **Phase 1:** `sexpr.rs` is already a zero-copy span-carrying tree.
- **Phase 2:** `kicad_dru.rs` is mostly done. It handles `&&`, `||` and parentheses;
  `A.*` / layer scopes; `intersectsArea` and courtyards; and the `diff_pair_gap`,
  `diff_pair_uncoupled`, `skew`, `length`, `track_width`, `clearance` and `hole_to_hole`
  constraints.
- **Phase 3:** half done. The writer already copies the source verbatim except top-level
  routing.
- **Net syntax:** KiCad 10's name-only nets are already handled.

**Format facts to build on** (from `pcb_io_kicad_sexpr.h`, `layer_ids.h`):

| KiCad | `(version …)` |
|---|---|
| 6 | 20190331–20211014 |
| 7 | 20211226–20221018 |
| 8 | 20230410–20240108 |
| 9 | 20240201–20241229 |
| 10 | 20250210–20260206 |

- **Layer ids.** KiCad 9 renumbered layer ids (B.Cu 31 → 2), so key layers by name only.
- **Older tokens.** `tstamp` is still accepted.
- **Booleans** are `(key yes|no)`.
- **Board coordinates** have at most 6 decimals.
- **Output formatting.** KiCad's output is formatted by one `Prettify` pass
  ([kicad_io_utils.cpp](https://gitlab.com/kicad/code/kicad/-/raw/master/common/io/kicad/kicad_io_utils.cpp)):
  tab indent, `(xy …)` runs up to column 99, wrapping after column 72.

**Prior art.** `kiutils_kicad` / `kiutils_sexpr` (Rust) is a CST plus a typed layer, with
byte-identical lossless writes, kept unknown nodes, and pcb/dru/pro/sch/lib-table coverage
([docs.rs](https://docs.rs/crate/kiutils_kicad/latest/source/src/lib.rs)). Evaluate it, and
check its licence, before building more of our own. rowan / cstree are heavier than an
s-expression needs.

**Recommendation.**
- **Architecture.**
  - Grow `sexpr.rs` into a CST that stores whitespace and comments between nodes.
  - Typed views are accessors over the CST, not a separate owned AST, so anything unmodelled
    stays verbatim.
  - The writer applies span edits to the original text and runs a port of `Prettify` over
    edited nodes only.
- **Revised phase order:**
  1. Move `sexpr` / `kicad` / `kicad_dru` into `router-kicad`; `router-dsn` re-exports them.
  2. CST with trivia, plus round-trip tests on every fixture.
  3. In-place writer: routing in place; pad edits (needed for #10); arcs written back when
     untouched; the `buried` via fix.
  4. The rest of `.kicad_dru`: `B.*`, `hole_clearance`, `courtyard_clearance`, pair width.
  5. Zones in full.
  6. KiCad 6/7 fixtures, `tstamp`, and cargo-fuzz (`parse → print == input`).
  7. Library tables, then the schematic last (not needed for routing).
- **Soften the acceptance criteria.**
  - Byte-identical only for unedited files and subtrees.
  - Edited files identical after a `kicad-cli` load/save.
  - "No sidecar" only where KiCad carries the data: voltage, current and delay targets stay
    in the sidecar.
