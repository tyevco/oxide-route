# Rule coverage against the reference library

This file lists the layout rules that the PCB references give for routing, and says how far
oxide-route covers each one. The rules are paraphrased; nothing is quoted. Each rule cites
its source by book and page number. The page numbers are PDF page indices, so a book's
printed numbering can be off by a few pages.

**Status**
- **Done**: implemented. The entry names the code or setting.
- **Partial**: some of the rule is implemented; the entry says what is missing.
- **Open**: nothing yet. The entry says how the rule would fit.
- **Out**: not a routing concern (placement, assembly, documentation), or it needs data
  the library does not give.

**Disagreements.** Where the books disagree, oxide-route makes the rule a setting rather
than a fixed constant, and the entry notes the disagreement.

**Sources**
- Bogatin SI/PI: *Signal and Power Integrity Simplified*, 3rd ed.
- Bogatin PG: *Practical Guide to Prototype Breadboard and PCB Design*.
- Ott: *Electromagnetic Compatibility Engineering*.
- Montrose: *PCB Design Techniques for EMC Compliance*, 2nd ed.
- Ritchey: *Right the First Time*, volumes 1 and 2.
- Russ: *Signal Integrity*, 2nd ed.
- TI: SPRAAR7J *High-Speed Interface Layout Guidelines*.
- SC nn: the numbered Sierra Circuits design guides.
- EMA: the EMA Design Automation e-books.

## 1. Impedance, current and stackup

**Impedance from a field solution, not closed-form approximations.** The closed-form
approximations are 10–25 % off. — **Done.**
- Sources: Bogatin SI/PI pp 200–205, 331–336.
- Implementation: `router_core::impedance` is a 2D Laplace solver checked against Cohn's
  exact results. `load --impedance` reports the values.

**Class widths and gaps sized for a target impedance on each layer.** — **Done.**
- Source: SC 09.
- Settings: sidecar `impedance_ohm` and `diff_impedance_ohm`.

**Dk_eff of outer layers, including solder mask.** — **Done.**
- Source: Bogatin SI/PI pp 200–205.
- Implementation: `derive_dk_eff`.

**Dk depends on frequency; quote it at the knee frequency (0.35 / t_r).** — **Done.**
- Sources: Bogatin SI/PI pp 188–189; SC 12 pp 8, 19.
- Implementation: `loss::dk_at` (a causal dielectric: Dk falls with ln f at 2/π · Df, so
  one Dk / Df pair fixes it everywhere) and `Stackup::at_frequency`. The stackup's εr are
  quoted at sidecar `[stackup] dk_frequency_ghz` (default 1 GHz); a class with
  `rise_time_ps` is sized for its impedance targets, and reported by `--impedance`, at its
  knee frequency `loss::knee_ghz` (0.35 / t_r). Delays (`ps/mm`) stay at the quoted Dk.

**Trace width for a current (IPC-2221: k·ΔT^0.44·A^0.725).** — **Done.**
- Source: SC 21.
- Implementation: `router_core::current`; sidecar `current_a`.

**IPC-2152 corrections (nearby planes, board thickness).** — **Done (opt-in).**
- Sources: SC 21 pp 43–44; SC 25 pp 22–23; Bogatin, *Prototype Breadboard and PCB
  Design* pp 129–133.
- The library gives the method but not the correction tables; G. Hunter's published fit
  to the charts (CC BY 4.0) supplies them. `[board] current_model = "ipc2152"` sizes
  widths from the universal chart times the copper, board-thickness, plane (nearest
  return plane) and substrate (`substrate_k_w_mk`, default 0.20) modifiers
  (`current::ipc2152_area`), each clamped toward the conservative side; outside the
  charts IPC-2221 applies, and a board under 76 × 76 mm takes the conservative chart
  (IPC-2221 inner on every layer). Checked against J. Olson's worked example (about
  224 mil²). Per-class `current_derating` (≥ 1) multiplies the cross-section under
  every model. IPC-2221 stays the default.
- Bogatin gives IPC-2152 reference points (1 oz outer copper, 40 °C rise: a 6 mil trace
  about 1 A, a 20 mil trace about 3 A, a 13 mil through-hole via about 3 A), and bench
  tests that found IPC-2152 conservative. Our IPC-2221 trace widths land within a fifth
  of them. Vias are rated from IPC-2152's universal chart (G. Hunter's published fit),
  within 0.9–1.2× of the 13 mil reference; IPC-2221's inner constant (about 0.6 of it)
  stays selectable (`current` test `ipc2221_against_ipc2152_reference_points`).

**Size current widths at the least-material width (etch tolerance ±20 %).** — **Done.**
- Sources: SC 04 p 77; EMA Hitchhiker p 89.
- Implementation: `[board] etch_tolerance` (fraction, default 0); `NetClass::current_width`
  divides the IPC-2221 width by (1 − tolerance).

**Via current capacity: several vias for high current.** — **Done.**
- Source: SC 20 p 40.
- Have: `current::via_current` rates a barrel's cross-section from IPC-2152's universal
  chart without modifiers (a barrel is heat-sunk by its traces; IPC-2221 inner outside the
  chart's range), plating from `[board] via_plating_nm` (default 25 µm); `[board]
  via_current_model = "ipc2221_inner"` selects the conservative IPC-2221 inner rating. DRC warns (`drc::via_currents`) where the vias of
  a `current_a` net without copper areas, grouped within 1 mm, carry less than the class
  current, and says how many are needed.
- The router builds via arrays (`via_array::reinforce`, after commit): each of its vias on
  such a net whose group falls short gets neighbours of the same padstack and span, one or
  two via pitches away on the 45° headings, joined to it on every layer the net leaves it
  on, where they fit clear (route report `current_vias`, `current_vias_short`).

**Every signal layer next to a plane; tightly coupled planes; symmetric stackup.** — **Done.**
- Sources: Ott pp 677–678; SC 18 pp 20–26.
- Implementation: `Stackup::advice`, reported by `load` as `stackup_advice`. It flags signal
  layers with no plane beside them, adjacent signal layers, power planes with no ground plane
  beside them, odd layer counts and asymmetric builds.
- Advice only, never an error: many good boards trade some of these away.

## 2. Crosstalk and spacing

**About 2W edge-to-edge spacing between aggressive nets (Montrose's 3W is
centre-to-centre).** — **Done.**
- Sources: Bogatin SI/PI pp 527–528; Montrose pp 150–151.
- Sierra states 3W as edge-to-edge (SC 03 p 16; SC 09 p 31), so the books disagree on what
  3W means; the setting is a number of widths edge to edge, so either reading fits.
- Implementation: sidecar `clearance_widths` raises a class's clearance on each layer to
  that many of its widths there (after impedance and current sizing); class clearances and
  `[[class_clearance]]` cover the rest.

**Pairs ≥ 5W from other pairs; ≥ 30 mil from other signals; ≥ 50 mil from clocks.** — **Done.**
- Sources: TI pp 9–10; SC 10 p 34.
- Implementation: sidecar `[[class_clearance]]` (`classes = ["A", "B" | "*"]`, optional
  layers), in `Rules::clearance`.
- Inside neck-down courtyards it relaxes like any clearance; TI exempts the package
  escape.

**NEXT saturates at L = t_r·v/2; FEXT grows with coupled length on microstrip only.** — **Done.**
- Sources: Bogatin SI/PI pp 516–518, 534–535; Russ p 139.
- Have: sidecar `max_parallel_length_nm` / `parallel_gap_nm` per class. DRC warns
  (`drc::parallel_runs`) when a net shares more than that length side by side with one
  other net; a diff pair's partner is not counted.
- A class with a rise time and no explicit rule gets one derived (`drc::parallel_rule`).
  It applies on microstrip only, where far-end crosstalk grows with length: runs within
  2W edge to edge may total t_r·v/2, where near-end crosstalk saturates. Stripline has
  none, since far-end crosstalk nearly cancels there.
- The router prices moves that run beside another net's tentative track within the rule's
  gap (`SoftIndex::runs_beside`, ×5 like the edge margin; a pair's partner excluded), so
  neighbours spread apart where there is room; tracks already on the board (escapes,
  locked wiring) count too (`Env::fixed_beside`).

**Adjacent signal layers routed orthogonally (broadside coupling).** — **Done.**
- Sources: Ritchey v1 pp 254, 414; TI p 14; SC 18 p 25.
- Have: inner layers alternate H/V bias (`astar::Bias`). `drc::parallel_runs` counts runs
  on the adjacent routable layers too, with the layers' separation added to the lateral gap
  (so only thin dielectrics count), and says when the run is broadside.
- The router prices broadside runs for classes with a parallel-run rule: a move couples to
  tentative tracks on an adjacent routable layer (no plane between) within what the layers'
  separation leaves of the gap, as DRC measures it (`pathfinder::parallel`).
- Classes without a parallel-run rule get the orthogonal routing the sources prescribe
  from the H/V bias alone.

**Guard traces: grounded at both ends, vias at most t_r·v/3 apart, never floating.** — **Done.**
- Sources: Bogatin SI/PI pp 545–550; Montrose pp 152–154.
- Implementation: DRC warning `GuardTrace` (`drc::guard_traces`). Return-net copper (a net
  with an area on a plane layer) within twice the clearance of a net whose class gives
  `rise_time_ps` is a guard; each guarding point must lie within a sixth of the rise
  length on its layer (three shorts per rise length) of a via, drilled pin or pour of
  its net, and a guard with none is reported floating. The router does not lay guards.
- The books disagree on their value: Ritchey v1 p 264 and Russ pp 139–140 credit the extra
  spacing, not the guard.

## 3. Differential pairs

**Coupled routing at a constant gap; short, symmetric breakouts.** — **Done.**
- Sources: TI p 10; SC 10 pp 34, 90.
- Implementation: ribbon router, `max_uncoupled_length`.
- DRC (rule 14), per pair end, on definitions inferred for the review rule and open to
  tuning (`drc::pair_breakout_lengths`, `drc::pair_breakout_asymmetry`). A breakout runs
  from the pad (or the end of the fanout's locked escape) to the nearest point coupled to
  the partner: a parallel partner track at the declared `diff_pair_gap` min / max, or,
  where none is declared, within one trace width of `NetClass::pair_gap`. Lengths
  leave out what tagged phase bumps add over their chord. `PairBreakoutLength`: longer
  than the 45° convergence from the start spacing to the pair spacing, plus the pad's
  exit, a via drop per breakout via and 1 mm (`BREAKOUT_SLACK`), capped by the per-end
  `max_uncoupled_length`; or legs further apart before coupling than the pad pitch (or
  two breakout vias side by side) plus a width. `PairBreakoutAsymmetry`: the two legs
  differ in via count or layer order, or in length by more than the pads force plus
  max(width, skew tolerance length, 0.1 mm). The routed synthetic board has 4 and 2:
  ends over the 1.2 mm per-end limit, CLK0's breakout vias splayed 1.02 mm apart, DQS0's
  crossed end (two vias against none) and DQS1's legs 0.16 mm apart in length.

**Intra-pair skew budget (5 mil to 20 % of t_r or UI; books differ).** — **Done.**
- Sources: TI pp 16–18; SC 10 p 42; Bogatin SI/PI p 623; EMA PCIe p 13.
- Implementation: pin-to-pin skew in ps, `intra_pair_skew_tolerance_ps`; a KiCad mm
  `skew (within_diff_pairs)` is matched as KiCad measures it, in length
  (`intra_pair_skew_nm`, `drc::kicad_lengths`), and DRC `SkewOutOfRange` checks every
  KiCad skew rule (pairs and lane groups) as KiCad's `skew_out_of_range` does. The
  rules are met by default on the finished board (`router_engine::match_skew_rules`,
  after optimise and tune): pairs re-phased, failing lane groups tuned, within the
  pairs' uncoupled limits, after redrawing those groups' pairs and pairs past their
  uncoupled limit with fewer turns (`router_engine::respan`, also from ends drawn anew out
  of their vias and pads), and what is still outside is routed again on the settled board
  (`router_engine::meet_pair_limits`); pairs a later lane-group rule takes are matched in length
  for the group (KiCad's precedence).

**Pair vias: both legs, same padstack, symmetric.** — **Done.**
- Sources: TI p 12; SC 20 pp 54–55.
- Implementation: `pair_via_legs`.

**Equal via count on both legs.** — **Partial.**
- Sources: TI p 12; SC 10 p 92.
- Have: the route report gives each pair's vias per leg (`leg_vias`). DRC warns
  (`PairViaCount`, `drc::pair_via_counts`) at a pair whose legs' nets have different via
  counts, escapes included. Only point-to-point pairs (at most two pads a leg) are
  compared, as only they are routed coupled: the dial-me-spinner main board's buzzer
  drive, named `BZ_P` / `BZ_N` but four pads a net, is not. The routed synthetic board
  has one (DQS0, 4 against 2: crossed ends).
- Rejecting uneven legs left the crossed DQS pairs skewed (0 → 6.7 ps), and pricing
  uneven breakouts changed no leg counts: the asymmetry comes from crossed ends, where
  one leg must hop a layer. On the settled routes (`pair::balance_route`) the other leg
  takes a layer change of its own beside the partner's vias where that fits without
  more skew than phase matching absorbs or more crowded plane voids than the partner's
  hop: kvm-bridge 3 → 2.
- Missing: a mirrored split end where no such detour fits (synthetic DQS0, whose
  candidates all crowd the BGA's voids).

**Return (GND) vias next to pair vias.** — **Done.**
- Sources: SC 20 p 55; SC 10 p 39.
- Implementation: per-class stitching (`require_stitching_via_radius`); a pair's two vias
  share one GND via, placed as near their perpendicular bisector as the lattice allows
  (`stitch`).

**Correct skew near where it arises (within ~15 mm); match each layer segment separately.** — **Partial.**
- Sources: SC 10 pp 36–37, 93; TI p 6.
- Have: phase bumps at the escape. DRC (`drc::layer_skews`, `LayerSkew`) warns at a pair
  whose legs differ in delay on one layer by more than its skew tolerance (at least
  1 ps), whatever the total (point-to-point pairs only, as for via counts). The routed
  synthetic board has three (DQS0, DQS1, CLK0: crossed ends, skew made up on another
  layer).
- Before matching the pin-to-pin total, a pair whose legs differ by more than the
  tolerance on two or more layers gets serpentines on its shorter leg on that layer
  (`tune::lengthen_on`), on a clone kept only if the worst layer's skew shrinks, the
  total gets no worse and no leg crosses a length ceiling it was under. On the KVM board
  with planes the worst pair skew falls from 0.78 to 0.31 ps.
- Missing: skew in locked escape copper cannot be corrected on its own layer. On the
  synthetic board DQS0 and CLK0 carry it in the fanout, so correcting the other layers
  alone would worsen the total, and their per-layer trials are rejected.

**Phase-bump height ≤ 2 × gap.** — **Done.**
- Source: SC 03 p 19.
- Implementation: `pair::phase_match` caps each bump at twice the pair's gap on its layer
  (and 3 widths). Bump tops are 1.5 widths, since the top adds no length, so the lower bumps
  leave the long coupled run free for the group tuner.

**No foreign copper between the legs of a pair.** — **Done.**
- Source: SC 10 pp 34, 90.
- Implementation: implied by the gap unless the gap is wide; DRC warns
  (`drc::between_pair_legs`, `BetweenPairLegs`) where another net's copper lies in the strip
  between parallel P and N tracks (up to two pair pitches apart).

**Fibre-weave skew: route long pairs off-axis (10–35°) or in zig-zag.** — **Partial.**
- Sources: TI pp 3–5; SC 03 p 25; SC 15 pp 6–7.
- Have: a class's `max_weave_run` (sidecar `max_weave_run_nm`). DRC warns (`WeaveRun`,
  `drc::weave_runs`) at a differential pair whose legs run straight along a weave axis
  (0° or 90°, collinear tracks merged, `drc::longest_weave_run`) for longer. 45° runs cross
  warp and fill alike and do not count. `[board] weave_rotated` (the fab rotates the
  artwork 10–35° on the panel, TI's first option) turns the check off.
- The router zig-zags such pairs: their axis-aligned moves cost double (`prefs::Preferences::weave`),
  so a long run goes at 45° across warp and fill alike, turning back through short axis
  steps.
- Missing: the 10–35° angles TI prefers (the router is octilinear, and 45° costs about
  41 % more length than a straight run).

## 4. Length, delay and meanders

**Match delay (ps), not length, across layers.** — **Done.**
- Source: SC 10 pp 35, 37.
- Implementation: `router_engine::net_delays`.

**Meander legs ≥ 3–4W apart; segments ≥ 1.5W; 135° bends.** — **Done.**
- Source: SC 10 p 88.
- Implementation: `meander_gap_multiplier` (the default 3 is a setting because Sierra asks
  for 4W); every bend segment the tuner draws, chamfers and low bumps' sides included, is at
  least 1.5 widths (on a pair's inner leg too). Phase bumps are excepted: they are capped
  by the pair gap instead.

**Prefer lengthening existing segments (trombones) and tune early.** — **Done.**
- Source: Ritchey v1 pp 501–502.
- Implementation: `elongate` detours, skyline bumps.

**Maximum length from a loss budget (dB per inch per GHz).** — **Done.**
- Sources: Bogatin SI/PI pp 460–463, 486; EMA PCIe p 14.
- Have: `router_core::loss` (Bogatin's estimates: conductor 36/(w·Z0)·√f, dielectric
  2.3·f·Df·√Dk, per inch). Loss tangents come from KiCad's stackup (`loss_tangent`,
  thickness-weighted over plies) or the sidecar (`dielectric_df`), default 0.02. A class's
  `loss_budget_db` at `loss_frequency_ghz` is checked by DRC (`drc::loss_budgets`, a warning
  with the length that would fit).
- Copper roughness (sidecar `[stackup] copper_roughness_um`, RMS) scales the conductor
  loss (`loss::roughness_factor`). Foil is rough on one side, and that side's resistance
  rises to double once the roughness passes the skin depth (66 µm / √f in MHz). The rise
  follows the Hammerstad curve and adds up to about 35 % to the whole (Bogatin pp 220,
  428). A class's `loss_fixed_db` (connectors, packages) and `loss_per_via_db` are
  counted into the budget, and the warning's length that fits is what they leave.
- The router uses it as a length ceiling (`drc::loss_length_ceiling`: what the budget
  leaves after fixed and via losses, on the least lossy routable layer): a pair or a
  single-ended net over it is re-routed by the length repair, like a length window. A
  single-ended net's connections are summed against the net's room, and while repaired
  its vias cost a tenth (`BOUNDED_VIA_SCALE`), so it trades layer changes for length.

**Stubs (topology) shorter than about t_r in ns × 1 inch; prefer daisy chains.** — **Done.**
- Sources: Bogatin SI/PI pp 384–386; Montrose pp 138–139.
- Have: a class's `rise_time_ps` (sidecar). DRC (`drc::topology_stubs`, `TopologyStub`)
  walks each net's copper graph (track ends, vias, pads, T-joins on track interiors) and
  warns where a branch leaving the path at a junction exceeds 20 % of the rise time in
  delay.
- The router plans a net of a class with a rise time (and no copper areas) as a daisy
  chain (`access::net_connections`): each island joins an end of the chain so far, the
  nearest, instead of the spanning tree's nearest point.
- Plain signal nets (no supply, areas, pair, delay or length goal) left with a strict tee
  (`StrictTee`: a pad or via with a third track end) are routed again after negotiation
  as one open chain of their pads (`pathfinder::chain_reroute`, `access::chain_order`),
  kept only where the chain is better; `--no-daisy-chains` turns it off. A chain's last
  grid step into a via (a turn inside the via's pad: a third track end) is rebuilt by the
  optimiser (`optimize::trim_anchor_stubs`, moving the via onto the step where no route
  fits), and no optimiser route turns inside a via it ends on (`layout::route_legal`).
  Coupled pairs' legs have such turns slid out of their vias and pads before phase
  matching (`pair_anchors`), within the pair's uncoupled limit.
  Steps and jogs those leave are routed again piece by piece with straight joins
  (`clean::clean_reroute`, a late pipeline stage), at another pad or via of the net
  where a third run ends on one, kept only where no DRC kind grows. A supply's tees off its
  pads and vias are moved onto one (`clean::stars`), never behind thinner copper.

## 5. Vias

**Maximum vias per connection, by interface.** — **Done.**
- Source: TI pp 16–19.
- Implementation: `NetClass::max_vias` is a hard limit in the search, detours and pair legs.
  Low-speed signals also get the board checker's whole-net via budget (2 + 1 per pad past
  the second, DRC `ViaBudget`) as a soft goal: by default `budget_reroute` routes nets
  over it again alone once routing is settled (first within it, then with fewer vias),
  never cutting another net's pour nor adding pour, jog or bend warnings near it; on the
  finished board `keep_via_budgets` searches those still over it with the budget as a hard
  limit, kept only with no DRC kind up;
  `--via-budgets` also prices it while negotiating, `--budget-ripup` also moves the
  few nets walling a net in.

**Via stub limit (below about 10–15 mil above a few Gbps), or backdrill.** — **Done.**
- Sources: TI p 11; Bogatin SI/PI p 482; SC 20 p 49; SC 03 pp 23–24.
- Implementation: `NetClass::max_via_stub`, DRC `ViaStub`, the search.
- Missing: backdrill output.

**Antipads on planes: drill + 16 mil, or ≥ 1.2 × pad; no merged antipads (swiss
cheese).** — **Partial.**
- Sources: TI p 12; SC 20 p 43, 57; Bogatin SI/PI pp 247–248 and checklist item 54;
  Montrose pp 152–154.
- Have: DRC warning `AntipadWeb` (`drc::antipad_webs`). On every `Plane`/`Mixed` copper
  area, two drilled items of other nets whose clearance voids (their copper on the layer,
  or their drill, grown by the pour's clearance, as `fill` cuts it) merge or leave less
  than the fab's minimum line between them. Real boards show it at power via arrays and
  at signal vias 0.5 mm apart.
- DRC warning `AntipadSize` (`drc::antipad_sizes`, one per plane, counted). A clearance
  hole that leaves less than 0.2 mm between the drill wall and the plane is reported:
  drill + 16 mil (SC 20 p 43, SC 04 p 38, Ritchey v1 p 592) taken at its metric round
  figure. The real boards pass (0.2 mm drills in 0.6 mm holes). The synthetic board's
  0.15 mm drills in 0.54 mm holes fall 5 µm short on both planes.
- A zone's own clearance (KiCad `(connect_pads (clearance …))`) widens its voids:
  `Board::plane_void` is the larger of it and the pour clearance, shared by the fill,
  both antipad checks and the router's crowding price (the layer's largest zone
  clearance there). On the bench: dial-me-spinner main 68 → 24 web warnings at the
  zones' true voids, caliper slider 141 → 45.
- A padstack may declare its antipad (sidecar `[padstacks.<name>] plane_clearance_nm`,
  for DSN designs): `plane_void` takes it too, largest wins, and the crowding price
  uses it for fixed and tentative vias. A KiCad 9 padstack's per-layer `(clearance)`
  (custom, or `Inner` in front/inner/back mode) rings the pad on that layer, like a
  pad clearance. The router prices a via whose plane voids would merge with
  (or leave less than a trace width beside) another net's (`Env::antipad_crowding`),
  for nets with no delay or impedance to keep, on boards without match groups or length
  windows (there the reshuffle cost a DDR group its delay window and a USB board two
  connections). Routed from scratch: dial-me-spinner main 26 → 2 warnings, caliper
  slider 56 → 9, base 3 → 2, all still connected. Sidecar `[board] antipad_price = true`
  prices it on any board, `false` never: on the synthetic DDR board it cuts web warnings
  162 → 113 for 1.4 → 18 ps outside tolerance, on the KVM bridge with planes 489 → 324
  for a coupled pair or two.

**Remove non-functional pads.** — **Done.**
- Sources: SC 08 p 46; Bogatin PG p 44; Bogatin SI/PI p 403; Ritchey vol. 1 pp 513, 587.
- The books disagree: Würth asks to keep them on flex, so removal is opt-in.
- Implementation: `router_core::nfp`. A via's inner pad where no track, pad or copper area
  of its net touches is non-functional (`unused_via_layers`). The end layers of the span
  are kept. `remove_unused_pads` (`--remove-unused-pads`, sidecar `[board]
  remove_unused_pads`, run after the other stages) cuts each such pad to the plated hole
  wall (`Board::remove_via_pad`, `Via::pads_removed`). DRC judges annular rings and via
  sizes on the kept pads only.
- KiCad: a via's `remove_unused_layers` is read the same way, and written back for KiCad
  9 files.
- On another net's plane a pad stays when the pour clearance alone would leave less
  than the 0.2 mm antipad ring (`drc::ANTIPAD_RING`). On the routed synthetic board, 577
  pads go and the plane antipad-web warnings fall from 171 to 161.
- Missing: through-hole pins' pads are kept.

**Annular ring per layer (IPC-6012 class 2/3).** — **Done.**
- Sources: SC 04 pp 45–47; SC 21 pp 48–50; SC 11 pp 8–10.
- Implementation: DRC `AnnularRing`, set by `min_annular_ring` (KiCad `min_via_annular_width`)
  and `min_pad_annular_ring`.
- Missing: class presets.

**Aspect ratio: about 10:1 for through vias (8:1 buried), ≤ 1:1 for microvias.** — **Done.**
- Sources: SC 04 pp 18–19, 46; SC 08 p 16; SC 25 p 19.
- Implementation: DRC `AspectRatio`.
- The default is 12:1, what advanced fabs drill; set 10 for standard fabs.

**At most two stacked microvias; deeper stacks filled, or staggered.** — **Done.**
- Source: SC 20 pp 12–14.
- Implementation: DRC `StackedMicrovias` with `max_stacked_microvias`.

**Microvias only over thin build-up dielectrics.** — **Done.**
- Sources: SC 08 pp 14, 26.
- Implementation: fanout stacks drill deep dielectrics as a buried via.

**Hole to hole.** — **Done.**
- Sources: SC 04 p 81; SC 25 p 17.
- Missing: separate values for laser and mechanical drills.

**Drill to copper on inner layers, by layer count.** — **Done.**
- Sources: SC 04 pp 20–21; SC 25 p 17.
- Implementation: DRC warns (`drc::drill_to_copper_checks`, `DrillToCopper`) where copper
  of another net on an inner layer is closer to a drilled hole's wall than the fab
  holds. The limit comes from the core count (`drc::core_count`, one per pair of inner
  layers) and the 12 × 18 in panel column, the sequential column when any hole stops
  short of a full span (`drc::drill_to_copper`). Sidecar `[board] min_drill_to_copper_nm`
  overrides it. Pours are left to the antipad check. The real boards are clean as
  designed: they keep a pad on every layer, so normal clearances already hold it.

**Allowed via spans; at most about three sequential laminations.** — **Done.**
- Sources: SC 08 pp 14, 23; SC 20 p 78.
- Implementation: the router and fanout only drill the spans of the design's via
  padstacks. `drc::lamination_cycles` counts the presses those holes need. A hole is
  drilled in the sub-composite whose faces sit at its depth from the nearer surface, so
  each distinct depth is one press (1-N-1: two, 3-N-3: four). DRC warns
  (`SequentialLaminations`) above `max_sequential_laminations`, 3 by default, or the
  sidecar's `[board] max_sequential_laminations`.

## 6. Return paths, planes and EMC

**Stitching via next to a signal via that changes plane; none needed when both layers
reference the same plane.** — **Done.**
- Sources: Ott pp 654–656; TI p 8; Bogatin SI/PI pp 316–324.
- Implementation: `require_stitching_via_radius`; `Stackup::shares_return_plane`.

**A plane change between different nets needs a stitching capacitor.** — **Done.**
- Sources: Ott pp 654–655; Bogatin SI/PI pp 287, 321.
- Implementation: DRC warns (`drc::stitching_capacitors`, `StitchingCapacitor`) at each
  via of a return-sensitive net (`Board::return_sensitive`: pairs, match groups,
  impedance classes) whose used layers' nearest return planes share no net at the via
  (plane-layer nets and covering zones). It stays quiet when a two-terminal part across
  two of those nets sits within `STITCH_CAP_REACH` (half an inch: vias within about 0.6
  inch share one return impedance, Bogatin p 287).
- The router prices every layer change alike rather than preferring plane-keeping ones:
  pricing only plane changes made hops cheap and the delay stage worse (`astar`).
- The synthetic board's 82 warnings are real: its two capacitors join VDD_CORE, not the
  VDD_DDR plane its DDR vias change to.

**No fast trace over splits, slots or voids in its reference plane.** — **Done.**
- Sources: Ott pp 650–652; TI pp 6–8; SC 10 pp 37–41; SC 26 pp 30, 44.
- Implementation: `router_core::reference::ReferenceMap` rasterises, per routable layer,
  where the nearest return plane has no copper. The router prices moves over it for pairs,
  match-group members and impedance classes (`REF_GAP_COST`). The route report lists those
  nets' length over gaps (`reference_gaps`).
- Where a crossing cannot be avoided, Ott (pp 652, 663) bridges the split with small
  stitching capacitors close to it. DRC `SplitCrossing` (`drc::split_crossings`) walks
  each return-sensitive track over its nearest return plane and warns where the plane's
  copper changes from one net to another, unless a two-terminal part joins the two nets
  within `STITCH_CAP_REACH` of the crossing. No bench or reference board has a
  return-sensitive trace over a split plane.
- Missing: antipads (merged clearance holes around vias) are not counted as voids. The books
  disagree: Ritchey v2 p 147 doubts the EMI claim.

**Stay away from the edge of the reference plane: 3h (Bogatin, for impedance), 90 mil (TI)
or 10H (Russ).** — **Done.**
- Sources: Bogatin SI/PI p 337; TI p 9; Russ pp 162–166.
- Implementation: the gap map (`reference::ReferenceMap`) is widened by three dielectric
  heights to the reference (Bogatin), or more where a return-sensitive class asks: its
  `reference_margin` (sidecar `[net_classes.X] reference_margin_nm`), for the EMC
  figures. Return-sensitive jobs price moves over it.

**Stay ≥ 1.5W from voids in the reference plane.** — **Done.**
- Source: TI p 9.
- Implementation: the margin around every void on a layer is at least 1.5 times the
  widest trace a return-sensitive class runs there (`reference::sensitive_margin`), where
  that exceeds 3h. On the benchmark boards 3h already covers it, so no route changed.

**20H plane pull-back.** — **Out.**
- Sources: Montrose pp 227–229; Ritchey v2 pp 147–148.
- Disputed, and plane geometry is the designer's choice.

**Perimeter and via-fence stitching at ≤ λ/20.** — **Done.**
- Sources: SC 26 pp 52–53; SC 13 pp 27–28; SC 20 pp 20–23.
- Disputed: Ritchey v2 p 147.
- Implementation: DRC warning `ViaFence` (`drc::via_fence`). The net poured on the most
  layers (at least two) must be stitched along the outline by vias or drilled pads at
  most λ/20 apart, λ in the board's dielectric at sidecar `[board] emc_frequency_ghz`
  (else the knee of the fastest class rise time; with neither there is no check). Each
  longer run of the perimeter is reported. At 1 GHz the KVM bridge (planes kept) has 5
  such runs, the caliper slider 7. The router does not place fences.

**Ground stitching vias off supply pour edges (a pour's edge does not scallop round
them).** — **Done (board review rule).**
- Source: the board checker's `POUR_EDGE_WRAP` (layout review), no cited reference.
- Implementation: DRC warning `PourEdgeWrap` mirrors it: each ground via (any span)
  inside, or within its radius plus 0.45 mm of, the outer outline of a kept fill piece of
  a non-ground zone, once per piece (`Fill::outer_near`). The optimiser slides router
  ground drops off non-ground zone outlines where a legal site is near and DRC is no
  worse (`wrap::slide_wrapped_drops`); pricing such via sites in the search is opt-in
  (`--wrap-vias`). The message tells a via at the pour's edge from one in mid-pour, which the
  checker counts too. Vias of held copper are the design's, unless `--clear-pour-edges` is given
  (`router_engine::clear_pour_edges`): then ground stitching that nothing needs goes or moves,
  while return, capacitor, thermal and edge-fence vias stay.

**No slivers: a pour is nowhere narrower than 0.4 mm.** — **Partial (board review rule).**
- Source: the board checker's pour sliver rule (layout review), no cited reference.
- Implementation: DRC warning `PourSliver`; on request (`--cover-slivers`,
  `router_engine::cover_slivers`) a plain track beside a neck is shoved off, else a rule area
  that only keeps pours out covers the thin copper. Reference planes, supply necks and pieces
  with many necks are left and counted by cause.

**Other nets' traces do not slot a supply pour (its current keeps a way as wide as it
needs).** — **Partial (board review request).**
- Source: no cited reference and no rule of the board checker's own: its
  `RAIL_DISTRIBUTION` asks that a rail of 2 A or more is carried by its pour, its power
  check names a pour's narrowest cut as the limit, and its via-row rule flags slots in a
  plane. This is the same concern for traces.
- Implementation: DRC warning `TraceInPour` (`drc::traces_in_pours`), per supply zone and
  foreign net, with the millimetres in the pour and the place: a neck between the pour's own
  pads and vias narrowed under the rail's class width (1 mm, the IPC-2221 width of 2 A in
  1 oz outer copper, where the class has none of its own; at most what the pads and vias it
  leads to are wide), or a run of 10 mm or more. Escapes of a net's own pads in the zone
  are left out, and so are ground pours, which flow round traces by design and have the
  planes beside them. `router_engine::leave_pours` routes flagged plain nets again round
  the pours, transactionally; what it moves may not cut another pour, ground's included, into
  substantial parts or shrink it materially (`router_core::pieces`).
- Missing: the width asked for is the class's, not the current each way really takes; pairs,
  tuned nets and held copper are only reported; the router does not price supply pours
  while it negotiates.

**Clocks and fast nets away from the board edge and I/O.** — **Done.**
- Sources: Ott p 679; Russ p 167; SC 10 p 80.
- Implementation: sidecar `edge_margin_nm` per class. The router prices moves ending inside
  it (`EDGE_COST`) and DRC warns with each net's length inside (`drc::edge_margins`). A
  preference, not a clearance, so nets that start at edge connectors stay routable. TI's
  90 mil plane-edge margin can be given the same way when planes fill the board.

**Mixed-signal partitioning: one ground, regions per class, bridges.** — **Partial.**
- Sources: Ott pp 684–688; Montrose pp 166–171.
- Have: sidecar `[[partitions]]` (name, outline in board mm, `classes`) become
  `Board::partitions`. A partition class's signal nets belong inside it; signal nets of
  classes no partition names stay out of all of them (Ott pp 684–686, one ground plane
  with sections). The router prices moves ending outside a job's section like the edge
  margin, a preference (`prefs::Sections`). DRC `Partition` (`drc::partitions`) reports
  each net's stray track length. Power, ground and area nets go anywhere.
- Already covered: a trace over a split plane is priced and reported through the
  reference-plane gaps (`reference::ReferenceMap`), which is what a bridge avoids.
- DRC `PartitionPlacement` (`drc::partition_placements`, Ott pp 686–688) counts each
  part's signal pins outside their nets' section, so a converter joining an analog and a
  digital class must straddle the boundary.
- DRC `SplitGround` (`drc::split_grounds`) warns where a mixed-signal design (sections
  declared, or a ground named `AGND` / `DGND` / `GNDA` / `GNDD`) has more than one ground
  net with pads.
- Bridges: sidecar `[[bridges]]` (name, outline in board mm) become `Board::bridges`.
  A job whose ends lie in different partitions pays `BRIDGE_COST` (50 mm of track) for
  a move that crosses between partitions off every bridge (sampled along the move), a
  price, not an obstacle, so nets stay routable; DRC `BridgeCrossing`
  (`drc::bridge_crossings`) reports crossings off the bridges.
- Missing: choosing the bridge automatically (under the converter that straddles the
  boundary); it is the designer's, given in the sidecar.

## 7. Power delivery and thermal

**Decoupling capacitor vias at the sides of the pads, short and wide, never shared between
capacitors.** — **Partial.**
- Sources: Ott pp 469, 480–481; Bogatin SI/PI pp 766–768; Ritchey v1 p 334.
- Have: pads of plane nets connect by their own via drop, found by the search as the
  nearest free via site in the plane (`astar` area goals). On the dial-me-spinner main board
  routed from scratch, 170 of 178 GND drops serve one pad; the pad-to-via stub has a median
  of 0.11 mm and a 90th percentile of 0.89 mm (as designed: median 1.34 mm).
- DRC warning `SharedDecouplingVia` (`drc::shared_decoupling_vias`). A capacitor's pad
  on a net with a copper area drops by the vias its own tracks reach within 3 mm
  (`drc::pad_drop_vias`). A via serving pads of two capacitors is reported. As designed,
  the dial-me-spinner main board has 4 and the caliper slider 3. Routed from scratch, the
  main board has 3: back-to-back capacitors on opposite sides land on one via site.
- DRC `DecouplingViaAtEnd` (`drc::decoupling_via_ends`, Ott pp 480–481) warns at a
  capacitor whose pad drops by a via off its end (within 45° of the part's axis) rather
  than beside it. As designed: dial-me-spinner main 29, caliper slider 17. The router
  prices moves off the end of a capacitor pad on its way to a plane (`prefs::Preferences::decap`):
  routed from scratch the main board goes from 26 to 5 (and shared vias from 3 to 2),
  the slider from 7 to 4.
- On boards whose GND areas are pours on routing layers (two-layer boards), routing
  plans without them (routing cuts pours), so GND is joined as a track tree. A pour on
  the other side of a capacitor pad is planned back in as a node only capacitors reach
  at their distance (`access::decap_pours`): each drops by its own via. Transactional:
  caliper slider 3 → 1 shared vias, 6 → 4 off-the-end drops.
- Missing: bench_display keeps 2 shared vias, since there the drops' pour is cut off by
  routes and the stage falls back.
- No rule widens the pad-to-via stub. Ott (p 429, citing Holloway and Kuester) finds a
  trace's inductance over a plane nearly independent of its width (an order of
  magnitude wider, under 5 % less), while length and loop area set it, which the drop
  steering above already handles. Montrose's width argument (p 88) is about two
  capacitors' leads in parallel.

**Target impedance V·ripple / I_transient.** — **Out.**
- Sources: Bogatin SI/PI pp 722–731; Smith & Bogatin.
- An analysis, not a routing rule.

**Thermal via arrays under exposed pads.** — **Done.**
- Sources: SC 20 pp 24–27; Bogatin PG p 48.
- Implementation: DRC warning `ThermalVias` (`drc::thermal_vias`). A part's exposed pad
  (its largest surface pad, ≥ 1 mm² and twice any other, under the centre of its other
  pads) needs vias of its net inside it. With sidecar `[components.<REFDES>] power_w`
  their capacity must reach that power: 150 mW per 10 mil via with 1 oz plating (the
  guide's 100–200 mW), scaled by barrel cross-section (`[board] via_plating_nm`), so 1 W
  takes a 3×3 array of 0.3 mm vias. Without a power, a pad with no via at all is reported
  (two WSON-8 parts on the dial-me-spinner main board). The fanout does not place arrays.

**Thermal reliefs (spokes sized for the current); none on vias.** — **Done.**
- Sources: SC 02 pp 34–35; Bogatin PG pp 433–435.
- Implementation: zones keep their relief settings (`Zone::thermal`: KiCad `connect_pads`,
  `thermal_bridge_width`, `thermal_gap`) and pads their own (`Pad::thermal`: `zone_connect`,
  `thermal_bridge_width`). DRC warning `ThermalRelief` (`drc::thermal_reliefs`): a pad of a
  class with `current_a` that joins its pour through spokes needs four spokes as wide in
  all as the class's current width on that layer. Vias always join solid. Pours are still
  rastered without spokes for connectivity.
- Spoke count (KiCad `min_resolved_spokes`, `starved_thermal`): DRC warning
  `StarvedThermal` (`drc::thermal_pads`) builds and keeps spokes as KiCad's filler does and
  counts joined tracks and vias as its DRC does; on request routed copper that starves a
  pad is routed again with the spokes kept clear (`--thermal-relief`,
  `router_engine::relieve_starved_thermals`) and the search prices spokes a pad cannot
  spare (`--price-spokes`, `drc::SpokeGuard`). By default the pipeline's thermals stage
  repairs the finished board: the blocking nets routed again and optimised
  (`relieve_settled`, transactional), then a stub of the pour's net from each pad the
  run's copper still starves across its relief onto the pour (`stub_starved_thermals`),
  which KiCad counts as a spoke. Pads walled in by copper the stage may not move stay
  starved, so the gate is not yet 0 on every board.

**No tracks inside their own net's pour (redundant copper, tees and jogs on a supply).** —
**Done.**
- Source: layout review.
- Implementation: DRC warning `TrackInOwnPour` (`drc::own_pour_tracks`) reports each track
  one zone's fill covers whole; the pipeline's own-pour stage removes the unlocked
  ones, held copper included, where nothing gets worse (`router_engine::remove_own_pour_tracks`). Covered parts of a
  track that leaves the pour are not reported.

**Existing (imported) copper held to the same layout rules as routed copper.** — **Done, on
request.**
- Source: layout review.
- Implementation: the layout warnings judge all copper alike; `--clean-held`
  (`router_engine::clean_held`) reshapes the design's own unlocked tracks on power and plain
  signal nets to meet them, never pairs, high-speed nets, clocks or locked copper.

## 8. Manufacturing

**Spacing by voltage (IPC-2221B Table 6-1).** — **Done.**
- Source: SC 25 pp 20–21.
- Implementation: `router_core::voltage`; sidecar `voltage_v`, `coating`, `above_3050_m`.
- Missing: the component-lead columns A6/A7 and creepage.

**Minimum trace and space by copper weight; etch compensation.** — **Done.**
- Sources: SC 04 p 79; SC 25 pp 6–8, 15.
- Implementation: on every layer whose copper thickness the stackup gives, DRC warns
  (`drc::copper_weights`, `CopperWeight`) about tracks narrower, or nearer other nets'
  copper, than that copper etches. The table runs from ½ to 4 oz, outer and inner
  (`drc::copper_weight_limits`). Stackups declare finished copper, so outer layers are
  read ½ oz lighter (`OUTER_PLATING_OZ`), as the foil before plating. Etch compensation:
  `[board] etch_tolerance` sizes current-carrying widths for the narrowest etched trace
  (`NetClass::current_width`).
- On the real boards only one is flagged as designed: 0.100 mm tracks on ½ oz starting
  outer foil, where the table asks 4 mil (0.102 mm).

**Acute angles (acid traps) at junctions; right angles are not traps.** — **Done.**
- Sources: EMA DFM p 5; SC 04 p 87; Ritchey v1 p 224.
- Implementation: `drc::acute_angles` flags tracks of one net meeting under 90° (shared
  ends and T-joins), except under a pad or via of that net. They are DRC warnings
  (`DrcReport::warnings`), not violations.
- The optimiser reshapes the router's own: a corner is cut square to its axis-aligned leg,
  and a 45° T-join is bent to arrive square. Pair legs are left alone (phase-matched), as
  are joins whose stub is locked (on the synthetic board 24 → 5).
- It also breaks loops in a net's router copper (`optimize::remove_loops`): two routes
  leaving one pad a fraction of a millimetre apart and rejoining make a sliver whose
  corners are traps. The longest tracks are kept, the stubs left bare are pruned, and a
  net's removals are kept only if it stays as connected (pairs, match-group and
  length-window nets are skipped). Routed from scratch: caliper slider 5 → 1 warnings,
  dial-me-spinner main 2 → 1; the slider's shared decoupling vias fall 7 → 3 too.
- The books disagree on whether acid traps still matter with modern etching, hence a
  warning only.

**Teardrops (class 3, flex).** — **Blocked.**
- Sources: SC 04 p 44 (mandatory on class 3); SC 21 p 50; SC 07 pp 19–20 (all flex);
  Ritchey v1 p 514 (only on pads of 24 mil and smaller).
- Blocked: the board holds tracks, pads and vias only. Teardrops drawn as extra tracks
  would count as signal copper in lengths and delays (and the tuner would undo them), and
  KiCad builds its own from per-pad / per-via settings whose file syntax none of the
  boards or references here shows, so the writer cannot request them safely. KiCad
  teardrop zones are dropped on reading (they are regenerated on refill).

**Copper to edge by layer and edge type (routed, V-score).** — **Done.**
- Source: SC 25 pp 8–9.
- Implementation: `Board::edge_clearance(layer)` is the design's edge clearance, raised
  on outer or inner layers to a fab requirement where the sidecar gives one (`[board]
  min_outer_edge_clearance_nm` / `min_inner_edge_clearance_nm`). Every router edge test
  and the hard DRC use it; vias take the strictest layer they cross.
- Without a requirement, the handbook's 10 mil outer and 15 mil inner are advice. DRC
  warns (`drc::fab_edge_clearances`, `FabEdgeClearance`) on tracks and vias inside them;
  pads are left out, since edge fingers sit at the edge by design. The router prices
  tracks inside them like an edge margin (`prefs::Preferences::fab_edge`), on boards without match
  groups or length windows: the routed caliper slider goes from 3 warnings to 1 (a via;
  pricing via sites too cost it a connection).
- Enforcing 15 mil inner by default cost the narrow card tabs connections and coupled
  pairs, hence advice. The KVM boards' own edge GND vias (0.325 mm on In1) warn.
- V-scores are a panel feature: board files carry only routed edges.

**Solder-mask web ≥ 2–4 mil; no exposed foreign copper; via-in-pad filled and capped.** — **Done.**
- Sources: SC 04 pp 61–68; SC 20 pp 15–18.
- Have: pads keep their mask openings and margins (`Pad::mask`, KiCad pad layers and
  `solder_mask_margin`); `limits.mask_expansion` (KiCad `pad_to_mask_clearance`, sidecar
  `[board] mask_expansion_nm`) and `limits.min_mask_web` (default 4 mil, green; KiCad
  `solder_mask_min_width`, sidecar `min_mask_web_nm`). DRC warning `SolderMask`
  (`drc::solder_mask`): openings of different nets closer than the web (or merged), and
  other nets' tracks bare inside an opening. The real boards are clean at their own
  settings; a 2 mil expansion gives 52 thin webs on the dial-me-spinner main board.
- Via-in-pad: vias carry their IPC-4761 fill and capping (`Via::finish`, KiCad 9 per-via
  `filling` / `capping`, board defaults from `setup` or sidecar `[board] vias_filled` /
  `vias_capped`). A via-in-pad padstack counts as filled and capped. DRC warns
  (`drc::open_vias_in_pads`, `OpenViaInPad`) at a via drilled into a soldered SMD pad
  that is neither. A pad counts as soldered when it has paste on that side, its own or a
  same-numbered paste-only pad's (`PadMask::paste_top` / `paste_bottom`). The real boards
  are clean: their vias in copper sit in unpasted rings and sensing electrodes.
- Via tenting: vias carry their tenting per side (`ViaFinish::tented_top` /
  `tented_bottom`, KiCad 9 per-via `tenting`, board defaults from `setup` in KiCad 8 or 9
  syntax, sidecar `[board] vias_tented`). Vias are tented unless the design says
  otherwise (`Board::via_mask_open`). A bare via opens like a pad at the board's
  expansion. `drc::solder_mask` then wants the web from it to every other net's opening,
  and to soldered pads of its own net, since solder runs into an open hole and a
  dog-bone needs a mask dam. The real boards tent their vias. Untented through the
  sidecar, the dial-me-spinner main board shows 64 thin dams at GND vias.

**Flex bend areas: no vias, traces perpendicular and staggered, hatched planes.** — **Done.**
- Sources: SC 07 pp 11–20; Würth pp 15–18.
- Have: sidecar `[[bend_areas]]` (outline in board mm, `axis_deg` the fold line) becomes
  `Board::bend_areas` and a via keepout 0.5 mm beyond the outline, so the router places no
  vias there (SC 07 p 12). DRC `FlexBend` (`drc::flex_bends`, one per bend and kind,
  counted) checks three things. Plated holes may not sit within 0.5 mm of the bend.
  Tracks in it must be perpendicular to the axis (within 1°). Pours across it must be
  cross-hatched: zones carry `hatched` from KiCad's `(fill (mode hatch))`, since a solid
  flood does not bend (SC 07 pp 14–15).
- The router prices moves inside a bend that do not cross its fold line square (within
  1°) like the edge margin (`prefs::Preferences::bends`), so tracks cross it at right angles where
  there is room; a fold line no octilinear move crosses square is not priced.
- Conductors are staggered: DRC warns at tracks in a bend lying over a track on another
  layer, and the router prices such moves like the edge margin (`prefs::Preferences::stagger`,
  against other nets' tentative tracks; SC 07 pp 15, 22).
- Note: bends come only from the sidecar (KiCad has no bend-area object).

**Test-point access and spacing.** — **Out.**
- Source: SC 17 pp 15–22.
- Placement, not routing.

## 9. Interface specifics (TI appendix A)

**USB2, USB3, PCIe, SATA, HDMI and CSI: impedance, maximum length, skew and via
count.** — **Done.**
- Sources: TI pp 16–20; EMA PCIe, USB and MIPI guides.
- Implementation: classes take impedance targets, length windows, skew and `max_vias`.

**AC capacitors and ESD parts close and symmetric; plane voided under their pads.** — **Out.**
- Source: TI pp 13, 15.
- Placement and plane geometry.

**Through-hole connector pins entered from the far layer, so the pin is not a
stub.** — **Done.**
- Sources: TI p 10; SC 10 p 91.
- Implementation: a class's `max_via_stub` covers through-hole pins too (`Board::pin_stub`,
  counted from the component's side). Routes attach only on layers that keep it
  (`access::pin_layers`), and DRC reports pin stubs as `ViaStub`.
