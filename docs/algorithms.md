# Solver blueprints

Reference formulations for Milestones 3–4, kept next to the code so the escape solver and the
diff-pair router are built against the same math. Numbers below use the DDR fixture rules in
`tests/fixtures/constraints.toml` (0.8 mm pitch, 0.4 mm balls, 0.3/0.15 mm vias).

## A. Network-flow BGA escape solver (`router-bga`)

Model escape routing as min-cost max-flow on a planar escape graph instead of choosing dog-bone
directions greedily.

1. **Graph.** Source `S`, sink `T`. Each active signal ball `b_i` on the surface layer gets
   `S → b_i` (capacity 1, cost 0). Tile / channel nodes represent the diagonal gaps between
   each 2×2 group of balls plus the perimeter escape slots around the courtyard.
2. **Channel capacity.** The number of traces that fit between two adjacent pads on one layer:

   ```
   C = floor((pitch − d_pad − clearance) / (w_trace + clearance))
   ```

   (n traces need `n·w + (n+1)·clearance ≤ pitch − d_pad`.) Adjacent tile nodes are joined with
   capacity `C`, so the solver cannot over-pack a channel.
3. **Layer drops.** Each ball connects to its candidate dog-bone via sites `v_{i,k}` on inner
   signal layers with capacity 1 and cost `via_penalty + ring_layer_bias(ring, layer)`. Every
   perimeter slot on every layer connects to `T` with capacity 1.
4. **Solve & materialise.** Successive shortest augmenting paths (Dijkstra with potentials).
   Each unit of flow is one escape path plus a via site. Unit capacities alone do not order
   paths *within* a tile; the materialiser must assign track positions inside each channel in
   a consistent left-to-right order (river routing) to keep paths non-crossing.

### What the fixture rules imply (computed, not assumed)

| Layer / class (w / clearance, µm)        | Gap between pads | `C` |
|------------------------------------------|------------------|-----|
| F.Cu DEFAULT (120 / 120), 0.4 mm balls   | 400 µm           | 1   |
| F.Cu DDR_SE_50OHM (135 / 150)            | 400 µm           | **0** |
| F.Cu DDR_DIFF_85OHM (110 / 200)          | 400 µm           | **0** |
| F.Cu neck-down, effective (75 / 75)\*    | 400 µm           | 2   |
| In2 DDR_SE (95 / 140), between 0.3 mm vias | 500 µm         | 1   |
| In2 neck-down, effective (75 / 75)\*, between vias | 500 µm | 2   |

\* The sidecar asks for 65 / 65 µm neck-down, but that is below its own 75 µm fabrication
minimum; the DRC (and therefore the solver) floors neck-down at the fab minimum, so 75 / 75 µm
is what actually applies. At 65 / 65 µm the In2 capacity would be 3.

The DDR classes cannot escape between balls at all without the neck-down rule, so the escape
solver **must** evaluate capacities with `Rules::neckdown` inside neck-down courtyards
(`Component::neckdown`), and the DRC already accepts neck-down clearance there.

A coupled DDR_DIFF pair on In2 occupies `2·85 + 100 = 270 µm` and needs 180 µm clearance per
side (630 µm total), which is more than the 500 µm between two vias. Pairs therefore have to
break out uncoupled inside the BGA (bounded by `max_uncoupled_length = 1.2 mm`) unless neck-down
clearance applies (`270 + 2·75 = 420 µm ≤ 500 µm`).

### What Milestone 3 implements

The full tile-graph flow above is the target; Milestone 3 ships a hybrid that is simpler to
make DRC-clean by construction and leaves the tile solver as a drop-in upgrade:

* **Detection** (`router_bga::detect`). Per component, in footprint-local coordinates: per-axis
  pitch from nearest same-row / same-column neighbours (so dual-pitch grids work), lattice
  snap (pads > 15 % of a pitch off-grid are reported), acceptance at ≥ 4 × 4 cells, ≥ 12 balls,
  pitch ≤ 1.27 mm and ≥ 30 % populated. Interior holes come from a flood fill from outside the
  box; ring = distance to the nearest box edge; the escape side is that edge (pinwheel on
  ties — identical to the diagonal-triangle quadrants for square grids, but it keeps every
  perimeter ball of a rectangular array facing its own edge). JEDEC names are checked against
  positions under the best of the eight grid symmetries.
* **Via sites — min-cost flow.** Power/ground balls and signal balls in rings ≥ 2 each pick
  one of their four interstitial sites (one via per site). Power balls get priority (negative
  source cost) and pay for sites that signals need, where "need" includes the 45° jog and the
  straight run of every planned surface escape; perimeter power balls may instead drop one
  pitch straight out of the grid. Every candidate via and dog-bone is clearance-probed first,
  and two dog-bones in one 2×2 cell must share its centre site, so the unit site capacity also
  rules out crossing dog-bones.
* **Layer assignment — min-cost flow.** Via escapes go to inner routing layers with cost
  `10·|rank − (ring − 2) mod L| + rank` and per-(layer, side) capacity, so deeper rings land on
  deeper layers without overloading one.
* **Materialisation — octilinear A\*** on the half-pitch lattice (ball centres at even, sites at
  odd coordinates), turns ≤ 45° (interior angle ≥ 135°, no acid traps), each segment probed
  against the live board with the same neck-down rule DRC uses (`Board::effective_clearance`).
  Escapes are committed one at a time (outer rings first, side centre outwards), so later ones
  see earlier ones and nothing can cross.
* **Via-in-pad** (≤ 0.5 mm pitch, when the rules allow it): stacked span-limited microvias
  (`L1→L2`, `L2→L3`, …) at the ball centre down to the escape layer (signals) or the plane
  (power). Because each stack stops at its own layer, deeper layers stay free under it.
  Microvias (one dielectric, not a through via) are checked against
  `min_microvia_drill/pad` rather than the mechanical via minimums.

Results on the fixtures: the synthetic 16×16 board escapes all 166 signal balls (98 surface,
37 on In2, 31 on In3) and drops all 67 power/ground balls, the 96-ball DRAM escapes
completely, and the 0.5 mm via-in-pad variant escapes everything through 272 microvias —
all DRC-clean.

Known limits: one track per channel (half-pitch lattice) even where neck-down would allow two;
diff pairs break out uncoupled (coupling is Milestone 4); escapes need the courtyard to extend
at least half a pitch beyond the outer balls for neck-down to cover the terminal.

## B. Coupled differential-pair ribbon A* (`router-engine`)

1. **State.** The pair's virtual centre-line `(x, y, θ, layer)` with octilinear heading
   `θ ∈ {0°, 45°, …, 315°}` (`router_core::geom::Dir8`). The two legs are offset by
   `±½(w + g)` perpendicular to `θ` when probing the R*-tree
   (`Board::clearance_conflicts` with the per-layer `LayerRule`).
2. **Transition cost.**

   ```
   cost(u → v) = ΔL·sqrt(Dk_eff(L)) + C_bend(Δθ) + C_via + C_congestion(v) + C_plane_split(v)
   ```

   `ΔL·sqrt(Dk_eff)` is proportional to propagation delay (`Layer::ps_per_mm`), so the search
   optimises electrical rather than physical length.
3. **Bend skew (corrected).** At a mitred corner with turning angle `Δθ`, a leg offset by
   `d = s/2` (with `s = w + g` the centre-to-centre spacing) lengthens on the outside and
   shortens on the inside by `2·d·tan(Δθ/2)` each, so the intra-pair skew per bend is

   ```
   Δs = 4·d·tan(Δθ/2) = 2·(w + g)·tan(Δθ/2)
   ```

   For a 45° bend that is `2·(w + g)·tan 22.5° ≈ 0.83·(w + g)`. This is **twice** the
   `(w + g)·tan 22.5°` sometimes quoted, which counts only one leg's change. Sanity check:
   for a 90° bend the formula gives `2·s`, the familiar `+s` outside / `−s` inside.

   Fixture numbers: on In2 (`w = 85 µm`, `g = 100 µm`, 6.84 ps/mm) one uncompensated 45° bend
   costs `≈ 153 µm ≈ 1.05 ps`. That already exceeds the 0.5 ps `intra_pair_skew_tolerance_ps`,
   so the search state must carry signed accumulated skew and reward alternating
   left and right turns.
4. **Uncoupled breakout mode.** Single-ended expansion is allowed only within
   `max_uncoupled_length` of the start and end pads before the search snaps into coupled
   centre-line states. Phase-matching bumps go immediately at the BGA fanout exit.

### What Milestone 4 implements (`router-engine`)

* **PathFinder.** Every MST connection between a net's copper islands (escape terminals,
  pads, vias) is a job; a differential pair is one job. Routed copper lives in a separate
  soft R*-tree during negotiation: fixed copper on the board is a hard obstacle, other nets'
  tentative copper costs `pf · overlaps` (clearance via `Board::effective_clearance`). After
  each pass, history cost is added under every conflicting item, `pf` grows ×1.8 and only
  the conflicting jobs are re-routed. Pair jobs pay 0.3 × the overlap cost, so single-ended
  nets give way to them. Jobs that exhaust their search budget are retried from the other
  end, then with 4× the budget (up to 16×).
* **Search.** Weighted A* (`w = 2`, cost ≤ 2× optimal) over a 0.2 mm lattice at absolute
  coordinates (BGA terminals land on nodes) with states `(node, layer, heading)`: turns
  ≤ 90°, via moves, cost = length · `ps/mm` of the layer · direction bias (inner layers
  alternate H / V) · congestion, plus the via cost (0.8 mm) and a 2 mm stitching penalty for
  a via of a class with `require_stitching_via_radius` when no GND via is in reach.
  Off-lattice pins are reached with two-segment octilinear doglegs; every segment is
  probed with `Board::has_conflict` and the board-edge clearance.
* **Coupled pairs.** As blueprint B, with three practical refinements: the centre-line
  state also records which side the P leg is on (legs never swap); ribbon ends are chosen
  near the terminals' midpoint, preferring balanced breakouts (their difference is skew);
  breakouts are single-ended searches confined to two lattice steps around their ends, so
  a congested breakout overlaps and lets PathFinder move the other net instead of
  wandering. Leg offsets carry one output-grid step of cushion so rounding mitred diagonal
  vertices to the grid never eats the gap. DRC treats the two nets of a pair as needing
  only the pair gap (`Board::required_clearance`).
* **Phase matching** happens after commit, on the shorter leg: octilinear trapezoid bumps
  (`u`, `u + o`, `u`, `u − o` steps) adding `2q(|u+o| − |u|)` each, tallest on the longest
  segments, retried at half / quarter height where space is tight.
* **Stitching.** Every router via of a class with `require_stitching_via_radius` gets a GND
  via within that radius at the nearest clear lattice node, when none is there.

Results: the synthetic board's 179 jobs (183 connections) converge in 8 passes in ≈ 3 s
(release), DRC-clean, with all three DDR pairs coupled on In2 and their skew phase-matched
to 0.00 ps; the DSN fixture's 12 signal connections route and round-trip through `.ses`
exactly (routes are snapped to the design's 0.1 µm resolution).

Known limits: one breakout (DQS1, 1.40 mm) exceeds the 1.2 mm `max_uncoupled_length` and is
reported; pairs without a `diff_pair_gap` (USB in the fixture's default class) route
uncoupled; reference-plane splits are not modelled (planes are whole layers); no
push-and-shove yet (Milestone 5).

## C. Propagation delay

`t_pd = L · sqrt(Dk_eff) / c`, with `c = 0.299 792 458 mm/ps`:

| Layer        | Dk_eff | ps / mm |
|--------------|--------|---------|
| F.Cu / B.Cu  | 3.15   | 5.92    |
| In2 / In3    | 4.20   | 6.84    |

`Stackup::trace_delay_ps` and `Stackup::length_for_delay` implement this. Via barrel delay
needs dielectric thicknesses, which are not modelled yet (planned for Milestone 5).
