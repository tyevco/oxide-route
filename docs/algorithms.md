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

## C. Propagation delay

`t_pd = L · sqrt(Dk_eff) / c`, with `c = 0.299 792 458 mm/ps`:

| Layer        | Dk_eff | ps / mm |
|--------------|--------|---------|
| F.Cu / B.Cu  | 3.15   | 5.92    |
| In2 / In3    | 4.20   | 6.84    |

`Stackup::trace_delay_ps` and `Stackup::length_for_delay` implement this. Via barrel delay
needs dielectric thicknesses, which are not modelled yet (planned for Milestone 5).
