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
* **Differential pairs escape together.** When both nets of a pair have balls in the
  array:
  * They share one side: of the two balls' detected sides, the one facing the pair's far
    end (its pads on other parts), else the one closer for both.
  * They share one kind of escape: through vias if either ball is past the surface rings,
    so a ring-1 / ring-2 pair no longer splits into a surface trace and an inner one.
  * After the site flow, their via sites are re-picked from what is still free: both
    outward, one pitch apart across the escape direction, level along it, dog-bones
    keeping the pair clearance.
  * They share a layer (the shallower of the two assigned), and are routed back to back.
    The second escape first tries to end within one pitch of the first on the side's
    outside line (`Goal::Near`), then anywhere on the side.
  The router then picks the pair up on the escape layer with short breakouts and little
  skew.
* **Via-in-pad** (≤ 0.5 mm pitch, when the rules allow it): stacked span-limited microvias
  (`L1→L2`, `L2→L3`, …) at the ball centre down to the escape layer (signals) or the plane
  (power). Because each stack stops at its own layer, deeper layers stay free under it.
  Microvias (one dielectric, not a through via) are checked against
  `min_microvia_drill/pad` rather than the mechanical via minimums.

* **Style chosen from the geometry** (`FanoutStyle::Auto`, the default; `fanout::room`).
  Per array, from its pitch, ball size and the rules of its signal nets (necked down when
  neck-down applies):
  * *channel*: does a trace fit between two adjacent balls (`pitch − ball ≥ w + 2c`)? If
    not, only ring 0 escapes on the surface (ring 1 would have to pass between ring-0
    balls).
  * *dog-bone room*: does a via fit at the interstitial site clear of the four balls
    around it, with an escape channel to the via at the next site
    (`pitch − 2r ≥ w + 2c`; inner balls escape between the outer balls' vias)? If so,
    dog-bones; else via-in-pad microvias when the rules (or the ball padstack) allow vias
    in pads; else dog-bones anyway, with a diagnostic naming the missing permission.
  * A surface escape that is blocked falls back to the inner style: a dog-bone, or a
    microvia stack in its pad.
  An explicit `dogbone` / `vippo_microvia` (CLI or `constraints.toml`) still wins.
* **Routing lattice aligned to the finest array** (`router_bga::routing_lattice`). Escape
  terminals sit on each array's half-pitch grid; a routing lattice that does not line up
  with it reaches every terminal through a dogleg, and at fine pitch neighbouring doglegs
  collide (the 0.2 mm lattice routed 0.8 and 0.4 mm arrays, not 0.65 or 0.5 mm ones). The
  lattice pitch is the largest divisor of the finest array's half pitch that is at most
  0.2 mm and on the design's resolution (0.2 / 0.1625 / 0.125 / 0.2 mm at 0.8 / 0.65 / 0.5 /
  0.4 mm pitch), with a node on its ball grid. Search budgets, tuned on 0.2 mm, scale with
  (0.2 mm / pitch)² so a search reaches as far in millimetres.

Results on the fixtures: the synthetic 16×16 board escapes all 166 signal balls (98 surface,
37 on In2, 31 on In3) and drops all 67 power/ground balls, the 96-ball DRAM escapes
completely, and the 0.5 mm via-in-pad variant escapes everything through 272 microvias —
all DRC-clean.

Fine pitch, end to end (fanout + full routing of the synthetic board, balls half the pitch,
vias in pads allowed, everything else as at 0.8 mm):

| Pitch | Fanout (U1) | Before | After |
|---|---|---|---|
| 0.8 mm | dog-bones, complete | 185/185, clean | 185/185, clean |
| 0.65 mm | dog-bones, complete | 185/185 with 4 clearance violations, not converged | 185/185, clean |
| 0.5 mm | via-in-pad, complete | 178 balls failed, 144 violations | 185/185, clean |
| 0.4 mm | via-in-pad, ring 0 surface | could not build (0.4 mm balls) | 185/185, clean |

Routing takes 16 s at 0.8 mm, about 80 s at 0.65 mm and 2 minutes at 0.5 mm (Linux; the
finer lattice multiplies the nodes, and half the time is the delay-detour stage). The bench
tracks the byte lane at 0.65, 0.5 and 0.4 mm. All route DRC-clean, and the 0.5 and 0.4 mm
lanes end within tolerance (the 0.4 mm lane's former 32 ps miss was the via-barrel
over-count of §C, not the routing).

**A second array on a foreign lattice.** The routing lattice is aligned to the finest
array, so a coarser one elsewhere (the 0.8 mm DRAM beside a 0.65 mm SoC) is reached through
doglegs. That works for its terminals but not for what stands in front of them: perimeter
power balls drop their vias one pitch outside the grid, half a pitch beyond the outside
line the signal escapes end on, one via per pitch. A gap in that row passes one track, and
only near its centre: a lattice step that leaves the courtyard there switches from
neck-down to full width and clearance while still within reach of both vias (for the DDR
pair class the free band is 0.08 mm wide). On the array's own grid the centre is a lattice
line. On a 0.1625 mm lattice most gaps have none, and a net behind such a gap cannot be
routed at all on that side: the 0.65 mm board left DQ3 unrouted and never coupled DQS0
(every start of the coupled search died in its breakouts, which ran out of states inside
the gap).

The fanout therefore gets the routing lattice (`FanoutOptions::routing_lattice`, from the
CLI and the bench) and, per escape, probes the lattice lines within one array pitch of its
end the way the router would move: step by step across the via row. If none is clear, the
escape is searched again on the array's own lattice with the outside line two steps
further out, which takes it through the centre of a gap (side-stepping first if its own
row faces a via) into open ground; the second leg of a pair follows the first. With an
aligned lattice every gap has a line and nothing changes (the 0.8 mm and 0.5 mm boards
are identical). On the 0.65 mm board:

| | before | with it |
|---|---|---|
| connections | 184/185, not converged | 185/185, converged |
| pairs coupled | 2/4 | 3/4 |
| outside tolerance (all groups) | 1028 ps | 217 ps |

Continuing every escape whenever a row of outside vias exists was tried first: it moves all
terminals 0.8 mm into the channel between the arrays and splits every pair around a via,
and the 0.8 mm board went from 8 to 258 ps outside tolerance. Two stricter per-escape tests
(a line through the escape's own gap; two lines for a pair) continued more escapes and
made the full 0.65 and 0.5 mm boards worse (182 and 183 of 185 connections). One pair
skew of 14 ps remains on the full 0.65 mm board. On the 0.65 mm byte lane DQS0 now
couples, and ends 12 ps short of the lane's target (as does DQ4): uncoupled, its two legs
were serpentined separately; coupled, its short run is taken up by phase bumps and leaves
room for one accordion cycle (the pair length-goal gap of `docs/architecture.md`, gap 1).

Known limits: one track per channel (half-pitch lattice) even where neck-down would allow two;
pair escapes run side by side but uncoupled (coupling starts at the terminals); escapes need
the courtyard to extend at least half a pitch beyond the outer balls for neck-down to cover
the terminal.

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
  end, then with 4× the budget (up to 16×). A job without a route is in conflict with
  nothing, so nothing moves for it: once the present factor has grown, one overlap costs
  more than a trip around the board, and a job whose only way out is under other copper
  (a card-edge finger behind a neighbour's via) floods the board instead of crossing it.
  So a job that has failed from both ends is searched again at once at a capped present
  factor (4, eight times the starting value): it crosses what blocks it, and the conflict
  is negotiated like any other. It still counts as a failure for the retry ladder, so the
  fallback bridges at most the passes of that ladder. Without the ladder step a job could
  hold a fallback route in conflict for the rest of the run; with the fallback on the
  first failure the synthetic board took another course and ended with two connections
  deadlocked. At commit, a segment lying exactly on a track
  the net already has there (a breakout running back along its own locked escape) is
  skipped, so no copper is laid twice.
* **Search.** Weighted A* (`w = 2`, cost ≤ 2× optimal) over a 0.2 mm lattice at absolute
  coordinates (BGA terminals land on nodes) with states `(node, layer, heading)`: turns
  ≤ 90°, via moves, cost = length · `ps/mm` of the layer · direction bias (inner layers
  alternate H / V) · congestion, plus the via cost (0.8 mm) and a 2 mm stitching penalty for
  a via of a class with `require_stitching_via_radius` when no GND via is in reach.
  Off-lattice pins are reached with two-segment octilinear doglegs to the lattice nodes
  within two pitches; every segment is probed with `Board::has_conflict` and the
  board-edge clearance. A long pad in a row too tight for any dogleg (the next pad is a
  hard obstacle, so none is valid whatever the congestion) is left through its *exits*:
  one straight segment along the pad's long axis, either way, to the pad's end plus a
  clearance and half a width, where a track can turn along the row, and a dogleg from
  there that does not turn back. Both ends of a search use them, and only for a pad with
  no valid dogleg, so pads the lattice reaches route as before.
* **Coupled pairs.** As blueprint B, with practical refinements:
  * The centre-line state also records which side the P leg is on, so the legs never swap.
    A route whose ends need the other order (e.g. a U between two connectors with the same
    pin order) crosses over in the breakouts, on another layer.
  * Breakouts are single-ended searches, vias allowed, confined to a few lattice steps
    around their ends. Each keeps `Board::required_clearance` (per layer) from its
    partner's copper as a hard rule. The pair gap is the coupled spacing, not a clearance.
    The first breakout of an end can wall off its partner (e.g. by crossing its pad), so
    a blocked end is retried in the other order.
  * Ribbon ends are verified. Candidates near the terminals' midpoint are queued at an
    octile estimate. When the search first takes one, both breakouts are routed for real
    against a one-step stub of the legs. Infeasible ends are dropped. Feasible ones are
    priced on geometry: length, vias, the pin-to-pin skew they leave given the escapes'
    own skew (half of it is each end's to cancel), and 25× any length beyond
    `max_uncoupled_length`. Congestion is deliberately left out: a pair has priority, and
    single-ended nets make way for it. Once a node has a verified end, its other headings
    are re-queued with that node's observed excess, so verification spreads over
    positions. The breakouts found are reused when the route is finished.
  * Other pairs do not make way, so their copper is the one exception. When the routes
    found on different layers are compared, every overlap of a breakout with another
    pair's copper costs one via under the present factor. Two pairs on back-to-back
    card-edge fingers otherwise pick the same breakout spot (each other's vias) pass after
    pass. Counting single-ended copper as well broke the synthetic board. Trying further
    layers for as long as the best route's breakouts were contended cost it its length
    matching (11 → 149 ps outside tolerance) and gained nothing on the KVM boards.
  * **Pair vias.** The search state carries its layer, so a coupled route can change layer
    mid-route (`RouteOptions::pair_vias`, on by default; `--no-pair-vias` turns it off).
    From every second node along an axis-aligned heading, a change to every other layer
    with a pair rule inside the via's span is queued. Over `k` lattice steps straight
    ahead, both legs fan out at 45° to two vias `2·vh` apart across the heading, and fan
    back in on the new layer to that layer's own spacing. `vh` is the via pad radius plus
    half the pair clearance plus one grid step, so the two pads keep
    `Board::required_clearance`; `k` is the fewest steps the 45° fans fit in. The legs
    mirror each other, so a change adds no skew. Queued changes are only a lower bound (two
    half-runs and two vias); when the search takes one, both vias and both fans on each
    layer are probed like any other copper (cached per site) and priced with their
    overlaps. The step after a change goes straight. A route starts and ends on the layer
    it was asked for, so the layer loop below still decides where the ends are; what
    changes is that the run in between may leave that layer. Work off that layer has a
    budget of its own: sharing one budget took expansions from the single-layer search and
    left DQS1 uncoupled on the synthetic board. The guide field is built per layer, on
    first use.
  * **Length repair.** A pair that comes out over its length window's maximum cannot be
    fixed afterwards (the tuner only adds length). Once the main negotiation has settled,
    the pairs still over are re-routed with a bounded search: the ribbon search carries
    the centre-line length of each state's cheapest arrival, does not expand a state that
    cannot reach the target under the bound, and checks a finished route exactly (legs,
    breakouts and via barrels, less 0.5 mm for phase bumps); when nothing fits, the pair
    is routed unbounded as before. The bound is a resource on top of the cost search, so
    it can miss a route. A bounded pair pays a capped present factor (at the settled one
    it cannot afford to cross anything), in up to three rounds at 16, 8 and 4. Each round
    is a negotiation of its own and is kept only if the board is strictly better: no
    fewer connections or coupled pairs, fewer pairs over or less over-length. A round
    stops as soon as it gives a connection up. Bounding every pair from the first pass was
    tried first and is worse (see `docs/architecture.md`, gap 1).
  * The ribbon budget grows with the distance between the pair's ends (one more base
    budget per 30 mm, up to 4×). A flat 40 000 expansions is right for a BGA-to-DRAM pair
    10–17 mm long and too little for a 64 mm run between two connectors; a flat 80 000
    coupled everything on the KVM boards and cost the synthetic board its pair skew
    (DQS0 found a B.Cu route with 17.7 ps of escape skew that bumps could not remove).
  * Completed routes are priced on the skew the legs add. Each turn of the ribbon
    lengthens its outer leg, and which leg is outer depends on the side P runs on and the
    turn direction, so the legs' share is only known once a route is complete. A completed
    route whose whole pin-to-pin skew exceeds what phase bumps can make up along its legs
    (`phase_capacity_ps`: one 3-width bump per `4w + 9w` of leg, half the leg usable) is
    re-queued with `SKEW_WEIGHT ×` the excess added, so a better balanced route found
    meanwhile wins; within that capacity it is taken at once, as before. On the 0.5 mm
    synthetic SoC this took DQS0 from 17.8 ps of skew (10.4 ps left after 9 bumps) to a
    route phase-matched to 0.00 ps, with its breakouts within `max_uncoupled_length`. Pricing
    every route's skew instead (no capacity) rerouted pairs that bumps fix anyway, and the
    full synthetic board stopped converging. Pushing back the other headings of a node
    whose start failed (as for verified ones) broke convergence on bridge-hop and was
    dropped.
  * Layers are tried in this order: those both source terminals share (no breakout vias),
    then inner, then outer (BGA surface escapes leave little room for phase bumps). A
    route whose breakouts exceed `max_uncoupled_length` or that overlaps other copper is
    compared with up to two more layers. The ranking is flaws first, in coarse steps
    (each 250 µm beyond `max_uncoupled_length`, each 10 ps of pin-to-pin skew, which phase
    bumps may not be able to remove), then cost (which prices overlaps, excess and skew).
    Ranking "no overlaps" or tiny excesses first used to buy routes three times longer.
  * A coarse guide (`guide.rs`) gives the ribbon search a cost-to-go around cutouts, key
    slots and congested pin fields (§F).
  * Leg offsets carry one output-grid step of cushion, so rounding mitred diagonal
    vertices to the grid never eats the gap. The joined legs are pre-chamfered like the
    optimiser would, so mitring after phase matching cannot bring the skew back. DRC
    treats the two nets of a pair as needing only the pair gap
    (`Board::required_clearance`).
* **Phase matching** happens after commit, on the shorter leg, against the *pin-to-pin*
  skew of the two nets (BGA escapes and via barrels included, see §C): octilinear trapezoid
  bumps (`u`, `u + o`, `u`, `u − o` steps) adding `2q(|u+o| − |u|)` each, placed from the
  escape end of the legs onwards (right after the fanout exit, leaving the long coupled
  sections whole for the group tuner), retried at half / quarter height where space is
  tight. The tuner cuts each leg where the partner's straight segments start and end, so a
  stretch where both legs run straight is a coupled section it can put an accordion on,
  even when bumps broke one leg's run. A pair that
  had to route uncoupled is matched with single-ended serpentines (§D) on its shorter net.
* **Stitching.** Every router via of a class with `require_stitching_via_radius` gets a GND
  via within that radius at the nearest clear lattice node, when none is there.

Results: the synthetic board's 179 jobs (183 connections) converge in 8 passes in ≈ 3 s
before the delay stage of §E
(release), DRC-clean, with all three DDR pairs coupled on In2 and their skew phase-matched
to 0.00 ps; the DSN fixture's 12 signal connections route and round-trip through `.ses`
exactly (routes are snapped to the design's 0.1 µm resolution).

Known limits: on the dense synthetic board some breakouts exceed the 1.2 mm
`max_uncoupled_length` by a few tenths of a millimetre (reported per pair); pairs without a
`diff_pair_gap` (USB in the fixture's default class) route uncoupled, as two legs (when
they come out more than 20 ps apart, the other leg order is tried as well);
reference-plane splits are not modelled (planes are whole layers).

## C. Propagation delay

`t_pd = L · sqrt(Dk_eff) / c`, with `c = 0.299 792 458 mm/ps`:

| Layer        | Dk_eff | ps / mm |
|--------------|--------|---------|
| F.Cu / B.Cu  | 3.15   | 5.92    |
| In2 / In3    | 4.20   | 6.84    |

`Stackup::trace_delay_ps` and `Stackup::length_for_delay` implement this. The table is
the DSN fixture's sidecar values. Where the stackup gives its dielectrics (a KiCad
`(stackup …)`, or `dielectric_er` / `copper_thickness_nm` / solder mask in the sidecar),
Dk_eff is field-solved instead (§H) for the default class width: microstrip under air and
solder mask comes out near 3.3–3.5 on FR-4, where the closed-form guess used before gave
about 3.05, so outer-layer delays had been some 7 % short.

**Via barrels.** `Stackup::layer_z` gives each copper layer's depth: dielectric gaps with a
known `thickness_below` (`thickness_nm` in the sidecar) keep it, and the rest share what is
left of `board_thickness` (default 1.6 mm) equally. A barrel between layers `a` and `b`
costs `|z(a) − z(b)| · sqrt(Dk_via) / c` (`via_dk`, default the stackup's largest Dk_eff).
On the fixture stackup (0.1 mm under F.Cu, 0.375 mm per remaining gap, Dk 4.2) a through
via is 10.9 ps, an F.Cu→In2.Cu transition 3.2 ps — as much as 0.5 mm of stripline.

**Net delay** (`router_engine::net_delays`) sums every track of the net at its layer's
`ps/mm`, plus, per via, only the barrel between the outermost layers the net actually uses
at that via (tracks ending there, pads covering it), clipped to the via's own span
(`delay::traversed`). The stub below the last used layer is not on the signal path, and a
microvia in a via-in-pad stack counts its own dielectric: before the clip a five-high stack
was charged five whole barrels (about 44 ps too many), which made a net with a deep ball
look far slower than it is, set its match group's target, and sent the other members on
detours after it. Matching and phase matching always compare these delays, never raw
length, so a stripline millimetre and a microstrip millimetre are not confused.

## D. Phase 4: push-and-shove, length matching, clean-up (Milestone 5)

### Octilinear push-and-shove (`router-engine/src/shove.rs`)

`shove(track, side, need)` moves one `Unfixed` segment perpendicular to itself by at least
`need`, keeping everything octilinear and on the output grid:

* **Exact shift.** Axis tracks move along their normal by `⌈need⌉` (grid steps). A 45°
  track moves *horizontally* by `⌈need·√2⌉`, which moves its line `need` perpendicular
  and keeps every vertex integral.
* **Corners slide.** At an end shared with exactly one non-parallel segment of the net, the
  new corner is the exact integer intersection of the shifted line with the neighbour's
  line, so the neighbour keeps its direction and 45°/90° corners stay 45°/90°. Two
  perpendicular diagonals can meet half a step off grid; then, as at vias, pads, junctions
  and collinear continuations, a 45° **jog** is inserted from the fixed end instead.
* **Push ahead.** Copper in the quadrilateral the segment sweeps through (inflated by
  clearance) must not be jumped over: parallel unfixed tracks ahead are shoved first, past
  the new position plus clearance, recursively (depth-limited), and the area is rescanned;
  copper behind the old position is ignored; anything else ahead fails the shove. What the
  moved copper still violates is shoved the same way.
* **Never moved.** Pads, vias, keepouts, locked copper (`EscapeLocked`, `UserFixed`) and
  differential-pair legs (moving one leg alone breaks coupling and skew). A shove that would
  carry a necked-down width out of its BGA courtyard fails too.
* **Transactional.** Attempts run on a `Board` clone and are kept only if they succeed.

Uses: (1) after PathFinder's last pass, residual clearance conflicts between unfixed tracks
are repaired by shoving the shorter track away (`RouteReport::shoves`) before anything is
reported unconverged; (2) the tuner shoves neighbours aside to make room for a meander
(`make_room`), with an acceptance check run on the shoved board before it is committed.

### Serpentine length matching (`router-engine/src/tune.rs`)

For each match group the target is the slowest member's delay (pairs count as their slower
leg). Every faster member is lengthened with **accordions** inserted into its own straight
segments:

* **Shape.** One-sided trombones with a 45° chamfer `c ≈ w` on every corner (no 90°
  corners, no acid traps). Parallel legs are `s = (meander_gap_multiplier + 1) · w` apart
  centre to centre, i.e. ≥ 3 widths of gap against self-coupling; the polyline is also
  checked against the net's other copper with that gap. Each cycle gains
  `2h − 4c(2 − √2)`, so the amplitude that lands exactly on the remaining need with `n`
  cycles is `h = (need/n + 4c(2 − √2)) / 2`.
* **Search.** Segments are tried longest free run first, where the free run is the part
  outside every neck-down courtyard (BGA fields are never meandered; necked-down tracks
  are skipped).
* **Skyline bumps.** On each segment the free height is measured on both sides every
  `s/4` along the run: the highest leg of the member's width that clears other nets'
  copper, keeps the self-coupling gap to the net's own copper and stays out of neck-down
  courtyards and the edge clearance (binary search on the height, up to `max_amplitude`,
  3 mm by default). A bump whose legs stand at columns `i` and `i + s` can be as high as
  the lowest free height between them. A dynamic programme over the columns picks the
  bumps of greatest total gain, on either side, with a straight run of at least `s`
  between consecutive bumps. So a bump can rise into a neighbour's bump or between its
  legs, where a uniform accordion finds nothing. The fewest, tallest bumps covering the
  need are kept (ties: nearest the middle of the run) and levelled to the lowest common
  cap whose gain still covers the need, so the result lands on the target. The exact
  polyline is clearance-checked; a bump that fails on its own (a narrow obstacle between
  samples) is dropped and the rest re-selected.
* **Uniform fallback.** When the skyline places nothing, the earlier accordion search
  runs: amplitude caps from `max_amplitude` down by 3/5, under each cap the fewest cycles
  that fit; centred in the free run first, then hugging either end; both sides. This is
  the path that can shove neighbours (below). Bumps as low as `2c` are allowed so small
  residuals are trimmed, but a member whose remaining need is under half the lowest bump's
  gain is left as it is (the bump would overshoot by more than it leaves short).
* **Order.** Each pass tunes the members largest need first, so the members furthest
  from the target claim the room beside them before members already near it (which fit
  in small bumps) take it.
* **Shove for room.** If only other nets' unfixed tracks block a meander, they are shoved
  aside; the shove is kept only if the meander then fits and every other group member stays
  at most `target + tolerance/2` (shoved tracks get longer). Members matched earlier
  therefore stay matched and the target never moves. Up to three passes let a member left
  short retry after its neighbours have moved.
* **Coupled pairs.** A pair is tuned as one ribbon. The accordion is built on the
  centre-line (on the grid, `⌊k/2⌋` steps from P) and offset to both legs with
  `offset_exact`: each segment's offset line is shifted by whole grid steps along its
  normal, rounded away from the centre-line, and consecutive lines are intersected in
  integers (exact, since an accordion only turns by 45°). The legs therefore stay
  octilinear, on the grid and never closer than the pair gap. Each cycle turns left and
  right equally, so both legs gain the same delay and the pair's own skew is unchanged.
  Pairs use the skyline too: the probe is the centre-line leg with the footprint of both
  legs, the pair's two nets count as its own copper, and the levelled bumps are offset to
  both legs before the exact check.

### Length windows (`tune::tune_length_windows`)

A KiCad `length` rule is an absolute window on routed length (copper plus the via barrels
traversed), not a delay and not relative to a reference, so it is kept apart from match
groups (`Board::length_windows`) and measured in millimetres (`delay::length_windows`).
After the match groups, every net under its window's minimum is lengthened with the same
accordions, pairs as pairs (both legs together, skew unchanged). The tuner works in delay,
so the missing length is converted on the slowest layer the net runs on: the length added
is then at least what is missing, and over by at most the layers' velocity ratio. The aim
is a little inside the minimum (an eighth of the window, at most 0.25 mm), not the middle:
copper is not added without a reason. A shove made for it may not push another window net
past its maximum. The match-group tuner will not add a bump that overshoots its target by
more than it leaves short; a window has room above its minimum, so a net left short is
asked for more (2×, 4×, 8× on a board clone) and the result kept when the net lands inside
the window (on the KVM bridge this brought the last pair in, 86.4 → 88.4 mm for a 87.1 mm
minimum). A net over its maximum is left alone and reported; only routing can shorten it
(pairs: the length repair of §B).

### Post-route optimisation (`router-engine/src/optimize.rs`)

* Unfixed vias that connect copper on at most one layer are removed (never ground or plane
  nets, whose lone vias are deliberate stitching / plane drops).
* 90° corners between two unfixed tracks of the same width with no via or pad at the corner
  are mitred: a 45° chamfer of up to 3 widths and under 45 % of either track, halved down to
  `w/2` until it clears.

DRC runs afterwards in the CLI as always; every placement was probed with
`Board::clearance_conflicts`, so tuned and optimised boards stay DRC-clean.

### Results and known limits

* (Without delay-aware routing, §E.) Byte lane 0 of the synthetic board routed on its own: spread 53.7 ps → 0.4 ps
  (tolerance 5 ps), 9 members meandered, DQS0 still at 0.00 ps pin-to-pin skew, DRC-clean.
  On the DSN fixture lane 0 goes from 38.4 ps to 1.3 ps (tolerance 5 ps), and the `.ses`
  stays on the design's 0.1 µm grid.
* Measuring skew pin to pin exposed 24 ps between the legs of the synthetic board's USB
  pair, which routes uncoupled. It is now serpentined to 0.00 ps; the DDR pairs stay at
  0.00 ps after their phase bumps.
* (Without §E.) On the fully routed synthetic board the U1–U2 corridor is a bundle at about 0.4 mm pitch
  whose neighbours are members of the same groups. They cannot be pushed past the target,
  and the bundle edges are locked or boxed in. Tuning shrinks lane 0 from 55 to 40 ps and
  lane 1 from 124 to 117 ps, and leaves the address group at about 106 ps. Lane 1's target
  is also set high by the DQS1 pair's detour. Closing these needs delay budgets inside the
  router (route long members first, or reserve meander channels), not more post-route
  tuning.
* Shoved diagonals can pick up small 45° staircases (legal, but not pretty), and the
  shove does not yet move a differential pair as a ribbon.

## E. Delay-aware routing (`router-engine/src/elongate.rs`)

Post-route serpentines need free room beside each member. In a dense corridor there is
none, and the shove cannot make any: the corridor is full of router vias, stitching vias and
escape copper, which never move. Measured on the synthetic board, relaxing the meander
amplitude, the shove guard or the pair-leg rule changed nothing. So the router itself must
leave members near their group's target. That is what this stage does once plain
negotiation has converged.

**What sets the targets.** Lane 1's target (232 ps) is the DQS1 pair: its DRAM balls sit in
the DRAM's far column group, a coupled ribbon cannot thread the near group's via field
within the 1.2 mm uncoupled-breakout limit, so it goes over the top of the DRAM (32.8 mm
against 17.5 mm direct). The DQ members are 108–180 ps. Via barrels add 0–22 ps per
member depending on the layers used, and inner layers cost 15 % more per mm.

**Detours.** A short member's route outside the component courtyards (`E1 → E2`) is
replaced by 1–3 rectangular bumps on either side, inset from both ends, or by a single
waypoint on the ellipse with foci `E1` and `E2` (8 angles). Every point of that ellipse
adds the same length, so the waypoints reach free board space in any direction, where bumps
must find it right beside the run. A member short by tens of ps needs 10 mm or more of extra
track, which bumps can only find inside a packed corridor. Their height
starts from the length the shortfall is worth at the member's ps/mm and is refined from the
measured result (obstacles and vias make legs longer than planned). Each leg between
waypoints is an ordinary A* search that keeps `meander_gap_multiplier` widths from the
member's earlier legs and turns by at most 90° where it continues the previous one. Corners
are chamfered as the optimiser would, so a later `--optimize` takes nothing back (unchamfered,
mitring removed 8 ps from some detours). Delays are whole-net and exact (escape copper,
via spans), the same numbers `net_delays` reports. A member aims at `target − tolerance/2`
and may never pass `target − tolerance/10`: an overshoot would raise the target for the
whole group.

**Negotiated, then greedy.**
1. Short members re-route inside PathFinder. Each pass, a member takes the cheapest of
   its plain route and its detour candidates. A candidate's score is its A* cost (overlaps
   priced as usual) plus 3× the cost of the track length by which it falls short of the
   aim. Other nets negotiate around the detours. Members that set or already meet their
   group's target are frozen meanwhile; without that, re-routed pairs came out longer and
   the address target jumped from 177 to 237 ps. Shapes are cached per member, with a full
   shape search every fourth pass. If the stage cannot converge it is abandoned.
2. Members still short try conflict-free detours, largest shortfall first, for up to three
   rounds: bumps at several insets and partial heights (so a bump can nest inside a
   neighbour's), then the ellipse waypoints. Candidate shapes are evaluated in parallel (`rayon`); results are
   deterministic.

When phase bumps no longer fit next to a pair's fanout exit (other members' detours may
take that room), single-ended serpentines on the shorter leg make up the rest of the
pin-to-pin skew.

**Tried and dropped.** Reserving meander room by widening short members' footprints
during negotiation (sized from the serpentine height each would need) made every net
detour, the long ones and the references included: targets rose (lane 1 from 232 to
312 ps) and spreads grew.

**Results** (full synthetic board, fanout → route → optimise → tune; ps outside tolerance
summed over all members, members outside in brackets):

| Group | without detours | with detours |
|-------|-----------------|--------------|
| Byte lane 0 | 56 (2 / 10) | 105 (4 / 10) |
| Byte lane 1 | 318 (7 / 10) | 41 (2 / 10) |
| Address / command | 382 (8 / 23) | 193 (6 / 23) |
| **Total** | **756 (17)** | **339 (12)** |

All pairs stay at 0.00 ps skew and the board stays DRC-clean, but routing takes about 11 s
instead of 3.3 s (release). Byte lane 0 routed on its own lands within tolerance during
routing (53.7 → 2.3 ps spread, 0.5 ps after the tuner).

With ellipse waypoints (and the pair-aware fanout, which removed the DQS1 detour), the
full board ends at 122 ps outside tolerance in total, down from 339: byte lane 1 is
within tolerance (2.6 ps spread), byte lane 0 is at 43 ps and address / command at 78 ps,
in 14 s.

**Priority by need.** The members left over after that (DQ6, A10, A4) sat mid-bundle
beside members of their own groups that needed far less length (DQ4 beside DQ6, A0 and
BA1 around A10). Those neighbours had taken the free room with their own detours, so the
room the needy members could reach was gone. Now a member's searches in the negotiated
stage pay `pf_scale = clamp(tolerance / shortfall, 0.1, 1)` of the present-overlap price:
the member furthest from its target crosses a neighbour cheaply, and the neighbour, which
pays full price for crossing it, moves or shrinks its own detour. A member whose every
candidate (plain route included) would overshoot its ceiling, because it was pushed
around, re-routes its plain route at top priority instead. An overshoot would raise the
whole group's target (on the DSN fixture it raised lane 0 from 152 to 166 ps, and every
other member followed).

With both changes and the skyline tuner (§D), the full board ended at 11 ps outside
tolerance in total (from 122): byte lane 1 and address / command within tolerance, and
byte lane 0 within except for its DQS0 pair (16 ps short). The cost was 33 more vias
(161 → 194; detours change layer to reach free room).

With pair vias and pair-only breakout pricing (§B) the pairs take other routes, and the
board ends at **8 ps outside tolerance**: DQS0 now meets its target, byte lane 1 is exact,
DQ4 is 5.7 ps beyond lane 0's tolerance and A6 2.3 ps beyond the address group's (192
vias, 19 s). The synthetic board is sensitive here: keeping on trying layers while a
pair's breakouts were contended gave 149 ps, and no pricing of breakout overlaps at all
left one connection unrouted.

**Pair detours, tried and dropped.** The ribbon search can pass a waypoint (a visited
flag in the search state, goals accepted only after it), so short pairs were given
detours through waypoints on an ellipse around their ends, as single-ended members are:
* *Negotiated* (each pass the cheapest of the plain ribbon and 8 waypoint candidates):
  pairs already pay 0.3 of the overlap price, and with the delay priority on top they
  pushed through the corridor. The delay stage stopped converging, the address group lost
  A10's detour (8.8 → 76 ps spread), and routing took 42 s instead of 14 s. CLK0, 83 ps
  short, never needed it: the tuner's pair accordions reach its target.
* *Greedy, conflict-free* (after the other stages): on the synthetic board every DQS0
  candidate overlapped 14 to 30 other items, and the detours overshot badly (aiming
  for 129 ps, they came in at 150 to 200 ps): a 0.6 mm wide ribbon weaves a long way to
  reach a waypoint in a dense corridor.
* *Denser phase bumps* (chamfered rectangles: 1.5× the gain in under 2/3 of the run of a
  trapezoid): DQS0's are held low by a neighbour 0.5 mm away, so it still needed six, and
  no benchmark number moved.

**Limits.** DQS0 is a pair, and pairs get no delay goals while routing. On the routes
above it happens to meet its target, but nothing ensures that: when its phase bumps (each
at most 3 widths high, so about seven of them) cover most of its coupled run, no straight
coupled section long enough for the tuner's pair accordion is left. Next steps:
give pair jobs delay goals (a ribbon detour) and plan phase compensation more compactly.
The detours themselves are long single loops where a designer would use serpentines.
Planning a whole bundle's bumps together (nested, from the outside in) would use less
room.

The tuner's pair accordions first only accept a size that lands within target +
tolerance/2 (the same guard as shoves made for meanders), then one within target +
tolerance: their step is coarse (minimum height, grid rounding).

## F. Search guides (`router-engine/src/guide.rs`)

A lattice A* with a straight-line heuristic spends its budget in pockets behind large
obstacles: board cutouts, connector key slots, long rows of pads. It also stalls in
heavily negotiated areas, where PathFinder's history makes each step cost many times
what the heuristic expects. On the KVM boards (two 1 mm card-edge connectors with a key
slot beside the fingers), a ribbon search used to cross the 64 mm corridor in a few
hundred expansions, then flood the area next to the target connector until its budget
ran out.

A guide is a coarse grid over the board (0.5 mm cells or more, at most 40 000 cells):

* **Mask.** Per (layer, radius), whether a conductor of that radius fits at each cell
  centre. Only fixed copper and the board outline count, so masks are cached for the
  whole routing run. Unions over layers serve searches that may change layer.
* **Scale.** Per layer and cell, 1 + the mean congestion history of the lattice nodes in
  the cell, refreshed once per negotiation pass.
* **Field.** Per search, a Dijkstra from the goal cells over mask and scale. Blocked
  cells cost 8×, not ∞, because a narrow passage can fall between cell centres. Goal
  cells are seeded with each goal's own finishing estimate, so the heuristic stays
  informative inside the goal region.

Ribbon searches always use a guide. Single-ended searches use one only after a job has
failed from both ends: a guide overestimates near blocked cells, which can buy speed at
the cost of path quality. On the BGA board that cost showed up as a 20 mm detour of one
USB leg.

## G. Pours (`router-core/src/fill.rs`)

A zone is an outline; its copper is whatever the EDA tool pours inside it around every
other net. Connectivity used to trust the outline: any pad of the net inside it counted as
joined. Read with their designers' routing the real boards agree with that. Routed by
oxide-route they did not: tracks laid across a pour sever it, pads end up on slivers or
on no copper at all, and the ground net was open on six of the seven real boards in the
bench while the report said complete.

* **Fill.** `Fill::of(board, area)` rasters the zone at 0.1 mm. A cell is copper when its
  centre is inside the outline, outside the cut-outs, and at least the pair's clearance
  plus half the minimum track width from every other net's copper on the layer (so a pour
  of minimum width fits there); holes and board cut-outs block it too. Long tracks are
  cut into 1 mm pieces so only cells near the copper are tested exactly. Cells are
  labelled by 4-connected piece.
* **Islands.** `net_islands` pours every zone of the net and joins the items each piece
  reaches (a cell centre within three quarters of a cell of the item, so a track thinner
  than a cell still meets the cells it runs through). Pieces no item reaches are copper
  the EDA tool would remove, and are left out; a zone nothing reaches stands as its
  largest piece so it can still be connected. Plane layers are not poured: they join
  everything on them, as before.
* **Planning.** The router plans on `planning_islands`, which leaves out zones on
  routable layers: a pour there is cut up by the routing that follows, and a pad that
  counted on it can be boxed in with nothing left to connect it (on the dial-me-spinner
  main board 38 such repair connections failed and took 5 minutes to fail). Every pad of
  a zone net therefore gets a connection in the main negotiation, where everything can
  still move: a via to a plane where there is one, a track otherwise.
* **Repair.** After routing, nets with zones are judged again on the board as it is
  (`pour_repairs`, 3 rounds): what is still loose is routed with the pours counted
  (`trust_pours`), each area target being one piece of a pour. A route that starts from
  a pour starts at a point on the piece (`Fill::anchor`); starting at the middle of the
  zone's outline, as the outline model did, "connected" an isolated pad with a 50 µm stub
  in the middle of the board.

## H. Impedance (`router-core/src/impedance.rs`)

Closed-form impedance formulas, the IPC microstrip/stripline approximations in
particular, are sensitivity tools: Bogatin (*Signal and Power Integrity — Simplified*,
3rd ed., §7.16–7.17) shows them 10–25 % off a field solver away from 50 Ω and says a
stack-up is signed off with a 2D field solver. Effective Dk, which sets delay, is likewise
only available from a field solution once mask, unlike prepreg and core, or copper
thickness come in (§5.8). So oxide-route solves the cross-section.

* **Model.** Dielectric slabs over a reference plane at `y = 0`, an optional plane on top
  (stripline), rectangular conductors. The domain extends 25 dielectric heights past the
  conductors (open top for microstrip); the far boundary is grounded.
* **Mesh.** A tensor grid with a node on every interface and conductor edge, cells
  growing geometrically (ratio `r`) from `feature / divisions` at each of them, capped
  at twice the dielectric height so cells stay near square.
* **Solve.** Laplace's equation `∇·(ε∇φ) = 0` with linear finite elements, which on a
  rectangular grid is the five-point stencil with each cell's permittivity; the system is
  solved by conjugate gradients with an SSOR preconditioner on a padded grid (ghost
  nodes, no bounds checks). `C = Σ ε (Δφ)² / V²` over the edges. The energy is
  variational: with the conductor potentials fixed it is an upper bound on C, and its
  error is second order in the potential's, which is why the impedance comes out slightly
  low and converges smoothly.
* **Results.** One solve with the dielectrics (C) and one in vacuum (C₀):
  `εeff = C / C₀`, `Z₀ = 1 / (c √(C C₀))`, delay `√εeff / c`. A symmetric pair is solved
  at (+1, −1) V and (+1, +1) V, giving the odd and even modes; `Zdiff = 2 Z_odd`,
  `Zcm = Z_even / 2`.
* **Accuracy.** Checked against the exact zero-thickness forms (Cohn's stripline,
  `Z₀ = η₀/(4√εr) · K(k)/K(k')`, `k = sech(πw/2b)`, and his edge-coupled stripline even
  and odd modes, with K by the arithmetic-geometric mean) and Hammerstad & Jensen's
  microstrip (itself ≈0.2 %): within 1 % on the fine mesh, where the r^-½ field
  singularity at a zero-thickness edge makes the error O(h). Real traces (35 µm copper)
  have only the corner's r^-⅓ singularity: the default mesh (divisions 20, ratio 1.2) is
  0.2–0.3 % low against a very fine one, at ≈0.1 s per solve; searches run on a coarser
  mesh (≈0.6 % low) and report on the default; Dk_eff needs only a 5-division mesh,
  because the two capacitances' errors cancel in their ratio (±0.05 %). Fabricators
  quote ±10 %.
* **Which planes.** A trace's references are the nearest plane layers above and below
  (`Plane` / `Mixed`, or its own `reference_plane`); signal layers in between are
  dielectric. A plane on one side only makes an embedded microstrip (dielectric, then mask
  and air, on the other side). A stackup that declares no planes at all, which is how
  KiCad boards arrive unless `--infer-planes` is given, uses the adjacent copper on both
  sides, as a fabricator's calculator does.
* **Synthesis.** Width and gap searches are regula falsi on `ln w` (impedance is close to
  linear in it), bracketed from a closed-form guess; a solve at the 10 µm / 5 mm limit
  settles reachability at once, since impedance is monotonic in both. A sidecar class
  with `impedance_ohm` / `diff_impedance_ohm` gets its width (from Z₀) and gap (from
  Zdiff at that width) solved on every routable layer, over the fab minimums; a gap the
  fab cannot make is held at the minimum clearance and the width solved for Zdiff
  instead, so the differential target wins. Values given for a layer in the sidecar are
  kept. Compromises are warnings.
* **Report.** `load --impedance` (`impedance::class_report`) lists every class in use on
  every routable layer: width, Z₀, εeff, ps/mm, and for pair classes gap and Zdiff,
  flagging targets missed by more than 10 %.

Not modelled: etch trapezoid, conductor and dielectric loss (impedance at high frequency
is the lossless value), glass-weave skew, a reference plane narrower than about three
dielectric heights beside the trace (Bogatin §7.17: the impedance drifts by more than 1 %
below that), and coplanar ground (pour beside the trace).

## I. Current-carrying width and the narrow fallback (`router-core/src/current.rs`)

**Width for a current.** IPC-2221 fits a trace's temperature rise to its current and
cross-section: `I = k · ΔT^0.44 · A^0.725` (A in mil², ΔT in °C, `k` 0.048 for outer
layers, 0.024 for inner ones, which shed heat about half as well). Solved for `A` and
divided by the layer's copper thickness, it gives the width; 1 A at a 10 °C rise on
35 µm copper needs ≈0.30 mm outside and ≈0.78 mm inside. IPC-2152 replaced it with
measured charts that credit planes and board thickness, but those are charts in the
standard, not public formulas; IPC-2221 is their conservative side (it asks for wider
traces), so a width sized here is safe. (Summarised from the IPC-2221 section of Sierra
Circuits' *IPC Standards Handbook*; see also their *Trace and Space Handbook* on IPC-2152.)

A sidecar class with `current_a` (and `temperature_rise_c`, default 10 °C) is widened on
every routable layer to what its current needs; this wins over an impedance target (a
warning says so).

**Narrow fallback.** A class may declare how narrow it can go: `min_trace_width` (KiCad's
`track_width` `min` when the rule also has a larger `opt`, or the sidecar's
`min_trace_width_nm`). DRC enforces that minimum instead of only the fab minimum. A
single-ended connection whose search fails at the class width is searched again at once
at the class's narrow width, `max(min_trace_width, current need, fab minimum)`, and keeps
it for the rest of the run (`ConnReport::narrowed`). The whole connection goes narrow, not
only the tight stretch: per-segment widths would make the search state depend on the
width chosen, which the lattice search and its caches do not model. Pairs are never
narrowed (their width is their impedance). Shove may move a narrowed track (its width is
legal), and pin-entry necks stay at or above a declared minimum.

