# Architecture and generality

oxide-route is BGA-first, but the goal is a router for any circuit board. This page
describes how the code is layered so that new board types, file formats and routing
stages slot in without rewrites. It also lists the known gaps, ranked, with the plan for
each. Keep it current: when a gap closes, move it to "Closed".

## Layers

```text
front ends            board model (router-core)              stages                     back ends
-----------           ------------------------------         --------------------       -----------
Specctra .dsn  ─┐     Board: i64 nm, y up, slotmap arenas    router-bga fanout (opt.)    .ses (DSN)
KiCad .kicad_pcb┼──▶  stackup, rules per (class, layer)  ──▶ PathFinder routing      ──▶ .kicad_pcb
constraints.toml┘     pads, tracks, vias, zones, keepouts    delay detours (opt.)        SVG
                      pad links, diff pairs, match groups    tuner / optimiser (opt.)    JSON reports
                      exact Shape = core ⊕ radius            DRC (shared clearance rule)
```

* **One board model.** Every front end produces the same `Board`, and every stage reads
  and writes only that. Nothing downstream knows whether a board came from Specctra or
  KiCad. A new format (Altium ASCII, IPC-2581, ODB++) is a new front end and back end.
* **One geometry primitive.** Every piece of copper is a `Shape` (point, segment or simple
  polygon core, Minkowski-inflated). All clearance questions reduce to one exact `i128`
  predicate, shared by routing probes and DRC.
* **Stages are optional.** BGA fanout, delay detours, the tuner and the optimiser are
  separate passes over the board. A board without BGAs or match groups skips them; nothing
  in routing assumes they ran. `router_pipeline::Pipeline` runs them in order: the CLI,
  `bench` and embedders build one (built-in stages take the engine's own options, a
  custom `Stage` can go anywhere, an `Observer` sees the board after each stage), so the
  order and the routing lattice the fanout and the router share are decided in one place.
* **Rules are looked up, never cached.** Width, clearance and diff-pair gap come from
  `(NetClass, LayerId)` on every probe, so mixed microstrip/stripline stackups work and
  front ends only fill the rule tables.

## Concepts that make general boards work

| Concept | Where | Notes |
|---|---|---|
| Cut-outs | `Zone::holes`, `Keepout::holes`, `Shape::within` | Zones and rule areas with holes, as KiCad stores them (further polygons after the outline). Kept at the area level so every copper shape stays one inflated simple core. |
| Pours | `fill::Fill`, `connectivity::net_islands` / `planning_islands`, `RouteOptions::trust_pours` | A zone is rastered around other nets' copper and split into pieces; an island holds the pieces its items touch. Planning does not count pours on routable layers (routing cuts them); judging the result does. |
| Copper zones | `Board::add_zone`, `Board::copper_areas` | Pours and plane areas of one net on one layer. They are connectivity, not obstacles (the EDA tool refills them). A whole-layer plane (`Layer::plane_net`) is one big area. |
| Zone-aware connectivity | `connectivity::net_islands` | Items touching an area of their net join one island; areas nobody touches are islands of their own. |
| Area targets | `access::AreaTarget`, A* goals | A connection to a zone may end anywhere inside it: on a routing layer by reaching it, on a plane layer by dropping a via inside it. Nets with zones or planes are routed like any other. |
| Internally linked pads | `Board::link_pads` | Pads joined inside the part (KiCad jumper pad groups, flow-through ESD parts, net ties) need no copper between them. |
| Width semantics | `Rules::class_width_is_minimum` | Impedance-controlled designs enforce class widths. KiCad treats them as defaults, so only the fab minimum is enforced. |
| Pin-entry neck-down | `access::pin_necks` | With default-width semantics, a track may narrow to a pad's width close to a pad narrower than its class width (power into fine-pitch parts). |
| Neck-down regions | `Rules::neckdown`, BGA courtyards | Fine-pitch BGA fields allow narrower widths and clearances. |
| Keepouts | `Keepout { kind: All / Track / Via }` | Rule areas, NPTH holes (with hole clearance), interior board cutouts (with edge clearance), copper graphics without a net. |
| Lock states | `FixedState` | Imported locked routing is `UserFixed`; routers only move `Unfixed` copper. |
| Search guides | `guide::Masks`, `Env::masks` | Coarse cost-to-go fields (fixed copper, outline, congestion history) steer searches around cutouts and congested pin fields. Always on for pair ribbons; for single-ended searches only after a job failed from both ends. |
| Verified pair ends | `pair::ribbon_on` | A ribbon end counts only once its breakouts are routed. Ends are priced on length, vias, pin-to-pin skew and `max_uncoupled_length`, so pairs can change layer through breakout vias at either end. |
| DRC checks | `drc::CHECKS`, `drc::DrcOptions`, `Board::drc` | The hard checks (clearances, widths, vias, holes) always run and decide whether a board is clean. Every other check is a `fn(&Board) -> Vec<Violation>` in `drc::CHECKS`, in the module of its concern (`drc/power.rs`, `fab.rs`, `signal.rs`, `planes.rs`, `flex.rs`); checks run in parallel and keep table order in the report. A sidecar `[drc]` (`skip`, `as_errors`) or the CLI's `--drc-skip` / `--drc-error` turns a check off or makes its findings violations. |
| Routing preferences | `prefs::Preferences`, `prefs::TERMS` | Soft costs on a move (edge margin, mixed-signal sections, flex bends, decoupling drops, crosstalk, fibre weave): one term function each, multiplied in table order. A new preference is a setting in `Preferences` (filled per job by `for_job`) and a term appended to `TERMS`; it never forbids a move, so routes stay DRC-clean. |
| Pair vias | `pair::pair_via_legs`, `RouteOptions::pair_vias` | A coupled ribbon changes layer mid-route: both legs fan out at 45° to two vias at the pair clearance and back in on the new layer, mirrored, so no skew is added. Lets one ribbon hop over another (long connector-to-connector buses). |

## Real-board scorecard

Nine boards from two KiCad 9/10 projects (`tyevco/dial-me-spinner`,
`tyevco/prettycoolboards`), read by the native KiCad reader. Each board was first read with
its own routing: every one is fully connected and DRC-clean, except pads the designer put
on the board edge on purpose. Then all routing was stripped and the board re-routed from
scratch (`load --strip-routing --route --optimize`, release build):

| Board | Layers | Connections | Open nets | DRC | Vias (orig → ours) | Track length mm (orig → ours) | Time |
|---|---|---|---|---|---|---|---|
| dial-me-spinner main (209 parts) | 4 | 516/516 | 0/120 | clean | 366 → 469 | 2570 → 2204 | 4 s |
| dial-me-spinner bench_display | 2 | 117/117 | 0/31 | clean | 277 → 140 | 1315 → 1192 | 2 s |
| dial-me-spinner base | 4 | 64/64 | 0/15 | clean | 123 → 64 | 665 → 464 | 0.4 s |
| dial-me-spinner bench_nfc_base | 2 | 20/20 | 0/6 | clean | 121 → 0 | 92 → 90 | 0.4 s |
| caliper slider (135 parts) | 4 | 376/377 | 0/82 | clean¹ | 553 → 578 | 3423 → 2987 | 24 s |
| kvm bridge | 6 | 162/162 | 0/34 | clean¹ | 718 → 227 | 3347 → 2822 | 97 s |
| kvm bridge, planes kept (`--infer-planes`) | 3 | 168/168 | 0/34 | clean¹ | 718 → 311 | 3347 → 2805 | 329 s |
| kvm bridge-hop | 6 | 162/162 | 0/34 | clean¹ | 1337 → 211 | 9747 → 9625 | 93 s |
| kvm bridge-hop, planes kept | 3 | 168/168 | 0/34 | clean¹ | 1337 → 315 | 9747 → 9410 | 172 s |

Open nets are judged on poured zones (see "Pours" below), so a ground pad counts as
connected only if copper really reaches it. Connections are what the router planned:
every pad of a net with pours gets a connection of its own, which is why the counts and
the via counts are higher than a pour-trusting plan would give (the main board had 332
connections and 294 vias that way, with its ground net left open by the router's own
tracks). On the caliper slider one planned connection is not routed and the net it
belongs to is joined anyway.

¹ Plus the original's own intentional edge pads (card-edge fingers, mounting holes).
The KVM boards' differential pairs all route coupled on six layers (11 of 11 on both
boards, from 9 and 8 before pairs could change layer mid-route), phase-matched to under
1 ps. The original
routing is itself machine-made (FreeRouting plus the project's layout scripts), so it is a
reference to beat, not a hand design. It takes every pair up its finger's outer layer to
its own height, through vias, across the 64 mm on In3 and down again; oxide-route now makes
the same kind of move (a pair via, `docs/algorithms.md` §B) wherever the search prices it
best.

**Reference planes on the KVM boards.** The project's scripts keep In1, In2 and In4 as
solid GND, but the board file declares them `signal` layers under GND zones, so the table
above routes on all six layers. `--infer-planes` takes such layers (one board-sized zone,
no tracks in the design) as planes, which leaves three routing layers, the problem the
original routing solved. Both boards route completely that way too (168/168 connections:
every GND finger drops to the planes). The bench routes them as extra cases
(`<board>+planes`). The ground vias in the finger field cost the pairs room: bridge-hop
couples 10 of its 11 pairs, and the runs take 329 s and 172 s (length-repair rounds that
are rolled back). Before the budget fallback (`docs/algorithms.md` §B, PathFinder) the
bridge left 4 connections open and bridge-hop 1: connections whose finger exit was under
a neighbour's via ran out of search budget, held no route, and so nothing ever moved for
them. The inference stays opt-in until it has been tried on more designs.

**The KVM boards' own rules.** Both carry a `.kicad_dru`: per pair a gap range, a 48 mm
uncoupled limit and a 0.05 mm skew limit, and a length window per HDMI lane group
(13.2 mm wide). They are applied (gap 7 lists what is read): pairs are phase-matched to
the rule's skew (0.05 mm is 0.30 ps on the fastest layer), and the 16 lane nets are
measured against their windows after the length repair and the tuner. On six layers
bridge-hop has every net inside its window and the bridge 2. With the planes kept, 4
nets (bridge) and 12 (bridge-hop) end outside (gap 1).

**Pours.** A zone is poured before connectivity is judged (`router_core::fill`): rastered
at 0.1 mm around every other net's copper, with its cut-outs, and split into the pieces
that are left. A pad is joined by a pour only if a piece reaches it. Every board above,
read with its designer's routing, is still fully connected under that model, which is
the check that the model is not stricter than KiCad's own fill. Routed by oxide-route
with pours trusted as outlines, six of the seven had a ground or supply net open
afterwards (one or two open nets per board): the router's tracks had cut the pours and
left pads boxed in. So connections are now planned without counting pours on layers the router routes
on, and a repair round re-pours the finished board and connects what is still loose.

**Search speed.** Profiling the KVM bridge (callgrind) showed 85 % of a pass inside pair
searches, three quarters of that verifying ribbon ends (routing their breakouts), and 30 %
in board-edge tests that scanned every outline edge (a card edge with fingers has many).
Three changes left every result identical and cut the run from 66 s to 39 s (before pair vias):
* `Board::edge_ok` answers "inside the outline and at least `d` from every edge" from an
  exact index (`geom::EdgeIndex`: edges per row for the winding test, edges near each cell
  for the clearance);
* ribbon ends proven to have no breakouts (the first breakout ran out of states, not of
  budget, in both orders; congestion only prices moves) are remembered per pair job for
  the run (`pair::BreakoutCache`), since negotiation re-routes the same pairs every pass.
  Caching every failure, or reusing breakouts that still cleared, changed the results;
* once a pair has a route, the probes of further layers run in parallel, and the layer
  loop still stops where it would have.

**Optimiser speed.** On a real 6-layer board (signals re-routed with the rest held, and a
full re-route) the optimise stage took 191 s and 278 s, most of it pouring zones again
for every candidate change: the anchor-stub trim judged each candidate by the pour
warnings of every zone near it, both before and after, and the branch rejoin by the
whole board's layout rules. Four changes left every output byte for byte the same
(routed board, DRC report, fixture bench values):
* `Fill::slivers` placed each piece with no neck by its own scan of the whole raster
  (`Fill::anchor` per piece; a pour cut into hundreds of slivers scanned it hundreds of
  times): `Fill::anchors` places them all in two scans, and judges that only count use
  `Fill::sliver_parts` / `drc::layout::pours_count` (every piece has a place, so the
  counts are the same);
* `router_core::memo::with_memo` (around `optimize_on`) remembers each zone's pour and
  its pour warnings while everything they read compares equal in full (tracks and vias by
  id and value); a net's own copper never cuts its pour, so a change to that net's
  copper reuses the pour when its islands are judged again;
* `FillMask::patched` re-pours a raster only in the cells a change's voids reach,
  against every item near them, which is the whole re-pour cell for cell (unit tests
  compare it after hand-picked and random edits):
  `pours::PourCache` keeps each zone's raster for the board as it stands through the
  trim, and `dejog` re-pours its windows that way;
* `glob_match` (KiCad rule conditions, matched per item per raster) no longer allocates.

Per-candidate board clones stay: an undo that re-adds removed copper gives it new ids,
which changes iteration order and so the output. Optimise stage after: 10.5 s and
24.5 s; whole runs 225 s → 37 s and 751 s → 496 s (base and new run side by side on a
shared 4-core machine; the full re-route's routing itself, 468 s, is unchanged).

The via budget pass (`pathfinder::budget_reroute`) then took most of a partial run: about
550 s of 80 net tries, two thirds of it judging the 11 it kept (every zone poured again
per net beside the change, to find guarded thermal spokes) and a third searching, mostly
capped searches that ran out of expansions. Same output, byte for byte, with less work:
* `drc::thermal_pads` over the whole board is remembered per pour inside `with_memo`,
  which the router's settled-board passes now run in too, and nets judged on one board
  share one spoke guard (`drc::layout::nets_chain_rules`);
* the searches of one connection share what the space answers (`astar::Space`), and
  search states live in flat blocks per slot and via count (`astar::Tree`);
* board clones share arenas and index trees until one changes (`router_core::shared`),
  and the two boards a reroute is judged on are judged at once (`memo::join`).

CPU time of the whole partial run 742 s → 223 s (wall 1151 s → 382 s side by side on a
loaded 4-core machine), of the fixture bench 130 s → 70 s; the full re-route takes 765 s
of CPU. What is left of the pass is capped searches that end without a path (their
expansion count is part of the output, so pruning them would change results) and the
optimiser's shape passes run on both boards of each kept net.

The clean-joins stage then took 135 s and 112 s of the same two runs, most of it the
whole-board `drc::check` that judges each trial: the memo was the calling thread's, the
checks run on worker threads, so every check poured every zone again (twice: once for the
layout rules, once for the thermal pads). Same output, byte for byte, with less work:
* `drc::check` takes the caller's memo to its workers (`memo::handle`, `Handle::enter`);
  results two checks ask for at once are made once. A board's pads, nets, padstacks,
  keepouts and zones are compared by the identity of their copy-on-write arenas
  (`board::Design`), so a key costs only its tracks and vias;
* a pour the changed copper does cut is made from the most alike remembered one, poured
  again round what differs (`fill::Poured::patched`), and each zone's pour, warnings and
  thermal pads are made in parallel (`memo::par_map`);
* pieces are labelled by runs of cells instead of a flood from cell to cell
  (`fill::connected`), the erosion behind `PourSliver` works on whole raster rows,
  `route_legal` (behind `ExtraBends`) asks the spatial index for the net's copper near
  the route, and `fab_edge_clearances` measures only to edges near the item;
* the clean search keeps its states in flat arrays by lattice node, and the four price
  sets of one connection share what the board alone answers (`clean::Ground`); those after
  the first run in parallel and are judged in order.

The skew-rules and thermals stages, which judge the same way, run in a memo too. A random
edit test compares a remembered whole-board report with a fresh one (as do runs on real
boards). The clean-joins stage alone on the two routed boards: CPU 177 s → 37 s
and 125 s → 35 s, wall 29 s and 28 s with both at once beside a third run. In the
re-route's whole run the ground drops' slide went from 66 s to 16–25 s, the skew stage from
33 s to 10 s and the thermals stage from 52 s to 13 s, on a busier machine than the base's.
What is left of the clean stage is about half search (some searches run to their expansion
budget, which is part of the output) and half DRC; the routing itself is unchanged.

The via counts are not like for like: the originals include GND stitching fields, which
oxide-route does not generate (only per-class stitching next to signal vias). The table is
reproducible: `OXIDE_KICAD_BOARDS=<dirs> cargo run -p router-cli --release -- bench
--baseline bench/baseline.json` routes every board (plus the repository fixtures) and prints
connections, open nets, router-made DRC violations, coupled pairs, worst pair skew,
match-group miss, vias, length and time, with changes against the committed baseline.
`cargo test --release -p router-dsn --test kicad_external -- --ignored --nocapture`
checks the readers on the boards as designed.

## Known gaps, ranked

The long-term KiCad plan (a lossless project parser: `.kicad_pcb`, `.kicad_pro`,
`.kicad_dru` custom rules, `.kicad_sch`, library tables, in a `router-kicad` crate) is
tracked in issue #2. It closes gaps 4, 5, 6 and 7 below for KiCad designs.

1. **Differential pairs: tuning room, declared pair rules, reference planes.** Pairs reach a
   ribbon on any layer through breakout vias at either end, end selection is verified, and
   a ribbon can change layer mid-route through a pair via (see "Closed"). What remains:
   * Delay detours during routing only lengthen single-ended match-group members; a pair
     that ends up the short member of its group is lengthened by the tuner afterwards,
     which needs a straight coupled section. On the 0.65 mm byte lane DQS0, now coupled,
     ends 12 ps short of the lane's target after one accordion cycle. Tried and dropped
     (see `docs/algorithms.md` §E): ribbon detours through ellipse waypoints, negotiated or
     conflict-free; denser (rectangular) phase bumps; and lengthening short pairs first
     (phase-match and accordion the pair on a scratch board without the single-ended
     routes, take that as its route, re-negotiate what it overlaps: at 0.65 mm it gained
     one cycle and the board did not settle around it; where the escapes leave a lot of
     skew, the phase bumps take up the whole coupled run and no accordion fits even on an
     empty board). *Plan:* take the skew out where it arises (equal-length pair escapes in
     the fanout), so the coupled run stays free for an accordion.
   * Delay detours are single long loops (often with a layer change) where a designer
     would use serpentines, and cost vias. *Plan:* nested bump planning per bundle.
   * The KVM boards' `+planes` variants (one routing layer fewer) route every connection
     again: bridge+planes couples 11/11 pairs, bridge-hop+planes 10/11. Two changes did
     it: a pair's ribbon search budget now grows with its retry ladder (it was capped
     below the single-ended budget, so retries never gave the ribbon more room), and
     jobs given up before the board settled get a transactional second chance once it
     has. What is left: one uncoupled pair on bridge-hop+planes, and its length windows.
   * Delay matching on the synthetic board is sensitive to negotiation order. Coupling its
     name-found USB pair (at the class clearance, `NetClass::pair_gap`) first left DQ4 on
     the direct F.Cu run between U1 and U2, 61 ps short; detour legs searched with a
     quarter of the budget (was a sixteenth) and lower partial bumps found it room again
     (11 → 1 ps outside tolerance, 4/4 pairs coupled, route time 20 → 35 s), but the
     result still moves with that budget. *Plan:* let a short member leave a congested
     layer for its detour.
   * Pair legs can carry unequal via counts (reported as `leg_vias`): where a pair's ends
     are crossed, one breakout hops a layer (DQS0 on the synthetic board: 3 and 1).
     Rejecting such candidates or pricing them did not help (see
     `docs/reference-coverage.md` §3). *Plan:* uncross ends with a pair via on both legs.
   * Pair vias carry no return vias of their own: stitching is per class
     (`require_stitching_via_radius`), as for any router via. Stitching vias are placed
     only where a via changes return plane (`Stackup::shares_return_plane`), but the
     search still prices every change as if it did: pricing only plane changes made layer
     hops cheap and the synthetic board's delay stage worse (2 → 71 ps outside
     tolerance). A change between planes of different nets (GND to power) needs a
     stitching capacitor, which is neither placed nor reported. Changes are taken on
     axis-aligned headings only, and a ribbon still starts and ends on one chosen layer.
   * Length windows (KiCad `length` rules) are met from below by the tuner and from above
     by the length repair (`docs/algorithms.md` §B): a pair that comes out over its
     maximum is re-routed with a bounded search once the board has settled. On six
     layers bridge-hop meets every window and the bridge has 2 of 16 lane nets outside;
     the bound counts pair-via barrels as the window does. With the planes kept the bridge has 4 of 16
     lane nets outside and bridge-hop 12 (three layers force long climbs, the ground vias
     every finger now needs take room, and the repair rounds that would shorten the
     routes lose a connection and are rolled back). Single-ended nets over their maximum
     are not repaired.
     Tried and dropped: ranking a pair's candidate layers on length over the ceiling
     (a length flaw outranked overlap cost: bridge-hop with planes kept lost a connection
     and two coupled pairs); bounding every pair's search from the start (pairs pack onto
     the same short corridors: more nets outside on the bridge and two pairs uncoupled
     with planes kept, though bridge-hop with planes kept met every window); restarting
     the present factor for the repair (both planes-kept boards got worse); cheaper
     repair rounds (present factor 2 and 1 after 16, 8, 4) on bridge-hop with planes kept:
     at 1 the four H1 pairs fit to within 1.4 mm, but two connections are lost, and
     settling the round with more passes (lost jobs included) loses seven and uncouples
     five pairs. The short corridors the H1 lanes need are the room the other nets use.
     *Plan:* give
     a bus its corridors up front (the coarse global pass of gap 2), so that length is
     decided before the detailed search.
   * Inner layers a design keeps as solid reference planes are often declared `signal`
     with a board-sized zone. They are routable unless `--infer-planes` is given. The KVM
     boards route completely either way (see the scorecard). *Plan:* make the inference
     the default once it has been tried on more designs, and model splits (return-path
     cost) instead of all or nothing.
   Comparing up to three layers per pair route costs time (the probes are searched in
   parallel now). Probing only when a pair overlaps another pair did not converge on the
   KVM bridge: a pair that ignores single-ended overlaps can pin a net that has nowhere
   else to go.
2. **Negotiation on long, dense buses is slow and may not converge.** The KVM boards are
   two 1 mm-pitch edge connectors joined pin for pin; bridge-hop has them 264 mm apart.
   Guides (above) stop the searches from flooding pin fields. Runs take 50 to 80 s over
   15 to 25 passes. Long single-ended routes still exhaust their budgets in the crowded
   passes; the capped-price fallback keeps them routed, but every such search is paid for
   twice. Most of the time goes into the 11 pairs, which are re-routed in most passes.
   *Plan:* a coarse global pass
   (channel assignment on the guide grid, like the BGA MCMF escape) whose corridors bound
   the detailed A*; job-level parallelism with `rayon` on board snapshots.
3. **One uniform lattice.** The lattice is now aligned to the finest BGA (its pitch divides
   the array's half pitch, ≤ 0.2 mm; see `docs/algorithms.md` §A), which routes the
   synthetic board at 0.8, 0.65, 0.5 and 0.4 mm pitch DRC-clean with every connection
   routed. It is still one lattice for the whole board, so a fine lattice costs search
   time everywhere: the 0.5 mm board takes 2 minutes, against 16 s at 0.8 mm. One
   alignment serves one array; a coarser array elsewhere is reached through doglegs, and
   where its own perimeter vias would trap an escape behind a gap the lattice has no line
   through, the fanout continues that escape into open ground (see "Closed"). One pair on
   the full 0.65 mm board keeps 14 ps of skew. *Plan:* a finer lattice
   only around fine-pitch parts (or gridless detail routing near pins), and a cheaper
   delay stage. Pins off the lattice (QFNs, QFPs, parts not on the aligned grid) are
   reached with doglegs and, where the next pad is too close for any dogleg, through the
   pad's own exit: straight along its long axis to just past the row (`Access::exits`).
   That works down to 0.4 mm-pitch QFNs on the KiCad boards; 0.35 mm BGAs and 0.3 mm
   WLCSP are untested.
4. **Holes are per area, not per shape.** Zones, copper areas and keepouts carry a list
   of cut-outs (`Zone::holes`, `Keepout::holes`): a pad inside a zone's cut-out is not
   connected by the zone, a route cannot end there, and copper wholly inside a rule area's
   cut-out is allowed (`Shape::within`, exact). `Shape` cores themselves are still simple
   polygons, which is all copper needs. A cut-out that is not a simple polygon is ignored
   with a warning, as is a Specctra `(window …)` that is not a polygon or rectangle. In
   a KiCad file a rule-area ring hugging the board edge is still applied as an edge
   clearance (indexed, exact).
5. **Pours are rastered, and only for connectivity.** A zone's fill is a 0.1 mm raster
   (`router_core::fill`): fine for deciding which pads a pour joins, not a geometry. No
   thermal reliefs or spokes, no minimum island size, no zone priorities where zones of
   different nets overlap (the starved-thermal check alone models reliefs, spokes,
   minimum width and priorities, exactly around each thermal pad), no `min_thickness` or zone clearance from the board file (the
   net class clearance plus half the minimum track width is used), and neither the board
   edge clearance nor rule areas that forbid only pours are applied to the raster. Plane layers are still ideal: a whole-layer
   plane joins everything that drops a via into it, however many antipads there are.
   Planning ignores pours on routable layers altogether, which costs vias where a
   designer would have relied on a pour between neighbouring pads. *Plan:* read the zone
   settings from KiCad, pour plane layers too, and let the negotiation keep a pour open
   (price a track that severs one) instead of not counting on it.
6. **Arcs.** Imported arcs become polylines and are written back as segments. The router
   is octilinear only.
7. **Rules coverage.** KiCad custom rules (`.kicad_dru`) are read for conditions over
   item `A` (`A.inDiffPair`, `AB.isCoupledDiffPair()`, `A.NetName ==`, `A.NetClass ==`,
   `A.hasNetclass`, `A.memberOfFootprint`, `A.Type == 'Pad'`, `A.Pad_Number ==`, under
   `&&` / `||` / parentheses) and `(layer outer|inner|"X.Cu")` scopes, with
   `diff_pair_gap`, `diff_pair_uncoupled`, `skew` (within pairs, or across nets as a match
   group), `length`, `track_width` and `clearance` (on pads: a clearance ring only other
   nets must keep out of; so does a pad's own local clearance). Courtyard and area
   conditions (`intersectsCourtyard`, `intersectsArea`) become per-rule neck-down regions
   (`NeckRegion`: only that rule's width / clearance, on its layers); `A.Type == 'Zone'`
   (with `A.NetName != 'X'`, `B.memberOfFootprint`, `B.Type == 'Pad'` or
   `B.hasNetclass`) becomes a pour clearance; `A.Parent == B.Parent` a same-part pad
   clearance; `hole_clearance` on footprints / pads (`A.NetName == ''` for pads without
   a net, `B.NetName != 'X'` exempting one net) rings their drills. Still not read: other
   conditions about `B` (class-to-class clearance), `hole_to_hole` /
   `courtyard_clearance` constraints (the `.kicad_pro` values are used). A clearance rule
   that is not understood and asks for more than any class gives is reported as
   `UNENFORCED CLEARANCE`. Hole-to-hole is checked (`Board::hole_conflicts`, DRC
   `HoleToHole`, the router's via probe) with `.kicad_pro`'s `min_hole_to_hole`; plain
   holes keep `min_hole_clearance`, and so do via and pad drills (DRC `HoleClearance`,
   router probes). Tentative same-net vias of different connections
   are negotiated apart (`SoftIndex::hole_clashes`), and a connection's own vias are
   checked against each other. `AB.isCoupledDiffPair()` clearance
   is the leg-to-leg clearance of the pair (`NetClass::diff_pair_clearance`). A
   `track_width` `opt` is the width and its `min` the narrow fallback; a min-only rule is
   not a fallback. Diff-pair *width* (separate from track width in
   KiCad) is not used. An mm intra-pair `skew (within_diff_pairs)` is phase-matched in
   KiCad's length model (copper plus the via barrels used, `drc::kicad_lengths`), and a
   cross-net mm `skew` group is matched in it by the tuner; DRC `SkewOutOfRange` checks
   every skew rule as KiCad does (a net's last matching rule only). The design's skew
   rules are KiCad's pass / fail, not an opt-in, so a run that routes, optimises or tunes
   runs the skew rules stage (`router_pipeline::SkewRules`, `--no-skew-rules` to skip; of
   the later stages only the pair limits stage below moves a pair): pairs the optimiser or
   tuner left outside their pair rule are re-phased, and
   failing lane groups are tuned, transactionally, never taking a pair within its
   `diff_pair_uncoupled` limit past it. That limit is the binding one on dense boards.
   On a real board's full re-route the parts of it were measured on fifteen
   pairs (10 to 24 mm uncoupled each, 12 mm allowed): per leg 1 to 7 mm at the pad
   ends, 1 to 6 mm round vias, up to 9 mm on phase bump slopes and 2 to 16 mm on the
   ribbon's own bends, a staircase of 40 to 113 turns a leg. So the stage first redraws
   such pairs with fewer turns and squarer bumps (`router_engine::respan`), which leaves
   the tuner coupled length and straight runs to work with. The pair turns the route
   stage slides out of vias and pads (`pair_anchors`) take away the side-by-side
   stretches near those vias, which the first form of the redraw needed: with both on,
   failing nets on that board went to 8 instead of 2. So a redraw may also start and end
   at side-by-side vias or pads drawn anew, is checked as one whole line (cut-short track
   ends used to refuse good ones), and is retried with one pair at a time another way
   instead of dropping the whole group; a bump that does not fit the uncoupled limit is
   tried as one trapezoid; and the coupled length freed goes on strict tees at pair ends
   last (`skew::clear_pair_ends`). There failing nets went from 24 before the stage to 2,
   pairs past the limit from 17 to 9 and strict tees at the end from 118 to 99, with no
   other kind up. What that left (one lane some 10 mm short in a corridor with no room for
   that much ribbon, and pairs with four to eight layer changes each, about 1 to 1.5 mm
   uncoupled at every pair via) only another route closes, and the pair limits stage
   (`router_engine::meet_pair_limits`, `--no-pair-limits` to skip) looks for it right
   after: the lane group's pairs together, or a pair alone, searched with its
   uncoupled copper priced and the plain nets in the way crossable, those then routed again
   round it. Item 13 has the numbers. `elongate::pair_detours`, which runs for such groups
   by default while the board negotiates, finds either no candidate or ones over 40 to 275 other items that do not converge; it also
   measures a `by_length` group in delay, not length, which changed nothing there when
   corrected. A pair
   outside its own mm limit inside a tight bundle (the neighbour pair at clearance on the
   far side) has no room for phase bumps or serpentines on its shorter leg either; at
   route time its length matching is then tried again without the per-layer delay bumps
   that lengthened the other leg.
8. **Return paths on imported boards.** KiCad has no stitching-via requirement per net
   class, so none are added by default; `--stitch-radius-mm` gives pairs and impedance
   classes one. Stitching fences or via shields are not generated.
9. **Writer scope.** The KiCad writer replaces all routing (imported arcs come back as
   segments) and leaves zone fills stale. Refill in KiCad after opening.
10. **Pours cut by routing.** Router tracks still cut pours: the pour repair reconnects
    islands of zoned nets afterwards, but routes are not priced for splitting a pour or
    splitting a pour while they are searched. Thermal spokes a pad cannot spare (it
    reaches its pour through no more than `min_resolved_spokes`) can be priced
    (`drc::SpokeGuard`, `--price-spokes`, taken once as routing starts), but that is
    opt-in: on a real board's full re-route it moved the negotiation enough to grow
    other warnings. Starved pads can also be repaired after routing (`--thermal-relief`,
    `router_engine::relieve_starved_thermals`: the blocking nets routed again with the
    spokes kept clear, transactional; a few pads per board), opt-in too since a kept
    reroute can still end with an extra bend once the optimiser has run. On by
    default instead, after every copper stage, the pipeline's thermals stage
    (`router_pipeline::Thermals`) repairs the finished board: `relieve_settled` routes
    the blocking nets again and optimises them, judged whole against `drc::check`
    (no kind may grow), then `stub_starved_thermals` lays a stub of the pour's net
    from each pad the run's copper still starves across its relief onto the pour,
    which KiCad counts as a spoke (held pours included: the stub only adds copper).
    On a real board this took KiCad's `starved_thermal` from 9 to 3 on a
    partial signal route and from 26 to 20 on a full re-route, no other KiCad or
    warning kind up. What is left is pads walled in by copper the stage may not move
    (pairs, nets with areas, held or locked copper, other pads), and a few pads where
    the check and KiCad disagree by a few µm or on a piece KiCad drops as an isolated
    island. A partial
    route (`RouteOptions::nets`) may not repair the nets it holds, so there the cuts are
    found after routing (`router_engine::held`: held zones rastered once without the
    routed copper, culprits by halving) and the cells they took are priced
    (`PourGuard`, `POUR_CUT_FACTOR`) in a reroute of the culprits, then of the whole run,
    kept only if nothing is lost; necks a route has no other way past stay cut.
    Traces that leave a supply pour in one piece but slot it are found by the
    `TraceInPour` check (`drc::pour_traces`: necks between the pour's own pads and vias
    narrowed under what the rail needs, or runs of 10 mm and more; ground pours are left
    out, as they are there to flow round traces). The pipeline's stage after the clean joins,
    `router_engine::leave_pours` (`--no-leave-pours` off), routes the flagged plain nets
    again round the pours, one at a time on the finished board, kept only with no DRC kind up,
    vias within budget and every other pour whole, also at the width the EDA tool fills to
    (a first version judged pours at the fab's minimum width only and left a ground pad
    behind a neck KiCad does not fill). A second version moved traces into the outer ground
    pours and cut them apart: their parts stay joined through the ground planes by their
    vias, so no count of islands shows it, but KiCad's fill of the largest back area fell from
    6047 to 3926 mm² on a partial signal route. Every pour is now also judged by its pieces as
    KiCad refills it (`router_core::pieces`), all kept reroutes together against the board as
    the stage began: no piece in two parts of 10 mm² or more, none materially smaller; a
    search that would cut one runs again with those places priced. On that
    real 6-layer board the findings go from 29 to 24 on the partial route (7 fewer before
    ground pours counted) and from 44 to 38 on a full re-route (as before), the
    millimetres of other nets in supply pours from 737 to 653 and from 642 to 548. KiCad's
    largest ground areas end at 6032 (back) and 3423 mm² (front, from 3382) on the partial
    route and slightly larger than before on the full one, in no more pieces; KiCad's DRC
    counts stay the same in every kind. The stage takes 30 to 36 s there on four cores (80 to
    130 s before), about 41 s on two. What is left has no way round
    within its via budget, would have ground pours wrap round more vias, or belongs to
    pairs and other nets it may not move. Pricing the pours during negotiation instead
    (twice a move's length) left the full re-route with about as many findings, more trace in the
    main supply pours, and more antipad webs, pour wraps and strict tees, so it is not
    offered. Bare necks are judged at the rail's class width: no current is solved for.
11. **Branched pairs.** A pair whose nets branch differently (unequal connection counts,
    or branches that do not run side by side) is routed single-ended and reported so.
12. **Hole clearance in relaxed regions.** Where a neck-down clearance is far below
    `min_hole_clearance` minus a via's annular ring, vias need more room than the copper
    rule shows. Pair vias are spaced for it (each drill keeps the hole clearance from the
    partner's pad) and vias there are priced up (`HOLE_NECK_COST`), but via sites are not
    planned around it, so very dense regions can still plateau.
13. **Uncoupled length is measured, not budgeted.** `drc::uncoupled_length` follows
    KiCad's coupling model and warns (`PairUncoupled`), but while the board negotiates the pair
    search prices breakouts per end on its own geometry and does not budget the KiCad
    figure, nor the turns of the ribbon; the skew rules stage redraws pairs past the limit
    afterwards (item 7), and the pair limits stage routes again those still past it, with
    turns, breakouts and pair vias priced by what they leave uncoupled
    (`Tune::uncoupled_price`): both for pairs matched in length only. On a
    real board's full re-route it took eight pairs past their 12 mm (12.1 to 17.2 mm) and
    one lane 9.9 mm short of its group to two pairs and none (KiCad's own DRC agrees), every
    kept route found without moving a plain net, in about 7 minutes on two threads. One of
    the two left has pins 2.9 mm apart in its connector and four to five nets in every way
    found, one of which always ends thinner or too long; the other's good routes slot a
    supply pour. The stage itself lets no DRC kind grow, but the later ones settle plain nets
    round the new pairs: there four more nets ended over their via budget, and three
    tracks and a via lay nearer the edge than the fab likes. Run on the finished
    board instead, its first sweep kept one route where it keeps five here: the later stages
    have taken the room.
14. **Current on inner layers.** `--infer-current` draws every layer at the IPC width of
    an outer-only width rule's current (at most 3× the outer width) and falls back to the
    declared minimum where that does not fit; where the design carries such a current in
    pours, wide tracks crowd the board, so it stays opt-in.
15. **Neck regions in the router.** DRC relaxes a pair when either whole item touches an
    area or courtyard (KiCad); the router still needs both anchors inside, which is safe
    but gives away room beside large pads and tracks that only clip a region. Item
    semantics in the probes doubled the run time on a board with many courtyard rules and
    changed negotiation for the worse, so they wait for a cached region index. Two-item
    rules (`Rules::pair_rules`, pin-field rules over pads, vias and tracks) are DRC only
    for the same reason: relaxing probes against fixed copper alone lost connections and a
    coupled pair, since tentative copper still kept the class clearance.
16. **A pair's legs clashing with each other.** A breakout via's own drill now keeps the
    hole clearance from the partner's copper, and a job dropped at commit is searched
    again alone on the committed board with the whole-pair check. During negotiation
    candidates are not checked whole (refusing them cost connections on other boards),
    so clashes are still settled by negotiation, or dropped and rescued.
17. **Layout-review rules are checked, partly enforced.** `drc::layout` reports the review
    rules (self crossings, hairpins, extra bends, 90° corners, mid-track tees, branches off
    pads, power branches, duplicates, via budgets, dangling copper, pour edges and slivers)
    and the optimiser's tidy pass fixes what it can after routing: doubled copper, self
    crossings, tees and escape stubs, with mitres on corners at escape ends. What is left:
    *  Extra bends (`ExtraBends`): the optimiser's `straighten` rebuilds plain chains
       by `drc::layout::simpler_route` (straight, one 45° bend both ways, two bends as
       splits or a trapezoid hump round an obstacle), and DRC reports only the chains
       where such a legal route exists, as the rule asks. What is left are chains the
       pass may not touch (fixed, necked, mixed widths, or a move that would split the
       net). Chains that turn at a branch or change layer are judged piece by piece. The
       router itself still does not try simple routes first.
    *  Pair legs are tidied on the settled routes (`clean_joins`), but a breakout can keep
       an acute or square corner at a width step (two corner fixes were tried and cost
       phase-matching room on the synthetic DDR board).
    *  Topology (`BranchOffPad`): multi-pad signal nets are routed as a spanning tree of
       connections, which can branch at a free point or a via. Planning every plain signal
       net as a daisy chain (pull-ups and test points last) was tried and made it worse:
       on the caliper slider 8 connections lost, +70 vias, +10 % copper, 4× the routing
       time, and branches off pads 12 → 24. Connections already end only at pads, vias
       and free track ends; the branches come from two connections of one net sharing a
       corridor (the search prices only other nets' copper), merged by the tidy into a
       junction off any pad. Pricing a step over another connection's copper of the same
       net (off its pads, ×2 length, plain multi-pad signal nets) was tried too: branches
       off pads 12 → 10 and 3 → 2, but the caliper slider lost the same 8 connections
       and routed 4× slower. The optimiser now fixes them after routing
       (`optimize::rejoin_branches`: the shortest branch to a pad is taken off and that
       pad joined to the nearest pad of the net by a simple 0–2-bend route), but on dense
       boards hardly any such pad has a clear simple route (one branch on each of two
       boards, none on the caliper slider). After negotiation, `cleanup_reroute` routes
       nets with a hairpin, a branch off a pad or too many vias again alone on the
       finished board and keeps the better result (caliper slider: branches 12 → 8,
       hairpins 12 → 10, via budget 31 → 26). `ViaBudget` now counts as the board
       checker's `SIGNAL_VIA_BUDGET` does (all of a signal net's vias against 2 + 1 per
       pad past the second; rail-named nets exempt); the router's own judges keep the
       older per-piece count (`link_via_budgets`), so default routing is unchanged. The
       search can honour the budget softly, opt-in only (`--via-budgets`,
       `RouteOptions::via_budgets`): vias over the net's budget priced
       `BUDGET_VIA_SCALE` times higher (`Env::via_budget`), and in the cleanup reroute
       capped where a path within it exists. On a real board it cut the nets over budget
       by about a third but the changed routes cut a held supply pour the sparing could
       not mend, and on the synthetic BGA it moved delay tuning. The dearer-via search
       now prices moves over other nets' pours by the same scale and refuses a path that
       runs further over them (`Preferences::budget_pours`, `over_pours`), which kept
       the held pours whole on that board, but the changed negotiation still left a
       supply connection open on the full re-route (and the optimiser cut a held ground
       pour on the partial one), so it stays opt-in. What is on by default is
       `budget_reroute`: once routing is settled, after the held-pour sparing and the daisy chains, each plain
       net over the checker's budget is routed again alone within it, kept on the
       cleanup's terms and only where no other net's pour (held or not) is cut into more
       pieces and no thermal pad is starved (`pours_whole`). It moves nothing else, so
       its gain is what one net can do alone: on two real-board runs ViaBudget 46 → 40
       and 43 → 41 (synthetic BGA 6 → 1, 9 fewer vias) with no connection, pair or pour
       lost; the partial run keeps one more jog on a rerouted net and one more bent chain
       the straightening may no longer take (below). An earlier default-on cleanup that
       applied budgets inside the first cleanup (before the sparing) moved the sparing's
       outcome and left a held pour cut, so the pass runs last. The straightening
       (`optimize::straighten`) now also refuses a chain that cuts another net's pour
       apart or starves a thermal pad nearby: on the partial run it had taken a spoke
       of a ground pad beside a rerouted net, and an optimiser move had cut a held
       ground pour the sparing had kept whole.
       Why nets stay over budget (the pass logs each outcome, target `via_budget`): on
       the partial real-board run all 38 were the router's own nets and most failed
       because the search within the budget ran out of expansions (`NoRoute::Budget`:
       counting vias multiplies the states), not because no path existed; those that
       did route within it were refused for cutting a pour, edge or antipad advice, or
       left still over budget. The capped search now gets `CAPPED_BUDGET_SCALE` (8×)
       the expansions, and the pass runs twice: first keeping only routes within the
       budget (what the checker counts), then any with fewer vias (less layer hopping).
       Both refuse a route that leaves more pour warnings near its changed copper
       (`more_pour_warnings`; a `PourEdgeWrap` counts only at the net's own vias: one
       round a ground via is the via's, and counting it refused a reroute that stopped
       cutting a supply pour, whose removed island then stood round ground vias again)
       or more jogs / extra bends on it or on the plain nets
       beside its changed copper once the optimiser's shape passes have run on them
       (`more_bends`; a net brought within its budget may trade its `ViaBudget`
       warning for one of them, which the old pass did on the synthetic BGA); without
       that a reroute let the optimiser leave a jog or an extra bend on a neighbour. A rip-up of the nets walling a net in
       (`budget_ripup`, opt-in `--budget-ripup`: the net routed within budget on a
       board without any other plain net's router copper, the nets it then clashes with
       routed again round it) kept nothing on either real-board run: about a third of
       the nets are still over budget with every movable net cleared (held high-speed
       and supply copper), the rest cross more nets than it may move (over 4), and
       where it may, the moved nets end further over their own budgets.
       On the partial real-board run ViaBudget 38 → 36 (vias past the budgets
       141 → 126, 17 vias fewer), on the full re-route 39 → 35 (94 → 77, 17 fewer),
       every other warning kind equal or down and no connection or pair lost; the
       fixtures are unchanged. The rest is what one net cannot do alone on that board:
       still over budget with every movable net cleared, or behind more nets than a
       transactional move may touch. The pass still takes a minute or more on that board
       (the larger searches and the shape judges), not seconds.
       On the finished board, last of the stages that lay copper, `keep_via_budgets`
       (`--no-keep-via-budgets` off) then searches each net still over again with the
       budget as a hard limit. What ended the earlier searches was the number of states:
       every node is one more per via count, and an estimate that knows only distance
       leads into pockets that need another via. So per net two floods over what committed
       copper leaves come first: the fewest vias from every lattice node to each of the
       net's islands (which orders of the islands can do at all, and which nets cannot
       and are left at once) and the cost to go for each number of vias left. Led by
       those the clean search takes a few hundred thousand expansions where it ran out of
       millions, and what works mostly works at once. Pads of fine rows need ways onto the
       lattice up to 8 steps long. Refusals are priced where they show and searched again,
       which finds the way round a pour's neck or a sliver; too much copper is not
       searched on. An earlier version straightened its result into turns inside pads
       (each a strict tee) or was refused for not doing so, as `ExtraBends` asked for them;
       both now leave such routes out. A thermal pad a change starves gets a stub, but only
       one that ends on copper the EDA tool's fill keeps. Tracks inside their own pour go
       before the stage, whose way they blocked, and once more after it. Two things no DRC
       count shows are refused too: a net that already hurts a supply pour running further
       through it (one `TraceInPour` per net and zone, and nothing after this stage takes it
       out), and a thermal pad left on one spoke into a piece of pour nothing else joins
       (`PourPieces::cut_off`), which the EDA tool calls starved though a track joins the pad.
       On a real board, nets over budget went from 36 to 27 with the signals routed round
       held copper and from 33 to 23 on a full re-route, no kind of ours or the EDA tool's
       up but one unchanged track the freed pour now covers whole; the stage took 128 s and
       85 s with 2 threads on a busy machine. Which nets succeed depends on the order of the
       refusals (9 to 12 of the same 36 over variants of the search).
       What is left: against all other copper as it lies, 8 of the 27 and 12 of the 23 have
       no way with so few vias; the others' ways cut a pour, take far more copper, or run
       out of expansions. Past the copper that may not move alone (locked, held, pairs,
       tuned nets) every one of them has a way, but mostly through more than four other
       plain nets. The round that moves up to six (`--budget-ripup`) kept none of the 27 and
       one of the 23 in over three minutes each, so it stays opt-in. Bringing the rest in
       needs a joint reroute of a congested region, not one net at a time.
       Branches the simple routes leave are then
       searched pad to pad on the routing lattice (`branches::reroute_branches`, in the
       optimise stage after `rejoin_branches`: one layer, no via, ending only at pads of
       the other piece, the net's own copper kept at clearance; plain nets without copper
       areas), kept only if nothing else the cheap per-net rules see gets worse (jogs
       included, after the straightening). On the fixtures it moves nothing: the one
       candidate (synthetic BGA, `VDD_CORE`) would trade its `PowerBranch` for a jog on
       locked escape copper and is refused; the external boards are the real test. What
       is left needs another net to move.
    *  Strict tees (`StrictTee`, `drc::layout::strict_tees`): the board checker's strict
       `TRACK_T_JUNCTION` (no tee off a pad or via on any net, no signal net with three
       or more track ends on one pad or via, no split under 45°), one warning per spot.
       Most of what the router itself leaves are not branches but its last grid step into
       a via or pad: a diagonal ending 0.2 mm short of a via's centre (inside its copper)
       and a step into the centre count three ends. `optimize::trim_anchor_stubs` (last
       in the optimise stage) rebuilds such a chain end by a simple route whose last turn
       is outside the via (no longer, no more bends, legal); where every such route is
       blocked (on a crowded board the shifted diagonal usually meets a neighbour's via),
       it moves the via onto the step's end instead (`shift_via`, nets whose delay is not
       measured: the via must fit there as the router's probes require, and its joins on
       the other layers are rebuilt to the new centre by simple routes); and it drops
       stubs lying wholly in a pad and dead-end steps from a via's centre inside its pad.
       Per step, kept only if the net's other warnings and nearby pours do not get worse.
       Via joins stay at the centre (`Board::via_layers_used` and the delay model find
       them only there). Most such steps were not the router's but the optimiser's own:
       the straightening and dejog took a jog next to a via out by a one-bend route whose
       bend fell inside the via. `drc::layout::route_legal` now refuses a route turning
       inside the pad of a via it ends on (`turns_in_via`, signal nets), so they leave
       that jog instead (and `ExtraBends` does not ask for such a route). On the real
       6-layer board's partial run this took the routed signals' tee spots 50 → 22 (nets
       30 → 16; whole board 235 → 207) for 3 more nets over the jog limit; on the full
       re-route 423 → 393 for 4 more (and one more GND / supply pour neck), routes,
       vias and pairs unchanged. The jogs are those the straightening used to turn into
       a via tee: the checker flags a jog only past two on a net, a tee always. Tried and dropped: an A* price on a turn one step from a via (it cut the
       negotiated steps 36 → 13 but moved the negotiation enough to add via-budget,
       branch and square-corner warnings), and letting dejog take the via route with the
       via moved (its rebuilt joins jogged more after the mitres). Pair nets are
       cleaned by the router instead, since the optimiser never reshapes them
       (`pair_anchors`, on the settled routes before phase matching). Nearly all their
       findings had one of two causes: the 45° fan of a pair via, shorter than the via's
       radius (its bend, and often the lattice vertex after it, count as ends inside the
       via), and legs that converge from the pad pitch to the pair's spacing before they
       are out of a connector's long pads. Both are slid outwards at the same length. The
       price is coupled length (about 0.15 mm per side of a pair via), and phase bumps
       spend coupled length too, so each pair is judged after phase matching on a copy.
       On the real 6-layer board's full re-route tees went 391 → 128, pair nets' 358 → 95,
       with all 42 pairs coupled and no pair or skew warning kind up. The bumps that pay
       for it show as hairpins to a tool that reads the written file without their tags
       (73 → 83 there).
       Left: pairs with no uncoupled length to spare, a pad and a via (or two vias) too
       close for the turn to fit between, vias inside pads. Not done: supply
       nets (they may branch at pads), steps where neither a route nor the via can move,
       via-to-via runs offset by one lattice step (one end keeps the step or the middle
       keeps a jog; now `clean_reroute`, below), and real branches (two connections meeting at a pad or via). For those, after negotiation `pathfinder::chain_reroute` (default
       on, `--no-daisy-chains` off) routes each plain signal net with a `StrictTee`
       again alone on the finished board as one open chain of its islands
       (`access::chain_order`: exact shortest open path up to 12 islands, nearest
       neighbour + 2-opt above), each island entered and left once, and keeps it only
       if the net's tees go down and nothing else gets worse (shape warnings per net and
       kind, topology, edge / antipad advice, held pours, open connections; ≤ 50 % + 2 mm
       more copper; a via more only per tee removed and within the checker's via
       budget). Unlike planning every net as a chain up front (tried earlier, it cost
       connections), only nets where the chain wins change. On a real 6-layer board it
       took the routed signals' tee spots 63 → 54 (partial run) and 431 → 429 (full
       re-route, where pair nets' fans and pad exits are 358 of them), with 7 fewer
       vias on each and copper within ±8 mm. Most nets it tries stay trees: the chain
       routes but still meets a pad three ways (a via in the pad, a last grid step), or
       costs vias. Judging the tees after a trial `trim_anchor_stubs` was ten times
       slower and kept no more.
    *  Leftover steps and jogs (`clean::clean_reroute`, the pipeline's `CleanJoins`
       stage, after the thermals stage, `--no-clean-joins` off): the
       via-to-via runs offset by one lattice step and the jogs next to vias need a via and
       the runs on its layers to move together. The piece of a run round the fault (then
       the run between two anchors, then the net as one chain) is taken off and searched
       again alone, with the shapes the rules ask for in the search state: 45° turns only,
       no turn inside a pad or via of the net, a jog priced as 4 mm of track. Four price
       sets are tried per piece, and each result is judged on the whole board's DRC by
       kind, so `StrictTee` and `Jogs` go down together and nothing else goes up;
       a route laid under its class width for a larger share of the net's copper is refused. On a real
       6-layer board it took the partial run's jogs 8 → 0 and tee spots 202 → 193 (the
       routed signals' 17 → 8), the full re-route's 6 → 2 (both supplies) and 391 → 381,
       with antipad webs and pour slivers down too, for about half a minute more (2 to 4
       minutes before the work under **Optimiser speed** above). Run at the end
       of the optimise stage instead, the thermals stage found one pad fewer to relieve and
       two pour wraps its reroute used to take out stayed.
       Where a third run ends on a via or pad, the piece is also led to another pad or via
       of the net with an end to spare, or into its pad off the centre (a pad row half a
       step off the lattice), least copper first; and a supply's tee between its pads is
       moved onto one (`clean::stars`), as wide as it was and never behind thinner copper.
       Together these took the tee findings on that board from 194 to 190 (partial run, the
       routed signals' 9 → 5) and 118 → 106 (full re-route, those off the pairs 23 → 11: 14
       tees of supplies → 8, 9 signal joins → 3) with no other kind up.
       Whole runs that add no more than 2 mm go before the other ends, the rest after.
       A way may add half the piece it replaces plus 2 mm. Without that bound one two-wire
       bus net grew by 33 mm and a via to clear one tee, with no shorter clean way found;
       with a quarter plus 1 mm one more tee stays on the full re-route, and with 4 mm no more go.
       Tried and dropped: moving up to three other nets out of the way (no net gained on
       either run), laying a supply's branch behind thinner copper (one or two tees more),
       and searching again with the first ways' via sites barred (one tee more, one other
       less, for half as much time again). What is left are nets where every clean way is over
       the via budget or nearer the board edge than fabs like, or that branch for real at
       a via between more pads than a chain reaches; pair nets are not touched.
    *  Hairpins are judged on every net; only the tuner's and phase matching's own
       meanders (`Board::meander_tracks`) are exempt. That shows the router's hairpins on
       pair and delay nets (kvm boards 7–18, mostly pair legs) and the delay detours' bumps
       (about half of the synthetic BGA's 38), which add delay by reshaping a route rather
       than with tagged meanders; the cleanup reroute leaves those nets alone (their delays).
       Pair legs curling into a breakout via are cut short into it (`clean_joins`'s
       `shortcut_curls`) and a leg doubled back along its own escape is tidied before
       phase matching (`optimize::tidy_pair_escapes`): the fixtures' three pair-leg
       hairpins are gone. Curls through a pair via (the kvm ones) would need both legs
       folded together (a turning pair via), not built.
    *  `PourEdgeWrap` mirrors the board checker's `POUR_EDGE_WRAP`: ground vias (any span)
       inside, or within their radius plus 0.45 mm of, the outer outline of a kept fill piece
       of a non-ground zone, on the fill raster (`Fill::outer_near`; a via standing in the
       pour counts, as the checker's closed-outline distance is 0 there). The optimiser
       slides router ground drops out of non-ground zone outlines and their margin
       (`wrap::slide_wrapped_drops`, judged by whole-board DRC); pricing such sites in the
       search is opt-in (`--wrap-vias`: it reshuffles a full re-route). Held designs' own
       stitching vias stay where they are (a partial run cannot move them), and a drop
       whose pad sits deep in a supply pour has no site to go to: on a real board's full
       re-route the slide took 140 wraps to 124 (the search price to 82, with other kinds
       up), and most of what is left are drops from pads inside supply pours;
       `PourEdgeAngle` checks the outline's own edges are at 0/45/90° (flattened arcs,
       runs of chords turning under 20° within a 60 µm sagitta, exempt; report-only). `PourSliver`
       works on the 0.1 mm fill raster, judged as KiCad's refill leaves it (pieces under
       the zone's `min_thickness` and, unless the zone keeps them, islands are dropped);
       `StarvedThermal` checks thermal spokes as KiCad 9/10's filler and DRC do
       (`drc::thermal_pads`: the filler's spoke test points, the minimum-width opening,
       relief gaps, higher-priority zones, joined tracks and vias counted as KiCad's
       connected-track walk does; 0 on a real designed board where KiCad reports 0, and
       per-pad spoke counts agreeing with KiCad's saved fill on nine pads in ten; on
       routed boards within a few pads of KiCad's refill: 3 / 3 and 17 / 20 on the
       real board's two runs). Rerouting the nets whose copper starves a pad during routing
       (`relieve_starved_thermals`) and pricing spokes in the search (`SpokeGuard`) are
       opt-in; the thermals stage repairs the finished board by default (reroutes, then
       stubs onto the pour), but pads walled in by pairs, area nets or held copper stay
       starved.
    *  Same-net overlaps (`SelfOverlap`, the board checker's `TRACK_SELF_OVERLAP`):
       duplicates, sliver tracks, fold-backs and copper of one net touching where the
       on-layer route between the two tracks is long or missing. The router still lays
       them (two connections of a supply net run side by side, or end beside each other
       in one pad); the optimiser's `overlaps::merge_overlaps` takes them out afterwards
       by dropping redundant runs, joining the runs inside the pad or by a short
       connector where they touch, and collapsing slivers (a real 6-layer board's full
       reroute: 260 to 2, the two left a 3.6 mm trunk beside 0.4 mm pad entries). Pair
       nets get only the sliver collapse; overlaps in held or locked copper stay.

    *  Supply pours' edges round the design's own ground vias, and thin copper in the pours
       (opt-in: `--clear-pour-edges`, `--cover-slivers`). What stays, on a real 6-layer board's
       partial run with 165 vias at a rail's edge in KiCad's fill (148 after): vias that serve a
       capacitor, the board edge's fence, a pad or a high-speed net's via, which is most of
       them; only another outline of the rail clears those. Most of its thin pieces (49 as the board
       checker counts, 45 after) are ground pieces hanging together by several necks, up to tens
       of them, or
       pieces KiCad's outline puts micrometres under or over 0.4 mm, finer than the 0.05 mm
       raster (`pieces::refilled`) tells. The refill model also misjudges a thermal spoke now and then, so
       both stages keep 1 mm off pads that can spare none.
       A wider minimum width on the outer ground zones is no way round it: tried in KiCad on
       that board (0.2 mm as drawn, 3 connections open), 0.25 / 0.3 / 0.4 mm took the checker's
       count from 52 to 51 / 50 / 36 but left 5 / 11 / 209 connections open, as it drops thermal
       spokes and ground necks that parts hang on.

## Closed

* Faults in the design's own copper (a partial run holds it, so its odd angles, doubled and
  dangling pieces and branches between pads stayed) → opt-in: `--clean-held`, the pipeline's
  `CleanHeld` stage (`router_engine::clean_held`), on power and plain signal nets only
  (`router_engine::keeps_shape`, `reshape_plain`). On a real 6-layer board's partial run, of
  the faults in copper it may touch it took the off-angle tracks from 103 to 3, overlaps
  from 68 to 5, strict tees from 33 to 9, dangling ends from 31 to 7 and
  branches between pads from 54 to 37, with no DRC kind of ours or KiCad's up, no via
  changed and every protected net's copper byte for byte as it was, in ten minutes at two
  threads. The narrowest way between any two places keeps its width, but a way may get
  longer: measured over the refilled copper, resistance between two pads of a rail rose by
  up to 21 % and by up to 2 mΩ, and fell by up to 31 % elsewhere. What stays:
  a net's branches at vias, which feed several layers and have no pad to move to without
  taking copper off a way that carries current; doubled strands that together are wider than
  one of them; vias left on one layer (only tracks may change); hairpins no simple route
  replaces. Most strict tees, hairpins and dangling ends of that board are in differential
  pairs, which it never touches.
* Supply and ground tracks left inside their own net's pour (they add no copper, only tees
  and jogs) → DRC warning `TrackInOwnPour` (`drc::tracks_in_own_pour`, exact distances on
  the safe side) and the pipeline's `OwnPour` stage (`own_pour::remove_own_pour_tracks`,
  default with `--optimize`, `--no-own-pour` off), which takes them off at the end, the
  design's own unlocked ones included (`--keep-held-in-pour` keeps those).
  Against KiCad's refilled fills on a real 6-layer board the check finds 86 to 95 % of the
  covered tracks; what it reports beyond them reaches past the fill by no more than the
  copper of a pad. The full re-route went from 298 covered tracks (189 mm) to 157 (101 mm) in
  KiCad's fills with no unconnected item, starved thermal or dangling end more, the rest of
  the copper unchanged, in about 2 s; the partial run's 239 (392 mm) were all held copper and
  only reported then. A run goes whole, down to the pads,
  vias and tees that hold what stays, or stays whole: taking its covered pieces alone left
  57 track ends (five tracks wholly loose) in the pours of that re-route, beside pieces
  that reach past the fill, and now leaves none. What stays besides: tracks whose edge is
  within 20 µm of the fill's and those whose removal would raise another kind (narrow
  pieces of pour). Only the round ends of removed tracks reach past the
  pour (at most 0.3 mm² over the board). Counting the new kind in the stages' own judges made the
  optimiser refuse six ground drops their slide off a pour's edge, so they use `drc::judge`.
  Not done: cutting the covered part off a track that leaves the pour (58 mm on that
  re-route), and the raster fill still pours into rule areas that forbid only pours
  (`Board::pour_keepouts`).

* No check on where a pair's uncoupled copper sits or whether its two ends are alike
  (review rule 14: breakouts at the pad pitch, symmetric) → per-end DRC warnings
  `PairBreakoutLength` and `PairBreakoutAsymmetry` (`drc::signal`), on inferred
  definitions the user may tune (`BREAKOUT_SLACK`, `SYMMETRY_SLACK_MIN`). Report only:
  the router does not yet aim at them, and no KiCad check exists to calibrate against.

* No voltage-dependent spacing (a 48 V rail could run 0.1 mm from logic on an outer
  layer) → classes carry a working voltage and the IPC-2221B table (B1 inside, B2/B3/B4/A5
  outside by coating and altitude) sets a floor on the clearance between nets, for the
  router and DRC alike. Component-lead columns (A6/A7) and creepage (IEC 62368-1) are not
  modelled, and KiCad has no voltage field, so it comes from the sidecar.

* No notion of via stubs (a through via used F.Cu → In1.Cu leaves the rest of the barrel
  as a resonant stub) → a per-class `max_via_stub` (sidecar `max_via_stub_nm`), measured
  from the layers the net actually uses at each via, enforced by DRC and by the search
  (it hops on layers that use the barrel, or picks a via that ends there). Backdrilling is
  not modelled: a stub over the limit is reported, not drilled out.

* Vias checked only against a minimum drill and pad diameter, and every one-dielectric via
  taken for a laser microvia → per-layer annular rings, aspect ratios over the drilled
  depth (laser microvias over their dielectric), and stacked-microvia depth in the DRC;
  padstacks carry how their hole is drilled. The fanout used to stack laser microvias
  through the whole board (3.75:1 through a 0.375 mm dielectric on the synthetic
  fixture, which cannot be plated); a stack now drills deep dielectrics as one buried
  via. The synthetic stackup takes the sidecar's 0.1 mm top prepreg.

* `max_vias` read from the sidecar and never enforced → a hard per-connection limit in
  the search (single-ended, detours, pair legs). On the dense synthetic board it binds on a
  few nets and costs delay matching (8 → 19 ps outside tolerance); a pair leg whose crossed
  ends hop a layer needs up to six vias, so pair via counts are the next thing to bring
  down (equal via counts per leg are not enforced either).

* Connector pins and big pads that could not be left: every route started at the pad
  centre, so a shield pad beside a high-voltage clearance ring was unreachable → pads are
  entered at free points of their own copper when the centre is blocked
  (`access::pad_points`). Courtyard-scoped KiCad width / clearance rules are read as
  neck-down courtyards, DRC no longer asks more of a class inside a neck-down courtyard
  than outside it, and a connection's own vias keep hole-to-hole. Failed connections name
  their two ends.

* Wide classes (power nets with a KiCad `opt` of several mm) failing wherever the full width
  did not fit, KiCad's `min` discarded, and no notion of current → declared minimum widths
  (KiCad `min`, sidecar `min_trace_width_nm`) enforced by DRC, an IPC-2221 width floor from
  a class's `current_a`, and a per-connection narrow fallback in the negotiation
  (`docs/algorithms.md` §I). The fallback narrowed a whole connection for one tight
  place; the optimiser now widens each narrowed track of a plain net back on its own
  centre line as far as it fits (`widen::widen_narrowed`), up to the class width, and on
  layers a scoped `opt` > `min` width rule does not name (a rail's outer width for its
  current) up to that width on rails (supply nets, nets with copper areas; never signal
  nets, where it may be an impedance width), never joining copper of its net it did not
  touch.

* Dk_eff guessed in closed form (outer microstrip about 7 % fast, no solder mask, no way to
  check a class's width or gap against an impedance) → a 2D field solver
  (`router_core::impedance`, `docs/algorithms.md` §H): Dk_eff from the stackup, class
  widths and gaps solved for sidecar impedance targets, and `load --impedance` for a
  per-class, per-layer report.

* Fanout style picked by hand, failing silently at fine pitch → automatic style per array
  (dog-bones where a via and an escape channel fit, via-in-pad below), blocked surface
  escapes falling back to microvias, and diagnostics naming what is missing.
* Unconverged routing committed overlapping copper (shorts) → conflicts the shove cannot
  fix are dropped and reported unrouted; the router never leaves DRC violations.
* Merged path segments could lose the neck-down clearance their pieces were checked with
  (a merged segment's midpoint leaving the courtyard) and violate DRC by a few µm near a
  BGA courtyard edge → `astar::merge` keeps every merged segment's neck-down status.
* Whole-layer planes only, plane nets never routed → zones as first-class copper areas.
* DSN-only input → native KiCad 8/9/10 reader and routed-board writer.
* Pads joined inside a part reported as unconnected → `Board::link_pads`.
* Members trapped mid-bundle on dense boards (synthetic DQ6, A10, A4) → priority by
  shortfall in the negotiated delay stage, plus skyline (pocket-filling) meanders in the
  tuner; synthetic board 122 → 11 ps outside tolerance.
* Class widths always enforced as minimums → `Rules::class_width_is_minimum`.
* Power nets unable to reach fine-pitch pins → pin-entry neck-down.
* Coupled pairs held to one layer between their ends (KVM bridges 9/11 and 8/11 coupled)
  → pair vias in the ribbon search (mirrored 45° fans to two vias; no added skew), breakout
  overlaps priced against other pairs' copper, and a ribbon budget that grows with the
  pair's span: 11/11 on both boards. The explanation given here before ("topologically
  tight": eleven interleaved intervals that no ribbon can leave) described the
  single-layer router, not the board.
* Fine-pitch rows off the lattice (found by the external harness on an LQFP-64: 0.5 mm
  pitch, 0.3 mm pads, 0.2 mm clearance, 0.25 mm tracks): a track fits between two pads
  only within 0.025 mm of the pad's own axis, the 0.2 mm lattice has a line there for
  every other pin of two sides and for no pin of the other two, and a dogleg from the
  pad's centre reaches 0.4 mm while the pad is 1.5 mm long. Half the MCU's pins had no
  path; the board stopped at 188 of 232 connections and each negotiation pass took longer
  than the last, hunting for ways that did not exist → a long pad that no lattice node
  reaches directly is left through its exits (231 of 231, 2 s).
* Found by the external KiCad harness (`benchmarks/`), all in the readers:
  * a KiCad string containing `\"` ended at the escaped quote, and the reader silently
    dropped every footprint up to the next place the quotes lined up again (18 of 28
    loaded on one board, which was then routed through the missing parts' pads) or
    failed to parse → KiCad files are tokenized with escapes (`sexpr::parse_kicad`);
  * a Specctra keepout's `(window …)` was ignored, so the board-sized ring KiCad exports
    for an edge rule area blocked the whole board → windows are holes;
  * every Specctra `(plane …)` became a whole-layer plane, the last one on a layer
    winning → on a signal layer a plane is a zone with its outline and windows;
  * text on a copper layer was not an obstacle → its box is kept clear;
  * a custom pad was always the convex hull of its primitives, so the interlocking
    halves of an open solder jumper overlapped: a short between its two nets, and no way
    in for either → a custom pad drawn as one polygon keeps its shape (several
    primitives are still a hull, with a warning);
  * a Specctra file whose only vias are below the default fabrication limits (the
    format carries none) had every routed via reported as below the fab minimum → the
    limits give way to the vias the design declares;
  * a padstack defined twice failed the load even leniently → the same shape again is a
    warning, a different one an error unless lenient (the first stands);
  * the router's own DRC reported a mounting hole's ring of same-numbered pads as shorts
    → pads of one part sharing a pin name are one pin;
  * every `.kicad_pcb` board was named `kicad`, so outputs of different boards overwrote
    each other → boards are named after their file.
* Zones trusted as outlines (a pad anywhere inside counted as connected, while the
  router's own tracks cut the pour: every KiCad board came out with its ground net open,
  unnoticed) → poured zones (`router_core::fill`), connections planned without counting
  pours on routable layers, and pour-repair rounds after routing. Every board ends with
  no open net under the poured model.
* Zone holes ignored (connectivity optimistic inside them) and holed rule areas skipped →
  cut-outs on zones, copper areas and keepouts, read from KiCad, respected by
  connectivity, the router's area targets, clearance probes and DRC, and drawn in the SVG.
* Stacked microvias (via-in-pad) each charged the whole stack's barrel in the delay model,
  so nets with deep balls looked up to 44 ps slower than they are and set their group's
  target → a via counts the part of its own span the net uses (`delay::traversed`). The
  0.4 mm byte lane goes from 32 ps outside tolerance to 0, with 50 mm less copper.
* Nets of a coarser array trapped behind its own perimeter power vias when the routing
  lattice is aligned to a finer array (0.65 mm SoC + 0.8 mm DRAM: one connection unrouted,
  DQS0 never coupled) → the fanout probes the routing lattice and continues such escapes
  through the via row on the array's own grid; that board now routes 185/185, converged.
* A pair that fell back to uncoupled routing reported only "coupled routing failed in an
  earlier pass" → the report keeps the per-layer reasons of the pass in which it fell back.
* `--strip-routing` dropped locked KiCad copper too → only unlocked tracks and vias are
  stripped. Multi-ply dielectrics (`addsublayer`) read as their first ply → plies summed,
  εr thickness-weighted, per-layer Dk from the dielectrics around the layer, copper
  thickness in the layer pitch. `.kicad_dru` `(layer outer)` pair gaps applied on every
  layer (stripline pairs at the microstrip gap) → layer scopes. `hasNetclass(..) &&
  inDiffPair('*')` rules dropped → `&&` / `||` / parentheses; cross-net skew → match
  groups; width / clearance rules → derived net classes; sidecar class rules did not reach
  the classes a `.kicad_dru` derived → they do (`X+rules…`). Pad isolation rules dropped
  silently → pad clearance rings, and `UNENFORCED CLEARANCE` for what is still not
  understood. Co-located and too-close same-net vias → hole-to-hole in DRC, the via probe,
  negotiation, stitching and commit. No neck-down for connectors → sidecar `[neckdown]
  components`. Silent routing → a `negotiation pass` log line per pass.
* KiCad pair rules ignored (pairs routed to our defaults) → `.kicad_dru` reader
  (`router_dsn::kicad_dru`): a pair's gap range, uncoupled limit and skew limit go into a
  class derived from its own (`DiffPair::class`), `length` rules become
  `Board::length_windows`, measured in every run and met from below by the tuner.
* Connections given up for good after running out of search budget in a crowded pin
  field (no route, so no conflict, so nothing moved for them) → a job that has failed from
  both ends is routed at a capped present factor, crosses what blocks it, and the conflict
  is negotiated. KVM boards with planes inferred: 157/161 and 160/161 → 161/161 on both.
* Partial runs on a loaded board (existing copper held) leaving the design's kept fan-out
  escapes (pad, stub, via) dangling: the route reached the pad another way and the held
  via joined one layer only → such a via is the island's access, on its other layers
  (`access::open_held_vias`). A trial board with 86 escapes kept: dangling vias of the
  routed nets 27 → 0, nothing lost.
* The router laying a segment exactly on a track the net already had (a breakout running
  back along its own escape; doubled copper in the output and in length totals) → skipped
  at commit.
* Pairs whose terminals are on another layer than the ribbon never coupling → breakouts
  with vias at the DRC pair clearance, verified ribbon ends, guides for the ribbon search.
* Runs reported as converged with shorts left → the final repair counts every violation
  of router copper.
* BGA pairs split across surface and inner escapes (different layers, sides, stacked
  terminals) → pair-aware fanout: one side, one layer, side-by-side terminals.
