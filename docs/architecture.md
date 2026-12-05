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
  in routing assumes they ran.
* **Rules are looked up, never cached.** Width, clearance and diff-pair gap come from
  `(NetClass, LayerId)` on every probe, so mixed microstrip/stripline stackups work and
  front ends only fill the rule tables.

## Concepts that make general boards work

| Concept | Where | Notes |
|---|---|---|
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

## Real-board scorecard

Nine boards from two KiCad 9/10 projects (`tyevco/dial-me-spinner`,
`tyevco/prettycoolboards`), read by the native KiCad reader. Each board was first read with
its own routing: every one is fully connected and DRC-clean, except pads the designer put
on the board edge on purpose. Then all routing was stripped and the board re-routed from
scratch (`load --strip-routing --route --optimize`, release build):

| Board | Layers | Connections | Open nets | DRC | Vias (orig → ours) | Track length mm (orig → ours) | Time |
|---|---|---|---|---|---|---|---|
| dial-me-spinner main (209 parts) | 4 | 332/332 | 0/120 | clean | 366 → 294 | 2570 → 2127 | 2 s |
| dial-me-spinner bench_display | 2 | 83/83 | 0/31 | clean | 277 → 96 | 1315 → 943 | 0.7 s |
| dial-me-spinner base | 4 | 39/39 | 0/15 | clean | 123 → 44 | 665 → 464 | 0.1 s |
| dial-me-spinner bench_nfc_base | 2 | 13/13 | 0/6 | clean | 121 → 0 | 92 → 54 | < 0.1 s |
| caliper slider (135 parts) | 4 | 262/262 | 0/82 | clean¹ | 553 → 424 | 3423 → 2713 | 8 s |
| kvm bridge | 6 | 158/158 | 0/34 | clean¹ | 718 → 211 | 3347 → 2532 | 39 s |
| kvm bridge-hop | 6 | 158/158 | 0/34 | clean¹ | 1337 → 206 | 9747 → 8993 | 66 s |

¹ Plus the original's own intentional edge pads (card-edge fingers, mounting holes).
The KVM boards' differential pairs route coupled (9 of 11 on bridge, 8 of 11 on
bridge-hop) with breakout vias to inner layers at both connectors, phase-matched to under
1 ps.

**Search speed.** Profiling the KVM bridge (callgrind) showed 85 % of a pass inside pair
searches, three quarters of that verifying ribbon ends (routing their breakouts), and 30 %
in board-edge tests that scanned every outline edge (a card edge with fingers has many).
Three changes leave every result identical and cut the run from 66 s to 39 s:
* `Board::edge_ok` answers "inside the outline and at least `d` from every edge" from an
  exact index (`geom::EdgeIndex`: edges per row for the winding test, edges near each cell
  for the clearance);
* ribbon ends proven to have no breakouts (the first breakout ran out of states, not of
  budget, in both orders; congestion only prices moves) are remembered per pair job for
  the run (`pair::BreakoutCache`), since negotiation re-routes the same pairs every pass.
  Caching every failure, or reusing breakouts that still cleared, changed the results;
* once a pair has a route, the probes of further layers run in parallel, and the layer
  loop still stops where it would have.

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

1. **Differential pairs: mid-route layer changes and pair-vs-pair contention.** Pairs now
   reach a ribbon on any layer through breakout vias at either end, and end selection is
   verified, so card-edge and BGA pairs couple on inner layers. Two problems remain:
   * The ribbon itself still runs on one layer. A pair that must change layer mid-route
     falls back to uncoupled routing. *Plan:* a pair-via move in the ribbon state (two
     vias at a spacing that clears both, mirrored legs, optional GND return vias).
   * Ends are priced without congestion, so that single-ended nets make way for pairs.
     Two pairs competing for one breakout spot (back-to-back fingers on the KVM bridge)
     only settle through layer choice. A coupling recovery after convergence was tried and
     dropped: uncoupled pairs searched with a 12× ribbon budget, took coupled routes over
     other copper and were held fixed while the board re-negotiated, for several rounds.
     On the bridge H2_D1 then coupled but pushed H1_D0 out of the corridor they share (9/11
     either way); on bridge-hop no uncoupled pair found any coupled route, and the searches
     cost 25 s. More search does not help.

     **Why (the bridge is topologically tight).** Every pair runs from J1 at x to J2 at
     x + 64 mm, 4 mm apart, in the same order, so all eleven intervals interleave. A
     ribbon on a layer, with the board edge, encloses the finger positions of every pair
     between its ends; a ribbon cannot change layer mid-route, and breakouts are short, so
     a later pair on that layer has no way out. Each pair alone couples in 0.1 s; with all
     eleven, exhausted ribbon searches never reach a single goal node. Tried and dropped:
     colouring a chord-crossing graph of the pair ends (breakout vias reorder pairs at the
     ends, so the model does not hold), round-robin first-choice layers, a guide field
     that also prices present occupancy (6/8 → 4/8 HDMI pairs coupled), and routing pairs
     first one at a time against each other as fixed copper (9/11 → 6/11 on the bridge).
     *Plan:* coupled layer changes mid-route (the pair-via move above), which lets one
     ribbon hop over another; up-front layer assignment only helps once that exists.
   * Delay detours during routing only lengthen single-ended match-group members; a pair
     that ends up the short member of its group is lengthened by the tuner afterwards,
     which needs a straight coupled section. On the synthetic board, DQS0 needs 12.5 ps of
     phase compensation, and a neighbour 0.5 mm above its shorter leg keeps the phase
     bumps low, so six of them cover most of its run; it stays 16 ps short, the only
     member there outside tolerance. Tried and dropped (see `docs/algorithms.md` §E):
     ribbon detours through ellipse waypoints, negotiated or conflict-free, and denser
     (rectangular) phase bumps. *Plan:* let pairs claim tuning room before the corridor
     fills (route short pairs' detours first, or reserve room beside them), or a ribbon
     search that targets a length instead of passing a waypoint.
   * Delay detours are single long loops (often with a layer change) where a designer
     would use serpentines, and cost vias. *Plan:* nested bump planning per bundle.
   Comparing up to three layers per pair route costs time (the probes are searched in
   parallel now). Probing only when a pair overlaps another pair did not converge on the
   KVM bridge: a pair that ignores single-ended overlaps can pin a net that has nowhere
   else to go.
2. **Negotiation on long, dense buses is slow and may not converge.** The KVM boards are
   two 1 mm-pitch edge connectors joined pin for pin; bridge-hop has them 264 mm apart.
   Guides (above) stop the searches from flooding pin fields. Runs take 39 s and 66 s
   (from 66 s and 111 s, with identical results; see "Search speed" below), and some long
   single-ended routes (and pair fallbacks) exhaust their budgets. Nearly all the time goes
   into the 11 pairs, which contend with each other for breakout spots and layers and are
   re-routed in almost every one of the 11 passes. *Plan:* settle pair-vs-pair contention
   (price it at the ends, or assign layers to a bus up front); a coarse global pass
   (channel assignment on the guide grid, like the BGA MCMF escape) whose corridors bound
   the detailed A*; job-level parallelism with `rayon` on board snapshots.
3. **One uniform lattice.** The lattice is now aligned to the finest BGA (its pitch divides
   the array's half pitch, ≤ 0.2 mm; see `docs/algorithms.md` §A), which routes the
   synthetic board at 0.8, 0.65, 0.5 and 0.4 mm pitch DRC-clean (184–185 of 185
   connections). It is still one lattice for the whole board, so a fine lattice costs
   search time everywhere: the 0.5 mm board takes 2 minutes, against 16 s at 0.8 mm. One
   alignment serves one array: at 0.65 mm the 0.8 mm DRAM's terminals fall between nodes,
   and the byte lane's DQS0 pair cannot start a ribbon there. The 0.4 mm byte lane ends
   38 ps outside tolerance. *Plan:* a finer lattice
   only around fine-pitch parts (or gridless detail routing near pins), and a cheaper
   delay stage. Pins off the lattice (QFNs, parts not on the aligned grid) are reached with
   doglegs, which works down to 0.4 mm-pitch QFNs on the KiCad boards; 0.35 mm BGAs and
   0.3 mm WLCSP are untested.
4. **Polygons have no holes.** `Shape` cores are simple polygons. Rule areas with holes are
   approximated: a ring hugging the board edge becomes an edge clearance, other holed rule
   areas are skipped with a warning, and zone holes are ignored (connectivity is
   optimistic there). *Plan:* decompose holed polygons into simple pieces at import, or
   add hole lists to keepouts and zones.
5. **Zones are outlines, not fills.** Connectivity assumes a zone reaches everything of its
   net inside its outline: no thermal-relief starvation, no islands cut off by other nets'
   copper. *Plan:* a fill pass (outline minus other copper inflated by clearance) once
   holed polygons exist; it would also let DRC check pour connectivity.
6. **Arcs.** Imported arcs become polylines and are written back as segments. The router
   is octilinear only.
7. **Rules coverage.** KiCad custom rules (`.kicad_dru`), hole-to-hole and hole-to-copper
   clearances, and courtyard overlaps are not read or checked. Diff-pair *width*
   (separate from track width in KiCad) is not used.
8. **Return paths on imported boards.** KiCad has no stitching-via requirement per net
   class, so none are added, and stitching fences or via shields are not generated.
9. **Writer scope.** The KiCad writer replaces all routing (imported arcs come back as
   segments) and leaves zone fills stale. Refill in KiCad after opening.

## Closed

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
* Pairs whose terminals are on another layer than the ribbon never coupling → breakouts
  with vias at the DRC pair clearance, verified ribbon ends, guides for the ribbon search.
* Runs reported as converged with shorts left → the final repair counts every violation
  of router copper.
* BGA pairs split across surface and inner escapes (different layers, sides, stacked
  terminals) → pair-aware fanout: one side, one layer, side-by-side terminals.
