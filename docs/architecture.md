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

## Real-board scorecard

Nine boards from two KiCad 9/10 projects (`tyevco/dial-me-spinner`,
`tyevco/prettycoolboards`), read by the native KiCad reader. Each board was first read with
its own routing: every one is fully connected and DRC-clean, except pads the designer put
on the board edge on purpose. Then all routing was stripped and the board re-routed from
scratch (`load --strip-routing --route --optimize`, release build):

| Board | Layers | Connections | Open nets | DRC | Vias (orig → ours) | Track length mm (orig → ours) | Time |
|---|---|---|---|---|---|---|---|
| dial-me-spinner main (209 parts) | 4 | 332/332 | 0/120 | clean | 366 → 294 | 2570 → 2127 | 2.5 s |
| dial-me-spinner bench_display | 2 | 83/83 | 0/31 | clean | 277 → 96 | 1315 → 943 | 0.7 s |
| dial-me-spinner base | 4 | 39/39 | 0/15 | clean | 123 → 44 | 665 → 464 | 0.1 s |
| dial-me-spinner bench_nfc_base | 2 | 13/13 | 0/6 | clean | 121 → 0 | 92 → 54 | < 0.1 s |
| caliper slider (135 parts) | 4 | 262/262 | 0/82 | clean¹ | 553 → 442 | 3423 → 2781 | 13.6 s |
| kvm bridge | 6 | 155/158 | 3/34 | 1 clearance¹ | 718 → 225 | 3347 → 2373 | 124 s |
| kvm bridge-hop | 6 | 150/158 | 8/34 | clean¹ | 1337 → 183 | 9747 → 6724 | 102 s |

¹ Plus the original's own intentional edge pads (card-edge fingers, mounting holes).

The via counts are not like for like: the originals include GND stitching fields, which
oxide-route does not generate (only per-class stitching next to signal vias). The bench is
reproducible: `OXIDE_KICAD_BOARDS=<dirs> cargo test --release -p router-dsn --test
kicad_external -- --ignored --nocapture` checks the readers, and the CLI command above
does the routing.

## Known gaps, ranked

The long-term KiCad plan (a lossless project parser: `.kicad_pcb`, `.kicad_pro`,
`.kicad_dru` custom rules, `.kicad_sch`, library tables, in a `router-kicad` crate) is
tracked in issue #2. It closes gaps 4, 5, 6 and 7 below for KiCad designs.

1. **Differential pairs cannot change layers.** The coupled ribbon search runs on one layer
   from breakout to breakout. When a pair must drop through vias (card-edge fingers to an
   inner layer on the KVM boards), every layer's ribbon fails and the pair routes
   uncoupled. *Plan:* add a pair-via transition to the ribbon state (two vias at the pair
   pitch, mirrored legs, optional GND return vias), and allow breakouts on different layers
   at each end.
2. **Negotiation on long, dense buses is slow and may not converge.** On the KVM boards
   (two 1 mm-pitch edge connectors, about 100 mm apart) PathFinder takes 100+ s and leaves
   3–8 connections, mostly through budget escalation on hard jobs. *Plan:* a coarse global
   pass (channel assignment on a tile graph, like the BGA MCMF escape) before detailed A*;
   job-level parallelism with `rayon` on board snapshots; better ordering of hard jobs.
3. **Fixed 0.2 mm lattice.** Off-lattice pins are reached with doglegs. That works down to
   0.4 mm-pitch QFNs on these boards, but very fine pitch (0.35 mm BGAs, 0.3 mm WLCSP) will
   need pad-aligned or adaptive grids, and eventually gridless detail routing near pins.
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

* Whole-layer planes only, plane nets never routed → zones as first-class copper areas.
* DSN-only input → native KiCad 8/9/10 reader and routed-board writer.
* Pads joined inside a part reported as unconnected → `Board::link_pads`.
* Class widths always enforced as minimums → `Rules::class_width_is_minimum`.
* Power nets unable to reach fine-pitch pins → pin-entry neck-down.
