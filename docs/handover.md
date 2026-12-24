# oxide-route handover (2026-12-18)

This handover is for an agent picking up the layout-quality and real-board fidelity work on `oxide-route`. Read `CLAUDE.md` in the repo first: it holds the modelling invariants and every behaviour summarised below. This file covers what CLAUDE.md doesn't: the working setup, the decisions made, and what is still open.

---

## 1. Where things stand

| Item | State |
|---|---|
| Repo | `/workspace/.home/projects/oxide-route` (GitHub `tyevco/oxide-route`) |
| `main` | Has PR #14 merged (merge commit `5c16a7b`, up to `d7b794e`) |
| Open PR | **#27** `router/pair-leg-corners` (`b0355d3`): pair-leg 90° corner chamfer in `astar::clean_joins`. Benched clean. Waiting on the user to merge. |
| Working tree | Clean, on `router/pair-leg-corners` |
| Bench baseline | `bench/baseline.json` on #27 is the latest. Main's copy is one commit older. |

Never merge PRs yourself. The user merges.

---

## 2. Hard constraints (from the user, standing)

1. **Client, board and reviewer names stay out of the repo** (commits, docs, tests, comments, PR text). The list of names to check for, and the grep to run before every commit, are in the agent memory for this project (`no-client-board-mentions`), not here.
2. **The pod has about 3.5 GB of RAM** (cgroup limit about 3.84 GB including file cache).
   - Always build with `cargo -j 2`, and run one build at a time.
   - Never compile while a bench or a large route is running.
   - Check real usage with `grep -E '^(anon|file) ' /sys/fs/cgroup/memory.stat`. `anon` is the real number.
3. **Pushing:**
   - Push with `git push-signed`, then `git fetch -q && git reset -q --hard origin/<branch>`. The signed commit replaces your local one.
   - If you have uncommitted work: `git stash`, reset, then `git stash pop`.
4. **Commit trailer:** `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`.
5. **PR bodies** end with `🤖 Generated with [Claude Code](https://claude.com/claude-code)`.
6. **The user's email is private.** Cite the PCB reference books (`/workspace/pdfs`); never copy from them.
7. **The board repos** under `/workspace/boards` are read-only, except copying files out for testing.

---

## 3. Working setup

### Gate (run before every commit)
```bash
cargo fmt --all
cargo clippy -j 2 --workspace --all-targets -- -D warnings
cargo test -j 2 --workspace 2>&1 | grep -E '^test result|FAILED|panicked' | grep -v ' 0 failed;'
```

### Bench (every routing or DRC change; takes about 20–25 minutes)
Background jobs die when the Claude session ends, so start the bench detached and write a done marker:
```bash
S=<scratch dir>; rm -f $S/bN.json $S/bN.done
B=$(find /workspace/boards/*/hardware/kicad /workspace/boards/*/*/hardware/kicad -name '*.kicad_pcb' | tr '\n' ':')
cargo build -j 2 --release -p router-cli
OXIDE_KICAD_BOARDS=$B setsid nohup sh -c "timeout 6000 ./target/release/oxide-route bench \
  --baseline bench/baseline.json --jobs 1 --save $S/bN.json > $S/bN.md 2>$S/bN.err; echo \$? > $S/bN.done" \
  >/dev/null 2>&1 < /dev/null &
# then wait with a background `until [ -f $S/bN.done ] || ! pgrep -f 'oxide-route bench'; do sleep 5; done`
```
- `--only <substring>` runs a subset: `synthetic`, `kvm-bridge`, `caliper-slider`, `spinner-main`, and so on.
- The JSON is a list of cases with these fields: `routed`, `vias`, `pairs_coupled`, `worst_skew_ps`, `outside_ps`, `open_nets`, `router_drc`, `route_s`, `warnings{kind: count}`.

Compare a run against the baseline with this snippet:
```python
import json
def idx(p): return {c['name']: c for c in json.load(open(p))}
B, N = idx('bench/baseline.json'), idx('NEW.json')
for n in B:
    wo, wx = B[n]['warnings'], N[n]['warnings']
    g = {k: (wo.get(k, 0), wx.get(k, 0)) for k in set(wo) | set(wx) if wx.get(k, 0) != wo.get(k, 0)}
    ch = {k: (B[n].get(k), N[n].get(k)) for k in ['routed', 'vias', 'pairs_coupled', 'worst_skew_ps', 'outside_ps', 'open_nets', 'router_drc'] if B[n].get(k) != N[n].get(k)}
    if g or ch: print(n, ch, g)
```
- **Accepting a change:** copy the new JSON over `bench/baseline.json` and commit it with the change. Put the numbers in the commit message.
- **A lost connection or coupled pair on any board blocks a commit** (user decision). Find the cause first.
- A warning kind that grows counts as a regression. Accept it only with a stated reason: a stricter check, or pour-sliver noise of ±1–4 where copper moved under the 0.1 mm raster.

### Boards (18 bench cases)
| Case | Notes |
|---|---|
| synthetic-bga, synthetic-byte-lane (four pitches), dsn-fixture, kicad-mini | Built in, quick |
| dial-me-spinner-* (five boards) | KiCad DRC reports exist in `hardware/kicad/*/*-drc.rpt` and `hardware/fab/*/drc-parity.rpt`, useful to calibrate DRC against KiCad |
| prettycool-caliper-slider / scale | Slider is the dense one. It loses about 8 connections under most route-order or corridor-pricing changes. |
| prettycool-kvm-bridge, -hop, each also with `+planes` | About 200–440 s each. These have the HDMI, USB and SS pairs. |

kicad-cli is **not** available on the pod. To check that the KiCad writer and DRC agree, write the board with `--kicad-out`, copy the `.kicad_pro` / `.kicad_dru` next to the output, `load` it again, and run `--drc-out`.

---

## 4. User decisions so far

- Delay matching wins over pair corner clean-ups. A pair clean-up that costs skew is dropped.
- Hard rules (AngleGrid, SelfCrossing, Dangling, MidTrackTee) fail a run only through the opt-in `--fail-on`. Waivers live in sidecar `[[waivers]]`, and each needs a reason.
- A fix that loses connections on any bench board is not committed.
- Rules 18 and 19 (overlap checks) are **on hold** until the user's side shares its check definitions, so both sides grade the same way.
- **Open question for the user:** should delay detours count as legitimate length matching? Rule 14 says only tagged tuner meanders do. Current behaviour: detour bumps are reported as hairpins. The cleanup reroute trades a hairpinned detour for tuner meanders only when the tuned board is no further outside tolerance.

---

## 5. The user's layout-review rule list (20 rules) and status

All are DRC warnings in `crates/router-core/src/drc/layout.rs` unless noted.

| # | Rule | Status |
|---|---|---|
| 1 | ANGLE_GRID (hard) | Done. Chords of source arcs (`Board::arc_tracks`) are exempt. 0 on every bench board. |
| 2 | ANGLE_DRIFT | Done |
| 3 | SELF_CROSSING (hard) | Done. 0 on the bench. Pair loop cut, tuner and shove guards are in. |
| 4 | CORNER_90 | Reported. Mitre fixes plain nets. Pair legs are chamfered off the ribbon (PR #27). Corners between ribbon segments remain. |
| 5 | ACUTE_CORNER | `AcuteAngle` in `drc.rs`. Optimiser and pair clean-up fix most. |
| 6 | HAIRPIN | Done on every net. Only the tuner's tagged meanders (`Board::meander_tracks`) are exempt. Remaining hairpins are route-level detours (see §7). |
| 7 | UNNEEDED_BENDS (`ExtraBends`) | Done. Reported only where `simpler_route` finds a legal 0–2-bend route. `optimize::straighten` applies it. |
| 8 | DUPLICATE_SEGMENT | Done (tidy) |
| 9 | DANGLING (hard) | Done. Unused escape copper is removed. Byte-lane counts are expected (subset routing leaves escapes open). |
| 10 | MID_TRACK_TEE (hard) | Done |
| 11 | Daisy chain / branches (`BranchOffPad`) | Partly done. `rejoin_branches` (simple routes) plus the cleanup reroute. Dense boards need a lattice search that ends only at pads. |
| 12 | POWER_BRANCH | Reported |
| 13 | VIA_BUDGET | Reported. The cleanup and budget reroutes and, on the finished board, the via-budget stage (`keep_via_budgets`) reduce it; the rest needs several plain nets moved together or its way cuts a pour (see `docs/architecture.md` gap 17). |
| 14 | HS_PAIR_CLEANLINESS | Partly done. Unequal leg vias warn, and meanders are tagged. Pad-pitch and symmetry checks don't exist yet. |
| 15 | Route order / roll back after optimise steps | Every optimiser pass is transactional. Planned daisy chains were tried and failed (see `docs/architecture.md` gap 17). |
| 16 | POUR_EDGE_WRAP | Done (zone outline, report only). Outline straight/45° edges aren't checked. |
| 17 | POUR_SLIVER / starved thermals | Done. KiCad min_thickness and island removal are honoured. `StarvedThermal` (`drc.rs`) is calibrated to KiCad's reports. The router doesn't yet avoid blocking spokes. |
| 18 | NET_OVERLAP (hard) | On hold (waiting for the user's side to share its check definitions). Clearance DRC already covers shorts in our model. |
| 19 | SELF_OVERLAP (hard) | On hold. Partial coverage: duplicates, U-turn fold, tuner self-checks. |
| 20 | Keep locked / HS copper | Done. `hold_other_nets`, keep-existing without `--strip-routing`, the tidy leaves locked copper whole, byte-for-byte writer. |

Acceptance on the user's external board: rules 1, 3, 9 and 10 at 0; the others at 0 or waived.

---

## 6. Field-test issues on the user's external board (reports are on the user's machine, not in this repo)

| Bug | What | Status |
|---|---|---|
| N28 | Stub clean-up cut a GND tee that relied on a pour | Fixed in `604ff49` (a tee goes only if the net stays connected without pours). Needs re-checking in a field test. |
| N29 | Uncoupled length over-counted | Fixed in `604ff49` (measured as KiCad does). Needs re-checking. |
| N30 | A pair dropped on a second board copy, no rescue log | Rescue outcome appended to the reason in `604ff49`. Can't be reproduced here. |
| N31 | 199 vias and 199 tracks rejected by KiCad, router DRC 0 | Probable fix in `7a09d49`: `.kicad_dru` `via_diameter` / `hole_size` were skipped, class vias are now enlarged, and DRC checks router via drills. **Needs that board's `.kicad_dru` and the KiCad DRC lines to confirm.** |
| N32 | `--route-nets` edited other nets | Fixed in `da522ca` (`hold_other_nets`) |
| N33 | Existing copper not kept without `--strip-routing` | Fixed in `da522ca` |
| N34 | KiCad clearance 499 / shorts 55 vs router DRC 0 | Not reproduced. A subset reroute plus write plus read-back on kvm is clean. Likely a knock-on of N32 / N33 and the old writer. Needs a new field test. |
| N35 | Shorts between nets the run routed itself | Same as N34 |
| N36 | 180 off-45° segments | Not reproduced from routing (even on an odd grid). Probable cause: the writer turned kept source arcs into chords. Fixed by the byte-for-byte writer in `7a09d49`. Needs a new field test. |

---

## 7. Next steps, ranked

1. **Get PR #27 merged** (user).
2. **When the user sends new field-test results at current main:**
   - check N31–N36;
   - for N31 / N34 / N35 you need KiCad's DRC report lines (they name the rule and the required value) and the board's `.kicad_dru`.

   Likely gaps if anything remains: dru constraints that are still unsupported (`track_width` max with conditions such as `A.Type == 'track'` in lower case, `annular_width`, `Via_Type` conditions), and KiCad clearance semantics we don't model.
3. **Rules 18 and 19:** implement once the user's side shares its check definitions. Mirror their definitions:
   - a "join" is a shared node, or an on-layer path of at most max(4 × touch distance, 0.6 mm);
   - stacked runs 0–0.3 mm apart fail;
   - fold-backs under 30° fail;
   - clumps at pads fail.
4. **Remaining pair-leg hairpins on kvm** (7–13 per board): route-level detours over 1–4 mm, often through a pair via. The U-turn fold (`clean_joins`, in `astar.rs`) skips Us that contain a via. Fixing these needs either via-aware folding or changes to negotiation. Bench `kvm-bridge` and `synthetic` for skew and pairs.
5. **Branches off pads on dense boards** (caliper-slider: 8 `BranchOffPad` after the cleanup): a lattice search that ends only at pads (`docs/architecture.md` gap 17).
6. **GND hairpins:** the cleanup reroute skips nets with copper areas. Allowing them needs pour-aware judging (the `fill` raster is slow; keep it out of per-candidate loops).
7. **Starved thermals, router side:** price routing through another pad's spoke corridors (similar to `Env::antipad_crowding`). The DRC side is done.
8. **Rule 14 extras:** pad-pitch / symmetric breakout checks.
9. **Pours on a design's own copper:** `--clear-pour-edges` and `--cover-slivers` leave what needs
   another zone outline (a wider minimum width opens connections; `docs/architecture.md`, open gaps). Compare KiCad's findings
   item by item after them, with the board's `.kicad_dru` and `.kicad_pro` beside the written file: without
   them KiCad fills with other clearances.

---

## 8. Lessons learned (pitfalls)

- **Negotiation is chaotic.** Changing pair-leg copper *during* the search (for example in `join_fan`) moved negotiation and lost a pair on kvm-hop+planes. Pair clean-ups must stay after negotiation (`pair::clean_route` → `astar::clean_joins`), before phase matching.
- **Ribbon vertices are what phase matching finds pair tracks by.** Never delete one. Slide it instead (a zero-length ribbon segment is fine). The U-turn fold first failed silently because it skipped Us containing ribbon vertices.
- **Offset ribbon diagonals sit a snap step off exact 45°.** Direction tests in pair code use DRC's 0.5° tolerance (`ANGLE_TOLERANCE_DEG`), not exact octilinear tests.
- **The router's commit also runs the tidy** (`pathfinder::commit` → `tidy_nets(…, pairs=false, bypass=false)`). A tidy change alters the delays negotiation measures, and so changes routing. New trims that should only run in the optimiser must be gated (see the `bypass` flag).
- **Bench `route_s`** includes the cleanup reroute. Keep per-candidate judging cheap: `drc::layout::route_shape_rules` and not `layout_rules`. Full layout rules with pours cost about 0.8 s per call on caliper.
- **The `fill` raster (0.1 mm)** over-reports thin pieces. Judge pours the way KiCad refills them (`Zone::min_thickness`, `remove_islands`).
- **Calibrate DRC checks against the KiCad reports in the board repos** before trusting them. `StarvedThermal` first reported 68 on a board KiCad says has 0.
- **Python string-edit scripts:** `cargo fmt` rewraps lines, so match the current text, not the text you wrote. When a script asserts before writing, a failed anchor means nothing was written, and a later bench silently runs the old binary.
- **Clippy `allow` attributes** apply to the next item. Don't insert a helper between `#[allow(...)]` and its function.
- **`--route-nets` splits on commas.** Real net names can contain commas, so use `--route-nets-file`.

---

## 9. Key code locations

| Area | File |
|---|---|
| Layout rules, `simple_routes` / `simpler_route` / `route_legal`, `route_shape_rules` | `crates/router-core/src/drc/layout.rs` |
| DRC core, `StarvedThermal`, `ViaSize`, waivers | `crates/router-core/src/drc.rs` |
| Board (`arc_tracks`, `meander_tracks`, `Zone` fill settings, `set_*_fixed`) | `crates/router-core/src/board.rs` |
| Optimiser: tidy, `escape_stubs`, `remove_redundant_vias`, `rejoin_branches`, `straighten`, mitre | `crates/router-engine/src/optimize.rs` |
| `cleanup_reroute`, `route_board`, commit | `crates/router-engine/src/pathfinder.rs` |
| Pair clean-up `clean_joins` (loops, off-grid links, reversals, U-turns, acute and square corners) | `crates/router-engine/src/astar.rs` |
| Tuner (`poly_clear`, meanders, tags) | `crates/router-engine/src/tune.rs` |
| Shove (`make_room` guards) | `crates/router-engine/src/shove.rs` |
| `hold_other_nets` / `Held` | `crates/router-engine/src/lib.rs` |
| KiCad reader and byte-for-byte writer | `crates/router-dsn/src/kicad.rs` |
| `.kicad_dru` rules (via size rules, etc.) | `crates/router-dsn/src/kicad_dru.rs` |
| CLI (`run_route_and_post`, `--route-nets-file`, `--fail-on`, `--drc-out`) | `crates/router-cli/src/main.rs` |
| Known gaps and attempts that failed | `docs/architecture.md` (gap 17 holds the layout-rule history) |

The agent memory for this project holds the same constraints and decisions (its `MEMORY.md` index and the files it points to), including the private name list.
