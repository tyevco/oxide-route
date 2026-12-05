#!/usr/bin/env python3
"""Route the prepared fixtures with oxide-route and let KiCad judge the result.

Per fixture and mode:

``dsn``    ``oxide-route load <id>.dsn --route --optimize --ses <id>.ses``; the session is
           imported into the unrouted board with ``pcbnew.ImportSpecctraSES``;
``kicad``  ``oxide-route load <id>_unrouted.kicad_pcb --route --optimize --kicad-out ...``
           (oxide-route's native KiCad reader and writer).

Either way KiCad then refills the zones (``ZONE_FILLER``), saves
``<id>_routed.kicad_pcb`` and runs ``kicad-cli pcb drc``. The routed board is compared
with the fixture's ``baseline.json``: completion (KiCad's unconnected items), DRC
violations by type against the reference, wirelength and via ratios, pair and bus skew.

    python benchmarks/run_benchmarks.py --oxide-route target/release/oxide-route
    python benchmarks/run_benchmarks.py --tier 2 --mode both
    python benchmarks/run_benchmarks.py --board mini --baseline-report old/report.json

Prints a Markdown table, writes ``results/report.json`` (and ``report.md``). With
``--baseline-report`` the exit status is 1 when completion drops, new DRC errors appear or
wirelength / vias regress beyond the thresholds. Exit status 2: setup problem (no KiCad,
no router binary, no fixtures); 3: ``--strict`` and some board did not run to the end.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import platform
import shutil
import subprocess
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from oxbench import FIXTURES_DIR, REPORT_SCHEMA_VERSION, RESULTS_DIR  # noqa: E402
from oxbench import compare as compare_mod  # noqa: E402
from oxbench import proc  # noqa: E402
from oxbench.drc import DrcFailed, run_drc  # noqa: E402
from oxbench.kicad import Kicad, KicadNotFound, config_label, find_kicad  # noqa: E402
from oxbench.metrics import board_state, groups_of  # noqa: E402
from oxbench.worker import WorkerFailed, run_worker  # noqa: E402

MODES = ("dsn", "kicad")


def csv_set(values: list[str] | None) -> set[str]:
    return {v.strip() for item in values or [] for v in item.split(",") if v.strip()}


def find_router(arg: str | None) -> Path:
    """The oxide-route binary: ``--oxide-route`` or ``$OXIDE_ROUTE``; no default location."""
    value = arg or os.environ.get("OXIDE_ROUTE")
    if not value:
        raise FileNotFoundError("give the router binary with --oxide-route or the OXIDE_ROUTE environment variable")
    path = Path(value)
    if not path.is_file() and sys.platform == "win32" and path.with_suffix(".exe").is_file():
        path = path.with_suffix(".exe")
    if not path.is_file():
        found = shutil.which(value)
        if not found:
            raise FileNotFoundError(f"router binary {value} does not exist")
        path = Path(found)
    return path.resolve()


def router_version(router: Path) -> str:
    try:
        r = subprocess.run([str(router), "--version"], capture_output=True, text=True, timeout=60)
        return r.stdout.strip() or r.stderr.strip()
    except (OSError, subprocess.TimeoutExpired) as e:
        return f"unknown ({e})"


def discover(fixtures_dir: Path, tiers: set[int] | None, ids: set[str] | None) -> list[tuple[Path, dict]]:
    """Prepared fixtures (directories with a ``baseline.json``), filtered, in id order."""
    out = []
    if not fixtures_dir.is_dir():
        return out
    for fx in sorted(p for p in fixtures_dir.iterdir() if (p / "baseline.json").is_file()):
        with open(fx / "baseline.json", encoding="utf-8") as f:
            baseline = json.load(f)
        board = baseline["board"]
        if tiers and board.get("tier") not in tiers:
            continue
        if ids and not any(board["id"] == i or i in board["id"] for i in ids):
            continue
        out.append((fx, baseline))
    out.sort(key=lambda t: (t[1]["board"].get("tier", 9), t[1]["board"]["id"]))
    return out


def own_numbers(summary: dict) -> dict:
    """oxide-route's own account of the run, from its ``--json`` summary."""
    route = summary.get("route") or {}
    pairs = route.get("pairs") or []
    routed, failed = route.get("routed"), route.get("failed") or []
    done = None
    if routed is not None and routed + len(failed) > 0:
        done = round(routed / (routed + len(failed)), 6)
    return {
        "connections_routed": routed,
        "connections_failed": len(failed),
        "completion": done,
        "converged": route.get("converged"),
        "passes": len(route.get("iterations") or []),
        "airwires_left": (summary.get("ratsnest") or {}).get("airwires"),
        "incomplete_nets": (summary.get("ratsnest") or {}).get("incomplete_nets"),
        "drc_violations": (summary.get("drc") or {}).get("violations"),
        "tracks": route.get("tracks"),
        "vias": route.get("vias"),
        "length_mm": route.get("length_mm"),
        "pairs": len(pairs),
        "pairs_coupled": sum(1 for p in pairs if p.get("coupled")),
        "max_pair_skew_ps": max((abs(p.get("skew_ps") or 0.0) for p in pairs), default=None),
        "input_warnings": len((summary.get("input") or {}).get("warnings") or []),
        "failed_sample": failed[:10],
    }


def transfer_check(summary: dict, mode: str, metrics: dict) -> dict:
    """What the router says it wrote against what KiCad holds after loading it.

    Segment and via counts must agree exactly: a difference means the session or board
    writer produced something KiCad dropped or read differently.
    """
    wrote = summary.get("ses" if mode == "dsn" else "kicad") or {}
    out = {
        "router_segments": wrote.get("segments"),
        "kicad_segments": metrics["segments"] + metrics["arcs"],
        "router_vias": wrote.get("vias"),
        "kicad_vias": metrics["vias"]["total"],
    }
    out["match"] = out["router_segments"] == out["kicad_segments"] and out["router_vias"] == out["kicad_vias"]
    return out


def phases(summary: dict) -> dict:
    out = {}
    for name in ("fanout", "route", "optimize", "tune", "drc"):
        section = summary.get(name)
        if isinstance(section, dict) and section.get("elapsed_ms") is not None:
            out[name] = round(section["elapsed_ms"], 3)
    if summary.get("elapsed_ms") is not None:
        out["total"] = round(summary["elapsed_ms"], 3)
    return out


def run_router(cmd: list[str], out: Path, timeout: float, threads: int | None) -> tuple[dict, dict | None, str | None]:
    """Runs oxide-route; returns ``(router record, parsed summary or None, error or None)``."""
    env = dict(os.environ)
    if threads:
        env["RAYON_NUM_THREADS"] = str(threads)
    stdout, stderr = out / "router.stdout.json", out / "router.stderr.log"
    r = proc.run(cmd, timeout=timeout, env=env, stdout_path=stdout, stderr_path=stderr)
    record = {
        "command": [Path(cmd[0]).name, *cmd[1:]],
        "exit_code": r.exit_code,
        "timed_out": r.timed_out,
        "wall_s": round(r.wall_s, 3),
        "peak_rss_bytes": r.peak_rss_bytes,
        "phases_ms": {},
        "own": None,
    }
    if r.timed_out:
        return record, None, f"oxide-route exceeded the {timeout:.0f} s timeout"
    if r.exit_code != 0:
        return record, None, f"oxide-route exited with {r.exit_code}: {proc.tail(stderr, 6)}"
    try:
        with open(stdout, encoding="utf-8") as f:
            summary = json.load(f)
    except (OSError, ValueError) as e:
        return record, None, f"oxide-route --json printed no valid summary: {e}"
    record["phases_ms"] = phases(summary)
    record["own"] = own_numbers(summary)
    return record, summary, None


def run_case(
    *,
    fx: Path,
    baseline: dict,
    mode: str,
    router: Path,
    kicad: Kicad | None,
    results_dir: Path,
    timeout: float,
    kicad_timeout: float,
    drc_timeout: float = 600,
    extra_args: list[str],
    lenient: bool,
    use_constraints: bool,
    threads: int | None,
    keep_per_net: bool,
    reuse_routes: bool = False,
    log=print,
) -> dict:
    board = baseline["board"]
    bid, kind = board["id"], board.get("kind", "kicad")
    fixture = baseline["fixture"]
    out = results_dir / bid / mode
    saved = out / "router.json"
    reusing = reuse_routes and saved.is_file()
    if out.exists() and not reusing:
        shutil.rmtree(out)
    out.mkdir(parents=True, exist_ok=True)
    result = {
        "board": bid,
        "title": board.get("title", ""),
        "tier": board.get("tier"),
        "kind": kind,
        "mode": mode,
        "copper_layers": (baseline.get("design") or {}).get("copper_layers"),
        "status": "ok",
        "error": None,
        "router": None,
        "harness_s": {},
        "transfer": None,
        "routed": None,
        "compare": None,
        "artifacts": {"dir": f"{bid}/{mode}"},
    }

    def fail(status: str, message: str) -> dict:
        result["status"], result["error"] = status, " ".join(message.split())[:1500]
        return result

    args = list(fixture.get("router_args", {}).get("common", [])) + list(fixture.get("router_args", {}).get(mode, []))
    args += extra_args
    if (lenient or fixture.get("lenient")) and "--lenient" not in args:
        args.append("--lenient")
    constraints = fx / "constraints.toml"
    if use_constraints and constraints.is_file():
        args += ["--constraints", str(constraints)]
    ses = out / f"{bid}.ses"
    raw = out / f"{bid}_router.kicad_pcb"
    routed = out / f"{bid}_routed.kicad_pcb"
    base_cmd = [str(router), "--json", "load"]
    if mode == "dsn":
        if not fixture.get("dsn"):
            return fail("skipped", f"no DSN: {fixture.get('dsn_export', {}).get('error', 'KiCad could not export one')}")
        cmd = base_cmd + [str(fx / fixture["dsn"]), "--route", "--optimize", "--ses", str(ses)]
    else:
        if kind != "kicad":
            return fail("skipped", "a Specctra-only fixture has no KiCad board")
        cmd = base_cmd + [str(fx / fixture["unrouted_pcb"]), "--route", "--optimize", "--kicad-out", str(raw)]
    cmd += ["--out-dir", str(out / "render")] + args

    if reusing:
        # The route of an earlier run stands; only KiCad's judgement is redone.
        log(f"  route ({mode}): reusing the saved run")
        with open(saved, encoding="utf-8") as f:
            kept = json.load(f)
        record, error, summary = kept["record"], kept["error"], None
        if not error:
            with open(out / "router.stdout.json", encoding="utf-8") as f:
                summary = json.load(f)
    else:
        log(f"  route ({mode})")
        record, summary, error = run_router(cmd, out, timeout, threads)
        with open(saved, "w", encoding="utf-8") as f:
            json.dump({"record": record, "error": error}, f, indent=1)
    result["router"] = record
    if error:
        return fail("router_timeout" if record["timed_out"] else "router_error", error)

    if kind != "kicad":
        # Nothing for KiCad to open: the router's own numbers are all there is.
        result["status"] = "ok"
        result["artifacts"]["ses"] = ses.name if ses.is_file() else None
        return result

    unrouted = fx / fixture["unrouted_pcb"]
    try:
        if mode == "dsn":
            if not ses.is_file():
                return fail("router_error", "oxide-route wrote no .ses file")
            log("  import session, refill zones")
            w = run_worker(
                kicad, "routed", ["--board", unrouted, "--ses", ses, "--dst", routed],
                out / "routed.json", timeout=kicad_timeout,
            )
        else:
            if not raw.is_file():
                return fail("router_error", "oxide-route wrote no routed .kicad_pcb")
            # The rules KiCad judges by must travel with the board: same project, same custom rules.
            for ext in (".kicad_pro", ".kicad_dru"):
                if unrouted.with_suffix(ext).is_file():
                    shutil.copyfile(unrouted.with_suffix(ext), raw.with_suffix(ext))
            log("  load routed board, refill zones")
            w = run_worker(kicad, "routed", ["--board", raw, "--dst", routed], out / "routed.json", timeout=kicad_timeout)
    except WorkerFailed as e:
        return fail("import_error", str(e))
    if unrouted.with_suffix(".kicad_dru").is_file():
        shutil.copyfile(unrouted.with_suffix(".kicad_dru"), routed.with_suffix(".kicad_dru"))
    result["harness_s"]["import_fill"] = w["wall_s"]
    result["artifacts"].update({"routed_pcb": routed.name, "ses": ses.name if mode == "dsn" else None})
    if mode == "dsn":
        result["harness_s"]["ses_tracks_imported"] = w.get("import", {}).get("tracks_after")

    log("  kicad-cli pcb drc")
    try:
        drc, drc_s = run_drc(kicad, routed, out / "drc.json", timeout=drc_timeout)
    except DrcFailed as e:
        return fail("drc_error", str(e))
    result["harness_s"]["drc"] = round(drc_s, 3)
    result["artifacts"]["drc_json"] = "drc.json"

    result["transfer"] = transfer_check(summary, mode, w["metrics"])
    pairs, buses = groups_of(baseline["reference"])
    state = board_state(w["metrics"], drc, pairs, buses)
    result["compare"] = compare_mod.compare(baseline, state)
    if not keep_per_net:
        state = {k: v for k, v in state.items() if k != "per_net"}
    result["routed"] = state
    return result


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--oxide-route", help="path of the oxide-route binary (or set OXIDE_ROUTE)")
    p.add_argument("--mode", choices=(*MODES, "both"), default="dsn", help="front end to exercise (default dsn)")
    p.add_argument("--fixtures-dir", type=Path, default=FIXTURES_DIR)
    p.add_argument("--results-dir", type=Path, default=RESULTS_DIR)
    p.add_argument("--tier", action="append", help="only these tiers (comma-separated or repeated)")
    p.add_argument("--board", action="append", help="only boards whose id contains one of these")
    p.add_argument("--timeout", type=float, default=1800, help="seconds per oxide-route run (default 1800)")
    p.add_argument("--drc-timeout", type=float, default=600,
                   help="seconds per kicad-cli DRC attempt; a stalled run is retried twice (default 600)")
    p.add_argument("--kicad-timeout", type=float, default=3600, help="seconds per KiCad step (default 3600)")
    p.add_argument("--router-arg", action="append", default=[], metavar="ARG",
                   help="extra oxide-route argument, repeatable (e.g. --router-arg=--fanout)")
    p.add_argument("--router-threads", type=int, help="RAYON_NUM_THREADS for oxide-route (default: its own)")
    p.add_argument("--lenient", action="store_true", help="pass --lenient to oxide-route for every board")
    p.add_argument("--use-constraints", action="store_true",
                   help="pass a fixture's constraints.toml to oxide-route when it has one")
    p.add_argument("--per-net", action="store_true", help="keep per-net lengths of routed boards in the report")
    p.add_argument("--reuse-routes", action="store_true",
                   help="do not route boards whose router output is already in the results directory; "
                        "redo only the KiCad import, zone fill, DRC and comparison")
    p.add_argument("--output", type=Path, help="report path (default <results-dir>/report.json)")
    p.add_argument("--strict", action="store_true", help="exit 3 when a board did not run to the end")
    p.add_argument("--render", type=Path, nargs="+", metavar="REPORT",
                   help="route nothing: print the Markdown table of existing report.json files (merged)")
    g = p.add_argument_group("regression check")
    g.add_argument("--baseline-report", type=Path, help="earlier report.json to compare with")
    g.add_argument("--thresholds", type=Path, help="JSON file: {\"default\": {...}, \"boards\": {\"<id>[:mode]\": {...}}}")
    g.add_argument("--max-completion-drop", type=float, help="allowed completion drop, fraction (default 0)")
    g.add_argument("--max-new-drc-errors", type=int, help="allowed new KiCad DRC errors (default 0)")
    g.add_argument("--drc-routing-only", action="store_const", const=True,
                   help="count only routing-related DRC types as new errors")
    g.add_argument("--max-wirelength-increase", type=float, help="allowed wirelength growth, fraction (default 0.05)")
    g.add_argument("--max-via-increase", type=float, help="allowed via growth, fraction (default 0.10)")
    g.add_argument("--via-slack", type=int, help="vias allowed on top of the fraction (default 2)")
    g.add_argument("--max-pair-skew-increase-mm", type=float, help="allowed growth of the worst pair skew (off)")
    g.add_argument("--max-bus-skew-increase-mm", type=float, help="allowed growth of the worst bus spread (off)")
    g.add_argument("--max-runtime-increase", type=float, help="allowed router time growth, fraction (off)")
    g.add_argument("--require-all", action="store_const", const=True,
                   help="a board of the baseline report missing from this run is a regression")
    a = p.parse_args(argv)

    if a.render:
        merged = {"results": []}
        try:
            for path in a.render:
                with open(path, encoding="utf-8") as f:
                    merged["results"] += json.load(f)["results"]
        except (OSError, ValueError, KeyError) as e:
            print(f"error: {e}", file=sys.stderr)
            return 2
        merged["results"].sort(key=lambda r: (r.get("tier") or 9, r["board"], r["mode"]))
        if hasattr(sys.stdout, "reconfigure"):
            sys.stdout.reconfigure(encoding="utf-8", errors="replace")
        changes = compare_mod.drc_changes_markdown(merged)
        print(compare_mod.markdown_table(merged) + ("\n" + changes if changes else ""))
        return 0

    try:
        router = find_router(a.oxide_route)
    except FileNotFoundError as e:
        print(f"error: {e}", file=sys.stderr)
        return 2
    try:
        thresholds = compare_mod.load_thresholds(
            a.thresholds,
            {
                k: getattr(a, k)
                for k in (
                    "max_completion_drop", "max_new_drc_errors", "drc_routing_only", "max_wirelength_increase",
                    "max_via_increase", "via_slack", "max_pair_skew_increase_mm", "max_bus_skew_increase_mm",
                    "max_runtime_increase", "require_all",
                )
            },
        )
        previous = None
        if a.baseline_report:
            with open(a.baseline_report, encoding="utf-8") as f:
                previous = json.load(f)
    except (OSError, ValueError) as e:
        print(f"error: {e}", file=sys.stderr)
        return 2

    tiers = {int(t) for t in csv_set(a.tier)} or None
    fixtures = discover(a.fixtures_dir, tiers, csv_set(a.board) or None)
    if not fixtures:
        print(f"error: no prepared fixtures match in {a.fixtures_dir} (run prepare_fixtures.py)", file=sys.stderr)
        return 2
    modes = list(MODES) if a.mode == "both" else [a.mode]

    kicad = None
    if any(b["board"].get("kind", "kicad") == "kicad" for _, b in fixtures):
        try:
            kicad = find_kicad()
        except KicadNotFound as e:
            print(f"error: {e}", file=sys.stderr)
            return 2

    a.results_dir.mkdir(parents=True, exist_ok=True)
    version = router_version(router)
    print(f"router: {router} ({version}); KiCad {kicad.version if kicad else 'not needed'}", file=sys.stderr)

    results = []
    for fx, baseline in fixtures:
        for mode in modes:
            kind = baseline["board"].get("kind", "kicad")
            if kind != "kicad" and mode == "kicad":
                continue
            print(f"run   {baseline['board']['id']} [{mode}]", file=sys.stderr)
            t0 = time.perf_counter()
            r = run_case(
                fx=fx, baseline=baseline, mode=mode, router=router, kicad=kicad, results_dir=a.results_dir,
                timeout=a.timeout, kicad_timeout=a.kicad_timeout, drc_timeout=a.drc_timeout, extra_args=a.router_arg,
                lenient=a.lenient,
                use_constraints=a.use_constraints, threads=a.router_threads, keep_per_net=a.per_net,
                reuse_routes=a.reuse_routes,
                log=lambda m: print(m, file=sys.stderr),
            )
            r["harness_s"]["total"] = round(time.perf_counter() - t0, 3)
            c = r.get("compare")
            note = f"completion {c['completion']:.1%}, {c['drc']['new_errors']} new DRC errors" if c else (r["error"] or "")
            print(f"      -> {r['status']} {note}", file=sys.stderr)
            results.append(r)

    with open(router, "rb") as f:
        digest = hashlib.sha256(f.read()).hexdigest()
    report = {
        "schema_version": REPORT_SCHEMA_VERSION,
        "generated": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "tools": {
            "oxide_route_version": version,
            "oxide_route_sha256": digest,
            "kicad_version": kicad.version if kicad else None,
            "kicad_config": config_label() if kicad else None,
            "platform": platform.platform(),
            "python": platform.python_version(),
        },
        "options": {
            "modes": modes,
            "timeout_s": a.timeout,
            "router_args": a.router_arg,
            "router_threads": a.router_threads,
            "lenient": a.lenient,
            "use_constraints": a.use_constraints,
        },
        "thresholds": thresholds.to_dict(),
        "results": results,
        "regressions": None,
        "summary": {
            "cases": len(results),
            "ok": sum(1 for r in results if r["status"] == "ok"),
            "not_ok": sum(1 for r in results if r["status"] != "ok"),
        },
    }
    regress = None
    if previous is not None:
        regress = compare_mod.regressions(previous, report, thresholds)
        report["regressions"] = {"baseline_report": str(a.baseline_report), "items": regress}
        report["summary"]["regressions"] = len(regress)

    out_path = a.output or (a.results_dir / "report.json")
    out_path.parent.mkdir(parents=True, exist_ok=True)
    tmp = out_path.with_name(out_path.name + ".tmp")
    with open(tmp, "w", encoding="utf-8", newline="\n") as f:
        json.dump(report, f, indent=1)
        f.write("\n")
    tmp.replace(out_path)

    table = compare_mod.markdown_table(report)
    changes = compare_mod.drc_changes_markdown(report)
    if changes:
        table += "\n" + changes
    if regress is not None:
        table += "\n" + compare_mod.regressions_markdown(regress)
    out_path.with_suffix(".md").write_text(table, encoding="utf-8", newline="\n")
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    print(table)
    print(f"report: {out_path}", file=sys.stderr)

    if regress:
        return 1
    if a.strict and report["summary"]["not_ok"]:
        return 3
    return 0


if __name__ == "__main__":
    sys.exit(main())
