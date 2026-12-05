#!/usr/bin/env python3
"""Turn fetched reference boards into benchmark fixtures in ``benchmarks/fixtures/<id>/``.

Per reference ``.kicad_pcb`` (KiCad does the work, through ``kicad-cli`` and ``pcbnew``):

1. ``<id>_reference.kicad_pcb``: the original, re-saved by the installed KiCad with its
   zones refilled, and KiCad's DRC report of it (``reference_drc.json``);
2. ``baseline.json``: wirelength, vias by kind, layer utilisation, net completion, per-net
   and per-differential-pair lengths and skew of the reference, plus its DRC status;
3. ``<id>_unrouted.kicad_pcb``: tracks, arcs, vias and teardrops removed, zones unfilled;
   footprints, pad nets, Edge.Cuts, rule areas, net classes and rules kept;
4. ``<id>.dsn``: Specctra export of the unrouted board (``pcbnew.ExportSpecctraDSN``);
5. with ``--constraints-template``: ``constraints.template.toml`` from the net classes.

    python benchmarks/prepare_fixtures.py                    # every fetched board
    python benchmarks/prepare_fixtures.py --tier 2
    python benchmarks/prepare_fixtures.py --pcb tests/fixtures/kicad/mini.kicad_pcb --id mini

Re-running skips fixtures that are up to date (same original file, same KiCad version);
``--force`` rebuilds. Run it with any Python 3.11+; KiCad's own Python is found
automatically (override with KICAD_CLI / KICAD_PYTHON).
"""

from __future__ import annotations

import argparse
import json
import platform
import shutil
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from oxbench import BASELINE_SCHEMA_VERSION, CORPUS_DIR, FIXTURES_DIR, MANIFEST  # noqa: E402
from oxbench import constraints as constraints_mod  # noqa: E402
from oxbench import corpus as corpus_mod  # noqa: E402
from oxbench import manifest as manifest_mod  # noqa: E402
from oxbench.drc import DrcFailed, run_drc  # noqa: E402
from oxbench.kicad import Kicad, KicadNotFound, config_label, find_kicad  # noqa: E402
from oxbench.metrics import board_state  # noqa: E402
from oxbench.worker import WorkerFailed, run_worker  # noqa: E402

#: Project files that belong to a board (same stem) and carry its rules. A KiCad 4/5
#: `.pro` is deliberately not copied: those versions keep the design rules and net classes
#: in the board file itself, and `pcbnew.LoadBoard` crashes (access violation, KiCad 10.0.8
#: on Windows) when it finds a legacy project to migrate beside the board.
SIDECARS = (".kicad_pro", ".kicad_dru")


def csv_set(values: list[str] | None) -> set[str]:
    return {v.strip() for item in values or [] for v in item.split(",") if v.strip()}


def write_json(path: Path, data: dict) -> None:
    tmp = path.with_name(path.name + ".tmp")
    with open(tmp, "w", encoding="utf-8", newline="\n") as f:
        json.dump(data, f, indent=1, sort_keys=False)
        f.write("\n")
    tmp.replace(path)


def copy_sidecars(src_pcb: Path, dst_pcb: Path, suffixes=SIDECARS) -> list[str]:
    """Copies ``<src stem>.<ext>`` to ``<dst stem>.<ext>`` for each project sidecar."""
    copied = []
    for ext in suffixes:
        src = src_pcb.with_suffix(ext)
        if src.is_file():
            shutil.copyfile(src, dst_pcb.with_suffix(ext))
            copied.append(dst_pcb.with_suffix(ext).name)
    return copied


def up_to_date(fx: Path, original_sha: str, kicad: Kicad, want_template: bool) -> bool:
    base = fx / "baseline.json"
    if not base.is_file():
        return False
    try:
        with open(base, encoding="utf-8") as f:
            data = json.load(f)
    except (OSError, ValueError):
        return False
    if data.get("schema_version") != BASELINE_SCHEMA_VERSION:
        return False
    if data.get("board", {}).get("original_sha256") != original_sha:
        return False
    if data.get("tools", {}).get("kicad_version") != kicad.version:
        return False
    if data.get("tools", {}).get("kicad_config") != config_label():
        return False
    fixture = data.get("fixture", {})
    needed = [fixture.get(k) for k in ("reference_pcb", "unrouted_pcb", "dsn") if fixture.get(k)]
    if want_template and not fixture.get("constraints_template"):
        return False
    return all((fx / name).is_file() for name in needed)


def prepare_kicad(
    *,
    board_id: str,
    meta: dict,
    original: Path,
    fx: Path,
    kicad: Kicad,
    refill: bool,
    want_template: bool,
    router_args: dict,
    lenient: bool,
    timeout: float,
    drc_timeout: float = 600,
    log=print,
) -> dict:
    """Builds one KiCad fixture; returns the baseline (also written to ``baseline.json``)."""
    work = fx / "work"
    src_dir = fx / "src"
    # Start clean: files of an earlier run (a stale project beside the board, say) must
    # not influence this one.
    for d in (work, src_dir):
        shutil.rmtree(d, ignore_errors=True)
        d.mkdir(parents=True, exist_ok=True)
    for stale in list(fx.glob(f"{board_id}_reference.*")) + list(fx.glob(f"{board_id}_unrouted.*")):
        stale.unlink()
    # baseline.json is what makes a directory a fixture: gone until this build succeeds, so
    # an interrupted or failed build is never picked up by the runner.
    (fx / "baseline.json").unlink(missing_ok=True)
    # KiCad only ever opens this private copy, never the cached original.
    src = src_dir / f"{board_id}.kicad_pcb"
    shutil.copyfile(original, src)
    copy_sidecars(original, src)

    reference = fx / f"{board_id}_reference.kicad_pcb"
    unrouted = fx / f"{board_id}_unrouted.kicad_pcb"
    dsn = fx / f"{board_id}.dsn"

    log("  reference: load, refill zones, measure")
    args = ["--src", src, "--dst", reference] + ([] if refill else ["--no-refill"])
    ref = run_worker(kicad, "reference", args, work / "reference.json", timeout=timeout)
    copy_sidecars(src, reference, (".kicad_dru",))

    log("  reference: kicad-cli pcb drc")
    drc, drc_s = run_drc(kicad, reference, fx / "reference_drc.json", timeout=min(timeout, drc_timeout))

    log("  unrouted: strip routing, export DSN")
    unr = run_worker(
        kicad, "unrouted", ["--src", src, "--dst", unrouted, "--dsn", dsn], work / "unrouted.json", timeout=timeout
    )
    copy_sidecars(src, unrouted, (".kicad_dru",))
    dsn_info = unr.get("dsn", {"ok": False, "error": "not attempted"})

    state = board_state(ref["metrics"], drc)
    template_name = None
    if want_template:
        template_name = "constraints.template.toml"
        text = constraints_mod.template(meta.get("title") or board_id, unr["netclasses"], unr["layers"], state["per_net"])
        (fx / template_name).write_text(text, encoding="utf-8", newline="\n")

    baseline = {
        "schema_version": BASELINE_SCHEMA_VERSION,
        "board": {
            "id": board_id,
            "kind": "kicad",
            **meta,
            "original_file": original.name,
            "original_sha256": corpus_mod.sha256_file(original),
        },
        "tools": {
            "kicad_version": kicad.version,
            "kicad_config": config_label(),
            "platform": platform.platform(),
            "prepared": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
            "seconds": {
                "reference": ref["wall_s"],
                "reference_drc": round(drc_s, 3),
                "unrouted": unr["wall_s"],
            },
        },
        "fixture": {
            "reference_pcb": reference.name,
            "unrouted_pcb": unrouted.name,
            "dsn": dsn.name if dsn_info.get("ok") else None,
            "dsn_export": dsn_info,
            "constraints_template": template_name,
            "zones_refilled": refill,
            "source_format_version": ref.get("source_format_version"),
            "router_args": router_args,
            "lenient": lenient,
        },
        "design": {
            "copper_layers": state["copper_layers"],
            "layers": unr["layers"],
            "footprints": state["footprints"],
            "pads": state["pads"],
            "nets_total": state["nets"]["total"],
            "nets_routable": state["nets"]["routable"],
            "board_mm": state["board_mm"],
            "netclasses": unr["netclasses"],
        },
        "connections": {
            # Ratsnest of the stripped board, zones unfilled: every connection there is.
            "total": unr["unconnected"],
            # What is left of it once the zones are filled (no tracks yet): the work a
            # router has to do, and the denominator of the completion rate.
            "after_zone_fill": unr.get("unconnected_zones_filled"),
            "removed": unr["removed"],
        },
        "reference": state,
    }
    write_json(fx / "baseline.json", baseline)
    return baseline


def prepare_dsn_only(*, board_id: str, meta: dict, original: Path, fx: Path, router_args: dict, lenient: bool) -> dict:
    """A Specctra-only fixture: nothing for KiCad to measure, the DSN is copied as is."""
    fx.mkdir(parents=True, exist_ok=True)
    dsn = fx / f"{board_id}.dsn"
    shutil.copyfile(original, dsn)
    baseline = {
        "schema_version": BASELINE_SCHEMA_VERSION,
        "board": {
            "id": board_id,
            "kind": "dsn-only",
            **meta,
            "original_file": original.name,
            "original_sha256": corpus_mod.sha256_file(original),
        },
        "tools": {
            "kicad_version": None,
            "kicad_config": None,
            "platform": platform.platform(),
            "prepared": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
            "seconds": {},
        },
        "fixture": {
            "reference_pcb": None,
            "unrouted_pcb": None,
            "dsn": dsn.name,
            "dsn_export": {"ok": True, "note": "shipped by the source project"},
            "constraints_template": None,
            "zones_refilled": False,
            "source_format_version": None,
            "router_args": router_args,
            "lenient": lenient,
        },
        "design": None,
        "connections": None,
        "reference": None,
    }
    write_json(fx / "baseline.json", baseline)
    return baseline


def summary_line(baseline: dict) -> str:
    ref = baseline.get("reference")
    if not ref:
        return "dsn-only fixture"
    d = ref["drc"]
    v = ref["vias"]
    dsn = "dsn ok" if baseline["fixture"]["dsn"] else f"NO DSN ({baseline['fixture']['dsn_export'].get('error')})"
    return (
        f"{ref['copper_layers']} layers, {baseline['connections']['total']} connections, "
        f"reference: {ref['wirelength_mm']:.0f} mm, {v['total']} vias "
        f"({v['through']} through / {v['blind_buried']} blind-buried / {v['micro']} micro), "
        f"DRC {d['errors']} errors / {d['warnings']} warnings / {d['unconnected']} unconnected; {dsn}"
    )


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--manifest", type=Path, default=MANIFEST)
    p.add_argument("--corpus-dir", type=Path, default=CORPUS_DIR)
    p.add_argument("--fixtures-dir", type=Path, default=FIXTURES_DIR)
    p.add_argument("--tier", action="append", help="only these tiers (comma-separated or repeated)")
    p.add_argument("--board", action="append", help="only boards whose id contains one of these")
    p.add_argument("--pcb", type=Path, help="prepare this .kicad_pcb instead of the corpus (needs --id)")
    p.add_argument("--id", help="fixture id for --pcb")
    p.add_argument("--pcb-tier", type=int, default=2, help="tier recorded for --pcb (default 2)")
    p.add_argument("--constraints-template", action="store_true", help="also write constraints.template.toml")
    p.add_argument("--no-refill", action="store_true", help="keep the reference board's stored zone fills")
    p.add_argument("--force", action="store_true", help="rebuild fixtures that are up to date")
    p.add_argument("--timeout", type=float, default=3600, help="seconds per KiCad step (default 3600)")
    p.add_argument("--drc-timeout", type=float, default=600,
                   help="seconds per kicad-cli DRC attempt; a stalled run is retried twice (default 600)")
    a = p.parse_args(argv)
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(line_buffering=True)  # progress lines show up when piped

    jobs: list[dict] = []
    if a.pcb:
        if not a.id:
            p.error("--pcb needs --id")
        if not a.pcb.is_file():
            p.error(f"{a.pcb} does not exist")
        jobs.append(
            {
                "id": a.id,
                "kind": "kicad",
                "original": a.pcb.resolve(),
                "meta": {"title": a.pcb.stem, "tier": a.pcb_tier, "status": "local", "source": "", "commit": "", "licence": ""},
                "router_args": {"common": [], "dsn": [], "kicad": []},
                "lenient": False,
            }
        )
    else:
        try:
            manifest = manifest_mod.load(a.manifest)
        except (manifest_mod.ManifestError, OSError) as e:
            print(f"error: {e}", file=sys.stderr)
            return 2
        tiers = {int(t) for t in csv_set(a.tier)} or None
        for b in manifest.select(tiers, csv_set(a.board) or None):
            if not b.fetchable:
                continue
            if not corpus_mod.is_fetched(b, a.corpus_dir):
                print(f"skip  {b.id}: not fetched (run fetch_corpus.py)")
                continue
            rel = b.pcb if b.kind == "kicad" else b.dsn
            jobs.append(
                {
                    "id": b.id,
                    "kind": b.kind,
                    "original": a.corpus_dir / b.id / rel,
                    "meta": {
                        "title": b.title,
                        "tier": b.tier,
                        "status": b.status,
                        "source": b.source or manifest.archives[b.archive].url,
                        "commit": b.commit,
                        "licence": b.licence,
                    },
                    "router_args": {
                        "common": list(b.router_args),
                        "dsn": list(b.router_args_dsn),
                        "kicad": list(b.router_args_kicad),
                    },
                    "lenient": b.lenient,
                }
            )
    if not jobs:
        print("nothing to prepare")
        return 0

    kicad = None
    if any(j["kind"] == "kicad" for j in jobs):
        try:
            kicad = find_kicad()
        except KicadNotFound as e:
            print(f"error: {e}", file=sys.stderr)
            return 2
        print(f"KiCad {kicad.version}: {kicad.cli}")

    failed = 0
    for j in jobs:
        fx = a.fixtures_dir / j["id"]
        sha = corpus_mod.sha256_file(j["original"])
        try:
            if j["kind"] == "dsn-only":
                baseline = prepare_dsn_only(
                    board_id=j["id"], meta=j["meta"], original=j["original"], fx=fx,
                    router_args=j["router_args"], lenient=j["lenient"],
                )
            elif not a.force and up_to_date(fx, sha, kicad, a.constraints_template):
                with open(fx / "baseline.json", encoding="utf-8") as f:
                    baseline = json.load(f)
                # Router options live in the manifest; keep the fixture's copy current.
                if baseline["fixture"].get("router_args") != j["router_args"] or baseline["fixture"].get("lenient") != j["lenient"]:
                    baseline["fixture"]["router_args"] = j["router_args"]
                    baseline["fixture"]["lenient"] = j["lenient"]
                    write_json(fx / "baseline.json", baseline)
                print(f"ok    {j['id']}: up to date ({summary_line(baseline)})")
                continue
            else:
                print(f"prep  {j['id']}")
                baseline = prepare_kicad(
                    board_id=j["id"], meta=j["meta"], original=j["original"], fx=fx, kicad=kicad,
                    refill=not a.no_refill, want_template=a.constraints_template,
                    router_args=j["router_args"], lenient=j["lenient"], timeout=a.timeout,
                    drc_timeout=a.drc_timeout,
                )
        except (WorkerFailed, DrcFailed, OSError) as e:
            print(f"FAIL  {j['id']}: {e}", file=sys.stderr)
            failed += 1
            continue
        print(f"ok    {j['id']}: {summary_line(baseline)}")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
