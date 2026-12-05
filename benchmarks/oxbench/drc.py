"""Running ``kicad-cli pcb drc`` and condensing its JSON report."""

from __future__ import annotations

import json
import re
from pathlib import Path

from . import proc
from .kicad import Kicad, worker_env

#: Violation types that copper placed by a router can cause, directly (clearance, shorts,
#: widths, dangling ends) or through the zone fill that follows it (starved thermals,
#: isolated islands). Everything else (courtyards, silkscreen, library mismatches, text,
#: ...) comes with the footprints and is the same on the reference and the routed board.
ROUTING_TYPES = frozenset(
    {
        "clearance",
        "shorting_items",
        "tracks_crossing",
        "track_dangling",
        "via_dangling",
        "hole_clearance",
        "hole_to_hole",
        "copper_edge_clearance",
        "track_width",
        "track_angle",
        "track_segment_length",
        "annular_width",
        "drill_out_of_range",
        "via_diameter",
        "microvia_drill_out_of_range",
        "padstack",
        "items_not_allowed",
        "zones_intersect",
        "isolated_copper",
        "starved_thermal",
        "length_out_of_range",
        "skew_out_of_range",
        "too_many_vias",
        "diff_pair_gap_out_of_range",
        "diff_pair_uncoupled_length_too_long",
        "connection_width",
        "creepage",
        "solder_mask_bridge",
    }
)

# "Pad 1 [SIG] of R1 on F.Cu", "PTH pad 2 [GND] of J1", "Track [A] on F.Cu, length 1 mm",
# "Via [B] on F.Cu - B.Cu", "Zone [GND] on F.Cu". Net names may contain brackets, so take
# the widest bracketed run that is followed by " of " / " on ".
_NET = re.compile(r"\[(.*)\] (?:of|on)\b")


def item_net(description: str) -> str | None:
    """Net name out of one DRC item description, ``None`` when it names none."""
    m = _NET.search(description or "")
    if m:
        return m.group(1)
    m = re.search(r"\[(.*)\]", description or "")
    return m.group(1) if m else None


def summarise(report: dict) -> dict:
    """Condenses a kicad-cli DRC JSON report (``drc.v1``) into counts.

    Returns ``errors`` / ``warnings`` (violations, unconnected items excluded),
    ``routing_errors`` (errors of :data:`ROUTING_TYPES`), ``unconnected`` (number of
    missing connections), ``unconnected_nets`` (sorted net names with at least one missing
    connection), ``by_type`` (``{type: {"error": n, "warning": n}}``) and
    ``schematic_parity`` (count).
    """
    by_type: dict[str, dict[str, int]] = {}
    errors = warnings = routing_errors = 0
    for v in report.get("violations", []):
        sev = v.get("severity", "error")
        kind = v.get("type", "unknown")
        slot = by_type.setdefault(kind, {"error": 0, "warning": 0})
        if sev == "error":
            slot["error"] += 1
            errors += 1
            if kind in ROUTING_TYPES:
                routing_errors += 1
        elif sev == "warning":
            slot["warning"] += 1
            warnings += 1
    nets: set[str] = set()
    unconnected = report.get("unconnected_items", [])
    for u in unconnected:
        for item in u.get("items", []):
            net = item_net(item.get("description", ""))
            if net:
                nets.add(net)
    return {
        "clean": errors == 0 and not unconnected,
        "errors": errors,
        "warnings": warnings,
        "routing_errors": routing_errors,
        "unconnected": len(unconnected),
        "unconnected_nets": sorted(nets),
        "by_type": {k: by_type[k] for k in sorted(by_type)},
        "schematic_parity": len(report.get("schematic_parity", [])),
        "kicad_version": report.get("kicad_version", ""),
    }


class DrcFailed(RuntimeError):
    pass


def run_drc(
    kicad: Kicad,
    board: str | Path,
    out_json: str | Path,
    *,
    refill_zones: bool = False,
    all_track_errors: bool = True,
    timeout: float = 600,
    attempts: int = 3,
) -> tuple[dict, float]:
    """Runs KiCad's DRC on ``board``; returns ``(summary, seconds of the run that worked)``.

    Errors and warnings are reported (exclusions are not). With ``refill_zones`` the zones
    are refilled in memory first (the board file is not rewritten).

    A run that exceeds ``timeout`` is killed and tried again, up to ``attempts`` times.
    ``kicad-cli pcb drc`` loads every installed footprint library (well over 1 GB) for its
    library-parity checks, and on a busy machine that step was seen to stall for minutes at
    no CPU use in one run and take seconds in the next.
    """
    out_json = Path(out_json)
    cmd = [kicad.cli, "pcb", "drc", "--format", "json", "--severity-error", "--severity-warning", "--units", "mm"]
    if all_track_errors:
        cmd.append("--all-track-errors")
    if refill_zones:
        cmd.append("--refill-zones")
    cmd += ["--output", str(out_json), str(board)]
    log = out_json.with_suffix(".log")
    for _ in range(max(1, attempts)):
        out_json.unlink(missing_ok=True)
        r = proc.run(cmd, timeout=timeout, env=worker_env(), stdout_path=log, stderr_path=log)
        if not r.timed_out:
            break
    else:
        raise DrcFailed(f"kicad-cli pcb drc timed out after {timeout:.0f} s, {max(1, attempts)} times, on {board}")
    if not out_json.is_file():
        raise DrcFailed(f"kicad-cli pcb drc wrote no report for {board} (exit {r.exit_code}): {proc.tail(log, 5)}")
    with open(out_json, encoding="utf-8") as f:
        report = json.load(f)
    return summarise(report), r.wall_s
