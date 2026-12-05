"""Comparing a routed board with its reference, and one report with an earlier one."""

from __future__ import annotations

import json
from dataclasses import asdict, dataclass, fields
from pathlib import Path


def _ratio(new: float, old: float) -> float | None:
    return round(new / old, 4) if old else None


def _mean(values: list[float]) -> float:
    return round(sum(values) / len(values), 4) if values else 0.0


def compare(baseline: dict, routed: dict) -> dict:
    """Routed board state against the fixture's ``baseline.json``.

    Completion is KiCad's: ``1 - unconnected / connections_total``. Both numbers are taken
    with the zones filled: the total is the ratsnest of the stripped board once its zones
    are filled (what is left for tracks to do), and ``unconnected`` is what KiCad's DRC
    reports on the routed, refilled board. An unrouted board therefore scores 0, whatever
    its pours connect by themselves. ``connections_all`` is the ratsnest with zones unfilled.
    """
    ref = baseline["reference"]
    everything = baseline["connections"]["total"]
    total = baseline["connections"].get("after_zone_fill")
    if total is None:
        total = everything
    rdrc, xdrc = ref["drc"], routed["drc"]

    def completion(unconnected: int) -> float:
        if total <= 0:
            return 1.0
        return round(max(0.0, 1.0 - unconnected / total), 6)

    by_type = {}
    new_errors = new_routing_errors = 0
    from .drc import ROUTING_TYPES

    for kind in sorted(set(rdrc["by_type"]) | set(xdrc["by_type"])):
        r = rdrc["by_type"].get(kind, {"error": 0, "warning": 0})
        x = xdrc["by_type"].get(kind, {"error": 0, "warning": 0})
        by_type[kind] = {
            "error": {"reference": r["error"], "routed": x["error"], "delta": x["error"] - r["error"]},
            "warning": {"reference": r["warning"], "routed": x["warning"], "delta": x["warning"] - r["warning"]},
        }
        gained = max(0, x["error"] - r["error"])
        new_errors += gained
        if kind in ROUTING_TYPES:
            new_routing_errors += gained

    def pair(key: str) -> dict:
        return {"reference": rdrc[key], "routed": xdrc[key], "delta": xdrc[key] - rdrc[key]}

    open_nets = set(xdrc.get("unconnected_nets", []))
    ref_pairs = {p["name"]: p for p in ref.get("diff_pairs", [])}
    rows = []
    for p in routed.get("diff_pairs", []):
        done = p["p"] not in open_nets and p["n"] not in open_nets and p["length_p_mm"] > 0 and p["length_n_mm"] > 0
        rp = ref_pairs.get(p["name"])
        rows.append(
            {
                "name": p["name"],
                "routed": done,
                "skew_mm": p["skew_mm"] if done else None,
                "reference_skew_mm": rp["skew_mm"] if rp else None,
            }
        )
    done_skews = [r["skew_mm"] for r in rows if r["routed"]]
    ref_skews = [p["skew_mm"] for p in ref.get("diff_pairs", [])]

    ref_buses = {b["name"]: b for b in ref.get("buses", [])}
    bus_rows = []
    for b in routed.get("buses", []):
        done = not (set(b["nets"]) & open_nets)
        rb = ref_buses.get(b["name"])
        bus_rows.append(
            {
                "name": b["name"],
                "members": len(b["nets"]),
                "routed": done,
                "spread_mm": b["spread_mm"] if done else None,
                "reference_spread_mm": rb["spread_mm"] if rb else None,
            }
        )
    done_spreads = [r["spread_mm"] for r in bus_rows if r["routed"]]
    ref_spreads = [b["spread_mm"] for b in ref.get("buses", [])]

    return {
        "connections_total": total,
        "connections_all": everything,
        "unconnected": {"reference": rdrc["unconnected"], "routed": xdrc["unconnected"]},
        "completion": completion(xdrc["unconnected"]),
        "completion_reference": completion(rdrc["unconnected"]),
        "nets": {
            "routable": routed["nets"]["routable"],
            "complete": routed["nets"].get("complete"),
            "complete_reference": ref["nets"].get("complete"),
        },
        "drc": {
            "errors": pair("errors"),
            "warnings": pair("warnings"),
            "routing_errors": pair("routing_errors"),
            "new_errors": new_errors,
            "new_routing_errors": new_routing_errors,
            "by_type": by_type,
        },
        "wirelength": {
            "reference_mm": ref["wirelength_mm"],
            "routed_mm": routed["wirelength_mm"],
            "ratio": _ratio(routed["wirelength_mm"], ref["wirelength_mm"]),
        },
        "vias": {
            "reference": ref["vias"]["total"],
            "routed": routed["vias"]["total"],
            "ratio": _ratio(routed["vias"]["total"], ref["vias"]["total"]),
            "by_kind": {
                k: {"reference": ref["vias"].get(k, 0), "routed": routed["vias"].get(k, 0)}
                for k in ("through", "blind_buried", "micro")
            },
        },
        "pair_skew": {
            "pairs": len(rows),
            "pairs_routed": len(done_skews),
            "max_mm": {"reference": max(ref_skews, default=0.0), "routed": max(done_skews, default=None)},
            "mean_mm": {"reference": _mean(ref_skews), "routed": _mean(done_skews) if done_skews else None},
            "by_pair": rows,
        },
        "bus_skew": {
            "buses": len(bus_rows),
            "buses_routed": len(done_spreads),
            "max_spread_mm": {"reference": max(ref_spreads, default=0.0), "routed": max(done_spreads, default=None)},
            "mean_spread_mm": {
                "reference": _mean(ref_spreads),
                "routed": _mean(done_spreads) if done_spreads else None,
            },
            "by_bus": bus_rows,
        },
    }


# --- regression check against an earlier report ----------------------------------------------


@dataclass
class Thresholds:
    """Limits for ``--baseline-report``. Fractions are relative (0.05 = 5 %)."""

    #: Completion may fall by at most this much (absolute fraction of connections).
    max_completion_drop: float = 0.0
    #: KiCad DRC errors (summed over types that got worse) may grow by at most this many.
    max_new_drc_errors: int = 0
    #: Count only routing-related DRC types (clearance, shorts, widths, ...) as new errors.
    drc_routing_only: bool = False
    #: Wirelength may grow by at most this fraction (ignored when completion improved).
    max_wirelength_increase: float = 0.05
    #: Via count may grow by at most this fraction plus ``via_slack`` vias.
    max_via_increase: float = 0.10
    via_slack: int = 2
    #: Worst pair skew / bus spread may grow by this many mm (``None``: not checked).
    max_pair_skew_increase_mm: float | None = None
    max_bus_skew_increase_mm: float | None = None
    #: Router wall time may grow by this fraction (``None``: not checked; noisy).
    max_runtime_increase: float | None = None
    #: A board present in the earlier report but absent now is a regression.
    require_all: bool = False

    def to_dict(self) -> dict:
        return asdict(self)

    def override(self, values: dict) -> "Thresholds":
        known = {f.name for f in fields(self)}
        unknown = set(values) - known
        if unknown:
            raise ValueError(f"unknown threshold(s): {sorted(unknown)}; known: {sorted(known)}")
        merged = {**asdict(self), **values}
        return Thresholds(**merged)


@dataclass
class ThresholdSet:
    default: Thresholds
    boards: dict[str, dict]

    def for_result(self, board: str, mode: str) -> Thresholds:
        t = self.default
        for key in (board, f"{board}:{mode}"):
            if key in self.boards:
                t = t.override(self.boards[key])
        return t

    def to_dict(self) -> dict:
        return {"default": self.default.to_dict(), "boards": self.boards}


def load_thresholds(path: str | Path | None, cli: dict | None = None) -> ThresholdSet:
    """Defaults, then the ``default`` table of a thresholds file, then command-line values.

    File shape: ``{"default": {...}, "boards": {"<id>": {...}, "<id>:<mode>": {...}}}``.
    """
    default = Thresholds()
    boards: dict[str, dict] = {}
    if path:
        with open(path, encoding="utf-8") as f:
            data = json.load(f)
        unknown = set(data) - {"default", "boards"}
        if unknown:
            raise ValueError(f"{path}: unknown keys {sorted(unknown)}")
        default = default.override(data.get("default", {}))
        boards = dict(data.get("boards", {}))
        for key, values in boards.items():
            default.override(values)  # validates the names
    if cli:
        default = default.override({k: v for k, v in cli.items() if v is not None})
    return ThresholdSet(default=default, boards=boards)


def _key(result: dict) -> tuple[str, str]:
    return result["board"], result["mode"]


def regressions(previous: dict, current: dict, thresholds: ThresholdSet) -> list[dict]:
    """Every way ``current`` is worse than ``previous`` beyond the thresholds.

    Each entry: ``{"board", "mode", "metric", "previous", "current", "limit", "message"}``.
    Only boards present in both reports are compared (plus missing ones with
    ``require_all``).
    """
    out: list[dict] = []
    now = {_key(r): r for r in current.get("results", [])}

    def add(r: dict, metric: str, prev, cur, limit, message: str) -> None:
        out.append(
            {
                "board": r["board"],
                "mode": r["mode"],
                "metric": metric,
                "previous": prev,
                "current": cur,
                "limit": limit,
                "message": message,
            }
        )

    for old in previous.get("results", []):
        t = thresholds.for_result(old["board"], old["mode"])
        new = now.get(_key(old))
        if new is None:
            if t.require_all:
                add(old, "missing", old["status"], None, None, "board is missing from the new report")
            continue
        if old["status"] != "ok":
            continue  # nothing to hold the new run to
        if new["status"] != "ok":
            add(new, "status", "ok", new["status"], "ok", f"was ok, now {new['status']}: {new.get('error') or ''}".strip())
            continue
        oc, nc = old.get("compare"), new.get("compare")
        if not oc or not nc:
            continue
        drop = oc["completion"] - nc["completion"]
        if drop > t.max_completion_drop + 1e-9:
            add(
                new,
                "completion",
                oc["completion"],
                nc["completion"],
                round(oc["completion"] - t.max_completion_drop, 6),
                f"completion fell from {oc['completion']:.2%} to {nc['completion']:.2%} "
                f"({oc['unconnected']['routed']} -> {nc['unconnected']['routed']} unconnected)",
            )
        from .drc import ROUTING_TYPES

        gained = {}
        for kind, cell in nc["drc"]["by_type"].items():
            if t.drc_routing_only and kind not in ROUTING_TYPES:
                continue
            before = oc["drc"]["by_type"].get(kind, {}).get("error", {}).get("routed", 0)
            if cell["error"]["routed"] > before:
                gained[kind] = cell["error"]["routed"] - before
        if sum(gained.values()) > t.max_new_drc_errors:
            detail = ", ".join(f"{k} +{v}" for k, v in sorted(gained.items()))
            add(
                new,
                "drc_errors",
                oc["drc"]["errors"]["routed"],
                nc["drc"]["errors"]["routed"],
                t.max_new_drc_errors,
                f"{sum(gained.values())} new KiCad DRC error(s): {detail}",
            )
        improved = nc["completion"] > oc["completion"] + 1e-9
        if not improved:
            ow, nw = oc["wirelength"]["routed_mm"], nc["wirelength"]["routed_mm"]
            limit = ow * (1 + t.max_wirelength_increase)
            if ow > 0 and nw > limit + 1e-6:
                add(new, "wirelength", ow, nw, round(limit, 3), f"wirelength grew {nw / ow - 1:+.1%} ({ow:.1f} -> {nw:.1f} mm)")
            ov, nv = oc["vias"]["routed"], nc["vias"]["routed"]
            limit = ov * (1 + t.max_via_increase) + t.via_slack
            if nv > limit + 1e-9:
                add(new, "vias", ov, nv, round(limit, 2), f"via count grew from {ov} to {nv}")
        for metric, section, field_, allowed in (
            ("pair_skew", "pair_skew", "max_mm", t.max_pair_skew_increase_mm),
            ("bus_skew", "bus_skew", "max_spread_mm", t.max_bus_skew_increase_mm),
        ):
            if allowed is None:
                continue
            o, n = oc[section][field_]["routed"], nc[section][field_]["routed"]
            if o is not None and n is not None and n > o + allowed + 1e-9:
                add(new, metric, o, n, round(o + allowed, 4), f"worst {metric.replace('_', ' ')} grew from {o} to {n} mm")
        if t.max_runtime_increase is not None:
            o, n = old["router"]["wall_s"], new["router"]["wall_s"]
            limit = o * (1 + t.max_runtime_increase)
            if o > 0 and n > limit:
                add(new, "runtime", o, n, round(limit, 2), f"router time grew from {o:.1f} to {n:.1f} s")
    return out


# --- Markdown ---------------------------------------------------------------------------------


def _pct(v) -> str:
    return "n/a" if v is None else f"{v * 100:.1f}%"


def _num(v, digits: int = 0) -> str:
    if v is None:
        return "n/a"
    return f"{v:.{digits}f}" if digits else f"{v:.0f}"


def _signed(v: int) -> str:
    return f"{v:+d}" if v else "0"


def markdown_table(report: dict) -> str:
    """The results as a GitHub-flavoured Markdown table (one row per board and mode)."""
    head = [
        "Board",
        "Tier",
        "Layers",
        "Mode",
        "Status",
        "Completion (KiCad)",
        "Unconnected (ref / routed / of)",
        "Open per router",
        "DRC errors (ref -> routed)",
        "New errors (routing)",
        "Wirelength mm (ref -> routed)",
        "Ratio",
        "Vias (ref -> routed)",
        "Ratio",
        "Pair skew max mm (ref -> routed)",
        "Router s",
        "Peak RSS MB",
    ]
    lines = ["| " + " | ".join(head) + " |", "|" + "|".join("---" for _ in head) + "|"]
    for r in report.get("results", []):
        c = r.get("compare")
        router = r.get("router") or {}
        rss = router.get("peak_rss_bytes")
        time_s = router.get("wall_s")
        if c:
            ps = c["pair_skew"]
            skew = "none" if not ps["pairs"] else f"{_num(ps['max_mm']['reference'], 2)} -> {_num(ps['max_mm']['routed'], 2)} ({ps['pairs_routed']}/{ps['pairs']})"
            row = [
                r["board"],
                str(r.get("tier", "")),
                str(r.get("copper_layers", "")),
                r["mode"],
                r["status"],
                _pct(c["completion"]),
                f"{c['unconnected']['reference']} / {c['unconnected']['routed']} / {c['connections_total']}",
                _num(((r.get("router") or {}).get("own") or {}).get("airwires_left")),
                f"{c['drc']['errors']['reference']} -> {c['drc']['errors']['routed']} ({_signed(c['drc']['errors']['delta'])})",
                f"{c['drc']['new_errors']} ({c['drc']['new_routing_errors']})",
                f"{_num(c['wirelength']['reference_mm'])} -> {_num(c['wirelength']['routed_mm'])}",
                _num(c["wirelength"]["ratio"], 2),
                f"{c['vias']['reference']} -> {c['vias']['routed']}",
                _num(c["vias"]["ratio"], 2),
                skew,
                _num(time_s, 1),
                _num(rss / 1e6 if rss else None),
            ]
        else:
            own = (r.get("router") or {}).get("own") or {}
            done = own.get("completion")
            row = [
                r["board"],
                str(r.get("tier", "")),
                str(r.get("copper_layers", "") or ""),
                r["mode"],
                r["status"],
                f"(router: {_pct(done)})" if done is not None else "n/a",
                "n/a",
                _num(own.get("airwires_left")),
                "n/a",
                "n/a",
                f"n/a -> {_num(own.get('length_mm'))}" if own else "n/a",
                "n/a",
                f"n/a -> {own.get('vias')}" if own else "n/a",
                "n/a",
                "n/a",
                _num(time_s, 1),
                _num(rss / 1e6 if rss else None),
            ]
        lines.append("| " + " | ".join(row) + " |")
    notes = [f"- `{r['board']}` ({r['mode']}): {r['status']}: {r['error']}" for r in report.get("results", []) if r.get("error")]
    for r in report.get("results", []):
        t = r.get("transfer")
        if t and not t["match"]:
            notes.append(
                f"- `{r['board']}` ({r['mode']}): KiCad holds {t['kicad_segments']} segments and {t['kicad_vias']} vias, "
                f"oxide-route wrote {t['router_segments']} and {t['router_vias']}"
            )
    if notes:
        lines += ["", "Problems:", *notes]
    return "\n".join(lines) + "\n"


def drc_changes_markdown(report: dict) -> str:
    """Per result, the DRC error types whose count differs from the reference."""
    lines = []
    for r in report.get("results", []):
        c = r.get("compare")
        if not c:
            continue
        changed = [
            f"{kind} {cell['error']['reference']} -> {cell['error']['routed']}"
            for kind, cell in c["drc"]["by_type"].items()
            if cell["error"]["delta"]
        ]
        if changed:
            lines.append(f"- `{r['board']}` ({r['mode']}): " + ", ".join(changed))
    if not lines:
        return ""
    head = "KiCad DRC errors by type that differ from the reference (reference -> routed):"
    return "\n".join([head, "", *lines]) + "\n"


def regressions_markdown(items: list[dict]) -> str:
    if not items:
        return "No regressions against the baseline report.\n"
    lines = ["Regressions against the baseline report:", ""]
    lines += [f"- `{i['board']}` ({i['mode']}) {i['metric']}: {i['message']}" for i in items]
    return "\n".join(lines) + "\n"
