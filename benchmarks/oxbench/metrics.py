"""Board metrics: the worker's raw measurement plus pairs, buses and KiCad's DRC.

``board_state`` is the shape shared by ``baseline.json`` (the reference board) and by each
result in ``report.json`` (the routed board), so the two compare field by field.
"""

from __future__ import annotations

from .names import infer_buses, infer_pairs


def pair_lengths(per_net: dict, pairs: list[dict]) -> list[dict]:
    out = []
    for p in pairs:
        lp = per_net.get(p["p"], {}).get("length_mm", 0.0)
        ln = per_net.get(p["n"], {}).get("length_mm", 0.0)
        out.append(
            {
                "name": p["name"],
                "p": p["p"],
                "n": p["n"],
                "length_p_mm": round(lp, 4),
                "length_n_mm": round(ln, 4),
                "skew_mm": round(abs(lp - ln), 4),
                "vias_p": per_net.get(p["p"], {}).get("vias", 0),
                "vias_n": per_net.get(p["n"], {}).get("vias", 0),
            }
        )
    return out


def bus_lengths(per_net: dict, buses: list[dict]) -> list[dict]:
    out = []
    for b in buses:
        lengths = [per_net.get(n, {}).get("length_mm", 0.0) for n in b["nets"]]
        out.append(
            {
                "name": b["name"],
                "nets": list(b["nets"]),
                "min_mm": round(min(lengths), 4),
                "max_mm": round(max(lengths), 4),
                "spread_mm": round(max(lengths) - min(lengths), 4),
            }
        )
    return out


def board_state(raw: dict, drc: dict | None, pairs: list[dict] | None = None, buses: list[dict] | None = None) -> dict:
    """Combines the worker's ``measure()`` output with a DRC summary.

    ``pairs`` / ``buses`` default to inference from the board's own routable nets; pass the
    reference board's lists when measuring a routed board so both use the same groups.
    """
    per_net = raw.get("per_net", {})
    routable = [n for n, s in per_net.items() if s.get("pads", 0) >= 2]
    if pairs is None:
        pairs = infer_pairs(routable)
    if buses is None:
        in_pairs = {p[k] for p in pairs for k in ("p", "n")}
        buses = infer_buses(routable, exclude=in_pairs)
    state = {k: v for k, v in raw.items() if k != "per_net"}
    state["per_net"] = per_net
    state["diff_pairs"] = pair_lengths(per_net, pairs)
    state["buses"] = bus_lengths(per_net, buses)
    if drc is not None:
        state["drc"] = drc
        incomplete = set(drc.get("unconnected_nets", [])) & set(routable)
        state["nets"] = dict(state.get("nets", {}))
        state["nets"]["complete"] = len(routable) - len(incomplete)
        state["nets"]["incomplete"] = len(incomplete)
    return state


def groups_of(state: dict) -> tuple[list[dict], list[dict]]:
    """The pair and bus definitions recorded in a board state (to reuse on another board)."""
    pairs = [{"name": p["name"], "p": p["p"], "n": p["n"]} for p in state.get("diff_pairs", [])]
    buses = [{"name": b["name"], "nets": list(b["nets"])} for b in state.get("buses", [])]
    return pairs, buses
