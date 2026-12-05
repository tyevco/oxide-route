"""Differential pairs and buses inferred from net names (pure functions).

KiCad boards do not store pairs or buses; like KiCad's own router and DRC, the harness
recognises them by name. The same inference is applied to the reference and to the routed
board, so skew numbers compare like for like.
"""

from __future__ import annotations

import re

# (positive suffix, negative suffix), most specific first. KiCad itself pairs `+`/`-` and
# `P`/`N` with an optional underscore; `DP`/`DM` covers USB data lines.
_SUFFIXES = (
    ("+", "-"),
    ("_P", "_N"),
    ("_DP", "_DM"),
    ("_DP", "_DN"),
    ("DP", "DM"),
    ("P", "N"),
)

_AUTO = re.compile(r"^(Net-\(|unconnected-\(|N\$\d|N-\d)", re.I)


def is_auto_name(net: str) -> bool:
    """True for names an EDA tool generated (``Net-(U1-Pad3)``): no bus or pair meaning."""
    leaf = net.rsplit("/", 1)[-1]
    return bool(_AUTO.match(leaf)) or not leaf


def infer_pairs(nets) -> list[dict]:
    """Differential pairs among ``nets``: ``[{"name", "p", "n"}]``, sorted by name.

    A net joins at most one pair; the suffix match ignores case. A pair is reported only
    when both nets exist, which is what keeps short suffixes (``P``/``N``) honest.
    """
    names = sorted(set(nets))
    by_upper: dict[str, str] = {}
    for n in names:
        by_upper.setdefault(n.upper(), n)
    used: set[str] = set()
    pairs = []
    for pos, neg in _SUFFIXES:
        for n in names:
            if n in used or is_auto_name(n):
                continue
            # A trailing index after the polarity is common: USB_P1 / USB_N1, D+0 / D-0.
            m = re.match(r"^(.*?)(\d*)$", n)
            stem, index = m.group(1), m.group(2)
            if not stem.upper().endswith(pos) or len(stem) <= len(pos):
                continue
            base = stem[: len(stem) - len(pos)]
            partner = by_upper.get((base + neg + index).upper())
            if partner is None or partner in used or partner == n:
                continue
            used.update((n, partner))
            label = (base.rstrip("_") or base) + index
            pairs.append({"name": label, "p": n, "n": partner})
    pairs.sort(key=lambda p: p["name"])
    return pairs


_INDEXED = re.compile(r"^(.*?)\[?(\d+)\]?(\D*)$")


def infer_buses(nets, exclude=(), min_members: int = 4) -> list[dict]:
    """Buses: nets that differ only in one number (``DQ0..DQ7``, ``A[0]..A[15]``).

    Returns ``[{"name", "nets"}]`` with members in index order; groups smaller than
    ``min_members`` and tool-generated names are dropped.
    """
    skip = set(exclude)
    groups: dict[tuple[str, str], list[tuple[int, str]]] = {}
    for n in set(nets):
        if n in skip or is_auto_name(n):
            continue
        m = _INDEXED.match(n)
        if not m or not m.group(1):
            continue
        groups.setdefault((m.group(1), m.group(3)), []).append((int(m.group(2)), n))
    out = []
    for (prefix, suffix), members in groups.items():
        if len(members) < min_members:
            continue
        members.sort()
        out.append({"name": f"{prefix}*{suffix}", "nets": [n for _, n in members]})
    out.sort(key=lambda b: b["name"])
    return out
