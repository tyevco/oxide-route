"""KiCad-side worker: everything that needs ``pcbnew``.

Run as a script under KiCad's Python (never imported by the harness)::

    <kicad python> pcb_worker.py <op> [options] --out result.json

Each operation writes one JSON object to ``--out``: ``{"ok": true, ...}`` or
``{"ok": false, "error": "..."}``. ``pcbnew`` prints to stdout as it pleases, so stdout is
not used for results.

Operations:

``reference``  load the original board, refill its zones, save it in the running KiCad's
               format (``SaveBoard`` writes the project file beside it) and measure it.
``unrouted``   load the original, delete tracks, arcs, vias and teardrops, unfill the
               zones, save, export the Specctra DSN and list the net classes.
``routed``     load a board, optionally import a Specctra session into it, refill the
               zones, save and measure.
``metrics``    measure a board as it is.

Written against the KiCad 8, 9 and 10 Python API; API differences are handled here.
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import time
import traceback

import pcbnew

try:
    # pcbnew reports load-time warnings through wxWidgets' log (for one, "Legacy zone fill
    # strategy is not supported anymore" on KiCad 4/5 boards). With no wxApp the default log
    # target shows a dialog, which crashes the interpreter (access violation in LoadBoard on
    # Windows, KiCad 10.0.8) or blocks for ever. The worker has no use for those messages.
    import wx

    wx.Log.EnableLogging(False)
except Exception:  # noqa: BLE001 - wxPython is optional on some Linux builds
    pass


def mm(value) -> float:
    return round(pcbnew.ToMM(int(value)), 6)


def _try(fn, *argsets, default=None):
    """Calls ``fn`` with the first argument tuple it accepts (API signatures vary)."""
    for args in argsets or ((),):
        try:
            return fn(*args)
        except (TypeError, NotImplementedError):
            continue
    return default


def load(path: str):
    board = pcbnew.LoadBoard(path)
    if board is None:
        raise RuntimeError(f"pcbnew could not load {path}")
    return board


def save(board, path: str) -> None:
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    if not pcbnew.SaveBoard(path, board):
        raise RuntimeError(f"pcbnew could not save {path}")


def copper_layers(board) -> list[tuple[int, str, str]]:
    """``(id, name, type)`` of the enabled copper layers, top to bottom."""
    enabled = board.GetEnabledLayers()
    try:
        ids = [int(i) for i in enabled.CuStack()]
    except Exception:  # noqa: BLE001 - very old/new LSET APIs
        ids = [i for i in range(pcbnew.PCB_LAYER_ID_COUNT) if pcbnew.IsCopperLayer(i) and enabled.Contains(i)]
    out = []
    for i in ids:
        try:
            kind = pcbnew.LAYER.ShowType(board.GetLayerType(i))
        except Exception:  # noqa: BLE001
            kind = "signal"
        out.append((i, board.GetLayerName(i), str(kind)))
    return out


def via_kind(via) -> str:
    vt = via.GetViaType()
    if vt == pcbnew.VIATYPE_THROUGH:
        return "through"
    if vt == pcbnew.VIATYPE_MICROVIA:
        return "micro"
    # VIATYPE_BLIND_BURIED up to KiCad 9; VIATYPE_BLIND and VIATYPE_BURIED from KiCad 10.
    return "blind_buried"


def unconnected_count(board) -> int:
    board.BuildConnectivity()
    conn = board.GetConnectivity()
    n = _try(conn.GetUnconnectedCount, (False,), (), default=None)
    return int(n) if n is not None else -1


def fill_zones(board) -> dict:
    zones = board.Zones()
    copper = [z for z in zones if not z.GetIsRuleArea()]
    t0 = time.perf_counter()
    if copper:
        filler = pcbnew.ZONE_FILLER(board)
        ok = filler.Fill(zones)
        if ok is False:
            raise RuntimeError("ZONE_FILLER.Fill reported failure")
    board.BuildConnectivity()
    return {"zones": len(copper), "seconds": round(time.perf_counter() - t0, 3)}


def measure(board) -> dict:
    """Routing metrics of a board (lengths in mm, track copper only)."""
    layers = copper_layers(board)
    per_layer = {name: {"name": name, "type": kind, "track_length_mm": 0.0, "segments": 0} for _, name, kind in layers}
    vias = {"total": 0, "through": 0, "blind_buried": 0, "micro": 0}
    via_spans: dict[str, int] = {}
    per_net: dict[str, dict] = {}
    segments = arcs = 0
    total = 0.0

    def net_slot(name: str) -> dict:
        slot = per_net.get(name)
        if slot is None:
            slot = per_net[name] = {"length_mm": 0.0, "vias": 0, "pads": 0, "class": "", "layers": {}}
        return slot

    pads = 0
    for pad in board.GetPads():
        pads += 1
        if pad.GetNetCode() > 0:
            net_slot(pad.GetNetname())["pads"] += 1

    for t in board.GetTracks():
        cls = t.GetClass()
        net = t.GetNetname() if t.GetNetCode() > 0 else ""
        if cls == "PCB_VIA":
            kind = via_kind(t)
            vias["total"] += 1
            vias[kind] += 1
            span = f"{board.GetLayerName(t.TopLayer())}-{board.GetLayerName(t.BottomLayer())}"
            via_spans[span] = via_spans.get(span, 0) + 1
            if net:
                net_slot(net)["vias"] += 1
            continue
        length = pcbnew.ToMM(t.GetLength())
        layer = t.GetLayerName()
        total += length
        if cls == "PCB_ARC":
            arcs += 1
        else:
            segments += 1
        slot = per_layer.setdefault(layer, {"name": layer, "type": "signal", "track_length_mm": 0.0, "segments": 0})
        slot["track_length_mm"] += length
        slot["segments"] += 1
        if net:
            ns = net_slot(net)
            ns["length_mm"] += length
            ns["layers"][layer] = ns["layers"].get(layer, 0.0) + length

    nets_total = 0
    for code, net in board.GetNetInfo().NetsByNetcode().items():
        if int(code) <= 0:
            continue
        nets_total += 1
        name = net.GetNetname()
        if name in per_net:
            per_net[name]["class"] = str(net.GetNetClassName())

    for slot in per_layer.values():
        slot["track_length_mm"] = round(slot["track_length_mm"], 4)
        slot["share"] = round(slot["track_length_mm"] / total, 4) if total > 0 else 0.0
    for slot in per_net.values():
        slot["length_mm"] = round(slot["length_mm"], 4)
        slot["layers"] = {k: round(v, 4) for k, v in sorted(slot["layers"].items())}

    zones = list(board.Zones())
    copper_zones = [z for z in zones if not z.GetIsRuleArea()]
    bbox = board.GetBoardEdgesBoundingBox()
    return {
        "copper_layers": int(board.GetCopperLayerCount()),
        "layers": list(per_layer.values()),
        "wirelength_mm": round(total, 4),
        "segments": segments,
        "arcs": arcs,
        "vias": vias,
        "via_spans": dict(sorted(via_spans.items())),
        "footprints": len(board.GetFootprints()),
        "pads": pads,
        "nets": {
            "total": nets_total,
            "routable": sum(1 for s in per_net.values() if s["pads"] >= 2),
            "with_copper": sum(1 for s in per_net.values() if s["length_mm"] > 0 or s["vias"] > 0),
        },
        "zones": {
            "copper": len(copper_zones),
            "rule_areas": len(zones) - len(copper_zones),
            "filled": sum(1 for z in copper_zones if z.IsFilled()),
        },
        "board_mm": [mm(bbox.GetWidth()), mm(bbox.GetHeight())],
        "unconnected": unconnected_count(board),
        "per_net": dict(sorted(per_net.items())),
    }


def strip(board) -> dict:
    """Removes all routing (tracks, arcs, vias, teardrops) and unfills the zones."""
    removed = {"segments": 0, "arcs": 0, "vias": 0, "teardrops": 0}
    for t in list(board.GetTracks()):
        cls = t.GetClass()
        key = "vias" if cls == "PCB_VIA" else "arcs" if cls == "PCB_ARC" else "segments"
        removed[key] += 1
        board.RemoveNative(t)
    for z in list(board.Zones()):
        if _try(getattr(z, "IsTeardropArea", lambda: False), default=False):
            removed["teardrops"] += 1
            board.RemoveNative(z)
            continue
        if not z.GetIsRuleArea():
            z.UnFill()
            z.SetIsFilled(False)
            _try(getattr(z, "SetNeedRefill", lambda *_: None), (True,))
    if len(board.GetTracks()) != 0:
        raise RuntimeError("tracks remain after stripping")
    return removed


def netclass_info(board) -> dict:
    """Net classes and fabrication minimums, for the ``constraints.toml`` template."""
    ds = board.GetDesignSettings()

    def attr(name):
        v = getattr(ds, name, None)
        return int(v) if isinstance(v, int) and v > 0 else None

    info = {
        "min_track_width_nm": attr("m_TrackMinWidth"),
        "min_clearance_nm": attr("m_MinClearance"),
        "min_via_diameter_nm": attr("m_ViasMinSize"),
        "min_via_drill_nm": attr("m_MinThroughDrill"),
        "min_microvia_diameter_nm": attr("m_MicroViasMinSize"),
        "min_microvia_drill_nm": attr("m_MicroViasMinDrill"),
        "edge_clearance_nm": attr("m_CopperEdgeClearance"),
        "board_thickness_nm": _try(ds.GetBoardThickness, default=None),
        "classes": [],
    }
    classes = []
    try:
        settings = ds.m_NetSettings
        default = _try(settings.GetDefaultNetclass, default=None)
        if default is not None:
            classes.append(default)
        for _, nc in sorted(settings.GetNetclasses().items(), key=lambda kv: str(kv[0])):
            classes.append(nc)
    except Exception as e:  # noqa: BLE001 - API moved between KiCad releases
        info["classes_error"] = f"{type(e).__name__}: {e}"

    def val(nc, getter, has=None):
        if has and hasattr(nc, has) and not getattr(nc, has)():
            return None
        fn = getattr(nc, getter, None)
        if fn is None:
            return None
        try:
            v = fn()
        except Exception:  # noqa: BLE001
            return None
        try:
            v = int(v)
        except (TypeError, ValueError):
            return None
        return v if v > 0 else None

    seen = set()
    for nc in classes:
        name = str(nc.GetName())
        if name in seen:
            continue
        seen.add(name)
        info["classes"].append(
            {
                "name": name,
                "clearance_nm": val(nc, "GetClearance", "HasClearance"),
                "track_width_nm": val(nc, "GetTrackWidth", "HasTrackWidth"),
                "via_diameter_nm": val(nc, "GetViaDiameter", "HasViaDiameter"),
                "via_drill_nm": val(nc, "GetViaDrill", "HasViaDrill"),
                "diff_pair_width_nm": val(nc, "GetDiffPairWidth", "HasDiffPairWidth"),
                "diff_pair_gap_nm": val(nc, "GetDiffPairGap", "HasDiffPairGap"),
            }
        )
    return info


def export_dsn(board, path: str) -> None:
    if os.path.exists(path):
        os.remove(path)
    try:
        ok = pcbnew.ExportSpecctraDSN(board, path)
    except TypeError:
        ok = pcbnew.ExportSpecctraDSN(path)  # KiCad 6 and older: exports the "current" board
    if not ok or not os.path.isfile(path) or os.path.getsize(path) == 0:
        raise RuntimeError("ExportSpecctraDSN reported failure (KiCad refuses boards without a closed Edge.Cuts outline)")


def import_ses(board, path: str) -> None:
    try:
        ok = pcbnew.ImportSpecctraSES(board, path)
    except TypeError:
        ok = pcbnew.ImportSpecctraSES(path)
    if not ok:
        raise RuntimeError("ImportSpecctraSES reported failure")


# --- operations ---------------------------------------------------------------------------


def op_reference(a) -> dict:
    board = load(a.src)
    out = {"source_format_version": _try(board.GetFileFormatVersionAtLoad, default=None)}
    if not a.no_refill:
        out["fill"] = fill_zones(board)
    save(board, a.dst)
    out["metrics"] = measure(board)
    return out


def op_unrouted(a) -> dict:
    board = load(a.src)
    out = {"removed": strip(board)}
    save(board, a.dst)
    out["unconnected"] = unconnected_count(board)
    out["netclasses"] = netclass_info(board)
    out["layers"] = [{"name": n, "type": t} for _, n, t in copper_layers(board)]
    if a.dsn:
        t0 = time.perf_counter()
        try:
            export_dsn(board, a.dsn)
            out["dsn"] = {"ok": True, "bytes": os.path.getsize(a.dsn), "seconds": round(time.perf_counter() - t0, 3)}
        except Exception as e:  # noqa: BLE001 - recorded, the KiCad-native mode still works
            out["dsn"] = {"ok": False, "error": f"{type(e).__name__}: {e}"}
    # How much of the ratsnest the zones resolve on their own (not saved).
    try:
        fill_zones(board)
        out["unconnected_zones_filled"] = unconnected_count(board)
    except Exception as e:  # noqa: BLE001
        out["unconnected_zones_filled"] = None
        out["fill_error"] = f"{type(e).__name__}: {e}"
    return out


def op_routed(a) -> dict:
    board = load(a.board)
    out = {}
    before = len(board.GetTracks())
    if a.ses:
        t0 = time.perf_counter()
        import_ses(board, a.ses)
        out["import"] = {
            "tracks_before": before,
            "tracks_after": len(board.GetTracks()),
            "seconds": round(time.perf_counter() - t0, 3),
        }
    if not a.no_fill:
        out["fill"] = fill_zones(board)
    save(board, a.dst)
    out["metrics"] = measure(board)
    return out


def op_metrics(a) -> dict:
    return {"metrics": measure(load(a.board))}


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = p.add_subparsers(dest="op", required=True)
    s = sub.add_parser("reference")
    s.add_argument("--src", required=True)
    s.add_argument("--dst", required=True)
    s.add_argument("--no-refill", action="store_true")
    s.set_defaults(fn=op_reference)
    s = sub.add_parser("unrouted")
    s.add_argument("--src", required=True)
    s.add_argument("--dst", required=True)
    s.add_argument("--dsn")
    s.set_defaults(fn=op_unrouted)
    s = sub.add_parser("routed")
    s.add_argument("--board", required=True)
    s.add_argument("--ses")
    s.add_argument("--dst", required=True)
    s.add_argument("--no-fill", action="store_true")
    s.set_defaults(fn=op_routed)
    s = sub.add_parser("metrics")
    s.add_argument("--board", required=True)
    s.set_defaults(fn=op_metrics)
    for s in sub.choices.values():
        s.add_argument("--out", required=True)
    a = p.parse_args(argv)
    t0 = time.perf_counter()
    try:
        result = {"ok": True, **a.fn(a)}
    except Exception as e:  # noqa: BLE001 - reported to the harness as data
        result = {"ok": False, "error": f"{type(e).__name__}: {e}", "traceback": traceback.format_exc()}
    result["kicad_version"] = str(pcbnew.Version())
    result["seconds"] = round(time.perf_counter() - t0, 3)
    tmp = a.out + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(result, f, indent=1)
    os.replace(tmp, a.out)
    return 0 if result["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
