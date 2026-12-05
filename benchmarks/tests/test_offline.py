"""Tests that need neither the network nor KiCad.

    python -m unittest discover -s benchmarks/tests -v
"""

from __future__ import annotations

import contextlib
import copy
import hashlib
import io
import json
import os
import re
import sys
import tempfile
import tomllib
import unittest
import zipfile
from pathlib import Path

BENCH = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(BENCH))

from oxbench import MANIFEST, LOCKFILE, REPO_ROOT, SCHEMAS_DIR  # noqa: E402
from oxbench import compare as compare_mod  # noqa: E402
from oxbench import constraints as constraints_mod  # noqa: E402
from oxbench import corpus as corpus_mod  # noqa: E402
from oxbench import drc as drc_mod  # noqa: E402
from oxbench import kicad as kicad_mod  # noqa: E402
from oxbench import manifest as manifest_mod  # noqa: E402
from oxbench import proc, schema  # noqa: E402
from oxbench.metrics import board_state, groups_of  # noqa: E402
from oxbench.names import infer_buses, infer_pairs, is_auto_name  # noqa: E402

DATA = Path(__file__).resolve().parent / "data"


def load_json(name: str) -> dict:
    with open(DATA / name, encoding="utf-8") as f:
        return json.load(f)


# --- builders for synthetic boards -----------------------------------------------------------


def raw_metrics(nets: dict[str, tuple[float, int]], *, vias_total: int | None = None, pads: int = 2) -> dict:
    """A worker ``measure()`` result with the given ``{net: (length_mm, vias)}``."""
    per_net = {
        n: {"length_mm": length, "vias": v, "pads": pads, "class": "Default", "layers": {"F.Cu": length}}
        for n, (length, v) in nets.items()
    }
    total = round(sum(length for length, _ in nets.values()), 4)
    n_vias = sum(v for _, v in nets.values()) if vias_total is None else vias_total
    return {
        "copper_layers": 2,
        "layers": [
            {"name": "F.Cu", "type": "signal", "track_length_mm": total, "segments": len(nets), "share": 1.0 if total else 0.0},
            {"name": "B.Cu", "type": "signal", "track_length_mm": 0.0, "segments": 0, "share": 0.0},
        ],
        "wirelength_mm": total,
        "segments": len(nets),
        "arcs": 0,
        "vias": {"total": n_vias, "through": n_vias, "blind_buried": 0, "micro": 0},
        "via_spans": {"F.Cu-B.Cu": n_vias},
        "footprints": 4,
        "pads": pads * len(nets),
        "nets": {"total": len(nets), "routable": len(nets), "with_copper": sum(1 for l, _ in nets.values() if l > 0)},
        "zones": {"copper": 0, "rule_areas": 0, "filled": 0},
        "board_mm": [50.0, 40.0],
        "unconnected": 0,
        "per_net": per_net,
    }


def drc_summary(*, errors: dict[str, int] | None = None, warnings: dict[str, int] | None = None, open_nets=()) -> dict:
    violations = []
    for sev, table in (("error", errors or {}), ("warning", warnings or {})):
        for kind, n in table.items():
            violations += [{"type": kind, "severity": sev, "description": kind, "items": []}] * n
    unconnected = [
        {"type": "unconnected_items", "severity": "error", "items": [{"description": f"Pad 1 [{n}] of R1 on F.Cu"}]}
        for n in open_nets
    ]
    return drc_mod.summarise({"violations": violations, "unconnected_items": unconnected, "kicad_version": "10.0.8"})


REF_NETS = {"USB_DP": (20.0, 1), "USB_DM": (20.4, 1), "D0": (10.0, 0), "D1": (11.0, 0), "D2": (12.0, 0), "D3": (13.5, 0), "CLK": (30.0, 2)}


def make_baseline(ref_errors=None) -> dict:
    state = board_state(raw_metrics(REF_NETS), drc_summary(errors=ref_errors or {"clearance": 2}, warnings={"silk_overlap": 3}))
    return {
        "schema_version": 1,
        "board": {
            "id": "demo", "kind": "kicad", "title": "Demo", "tier": 2, "status": "local", "source": "", "commit": "",
            "licence": "", "original_file": "demo.kicad_pcb", "original_sha256": "0" * 64,
        },
        "tools": {"kicad_version": "10.0.8", "kicad_config": "private", "platform": "test", "prepared": "2026-01-01T00:00:00", "seconds": {}},
        "fixture": {
            "reference_pcb": "demo_reference.kicad_pcb", "unrouted_pcb": "demo_unrouted.kicad_pcb", "dsn": "demo.dsn",
            "dsn_export": {"ok": True}, "constraints_template": None, "zones_refilled": True,
            "source_format_version": 20260206, "router_args": {"common": [], "dsn": [], "kicad": []}, "lenient": False,
        },
        "design": {
            "copper_layers": 2, "layers": [{"name": "F.Cu", "type": "signal"}, {"name": "B.Cu", "type": "signal"}],
            "footprints": 4, "pads": 14, "nets_total": 7, "nets_routable": 7, "board_mm": [50.0, 40.0], "netclasses": {},
        },
        "connections": {"total": 10, "after_zone_fill": 10, "removed": {"segments": 7, "arcs": 0, "vias": 4, "teardrops": 0}},
        "reference": state,
    }


def make_result(baseline: dict, nets: dict, *, errors=None, open_nets=(), mode="dsn", wall_s=10.0, status="ok") -> dict:
    pairs, buses = groups_of(baseline["reference"])
    state = board_state(raw_metrics(nets), drc_summary(errors=errors or {"clearance": 2}, open_nets=open_nets), pairs, buses)
    return {
        "board": baseline["board"]["id"], "title": "Demo", "tier": 2, "kind": "kicad", "mode": mode, "copper_layers": 2,
        "status": status, "error": None if status == "ok" else "boom",
        "router": {
            "command": ["oxide-route"], "exit_code": 0, "timed_out": False, "wall_s": wall_s,
            "peak_rss_bytes": 50_000_000, "phases_ms": {"route": 9000.0}, "own": {"completion": 1.0, "length_mm": 1.0, "vias": 1},
        },
        "harness_s": {"drc": 1.0},
        "transfer": {"router_segments": 7, "kicad_segments": 7, "router_vias": 4, "kicad_vias": 4, "match": True},
        "routed": {k: v for k, v in state.items() if k != "per_net"},
        "compare": compare_mod.compare(baseline, state),
        "artifacts": {"dir": "demo/dsn"},
    }


def make_report(results: list[dict]) -> dict:
    return {
        "schema_version": 1, "generated": "2026-01-01T00:00:00",
        "tools": {"oxide_route_version": "x", "oxide_route_sha256": "0" * 64, "kicad_version": "10.0.8", "kicad_config": "private", "platform": "t", "python": "3"},
        "options": {"modes": ["dsn"], "timeout_s": 10.0, "router_args": [], "router_threads": None, "lenient": False, "use_constraints": False},
        "thresholds": compare_mod.load_thresholds(None).to_dict(),
        "results": results, "regressions": None,
        "summary": {"cases": len(results), "ok": sum(r["status"] == "ok" for r in results), "not_ok": sum(r["status"] != "ok" for r in results)},
    }


# --- manifest and corpus ---------------------------------------------------------------------


class ManifestTests(unittest.TestCase):
    def test_repository_manifest_is_valid_and_pinned(self):
        m = manifest_mod.load(MANIFEST)
        self.assertGreaterEqual(len(m.boards), 10)
        for b in m.boards:
            if b.fetchable:
                self.assertTrue(b.licence, b.id)
                self.assertTrue(b.archive or re.fullmatch(r"[0-9a-f]{40}", b.commit), b.id)
            else:
                self.assertTrue(b.reason, b.id)
        self.assertEqual({b.tier for b in m.boards}, {1, 2, 3})
        # What could not be identified stays visible instead of being guessed.
        self.assertEqual(m.board("gameslab").status, "unresolved")
        self.assertEqual(m.board("olimex-t2-olinuxino-lime2").status, "excluded")
        self.assertFalse(m.board("cparti-artix7").licence_ok)

    def test_every_licensed_file_is_in_the_lock(self):
        m = manifest_mod.load(MANIFEST)
        lock = corpus_mod.Lock(LOCKFILE)
        missing = [f"{b.id}/{rel}" for b in m.boards if b.fetchable and b.licence_ok for rel in b.files if not lock.get(f"{b.id}/{rel}")]
        self.assertEqual(missing, [], "run fetch_corpus.py --update-lock")

    def test_urls_are_pinned_and_quoted(self):
        m = manifest_mod.load(MANIFEST)
        a64 = m.board("olimex-a64-olinuxino")
        url = a64.file_url(a64.pcb)
        self.assertTrue(url.startswith("https://raw.githubusercontent.com/OLIMEX/OLINUXINO/" + a64.commit + "/HARDWARE/"))
        self.assertNotIn(" ", url)
        self.assertIn("1.%20Latest%20hardware%20revision", url)
        demo = m.board("kicad-demo-sonde-xilinx")
        self.assertEqual(
            demo.file_url(demo.pcb),
            f"https://gitlab.com/kicad/code/kicad/-/raw/{demo.commit}/demos/sonde%20xilinx/sonde%20xilinx.kicad_pcb",
        )

    def _board(self, **over) -> dict:
        base = {
            "id": "x", "tier": 2, "status": "resolved", "title": "X", "source": "https://github.com/o/r",
            "commit": "a" * 40, "pcb": "x.kicad_pcb", "files": ["x.kicad_pcb"], "licence": "MIT",
        }
        base.update(over)
        return {"schema_version": 1, "board": [base]}

    def test_rejects_unpinned_and_unsafe_entries(self):
        manifest_mod.parse(self._board())
        for bad in (
            {"commit": "main"},
            {"files": ["../x.kicad_pcb"], "pcb": "../x.kicad_pcb"},
            {"files": ["C:/x.kicad_pcb"], "pcb": "C:/x.kicad_pcb"},
            {"pcb": "other.kicad_pcb"},
            {"licence": ""},
            {"tier": 4},
            {"status": "maybe"},
            {"source": "http://github.com/o/r"},
            {"surprise": 1},
            {"archive": "nope", "source": "", "commit": ""},
        ):
            with self.assertRaises(manifest_mod.ManifestError, msg=str(bad)):
                manifest_mod.parse(self._board(**bad))
        with self.assertRaises(manifest_mod.ManifestError):
            manifest_mod.parse({"schema_version": 1, "board": [{"id": "y", "tier": 1, "status": "unresolved", "title": "Y"}]})

    def test_select_filters_by_tier_and_id(self):
        m = manifest_mod.load(MANIFEST)
        self.assertTrue(all(b.tier == 2 for b in m.select({2})))
        self.assertEqual(len(m.select(None, {"dac2020"})), 10)


class CorpusTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.root = Path(self.tmp.name)
        self.addCleanup(self.tmp.cleanup)
        self.calls: list[str] = []

    def opener(self, table: dict[str, bytes]):
        def get(url: str) -> bytes:
            self.calls.append(url)
            return table[url]

        return get

    def manifest(self, extra: dict | None = None) -> manifest_mod.Manifest:
        board = {
            "id": "demo", "tier": 2, "status": "resolved", "title": "Demo", "source": "https://github.com/o/r",
            "commit": "b" * 40, "base": "hw dir", "pcb": "demo.kicad_pcb", "files": ["demo.kicad_pcb", "demo.kicad_pro"],
            "licence": "MIT",
        }
        data = {"schema_version": 1, "board": [board]}
        data.update(extra or {})
        return manifest_mod.parse(data)

    def test_download_pin_cache_and_tamper_detection(self):
        m = self.manifest()
        b = m.board("demo")
        table = {b.file_url("demo.kicad_pcb"): b"(kicad_pcb)", b.file_url("demo.kicad_pro"): b"{}"}
        lock = corpus_mod.Lock(self.root / "lock.json")
        quiet = lambda *_: None  # noqa: E731

        # Not pinned yet: refused unless the lock may be updated.
        with self.assertRaises(corpus_mod.FetchError):
            corpus_mod.fetch_board(b, m, self.root / "corpus", lock, opener=self.opener(table), log=quiet)
        stats = corpus_mod.fetch_board(b, m, self.root / "corpus", lock, update_lock=True, opener=self.opener(table), log=quiet)
        lock.save()
        self.assertEqual(stats, {"downloaded": 2, "cached": 0})
        self.assertEqual((self.root / "corpus/demo/demo.kicad_pcb").read_bytes(), b"(kicad_pcb)")
        self.assertEqual(lock.get("demo/demo.kicad_pcb")["sha256"], hashlib.sha256(b"(kicad_pcb)").hexdigest())
        provenance = json.loads((self.root / "corpus/demo/SOURCE.json").read_text())
        self.assertEqual(provenance["commit"], "b" * 40)

        # Second run: nothing is downloaded (idempotent), also from a fresh Lock object.
        self.calls.clear()
        lock = corpus_mod.Lock(self.root / "lock.json")
        stats = corpus_mod.fetch_board(b, m, self.root / "corpus", lock, opener=self.opener(table), log=quiet)
        self.assertEqual((stats, self.calls), ({"downloaded": 0, "cached": 2}, []))

        # A changed upstream file does not get past the pin.
        (self.root / "corpus/demo/demo.kicad_pcb").unlink()
        table[b.file_url("demo.kicad_pcb")] = b"(kicad_pcb tampered)"
        with self.assertRaises(corpus_mod.FetchError) as cm:
            corpus_mod.fetch_board(b, m, self.root / "corpus", lock, opener=self.opener(table), log=quiet)
        self.assertIn("SHA-256", str(cm.exception))
        self.assertFalse((self.root / "corpus/demo/demo.kicad_pcb").exists())

        # Offline mode never calls out.
        self.calls.clear()
        with self.assertRaises(corpus_mod.FetchError):
            corpus_mod.fetch_board(b, m, self.root / "corpus", lock, offline=True, opener=self.opener(table), log=quiet)
        self.assertEqual(self.calls, [])

    def test_archive_boards_are_extracted_by_name_only(self):
        buf = io.BytesIO()
        with zipfile.ZipFile(buf, "w") as z:
            z.writestr("set/bm1/bm1.routed.kicad_pcb", "(kicad_pcb routed)")
            z.writestr("../evil.txt", "escape")
            z.writestr("set/bm1/unlisted.txt", "ignored")
        blob = buf.getvalue()
        url = "https://example.org/set.zip"
        m = self.manifest(
            {
                "archive": [{"id": "set", "url": url, "sha256": hashlib.sha256(blob).hexdigest(), "licence": "x"}],
                "board": [
                    {
                        "id": "bm1", "tier": 3, "status": "resolved", "title": "bm1", "archive": "set", "base": "set/bm1",
                        "pcb": "bm1.routed.kicad_pcb", "files": ["bm1.routed.kicad_pcb"], "licence": "x",
                    }
                ],
            }
        )
        lock = corpus_mod.Lock(self.root / "lock.json")
        corpus_mod.fetch_board(m.board("bm1"), m, self.root / "corpus", lock, update_lock=True, opener=self.opener({url: blob}), log=lambda *_: None)
        self.assertEqual((self.root / "corpus/bm1/bm1.routed.kicad_pcb").read_text(), "(kicad_pcb routed)")
        written = sorted(p.relative_to(self.root).as_posix() for p in self.root.rglob("*") if p.is_file())
        self.assertEqual(written, ["corpus/_archives/set.zip", "corpus/bm1/SOURCE.json", "corpus/bm1/bm1.routed.kicad_pcb"])

        # A different archive under the same URL is refused.
        (self.root / "corpus/_archives/set.zip").unlink()
        (self.root / "corpus/bm1/bm1.routed.kicad_pcb").unlink()
        with self.assertRaises(corpus_mod.FetchError):
            corpus_mod.fetch_board(m.board("bm1"), m, self.root / "corpus", lock, opener=self.opener({url: blob + b"x"}), log=lambda *_: None)

    def test_requests_carry_no_identity(self):
        self.assertNotRegex(corpus_mod.USER_AGENT.lower(), r"oxide|route|@|users?/")
        with self.assertRaises(corpus_mod.FetchError):
            corpus_mod.http_get("http://example.org/x")


# --- DRC, names, metrics ------------------------------------------------------------------------


class DrcTests(unittest.TestCase):
    def test_summarise_real_kicad_report(self):
        s = drc_mod.summarise(load_json("drc_mini.json"))
        self.assertEqual(s["unconnected"], 3)
        self.assertEqual(s["errors"], 0)
        self.assertEqual(s["warnings"], 5)
        self.assertFalse(s["clean"])
        self.assertEqual(s["unconnected_nets"], ["GND", "SIG"])
        self.assertEqual(s["by_type"]["isolated_copper"], {"error": 0, "warning": 2})
        self.assertEqual(sum(v["warning"] for v in s["by_type"].values()), 5)
        self.assertEqual(s["kicad_version"], "10.0.8")

    def test_routing_errors_are_a_subset(self):
        s = drc_summary(errors={"clearance": 3, "courtyards_overlap": 2, "shorting_items": 1}, warnings={"clearance": 1})
        self.assertEqual((s["errors"], s["routing_errors"], s["warnings"]), (6, 4, 1))
        self.assertEqual(s["by_type"]["clearance"], {"error": 3, "warning": 1})

    def test_item_net(self):
        self.assertEqual(drc_mod.item_net("Pad 1 [SIG] of R1 on F.Cu"), "SIG")
        self.assertEqual(drc_mod.item_net("PTH pad 2 [GND] of J1"), "GND")
        self.assertEqual(drc_mod.item_net("Track [/cpu/D[3]] on F.Cu, length 1.2 mm"), "/cpu/D[3]")
        self.assertEqual(drc_mod.item_net("Via [Net-(U1-Pad3)] on F.Cu - B.Cu"), "Net-(U1-Pad3)")
        self.assertIsNone(drc_mod.item_net("Footprint R1"))


class DrcRetryTests(unittest.TestCase):
    """A stalled kicad-cli run is killed and tried again."""

    def run_with(self, outcomes: list[str], attempts: int = 3):
        from unittest import mock

        calls = []

        def fake_run(cmd, **kwargs):
            outcome = outcomes[len(calls)]
            calls.append(cmd)
            out = Path(cmd[cmd.index("--output") + 1])
            if outcome == "ok":
                out.write_text((DATA / "drc_mini.json").read_text(encoding="utf-8"), encoding="utf-8")
            return proc.ProcResult(exit_code=None if outcome == "stall" else 0, wall_s=1.5, peak_rss_bytes=1, timed_out=outcome == "stall")

        with tempfile.TemporaryDirectory() as d, mock.patch.object(drc_mod.proc, "run", fake_run):
            kicad = kicad_mod.Kicad(cli="kicad-cli", python="python", version="10.0.8")
            try:
                return drc_mod.run_drc(kicad, Path(d) / "b.kicad_pcb", Path(d) / "drc.json", timeout=5, attempts=attempts), calls
            except drc_mod.DrcFailed as e:
                return e, calls

    def test_retry_after_stall(self):
        (summary, seconds), calls = self.run_with(["stall", "stall", "ok"])
        self.assertEqual((summary["unconnected"], seconds, len(calls)), (3, 1.5, 3))
        self.assertIn("--all-track-errors", calls[0])
        self.assertEqual(calls[0][1:3], ["pcb", "drc"])

    def test_gives_up_after_the_last_attempt(self):
        error, calls = self.run_with(["stall", "stall"], attempts=2)
        self.assertIsInstance(error, drc_mod.DrcFailed)
        self.assertIn("timed out", str(error))
        self.assertEqual(len(calls), 2)

    def test_missing_report_is_an_error_not_a_retry(self):
        error, calls = self.run_with(["no report"])
        self.assertIsInstance(error, drc_mod.DrcFailed)
        self.assertEqual(len(calls), 1)


class NameTests(unittest.TestCase):
    def test_pairs(self):
        nets = ["USB_DP", "USB_DM", "HDMI_D0+", "HDMI_D0-", "CLK_P", "CLK_N", "LVDS1_P", "LVDS1_N", "TXP1", "TXN1", "EN", "RESET", "MIPI_P", "Net-(R1-Pad1)", "Net-(R1-Pad2)"]
        pairs = {p["name"]: (p["p"], p["n"]) for p in infer_pairs(nets)}
        self.assertEqual(pairs["USB"], ("USB_DP", "USB_DM"))
        self.assertEqual(pairs["HDMI_D0"], ("HDMI_D0+", "HDMI_D0-"))
        self.assertEqual(pairs["CLK"], ("CLK_P", "CLK_N"))
        self.assertEqual(pairs["LVDS1"], ("LVDS1_P", "LVDS1_N"))
        self.assertEqual(pairs["TX1"], ("TXP1", "TXN1"))
        self.assertEqual(len(pairs), 5)  # MIPI_P has no partner; EN/RESET are not a pair
        used = [n for p in infer_pairs(nets) for n in (p["p"], p["n"])]
        self.assertEqual(len(used), len(set(used)))

    def test_buses(self):
        nets = [f"DDR_DQ{i}" for i in range(16)] + [f"/mem/A[{i}]" for i in range(4)] + ["D0", "D1", "CLK", "Net-(U1-Pad1)", "Net-(U1-Pad2)", "Net-(U1-Pad3)", "Net-(U1-Pad4)"]
        buses = {b["name"]: b["nets"] for b in infer_buses(nets)}
        self.assertEqual(buses["DDR_DQ*"][:3], ["DDR_DQ0", "DDR_DQ1", "DDR_DQ2"])
        self.assertEqual(buses["DDR_DQ*"][-1], "DDR_DQ15")
        self.assertEqual(buses["/mem/A*"], [f"/mem/A[{i}]" for i in range(4)])
        self.assertEqual(set(buses), {"DDR_DQ*", "/mem/A*"})  # D0/D1 too small, Net-(…) generated
        self.assertEqual(infer_buses(nets, exclude=[f"DDR_DQ{i}" for i in range(14)], min_members=2)[0]["name"], "/mem/A*")
        self.assertTrue(is_auto_name("/sheet/Net-(C1-Pad1)"))
        self.assertTrue(is_auto_name("unconnected-(U1-NC-Pad4)"))
        self.assertFalse(is_auto_name("NetWork_CLK"))


class CompareTests(unittest.TestCase):
    def setUp(self):
        self.baseline = make_baseline()

    def test_board_state_derives_pairs_buses_and_net_completion(self):
        ref = self.baseline["reference"]
        self.assertEqual([(p["name"], p["skew_mm"]) for p in ref["diff_pairs"]], [("USB", 0.4)])
        self.assertEqual([(b["name"], b["spread_mm"]) for b in ref["buses"]], [("D*", 3.5)])
        self.assertEqual((ref["nets"]["complete"], ref["nets"]["incomplete"]), (7, 0))
        self.assertEqual(schema.validate_file(self.baseline, SCHEMAS_DIR / "baseline.schema.json"), [])

    def test_compare_fully_routed(self):
        nets = dict(REF_NETS, USB_DM=(20.1, 1), CLK=(36.0, 3))
        r = make_result(self.baseline, nets, errors={"clearance": 2, "track_dangling": 1})
        c = r["compare"]
        self.assertEqual(c["completion"], 1.0)
        self.assertEqual(c["unconnected"], {"reference": 0, "routed": 0})
        self.assertEqual(c["drc"]["errors"], {"reference": 2, "routed": 3, "delta": 1})
        self.assertEqual((c["drc"]["new_errors"], c["drc"]["new_routing_errors"]), (1, 1))
        self.assertEqual(c["drc"]["by_type"]["track_dangling"]["error"], {"reference": 0, "routed": 1, "delta": 1})
        self.assertEqual(c["drc"]["by_type"]["silk_overlap"]["warning"]["delta"], -3)
        self.assertAlmostEqual(c["wirelength"]["ratio"], round((116.9 - 0.3 + 6.0) / 116.9, 4))
        self.assertEqual((c["vias"]["reference"], c["vias"]["routed"], c["vias"]["ratio"]), (4, 5, 1.25))
        self.assertEqual(c["pair_skew"]["max_mm"], {"reference": 0.4, "routed": 0.1})
        self.assertEqual(c["bus_skew"]["max_spread_mm"], {"reference": 3.5, "routed": 3.5})
        self.assertEqual(c["nets"], {"routable": 7, "complete": 7, "complete_reference": 7})

    def test_compare_partial_routing(self):
        nets = dict(REF_NETS, USB_DM=(0.0, 0), D3=(0.0, 0))
        c = make_result(self.baseline, nets, open_nets=["USB_DM", "D3", "D3"])["compare"]
        self.assertEqual(c["completion"], 0.7)  # 3 of 10 connections missing
        self.assertEqual(c["nets"]["complete"], 5)
        # An unrouted leg must not show up as a huge (or zero) skew.
        self.assertEqual((c["pair_skew"]["pairs"], c["pair_skew"]["pairs_routed"]), (1, 0))
        self.assertIsNone(c["pair_skew"]["max_mm"]["routed"])
        self.assertEqual(c["bus_skew"]["buses_routed"], 0)
        self.assertIsNone(c["vias"]["ratio"] if c["vias"]["reference"] == 0 else None)

    def test_completion_counts_what_zones_leave_to_do(self):
        base = copy.deepcopy(self.baseline)
        base["connections"].update(total=25, after_zone_fill=10)
        c = make_result(base, REF_NETS, open_nets=["D0", "D1", "D2"])["compare"]
        self.assertEqual((c["connections_total"], c["connections_all"], c["completion"]), (10, 25, 0.7))
        # Zone fill split by tracks can leave more open than there was to route: not below 0.
        many = make_result(base, REF_NETS, open_nets=["D0"] * 12)["compare"]
        self.assertEqual(many["completion"], 0.0)
        base["connections"]["after_zone_fill"] = None
        self.assertEqual(make_result(base, REF_NETS, open_nets=["D0"] * 5)["compare"]["completion"], 0.8)

    def test_zero_reference_gives_null_ratio(self):
        base = copy.deepcopy(self.baseline)
        base["reference"]["vias"] = {"total": 0, "through": 0, "blind_buried": 0, "micro": 0}
        base["connections"].update(total=0, after_zone_fill=0)
        c = make_result(base, REF_NETS)["compare"]
        self.assertIsNone(c["vias"]["ratio"])
        self.assertEqual(c["completion"], 1.0)

    def test_report_matches_schema_and_table(self):
        ok = make_result(self.baseline, REF_NETS)
        failed = {
            "board": "broken", "title": "", "tier": 1, "kind": "kicad", "mode": "kicad", "copper_layers": 6,
            "status": "router_error", "error": "oxide-route exited with 1: parse error at 3:4",
            "router": {"command": ["oxide-route"], "exit_code": 1, "timed_out": False, "wall_s": 0.2, "peak_rss_bytes": None, "phases_ms": {}, "own": None},
            "harness_s": {}, "transfer": None, "routed": None, "compare": None, "artifacts": {"dir": "broken/kicad"},
        }
        report = make_report([ok, failed])
        self.assertEqual(schema.validate_file(report, SCHEMAS_DIR / "report.schema.json"), [])
        table = compare_mod.markdown_table(report)
        rows = [line for line in table.splitlines() if line.startswith("| ")]
        self.assertEqual(len(rows), 3)
        self.assertEqual(len({line.count("|") for line in rows}), 1, "ragged table")
        self.assertIn("| demo | 2 | 2 | dsn | ok | 100.0% | 0 / 0 / 10 | n/a |", table)
        self.assertIn("router_error", table)
        self.assertEqual(compare_mod.drc_changes_markdown(report), "")
        noisy = make_report([make_result(self.baseline, REF_NETS, errors={"clearance": 1, "shorting_items": 2})])
        self.assertIn("- `demo` (dsn): clearance 2 -> 1, shorting_items 0 -> 2", compare_mod.drc_changes_markdown(noisy))
        self.assertIn("parse error at 3:4", table)


class RegressionTests(unittest.TestCase):
    def setUp(self):
        self.baseline = make_baseline()
        self.old = make_report([make_result(self.baseline, REF_NETS)])
        self.default = compare_mod.load_thresholds(None)

    def check(self, new_result: dict, thresholds=None) -> list[str]:
        items = compare_mod.regressions(self.old, make_report([new_result]), thresholds or self.default)
        return [i["metric"] for i in items]

    def test_identical_run_is_clean(self):
        self.assertEqual(self.check(make_result(self.baseline, REF_NETS)), [])

    def test_completion_drop(self):
        worse = make_result(self.baseline, dict(REF_NETS, D3=(0.0, 0)), open_nets=["D3"])
        self.assertEqual(self.check(worse), ["completion"])
        lenient = compare_mod.load_thresholds(None, {"max_completion_drop": 0.15})
        self.assertEqual(self.check(worse, lenient), [])

    def test_new_drc_errors(self):
        worse = make_result(self.baseline, REF_NETS, errors={"clearance": 2, "shorting_items": 2, "silk_edge_clearance": 1})
        self.assertEqual(self.check(worse), ["drc_errors"])
        self.assertEqual(self.check(worse, compare_mod.load_thresholds(None, {"max_new_drc_errors": 3})), [])
        # Fewer errors of one type do not pay for more of another.
        swapped = make_result(self.baseline, REF_NETS, errors={"clearance": 1, "shorting_items": 1})
        self.assertEqual(self.check(swapped), ["drc_errors"])
        only_silk = make_result(self.baseline, REF_NETS, errors={"clearance": 2, "silk_edge_clearance": 4})
        self.assertEqual(self.check(only_silk, compare_mod.load_thresholds(None, {"drc_routing_only": True})), [])

    def test_wirelength_and_vias(self):
        longer = make_result(self.baseline, dict(REF_NETS, CLK=(40.0, 2)))  # +8.6 %
        self.assertEqual(self.check(longer), ["wirelength"])
        self.assertEqual(self.check(longer, compare_mod.load_thresholds(None, {"max_wirelength_increase": 0.10})), [])
        more_vias = make_result(self.baseline, dict(REF_NETS, CLK=(30.0, 6)))  # 4 -> 8 vias; limit 4*1.1+2
        self.assertEqual(self.check(more_vias), ["vias"])
        self.assertEqual(self.check(make_result(self.baseline, dict(REF_NETS, CLK=(30.0, 4)))), [])

    def test_better_completion_excuses_more_copper(self):
        partial = make_result(self.baseline, dict(REF_NETS, CLK=(0.0, 0)), open_nets=["CLK"])
        self.old = make_report([partial])
        full = make_result(self.baseline, REF_NETS)
        self.assertEqual(self.check(full), [])

    def test_status_change_and_missing_board(self):
        broken = make_result(self.baseline, REF_NETS, status="router_timeout")
        broken["compare"] = None
        self.assertEqual(self.check(broken), ["status"])
        empty = make_report([])
        self.assertEqual(compare_mod.regressions(self.old, empty, self.default), [])
        strict = compare_mod.load_thresholds(None, {"require_all": True})
        self.assertEqual([i["metric"] for i in compare_mod.regressions(self.old, empty, strict)], ["missing"])

    def test_optional_checks_and_per_board_overrides(self):
        skewed = make_result(self.baseline, dict(REF_NETS, USB_DM=(20.6, 1), D3=(13.6, 0)), wall_s=30.0)
        self.assertEqual(self.check(skewed), [])
        t = compare_mod.load_thresholds(None, {"max_pair_skew_increase_mm": 0.05, "max_bus_skew_increase_mm": 0.05, "max_runtime_increase": 0.5})
        self.assertEqual(sorted(self.check(skewed, t)), ["bus_skew", "pair_skew", "runtime"])
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "t.json"
            path.write_text(json.dumps({"default": {"max_wirelength_increase": 0.0}, "boards": {"demo:dsn": {"max_wirelength_increase": 0.5}, "other": {"via_slack": 0}}}))
            t = compare_mod.load_thresholds(path, {"max_new_drc_errors": 1, "max_via_increase": None})
            self.assertEqual(t.default.max_wirelength_increase, 0.0)
            self.assertEqual(t.default.max_new_drc_errors, 1)
            self.assertEqual(t.default.max_via_increase, 0.10)
            self.assertEqual(t.for_result("demo", "dsn").max_wirelength_increase, 0.5)
            self.assertEqual(t.for_result("demo", "kicad").max_wirelength_increase, 0.0)
            path.write_text(json.dumps({"default": {"max_wirelenght_increase": 0.1}}))
            with self.assertRaises(ValueError):
                compare_mod.load_thresholds(path)


# --- schema validator, constraints template -------------------------------------------------


class SchemaTests(unittest.TestCase):
    def test_validator(self):
        s = {
            "type": "object", "required": ["a"], "additionalProperties": False,
            "properties": {
                "a": {"type": "integer", "minimum": 0}, "b": {"anyOf": [{"type": "string", "pattern": "^x"}, {"type": "null"}]},
                "c": {"type": "array", "items": {"$ref": "#/$defs/e"}, "minItems": 1},
            },
            "$defs": {"e": {"enum": ["p", "q"]}},
        }
        self.assertEqual(schema.validate({"a": 1, "b": None, "c": ["p"]}, s), [])
        self.assertEqual(len(schema.validate({"a": -1, "b": "y", "c": [], "d": 1}, s)), 4)
        self.assertEqual(len(schema.validate({"b": "xy", "c": ["p", "z"]}, s)), 2)
        self.assertEqual(len(schema.validate({"a": True}, s)), 1)  # bool is not an integer
        with self.assertRaises(ValueError):
            schema.validate({}, {"type": "object", "dependentRequired": {}})

    def test_schemas_reject_broken_documents(self):
        base = make_baseline()
        broken = copy.deepcopy(base)
        del broken["reference"]["vias"]["micro"]
        broken["connections"]["total"] = -1
        broken["extra"] = 1
        errors = schema.validate_file(broken, SCHEMAS_DIR / "baseline.schema.json")
        self.assertEqual(len(errors), 3, errors)
        report = make_report([make_result(base, REF_NETS)])
        report["results"][0]["status"] = "fine"
        report["results"][0]["compare"]["completion"] = 1.5
        self.assertEqual(len(schema.validate_file(report, SCHEMAS_DIR / "report.schema.json")), 2)


class ConstraintsTemplateTests(unittest.TestCase):
    NETCLASSES = {
        "min_track_width_nm": 100000, "min_clearance_nm": 120000, "min_via_diameter_nm": 450000, "min_via_drill_nm": 250000,
        "min_microvia_diameter_nm": None, "min_microvia_drill_nm": None, "edge_clearance_nm": 300000, "board_thickness_nm": 1600000,
        "classes": [
            {"name": "Default", "clearance_nm": 150000, "track_width_nm": 200000, "via_diameter_nm": 600000, "via_drill_nm": 300000, "diff_pair_width_nm": None, "diff_pair_gap_nm": 200000},
            {"name": "USB 90R", "clearance_nm": 200000, "track_width_nm": 180000, "via_diameter_nm": None, "via_drill_nm": None, "diff_pair_width_nm": 180000, "diff_pair_gap_nm": 150000},
            {"name": "Empty", "clearance_nm": None, "track_width_nm": None, "via_diameter_nm": None, "via_drill_nm": None, "diff_pair_width_nm": None, "diff_pair_gap_nm": None},
        ],
    }
    LAYERS = [{"name": "F.Cu", "type": "signal"}, {"name": "In1.Cu", "type": "power"}, {"name": "B.Cu", "type": "signal"}]
    PER_NET = {
        "/usb/D+": {"pads": 2, "class": "USB 90R,Default", "length_mm": 1.0, "vias": 0},
        "/usb/D-": {"pads": 2, "class": "USB 90R,Default", "length_mm": 1.0, "vias": 0},
        'odd"name_P': {"pads": 2, "class": "Default", "length_mm": 1.0, "vias": 0},
        'odd"name_N': {"pads": 2, "class": "Default", "length_mm": 1.0, "vias": 0},
        "LONE_P": {"pads": 1, "class": "Default", "length_mm": 0.0, "vias": 0},
    }

    def test_template_is_valid_toml_with_known_fields_only(self):
        text = constraints_mod.template("Board", self.NETCLASSES, self.LAYERS, self.PER_NET)
        data = tomllib.loads(text)
        self.assertLessEqual(set(data), {"board", "stackup", "bga", "net_classes", "diff_pairs", "match_groups"})
        self.assertLessEqual(set(data["board"]), constraints_mod.SCHEMA["board"])
        self.assertLessEqual(set(data["stackup"]), constraints_mod.SCHEMA["stackup"])
        for name, cls in data["net_classes"].items():
            self.assertLessEqual(set(cls), constraints_mod.SCHEMA["net_classes"], name)
        for pair in data["diff_pairs"]:
            self.assertLessEqual(set(pair), constraints_mod.SCHEMA["diff_pairs"])
        self.assertEqual(data["board"]["min_trace_width_nm"], 100000)
        self.assertEqual(data["board"]["min_via_pad_nm"], 450000)
        self.assertEqual(data["stackup"]["board_thickness_nm"], 1600000)
        self.assertEqual(data["net_classes"]["USB 90R"], {"trace_width_nm": 180000, "clearance_nm": 200000, "diff_pair_gap_nm": 150000})
        self.assertNotIn("Empty", data["net_classes"])
        pairs = {p["name"]: p for p in data["diff_pairs"]}
        self.assertEqual(pairs["/usb/D"], {"name": "/usb/D", "p_net": "/usb/D+", "n_net": "/usb/D-", "net_class": "USB 90R"})
        self.assertEqual(pairs['odd"name']["p_net"], 'odd"name_P')
        self.assertNotIn("net_class", pairs['odd"name'])

    def test_field_table_mirrors_the_router(self):
        """SCHEMA must list exactly the fields of the serde structs in constraints.rs."""
        source = REPO_ROOT / "crates" / "router-dsn" / "src" / "constraints.rs"
        if not source.is_file():
            self.skipTest("router sources not present")
        text = source.read_text(encoding="utf-8")
        structs = {
            "board": "BoardSection", "stackup": "StackupSection", "stackup.layers": "StackupLayer", "bga": "BgaSection",
            "net_classes": "NetClassSection", "net_classes.layers": "LayerRuleSection", "diff_pairs": "DiffPairSection",
            "match_groups": "MatchGroupSection",
        }
        for section, struct in structs.items():
            m = re.search(r"pub struct %s \{(.*?)\n\}" % struct, text, re.S)
            self.assertIsNotNone(m, struct)
            body = m.group(1)
            fields = set()
            for rename, name in re.findall(r'(?:#\[serde\(rename = "(\w+)"\)\]\s*)?pub (\w+):', body):
                fields.add(rename or name)
            self.assertEqual(fields, constraints_mod.SCHEMA[section], f"{struct} changed: update oxbench/constraints.py")


# --- processes and tool discovery ------------------------------------------------------------


class ProcTests(unittest.TestCase):
    def test_exit_code_output_and_memory(self):
        with tempfile.TemporaryDirectory() as d:
            out = Path(d) / "out.txt"
            code = "import sys; x = bytearray(40_000_000); print('hello'); sys.stderr.write('oops'); sys.exit(3)"
            r = proc.run([sys.executable, "-c", code], timeout=60, stdout_path=out, stderr_path=Path(d) / "err.txt")
            self.assertEqual((r.exit_code, r.timed_out, r.ok), (3, False, False))
            self.assertEqual(out.read_text().strip(), "hello")
            self.assertEqual(proc.tail(Path(d) / "err.txt"), "oops")
            self.assertGreater(r.wall_s, 0)
            if sys.platform in ("win32", "linux", "darwin"):
                self.assertIsNotNone(r.peak_rss_bytes)
                self.assertGreater(r.peak_rss_bytes, 40_000_000)
                self.assertLess(r.peak_rss_bytes, 2_000_000_000)

    def test_one_file_for_both_streams(self):
        with tempfile.TemporaryDirectory() as d:
            log = Path(d) / "log.txt"
            code = "import sys; print('a', flush=True); print('b', file=sys.stderr, flush=True)"
            r = proc.run([sys.executable, "-c", code], timeout=60, stdout_path=log, stderr_path=log)
            self.assertTrue(r.ok)
            self.assertEqual(log.read_text().split(), ["a", "b"])

    def test_timeout_kills_the_process(self):
        r = proc.run([sys.executable, "-c", "import time; time.sleep(60)"], timeout=1.0)
        self.assertTrue(r.timed_out)
        self.assertIsNone(r.exit_code)
        self.assertLess(r.wall_s, 30)


@contextlib.contextmanager
def environ(**values):
    saved = {k: os.environ.get(k) for k in values}
    try:
        for k, v in values.items():
            if v is None:
                os.environ.pop(k, None)
            else:
                os.environ[k] = v
        yield
    finally:
        for k, v in saved.items():
            if v is None:
                os.environ.pop(k, None)
            else:
                os.environ[k] = v


class DiscoveryTests(unittest.TestCase):
    def test_overrides_win(self):
        with environ(KICAD_CLI="/nowhere/kicad-cli", KICAD_PYTHON="/nowhere/python"):
            self.assertEqual(kicad_mod.cli_candidates(), ["/nowhere/kicad-cli"])
            self.assertEqual(kicad_mod.python_candidates("/nowhere/kicad-cli"), ["/nowhere/python"])
            with self.assertRaises(kicad_mod.KicadNotFound):
                kicad_mod.find_kicad(refresh=True)
        kicad_mod._cached = None

    def test_version_ordering_and_headless_prefix(self):
        self.assertGreater(kicad_mod._version_key(Path("10.0")), kicad_mod._version_key(Path("9.0")))
        with environ(OXBENCH_XVFB="0"):
            self.assertEqual(kicad_mod.headless_prefix(), [])
        env = kicad_mod.worker_env()
        self.assertEqual(env["PYTHONNOUSERSITE"], "1")
        self.assertNotIn("PYTHONHOME", env)

    def test_kicad_runs_with_a_private_configuration_by_default(self):
        with environ(OXBENCH_KICAD_CONFIG=None, KICAD_CONFIG_HOME=None):
            env = kicad_mod.worker_env()
            self.assertEqual(Path(env["KICAD_CONFIG_HOME"]), BENCH / ".kicad-config")
            self.assertEqual(kicad_mod.config_label(), "private")
        with environ(OXBENCH_KICAD_CONFIG="user", KICAD_CONFIG_HOME=None):
            self.assertNotIn("KICAD_CONFIG_HOME", kicad_mod.worker_env())
            self.assertEqual(kicad_mod.config_label(), "user")
        with tempfile.TemporaryDirectory() as d:
            with environ(OXBENCH_KICAD_CONFIG=d, KICAD_CONFIG_HOME=None):
                self.assertEqual(kicad_mod.worker_env()["KICAD_CONFIG_HOME"], d)
                self.assertEqual(kicad_mod.config_label(), "custom")
            # A configuration the caller chose already is left alone.
            with environ(OXBENCH_KICAD_CONFIG=None, KICAD_CONFIG_HOME=d):
                self.assertEqual(kicad_mod.worker_env()["KICAD_CONFIG_HOME"], d)
                self.assertEqual(kicad_mod.config_label(), "user")

    def test_router_binary_must_be_named(self):
        import run_benchmarks

        with environ(OXIDE_ROUTE=None):
            with self.assertRaises(FileNotFoundError):
                run_benchmarks.find_router(None)
            with contextlib.redirect_stderr(io.StringIO()):
                self.assertEqual(run_benchmarks.main(["--board", "none"]), 2)
        with environ(OXIDE_ROUTE=sys.executable):
            self.assertEqual(run_benchmarks.find_router(None), Path(sys.executable).resolve())
        with self.assertRaises(FileNotFoundError):
            run_benchmarks.find_router("/nowhere/oxide-route")

    def test_router_summary_digest(self):
        import run_benchmarks

        summary = load_json("router_summary_mini.json")
        own = run_benchmarks.own_numbers(summary)
        self.assertEqual((own["connections_routed"], own["connections_failed"], own["completion"]), (5, 0, 1.0))
        self.assertEqual((own["drc_violations"], own["vias"], own["converged"]), (0, 3, True))
        phases = run_benchmarks.phases(summary)
        self.assertLessEqual({"route", "optimize", "drc", "total"}, set(phases))
        self.assertEqual(run_benchmarks.own_numbers({})["completion"], None)
        metrics = raw_metrics({"A": (1.0, 2), "B": (2.0, 1)})
        self.assertEqual(metrics["segments"], 2)
        ok = run_benchmarks.transfer_check({"kicad": {"segments": 2, "vias": 3}}, "kicad", metrics)
        self.assertTrue(ok["match"])
        lost = run_benchmarks.transfer_check({"ses": {"segments": 2, "vias": 4}}, "dsn", metrics)
        self.assertEqual((lost["match"], lost["router_vias"], lost["kicad_vias"]), (False, 4, 3))
        report = make_report([dict(make_result(make_baseline(), REF_NETS), transfer=lost)])
        self.assertIn("KiCad holds 2 segments and 3 vias, oxide-route wrote 2 and 4", compare_mod.markdown_table(report))


if __name__ == "__main__":
    unittest.main()
