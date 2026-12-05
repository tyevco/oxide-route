"""End-to-end smoke test on the repository's hand-written mini board.

Needs KiCad (``kicad-cli`` and ``pcbnew``) and an ``oxide-route`` binary, and skips cleanly
without them. No network: the board is ``tests/fixtures/kicad/mini.kicad_pcb``.

The binary is taken from ``$OXIDE_ROUTE``, else from ``target/release`` of this checkout
(``cargo build --release -p router-cli``).

    python -m unittest discover -s benchmarks/tests -v
"""

from __future__ import annotations

import contextlib
import io
import json
import os
import sys
import tempfile
import unittest
from pathlib import Path

BENCH = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(BENCH))

import prepare_fixtures  # noqa: E402
import run_benchmarks  # noqa: E402
from oxbench import REPO_ROOT, SCHEMAS_DIR, schema  # noqa: E402
from oxbench.kicad import have_kicad  # noqa: E402

MINI = REPO_ROOT / "tests" / "fixtures" / "kicad" / "mini.kicad_pcb"


def router_binary() -> Path | None:
    env = os.environ.get("OXIDE_ROUTE")
    if env:
        return Path(env) if Path(env).is_file() else None
    for name in ("oxide-route.exe", "oxide-route"):
        p = REPO_ROOT / "target" / "release" / name
        if p.is_file():
            return p
    return None


def quiet(fn, argv: list[str]) -> tuple[int, str]:
    out, err = io.StringIO(), io.StringIO()
    with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
        code = fn(argv)
    return code, out.getvalue() + err.getvalue()


@unittest.skipUnless(MINI.is_file(), "mini fixture not present")
@unittest.skipUnless(have_kicad(), "KiCad (kicad-cli + pcbnew) not found; set KICAD_CLI / KICAD_PYTHON")
class KicadSmoke(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory(ignore_cleanup_errors=True)
        cls.addClassCleanup(cls.tmp.cleanup)
        cls.root = Path(cls.tmp.name)
        cls.fixtures = cls.root / "fixtures"
        cls.prepare_args = ["--pcb", str(MINI), "--id", "mini", "--fixtures-dir", str(cls.fixtures), "--constraints-template"]
        cls.prepare_code, cls.prepare_out = quiet(prepare_fixtures.main, cls.prepare_args)

    def baseline(self) -> dict:
        with open(self.fixtures / "mini" / "baseline.json", encoding="utf-8") as f:
            return json.load(f)

    def test_1_prepare_writes_a_valid_fixture(self):
        self.assertEqual(self.prepare_code, 0, self.prepare_out)
        fx = self.fixtures / "mini"
        b = self.baseline()
        self.assertEqual(schema.validate_file(b, SCHEMAS_DIR / "baseline.schema.json"), [])
        for name in ("mini_reference.kicad_pcb", "mini_unrouted.kicad_pcb", "mini_unrouted.kicad_pro", "mini.dsn", "reference_drc.json", "constraints.template.toml"):
            self.assertTrue((fx / name).is_file(), name)
        ref = b["reference"]
        self.assertEqual(b["design"]["copper_layers"], 4)
        self.assertEqual(ref["vias"], {"total": 1, "through": 1, "blind_buried": 0, "micro": 0})
        self.assertEqual((ref["segments"], ref["arcs"]), (1, 1))
        self.assertAlmostEqual(ref["wirelength_mm"], 5.0 + 3.14159, places=3)
        self.assertEqual(b["connections"]["removed"], {"segments": 1, "arcs": 1, "vias": 1, "teardrops": 0})
        self.assertEqual(b["connections"]["total"], 3)
        # The stripped board keeps footprints, nets, outline, zones and rule areas, and has no routing.
        text = (fx / "mini_unrouted.kicad_pcb").read_text(encoding="utf-8")
        for token in ("(segment", "(arc\n", "(via\n", "(filled_polygon"):
            self.assertNotIn(token, text.replace("\t", ""), token)
        for token in ("(footprint", "Edge.Cuts", "(zone", "(keepout", '"SIG"', '"GND"'):
            self.assertIn(token, text, token)
        self.assertIn("(pcb ", (fx / "mini.dsn").read_text(encoding="utf-8")[:200])

    def test_2_prepare_is_idempotent(self):
        fx = self.fixtures / "mini"
        before = {p.name: p.stat().st_mtime_ns for p in fx.iterdir() if p.is_file()}
        code, out = quiet(prepare_fixtures.main, self.prepare_args)
        self.assertEqual(code, 0, out)
        self.assertIn("up to date", out)
        after = {p.name: p.stat().st_mtime_ns for p in fx.iterdir() if p.is_file()}
        self.assertEqual(before, after)

    def test_3_route_and_judge_in_both_modes(self):
        router = router_binary()
        if router is None:
            self.skipTest("no oxide-route binary: set OXIDE_ROUTE or run `cargo build --release -p router-cli`")
        results = self.root / "results"
        args = [
            "--oxide-route", str(router), "--fixtures-dir", str(self.fixtures), "--results-dir", str(results),
            "--mode", "both", "--timeout", "300", "--router-threads", "2",
        ]
        code, out = quiet(run_benchmarks.main, args)
        self.assertEqual(code, 0, out)
        with open(results / "report.json", encoding="utf-8") as f:
            report = json.load(f)
        self.assertEqual(schema.validate_file(report, SCHEMAS_DIR / "report.schema.json"), [])
        by_mode = {r["mode"]: r for r in report["results"]}
        self.assertEqual(set(by_mode), {"dsn", "kicad"})
        for mode, r in by_mode.items():
            self.assertEqual(r["status"], "ok", f"{mode}: {r['error']}")
            self.assertTrue((results / "mini" / mode / "mini_routed.kicad_pcb").is_file())
            self.assertTrue((results / "mini" / mode / "drc.json").is_file())
            self.assertGreater(r["router"]["wall_s"], 0)
            self.assertIn("route", r["router"]["phases_ms"])
            self.assertEqual(r["compare"]["connections_total"], 3)
            self.assertEqual(r["compare"]["drc"]["new_routing_errors"], 0, mode)
            # KiCad holds exactly the copper oxide-route says it wrote.
            self.assertTrue(r["transfer"]["match"], f"{mode}: {r['transfer']}")
        # oxide-route's native KiCad path routes the board completely and KiCad agrees.
        kicad = by_mode["kicad"]["compare"]
        self.assertEqual(kicad["completion"], 1.0)
        self.assertEqual(kicad["unconnected"]["routed"], 0)
        self.assertGreater(by_mode["kicad"]["routed"]["wirelength_mm"], 0)
        # The DSN round trip must import whatever the router wrote: KiCad's track count
        # equals the session's wire count, so nothing was dropped on import.
        dsn = by_mode["dsn"]
        self.assertEqual(dsn["routed"]["segments"] + dsn["routed"]["vias"]["total"], dsn["harness_s"]["ses_tracks_imported"])
        self.assertIn("| mini |", out)

        # --reuse-routes redoes KiCad's part only: the router record is the saved one.
        code, out = quiet(run_benchmarks.main, args + ["--reuse-routes"])
        self.assertEqual(code, 0, out)
        self.assertIn("reusing the saved run", out)
        with open(results / "report.json", encoding="utf-8") as f:
            rejudged = json.load(f)
        for old, new in zip(report["results"], rejudged["results"]):
            self.assertEqual(old["router"], new["router"])
            self.assertEqual(old["compare"], new["compare"])

        # Regression gate: the same report as baseline passes ...
        again = results / "again"
        code, out = quiet(run_benchmarks.main, args[:5] + [str(again)] + args[6:] + ["--baseline-report", str(results / "report.json")])
        self.assertEqual(code, 0, out)
        # ... and a baseline that was better than this run fails it.
        better = json.loads(json.dumps(report))
        for r in better["results"]:
            if r["mode"] == "kicad":
                r["compare"]["wirelength"]["routed_mm"] /= 2
                r["compare"]["vias"]["routed"] = 0
        doctored = self.root / "better.json"
        doctored.write_text(json.dumps(better), encoding="utf-8")
        code, out = quiet(run_benchmarks.main, args[:5] + [str(again)] + args[6:] + ["--baseline-report", str(doctored)])
        self.assertEqual(code, 1, out)
        self.assertIn("wirelength", out)
        with open(again / "report.json", encoding="utf-8") as f:
            gated = json.load(f)
        self.assertEqual({i["metric"] for i in gated["regressions"]["items"]}, {"wirelength", "vias"})
        self.assertEqual(schema.validate_file(gated, SCHEMAS_DIR / "report.schema.json"), [])


if __name__ == "__main__":
    unittest.main()
