"""Shared code of the external KiCad validation harness (standard library only).

Nothing in this package imports ``pcbnew`` except :mod:`oxbench.pcb_worker`, which is run
as a separate process under KiCad's own Python interpreter.
"""

from pathlib import Path

#: Bump when ``baseline.json`` changes shape (prepared fixtures are rebuilt).
BASELINE_SCHEMA_VERSION = 1
#: Bump when ``report.json`` changes shape.
REPORT_SCHEMA_VERSION = 1

BENCH_DIR = Path(__file__).resolve().parent.parent
REPO_ROOT = BENCH_DIR.parent
CORPUS_DIR = BENCH_DIR / "corpus"
FIXTURES_DIR = BENCH_DIR / "fixtures"
RESULTS_DIR = BENCH_DIR / "results"
SCHEMAS_DIR = BENCH_DIR / "schemas"
MANIFEST = BENCH_DIR / "corpus.toml"
LOCKFILE = BENCH_DIR / "corpus.lock.json"
