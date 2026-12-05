"""Running :mod:`oxbench.pcb_worker` under KiCad's Python."""

from __future__ import annotations

import json
from pathlib import Path

from . import proc
from .kicad import Kicad, headless_prefix, worker_env

_WORKER = Path(__file__).with_name("pcb_worker.py")


class WorkerFailed(RuntimeError):
    pass


def run_worker(kicad: Kicad, op: str, args: list[str], out_json: str | Path, *, timeout: float = 1800) -> dict:
    """Runs one worker operation; returns its JSON result or raises :class:`WorkerFailed`.

    The worker's own stdout/stderr (pcbnew is chatty) go to ``<out_json>.log``.
    """
    out_json = Path(out_json)
    out_json.parent.mkdir(parents=True, exist_ok=True)
    out_json.unlink(missing_ok=True)
    log = out_json.with_suffix(".log")
    cmd = headless_prefix() + [kicad.python, str(_WORKER), op, *[str(a) for a in args], "--out", str(out_json)]
    r = proc.run(cmd, timeout=timeout, env=worker_env(), stdout_path=log, stderr_path=log)
    if r.timed_out:
        raise WorkerFailed(f"pcbnew worker `{op}` timed out after {timeout:.0f} s")
    if not out_json.is_file():
        # No result file: the interpreter died (pcbnew aborts on some malformed boards).
        raise WorkerFailed(f"pcbnew worker `{op}` crashed (exit {r.exit_code}): {proc.tail(log, 8)}")
    with open(out_json, encoding="utf-8") as f:
        result = json.load(f)
    result["wall_s"] = round(r.wall_s, 3)
    if not result.get("ok"):
        raise WorkerFailed(f"pcbnew worker `{op}`: {result.get('error', 'failed')}")
    return result
