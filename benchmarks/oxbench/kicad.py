"""Locating KiCad (``kicad-cli`` and a Python interpreter that can ``import pcbnew``).

Search order, for both tools:

1. the override environment variables ``KICAD_CLI`` and ``KICAD_PYTHON``;
2. ``PATH``;
3. the platform's standard install locations (``C:\\Program Files\\KiCad\\<ver>\\bin`` on
   Windows, ``/Applications/KiCad/KiCad.app`` on macOS).

On Linux the system ``python3`` normally carries ``pcbnew`` (distribution packages install
it into ``dist-packages``), so the interpreter running the harness is tried first.
"""

from __future__ import annotations

import os
import re
import shutil
import subprocess
import sys
from dataclasses import dataclass
from pathlib import Path


class KicadNotFound(RuntimeError):
    """KiCad (or one of its two tools) is not installed or not usable."""


@dataclass(frozen=True)
class Kicad:
    cli: str
    python: str
    version: str

    @property
    def major(self) -> int:
        m = re.match(r"(\d+)", self.version)
        return int(m.group(1)) if m else 0


def _version_key(path: Path) -> tuple:
    return tuple(int(p) for p in re.findall(r"\d+", path.name)) or (0,)


def _windows_bin_dirs() -> list[Path]:
    roots = []
    for var in ("ProgramFiles", "ProgramW6432", "ProgramFiles(x86)"):
        base = os.environ.get(var)
        if base:
            roots.append(Path(base) / "KiCad")
    local = os.environ.get("LOCALAPPDATA")
    if local:
        roots.append(Path(local) / "Programs" / "KiCad")
    dirs: list[Path] = []
    for root in roots:
        if root.is_dir():
            versions = sorted((p for p in root.iterdir() if (p / "bin").is_dir()), key=_version_key, reverse=True)
            dirs.extend(p / "bin" for p in versions)
    seen, out = set(), []
    for d in dirs:
        if d not in seen:
            seen.add(d)
            out.append(d)
    return out


_MAC_APP = Path("/Applications/KiCad/KiCad.app/Contents")


def cli_candidates() -> list[str]:
    """Every place ``kicad-cli`` may be, best first (existing files only)."""
    out: list[str] = []
    env = os.environ.get("KICAD_CLI")
    if env:
        return [env]
    found = shutil.which("kicad-cli")
    if found:
        out.append(found)
    if sys.platform == "win32":
        out.extend(str(d / "kicad-cli.exe") for d in _windows_bin_dirs() if (d / "kicad-cli.exe").is_file())
    elif sys.platform == "darwin":
        mac = _MAC_APP / "MacOS" / "kicad-cli"
        if mac.is_file():
            out.append(str(mac))
    return out


def python_candidates(cli: str | None) -> list[str]:
    """Interpreters that may be able to ``import pcbnew``, best first."""
    env = os.environ.get("KICAD_PYTHON")
    if env:
        return [env]
    out: list[str] = []
    if cli:
        # KiCad's Windows and macOS bundles ship their own Python beside (or near) kicad-cli.
        bindir = Path(cli).resolve().parent
        for name in ("python.exe", "python3", "python"):
            if (bindir / name).is_file():
                out.append(str(bindir / name))
        mac = bindir.parent / "Frameworks" / "Python.framework" / "Versions" / "Current" / "bin" / "python3"
        if mac.is_file():
            out.append(str(mac))
    out.append(sys.executable)
    for name in ("python3", "python"):
        found = shutil.which(name)
        if found:
            out.append(found)
    seen, uniq = set(), []
    for p in out:
        if p not in seen:
            seen.add(p)
            uniq.append(p)
    return uniq


def _probe_cli(cli: str) -> str | None:
    try:
        r = subprocess.run([cli, "version"], capture_output=True, text=True, timeout=60)
    except (OSError, subprocess.TimeoutExpired):
        return None
    if r.returncode != 0:
        return None
    m = re.search(r"\d+\.\d+(\.\d+)?\S*", r.stdout)
    return m.group(0) if m else None


def _probe_python(python: str) -> str | None:
    code = "import pcbnew, sys; sys.stdout.write(pcbnew.Version())"
    try:
        r = subprocess.run([python, "-c", code], capture_output=True, text=True, timeout=120, env=worker_env())
    except (OSError, subprocess.TimeoutExpired):
        return None
    if r.returncode != 0:
        return None
    return r.stdout.strip().splitlines()[-1] if r.stdout.strip() else None


_cached: Kicad | None = None


def find_kicad(refresh: bool = False) -> Kicad:
    """Locates KiCad or raises :class:`KicadNotFound` saying what is missing."""
    global _cached
    if _cached is not None and not refresh:
        return _cached
    cli, version = None, None
    for cand in cli_candidates():
        version = _probe_cli(cand)
        if version:
            cli = cand
            break
    if not cli:
        raise KicadNotFound(
            "kicad-cli not found: install KiCad 8 or newer, put kicad-cli on PATH, or set KICAD_CLI to its full path"
        )
    python = None
    for cand in python_candidates(cli):
        if _probe_python(cand):
            python = cand
            break
    if not python:
        raise KicadNotFound(
            "no Python interpreter can `import pcbnew` (tried: "
            + ", ".join(python_candidates(cli))
            + "); set KICAD_PYTHON to KiCad's Python"
        )
    _cached = Kicad(cli=cli, python=python, version=version or "unknown")
    return _cached


def have_kicad() -> bool:
    try:
        find_kicad()
        return True
    except KicadNotFound:
        return False


def config_home() -> Path | None:
    """The KiCad configuration directory the harness runs KiCad with (``None``: the user's).

    By default KiCad's tools get a private, initially empty configuration
    (``benchmarks/.kicad-config``, git-ignored) through ``KICAD_CONFIG_HOME``:

    * results do not depend on the user's library tables and settings, and the user's
      settings are not rewritten by every ``kicad-cli`` run;
    * with no global footprint library table, ``kicad-cli pcb drc`` does not load the
      installed libraries for its library-parity checks. That load takes over 1 GB and was
      seen to stall for minutes; without it a DRC of a small board takes half a second.
      The parity checks then report every footprint's library as missing, on the reference
      and on the routed board alike, so they cancel in every comparison.

    ``OXBENCH_KICAD_CONFIG=user`` uses the user's own configuration instead, and
    ``OXBENCH_KICAD_CONFIG=<dir>`` another directory. A ``KICAD_CONFIG_HOME`` already set
    in the environment is respected.
    """
    choice = os.environ.get("OXBENCH_KICAD_CONFIG", "")
    if choice == "user":
        return None
    if choice:
        return Path(choice)
    if os.environ.get("KICAD_CONFIG_HOME"):
        return None
    return Path(__file__).resolve().parent.parent / ".kicad-config"


def config_label() -> str:
    """``private``, ``user`` or ``custom``: which configuration KiCad runs with."""
    home = config_home()
    if home is None:
        return "user"
    return "custom" if os.environ.get("OXBENCH_KICAD_CONFIG") else "private"


def worker_env() -> dict:
    """Environment for KiCad subprocesses: private KiCad configuration (see
    :func:`config_home`), no user site-packages, UTF-8 output.

    ``PYTHONPATH`` is kept (source builds of KiCad are found through it); ``PYTHONHOME``
    is dropped because it would point KiCad's bundled interpreter at another Python.
    """
    env = dict(os.environ)
    env["PYTHONIOENCODING"] = "utf-8"
    env["PYTHONNOUSERSITE"] = "1"
    env.pop("PYTHONHOME", None)
    home = config_home()
    if home is not None:
        home.mkdir(parents=True, exist_ok=True)
        env["KICAD_CONFIG_HOME"] = str(home)
    return env


def headless_prefix() -> list[str]:
    """``xvfb-run -a`` when a Linux/BSD session has no display and Xvfb is installed.

    ``pcbnew``'s Specctra export and zone filler create wxWidgets objects; with no X or
    Wayland display they abort on some builds. ``OXBENCH_XVFB=0`` disables the wrapper and
    ``OXBENCH_XVFB=1`` forces it.
    """
    mode = os.environ.get("OXBENCH_XVFB", "auto")
    if mode == "0" or sys.platform in ("win32", "darwin"):
        return []
    has_display = bool(os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"))
    if mode != "1" and has_display:
        return []
    xvfb = shutil.which("xvfb-run")
    return [xvfb, "-a"] if xvfb else []
