"""Running a child process with a timeout, measuring wall time and peak resident memory."""

from __future__ import annotations

import os
import signal
import subprocess
import sys
import threading
import time
from dataclasses import dataclass
from pathlib import Path


@dataclass
class ProcResult:
    exit_code: int | None
    wall_s: float
    peak_rss_bytes: int | None
    timed_out: bool

    @property
    def ok(self) -> bool:
        return self.exit_code == 0 and not self.timed_out


def _kill_tree(proc: subprocess.Popen) -> None:
    if proc.poll() is not None:
        return
    try:
        if sys.platform == "win32":
            subprocess.run(
                ["taskkill", "/T", "/F", "/PID", str(proc.pid)],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                check=False,
            )
        else:
            os.killpg(proc.pid, signal.SIGKILL)
    except (OSError, ProcessLookupError):
        pass
    try:
        proc.kill()
    except OSError:
        pass


def _windows_peak_rss(proc: subprocess.Popen) -> int | None:
    import ctypes
    from ctypes import wintypes

    class Counters(ctypes.Structure):
        _fields_ = [
            ("cb", wintypes.DWORD),
            ("PageFaultCount", wintypes.DWORD),
            ("PeakWorkingSetSize", ctypes.c_size_t),
            ("WorkingSetSize", ctypes.c_size_t),
            ("QuotaPeakPagedPoolUsage", ctypes.c_size_t),
            ("QuotaPagedPoolUsage", ctypes.c_size_t),
            ("QuotaPeakNonPagedPoolUsage", ctypes.c_size_t),
            ("QuotaNonPagedPoolUsage", ctypes.c_size_t),
            ("PagefileUsage", ctypes.c_size_t),
            ("PeakPagefileUsage", ctypes.c_size_t),
        ]

    counters = Counters()
    counters.cb = ctypes.sizeof(Counters)
    try:
        psapi = ctypes.WinDLL("psapi", use_last_error=True)
        fn = psapi.GetProcessMemoryInfo
        fn.argtypes = [wintypes.HANDLE, ctypes.POINTER(Counters), wintypes.DWORD]
        fn.restype = wintypes.BOOL
        # The process handle stays valid after exit until the Popen object is closed.
        if fn(int(proc._handle), ctypes.byref(counters), counters.cb):  # noqa: SLF001
            return int(counters.PeakWorkingSetSize)
    except (OSError, AttributeError, ValueError):
        pass
    return None


def run(
    cmd: list[str],
    *,
    timeout: float | None = None,
    cwd: str | os.PathLike | None = None,
    env: dict | None = None,
    stdout_path: str | os.PathLike | None = None,
    stderr_path: str | os.PathLike | None = None,
) -> ProcResult:
    """Runs ``cmd`` to completion (or kills its process tree at ``timeout`` seconds).

    Output goes to the given files (``None`` discards it). ``peak_rss_bytes`` is the
    child's peak resident set (``ru_maxrss`` on POSIX, peak working set on Windows) and is
    ``None`` where the platform does not report it. Only the process itself is measured,
    not its children.
    """
    out = open(stdout_path, "wb") if stdout_path else subprocess.DEVNULL
    if stderr_path and stdout_path and Path(stderr_path) == Path(stdout_path):
        err = subprocess.STDOUT  # one file for both streams
    else:
        err = open(stderr_path, "wb") if stderr_path else subprocess.DEVNULL
    kwargs: dict = {}
    if sys.platform == "win32":
        kwargs["creationflags"] = subprocess.CREATE_NEW_PROCESS_GROUP
    else:
        kwargs["start_new_session"] = True
    start = time.perf_counter()
    timed_out = False
    peak: int | None = None
    try:
        proc = subprocess.Popen(
            [str(c) for c in cmd], cwd=cwd, env=env, stdin=subprocess.DEVNULL, stdout=out, stderr=err, **kwargs
        )
    finally:
        for f in (out, err):
            if f not in (subprocess.DEVNULL, subprocess.STDOUT):
                f.close()
    try:
        if sys.platform == "win32":
            try:
                proc.wait(timeout=timeout)
            except subprocess.TimeoutExpired:
                timed_out = True
                _kill_tree(proc)
                proc.wait()
            peak = _windows_peak_rss(proc)
            code = proc.returncode
        else:
            fired = threading.Event()

            def on_timeout() -> None:
                fired.set()
                _kill_tree(proc)

            timer = threading.Timer(timeout, on_timeout) if timeout else None
            if timer:
                timer.start()
            try:
                # wait4 gives this child's own resource usage (RUSAGE_CHILDREN is cumulative).
                _, status, usage = os.wait4(proc.pid, 0)
            finally:
                if timer:
                    timer.cancel()
            timed_out = fired.is_set()
            code = os.waitstatus_to_exitcode(status)
            proc.returncode = code
            # ru_maxrss is kilobytes on Linux and bytes on macOS.
            peak = int(usage.ru_maxrss) * (1 if sys.platform == "darwin" else 1024)
    except BaseException:
        _kill_tree(proc)
        raise
    wall = time.perf_counter() - start
    return ProcResult(exit_code=None if timed_out else code, wall_s=wall, peak_rss_bytes=peak, timed_out=timed_out)


def tail(path: str | os.PathLike, lines: int = 15, limit: int = 4000) -> str:
    """Last lines of a text file, ANSI colour codes removed (for error messages)."""
    import re

    p = Path(path)
    if not p.is_file():
        return ""
    data = p.read_bytes()[-64_000:].decode("utf-8", errors="replace")
    data = re.sub(r"\x1b\[[0-9;]*m", "", data)
    text = "\n".join(data.strip().splitlines()[-lines:])
    return text[-limit:]
