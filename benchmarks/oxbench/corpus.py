"""Downloading, pinning and caching the corpus (used by ``fetch_corpus.py``).

Pinning has two layers: every git source is addressed by a full commit hash, and every
downloaded file's SHA-256 is recorded in ``corpus.lock.json``. A later fetch that produces
different bytes fails instead of silently changing the benchmark.
"""

from __future__ import annotations

import hashlib
import io
import json
import os
import time
import urllib.error
import urllib.request
import zipfile
from pathlib import Path
from typing import Callable

from .manifest import Archive, Board, Manifest

#: Generic client name: requests carry nothing about the user or the project.
USER_AGENT = "corpus-fetch/1.0 (python-urllib)"

Opener = Callable[[str], bytes]


class FetchError(RuntimeError):
    pass


def sha256_bytes(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def http_get(url: str, retries: int = 3, timeout: float = 120) -> bytes:
    if not url.startswith("https://"):
        raise FetchError(f"refusing non-https URL {url}")
    last: Exception | None = None
    for attempt in range(retries):
        try:
            req = urllib.request.Request(url, headers={"User-Agent": USER_AGENT})
            with urllib.request.urlopen(req, timeout=timeout) as r:
                return r.read()
        except urllib.error.HTTPError as e:
            if e.code in (404, 410, 403, 401):
                raise FetchError(f"HTTP {e.code} for {url}") from None
            last = e
        except (urllib.error.URLError, TimeoutError, OSError) as e:
            last = e
        time.sleep(2 * (attempt + 1))
    raise FetchError(f"{url}: {last}")


class Lock:
    """``corpus.lock.json``: ``{"files": {"<board id>/<path>": {"sha256", "size"}}}``."""

    def __init__(self, path: Path):
        self.path = Path(path)
        self.files: dict[str, dict] = {}
        self.dirty = False
        if self.path.is_file():
            with open(self.path, encoding="utf-8") as f:
                data = json.load(f)
            if data.get("schema_version") != 1:
                raise FetchError(f"{self.path}: unsupported lock schema_version")
            self.files = data.get("files", {})

    def get(self, key: str) -> dict | None:
        return self.files.get(key)

    def set(self, key: str, sha256: str, size: int) -> None:
        entry = {"sha256": sha256, "size": size}
        if self.files.get(key) != entry:
            self.files[key] = entry
            self.dirty = True

    def save(self) -> None:
        if not self.dirty:
            return
        data = {"schema_version": 1, "files": dict(sorted(self.files.items()))}
        tmp = self.path.with_suffix(".json.tmp")
        with open(tmp, "w", encoding="utf-8", newline="\n") as f:
            json.dump(data, f, indent=1)
            f.write("\n")
        os.replace(tmp, self.path)
        self.dirty = False


def _write_atomic(dest: Path, data: bytes) -> None:
    dest.parent.mkdir(parents=True, exist_ok=True)
    tmp = dest.with_name(dest.name + ".part")
    tmp.write_bytes(data)
    os.replace(tmp, dest)


def fetch_archive(archive: Archive, corpus_dir: Path, opener: Opener = http_get, offline: bool = False) -> Path:
    """Downloads (or reuses) an archive and checks it against the manifest's SHA-256."""
    dest = corpus_dir / "_archives" / f"{archive.id}.zip"
    if dest.is_file() and sha256_file(dest) == archive.sha256:
        return dest
    if offline:
        raise FetchError(f"archive {archive.id} is not cached (offline)")
    data = opener(archive.url)
    got = sha256_bytes(data)
    if got != archive.sha256:
        raise FetchError(f"archive {archive.id}: SHA-256 is {got}, the manifest pins {archive.sha256}")
    _write_atomic(dest, data)
    return dest


def _archive_member(zf: zipfile.ZipFile, name: str) -> bytes:
    # Members are read by exact name into memory and written to a path built from the
    # manifest, never from the archive, so a hostile archive cannot escape the cache.
    try:
        info = zf.getinfo(name)
    except KeyError:
        raise FetchError(f"archive has no member {name!r}") from None
    if info.file_size > 256 * 1024 * 1024:
        raise FetchError(f"archive member {name!r} is implausibly large")
    return zf.read(info)


def fetch_board(
    board: Board,
    manifest: Manifest,
    corpus_dir: Path,
    lock: Lock,
    *,
    update_lock: bool = False,
    offline: bool = False,
    opener: Opener = http_get,
    log: Callable[[str], None] = print,
) -> dict:
    """Makes ``corpus/<id>/`` hold the board's pinned files.

    Returns ``{"downloaded": n, "cached": n}``. Raises :class:`FetchError` when a file
    cannot be fetched, is not pinned (and ``update_lock`` is off) or does not match its pin.
    """
    if not board.fetchable:
        raise FetchError(f"{board.id}: status {board.status} is not fetchable")
    dest_dir = corpus_dir / board.id
    stats = {"downloaded": 0, "cached": 0}
    zf: zipfile.ZipFile | None = None
    try:
        for rel in board.files:
            key = f"{board.id}/{rel}"
            dest = dest_dir / rel
            pinned = lock.get(key)
            if dest.is_file() and pinned and sha256_file(dest) == pinned["sha256"]:
                stats["cached"] += 1
                continue
            if dest.is_file() and not pinned and update_lock:
                lock.set(key, sha256_file(dest), dest.stat().st_size)
                stats["cached"] += 1
                continue
            if offline:
                raise FetchError(f"{key} is not cached (offline)")
            if not pinned and not update_lock:
                raise FetchError(f"{key} has no entry in {lock.path.name}; run fetch_corpus.py --update-lock")
            if board.archive:
                if zf is None:
                    path = fetch_archive(manifest.archives[board.archive], corpus_dir, opener, offline)
                    zf = zipfile.ZipFile(io.BytesIO(path.read_bytes()))
                data = _archive_member(zf, board.repo_path(rel))
            else:
                data = opener(board.file_url(rel))
            digest = sha256_bytes(data)
            if pinned and digest != pinned["sha256"]:
                if not update_lock:
                    raise FetchError(f"{key}: SHA-256 is {digest}, the lock pins {pinned['sha256']}")
                log(f"  {key}: pin updated")
            lock.set(key, digest, len(data))
            _write_atomic(dest, data)
            stats["downloaded"] += 1
    finally:
        if zf is not None:
            zf.close()
    provenance = {
        "id": board.id,
        "title": board.title,
        "tier": board.tier,
        "status": board.status,
        "source": board.source or manifest.archives[board.archive].url,
        "commit": board.commit,
        "archive": board.archive,
        "licence": board.licence,
        "redistributable": board.redistributable,
        "files": {rel: lock.get(f"{board.id}/{rel}") for rel in board.files},
    }
    text = json.dumps(provenance, indent=1) + "\n"
    src = dest_dir / "SOURCE.json"
    if not src.is_file() or src.read_text(encoding="utf-8") != text:
        dest_dir.mkdir(parents=True, exist_ok=True)
        src.write_text(text, encoding="utf-8", newline="\n")
    return stats


def is_fetched(board: Board, corpus_dir: Path) -> bool:
    return board.fetchable and all((corpus_dir / board.id / rel).is_file() for rel in board.files)
