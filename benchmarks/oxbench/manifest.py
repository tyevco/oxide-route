"""The corpus manifest (``corpus.toml``): which boards, from where, pinned to what.

A board entry is one of:

* ``status = "resolved"``: the board the request described, identified and verified;
* ``status = "stand-in"``: the request was too vague to name one design, so a board that
  fits the description was chosen by the harness authors (the user may replace it);
* ``status = "unresolved"``: could not be identified, or its sources are not public;
* ``status = "excluded"``: identified, but it does not qualify (not a KiCad design).

Only ``resolved`` and ``stand-in`` entries are fetched. Entries with
``licence_ok = false`` (no licence that permits download for testing could be confirmed)
are fetched only with ``--allow-unlicensed``.
"""

from __future__ import annotations

import re
import tomllib
from dataclasses import dataclass, field
from pathlib import Path
from urllib.parse import quote

FETCHABLE = ("resolved", "stand-in")
STATUSES = FETCHABLE + ("unresolved", "excluded")
KINDS = ("kicad", "dsn-only")
_ID = re.compile(r"^[a-z0-9][a-z0-9_.-]*$")
_SHA1 = re.compile(r"^[0-9a-f]{40}$")
_SHA256 = re.compile(r"^[0-9a-f]{64}$")


class ManifestError(ValueError):
    pass


@dataclass(frozen=True)
class Archive:
    id: str
    url: str
    sha256: str
    licence: str
    source: str = ""
    notes: str = ""


@dataclass(frozen=True)
class Board:
    id: str
    tier: int
    status: str
    title: str
    requested: str = ""
    kind: str = "kicad"
    source: str = ""
    commit: str = ""
    ref: str = ""
    archive: str = ""
    base: str = ""
    pcb: str = ""
    dsn: str = ""
    files: tuple[str, ...] = ()
    licence: str = ""
    licence_ok: bool = True
    redistributable: bool = False
    layers: int | None = None
    reason: str = ""
    notes: str = ""
    candidates: tuple[str, ...] = ()
    router_args: tuple[str, ...] = ()
    router_args_dsn: tuple[str, ...] = ()
    router_args_kicad: tuple[str, ...] = ()
    lenient: bool = False
    extra: dict = field(default_factory=dict, compare=False)

    @property
    def fetchable(self) -> bool:
        return self.status in FETCHABLE

    def repo_path(self, rel: str) -> str:
        return f"{self.base.strip('/')}/{rel}" if self.base else rel

    def file_url(self, rel: str) -> str:
        """Download URL of one file at the pinned commit (git hosts only)."""
        path = quote(self.repo_path(rel), safe="/")
        m = re.match(r"^https://github\.com/([^/]+)/([^/]+?)(?:\.git)?/?$", self.source)
        if m:
            return f"https://raw.githubusercontent.com/{m.group(1)}/{m.group(2)}/{self.commit}/{path}"
        m = re.match(r"^https://gitlab\.com/(.+?)(?:\.git)?/?$", self.source)
        if m:
            return f"https://gitlab.com/{m.group(1)}/-/raw/{self.commit}/{path}"
        raise ManifestError(f"{self.id}: cannot build a file URL for source {self.source!r}")


@dataclass(frozen=True)
class Manifest:
    boards: tuple[Board, ...]
    archives: dict[str, Archive]

    def board(self, board_id: str) -> Board:
        for b in self.boards:
            if b.id == board_id:
                return b
        raise KeyError(board_id)

    def select(self, tiers: set[int] | None = None, ids: set[str] | None = None) -> list[Board]:
        out = []
        for b in self.boards:
            if tiers and b.tier not in tiers:
                continue
            if ids and not any(b.id == i or i in b.id for i in ids):
                continue
            out.append(b)
        return out


_BOARD_FIELDS = {f for f in Board.__dataclass_fields__ if f != "extra"}
_ARCHIVE_FIELDS = set(Archive.__dataclass_fields__)


def _safe_rel(board_id: str, what: str, rel: str) -> None:
    parts = Path(rel.replace("\\", "/")).parts
    if not rel or rel.startswith(("/", "\\")) or ".." in parts or ":" in rel:
        raise ManifestError(f"{board_id}: {what} {rel!r} must be a relative path without `..`")


def parse(data: dict) -> Manifest:
    if data.get("schema_version") != 1:
        raise ManifestError("corpus manifest: schema_version must be 1")
    archives: dict[str, Archive] = {}
    for raw in data.get("archive", []):
        unknown = set(raw) - _ARCHIVE_FIELDS
        if unknown:
            raise ManifestError(f"archive {raw.get('id')}: unknown fields {sorted(unknown)}")
        try:
            a = Archive(**raw)
        except TypeError as e:
            raise ManifestError(f"archive {raw.get('id')}: {e}") from None
        if not _ID.match(a.id):
            raise ManifestError(f"archive id {a.id!r} must match {_ID.pattern}")
        if not a.url.startswith("https://"):
            raise ManifestError(f"archive {a.id}: url must be https")
        if not _SHA256.match(a.sha256):
            raise ManifestError(f"archive {a.id}: sha256 must be 64 hex digits")
        if a.id in archives:
            raise ManifestError(f"duplicate archive id {a.id}")
        archives[a.id] = a
    boards: list[Board] = []
    seen: set[str] = set()
    for raw in data.get("board", []):
        bid = raw.get("id", "?")
        unknown = set(raw) - _BOARD_FIELDS
        if unknown:
            raise ManifestError(f"{bid}: unknown fields {sorted(unknown)}")
        raw = dict(raw)
        for key in ("files", "candidates", "router_args", "router_args_dsn", "router_args_kicad"):
            if key in raw:
                raw[key] = tuple(raw[key])
        try:
            b = Board(**raw)
        except TypeError as e:
            raise ManifestError(f"{bid}: {e}") from None
        if not _ID.match(b.id):
            raise ManifestError(f"board id {b.id!r} must match {_ID.pattern}")
        if b.id in seen:
            raise ManifestError(f"duplicate board id {b.id}")
        seen.add(b.id)
        if b.status not in STATUSES:
            raise ManifestError(f"{b.id}: status must be one of {STATUSES}")
        if b.tier not in (1, 2, 3):
            raise ManifestError(f"{b.id}: tier must be 1, 2 or 3")
        if b.kind not in KINDS:
            raise ManifestError(f"{b.id}: kind must be one of {KINDS}")
        if b.fetchable:
            if not b.licence:
                raise ManifestError(f"{b.id}: a fetchable board needs a licence")
            if b.archive:
                if b.archive not in archives:
                    raise ManifestError(f"{b.id}: unknown archive {b.archive!r}")
            else:
                if not b.source.startswith("https://"):
                    raise ManifestError(f"{b.id}: source must be an https URL")
                if not _SHA1.match(b.commit):
                    raise ManifestError(f"{b.id}: commit must be a full 40-digit hash (pin, not a branch)")
                b.file_url("x")
            if b.kind == "kicad" and not b.pcb.endswith(".kicad_pcb"):
                raise ManifestError(f"{b.id}: pcb must name a .kicad_pcb file")
            if b.kind == "dsn-only" and not b.dsn.endswith(".dsn"):
                raise ManifestError(f"{b.id}: a dsn-only board needs dsn = \"….dsn\"")
            files = set(b.files)
            for what, rel in (("pcb", b.pcb), ("dsn", b.dsn)):
                if rel and rel not in files:
                    raise ManifestError(f"{b.id}: {what} {rel!r} is not listed in files")
            for rel in b.files:
                _safe_rel(b.id, "file", rel)
            if b.base:
                _safe_rel(b.id, "base", b.base)
        elif not b.reason:
            raise ManifestError(f"{b.id}: an {b.status} entry needs a reason")
        boards.append(b)
    return Manifest(boards=tuple(boards), archives=archives)


def load(path: str | Path) -> Manifest:
    with open(path, "rb") as f:
        try:
            data = tomllib.load(f)
        except tomllib.TOMLDecodeError as e:
            raise ManifestError(f"{path}: {e}") from None
    return parse(data)
