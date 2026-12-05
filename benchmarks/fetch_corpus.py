#!/usr/bin/env python3
"""Download, pin and cache the benchmark corpus into ``benchmarks/corpus/``.

The boards are listed in ``corpus.toml`` (source URL, pinned commit, licence, files).
Every file's SHA-256 is recorded in ``corpus.lock.json``; a re-run downloads nothing that
is already cached and intact.

    python benchmarks/fetch_corpus.py --list
    python benchmarks/fetch_corpus.py --tier 2
    python benchmarks/fetch_corpus.py --board olimex-ice40hx1k-evb,dac2020
    python benchmarks/fetch_corpus.py --update-lock      # after editing corpus.toml

Needs only the Python standard library (3.11 or newer). Third-party board files stay in
the git-ignored ``corpus/`` directory and are never committed.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from oxbench import CORPUS_DIR, LOCKFILE, MANIFEST  # noqa: E402
from oxbench import corpus as corpus_mod  # noqa: E402
from oxbench import manifest as manifest_mod  # noqa: E402


def csv_set(values: list[str] | None) -> set[str]:
    return {v.strip() for item in values or [] for v in item.split(",") if v.strip()}


def print_list(boards) -> None:
    print(f"{'id':34} {'tier':4} {'status':10} {'layers':6} {'licence':22} source")
    for b in boards:
        where = b.source or (f"archive:{b.archive}" if b.archive else "")
        pin = f"@{b.commit[:10]}" if b.commit else ""
        layers = str(b.layers) if b.layers else "?"
        print(f"{b.id:34} {b.tier:<4} {b.status:10} {layers:6} {b.licence[:22]:22} {where}{pin}")
        if not b.fetchable:
            print(f"{'':34} -> {b.reason}")
        elif not b.licence_ok:
            print(f"{'':34} -> licence not confirmed; fetched only with --allow-unlicensed")


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--manifest", type=Path, default=MANIFEST)
    p.add_argument("--lock", type=Path, default=LOCKFILE)
    p.add_argument("--corpus-dir", type=Path, default=CORPUS_DIR)
    p.add_argument("--tier", action="append", help="fetch only these tiers (1, 2, 3; comma-separated or repeated)")
    p.add_argument("--board", action="append", help="fetch only boards whose id contains one of these")
    p.add_argument("--list", action="store_true", help="print the manifest and exit")
    p.add_argument("--update-lock", action="store_true", help="record hashes of files that are not pinned yet")
    p.add_argument("--offline", action="store_true", help="only verify the cache; download nothing")
    p.add_argument(
        "--allow-unlicensed",
        action="store_true",
        help="also fetch boards whose licence could not be confirmed (licence_ok = false)",
    )
    a = p.parse_args(argv)
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(line_buffering=True)  # progress lines show up when piped

    try:
        manifest = manifest_mod.load(a.manifest)
    except (manifest_mod.ManifestError, OSError) as e:
        print(f"error: {e}", file=sys.stderr)
        return 2
    tiers = {int(t) for t in csv_set(a.tier)} or None
    boards = manifest.select(tiers, csv_set(a.board) or None)
    if a.list:
        print_list(boards)
        return 0

    lock = corpus_mod.Lock(a.lock)
    failed = skipped = done = 0
    for b in boards:
        if not b.fetchable:
            print(f"skip  {b.id}: {b.status}: {b.reason}")
            skipped += 1
            continue
        if not b.licence_ok and not a.allow_unlicensed:
            print(f"skip  {b.id}: licence not confirmed ({b.licence}); pass --allow-unlicensed to fetch it")
            skipped += 1
            continue
        try:
            stats = corpus_mod.fetch_board(
                b, manifest, a.corpus_dir, lock, update_lock=a.update_lock, offline=a.offline
            )
        except corpus_mod.FetchError as e:
            print(f"FAIL  {b.id}: {e}", file=sys.stderr)
            failed += 1
            continue
        finally:
            lock.save()
        done += 1
        print(f"ok    {b.id}: {stats['downloaded']} downloaded, {stats['cached']} cached")
    print(f"{done} fetched, {skipped} skipped, {failed} failed -> {a.corpus_dir}")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
