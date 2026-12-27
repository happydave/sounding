#!/usr/bin/env python3
"""Check the assets taken from the asset catalogue against their lockfile (docs/assets.md).

Usage: dev/check_assets.py [<repository root>]

Each file the lockfile names must be under crates/app/assets/models/<asset>/ with its size and hash,
and nothing else may be there but ATTRIBUTION.md, nor any link. Exits 0 when so, and 1 with a line for each fault.
"""
import hashlib
import json
import sys
from collections import Counter
from pathlib import Path

INTENT = "dev/assets/intent.json"
LOCK = "dev/assets/assets.lock.json"
ASSETS = "crates/app/assets/models"
# This repository is public, so its files are given away on their own. The lockfile does not say which
# lane it was resolved for.
LANE = "standalone_redistributable"
OURS = {"ATTRIBUTION.md"}


def one_name(name):
    """Whether `name` is a single file or folder name, so that a path made with it stays inside."""
    return isinstance(name, str) and name not in ("", ".", "..") and not set(name) & set("/\\")


def check(root):
    """The faults found, and the number of files compared."""
    root = Path(root)
    try:
        intent = json.loads((root / INTENT).read_text(encoding="utf-8"))
        lock = json.loads((root / LOCK).read_text(encoding="utf-8"))
        lane = intent.get("lane")
        wanted = [e["id"] for e in intent["entries"]]
        locked = [(a["id"], [(r["format"], r["content_hash"], r["bytes"]) for r in a["representations"]])
                  for a in lock["resolved"]]
    except (OSError, ValueError, KeyError, TypeError, AttributeError) as e:
        return [f"cannot read {INTENT} and {LOCK}: {type(e).__name__}: {e}"], 0

    faults, compared = [], 0
    if lane != LANE:
        faults.append(f"{INTENT}: the lane is {lane!r}, and must be {LANE!r}")
    if not locked:
        faults.append(f"{LOCK}: names no asset")
    names = [*wanted, *(a for a, _ in locked), *(f[0] for _, files in locked for f in files)]
    bad = dict.fromkeys(repr(n) for n in names if not one_name(n))
    if bad:
        return faults + [f"{n} is not a plain name" for n in bad], 0

    assets = Counter(a for a, _ in locked)
    faults += [f"{i}: in the intent and not in the lockfile" for i in sorted(set(wanted) - set(assets))]
    faults += [f"{i}: in the lockfile and not in the intent" for i in sorted(set(assets) - set(wanted))]
    faults += [f"{i}: in the lockfile more than once" for i, n in sorted(assets.items()) if n > 1]
    for asset, files in locked:
        folder = root / ASSETS / asset
        if folder.is_symlink():
            faults.append(f"{asset}: is a link")
        if not files:
            faults.append(f"{asset}: the lockfile names no file")
        formats = Counter(name for name, _, _ in files)
        faults += [f"{asset}/{f}: in the lockfile more than once" for f, n in sorted(formats.items()) if n > 1]
        there = {p.name: p.is_symlink() for p in folder.iterdir()} if folder.is_dir() else {}
        faults += [f"{asset}/{n}: not in the lockfile" for n in sorted(set(there) - set(formats) - OURS)]
        faults += [f"{asset}/{n}: is a link" for n in sorted(there) if there[n]]
        for name, digest, size in sorted(files):
            try:
                data = (folder / name).read_bytes()
            except FileNotFoundError:
                faults.append(f"{asset}/{name}: missing")
                continue
            except OSError as e:
                faults.append(f"{asset}/{name}: cannot be read: {e.strerror}")
                continue
            compared += 1
            if len(data) != size:
                faults.append(f"{asset}/{name}: {len(data)} bytes, the lockfile says {size}")
            elif "sha256:" + hashlib.sha256(data).hexdigest() != digest:
                faults.append(f"{asset}/{name}: its hash is not the lockfile's")
    return faults, compared


def main(argv):
    root = argv[1] if len(argv) > 1 else Path(__file__).resolve().parent.parent
    faults, compared = check(root)
    for f in faults:
        print(f)
    print(f"{compared} files compared, {len(faults)} faults")
    return 1 if faults else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
