#!/usr/bin/env python3
"""Check the assets taken from the asset catalogue against their lockfile (docs/assets.md).

Usage: dev/check_assets.py [<repository root>]

Each file the lockfile names must be under crates/app/assets/models/<asset>/ with its size and hash,
and nothing else may be there but ATTRIBUTION.md. Exits 0 when so, and 1 with a line for each fault.
"""
import hashlib
import json
import sys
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
        wanted = {e["id"] for e in intent["entries"]}
        locked = {a["id"]: {r["format"]: (r["content_hash"], r["bytes"]) for r in a["representations"]}
                  for a in lock["resolved"]}
    except (OSError, ValueError, KeyError, TypeError, AttributeError) as e:
        return [f"cannot read {INTENT} and {LOCK}: {type(e).__name__}: {e}"], 0

    faults, compared = [], 0
    if lane != LANE:
        faults.append(f"{INTENT}: the lane is {lane!r}, and must be {LANE!r}")
    if not locked:
        faults.append(f"{LOCK}: names no asset")
    faults += [f"{i}: in the intent and not in the lockfile" for i in sorted(wanted - set(locked))]
    faults += [f"{i}: in the lockfile and not in the intent" for i in sorted(set(locked) - wanted)]
    for asset, files in sorted(locked.items()):
        bad = [n for n in (asset, *files) if not one_name(n)]
        if bad:
            faults += [f"{asset}: {n!r} is not a plain name" for n in bad]
            continue
        folder = root / ASSETS / asset
        there = {p.name for p in folder.iterdir()} if folder.is_dir() else set()
        faults += [f"{asset}/{n}: not in the lockfile" for n in sorted(there - set(files) - OURS)]
        for name, (digest, size) in sorted(files.items()):
            if not (folder / name).is_file():
                faults.append(f"{asset}/{name}: missing")
                continue
            compared += 1
            data = (folder / name).read_bytes()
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
