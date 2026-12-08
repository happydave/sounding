#!/usr/bin/env python3
"""Compare two `cargo test --workspace -- --list` logs per binary; exit 1 on any missing or added name.

Usage: dev/test_list_compare.py <before.log> <after.log>
"""
import re
import sys


def load(path):
    cur, out = None, {}
    for line in open(path, encoding="utf-8", errors="replace"):
        m = re.match(r"\s+(Running|Doc-tests) (.*)", line)
        if m:
            cur = re.sub(r"-[0-9a-f]{16}\)", ")", m.group(2).strip())
            out.setdefault(cur, set())
            continue
        m = re.match(r"(.*): (test|bench)$", line.rstrip("\n"))
        if m and cur:
            out[cur].add(m.group(1))
    return out


a, b = load(sys.argv[1]), load(sys.argv[2])
bad = 0
for k in sorted(set(a) | set(b)):
    miss, add = a.get(k, set()) - b.get(k, set()), b.get(k, set()) - a.get(k, set())
    print(f"{k}: before={len(a.get(k, ()))} after={len(b.get(k, ()))} missing={len(miss)} added={len(add)}")
    for n in sorted(miss):
        print(f"  - {n}")
    for n in sorted(add):
        print(f"  + {n}")
    bad += len(miss) + len(add)
print(f"binaries before={len(a)} after={len(b)} names before={sum(map(len, a.values()))} "
      f"after={sum(map(len, b.values()))} differences={bad}")
sys.exit(1 if bad or set(a) != set(b) else 0)
