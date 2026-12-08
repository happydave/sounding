#!/usr/bin/env python3
"""Per-binary passed/failed/ignored counts from a `cargo test` log, binary hashes stripped.

Usage: dev/test_counts.py <cargo-test.log>   (diff two outputs to compare runs binary by binary)
"""
import re
import sys

cur = None
rows = []
for line in open(sys.argv[1], encoding="utf-8", errors="replace"):
    m = re.match(r"\s+(Running|Doc-tests) (.*)", line)
    if m:
        cur = re.sub(r"-[0-9a-f]{16}\)", ")", m.group(2).strip())
        continue
    m = re.match(r"test result: (\w+)\. (\d+) passed; (\d+) failed; (\d+) ignored", line)
    if m:
        rows.append((cur, int(m.group(2)), int(m.group(3)), int(m.group(4))))
for r in rows:
    print(f"{r[0]}: passed={r[1]} failed={r[2]} ignored={r[3]}")
print(f"binaries={len(rows)} passed={sum(r[1] for r in rows)} failed={sum(r[2] for r in rows)} "
      f"ignored={sum(r[3] for r in rows)}")
