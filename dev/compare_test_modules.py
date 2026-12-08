#!/usr/bin/env python3
"""Check moved test-module files against their original inline bodies at a git revision.

Usage: dev/compare_test_modules.py <rev> <crates/c/src/<stem>/<name>.rs>...   (run from the repo root)

For each moved file: (1) its whitespace-free text equals the original body's after the include-path
re-root (a trailing comma before a closing bracket is dropped too: rustfmt removes it on a join), so
the tokens are unchanged; (2) every line that is neither the original minus four leading spaces nor
the original itself (a string-literal interior) is printed, split into rustfmt re-wraps and other
hunks, for reading. For each parent `<stem>.rs`: every line `git diff <rev>` adds must be a
`mod <name>;` declaration. Exit status 1 when a file is not token-equal or a parent adds anything else.
"""
import difflib
import os
import re
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from extract_test_modules import DECL, reroot  # noqa: E402

WS = re.compile(r"\s+")
TRAILING = re.compile(r",([)\]}])")
MOD_DECL = re.compile(r"^(pub\(crate\) |pub )?mod [A-Za-z_][A-Za-z0-9_]*;$")


def norm(text):
    return TRAILING.sub(r"\1", WS.sub("", text))


def original_body(rev, parent, name):
    orig = subprocess.run(["git", "show", f"{rev}:{parent}"], capture_output=True, text=True, check=True).stdout.split("\n")
    for i, line in enumerate(orig):
        if line != "#[cfg(test)]" or i + 1 >= len(orig):
            continue
        m = DECL.match(orig[i + 1])
        if m and m.group(2) == name:
            close = next(j for j in range(i + 2, len(orig)) if orig[j] == "}")
            return [reroot(x) for x in orig[i + 2 : close]]
    raise SystemExit(f"{parent}@{rev}: no inline module {name}")


def main(rev, moved):
    files = equal = interior = reflow_total = other_total = 0
    parents = {}
    for path in moved:
        name = os.path.splitext(os.path.basename(path))[0]
        parent = os.path.dirname(path) + ".rs"
        parents.setdefault(parent, []).append(name)
        body = original_body(rev, parent, name)
        new = open(path, encoding="utf-8").read().split("\n")
        files += 1
        eq = norm("\n".join(body)) == norm("\n".join(new))
        equal += eq
        expect = [x[4:] if x.startswith("    ") else x for x in body]
        while expect and not expect[0].strip():
            expect.pop(0)
        hunks = []
        for tag, a0, a1, b0, b1 in difflib.SequenceMatcher(None, expect, new, autojunk=False).get_opcodes():
            if tag != "equal":
                hunks.append((tag, expect[a0:a1], new[b0:b1], b0 + 1))
        hunks = [h for h in hunks if not (h[1] == [] and h[2] == [""])]
        orig_lines = set(body)
        kept = [h for h in hunks if h[2] and all(x in orig_lines for x in h[2]) and len(h[1]) == len(h[2])]
        hunks = [h for h in hunks if h not in kept]
        reflow = [h for h in hunks if norm("\n".join(h[1])) == norm("\n".join(h[2]))]
        other = [h for h in hunks if h not in reflow]
        interior += sum(len(h[2]) for h in kept)
        reflow_total += len(reflow)
        other_total += len(other)
        print(f"{path}: normalized-equal={eq} string-interior-lines={sum(len(h[2]) for h in kept)} "
              f"reflow-hunks={len(reflow)} other-hunks={len(other)}")
        for label, group in (("reflow", reflow), ("other", other)):
            for tag, a, b, at in group:
                print(f"  {label} {tag} at new line {at}: {len(a)} line(s) -> {len(b)} line(s)")
                for x in a:
                    print(f"    - {x}")
                for x in b:
                    print(f"    + {x}")
    added = decls = 0
    for parent, names in sorted(parents.items()):
        diff = subprocess.run(["git", "diff", "-U0", rev, "--", parent], capture_output=True, text=True, check=True).stdout
        lines = [x[1:] for x in diff.splitlines() if x.startswith("+") and not x.startswith("+++")]
        bad = [x for x in lines if not MOD_DECL.match(x)]
        added += len(lines)
        decls += len(lines) - len(bad)
        for x in bad:
            print(f"  {parent}: added line is not a mod declaration: {x}")
    print(f"files={files} normalized-equal={equal} string-interior-lines={interior} "
          f"reflow-hunks={reflow_total} other-hunks={other_total} "
          f"parents={len(parents)} parent-added={added} declarations={decls} other={added - decls}")
    return 0 if equal == files and added == decls else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1], sys.argv[2:]))
