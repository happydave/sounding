#!/usr/bin/env python3
"""Move a file's top-level inline #[cfg(test)] modules into sibling submodule files.

Usage: dev/extract_test_modules.py [--min-lines N] <file.rs>...   then `cargo fmt --all`, then
       dev/extract_test_modules.py --strip-leading <moved.rs>...  before `cargo fmt --all --check`
       dev/extract_test_modules.py --check N   (from the repo root) lists every module of N+ lines
       left inline in crates/*/src, and exits 1 when one is outside a crate root

A module is a column-0 `#[cfg(test)]` line directly followed by `[pub(crate) |pub ]mod <name> {`,
closed by the first column-0 `}` after it; test-only items above it stay where they are. Its body is
moved verbatim to `<stem>/<name>.rs` and replaced by `#[cfg(test)]` + `<vis>mod <name>;`; leading
blank lines are dropped and relative include_str!/include_bytes! paths gain one `../`, since they
resolve against the file that holds the macro. `cargo fmt --all` does the dedent: a regex dedent
would rewrite the interior of multi-line string literals. `cargo fmt --all` writes a blank first line
into each moved file that `--check` rejects, hence `--strip-leading`.

A crate root (`lib.rs`, `main.rs`, `src/bin/*.rs`) is refused: there `mod <name>;` resolves to a
file beside the root, not under `<stem>/`.
"""
import glob
import os
import re
import sys

DECL = re.compile(r"^(pub\(crate\) |pub )?mod ([A-Za-z_][A-Za-z0-9_]*) \{$")
INCLUDE = re.compile(r'\b(include_str|include_bytes)!\("([^"/][^"]*)"\)')


def blocks(lines):
    """(attr, decl, close, vis, name) for each top-level test module; lines keep their newlines."""
    found = []
    for i, line in enumerate(lines):
        if line.rstrip("\n") != "#[cfg(test)]" or i + 1 >= len(lines):
            continue
        m = DECL.match(lines[i + 1].rstrip("\n"))
        if not m:
            continue
        close = next((j for j in range(i + 2, len(lines)) if lines[j].rstrip("\n") == "}"), None)
        if close is None:
            raise SystemExit(f"no column-0 closing brace for {m.group(2)}")
        found.append((i, i + 1, close, m.group(1) or "", m.group(2)))
    return found


def reroot(line):
    return INCLUDE.sub(lambda m: f'{m.group(1)}!("../{m.group(2)}")', line)


def is_crate_root(path):
    parts = os.path.normpath(path).split(os.sep)
    return parts[-1] in ("lib.rs", "main.rs") or (len(parts) >= 2 and parts[-2] == "bin")


def extract(path, min_lines):
    with open(path, encoding="utf-8") as fh:
        lines = fh.readlines()
    found = [b for b in blocks(lines) if b[2] - b[0] + 1 >= min_lines]
    if not found:
        print(f"  {path}: no top-level cfg(test) module of {min_lines}+ lines, skipped")
        return 0
    if is_crate_root(path):
        raise SystemExit(f"{path} is a crate root; mod <name>; would not resolve under <stem>/")
    stem = os.path.splitext(os.path.basename(path))[0]
    subdir = os.path.join(os.path.dirname(path), stem)
    os.makedirs(subdir, exist_ok=True)
    for attr, decl, close, vis, name in reversed(found):
        body = lines[decl + 1 : close]
        while body and not body[0].strip():
            body.pop(0)
        rerooted = [reroot(line) for line in body]
        changed = sum(a != b for a, b in zip(body, rerooted))
        target = os.path.join(subdir, f"{name}.rs")
        if os.path.exists(target):
            raise SystemExit(f"{target} already exists")
        with open(target, "w", encoding="utf-8") as fh:
            fh.writelines(rerooted)
        lines[attr : close + 1] = [f"#[cfg(test)]\n{vis}mod {name};\n"]
        print(f"  {path}: {name} -> {target} ({len(body)} lines, {changed} include paths rerooted)")
    with open(path, "w", encoding="utf-8") as fh:
        fh.writelines(lines)
    return len(found)


def strip_leading(path):
    with open(path, encoding="utf-8") as fh:
        text = fh.read()
    stripped = text.lstrip("\n")
    if stripped != text:
        with open(path, "w", encoding="utf-8") as fh:
            fh.write(stripped)
    print(f"  {path}: {len(text) - len(stripped)} leading newline(s) removed")


def check(min_lines):
    """1 when a module of min_lines+ lines is inline outside a crate root; each such module printed."""
    paths = sorted(glob.glob("crates/*/src/**/*.rs", recursive=True))
    if not paths:
        raise SystemExit("no crates/*/src/**/*.rs here; run from the repo root")
    inline = 0
    for path in paths:
        with open(path, encoding="utf-8") as fh:
            lines = fh.readlines()
        for attr, _, close, _, name in blocks(lines):
            size = close - attr + 1
            if size < min_lines:
                continue
            if is_crate_root(path):
                print(f"  {path}: {name} ({size} lines) stays inline in a crate root")
            else:
                inline += 1
                print(f"  {path}: {name} ({size} lines) is inline; move it with --min-lines {min_lines}")
    print(f"files={len(paths)} inline-outside-crate-roots={inline} (modules of {min_lines}+ lines)")
    return 1 if inline else 0


if __name__ == "__main__":
    args = sys.argv[1:]
    if args[:1] == ["--strip-leading"]:
        for a in args[1:]:
            strip_leading(a)
        sys.exit(0)
    if args[:1] == ["--check"]:
        sys.exit(check(int(args[1])))
    min_lines = 0
    if args[:1] == ["--min-lines"]:
        min_lines, args = int(args[1]), args[2:]
    total = sum(extract(a, min_lines) for a in args)
    print(f"{total} module(s) moved")
