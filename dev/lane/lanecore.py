"""Pure parts of Sounding's visual-test lane (WI 2991): poses, plans, tree identity, smoke judging,
classification, the goldens manifest, and the predicates every destructive or golden-changing step
calls. Nothing here starts a process, touches the network or writes outside a path it is given.
"""
import hashlib
import json
import os
import re

GOLDENS_REL = "dev/lane/goldens.json"
POSES_REL = "dev/lane/poses.json"
MAIN_SHOT = "main"
ADAPTER = "NVIDIA GeForce RTX 5090"
STATUSES = ("pass", "moved", "rebaseline", "new", "unstable", "allowance", "smoke-fail")
FAILING = ("moved", "rebaseline", "new", "unstable", "smoke-fail")
ANSI = re.compile(r"\x1b\[[0-9;]*m")


def read_text(path):
    with open(path, errors="replace") as f:
        return f.read()


# ---- configuration -------------------------------------------------------------------------------

def parse_config(text):
    """The lane's configuration, {"host": str, "guard": [str, ...]}. Raises ValueError. A guard is
    never optional: an absent one would let a run start on a host that is in use."""
    try:
        doc = json.loads(text)
    except json.JSONDecodeError as e:
        raise ValueError(f"not JSON: {e}") from e
    if not isinstance(doc, dict):
        raise ValueError("not a JSON object")
    host, guard = doc.get("host"), doc.get("guard")
    if not isinstance(host, str) or not host.strip():
        raise ValueError("`host` must be a non-empty string")
    if not isinstance(guard, list) or not guard or not all(isinstance(a, str) and a.strip() for a in guard):
        raise ValueError("`guard` must be a non-empty list of non-empty strings")
    return {"host": host, "guard": guard}


def guard_argv(config, wi):
    """The guard's argument list for one run. Raises ValueError for a blank work item, which a claim tool
    can read as "any claim"."""
    if not str(wi).strip():
        raise ValueError("--wi is blank")
    return [a.replace("{host}", config["host"]).replace("{wi}", str(wi)) for a in config["guard"]]


# ---- poses and plans -----------------------------------------------------------------------------


def load_poses(text):
    """The pose file as a dict, each pose filled with the file's defaults. Raises ValueError."""
    doc = json.loads(text)
    defaults = doc.get("defaults", {})
    poses = []
    seen = set()
    for raw in doc["poses"]:
        pose = dict(defaults)
        pose.update(raw)
        pid = pose["id"]
        if pid in seen:
            raise ValueError(f"pose {pid!r} is listed twice")
        seen.add(pid)
        if pose.get("disabled") and not str(pose["disabled"].get("wi", "")).strip():
            raise ValueError(f"pose {pid!r}: a disabled pose names the work item that re-enables it")
        if bool(pose.get("golden")) == bool(pose.get("allowance")):
            raise ValueError(f"pose {pid!r} needs exactly one of golden or allowance")
        if pose.get("allowance") and not str(pose["allowance"].get("wi", "")).strip():
            raise ValueError(f"pose {pid!r}: an allowance names the work item that removes it")
        poses.append(pose)
    return {"poses": poses, "error_allowlist": doc.get("error_allowlist", [])}


def capture_plan(pose, out_dir, extra_frames=()):
    """The capture plan (`SOUNDING_CAPTURE`) for one launch of a pose."""
    shots = [{"frame": int(pose["shot_frame"]), "name": MAIN_SHOT}]
    for f in extra_frames:
        if int(f) != int(pose["shot_frame"]):
            shots.append({"frame": int(f), "name": f"f{int(f)}"})
    return {
        "size": list(pose["size"]),
        "out_dir": out_dir,
        "actions": [{"frame": int(a["frame"]), "debug": a["debug"]} for a in pose.get("actions", [])],
        "shots": shots,
        "ready_window": int(pose["ready_window"]),
    }


def launch_deadline_s(plan):
    """Seconds a launch may run: three times its frames at 60 Hz, plus a minute."""
    return max(s["frame"] for s in plan["shots"]) / 60.0 * 3 + 60


# ---- tree identity -------------------------------------------------------------------------------

def file_digest(path):
    if os.path.islink(path):
        return "link:" + hashlib.sha256(os.readlink(path).encode()).hexdigest()
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def code_tree_hash(pairs):
    """The code tree hash: SHA-256 over sorted (path, digest) pairs, `goldens.json` excluded, so
    approving goldens does not change the tree's identity."""
    h = hashlib.sha256()
    for path, digest in sorted(p for p in pairs if p[0] != GOLDENS_REL):
        h.update(path.encode() + b"\0" + digest.encode() + b"\n")
    return h.hexdigest()


def walk_files(root):
    """Relative paths of every file and symlink under root, `__pycache__` skipped."""
    out = []
    for d, dirs, files in os.walk(root, followlinks=False):
        dirs[:] = [x for x in dirs if x != "__pycache__"]
        for name in dirs + files:
            full = os.path.join(d, name)
            if name in files or os.path.islink(full):
                out.append(os.path.relpath(full, root))
    return sorted(set(out))


def tree_pairs(root, rels):
    return [(r, file_digest(os.path.join(root, r))) for r in rels]


# ---- predicates ----------------------------------------------------------------------------------

def _inside(path, root):
    return os.path.commonpath([path, root]) == root and path != root


def prune_targets(root, expected_root, keep, existing):
    """Files under the lane tree to delete so it holds only `keep`. Refuses (ValueError) unless
    `root` resolves to `expected_root`, `keep` is non-empty, and each candidate lies inside root."""
    if not root or not expected_root:
        raise ValueError("no tree root given")
    real = os.path.realpath(root)
    if real != os.path.realpath(expected_root):
        raise ValueError(f"{root} is not the lane tree {expected_root}")
    if real in ("/", os.path.realpath(os.path.expanduser("~"))):
        raise ValueError(f"refusing to prune {real}")
    keep = set(keep)
    if not keep:
        raise ValueError("the keep list is empty")
    out = []
    for rel in existing:
        if rel in keep:
            continue
        if os.path.isabs(rel) or ".." in rel.split(os.sep):
            raise ValueError(f"candidate {rel!r} is not a plain relative path")
        full = os.path.join(real, rel)
        parent = os.path.realpath(os.path.dirname(full))
        if not (parent == real or _inside(parent, real)):
            raise ValueError(f"candidate {rel!r} lies outside {real}")
        out.append(full)
    return out


def may_remove_run(run_dir, runs_root, verified, present):
    """Whether a fetched run directory may be removed: it is directly under the runs root and
    every file in it was verified on the developer's machine by hash (`verified` and `present` map path to digest)."""
    if not run_dir or not runs_root:
        return False, "no path given"
    real = os.path.realpath(run_dir)
    root = os.path.realpath(runs_root)
    if os.path.dirname(real) != root or real == root:
        return False, f"{run_dir} is not directly under {runs_root}"
    if not present:
        return False, "the run directory lists no files"
    if verified != present:
        missing = sorted(set(present) - set(verified))
        differ = sorted(k for k in present if k in verified and verified[k] != present[k])
        return False, f"unverified files: {missing[:5]} differing: {differ[:5]}"
    return True, ""


def approval_refusals(pose_id, compare, poses_by_id, run_code_hash, current_code_hash):
    """Why a pose of a run may not be approved; empty when it may."""
    out = []
    entry = compare["poses"].get(pose_id)
    if entry is None:
        return [f"{pose_id}: not in this run"]
    pose = poses_by_id.get(pose_id)
    if pose is None:
        out.append(f"{pose_id}: not in poses.json")
    elif pose.get("allowance"):
        out.append(f"{pose_id}: under an allowance (WI {pose['allowance']['wi']})")
    if entry["status"] == "smoke-fail":
        out.append(f"{pose_id}: smoke failed: {', '.join(entry.get('failures', []))}")
    if entry.get("repeats", 0) < 2:
        out.append(f"{pose_id}: {entry.get('repeats', 0)} repeat(s); approval needs 2 or more")
    if entry["status"] == "unstable" or len(set(entry.get("hashes", []))) > 1:
        out.append(f"{pose_id}: its repeats differ")
    if run_code_hash != current_code_hash:
        out.append(f"{pose_id}: the run's code tree {run_code_hash[:12]} is not the working tree's "
                   f"{current_code_hash[:12]}")
    return out


# ---- smoke ---------------------------------------------------------------------------------------

def scan_log(text, allowlist):
    """Counts and lines a launch log is judged on."""
    lines = [ANSI.sub("", l) for l in text.splitlines()]
    errors = [l for l in lines if " ERROR " in l]
    allowed = [l for l in errors if any(re.search(a["pattern"], l) for a in allowlist)]
    m = re.search(r'AdapterInfo \{ name: "([^"]+)".*?driver_info: "([^"]*)"', text)
    return {
        "path_not_found": [l for l in lines if "Path not found" in l],
        "panicked": [l for l in lines if "panicked" in l],
        "errors": [l for l in errors if l not in allowed],
        "allowed_errors": len(allowed),
        "adapter": m.group(1) if m else None,
        "driver_info": m.group(2) if m else None,
    }


def judge(pose, exit_code, bus_owner, launched_pid, log, sidecar, flat, require_adapter):
    """Smoke failures of one launch, each a short reason; empty means it passed."""
    out = []
    if exit_code != 0:
        out.append(f"exit {exit_code}")
    if bus_owner != launched_pid:
        out.append(f"bus not ours (listener {bus_owner}, launched {launched_pid})")
    if log["path_not_found"]:
        out.append(f"{len(log['path_not_found'])} 'Path not found'")
    if log["panicked"]:
        out.append("panicked")
    if log["errors"]:
        out.append(f"{len(log['errors'])} ERROR line(s)")
    if require_adapter and log["adapter"] != ADAPTER:
        out.append(f"adapter {log['adapter']!r}")
    if sidecar is None:
        out.append("no sidecar")
        return out
    if not sidecar.get("ready"):
        out.append("not ready: " + ", ".join(
            f"{p['source']}@{p['last_pending_frame']}" for p in sidecar.get("not_ready") or []))
    if sidecar.get("errors"):
        out.append(f"{len(sidecar['errors'])} load error(s)")
    want = pose.get("expect", {}).get("atmosphere")
    if want is not None:
        got = (sidecar.get("sky") or {}).get("optics", {}).get("atmosphere")
        if got != want:
            out.append(f"atmosphere {got} (expected {want})")
    span = pose.get("expect", {}).get("atmosphere_altitude_m")
    if span is not None:
        got = (sidecar.get("sky") or {}).get("optics", {}).get("altitude_m")
        if not isinstance(got, (int, float)) or not span[0] <= got <= span[1]:
            out.append(f"atmosphere altitude {got} m (expected {span[0]} to {span[1]})")
    if pose.get("expect", {}).get("content", True) and flat:
        out.append("flat frame")
    return out


# ---- classification ------------------------------------------------------------------------------

def hw_key(m):
    return (m.get("host"), m.get("gpu"), m.get("driver"))


def classify(pose, launches, golden, run_hw):
    """A pose's status from its launches (each with `failures` and the main shot's `hash`), its
    golden entry (or None) and the run's hardware manifest."""
    failures = [f for l in launches for f in l["failures"]]
    hashes = [l.get("hash") for l in launches]
    base = {"repeats": len(launches), "hashes": hashes, "failures": failures}
    if not launches:
        return dict(base, status="smoke-fail", failures=["no launch"])
    if failures:
        return dict(base, status="smoke-fail")
    if pose.get("allowance"):
        return dict(base, status="allowance")
    if len(set(hashes)) > 1:
        return dict(base, status="unstable")
    if golden is None:
        return dict(base, status="new")
    if hw_key(golden) != hw_key(run_hw):
        return dict(base, status="rebaseline")
    return dict(base, status="pass" if hashes[0] == golden["pixel_sha256"] else "moved")


def run_passes(compare):
    """A run passes when every pose passed or is under an allowance, and at least one compared."""
    statuses = [p["status"] for p in compare["poses"].values()]
    return bool(statuses) and "pass" in statuses and all(s in ("pass", "allowance") for s in statuses)


# ---- comparison against an earlier run -----------------------------------------------------------

def reference_problem(ref_entry):
    """Why an earlier run's entry holds no single stable frame for its pose, or None when it does."""
    if ref_entry is None:
        return "absent"
    if ref_entry["status"] == "smoke-fail":
        return "smoke-fail"
    hashes = ref_entry.get("hashes") or []
    if not hashes or any(h is None for h in hashes):
        return "no frame"
    if len(set(hashes)) > 1:
        return "unstable"
    return None


def classify_against(entry, ref_entry, same_hardware):
    """One pose's status against an earlier run, from this run's `compare.json` entry, the earlier
    run's entry (or None) and whether both runs had the same host, GPU and driver."""
    hashes = entry.get("hashes") or []
    ref_hashes = (ref_entry or {}).get("hashes") or []
    base = {"hashes": hashes, "reference_hashes": ref_hashes, "reference": "ok"}
    if entry["status"] == "smoke-fail":
        return dict(base, status="smoke-fail")
    if entry["status"] == "allowance":
        return dict(base, status="allowance")
    if len(set(hashes)) > 1:
        return dict(base, status="unstable")
    problem = reference_problem(ref_entry)
    if problem:
        return dict(base, status="new", reference=problem)
    if not same_hardware:
        return dict(base, status="rebaseline")
    return dict(base, status="unchanged" if hashes[0] == ref_hashes[0] else "moved")


def against_passes(result):
    """Nothing moved against the earlier run: every pose unchanged or under an allowance, at least
    one unchanged."""
    statuses = [p["status"] for p in result["poses"].values()]
    return "unchanged" in statuses and all(s in ("unchanged", "allowance") for s in statuses)


# ---- goldens -------------------------------------------------------------------------------------

def load_goldens(text):
    doc = json.loads(text) if text.strip() else {}
    doc.setdefault("version", 1)
    doc.setdefault("goldens", {})
    return doc


def dump_goldens(doc):
    """Canonical form: sorted keys, two-space indent, trailing newline."""
    return json.dumps(doc, sort_keys=True, indent=2) + "\n"


def golden_entry(manifest, launch):
    """A golden's manifest from the run's manifest and the approved launch's main shot."""
    hw = manifest["hardware"]
    return {
        "pixel_sha256": launch["hash"],
        "png_sha256": launch["png_sha256"],
        "size": launch["size"],
        "host": hw["host"],
        "gpu": hw["gpu"],
        "driver": hw["driver"],
        "vbios": hw["vbios"],
        "kernel": hw["kernel"],
        "commit": manifest["commit"],
        "tree_dirty": manifest["dirty"],
        "code_tree_sha256": manifest["code_tree_sha256"],
        "bevy": manifest["bevy"],
        "resolution": "x".join(str(v) for v in launch["size"]),
        "run_id": manifest["run_id"],
    }


def bevy_version(lock_text):
    m = re.search(r'\[\[package\]\]\nname = "bevy"\nversion = "([^"]+)"', lock_text)
    return m.group(1) if m else None
