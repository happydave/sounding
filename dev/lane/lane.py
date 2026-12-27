#!/usr/bin/env python3
"""Sounding's visual-test lane (WI 2991).

On the developer's machine:
  lane.py run --wi WI [--pose ID ...] [--repeat N] [--jobs N] [--extra-shots F,F] [--no-compare]
              [--against RUN]
      copy the tree to the capture host, build there, capture every pose off-screen on its GPU, judge
      smoke, compare exactly with the goldens, fetch the run to tmp/lane/<run-id>/ and make a sheet
      of what moved. Exit 0 pass, 1 fail, 2 a precondition refused the run. With --against (a run
      id under tmp/lane/ or a path), also classify each pose against that run's frames by hash
      (against-<run>.json, and against-<run>.jpg with crops of each changed region), and exit by
      that verdict instead of the goldens'.
  lane.py compare RUN --against RUN
      the same comparison for two runs already fetched; no capture host, no guard.
  lane.py approve RUN_DIR [--pose ID ...]
      make the run's frames goldens (default: every moved, rebaseline or new pose); the only
      command that changes dev/lane/goldens.json or the frame store.
On the capture host (run calls these over ssh):
  lane.py capture ...   lane.py prune ...   lane.py treehash ...   lane.py rmrun ...

`run` reads ~/.config/sounding-lane.json (or the file SOUNDING_LANE_CONFIG names):
  {"host": "<ssh name>", "guard": ["<command>", "<argument>", ...]}
The guard says whether the host is free for this run: it is run before the copy and again before the
build, with {host} and {wi} replaced, and any exit but 0 refuses the run. `run` refuses without the file.
"""
import argparse
import datetime
import json
import os
import re
import shutil
import signal
import subprocess
import sys
import time

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import lanecore as core  # noqa: E402

CONFIG = os.environ.get("SOUNDING_LANE_CONFIG", os.path.expanduser("~/.config/sounding-lane.json"))
LANE = "~/sounding-lane"
REPO = os.path.dirname(os.path.dirname(HERE))
PORTS = (7092, 7093, 7094, 7095)
STORE = os.environ.get("SOUNDING_LANE_STORE", os.path.expanduser("~/.local/share/sounding-lane/frames"))
STRIP_ENV = ("DISPLAY", "WAYLAND_DISPLAY", "VK_ICD_FILENAMES", "SOUNDING_SERVER", "SOUNDING_INVITE",
             "SOUNDING_PLAYER", "SOUNDING_CAPTURE", "SOUNDING_BUS_PORT")


def out(cmd, **kw):
    return subprocess.run(cmd, capture_output=True, text=True, **kw)


def now():
    return datetime.datetime.now().astimezone().isoformat(timespec="seconds")


# ==== capture (on the capture host) ===============================================================

class Stop(Exception):
    pass


def _on_signal(signum, _frame):
    raise Stop(f"signal {signum}")


def listener_pid(port):
    """The PID listening on a loopback port, 0 when a listener shows no process (another user's,
    or one `ss` could not attribute), None when nothing listens."""
    m = re.search(r"pid=(\d+)", out(["ss", "-ltnpH", f"sport = :{port}"]).stdout)
    return int(m.group(1)) if m else (0 if out(["ss", "-ltnH", f"sport = :{port}"]).stdout.strip() else None)


def bus_owner(seen, launched):
    """The bus verdict from every listener reading taken while a launch ran: the launched PID when
    it was seen and no other process was; else the first other PID; else 0 (never attributed)."""
    others = [p for p in seen if p not in (None, 0, launched)]
    if others:
        return others[0]
    return launched if launched in seen else 0


def hardware():
    gpu = out(["nvidia-smi", "--query-gpu=name,driver_version,vbios_version",
               "--format=csv,noheader"]).stdout.strip().split(", ")
    return {
        "host": out(["hostname"]).stdout.strip(),
        "gpu": gpu[0] if gpu else None,
        "driver": gpu[1] if len(gpu) > 1 else None,
        "vbios": gpu[2] if len(gpu) > 2 else None,
        "kernel": out(["uname", "-r"]).stdout.strip(),
    }


def stop_pid(p, grace=10):
    """Stop a launch this harness started, by the PID it recorded (`p` is its own Popen)."""
    if p.poll() is not None:
        return p.returncode
    os.kill(p.pid, signal.SIGTERM)
    try:
        return p.wait(timeout=grace)
    except subprocess.TimeoutExpired:
        os.kill(p.pid, signal.SIGKILL)
        return p.wait()


def cmd_capture(a):
    import laneimg
    tree, run_dir = os.path.abspath(a.tree), os.path.abspath(a.out)
    poses_doc = core.load_poses(core.read_text(os.path.join(tree, core.POSES_REL)))
    poses = [p for p in poses_doc["poses"]
             if (p["id"] in a.pose if a.pose else not p.get("disabled"))]
    disabled = [] if a.pose else [p["id"] for p in poses_doc["poses"] if p.get("disabled")]
    if a.pose and len(poses) != len(set(a.pose)):
        sys.exit(f"unknown pose(s): {sorted(set(a.pose) - {p['id'] for p in poses})}")
    extra = [int(f) for f in a.extra_shots.split(",")] if a.extra_shots else []
    os.makedirs(run_dir)
    binary = os.path.join(os.path.expanduser(a.target), "debug", "sounding")
    manifest = {
        "run_id": os.path.basename(run_dir), "started": now(), "hardware": hardware(),
        "commit": a.commit, "dirty": a.dirty == "1", "code_tree_sha256": a.code_hash,
        "bevy": core.bevy_version(core.read_text(os.path.join(tree, "Cargo.lock"))),
        "binary_sha256": core.file_digest(binary), "repeat": a.repeat, "jobs": a.jobs,
        "extra_shots": extra, "disabled": disabled, "launches": [],
        "env_removed": list(STRIP_ENV),
        "env_set": {"BEVY_ASSET_ROOT": os.path.join(tree, "crates", "app"), "WGPU_ADAPTER_NAME": core.ADAPTER,
                    "SOUNDING_CAPTURE": "<launch dir>/plan.json", "SOUNDING_BUS_PORT": list(PORTS[: a.jobs])},
    }
    queue = [(p, r) for r in range(a.repeat) for p in poses]
    running, free_ports, pid_file = [], list(PORTS[: a.jobs]), os.path.join(run_dir, "pids.txt")
    for sig in (signal.SIGTERM, signal.SIGINT, signal.SIGHUP):
        signal.signal(sig, _on_signal)
    print(f"capture {manifest['run_id']}: {len(queue)} launches, {a.jobs} jobs", flush=True)
    try:
        while queue or running:
            while queue and free_ports:
                pose, r = queue.pop(0)
                port = free_ports.pop(0)
                ldir = os.path.join(run_dir, pose["id"], f"r{r}")
                os.makedirs(ldir)
                plan = core.capture_plan(pose, os.path.join(ldir, "out"), extra)
                with open(os.path.join(ldir, "plan.json"), "w") as f:
                    json.dump(plan, f, indent=1)
                rec = {"pose": pose["id"], "repeat": r, "port": port, "dir": os.path.relpath(ldir, run_dir)}
                busy = listener_pid(port)
                if busy is not None:
                    rec.update(pid=None, exit=None, failures=[f"port {port} busy (listener {busy})"])
                    manifest["launches"].append(rec)
                    free_ports.append(port)
                    continue
                env = {k: v for k, v in os.environ.items() if k not in STRIP_ENV}
                env.update(SOUNDING_CAPTURE=os.path.join(ldir, "plan.json"), SOUNDING_BUS_PORT=str(port),
                           BEVY_ASSET_ROOT=os.path.join(tree, "crates", "app"), WGPU_ADAPTER_NAME=core.ADAPTER)
                log = open(os.path.join(ldir, "app.log"), "w")
                p = subprocess.Popen([binary] + pose["args"], cwd=tree, env=env, stdout=log,
                                     stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL)
                with open(pid_file, "a") as f:
                    f.write(f"{p.pid} {pose['id']} r{r}\n")
                rec.update(pid=p.pid, started=time.monotonic())
                running.append({"p": p, "rec": rec, "log": log, "plan": plan, "pose": pose,
                                "deadline": time.monotonic() + core.launch_deadline_s(plan), "seen": []})
            time.sleep(0.2)
            for job in list(running):
                p, rec = job["p"], job["rec"]
                if p.poll() is None and rec["pid"] not in job["seen"]:
                    job["seen"].append(listener_pid(rec["port"]))
                timed_out = p.poll() is None and time.monotonic() > job["deadline"]
                if p.poll() is None and not timed_out:
                    continue
                code = stop_pid(p) if timed_out else p.returncode
                job["log"].close()
                running.remove(job)
                free_ports.append(rec["port"])
                finish_launch(job, code, timed_out, poses_doc, run_dir, laneimg)
                manifest["launches"].append(rec)
                print(f"  {rec['pose']} r{rec['repeat']} pid {rec['pid']}: exit {code} "
                      f"{'OK' if not rec['failures'] else rec['failures']}", flush=True)
    except Stop as e:
        print(f"capture stopped: {e}; stopping {len(running)} launch(es) by recorded PID", flush=True)
        for job in running:
            stop_pid(job["p"])
        raise SystemExit(2)
    manifest["ended"] = now()
    compare = compare_run(manifest, poses, tree, run_dir, laneimg)
    with open(os.path.join(run_dir, "manifest.json"), "w") as f:
        json.dump(manifest, f, indent=1)
    with open(os.path.join(run_dir, "compare.json"), "w") as f:
        json.dump(compare, f, indent=1)
    with open(os.path.join(run_dir, "files.sha256"), "w") as f:
        for rel in core.walk_files(run_dir):
            if rel != "files.sha256":
                f.write(f"{core.file_digest(os.path.join(run_dir, rel))}  {rel}\n")
    print(json.dumps(compare["counts"]), flush=True)


def finish_launch(job, code, timed_out, poses_doc, run_dir, laneimg):
    rec, pose, plan = job["rec"], job["pose"], job["plan"]
    ldir = os.path.join(run_dir, rec["dir"])
    owner = bus_owner(job["seen"], rec["pid"])
    rec.update(exit=code, timed_out=timed_out, seconds=round(time.monotonic() - rec.pop("started"), 2),
               bus_owner=owner, bus_readings=len(job["seen"]))
    log = core.scan_log(core.read_text(os.path.join(ldir, "app.log")),
                        poses_doc["error_allowlist"])
    rec["log"] = {k: (v if not isinstance(v, list) else v[:5]) for k, v in log.items()}
    shots = {}
    for shot in plan["shots"]:
        png = os.path.join(plan["out_dir"], f"{shot['name']}.png")
        side = os.path.join(plan["out_dir"], f"{shot['name']}.json")
        sidecar = json.loads(core.read_text(side)) if os.path.exists(side) else None
        info = {"sidecar": sidecar is not None, "png": os.path.exists(png)}
        if info["png"]:
            info["hash"], info["size"] = laneimg.pixel_hash(png)
            info["png_sha256"] = laneimg.png_sha256(png)
            info["flat"] = laneimg.is_flat(png)
        shots[shot["name"]] = (info, sidecar)
    main_info, main_side = shots[core.MAIN_SHOT]
    failures = core.judge(pose, -1 if timed_out else code, owner, rec["pid"], log, main_side,
                          main_info.get("flat", False), require_adapter=bool(pose.get("golden")))
    if timed_out:
        failures.insert(0, "timeout")
    if not main_info["png"] and main_side and main_side.get("ready"):
        failures.append("no image")
    rec["failures"] = failures
    rec["shots"] = {k: v[0] for k, v in shots.items()}
    for k in ("hash", "size", "png_sha256"):
        if k in main_info:
            rec[k] = main_info[k]


def compare_run(manifest, poses, tree, run_dir, laneimg):
    goldens = core.load_goldens(core.read_text(os.path.join(tree, core.GOLDENS_REL))
                                if os.path.exists(os.path.join(tree, core.GOLDENS_REL)) else "")
    result = {"run_id": manifest["run_id"], "poses": {}, "stability": {}}
    for pose in poses:
        launches = sorted((l for l in manifest["launches"] if l["pose"] == pose["id"]),
                          key=lambda l: l["repeat"])
        entry = core.classify(pose, launches, goldens["goldens"].get(pose["id"]), manifest["hardware"])
        result["poses"][pose["id"]] = entry
        stab = {}
        first = launches[0] if launches else None
        for shot in (first or {}).get("shots", {}):
            pairs = []
            for other in launches[1:]:
                a = os.path.join(run_dir, first["dir"], "out", f"{shot}.png")
                b = os.path.join(run_dir, other["dir"], "out", f"{shot}.png")
                if os.path.exists(a) and os.path.exists(b):
                    pairs.append(dict(laneimg.diff_stats(a, b), vs=f"r{other['repeat']}"))
            stab[shot] = pairs
        result["stability"][pose["id"]] = stab
    counts = {}
    for e in result["poses"].values():
        counts[e["status"]] = counts.get(e["status"], 0) + 1
    result["counts"] = counts
    result["allowances_fired"] = counts.get("allowance", 0)
    result["disabled"] = manifest.get("disabled", [])
    result["passed"] = core.run_passes(result)
    return result


# ==== small capture-host helpers ==================================================================

def cmd_treehash(a):
    root = os.path.abspath(a.root)
    print(core.code_tree_hash(core.tree_pairs(root, core.walk_files(root))))


def cmd_prune(a):
    keep = [x for x in sys.stdin.read().split("\0") if x]
    root = os.path.abspath(os.path.expanduser(a.root))
    targets = core.prune_targets(root, os.path.expanduser(f"{LANE}/tree"), keep, core.walk_files(root))
    for t in targets:
        os.remove(t)
    print(f"pruned {len(targets)}")


def cmd_rmrun(a):
    verified = {}
    for line in sys.stdin.read().splitlines():
        digest, rel = line.split("  ", 1)
        verified[rel] = digest
    run_dir = os.path.abspath(os.path.expanduser(a.run_dir))
    present = {rel: core.file_digest(os.path.join(run_dir, rel)) for rel in core.walk_files(run_dir)}
    ok, why = core.may_remove_run(run_dir, os.path.expanduser(f"{LANE}/runs"), verified, present)
    if not ok:
        sys.exit(f"kept {run_dir}: {why}")
    shutil.rmtree(run_dir)
    print(f"removed {run_dir}")


# ==== run =========================================================================================

def ssh(host, script, check=True, stream=False):
    """Runs a script through a login shell on the capture host (PATH there needs `bash -l`)."""
    cmd = ["ssh", "-o", "BatchMode=yes", host, "bash -l -s"]
    if stream:
        p = subprocess.run(cmd, input=script, text=True)
        return p.returncode, ""
    p = subprocess.run(cmd, input=script, capture_output=True, text=True)
    if check and p.returncode != 0:
        raise RuntimeError(f"{host} script failed ({p.returncode}): {p.stderr.strip()[-2000:]}")
    return p.returncode, p.stdout


def lane_config(path):
    """The lane's configuration; ValueError, naming the file, when it cannot be used."""
    try:
        text = core.read_text(path)
    except OSError as e:
        raise ValueError(f"{path}: {e.strerror}; it holds the lane's `host` and `guard`") from e
    try:
        return core.parse_config(text)
    except ValueError as e:
        raise ValueError(f"{path}: {e}") from e


def guard_refusal(argv, run=None):
    """Why the guard refuses this run, or None when it exited 0."""
    try:
        rc = (run or out)(argv).returncode
    except OSError as e:
        return f"the guard `{' '.join(argv)}` did not run: {e.strerror}"
    return None if rc == 0 else f"the guard `{' '.join(argv)}` exited {rc}"


def local_tree():
    raw = out(["git", "-C", REPO, "ls-files", "-co", "--exclude-standard", "-z"]).stdout
    rels = sorted(r for r in raw.split("\0") if r and os.path.lexists(os.path.join(REPO, r)))
    return rels, core.code_tree_hash(core.tree_pairs(REPO, rels))


def cmd_run(a):
    def refuse(msg):
        print(f"REFUSED: {msg}", flush=True)
        sys.exit(2)

    ref_dir = None
    if a.against:
        try:
            ref_dir = load_run(resolve_run(a.against))[0]
        except ValueError as e:
            refuse(f"--against: {e}")
    try:
        config = lane_config(CONFIG)
        guard = core.guard_argv(config, a.wi)
    except ValueError as e:
        refuse(str(e))
    host = config["host"]
    why = guard_refusal(guard)
    if why:
        refuse(why)
    rels, code_hash = local_tree()
    commit = out(["git", "-C", REPO, "rev-parse", "HEAD"]).stdout.strip()
    dirty = "1" if out(["git", "-C", REPO, "status", "--porcelain"]).stdout.strip() else "0"
    run_id = datetime.datetime.now().strftime("%Y%m%d-%H%M%S") + "-" + code_hash[:8]
    local_run = os.path.join(REPO, "tmp", "lane", run_id)
    os.makedirs(local_run)
    t0 = time.monotonic()
    print(f"run {run_id}: commit {commit[:12]} dirty {dirty} tree {code_hash[:12]}", flush=True)
    rc, free = ssh(host, "curl -s -m 20 -X POST http://127.0.0.1:8188/free -H 'Content-Type: application/json' "
                   "-d '{\"unload_models\": true, \"free_memory\": true}' -w ' http=%{http_code}' </dev/null; echo; "
                   "nvidia-smi --query-gpu=memory.used --format=csv,noheader </dev/null", check=False)
    print(f"comfyui /free: {free.strip()}", flush=True)
    with open(os.path.join(local_run, "free.txt"), "w") as f:
        f.write(f"{now()}\n{free}")
    if "http=200" not in free:
        refuse("ComfyUI did not answer /free with 200")
    lst = os.path.join(local_run, "files.lst")
    with open(lst, "w") as f:
        f.write("\0".join(rels) + "\0")
    sync = out(["rsync", "-rlp", "--checksum", "--from0", f"--files-from={lst}", "./",
                f"{host}:sounding-lane/tree/"], cwd=REPO)
    if sync.returncode != 0:
        refuse(f"rsync failed: {sync.stderr.strip()[-500:]}")
    prune = subprocess.run(["ssh", "-o", "BatchMode=yes", host,
                            f"python3 -B {LANE}/tree/dev/lane/lane.py prune --root {LANE}/tree"],
                           input="\0".join(rels), capture_output=True, text=True)
    if prune.returncode != 0:
        refuse(f"prune refused: {prune.stderr.strip()[-500:]}")
    _, remote_hash = ssh(host, f"python3 -B {LANE}/tree/dev/lane/lane.py treehash --root {LANE}/tree")
    print(f"synced {len(rels)} files; {prune.stdout.strip()}; {host} tree {remote_hash.strip()[:12]}", flush=True)
    if remote_hash.strip() != code_hash:
        refuse(f"{host}'s tree hash {remote_hash.strip()} is not this tree's {code_hash}")
    why = guard_refusal(guard)
    if why:
        refuse(f"before the build, {why}")
    blog = os.path.join(local_run, "build.log")
    with open(blog, "w") as f:
        b = subprocess.run(["ssh", "-o", "BatchMode=yes", host, "bash -l -s"], text=True, stdout=f,
                           stderr=subprocess.STDOUT,
                           input=f"cd {LANE}/tree && CARGO_TARGET_DIR=$HOME/sounding-lane/target "
                                 f"timeout -k 10 1800 cargo build --locked -p sounding\n")
    recompiled = "Compiling sounding " in core.read_text(blog)
    print(f"build: exit {b.returncode}, sounding recompiled: {recompiled} ({blog})", flush=True)
    if b.returncode != 0:
        refuse(f"build failed; see {blog}")
    args = [f"--tree {LANE}/tree", f"--target {LANE}/target", f"--out {LANE}/runs/{run_id}",
            f"--repeat {a.repeat}", f"--jobs {a.jobs}", f"--code-hash {code_hash}", f"--commit {commit}",
            f"--dirty {dirty}"] + [f"--pose {p}" for p in a.pose] + (
            [f"--extra-shots {a.extra_shots}"] if a.extra_shots else [])
    rc, _ = ssh(host, f"python3 -B {LANE}/tree/dev/lane/lane.py capture {' '.join(args)}", check=False, stream=True)
    fetch = out(["rsync", "-r", f"{host}:sounding-lane/runs/{run_id}/", local_run + "/"])
    if fetch.returncode != 0:
        refuse(f"fetch failed: {fetch.stderr.strip()[-500:]}; {host}'s run directory is kept")
    listing = os.path.join(local_run, "files.sha256")
    if rc != 0 or not os.path.exists(listing):
        refuse(f"capture ended with {rc}; {host}'s run directory is kept ({LANE}/runs/{run_id})")
    bad = []
    lines = core.read_text(listing).splitlines()
    for line in lines:
        digest, rel = line.split("  ", 1)
        if core.file_digest(os.path.join(local_run, rel)) != digest:
            bad.append(rel)
    if bad:
        refuse(f"{len(bad)} fetched file(s) differ, e.g. {bad[:3]}; {host}'s run directory is kept")
    rm = subprocess.run(["ssh", "-o", "BatchMode=yes", host,
                         f"python3 -B {LANE}/tree/dev/lane/lane.py rmrun --run-dir {LANE}/runs/{run_id}"],
                        input="\n".join(lines + [f"{core.file_digest(listing)}  files.sha256"]) + "\n",
                        capture_output=True, text=True)
    print((rm.stdout or rm.stderr).strip(), flush=True)
    compare = json.loads(core.read_text(os.path.join(local_run, "compare.json")))
    report = make_report(local_run, compare)
    print(f"run {run_id}: {report['counts']} allowances fired {compare['allowances_fired']}; "
          f"disabled {compare.get('disabled', [])}; "
          f"{time.monotonic() - t0:.0f} s; {local_run}", flush=True)
    if report.get("sheet"):
        print(f"sheet: {report['sheet']}", flush=True)
    for pid, e in sorted(compare["poses"].items()):
        if e["status"] != "pass":
            print(f"  {e['status']:10s} {pid} {'; '.join(e.get('failures', [])) or ''}"
                  f"{' ' + str(report['moved'].get(pid, '')) if pid in report['moved'] else ''}", flush=True)
    against = None
    if ref_dir:
        against = against_report(local_run, ref_dir)
        print_against(against)
    sys.exit(run_exit(compare, against, a.no_compare))


def run_exit(compare, against, no_compare):
    """`run`'s exit status: with --no-compare, 1 only on a smoke failure; with --against, the
    verdict against the earlier run; otherwise the verdict against the goldens."""
    if no_compare:
        return 1 if compare["counts"].get("smoke-fail") else 0
    if against is not None:
        return 0 if against["passed"] else 1
    return 0 if compare["passed"] else 1


def main_png(run_dir, pid):
    reps = sorted(d for d in os.listdir(os.path.join(run_dir, pid)) if d.startswith("r"))
    return os.path.join(run_dir, pid, reps[0], "out", f"{core.MAIN_SHOT}.png") if reps else None


def make_report(run_dir, compare):
    import laneimg
    goldens = core.load_goldens(core.read_text(os.path.join(REPO, core.GOLDENS_REL))
                                if os.path.exists(os.path.join(REPO, core.GOLDENS_REL)) else "")
    rows, moved = [], {}
    for pid, e in sorted(compare["poses"].items()):
        if e["status"] not in core.FAILING:
            continue
        new = main_png(run_dir, pid)
        new = new if new and os.path.exists(new) else None
        g = goldens["goldens"].get(pid)
        gpath = os.path.join(STORE, f"{g['pixel_sha256']}.png") if g else None
        gpath = gpath if gpath and os.path.exists(gpath) else None
        detail = ""
        if gpath and new:
            moved[pid] = laneimg.diff_stats(gpath, new)
            detail = f"  px>0 {moved[pid].get('n_gt0')}  px>16 {moved[pid].get('n_gt16')}  max {moved[pid].get('max')}"
        label = f"{pid}  [{e['status']}]{detail}\n{'; '.join(e.get('failures', []))[:110]}"
        if e["status"] == "smoke-fail" and not new:
            continue
        rows.append((label, [gpath, new, ("diff", gpath, new) if gpath and new else None]))
    report = {"counts": compare["counts"], "moved": moved}
    if rows:
        path = os.path.join(run_dir, "sheet.jpg")
        laneimg.sheet(rows, path, f"Sounding lane run {compare['run_id']}: frames that did not pass")
        report["sheet"] = path
    with open(os.path.join(run_dir, "report.json"), "w") as f:
        json.dump(report, f, indent=1)
    return report


# ==== against an earlier run ======================================================================

def resolve_run(arg):
    """A run directory from a path, or from a run id under tmp/lane/."""
    return os.path.abspath(arg) if os.path.isdir(arg) else os.path.join(REPO, "tmp", "lane", arg)


def load_run(run_dir):
    """`(run_dir, manifest, compare)` of a fetched run. Raises ValueError naming what is missing."""
    if not os.path.isdir(run_dir):
        raise ValueError(f"no run directory {run_dir}")
    docs = []
    for name in ("manifest.json", "compare.json"):
        path = os.path.join(run_dir, name)
        try:
            docs.append(json.loads(core.read_text(path)))
        except (OSError, ValueError) as e:
            raise ValueError(f"cannot read {path}: {e}")
    return run_dir, docs[0], docs[1]


def checked_frame(run_dir, pid, hashes, laneimg):
    """The first launch's main frame when its pixels are the ones `compare.json` recorded:
    `(path, None)`, or `(None, why)`."""
    if not hashes or hashes[0] is None:
        return None, "no frame recorded"
    path = main_png(run_dir, pid) if os.path.isdir(os.path.join(run_dir, pid)) else None
    if not path or not os.path.exists(path):
        return None, "frame missing"
    if laneimg.pixel_hash(path)[0] != hashes[0]:
        return None, "frame differs from its recorded hash"
    return path, None


def against_report(run_dir, ref_dir):
    """Classifies each pose of a run against an earlier run and writes `against-<ref>.json` and,
    when anything did not stay the same, `against-<ref>.jpg` into the run directory. Reads the
    earlier run and writes nothing else."""
    import laneimg
    _, manifest, compare = load_run(run_dir)
    _, ref_manifest, ref_compare = load_run(ref_dir)
    ref_id = ref_manifest.get("run_id") or os.path.basename(ref_dir.rstrip("/"))
    same_hw = core.hw_key(manifest["hardware"]) == core.hw_key(ref_manifest["hardware"])
    result = {"run_id": compare["run_id"], "against": ref_id, "against_commit": ref_manifest.get("commit"),
              "against_code_tree_sha256": ref_manifest.get("code_tree_sha256"), "same_hardware": same_hw,
              "poses": {}}
    rows = []
    for pid, entry in sorted(compare["poses"].items()):
        ref_entry = ref_compare["poses"].get(pid)
        e = core.classify_against(entry, ref_entry, same_hw)
        new, why_new = checked_frame(run_dir, pid, e["hashes"], laneimg)
        old, why_old = (checked_frame(ref_dir, pid, e["reference_hashes"], laneimg) if ref_entry
                        else (None, "absent"))
        e["frame_mismatch"] = [f"{who}: {why}" for who, why in (("this run", why_new), ("earlier run", why_old))
                               if why and why not in ("no frame recorded", "absent")]
        if e["status"] in ("moved", "new", "unstable", "rebaseline") and new and old:
            e["diff"] = laneimg.diff_stats(old, new)
            e["regions"] = laneimg.changed_regions(old, new)
        result["poses"][pid] = e
        if e["status"] in ("unchanged", "allowance") or (e["status"] == "smoke-fail" and not new):
            continue
        d = e.get("diff", {})
        stats = (f"  px>0 {d['n_gt0']}  px>16 {d['n_gt16']}  max {d['max']}" if "n_gt0" in d
                 else "  sizes differ" if d else "")
        regions = e.get("regions")
        label = (f"{pid}  [{e['status']}]" + (f" earlier run: {e['reference']}" if e["reference"] != "ok" else "")
                 + stats + (f"  {len(regions)} region(s)" if regions else "") + "\n"
                 + "; ".join(entry.get("failures", []) + e["frame_mismatch"])[:110])
        cells = [old, new, ("diff", old, new) if old and new else None]
        rows.append((label, cells, (old, new, regions) if regions else None))
    counts = {}
    for e in result["poses"].values():
        counts[e["status"]] = counts.get(e["status"], 0) + 1
    result["counts"] = counts
    result["not_in_this_run"] = sorted(set(ref_compare["poses"]) - set(compare["poses"]))
    result["passed"] = core.against_passes(result)
    result["sheet"] = None
    if rows:
        path = os.path.join(run_dir, f"against-{ref_id}.jpg")
        laneimg.against_sheet(rows, path, f"Sounding lane run {compare['run_id']} against run {ref_id}: "
                                          f"frames that did not stay the same",
                              (f"earlier run {ref_id}", f"this run {compare['run_id']}",
                               f"|earlier - this| x {laneimg.GAIN}"))
        result["sheet"] = path
    with open(os.path.join(run_dir, f"against-{ref_id}.json"), "w") as f:
        json.dump(result, f, indent=1)
    return result


def print_against(result):
    print(f"against {result['against']}: {result['counts']}"
          f"{'' if result['same_hardware'] else ' (other hardware)'}; "
          f"{'nothing moved' if result['passed'] else 'frames moved'}", flush=True)
    if result["sheet"]:
        print(f"against sheet: {result['sheet']}", flush=True)
    for pid, e in sorted(result["poses"].items()):
        if e["status"] in ("unchanged", "allowance"):
            continue
        d = e.get("diff", {})
        print(f"  {e['status']:10s} {pid}"
              + (f" earlier run: {e['reference']}" if e["reference"] != "ok" else "")
              + (f" px>0 {d['n_gt0']} px>16 {d['n_gt16']} max {d['max']}" if "n_gt0" in d else "")
              + (f" regions {len(e['regions'])}" if e.get("regions") else "")
              + (f" ({'; '.join(e['frame_mismatch'])})" if e["frame_mismatch"] else ""), flush=True)
    if result["not_in_this_run"]:
        print(f"  only in the earlier run: {result['not_in_this_run']}", flush=True)


def cmd_compare(a):
    try:
        run_dir = load_run(resolve_run(a.run))[0]
        ref_dir = load_run(resolve_run(a.against))[0]
    except ValueError as e:
        print(f"REFUSED: {e}", flush=True)
        sys.exit(2)
    result = against_report(run_dir, ref_dir)
    print_against(result)
    sys.exit(0 if result["passed"] else 1)


# ==== approve =====================================================================================

def cmd_approve(a):
    run_dir = os.path.abspath(a.run_dir)
    manifest = json.loads(core.read_text(os.path.join(run_dir, "manifest.json")))
    compare = json.loads(core.read_text(os.path.join(run_dir, "compare.json")))
    poses = {p["id"]: p for p in core.load_poses(core.read_text(os.path.join(REPO, core.POSES_REL)))["poses"]}
    _, current = local_tree()
    wanted = a.pose or sorted(pid for pid, e in compare["poses"].items()
                              if e["status"] in ("moved", "rebaseline", "new"))
    if not wanted:
        print("nothing to approve")
        return
    refusals = [r for pid in wanted
                for r in core.approval_refusals(pid, compare, poses, manifest["code_tree_sha256"], current)]
    if refusals:
        print("REFUSED; nothing written:\n  " + "\n  ".join(refusals))
        sys.exit(1)
    path = os.path.join(REPO, core.GOLDENS_REL)
    doc = core.load_goldens(core.read_text(path) if os.path.exists(path) else "")
    os.makedirs(STORE, exist_ok=True)
    for pid in wanted:
        launch = sorted((l for l in manifest["launches"] if l["pose"] == pid), key=lambda l: l["repeat"])[0]
        src = os.path.join(run_dir, launch["dir"], "out", f"{core.MAIN_SHOT}.png")
        dst = os.path.join(STORE, f"{launch['hash']}.png")
        if not os.path.exists(dst):
            shutil.copyfile(src, dst)
        entry = core.golden_entry(manifest, launch)
        entry["approved_at"] = now()
        doc["goldens"][pid] = entry
        print(f"approved {pid}: {launch['hash'][:16]}")
    with open(path, "w") as f:
        f.write(core.dump_goldens(doc))


# ==== CLI =========================================================================================

def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run")
    r.add_argument("--wi", required=True)
    r.add_argument("--pose", action="append", default=[])
    r.add_argument("--repeat", type=int, default=2)
    r.add_argument("--jobs", type=int, default=4, choices=range(1, len(PORTS) + 1))
    r.add_argument("--extra-shots", default="")
    r.add_argument("--no-compare", action="store_true")
    r.add_argument("--against", default="")
    r.set_defaults(fn=cmd_run)
    cp = sub.add_parser("compare")
    cp.add_argument("run")
    cp.add_argument("--against", required=True)
    cp.set_defaults(fn=cmd_compare)
    c = sub.add_parser("capture")
    for k in ("--tree", "--target", "--out", "--code-hash", "--commit", "--dirty"):
        c.add_argument(k, required=True)
    c.add_argument("--pose", action="append", default=[])
    c.add_argument("--repeat", type=int, default=2)
    c.add_argument("--jobs", type=int, default=4, choices=range(1, len(PORTS) + 1))
    c.add_argument("--extra-shots", default="")
    c.set_defaults(fn=cmd_capture)
    p = sub.add_parser("approve")
    p.add_argument("run_dir")
    p.add_argument("--pose", action="append", default=[])
    p.set_defaults(fn=cmd_approve)
    t = sub.add_parser("treehash")
    t.add_argument("--root", required=True)
    t.set_defaults(fn=cmd_treehash)
    pr = sub.add_parser("prune")
    pr.add_argument("--root", required=True)
    pr.set_defaults(fn=cmd_prune)
    rm = sub.add_parser("rmrun")
    rm.add_argument("--run-dir", required=True)
    rm.set_defaults(fn=cmd_rmrun)
    a = ap.parse_args(argv)
    a.fn(a)


if __name__ == "__main__":
    main()
