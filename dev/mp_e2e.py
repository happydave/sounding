#!/usr/bin/env python3
"""Multiplayer end-to-end harness (WI 1205 + WI 1222): M2+M3, one command.

Launches the universe server plus two windowed game instances and drives the
whole committed-milestone choreography over each instance's runtime bus:

- M2 "subspaces meet on rails" (A1-A4): warp-detach in instance A, an explicit
  sync-forward join from instance B — divergence, convergence, the clock jump,
  and ghost materialization asserted from telemetry.
- M3 "hand-off" (A5-A6, WI 1222): alpha's vessel released, claimed by bravo,
  and transferred back — every holder change asserted from the peers block's
  `authority` field; then the FTL seam — bravo's vessel released, claimed by a
  plain protocol-v3 "ferry" session, exported to a real file, imported into a
  **second universe server**; the origin keeps a Departed marker, alpha's
  ghost of the traveled craft despawns as its clock passes the departure, and
  the second universe holds the arrival.

Screenshots and registry snapshots land in an evidence directory; the verdict
is one line per assertion and a nonzero exit on any failure.

This automates the *choreography* of the milestone gates; the acceptance
judgment stays human. Run with --keep to leave everything up afterwards and
take over the windows yourself (F9 = subspace panel, J = join nearest-ahead).

Stdlib only. Processes are terminated by pid — never by name.
"""

import argparse
import functools
import json
import shutil
import signal
import subprocess
import sys
import time
import urllib.error
import urllib.request
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent

# The verdict narrative must land in redirected logs as it happens, not at exit.
print = functools.partial(print, flush=True)


def http(port, path, payload=None, timeout=5.0):
    """GET (payload None) or POST json to 127.0.0.1:port. Returns response text."""
    url = f"http://127.0.0.1:{port}{path}"
    data = None if payload is None else json.dumps(payload).encode()
    req = urllib.request.Request(url, data=data)
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        return resp.read().decode()


def listening(port):
    """True once anything HTTP answers on the port (any status = listening)."""
    try:
        http(port, "/status", timeout=2.0)
        return True
    except urllib.error.HTTPError:
        return True  # an HTTP error is still an answer
    except OSError:
        return False


def wait_for(desc, fn, timeout, interval=0.5):
    """Poll fn() until it returns a truthy value; raise on timeout.

    Transient poll errors (a bus mid-restart, a registry row not there *this*
    frame) count as "not yet", not as failures — the timeout is the failure.
    """
    deadline = time.monotonic() + timeout
    last_err = None
    while time.monotonic() < deadline:
        try:
            value = fn()
        except (OSError, TypeError, KeyError, ValueError) as e:
            value, last_err = None, e
        if value:
            return value
        time.sleep(interval)
    suffix = f" (last poll error: {last_err})" if last_err else ""
    raise TimeoutError(f"timed out after {timeout:.0f}s waiting for {desc}{suffix}")


class Ferry:
    """A plain protocol-v3 session on one universe server (WI 1222): the
    harness itself as a protocol actor for legs no game instance drives —
    claiming a released vessel and walking it through the FTL seam."""

    def __init__(self, port, player, token, content):
        self.port = port
        resp = json.loads(http(port, "/handshake", {
            "protocol_version": 3,
            "invite_token": token,
            "player": player,
            "content_identity": content,
        }))
        self.token = resp["session_token"]
        self.session_id = resp["session_id"]

    def call(self, path, payload=None):
        url = f"http://127.0.0.1:{self.port}{path}"
        data = None
        if payload is not None:
            data = payload.encode() if isinstance(payload, str) else json.dumps(payload).encode()
        req = urllib.request.Request(url, data=data,
                                     headers={"x-session-token": self.token})
        with urllib.request.urlopen(req, timeout=5.0) as resp:
            return resp.read().decode()

    def records(self):
        return json.loads(self.call("/records?since=0")).get("records", [])


class Harness:
    def __init__(self, args):
        self.args = args
        self.out = REPO_ROOT / args.out if not Path(args.out).is_absolute() else Path(args.out)
        self.out.mkdir(parents=True, exist_ok=True)
        self.children = []  # (name, Popen, log file handle)
        self.checks = []  # (name, ok, detail)

    # -- process management (by pid, never by name) --------------------------

    def spawn(self, name, cmd, env_extra=None):
        log_path = self.out / f"{name}.log"
        log = open(log_path, "w")
        env = dict(**__import__("os").environ)
        if env_extra:
            env.update(env_extra)
        proc = subprocess.Popen(
            cmd, cwd=REPO_ROOT, env=env, stdout=log, stderr=subprocess.STDOUT
        )
        self.children.append((name, proc, log))
        print(f"  spawned {name} (pid {proc.pid}) -> {log_path}")
        return proc

    def teardown(self):
        for name, proc, log in reversed(self.children):
            if proc.poll() is None:
                proc.send_signal(signal.SIGTERM)
        deadline = time.monotonic() + 10
        for name, proc, log in self.children:
            while proc.poll() is None and time.monotonic() < deadline:
                time.sleep(0.2)
            if proc.poll() is None:
                proc.kill()
            log.close()
        print("  all children down")

    # -- telemetry helpers ---------------------------------------------------

    def telemetry(self, port):
        return json.loads(http(port, "/telemetry"))

    def subspaces(self, port):
        return self.telemetry(port).get("subspaces") or []

    def ours(self, port):
        for row in self.subspaces(port):
            if row.get("ours"):
                return row
        return None

    def row(self, port, subspace_id):
        for r in self.subspaces(port):
            if r.get("subspace_id") == subspace_id:
                return r
        return None

    def peers(self, port):
        return self.telemetry(port).get("peers") or []

    def peer(self, port, vessel_id):
        for p in self.peers(port):
            if p.get("vessel_id") == vessel_id:
                return p
        return None

    def snapshot(self, label, ports):
        blob = {}
        for name, port in ports.items():
            try:
                blob[name] = self.telemetry(port)
            except OSError as e:
                blob[name] = {"error": str(e)}
        path = self.out / f"{label}.json"
        path.write_text(json.dumps(blob, indent=2))
        print(f"  registry snapshot -> {path.name}")

    def screenshot(self, name, port):
        try:
            reply = json.loads(http(port, "/screenshot"))
            shot = Path(reply["path"])
            wait_for(f"{name} screenshot file", shot.exists, 15)
            dest = self.out / f"{name}.png"
            shutil.copy(shot, dest)
            print(f"  screenshot -> {dest.name}")
        except (OSError, TimeoutError, KeyError) as e:
            print(f"  WARNING: {name} screenshot not captured ({e}) — verdict unaffected")

    # -- verdict -------------------------------------------------------------

    def check(self, name, ok, detail):
        self.checks.append((name, bool(ok), detail))
        print(f"  {'PASS' if ok else 'FAIL'}  {name} — {detail}")
        return ok

    def verdict(self):
        failed = [c for c in self.checks if not c[1]]
        print("\n== VERDICT ==")
        for name, ok, detail in self.checks:
            print(f"  {'PASS' if ok else 'FAIL'}  {name} — {detail}")
        print(f"  {len(self.checks) - len(failed)}/{len(self.checks)} assertions passed; "
              f"evidence in {self.out}")
        return 0 if not failed else 1

    # -- the choreography ----------------------------------------------------

    def run(self):
        a = self.args
        ports = {"alpha": a.bus_a, "bravo": a.bus_b}

        print("== build ==")
        subprocess.run(
            ["cargo", "build", "-p", "sounding", "-p", "sounding_server"],
            cwd=REPO_ROOT, check=True,
        )

        print("== launch ==")
        self.spawn("server", [
            "cargo", "run", "-p", "sounding_server", "--",
            "--invite-token", a.token, "--addr", f"127.0.0.1:{a.server_port}",
        ])
        wait_for("server HTTP", lambda: listening(a.server_port), a.timeout)

        for name, bus in ports.items():
            self.spawn(name, ["cargo", "run", "-p", "sounding", "--", "play"], {
                "SOUNDING_BUS_PORT": str(bus),
                "SOUNDING_SERVER": f"http://127.0.0.1:{a.server_port}",
                "SOUNDING_INVITE": a.token,
                "SOUNDING_PLAYER": name,
            })
            wait_for(f"{name} bus", lambda b=bus: listening(b), a.timeout)
            wait_for(f"{name} net link (subspaces block)",
                     lambda b=bus: self.subspaces(b), a.timeout)

        print("== A1 baseline: one singleton subspace each ==")
        base_a = self.ours(a.bus_a)
        base_b = self.ours(a.bus_b)
        self.check("baseline ours rows", base_a and base_b,
                   f"alpha={base_a and base_a['subspace_id'][:8]} "
                   f"bravo={base_b and base_b['subspace_id'][:8]}")
        self.check("baseline distinct subspaces",
                   base_a["subspace_id"] != base_b["subspace_id"],
                   "singleton-per-session holds")
        self.snapshot("a1-baseline", ports)

        print(f"== A2 divergence: warp {a.warp}x for {a.warp_seconds}s in alpha ==")
        # Each rate change is its own detach. Wait for each one to *settle*
        # (new ours id AND the new rate on the row) before acting on it —
        # reading the join target between A's two detaches once joined the
        # abandoned warp-8 subspace (the first live run of this harness).
        http(a.bus_a, "/command", {"SetWarp": float(a.warp)})
        warped = wait_for(
            f"alpha detach at {a.warp}x (ours id changed, rate adopted)",
            lambda: (r := self.ours(a.bus_a)) and
                    r["subspace_id"] != base_a["subspace_id"] and
                    r.get("rate") == float(a.warp) and r,
            a.timeout,
        )
        time.sleep(a.warp_seconds)  # the divergence window (a duration, not a race)
        http(a.bus_a, "/command", {"SetWarp": 1.0})
        cur_a = wait_for(
            "alpha re-detach at 1x (the settled join target)",
            lambda: (r := self.ours(a.bus_a)) and
                    r["subspace_id"] != warped["subspace_id"] and
                    r.get("rate") == 1.0 and r,
            a.timeout,
        )
        expected_gap = (a.warp - 1.0) * a.warp_seconds
        floor = 0.3 * expected_gap
        ahead = wait_for(
            f"bravo sees alpha ahead by >= {floor:.0f}s",
            lambda: (r := self.row(a.bus_b, cur_a["subspace_id"])) and
                    (r.get("ahead_s") or 0) >= floor and r["ahead_s"],
            a.timeout,
        )
        self.check("warp detaches alpha (twice: 8x, then 1x)",
                   cur_a["subspace_id"] != base_a["subspace_id"],
                   f"{base_a['subspace_id'][:8]} -> {warped['subspace_id'][:8]} "
                   f"({a.warp:g}x) -> {cur_a['subspace_id'][:8]} (1x)")
        self.check("alpha subspace runs ahead", ahead >= floor,
                   f"ahead_s={ahead:.1f} (expected ~{expected_gap:.0f}, floor {floor:.0f})")
        self.snapshot("a2-diverged", ports)

        print("== A3 convergence: bravo joins alpha's subspace ==")
        target = cur_a["subspace_id"]
        pre = self.ours(a.bus_b)
        pre_time = pre.get("universe_time") or 0.0
        pre_ahead = (self.row(a.bus_b, target) or {}).get("ahead_s") or 0.0
        http(a.bus_b, "/debug", {"join_subspace": {"subspace_id": target}})
        # The worker adopts the target id the instant the join succeeds, but the
        # row's members list refreshes on the next registry fetch — so membership
        # is a wait, not an instant check (run 2's one honest FAIL).
        joined = wait_for(
            "bravo ours row moves to alpha's subspace (members refreshed)",
            lambda: (r := self.ours(a.bus_b)) and r["subspace_id"] == target and
                    {"alpha", "bravo"} <= set(r.get("members") or []) and r,
            a.timeout,
        )
        members = set(joined.get("members") or [])
        self.check("shared subspace membership", {"alpha", "bravo"} <= members,
                   f"members={sorted(members)}")
        post_time = joined.get("universe_time") or 0.0
        jump_floor = 0.5 * pre_ahead
        self.check("sync-forward clock jump", post_time - pre_time >= jump_floor,
                   f"t {pre_time:.1f} -> {post_time:.1f} "
                   f"(jump {post_time - pre_time:.1f}, floor {jump_floor:.1f})")

        print("== A4 ghosts + registry hygiene ==")
        peers = wait_for(
            "alpha's ghost in bravo's peers",
            lambda: [p for p in (self.telemetry(a.bus_b).get("peers") or [])
                     if p.get("player") == "alpha"],
            a.timeout,
        )
        self.check("ghost materialized", bool(peers),
                   f"bravo sees {peers[0]['name']!r} by alpha")
        lone = wait_for(
            "registry drops to one subspace on both",
            lambda: len(self.subspaces(a.bus_a)) == 1 == len(self.subspaces(a.bus_b)),
            a.timeout,
        )
        self.check("emptied singleton dropped", lone, "one subspace row on both buses")
        self.snapshot("a4-joined", ports)
        self.screenshot("alpha", a.bus_a)
        self.screenshot("bravo", a.bus_b)

        # The instances' handshake content identity (the ferry must match it).
        content = "scenario:play:Play — fly by hand"

        print("== A5 hand-off: alpha's vessel released, claimed by bravo, returned ==")
        # Each side ghosts only the *other's* vessel, so holders are read from
        # the opposite instance's peers block (WI 1220's authority field).
        alpha_view = wait_for(
            "alpha's held vessel in bravo's peers",
            lambda: next((p for p in self.peers(a.bus_b)
                          if p.get("player") == "alpha" and p.get("authority")), None),
            a.timeout,
        )
        bravo_view = wait_for(
            "bravo's held vessel in alpha's peers",
            lambda: next((p for p in self.peers(a.bus_a)
                          if p.get("player") == "bravo" and p.get("authority")), None),
            a.timeout,
        )
        vessel, alpha_sess = alpha_view["vessel_id"], alpha_view["authority"]
        bravo_vessel, bravo_sess = bravo_view["vessel_id"], bravo_view["authority"]
        # Sequence on authority state, never on notices (the WI 1220 slot is
        # last-wins per frame).
        http(a.bus_a, "/debug", {"release_vessel": {"vessel_id": vessel}})
        wait_for("release lands (unheld in bravo's view)",
                 lambda: (p := self.peer(a.bus_b, vessel)) and p.get("authority") is None
                 and True, a.timeout)
        self.check("hand-off release visible", True,
                   f"{vessel[:8]} unheld on the wire (was {alpha_sess[:8]})")
        http(a.bus_b, "/debug", {"claim_vessel": {"vessel_id": vessel}})
        claimed = wait_for("bravo holds alpha's vessel",
                           lambda: (p := self.peer(a.bus_b, vessel)) and
                           p.get("authority") == bravo_sess and p, a.timeout)
        self.check("hand-off claim moves authority",
                   claimed["authority"] == bravo_sess,
                   f"holder {alpha_sess[:8]} -> {bravo_sess[:8]} (bravo)")
        http(a.bus_b, "/debug",
             {"transfer_vessel": {"vessel_id": vessel, "to_session": alpha_sess}})
        wait_for("transfer returns the vessel to alpha",
                 lambda: (p := self.peer(a.bus_b, vessel)) and
                 p.get("authority") == alpha_sess and True, a.timeout)
        self.check("hand-off transfer returns authority", True,
                   f"holder back to {alpha_sess[:8]} (alpha) — atomic, guard-checked")
        self.snapshot("a5-handoff", ports)

        print("== A6 the FTL seam: bravo's vessel departs to a second universe ==")
        self.spawn("server2", [
            "cargo", "run", "-p", "sounding_server", "--",
            "--invite-token", a.token, "--addr", f"127.0.0.1:{a.server2_port}",
        ])
        wait_for("server2 HTTP", lambda: listening(a.server2_port), a.timeout)
        # Bravo releases its own craft; the ferry claims it on server 1.
        http(a.bus_b, "/debug", {"release_vessel": {"vessel_id": bravo_vessel}})
        wait_for("bravo's vessel unheld (alpha's view)",
                 lambda: (p := self.peer(a.bus_a, bravo_vessel)) and
                 p.get("authority") is None and True, a.timeout)
        ferry = Ferry(a.server_port, "ferry", a.token, content)
        # Anchor the ferry just ahead of the instances' shared time so the
        # departure stamp sits seconds in front of alpha's clock (keeps the
        # despawn wait short and the anchor forward-legal).
        now_t = (self.ours(a.bus_a) or {}).get("universe_time") or 0.0
        ferry.call("/anchor", {"universe_time": now_t + 5.0, "rate": 1.0})
        ferry.call("/locks", {"op": "claim", "vessel_id": bravo_vessel})
        artifact = json.loads(ferry.call("/export", {"vessel_id": bravo_vessel}))
        depart = artifact.get("departed_at", 0.0)
        path = self.out / "ftl-artifact.json"
        path.write_text(json.dumps(artifact))
        carried = json.loads(path.read_text())
        self.check("ftl artifact rides a file",
                   carried == artifact and carried["record"]["vessel_id"] == bravo_vessel,
                   f"{path.name} round-trips (departed_at={depart:.0f}s)")
        marker = wait_for(
            "departure marker on server 1",
            lambda: next((r for r in ferry.records()
                          if r["vessel_id"] == bravo_vessel
                          and r.get("fate") == "departed"), None),
            a.timeout,
        )
        self.check("ftl departure marker", marker.get("authority") is None,
                   f"fate=departed, unheld, stamped {marker.get('stamp', 0):.0f}s")
        gone = wait_for(
            "alpha's ghost of the traveled craft despawns past the departure",
            lambda: self.peer(a.bus_a, bravo_vessel) is None,
            a.timeout,
        )
        self.check("ftl ghost despawns past departure", gone is True or gone,
                   "alpha's peers row dropped once its clock passed the stamp")
        ferry2 = Ferry(a.server2_port, "ferry2", a.token, content)
        ferry2.call("/anchor", {"universe_time": depart + 10.0, "rate": 1.0})
        ferry2.call("/import", json.dumps(carried))
        arrived = wait_for(
            "arrival held in universe 2",
            lambda: next((r for r in ferry2.records()
                          if r["vessel_id"] == bravo_vessel
                          and r.get("authority") == ferry2.session_id), None),
            a.timeout,
        )
        self.check("ftl arrival in universe 2",
                   arrived.get("name") == carried["record"]["name"],
                   f"{arrived.get('name')!r} id-stable, held by ferry2")
        self.snapshot("a6-ftl", ports)
        self.screenshot("alpha-post-ftl", a.bus_a)
        return self.verdict()


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--server-port", type=int, default=8791)
    ap.add_argument("--server2-port", type=int, default=8792,
                    help="the second universe server (the A6 FTL destination)")
    ap.add_argument("--bus-a", type=int, default=8788)
    ap.add_argument("--bus-b", type=int, default=8789)
    ap.add_argument("--token", default="mp-e2e")
    ap.add_argument("--warp", type=float, default=8.0)
    ap.add_argument("--warp-seconds", type=float, default=10.0,
                    help="real seconds to hold the warp (divergence window)")
    ap.add_argument("--timeout", type=float, default=120.0,
                    help="per-wait timeout (readiness, detach, join)")
    ap.add_argument("--out", default=f"tmp/mp_e2e/{time.strftime('%Y%m%d-%H%M%S')}",
                    help="evidence dir (relative to the repo root)")
    ap.add_argument("--keep", action="store_true",
                    help="leave server + instances running after the verdict "
                         "(take over the windows: F9 = subspace panel, J = join)")
    args = ap.parse_args()

    h = Harness(args)
    code = 1
    try:
        code = h.run()
    except (TimeoutError, subprocess.CalledProcessError, OSError) as e:
        print(f"\nFATAL: {e}\n  child logs are in {h.out}")
        code = 1
    finally:
        if args.keep:
            print("\n--keep: everything left running. The windows are yours — "
                  "F9 opens the subspace panel, J joins nearest-ahead. "
                  f"Kill pids: {[p.pid for _, p, _ in h.children]}")
        else:
            print("== teardown ==")
            h.teardown()
    sys.exit(code)


if __name__ == "__main__":
    main()
