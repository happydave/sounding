#!/usr/bin/env python3
"""Multiplayer end-to-end harness (WIs 1205, 1222, 1333): M2+M3+M4, one command.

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
- M4 "shared active engagement" (A7-A12, WI 1333): both instances relaunch
  fresh (bravo's craft left in A6) and the trailing one joins the other's
  subspace on the pad;
  both launch from the pad and an
  engagement forms by proximity under the server's bundled adjudicator; each
  bus sees the other craft move live; the launch overlap is judged as one
  contact verdict, identical on both buses and applied by each holder; the
  bundled adjudicator is killed and the engagement dissolves on its loss, then
  a replacement re-forms it; finally bravo's process is suspended until alpha's
  clock has run 3.5 s ahead — a sim that cannot keep up — and bravo is demoted
  into a fresh subspace while alpha's engagement dissolves. Membership events
  are read from the `engagement_events` telemetry log.

Screenshots and registry snapshots land in an evidence directory; the verdict
is one line per assertion and a nonzero exit on any failure.

This automates the *choreography* of the milestone gates; the acceptance
judgment stays human. Run with --keep to leave everything up afterwards and
take over the windows yourself (F9 = subspace panel, J = join): after the M4
legs, --keep relaunches both instances fresh on the pad in one subspace with
an adjudicator running, ready to fly one craft into the other.

Needs a display. On a machine without one, run under a virtual one, e.g.
`Xvfb :93 &` then `DISPLAY=:93 python3 dev/mp_e2e.py ...`. The same display
with `VK_ICD_FILENAMES=/usr/share/vulkan/icd.d/lvp_icd.json` and `taskset -c
<two cores>` runs the instances on the CPU renderer at about a third of wall
speed — the throttled environment the drift budget must tolerate.

Stdlib only. Processes are signalled by pid — never by name: the children
this harness starts, and the adjudicator each server reports spawning (its
pid read from the server's own log and checked against /proc before use).
"""

import argparse
import functools
import json
import os
import re
import signal
import socket
import subprocess
import sys
import time
import urllib.error
import urllib.request
import zlib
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


def port_in_use(port):
    """True when something already accepts connections on 127.0.0.1:port."""
    try:
        with socket.create_connection(("127.0.0.1", port), timeout=0.5):
            return True
    except OSError:
        return False


class ChildExited(Exception):
    """A child this harness started has exited while it was being waited on."""


class PortTaken(Exception):
    """A port this harness must bind is already in use: a stale server or
    instance would otherwise answer the waits meant for this run's children."""


def cmdline(pid):
    """The process's command line (empty when it is gone)."""
    try:
        with open(f"/proc/{pid}/cmdline", "rb") as f:
            return f.read().replace(b"\0", b" ").decode(errors="replace")
    except OSError:
        return ""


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


PNG_SIGNATURE = b"\x89PNG\r\n\x1a\n"


def png_whole(data):
    """True when data is a PNG written to the end: the signature, then chunks whose CRCs match,
    ending with IEND exactly at the end of data. Bevy's `save_to_disk` creates the file before it
    encodes, so a capture that exists can still be empty or a prefix of the image."""
    if not data.startswith(PNG_SIGNATURE):
        return False
    pos = len(PNG_SIGNATURE)
    while pos + 12 <= len(data):
        length = int.from_bytes(data[pos:pos + 4], "big")
        end = pos + 12 + length
        if end > len(data):
            return False
        kind = data[pos + 4:pos + 8]
        crc = int.from_bytes(data[end - 4:end], "big")
        if zlib.crc32(data[pos + 4:end - 4]) != crc:
            return False
        if kind == b"IEND":
            return end == len(data)
        pos = end
    return False


def copy_whole_png(src, dest, timeout, interval=0.1):
    """Poll src until its bytes are a whole PNG, then write exactly those bytes to dest. Raises
    TimeoutError, leaving dest unwritten, when src never becomes whole."""

    def whole():
        data = Path(src).read_bytes()
        return data if png_whole(data) else None

    Path(dest).write_bytes(wait_for(f"a whole PNG at {src}", whole, timeout, interval))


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


class Watcher:
    """A plain protocol-v4 session that reads the server's registry and
    status (WI 1333). Re-handshakes when its lease has lapsed."""

    def __init__(self, port, token, content):
        self.port, self.invite, self.content = port, token, content
        self.handshake()

    def handshake(self):
        resp = json.loads(http(self.port, "/handshake", {
            "protocol_version": 4,
            "invite_token": self.invite,
            "player": "watcher",
            "content_identity": self.content,
        }))
        self.token = resp["session_token"]
        self.push_port = resp.get("push_port")

    def get(self, path):
        url = f"http://127.0.0.1:{self.port}{path}"
        for attempt in (1, 2):
            req = urllib.request.Request(url, headers={"x-session-token": self.token})
            try:
                with urllib.request.urlopen(req, timeout=5.0) as resp:
                    return json.loads(resp.read().decode())
            except urllib.error.HTTPError as e:
                if e.code != 401 or attempt == 2:
                    raise
                self.handshake()  # the watcher's own lease lapsed between reads

    def adjudicators(self):
        return [s for s in self.get("/registry")["sessions"] if s.get("adjudicator")]

    def push(self):
        return self.get("/status")["push"]


class Harness:
    # Seconds a capture has to become a whole PNG before it is reported not captured.
    shot_timeout = 15.0

    def __init__(self, args):
        self.args = args
        self.out = REPO_ROOT / args.out if not Path(args.out).is_absolute() else Path(args.out)
        self.out.mkdir(parents=True, exist_ok=True)
        self.children = []  # (name, Popen, log file handle)
        self.checks = []  # (name, ok, detail)
        # Adjudicators the servers spawned: (server name, pid, server port).
        self.adjudicators = []
        # Pids this harness has SIGSTOPped and not yet resumed.
        self.stopped = set()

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

    def alive(self, name, proc):
        """Raises ChildExited when `proc` is gone — a wait on it can no
        longer be met by it, and must not be met by some other process."""
        if proc.poll() is not None:
            raise ChildExited(f"{name} (pid {proc.pid}) exited with {proc.returncode} "
                              f"— see {self.out / (name + '.log')}")
        return True

    def bundled_adjudicator(self, name, port):
        """Records the adjudicator a server reports spawning: its pid from
        the server's own log line, checked against /proc."""
        log = self.out / f"{name}.log"
        m = wait_for(f"{name}'s adjudicator spawn line",
                     lambda: re.search(r"adjudicator: spawned .* \(pid (\d+)\)",
                                       log.read_text()), 30)
        pid = int(m.group(1))
        if self.adjudicator_ok(pid, port):
            self.adjudicators.append((name, pid, port))
            print(f"  {name}'s adjudicator: pid {pid}")
        return pid

    @staticmethod
    def adjudicator_ok(pid, port):
        """The pid is still that server's adjudicator child."""
        cmd = cmdline(pid)
        return ("sounding_participant" in cmd and "--adjudicate" in cmd
                and f"127.0.0.1:{port}" in cmd)

    def relaunch(self, name, bus, label):
        """Stops the instance `name` (its recorded pid) and starts a fresh one
        on the same bus: a fresh session and a fresh vessel."""
        old = next(p for n, p, _ in reversed(self.children) if n == name)
        if old.poll() is None:
            old.send_signal(signal.SIGTERM)
            try:
                old.wait(timeout=15)
            except subprocess.TimeoutExpired:
                old.kill()
                old.wait(timeout=5)
        wait_for(f"{name}'s bus port released", lambda: not port_in_use(bus), 30)
        proc = self.spawn_instance(name, bus, label)
        return proc

    def spawn_instance(self, player, bus, log_name=None):
        a = self.args
        proc = self.spawn(log_name or player, ["cargo", "run", "-p", "sounding", "--", "play"], {
            "SOUNDING_BUS_PORT": str(bus),
            "SOUNDING_SERVER": f"http://127.0.0.1:{a.server_port}",
            "SOUNDING_INVITE": a.token,
            "SOUNDING_PLAYER": player,
        })
        # Children are found by their player name for relaunch/stall.
        self.children[-1] = (player, proc, self.children[-1][2])
        label = log_name or player
        wait_for(f"{player} bus",
                 lambda: self.alive(label, proc) and listening(bus), a.timeout)
        wait_for(f"{player} net link (subspaces block)",
                 lambda: self.alive(label, proc) and self.subspaces(bus), a.timeout)
        return proc

    def teardown(self):
        for pid in list(self.stopped):
            try:
                os.kill(pid, signal.SIGCONT)  # a failure mid-stall must not strand it
            except OSError:
                pass
        self.stopped.clear()
        for name, proc, log in reversed(self.children):
            if proc.poll() is None:
                proc.send_signal(signal.SIGTERM)
        for name, pid, port in self.adjudicators:
            if self.adjudicator_ok(pid, port):
                os.kill(pid, signal.SIGTERM)
        deadline = time.monotonic() + 10
        for name, proc, log in self.children:
            while proc.poll() is None and time.monotonic() < deadline:
                time.sleep(0.2)
            if proc.poll() is None:
                proc.kill()
            log.close()
        for name, pid, port in self.adjudicators:
            while self.adjudicator_ok(pid, port) and time.monotonic() < deadline:
                time.sleep(0.2)
            if self.adjudicator_ok(pid, port):
                os.kill(pid, signal.SIGKILL)
        print("  all children down")

    def pids(self):
        own = [p.pid for _, p, _ in self.children if p.poll() is None]
        adj = [pid for _, pid, port in self.adjudicators if self.adjudicator_ok(pid, port)]
        return own + adj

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

    def engagement(self, port):
        return self.telemetry(port).get("engagement")

    def member(self, port, player):
        e = self.engagement(port)
        if not e:
            return None
        return next((m for m in e.get("members", []) if m.get("player") == player), None)

    def last_verdict(self, port):
        return (self.engagement(port) or {}).get("last_verdict")

    def events(self, port, needle):
        """How many lines of the bus's membership-event log contain `needle`."""
        log = self.telemetry(port).get("engagement_events") or []
        return sum(1 for line in log if needle in line)

    def elapsed(self, port):
        return (self.telemetry(port).get("scenario") or {}).get("elapsed")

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
            dest = self.out / f"{name}.png"
            copy_whole_png(reply["path"], dest, self.shot_timeout)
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

    def preflight(self):
        a = self.args
        wanted = {
            "server": a.server_port, "server push": a.push_port,
            "server2": a.server2_port, "server2 push": a.server2_port + 1,
            "alpha bus": a.bus_a, "bravo bus": a.bus_b,
        }
        if len(set(wanted.values())) != len(wanted):
            raise PortTaken(f"two roles share a port: {wanted}")
        taken = [f"{role} {port}" for role, port in wanted.items() if port_in_use(port)]
        if taken:
            raise PortTaken(f"already in use: {', '.join(taken)} — stop whatever holds "
                            "them, or pick other ports (--server-port, --push-port, "
                            "--server2-port, --bus-a, --bus-b)")

    def run(self):
        a = self.args
        ports = {"alpha": a.bus_a, "bravo": a.bus_b}
        self.preflight()

        print("== build ==")
        # sounding_netclient too: the server spawns the sounding_participant
        # binary beside itself as its bundled adjudicator.
        subprocess.run(
            ["cargo", "build", "-p", "sounding", "-p", "sounding_server",
             "-p", "sounding_netclient"],
            cwd=REPO_ROOT, check=True,
        )

        print("== launch ==")
        server = self.spawn("server", [
            "cargo", "run", "-p", "sounding_server", "--",
            "--invite-token", a.token, "--addr", f"127.0.0.1:{a.server_port}",
            "--push-addr", f"127.0.0.1:{a.push_port}",
        ])
        wait_for("server HTTP",
                 lambda: self.alive("server", server) and listening(a.server_port), a.timeout)
        bundled = self.bundled_adjudicator("server", a.server_port)

        for name, bus in ports.items():
            self.spawn_instance(name, bus)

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
        # Bravo's emptied singleton must leave the registry. The bundled
        # adjudicator idles in a subspace of its own, so other rows remain.
        emptied = pre["subspace_id"]
        lone = wait_for(
            "bravo's emptied singleton gone from the registry on both",
            lambda: all(self.subspaces(b) and self.row(b, emptied) is None
                        for b in ports.values()),
            a.timeout,
        )
        self.check("emptied singleton dropped", lone,
                   f"{emptied[:8]} gone on both buses; rows now "
                   f"{[r.get('members') for r in self.subspaces(a.bus_a)]}")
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
        server2 = self.spawn("server2", [
            "cargo", "run", "-p", "sounding_server", "--",
            "--invite-token", a.token, "--addr", f"127.0.0.1:{a.server2_port}",
            "--push-addr", f"127.0.0.1:{a.server2_port + 1}",
        ])
        wait_for("server2 HTTP",
                 lambda: self.alive("server2", server2) and listening(a.server2_port),
                 a.timeout)
        self.bundled_adjudicator("server2", a.server2_port)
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

        self.m4(ports, content, bundled)
        return self.verdict()

    # -- M4: shared active engagement (WI 1333) ------------------------------

    def m4(self, ports, content, bundled):
        a = self.args
        watcher = Watcher(a.server_port, a.token, content)

        print("== A7 M4 setup: the bundled adjudicator; a fresh pair in one subspace ==")
        self.check("push channel advertised at handshake", watcher.push_port == a.push_port,
                   f"push_port={watcher.push_port}")
        adj = wait_for("the bundled adjudicator registered",
                       lambda: next(iter(watcher.adjudicators()), None), a.timeout)
        self.check("bundled adjudicator registered", adj,
                   f"session {adj['id'][:8]} (pid {bundled}, spawned by the server)")
        # Bravo's craft departed to universe 2 in A6, so it holds nothing to
        # fly: a fresh instance is a fresh session and a fresh vessel. Alpha
        # is relaunched too: a shared subspace's clock is its anchor, so a
        # member whose sim ran below wall speed through A3-A6 trails it — on a
        # throttled machine by over a minute — and a fresh joiner, landing on
        # the anchor's time, would sit in that member's future, its records
        # invisible. A fresh alpha is a singleton, which the heartbeat keeps
        # on its anchor until bravo joins.
        self.relaunch("alpha", a.bus_a, "alpha-m4")
        self.lead_by(a.bus_a)
        self.relaunch("bravo", a.bus_b, "bravo-m4")
        joiner, target = self.pair_up()
        self.check("a fresh pair shares one subspace", True,
                   f"alpha and bravo relaunched; {joiner} joined {target[:8]}, both on the pad")

        print("== A8 an engagement forms by proximity ==")
        for bus in ports.values():
            http(bus, "/command", {"SetThrottle": 1.0})
        for name, bus in ports.items():
            wait_for(f"{name} airborne",
                     lambda b=bus: (self.telemetry(b).get("scenario") or {}).get("airborne"),
                     a.timeout)
        e_a = wait_for("alpha engaged with bravo's presence",
                       lambda: (m := self.member(a.bus_a, "bravo")) and m.get("presence")
                       and self.engagement(a.bus_a), a.timeout)
        e_b = wait_for("bravo engaged with alpha's presence",
                       lambda: (m := self.member(a.bus_b, "alpha")) and m.get("presence")
                       and self.engagement(a.bus_b), a.timeout)
        self.check("one engagement on both buses",
                   e_a["engagement_id"] == e_b["engagement_id"] and
                   e_a["adjudicator_present"] and len(e_a["members"]) == 2,
                   f"{e_a['engagement_id'][:8]} · adjudicated · {len(e_a['members'])} members")
        reg = watcher.get("/registry")
        hosts = [s for s in reg["sessions"] if s.get("adjudicator")
                 and s.get("subspace_id") == e_a["subspace_id"]]
        self.check("the adjudicator moved into the shared subspace", len(hosts) == 1,
                   f"{len(hosts)} adjudicator session(s) in {e_a['subspace_id'][:8]}")
        self.snapshot("m4-engaged", ports)
        self.screenshot("alpha-engaged", a.bus_a)
        self.screenshot("bravo-engaged", a.bus_b)

        print("== A9 motion observed live from both buses ==")
        t1 = time.monotonic()
        pa1 = self.member(a.bus_a, "bravo")["position"]
        pb1 = self.member(a.bus_b, "alpha")["position"]
        ea1, eb1 = self.elapsed(a.bus_a), self.elapsed(a.bus_b)
        time.sleep(1.5)  # the observation window (a duration, not a wait for a state)
        pa2 = self.member(a.bus_a, "bravo")["position"]
        pb2 = self.member(a.bus_b, "alpha")["position"]
        ea2, eb2 = self.elapsed(a.bus_a), self.elapsed(a.bus_b)
        wall = time.monotonic() - t1
        dist = lambda p, q: sum((x - y) ** 2 for x, y in zip(p, q)) ** 0.5  # noqa: E731
        rates = f"sim rates alpha {(ea2 - ea1) / wall:.2f}x, bravo {(eb2 - eb1) / wall:.2f}x wall"
        self.check("alpha sees bravo's presence move", dist(pa1, pa2) > 1.0,
                   f"{dist(pa1, pa2):.1f} m in {wall:.1f} s ({rates})")
        self.check("bravo sees alpha's presence move", dist(pb1, pb2) > 1.0,
                   f"{dist(pb1, pb2):.1f} m in {wall:.1f} s")
        drifts = [(self.engagement(b) or {}).get("drift_s") for b in ports.values()]
        self.check("engagement-relative lag measured, under the budget",
                   all(d is not None and abs(d) < 2.0 for d in drifts),
                   f"drift_s alpha={drifts[0]} bravo={drifts[1]}")
        ours = self.ours(a.bus_a)
        self.check("subspaces block carries the engagement and member drift",
                   ours.get("engagement_id") == e_a["engagement_id"] and ours.get("member_drift"),
                   f"engagement_id={(ours.get('engagement_id') or '')[:8]} "
                   f"member_drift={ours.get('member_drift')}")

        print("== A10 a contact verdict lands on both buses ==")
        # The two craft leave the pad overlapping; independent physics gives
        # the overlap a closing component, which the adjudicator judges.
        va, vb = wait_for("a verdict on both buses",
                          lambda: (x := self.last_verdict(a.bus_a)) and
                          (y := self.last_verdict(a.bus_b)) and (x, y), a.timeout)
        self.check("one verdict, identical on both buses",
                   va["seq"] == vb["seq"] and va["universe_time"] == vb["universe_time"] and
                   va["impulse"] == vb["impulse"] and
                   sorted(va["vessels"]) == sorted(vb["vessels"]),
                   f"seq {va['seq']} at feed time {va['universe_time']:.2f}s, "
                   f"impulse {va['impulse']:.0f} N·s")
        self.check("each holder applied its own outcome",
                   va["applied_to_us"] and vb["applied_to_us"] and
                   abs(va["delta_v_mps"] - vb["delta_v_mps"]) < 1e-6,
                   f"|Δv| alpha={va['delta_v_mps']:.4f} bravo={vb['delta_v_mps']:.4f} m/s "
                   "(equal masses)")
        # `destroyed` appears once the holder's director has settled the impact.
        sa, sb = wait_for("the survive/destroy answer on both buses",
                          lambda: (x := self.last_verdict(a.bus_a)) and
                          (y := self.last_verdict(a.bus_b)) and
                          x.get("destroyed") is not None and
                          y.get("destroyed") is not None and (x, y), a.timeout)
        self.check("the overlap destroys neither craft",
                   sa["destroyed"] is False and sb["destroyed"] is False,
                   "destroyed=false on both (the stress proxy held)")
        relayed = watcher.push()["verdicts_relayed"]
        self.check("the server relayed exactly one verdict", relayed == 1,
                   f"verdicts_relayed={relayed}")
        worst = relayed
        until = time.monotonic() + a.quiet
        while time.monotonic() < until:  # the latch window (a duration)
            worst = max(worst, watcher.push()["verdicts_relayed"])
            time.sleep(0.5)
        self.check("no further verdict while the pair stays together", worst == relayed,
                   f"verdicts_relayed held at {worst} for {a.quiet:.0f}s")
        self.snapshot("m4-verdict", ports)
        self.screenshot("alpha-verdict", a.bus_a)

        print("== A11 losing the adjudicator dissolves; a replacement re-forms ==")
        lost = "dissolved — adjudicator"
        base = {n: self.events(b, lost) for n, b in ports.items()}
        old_id = self.engagement(a.bus_a)["engagement_id"]
        if not self.adjudicator_ok(bundled, a.server_port):
            raise ChildExited(f"the bundled adjudicator (pid {bundled}) is not running")
        os.kill(bundled, signal.SIGTERM)
        wait_for("the adjudicator-loss dissolve on both buses (its lease lapses)",
                 lambda: all(self.events(b, lost) > base[n] for n, b in ports.items()) and
                 all(self.engagement(b) is None for b in ports.values()), a.timeout)
        after = watcher.push()["verdicts_relayed"]
        self.check("adjudicator loss dissolves the engagement", after == worst,
                   f"'{lost} lease expired' on both buses, engagement cleared, "
                   f"no improvised verdict (relayed {after})")
        self.spawn("adjudicator2", [
            "cargo", "run", "-p", "sounding_netclient", "--bin", "sounding_participant", "--",
            "--adjudicate", "--server", f"http://127.0.0.1:{a.server_port}",
            "--invite", a.token, "--exit-on-disconnect", "10",
        ])
        re_a = wait_for("a new engagement on both buses",
                        lambda: (x := self.engagement(a.bus_a)) and
                        (y := self.engagement(a.bus_b)) and
                        x["engagement_id"] == y["engagement_id"] != old_id and x, a.timeout)
        self.check("a replacement adjudicator re-forms the engagement", True,
                   f"{old_id[:8]} -> {re_a['engagement_id'][:8]}")
        self.snapshot("m4-reformed", ports)

        print("== A12 demotion: bravo's sim falls behind ==")
        bravo = next(p for n, p, _ in reversed(self.children) if n == "bravo")
        self.alive("bravo-m4", bravo)
        before = self.ours(a.bus_b)["subspace_id"]
        demoted = self.events(a.bus_b, "demoted")
        heard = self.events(a.bus_a, "demoted: over the drift budget")
        dissolved = self.events(a.bus_a, "dissolved")
        t_alpha = self.elapsed(a.bus_a)
        # Suspend bravo until alpha's clock has run 3.5 s on (a condition, so
        # the stall scales with the instances' rate): bravo's sim cannot catch
        # up afterwards (its frame delta is clamped), so it reports ~3.5 s
        # behind its peer — over the 2 s budget, under the adjudicator's 5 s
        # feed timeout.
        stall_start = time.monotonic()
        self.stopped.add(bravo.pid)
        os.kill(bravo.pid, signal.SIGSTOP)
        try:
            wait_for(f"alpha's clock {a.stall:g} s past bravo's stall",
                     lambda: self.elapsed(a.bus_a) - t_alpha >= a.stall, a.timeout)
        finally:
            os.kill(bravo.pid, signal.SIGCONT)
            self.stopped.discard(bravo.pid)
        stall = time.monotonic() - stall_start
        line = wait_for("bravo's demoted event",
                        lambda: self.events(a.bus_b, "demoted") > demoted and
                        next(ln for ln in self.telemetry(a.bus_b)["engagement_events"][::-1]
                             if ln.startswith("demoted")), a.timeout)
        self.check("bravo demoted over the drift budget", "drift budget" in line,
                   f"'{line}' after a {stall:.1f} s stall")
        fresh = wait_for("bravo's own fresh singleton subspace",
                         lambda: (r := self.ours(a.bus_b)) and r["subspace_id"] != before and
                         r.get("members") == ["bravo"] and r, a.timeout)
        self.check("demotion force-detaches into a fresh subspace", True,
                   f"{before[:8]} -> {fresh['subspace_id'][:8]} (members {fresh['members']})")
        wait_for("alpha hears the demotion and the dissolve",
                 lambda: self.events(a.bus_a, "demoted: over the drift budget") > heard and
                 self.events(a.bus_a, "dissolved") > dissolved, a.timeout)
        engagements = wait_for("no engagement on the server",
                               lambda: watcher.get("/status")["engagements"] == 0 and "0",
                               a.timeout)
        self.check("the engagement dissolves below two", engagements == "0",
                   "alpha's log: left (demoted) + dissolved; server engagements=0")
        self.snapshot("m4-demoted", ports)
        self.screenshot("bravo-demoted", a.bus_b)

    def lead_by(self, bus, seconds=5.0):
        """Waits until the instance on `bus` has flown `seconds` of its own
        clock, so an instance started after it trails by at least that much.
        A singleton's server-derived time floats ahead of a below-wall-speed
        sim between heartbeat re-anchors (about a second on a throttled
        machine), so two fresh clocks closer than that can order either way
        at the server and refuse a join."""
        wait_for(f"{seconds:g} s on the first instance's clock",
                 lambda: (self.elapsed(bus) or 0.0) >= seconds, self.args.timeout)

    def pair_up(self):
        """Joins the fresh instance whose clock trails into the other's
        subspace (a join is forward-only, and which of two fresh instances
        leads depends on how fast each loaded), then waits for the joiner's
        own row to land there. Returns (joiner, target subspace id)."""
        a = self.args
        buses = {"alpha": a.bus_a, "bravo": a.bus_b}

        def leader():
            rows = {n: self.ours(b) for n, b in buses.items()}
            if not all(rows.values()):
                return None
            times = {n: self.row(a.bus_a, r["subspace_id"]) for n, r in rows.items()}
            if not all(t and t.get("universe_time") is not None for t in times.values()):
                return None
            gap = times["alpha"]["universe_time"] - times["bravo"]["universe_time"]
            if abs(gap) < 2.0:
                return None  # too close to call at the server (see lead_by)
            return ("alpha", "bravo") if gap > 0 else ("bravo", "alpha")

        lead, joiner = wait_for("one fresh instance's clock 2 s ahead of the other",
                                leader, a.timeout)
        target = self.ours(buses[lead])["subspace_id"]
        http(buses[joiner], "/debug", {"join_subspace": {"subspace_id": target}})
        # The joiner's *own* row moving is the signal (a relaunched instance's
        # old session stays a member until its lease lapses).
        wait_for(f"{joiner}'s ours row is {lead}'s subspace",
                 lambda: (r := self.ours(buses[joiner])) and r["subspace_id"] == target and
                 {"alpha", "bravo"} <= set(r.get("members") or []), a.timeout)
        return joiner, target

    def handover(self):
        """--keep after the M4 legs: two fresh instances on the pad in one
        subspace, an adjudicator registered — the owner's hand flight."""
        a = self.args
        print("== handover: fresh instances for the owner ==")
        self.relaunch("alpha", a.bus_a, "alpha-handover")
        self.lead_by(a.bus_a)
        self.relaunch("bravo", a.bus_b, "bravo-handover")
        joiner, target = self.pair_up()
        print(f"  ready: both craft on the pad in subspace {target[:8]} ({joiner} joined), "
              "adjudicator running")


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--server-port", type=int, default=8791)
    ap.add_argument("--push-port", type=int, default=8792,
                    help="the first server's push channel (WebSocket)")
    ap.add_argument("--server2-port", type=int, default=8793,
                    help="the second universe server (the A6 FTL destination); "
                         "its push channel takes the next port")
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
    ap.add_argument("--quiet", type=float, default=10.0,
                    help="seconds A10 watches for a second verdict (the latch)")
    ap.add_argument("--stall", type=float, default=3.5,
                    help="A12: how far alpha's clock runs while bravo is suspended")
    ap.add_argument("--keep", action="store_true",
                    help="leave server + instances running after the verdict "
                         "(take over the windows: F9 = subspace panel, J = join)")
    args = ap.parse_args()

    h = Harness(args)
    code = 1
    completed = False
    try:
        code = h.run()
        completed = True
    except (TimeoutError, subprocess.CalledProcessError, OSError,
            ChildExited, PortTaken) as e:
        print(f"\nFATAL: {e}\n  child logs are in {h.out}")
        # The state the failed wait judged, so diagnosing it needs no re-run.
        try:
            h.snapshot("fatal", {"alpha": args.bus_a, "bravo": args.bus_b})
        except OSError:
            pass
        code = 1
    finally:
        if args.keep:
            if completed:
                try:
                    h.handover()
                except (TimeoutError, OSError, ChildExited) as e:
                    print(f"  WARNING: handover incomplete ({e}) — the windows are as they are")
            print("\n--keep: everything left running. The windows are yours — "
                  "F9 opens the subspace panel (ENGAGEMENT section), J joins nearest-ahead, "
                  "Z full throttle, X cut throttle. "
                  f"Kill pids: {h.pids()}")
        else:
            print("== teardown ==")
            h.teardown()
    sys.exit(code)


if __name__ == "__main__":
    main()
