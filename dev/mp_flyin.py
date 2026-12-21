#!/usr/bin/env python3
"""Scripted two-instance fly-in (WI 3326): one `play` craft flown into another by keys alone.

Launches the universe server (with its bundled adjudicator) and two `play` instances in capture
mode (off-screen, a fixed 60 frames a second), pairs them into one subspace, and flies both craft
through each instance's `POST /input`, the keys a player presses:

- alpha, the target, launches and holds a point beside the pad;
- bravo, the pilot, launches, finds alpha through its own engagement block and target view, and
  flies into it using what its cockpit block shows: its own pose and the marker's position, range
  and closing speed.

It passes when one contact verdict lands on both buses, identical and applied by each holder,
bravo's marker agrees with both craft's own telemetry, and each flown craft holds its retreat point
under the guidance's cap at the end of the after phase. Screenshots of both windows at finding the
craft, approach, impact and after go into a labelled sheet. One line per assertion; exit 0 on a
pass, 1 on a failed assertion or wait, 2 when a precondition refused the run.

Runs on a host with a GPU the instances can render on, from built binaries: `--bin-dir` holds
`sounding` (built with `--features dev`, for `/input`), `sounding_server` and
`sounding_participant`; `--tree` is the source tree they were built from.

Stdlib only, apart from Pillow for the sheet. Processes are signalled by their recorded pids.
"""

import argparse
import functools
import hashlib
import json
import math
import os
import platform
import re
import subprocess
import sys
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
from dataclasses import dataclass
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import mp_e2e  # noqa: E402

print = functools.partial(print, flush=True)

# Surface gravity, m/s²: μ / R² of the game's Earth-like body (`CentralBody::EARTHLIKE`).
G = 3.986e14 / 6_360_000.0 ** 2
FRAME_S = 1.0 / 60.0
CONTENT = "scenario:play:Play — fly by hand"
POINTS = ("finding", "approach", "impact", "after")
POINT_TITLES = {"finding": "finding the craft", "approach": "approach", "impact": "impact",
                "after": "after"}


class Refused(Exception):
    """A precondition refused the run (exit 2)."""


class FlyInFailure(Exception):
    """A wait or a limit failed the run (exit 1)."""


def exit_code(exc):
    """The exit status for the exception that ended a run (None: it passed its assertions)."""
    if exc is None:
        return 0
    if isinstance(exc, (Refused, mp_e2e.PortTaken)):
        return 2
    return 1


# -- vectors and quaternions ([x, y, z], [x, y, z, w]) -------------------------------------------

def add(a, b):
    return [a[0] + b[0], a[1] + b[1], a[2] + b[2]]


def sub(a, b):
    return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]


def scale(a, k):
    return [a[0] * k, a[1] * k, a[2] * k]


def dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def norm(a):
    return math.sqrt(dot(a, a))


def unit(a):
    n = norm(a)
    return scale(a, 1.0 / n) if n > 0 else [0.0, 0.0, 0.0]


def qconj(q):
    return [-q[0], -q[1], -q[2], q[3]]


def qmul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return [aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz]


def qrot(q, v):
    """`v` rotated by the unit quaternion `q`."""
    p = qmul(qmul(q, [v[0], v[1], v[2], 0.0]), qconj(q))
    return p[:3]


def nose(q):
    """The craft's nose (body +Y) in the world."""
    return qrot(q, [0.0, 1.0, 0.0])


# -- the pilot ------------------------------------------------------------------------------------

@dataclass
class Gains:
    # Guidance: desired velocity = kp·error (capped) + the aim's velocity; desired acceleration =
    # kv·(desired − actual velocity), horizontal part capped at tilt_max_deg.
    kp: float = 0.2
    v_max_h: float = 3.0
    v_max_v: float = 3.0
    kv: float = 0.5
    a_max_v: float = 3.0
    tilt_max_deg: float = 8.0
    # While recovering from the contact: the braking tilt, and the lean past which the throttle is
    # cut to the vertical component of the thrust the guidance wants. There is no cut while the craft
    # descends faster than v_max_v, so a craft already sinking is not throttled back further, and none
    # on a step that presses a doublet, which can last 2 * recover_hold_s.
    recover_tilt_deg: float = 10.0
    cut_lean_deg: float = 20.0
    # Attitude: the angular acceleration a held W/S/A/D key gives (rad/s², measured live), the
    # smallest error worth a key, the longest hold per step (recover_hold_s while the craft
    # recovers from the contact, max_hold_s otherwise), and the settle a key waits for: under
    # settle_omega, or settle_max_s after the last doublet, but never while faster than spin_omega.
    # A doublet is released when the craft's turn differs from the doublet's own by more than
    # abort_tolerance of the doublet's rate plus abort_margin.
    alpha: float = 0.257
    min_angle_deg: float = 0.15
    max_hold_s: float = 0.6
    recover_hold_s: float = 1.2
    settle_omega: float = 0.01
    settle_s: float = 0.3
    settle_max_s: float = 2.0
    spin_omega: float = 0.05
    abort_tolerance: float = 0.5
    abort_margin: float = 0.1
    # Throttle: Shift/Ctrl ramp it at 1.0 a second.
    throttle_rate: float = 1.0
    throttle_deadband: float = 0.015
    max_throttle_hold_s: float = 0.4
    hover0: float = 0.62
    hover_ki: float = 0.03
    # Final approach: inside final_range_m the closing speed stays at or above closing_floor.
    final_range_m: float = 15.0
    closing_floor: float = 1.5


OPPOSITE = {"w": "s", "s": "w", "a": "d", "d": "a"}
ATTITUDE_KEYS = frozenset(OPPOSITE)
# The body axis each attitude key turns the craft about.
KEY_AXIS = {"w": (1.0, 0.0, 0.0), "s": (-1.0, 0.0, 0.0), "a": (0.0, 0.0, 1.0), "d": (0.0, 0.0, -1.0)}


def attitude_key(q, axis, omega, gains, settled=False, max_hold=None):
    """The attitude key that turns the nose toward `axis` (world) and its hold time `t`, or None.
    W/S turn about body +x/−x, A/D about body +z/−z; one axis per step, the one with the larger
    error, since a key released while another is held hands its axis back to SAS's old target. The
    turn is a doublet (`attitude_doublet`): `t` = √(θ/α). No key while the craft still turns faster
    than the settle rate, unless `settled` (the settle time has passed), and none while it turns
    faster than the spin rate: a doublet pressed into a swing leaves SAS a leaning target. `t` is
    capped at `max_hold`, `gains.max_hold_s` when it is None."""
    n = nose(q)
    c = cross(n, axis)
    s, cs = norm(c), dot(n, axis)
    angle = math.atan2(s, cs)
    if angle < math.radians(gains.min_angle_deg) or s == 0.0:
        return None
    if norm(omega) > gains.spin_omega or (not settled and norm(omega) > gains.settle_omega):
        return None
    body = qrot(qconj(q), scale(c, angle / s))
    if abs(body[0]) >= abs(body[2]):
        key, theta = ("w" if body[0] > 0 else "s"), abs(body[0])
    else:
        key, theta = ("a" if body[2] > 0 else "d"), abs(body[2])
    if theta < math.radians(gains.min_angle_deg):
        return None
    hold = min(math.sqrt(theta / gains.alpha), gains.max_hold_s if max_hold is None else max_hold)
    return key, max(1, round(hold / FRAME_S)) * FRAME_S


def doublet_rate(key, tau, hold, gains):
    """The body-frame turn rate a doublet `(key, hold)` gives `tau` seconds after it began: α·τ up to
    `hold`, α·(2·hold − τ) down to zero at `2·hold`."""
    rate = gains.alpha * (tau if tau < hold else max(0.0, 2.0 * hold - tau))
    return scale(KEY_AXIS[key], rate)


def spin_abort(omega, q, key, tau, hold, gains):
    """True when the craft's turn `omega` (world) differs from the doublet's own by more than
    `abort_tolerance` of the doublet's rate plus `abort_margin`: something else turns it, and a key
    held now keeps SAS off that axis until its release re-captures whatever attitude the turn has
    reached. The tolerance covers an α off by half."""
    own = doublet_rate(key, tau, hold, gains)
    return norm(sub(omega, qrot(q, own))) > gains.abort_tolerance * norm(own) + gains.abort_margin


def attitude_doublet(key, hold):
    """The schedule `[(key, start, end)]` that turns by α·hold² and stops: the key for `hold`, then
    its opposite for `hold`. Released with the craft still, SAS Hold re-captures a still attitude
    rather than one it must swing back to."""
    return [(key, 0.0, hold), (OPPOSITE[key], hold, 2.0 * hold)]


def throttle_key(current, wanted, gains):
    """Shift (up) or Ctrl (down) held long enough to ramp the throttle to `wanted`, or None."""
    d = wanted - current
    if abs(d) < gains.throttle_deadband:
        return None
    hold = min(abs(d) / gains.throttle_rate, gains.max_throttle_hold_s)
    return ("shift" if d > 0 else "ctrl"), max(hold, FRAME_S)


def guidance(pos, vel, aim, aim_vel, gains, floor=False, tilt_deg=None):
    """The desired velocity and the thrust acceleration (gravity included) that flies toward `aim`,
    its horizontal part capped at `tilt_deg` (`gains.tilt_max_deg` when None)."""
    e = sub(aim, pos)
    eh = [e[0], 0.0, e[2]]
    vh = scale(eh, gains.kp)
    if norm(vh) > gains.v_max_h:
        vh = scale(unit(vh), gains.v_max_h)
    vy = max(-gains.v_max_v, min(gains.v_max_v, gains.kp * e[1]))
    v_des = add([vh[0], vy, vh[2]], aim_vel)
    if floor and norm(e) > 0.2:
        u = unit(e)
        closing = dot(sub(v_des, aim_vel), u)
        if closing < gains.closing_floor:
            v_des = add(v_des, scale(u, gains.closing_floor - closing))
    a = scale(sub(v_des, vel), gains.kv)
    ah = [a[0], 0.0, a[2]]
    a_max_h = G * math.tan(math.radians(gains.tilt_max_deg if tilt_deg is None else tilt_deg))
    if norm(ah) > a_max_h:
        ah = scale(unit(ah), a_max_h)
    ay = max(-gains.a_max_v, min(gains.a_max_v, a[1]))
    return v_des, [ah[0], ay + G, ah[2]]


class Pilot:
    """Decides, from one snapshot of its own bus, which keys to hold this step and for how long.
    While `recovering` (after the contact) a doublet may be held to `recover_hold_s`, the craft
    brakes at `recover_tilt_deg`, and a lean past `cut_lean_deg` cuts the throttle (`decide`)."""

    def __init__(self, gains=None):
        self.gains = gains or Gains()
        self.hover = self.gains.hover0
        self.last_t = None
        self.attitude_free_at = -math.inf
        self.settled_at = -math.inf
        self.hold = None
        self.last = None
        self.recovering = False

    def decide(self, snap, aim, aim_vel=(0.0, 0.0, 0.0), floor=False):
        """Keys as `[(key, start, end)]` in seconds from now; `snap` is the bus's telemetry (its
        `time` and `cockpit`). Keeps this step's guidance in `last`, and a doublet's half-length in
        `hold` (None when the step has none). The throttle is set once per step, so a cut holds
        until the step's keys are played out; a step that presses a doublet is not cut. The hover
        estimate is not integrated on a cut step or the step after it, whose snapshot shows the sink
        flown under the cut."""
        g = self.gains
        c = snap["cockpit"]
        t = snap["time"]
        pos, vel = c["position"], c["velocity"]
        tilt = g.recover_tilt_deg if self.recovering else None
        v_des, thrust = guidance(pos, vel, aim, list(aim_vel), g, floor, tilt)
        cos_lean = max(-1.0, min(1.0, nose(c["orientation"])[1]))
        lean = math.degrees(math.acos(cos_lean))
        attitude = None
        if t >= self.attitude_free_at:
            attitude = attitude_key(c["orientation"], unit(thrust), c["angular_velocity"], g,
                                    settled=t >= self.settled_at,
                                    max_hold=g.recover_hold_s if self.recovering else None)
        cut = (self.recovering and lean > g.cut_lean_deg and vel[1] >= -g.v_max_v
               and attitude is None)
        after_cut = bool(self.last and self.last["cut"])
        if self.last_t is not None and not cut and not after_cut:
            dt = max(0.0, min(1.0, t - self.last_t))
            self.hover = max(0.3, min(0.95, self.hover + g.hover_ki * (v_des[1] - vel[1]) * dt))
        self.last_t = t
        self.last = {"v_des": v_des, "thrust": thrust, "hover": self.hover, "lean": lean, "cut": cut}
        self.hold = None
        keys = []
        wanted = self.hover * norm(thrust) / G * (cos_lean if cut else 1.0)
        wanted = max(0.0, min(1.0, wanted))
        k = throttle_key(c["throttle"], wanted, g)
        if k:
            keys.append((k[0], 0.0, k[1]))
        if attitude is not None:
            keys += attitude_doublet(*attitude)
            self.hold = attitude[1]
            self.attitude_free_at = t + 2.0 * attitude[1] + g.settle_s
            self.settled_at = t + 2.0 * attitude[1] + g.settle_max_s
        return keys

    def on_abort(self, t):
        """A doublet released at sim time `t`: the attitude wait starts again from there."""
        self.attitude_free_at = t + self.gains.settle_s
        self.settled_at = t + self.gains.settle_max_s


# -- checks (pure) -------------------------------------------------------------------------------

def fmt_range(m):
    """The marker's range text (`peer_marker.rs`, `fmt_range`)."""
    if m < 1_000.0:
        return f"{m:.0f} m"
    if m < 100_000.0:
        return f"{m / 1_000.0:.2f} km"
    return f"{m / 1_000.0:.0f} km"


def fmt_closing(v):
    """The marker's closing text (`peer_marker.rs`, `fmt_closing`)."""
    if abs(v) < 0.5:
        return "steady"
    if v > 0.0:
        return f"closing {v:.0f} m/s"
    return f"opening {-v:.0f} m/s"


def range_line(rng, closing):
    return f"{fmt_range(rng)} · {fmt_closing(closing)}"


def truth(target_cockpit, target_elapsed, own_cockpit, own_elapsed):
    """The target's position carried to the own clock along its velocity, and the range and
    closing speed (positive while the gap shrinks) the own craft should see."""
    tp = add(target_cockpit["position"], scale(target_cockpit["velocity"], own_elapsed - target_elapsed))
    gap = sub(tp, own_cockpit["position"])
    rng = norm(gap)
    rel = sub(target_cockpit["velocity"], own_cockpit["velocity"])
    closing = -dot(gap, rel) / rng if rng > 0 else 0.0
    return {"position": tp, "range": rng, "closing": closing}


def marker_check(samples, bounds, min_samples=10):
    """(ok, detail) over the approach samples: each `{"row", "truth"}`, bounds `position`,
    `range` (m) and `closing` (m/s)."""
    if len(samples) < min_samples:
        return False, f"{len(samples)} samples, fewer than {min_samples}: nothing was compared"
    worst = {"position": 0.0, "range": 0.0, "closing": 0.0}
    for i, s in enumerate(samples):
        row, tr = s["row"], s["truth"]
        errs = {"position": norm(sub(row["position"], tr["position"])),
                "range": abs(row["range"] - tr["range"]),
                "closing": abs(row["closing"] - tr["closing"])}
        for k, v in errs.items():
            worst[k] = max(worst[k], v)
            if v > bounds[k]:
                return False, (f"sample {i}: {k} off by {v:.3f}, over the bound {bounds[k]} "
                               f"(marker {row[k]}, truth {tr[k]})")
    return True, (f"{len(samples)} samples; worst position {worst['position']:.3f} m, "
                  f"range {worst['range']:.3f} m, closing {worst['closing']:.3f} m/s")


def label_check(samples):
    """(ok, detail): each sample's marker label reads its own row's range and closing."""
    if not samples:
        return False, "no samples: nothing was compared"
    for i, s in enumerate(samples):
        row = s["row"]
        if row["label"] != range_line(row["range"], row["closing"]):
            return False, f"sample {i}: label {row['label']!r} does not read its row"
    return True, f"{len(samples)} labels read their rows"


def compare_verdicts(va, vb):
    """(ok, detail): the same verdict on both buses, applied by each holder."""
    if not va or not vb:
        return False, f"alpha={va} bravo={vb}"
    for field in ("seq", "universe_time", "impulse"):
        if va.get(field) != vb.get(field):
            return False, f"{field} differs: alpha {va.get(field)} bravo {vb.get(field)}"
    if sorted(va.get("vessels") or []) != sorted(vb.get("vessels") or []):
        return False, f"vessels differ: alpha {va.get('vessels')} bravo {vb.get('vessels')}"
    if not (va.get("applied_to_us") and vb.get("applied_to_us")):
        return False, (f"applied_to_us: alpha {va.get('applied_to_us')} "
                       f"bravo {vb.get('applied_to_us')}")
    return True, f"seq {va['seq']}, impulse {va['impulse']}, applied by both"


def one_contact(seqs_a, seqs_b, relayed):
    """(ok, detail): one verdict seq on each bus and one verdict relayed by the server."""
    ok = len(set(seqs_a)) == 1 and len(set(seqs_b)) == 1 and relayed == 1
    return ok, f"seqs alpha {sorted(set(seqs_a))} bravo {sorted(set(seqs_b))}, verdicts_relayed={relayed}"


def keys_only(requests, after, bus_ports):
    """(ok, detail): every POST the run sent to an instance's bus (`bus_ports`) after `after` (wall
    time) went to `/input`. The server's watcher posts its own handshakes; those steer nothing."""
    posts = [r for r in requests
             if r["t"] >= after and r["method"] == "POST" and r["port"] in bus_ports]
    others = [r for r in posts if r["path"] != "/input"]
    posts = len(posts)
    if not posts:
        return False, "no POST after the pairing: nothing steered"
    if others:
        return False, f"{len(others)} POSTs outside /input, first {others[0]['path']}"
    return True, f"{posts} POSTs after the pairing, all to /input"


def limit_reason(snap, propellant_floor):
    """Why a craft can no longer be flown, or None: propellant under the floor, or its powered
    assistance (SAS) offline."""
    c = snap.get("cockpit") or {}
    if c.get("propellant_kg") is not None and c["propellant_kg"] < propellant_floor:
        return f"propellant {c['propellant_kg']:.0f} kg below the {propellant_floor:.0f} kg floor"
    if (snap.get("active") or {}).get("assist_offline"):
        return "powered assistance offline (battery at its reserve): SAS is off"
    return None


def listener_pids(ss_text):
    """The pids `ss -ltnpH` lists as owning a listening socket."""
    return sorted({int(p) for p in re.findall(r"pid=(\d+)", ss_text)})


def check_ports(wanted, in_use=mp_e2e.port_in_use):
    """Refuses the run when two roles share a port or any port is already taken."""
    if len(set(wanted.values())) != len(wanted):
        raise Refused(f"two roles share a port: {wanted}")
    taken = [f"{role} {port}" for role, port in wanted.items() if in_use(port)]
    if taken:
        raise Refused(f"already in use: {', '.join(taken)}")


def check_listener(role, port, pid, ss_text):
    """Refuses the run unless `pid` is the process listening on `port`."""
    pids = listener_pids(ss_text)
    if pids != [pid]:
        raise Refused(f"{role} port {port} is held by pid(s) {pids}, not the launched pid {pid}")


def check_binaries(bin_dir):
    """Refuses the run when a binary it launches is missing from `bin_dir`."""
    for b in ("sounding", "sounding_server", "sounding_participant"):
        if not (Path(bin_dir) / b).is_file():
            raise Refused(f"{Path(bin_dir) / b} is missing")


def check_input_answer(player, code):
    """Refuses the run unless `/input` answered a bad key name with 400: a build without the dev
    feature answers 404, and one that took the key (no error, `code` None) is no check at all."""
    if code != 400:
        raise Refused(f"{player}'s /input answered {code} to a bad key name, not 400: not a dev build")


def check_sim_rate(rates, minimum):
    """Refuses the run when an instance's sim runs slower than `minimum` × wall speed."""
    slow = {b: r for b, r in rates.items() if r < minimum}
    if slow:
        raise Refused(f"sim slower than {minimum}x wall speed: {slow}")


def log_present(text):
    """(ok, detail) before `log_clean`: a missing or empty log shows nothing clean."""
    if not text.strip():
        return False, "the log is missing or empty"
    return True, f"{len(text.splitlines())} lines"


def log_clean(text):
    bad = [line for line in text.splitlines() if "Path not found" in line or "panicked" in line]
    return not bad, (bad[0][:200] if bad else "no `Path not found`, no `panicked`")


# -- the buses -----------------------------------------------------------------------------------

class RequestLog:
    """Every HTTP request this process sends between `install()` and `remove()`. It wraps urllib's
    `urlopen`, which `Bus`, `mp_e2e`'s helpers and its watcher all call, so the launcher's pairing
    and the watcher are logged beside the keys."""

    def __init__(self):
        self.entries, self.lock, self._orig = [], threading.Lock(), None

    def install(self):
        orig = self._orig = urllib.request.urlopen

        def logged(req, *a, **kw):
            is_req = isinstance(req, urllib.request.Request)
            url = req.full_url if is_req else req
            data = req.data if is_req else kw.get("data")
            body = None
            if data:
                try:
                    body = json.loads(data)
                except ValueError:
                    body = data.decode(errors="replace")
            parts = urllib.parse.urlsplit(url)
            with self.lock:
                self.entries.append({"t": time.monotonic(), "method": "POST" if data else "GET",
                                     "port": parts.port, "path": parts.path, "body": body})
            return orig(req, *a, **kw)

        urllib.request.urlopen = logged

    def remove(self):
        if self._orig is not None:
            urllib.request.urlopen, self._orig = self._orig, None


class Bus:
    """One instance's runtime bus."""

    def __init__(self, name, port):
        self.name, self.port = name, port
        self.shot_lock = threading.Lock()

    def telemetry(self, timeout=5.0):
        return json.loads(mp_e2e.http(self.port, "/telemetry", timeout=timeout))

    def key(self, key, action):
        mp_e2e.http(self.port, "/input", {"key": {"key": key, "action": action}})

    def screenshot_path(self):
        return json.loads(mp_e2e.http(self.port, "/screenshot"))["path"]

    def fresh(self, after, timeout=5.0):
        """The first snapshot whose sim `time` is past `after`."""
        return mp_e2e.wait_for(f"{self.name} telemetry past t={after:.3f}",
                               lambda: (s := self.telemetry()) and s.get("time", -1) > after and s,
                               timeout, interval=0.01)


class Keyboard:
    """The keys held on one bus; every key pressed is released, whatever ends the hold."""

    ABORT_POLL_S = 0.02

    def __init__(self, bus):
        self.bus = bus
        self.held = set()
        self.lock = threading.Lock()

    def press(self, key):
        with self.lock:
            self.held.add(key)
        self.bus.key(key, "press")

    def release(self, key):
        with self.lock:
            self.held.discard(key)
        self.bus.key(key, "release")

    def tap(self, key):
        self.bus.key(key, "tap")

    def hold(self, keys, abort=None):
        """Holds each `(key, start, end)` (seconds from now): presses and releases in time order, a
        release before a press at the same moment. While an attitude key is held or still due,
        `abort(τ)` (τ the seconds since the hold began) is asked again `ABORT_POLL_S` after each
        answer, a due event going first; when it returns a reading, the attitude keys are released
        at once, those still due are dropped, and the throttle keys play out. Returns that reading,
        or None."""
        t0 = time.monotonic()
        events = sorted([(start, 1, k) for k, start, _ in keys] + [(end, 0, k) for k, _, end in keys])
        reading = None
        try:
            while events:
                at, is_press, k = events[0]
                watch = abort is not None and reading is None and any(e[2] in ATTITUDE_KEYS for e in events)
                delay = t0 + at - time.monotonic()
                if delay > 0:
                    time.sleep(min(delay, self.ABORT_POLL_S) if watch else delay)
                    if watch and t0 + at > time.monotonic():
                        reading = abort(time.monotonic() - t0)
                        if reading is not None:
                            with self.lock:
                                held = sorted(self.held & ATTITUDE_KEYS)
                            for key in held:
                                self.release(key)
                            events = [e for e in events if e[2] not in ATTITUDE_KEYS]
                    continue
                events.pop(0)
                (self.press if is_press else self.release)(k)
        finally:
            self.release_all()
        return reading

    def release_all(self):
        with self.lock:
            left = sorted(self.held)
        for k in left:
            try:
                self.release(k)
            except OSError:
                pass


# The abort's telemetry read holds up the doublet's next key event, so it gets a short timeout.
ABORT_READ_S = 0.5
# The cockpit fields each pilot step records.
TRACE_COCKPIT = ("position", "velocity", "orientation", "angular_velocity", "throttle", "sas")


class Flight(threading.Thread):
    """One craft's pilot loop: a fresh snapshot of its own bus, a decision, the keys, repeat.
    `aim(snap)` returns `(aim, aim_velocity, floor)`, or None to hold no keys this step. A doublet
    is released early when the own bus shows a turn it did not make (`spin_abort`). Each step goes
    into `trace`, with the craft's phase from `phase()`."""

    def __init__(self, bus, pilot, aim, propellant_floor, phase=lambda: None):
        super().__init__(daemon=True, name=f"flight-{bus.name}")
        self.bus, self.pilot, self.aim = bus, pilot, aim
        self.phase = phase
        self.keyboard = Keyboard(bus)
        self.floor = propellant_floor
        self.stop = threading.Event()
        self.error = None
        self.last = None
        self.steps = 0
        self.trace = []

    def spin_check(self, key, hold):
        """The abort for a doublet `(key, hold)`: a fresh reading of the own bus when it shows a turn
        the doublet did not make (`spin_abort`), else None."""
        def check(tau):
            snap = self.bus.telemetry(timeout=ABORT_READ_S)
            c = snap.get("cockpit") or {}
            if c.get("angular_velocity") is None or c.get("orientation") is None:
                return None
            hit = spin_abort(c["angular_velocity"], c["orientation"], key, tau, hold, self.pilot.gains)
            return snap if hit else None
        return check

    def run(self):
        try:
            t_after = -1.0
            while not self.stop.is_set():
                snap = self.bus.fresh(t_after)
                self.last = snap
                if not snap.get("cockpit"):
                    t_after = snap["time"]
                    continue
                reason = limit_reason(snap, self.floor)
                if reason:
                    raise FlyInFailure(f"{self.bus.name}: {reason}")
                target = self.aim(snap)
                self.pilot.recovering = self.phase() == "retreat"
                keys = self.pilot.decide(snap, *target) if target else []
                hold = self.pilot.hold if target else None
                first = next((k for k, start, _ in keys if k in ATTITUDE_KEYS and start == 0.0), None)
                entry = self.entry(snap, target, keys)
                self.trace.append(entry)
                self.steps += 1
                reading = None
                if keys:
                    reading = self.keyboard.hold(keys, self.spin_check(first, hold) if hold and first else None)
                if reading is not None:
                    self.pilot.on_abort(reading["time"])
                    entry["abort"] = {"time": reading["time"],
                                      "angular_velocity": reading["cockpit"]["angular_velocity"]}
                    t_after = reading["time"]
                else:
                    t_after = snap["time"] + (max(end for _, _, end in keys) if keys else 0.0) + FRAME_S
        except Exception as e:  # handed to the main thread, which fails the run with it
            self.error = e

    def entry(self, snap, target, keys):
        """One step's record: what the pilot saw, aimed at and pressed."""
        c = snap["cockpit"]
        e = {"time": snap["time"], "elapsed": (snap.get("scenario") or {}).get("elapsed"),
             "wall": time.monotonic(), "phase": self.phase(),
             "cockpit": {k: c.get(k) for k in TRACE_COCKPIT},
             "keys": [list(k) for k in keys], "abort": None}
        if target:
            last = self.pilot.last
            e.update(aim=list(target[0]), aim_vel=list(target[1]), floor=target[2],
                     v_des=last["v_des"], thrust=last["thrust"], hover=last["hover"],
                     lean=last["lean"], cut=last["cut"])
        return e


# -- the run -------------------------------------------------------------------------------------

@dataclass
class Plan:
    hold_point: tuple = (25.0, 30.0, 20.0)
    climb_m: float = 5.0
    standoff_m: float = 10.0
    level_tolerance_m: float = 1.5
    back_off_m: float = 8.0
    settle_timeout: float = 40.0
    engage_timeout: float = 20.0
    view_timeout: float = 5.0
    contact_timeout: float = 60.0
    after_s: float = 4.0
    destroyed_timeout: float = 10.0
    # The after phase lasts until every flown craft has stayed within settle_radius_m of its retreat
    # point, slower than settle_speed, for settle_hold_s, or until after_timeout_s.
    after_timeout_s: float = 40.0
    settle_radius_m: float = 3.0
    settle_speed: float = 1.0
    settle_hold_s: float = 2.0
    sample_max_range: float = 200.0
    propellant_floor: float = 300.0
    # Three times the worst error measured live, rounded up to 0.1. The position bound is a tenth of
    # the 1.94 m the dry centre of mass sits above the lattice's bottom cell, so a marker drawn at the
    # lattice origin fails.
    bounds: tuple = (("position", 0.2), ("range", 0.1), ("closing", 0.3))


def settled(cockpit, point, plan):
    """True when the craft is within the settle radius of `point` and slower than the settle speed."""
    return (norm(cockpit["velocity"]) <= plan.settle_speed and
            norm(sub(point, cockpit["position"])) <= plan.settle_radius_m)


def after_done(elapsed, plan, answered, settled_from):
    """Whether the after phase ends, `elapsed` seconds after the first verdict: past `after_s`, the
    destroyed answers in (or `destroyed_timeout` passed), and every craft settled since
    `settled_from` for `settle_hold_s` (or `after_timeout_s` passed)."""
    if elapsed < plan.after_s or not (answered or elapsed >= plan.destroyed_timeout):
        return False
    held = settled_from is not None and elapsed - settled_from >= plan.settle_hold_s
    return held or elapsed >= plan.after_timeout_s


def retreat_check(last, retreats, destroyed, held, cap, radius, notes=None):
    """(ok, detail): each flown craft ends, on the after phase's `last` poll, within `cap` m/s and
    `radius` m of its retreat point, having held it (`held`) when the phase ended. A destroyed craft
    is not flown and is skipped; `notes` adds a line per craft."""
    notes = notes or {}
    ok, parts, flown = True, [], 0
    for name in ("alpha", "bravo"):
        extra = f" ({notes[name]})" if notes.get(name) else ""
        if destroyed.get(name) is True:
            parts.append(f"{name} destroyed, not flown{extra}")
            continue
        flown += 1
        c = (last.get(name) or {}).get("cockpit")
        point = retreats.get(name)
        if not c or point is None:
            ok = False
            parts.append(f"{name}: no {'retreat point' if point is None else 'cockpit'}{extra}")
            continue
        speed, dist = norm(c["velocity"]), norm(sub(point, c["position"]))
        bad = []
        if speed > cap:
            bad.append(f"speed {speed:.2f} m/s over {cap:.1f}")
        if dist > radius:
            bad.append(f"{dist:.1f} m from its point, over {radius:.1f}")
        if not held.get(name):
            bad.append("not held at its point when the phase ended")
        ok = ok and not bad
        parts.append(f"{name} {speed:.2f} m/s, {dist:.1f} m" + (" — " + ", ".join(bad) if bad else "") + extra)
    if not flown:
        parts.append("no craft flown")
    return ok, "; ".join(parts)


def own_row(snap, player):
    for row in (snap.get("cockpit") or {}).get("targets") or []:
        if row.get("player") == player:
            return row
    return None


def presence(snap, player):
    for m in (snap.get("engagement") or {}).get("members") or []:
        if m.get("player") == player:
            return bool(m.get("presence"))
    return False


class FlyIn:
    """The choreography over two buses. Process launch lives in `Launcher`; this part also runs
    against stub buses in the tests."""

    def __init__(self, alpha, bravo, out, plan=None, alive=lambda: True, relayed=lambda: None,
                 gains=None):
        self.a, self.b = alpha, bravo
        self.out = Path(out)
        self.plan = plan or Plan()
        self.alive = alive
        self.relayed = relayed
        self.gains = gains or Gains()
        self.checks = []
        self.samples = []
        self.shots = {}
        self.shot_threads = []
        self.marks = {}
        self.verdicts = {"alpha": [], "bravo": []}
        self.destroyed = {"alpha": None, "bravo": None}
        self.flights = []
        self.phase = {"alpha": "hold", "bravo": "climb"}
        self.retreat = {}
        self.start = {}
        self.levelled = False
        self.after_peak = {"alpha": None, "bravo": None}
        self.after_low = {"alpha": None, "bravo": None}
        self.after_speed = {"alpha": None, "bravo": None}
        self.after_last = {}
        self.settled_after = {"alpha": None, "bravo": None}
        self.after_held = {"alpha": False, "bravo": False}

    # -- waits that watch the children and the pilots ---------------------------------------------

    def guard(self):
        self.alive()
        for f in self.flights:
            if f.error:
                raise FlyInFailure(f"{f.bus.name}'s pilot stopped: {f.error}")

    def wait(self, desc, fn, timeout):
        def poll():
            self.guard()
            return fn()
        try:
            return mp_e2e.wait_for(desc, poll, timeout, interval=0.05)
        except TimeoutError as e:
            raise FlyInFailure(str(e)) from None

    # -- the aims (each read from its own pilot's bus) --------------------------------------------

    def after_contact(self):
        """Each craft backs off after the contact, unless its verdict says it was destroyed: a
        destroyed craft is no longer flown. Called again as each `destroyed` answer lands."""
        for name in ("alpha", "bravo"):
            if self.destroyed[name] is True:
                self.phase[name] = "destroyed"
            elif self.phase[name] != "destroyed":
                self.phase[name] = "retreat"

    def aim_alpha(self, snap):
        c = snap["cockpit"]
        if self.phase["alpha"] == "destroyed":
            return None
        if self.phase["alpha"] == "retreat":
            if "alpha" not in self.retreat:
                row = own_row(snap, "bravo")
                away = unit(sub(c["position"], row["position"])) if row else [1.0, 0.0, 0.0]
                away = unit([away[0], 0.0, away[2]]) if norm([away[0], 0.0, away[2]]) > 0 else [1.0, 0.0, 0.0]
                self.retreat["alpha"] = add(c["position"], scale(away, self.plan.back_off_m))
            return self.retreat["alpha"], (0.0, 0.0, 0.0), False
        return list(self.plan.hold_point), (0.0, 0.0, 0.0), False

    def aim_bravo(self, snap):
        c = snap["cockpit"]
        if "bravo" not in self.start:
            self.start["bravo"] = list(c["position"])
        phase = self.phase["bravo"]
        if phase == "climb":
            s = self.start["bravo"]
            return [s[0], s[1] + self.plan.climb_m, s[2]], (0.0, 0.0, 0.0), False
        if phase == "steer":
            row = own_row(snap, "alpha")
            if not row:
                return None
            if not self.levelled:
                # First a point level with alpha and `standoff_m` out on bravo's side of it, so the
                # last stretch is flown sideways into the craft rather than up into its base.
                side = [c["position"][0] - row["position"][0], 0.0, c["position"][2] - row["position"][2]]
                side = unit(side) if norm(side) > 0.1 else [1.0, 0.0, 0.0]
                aim = add(row["position"], scale(side, self.plan.standoff_m))
                rel = norm(sub(c["velocity"], row["velocity"]))
                if norm(sub(aim, c["position"])) < self.plan.level_tolerance_m and rel < 0.7:
                    self.levelled = True
                    self.marks["levelled"] = time.monotonic()
                else:
                    return aim, row["velocity"], False
            return row["position"], row["velocity"], row["range"] <= self.gains.final_range_m
        if phase == "retreat":
            if "bravo" not in self.retreat:
                row = own_row(snap, "alpha")
                away = sub(c["position"], row["position"]) if row else [1.0, 0.0, 0.0]
                away = unit([away[0], 0.0, away[2]]) if norm([away[0], 0.0, away[2]]) > 0 else [1.0, 0.0, 0.0]
                self.retreat["bravo"] = add(c["position"], scale(away, self.plan.back_off_m))
            return self.retreat["bravo"], (0.0, 0.0, 0.0), False
        return None

    # -- evidence ---------------------------------------------------------------------------------

    def shoot(self, point):
        """Requests both windows' screenshots on threads of their own; no pilot waits on them."""
        for name, bus in (("alpha", self.a), ("bravo", self.b)):
            def take(name=name, bus=bus):
                dest = self.out / f"{point}-{name}.png"
                # The bus writes one file per port and deletes it on each request: a second request
                # before this copy is done would hand this point the later frame.
                with bus.shot_lock:
                    try:
                        mp_e2e.copy_whole_png(bus.screenshot_path(), dest, 15.0)
                        self.shots[(point, name)] = dest
                    except (OSError, TimeoutError, KeyError) as e:
                        print(f"  WARNING: {point} {name} screenshot not captured ({e})")
            th = threading.Thread(target=take, daemon=True)
            th.start()
            self.shot_threads.append(th)
        print(f"  screenshots requested: {point}")

    def check(self, name, ok, detail):
        self.checks.append((name, bool(ok), detail))
        print(f"  {'PASS' if ok else 'FAIL'}  {name} — {detail}")

    def latch(self, name, snap):
        v = (snap.get("engagement") or {}).get("last_verdict")
        if v:
            key = (v.get("seq"), v.get("universe_time"))
            last = self.verdicts[name][-1] if self.verdicts[name] else None
            if last is None or (last.get("seq"), last.get("universe_time")) != key:
                self.verdicts[name].append(dict(v))
            if self.destroyed[name] is None and v.get("destroyed") is not None:
                self.destroyed[name] = v["destroyed"]
        return v

    def sample(self, sa, sb):
        """One marker sample: bravo's row for alpha beside the truth from both buses."""
        row = own_row(sb, "alpha")
        if not (row and presence(sb, "alpha") and sa.get("cockpit") and sb.get("cockpit")):
            return
        if row["range"] > self.plan.sample_max_range:
            return
        tr = truth(sa["cockpit"], sa["scenario"]["elapsed"], sb["cockpit"], sb["scenario"]["elapsed"])
        self.samples.append({"t": time.monotonic(), "row": row, "truth": tr,
                             "elapsed": sb["scenario"]["elapsed"]})

    # -- the choreography -------------------------------------------------------------------------

    def ensure_sas_hold(self, bus):
        """SAS in Hold before a launch: `T` toggles Hold and Off, so it is tapped only when the
        cockpit reads another mode, then the run waits for `hold`."""
        sas = self.wait(f"{bus.name}'s cockpit block", lambda: (bus.telemetry().get("cockpit") or {}).get("sas"),
                        self.plan.view_timeout)
        if sas != "hold":
            bus.key("t", "tap")
            self.wait(f"{bus.name}'s SAS in hold", lambda: bus.telemetry()["cockpit"]["sas"] == "hold",
                      self.plan.view_timeout)

    def run(self):
        p = self.plan
        print("== the target goes up ==")
        self.marks.setdefault("paired", time.monotonic())
        self.ensure_sas_hold(self.a)
        fa = Flight(self.a, Pilot(self.gains), self.aim_alpha, p.propellant_floor,
                    phase=lambda: self.phase["alpha"])
        self.flights.append(fa)
        self.a.key("z", "tap")
        self.marks["alpha_launch"] = time.monotonic()
        fa.start()
        hold = list(p.hold_point)
        self.wait("alpha holding its point (within 3 m, under 1 m/s)",
                  lambda: (s := self.a.telemetry()).get("cockpit") and
                  norm(sub(s["cockpit"]["position"], hold)) < 3.0 and
                  norm(s["cockpit"]["velocity"]) < 1.0, p.settle_timeout)

        print("== the pilot launches and finds the craft ==")
        self.ensure_sas_hold(self.b)
        fb = Flight(self.b, Pilot(self.gains), self.aim_bravo, p.propellant_floor,
                    phase=lambda: self.phase["bravo"])
        self.flights.append(fb)
        self.b.key("z", "tap")
        self.marks["bravo_launch"] = time.monotonic()
        fb.start()
        self.wait("bravo's engagement holding alpha's presence",
                  lambda: presence(self.b.telemetry(), "alpha"), p.engage_timeout)
        self.a.key("tab", "tap")
        self.b.key("tab", "tap")
        views = self.wait("the target view on both",
                          lambda: (va := self.a.telemetry()["cockpit"]["view"]) == "target" and
                          (vb := self.b.telemetry()["cockpit"]["view"]) == "target" and (va, vb),
                          p.view_timeout)
        self.check("target view on both", views == ("target", "target"), f"views {views}")
        stale = {n: (s.get("engagement") or {}).get("last_verdict")
                 for n, s in (("alpha", self.a.telemetry()), ("bravo", self.b.telemetry()))}
        stale = {n: v for n, v in stale.items() if v}
        if stale:
            raise FlyInFailure(f"a verdict before the approach: {stale}")
        self.marks["finding"] = time.monotonic()
        self.label_at("finding")
        self.shoot("finding")
        self.phase["bravo"] = "steer"

        print("== approach ==")
        first = None
        approach_shot = False
        deadline = time.monotonic() + p.contact_timeout
        while first is None:
            self.guard()
            if time.monotonic() > deadline:
                raise FlyInFailure(f"no contact verdict within {p.contact_timeout:.0f} s of the finding")
            sa, sb = self.a.telemetry(), self.b.telemetry()
            va, vb = self.latch("alpha", sa), self.latch("bravo", sb)
            if va or vb:
                first = time.monotonic()
                break
            self.sample(sa, sb)
            row = own_row(sb, "alpha")
            if row and not approach_shot and row["range"] <= self.gains.final_range_m:
                approach_shot = True
                self.marks["approach"] = time.monotonic()
                self.label_at("approach", sb)
                self.shoot("approach")
            time.sleep(0.05)
        self.marks["impact"] = first
        self.label_at("impact", sb)
        self.shoot("impact")
        self.after_contact()
        if not approach_shot:
            self.marks["approach"] = None

        self.after_phase(first)
        for f in self.flights:
            f.stop.set()
        for f in self.flights:
            f.join(timeout=10)
        for th in self.shot_threads:
            th.join(timeout=20)
        self.final = {"alpha": self.a.telemetry(), "bravo": self.b.telemetry()}
        self.relayed_count = self.relayed()  # before teardown stops the server
        try:
            self.alive()
            self.stayed_up = True, "every child running; both buses answered"
        except mp_e2e.ChildExited as e:
            self.stayed_up = False, str(e)

    def after_phase(self, first):
        """Polls both buses from the first verdict (wall time `first`) until `after_done`: the after
        screenshots at `after_s`, then until every flown craft has held its retreat point for
        `settle_hold_s`, or `after_timeout_s` has passed."""
        p = self.plan
        print("== after ==")
        after_shot = False
        since = {"alpha": None, "bravo": None}
        while True:
            self.guard()
            now = time.monotonic()
            elapsed = now - first
            sa, sb = self.a.telemetry(), self.b.telemetry()
            self.latch("alpha", sa)
            self.latch("bravo", sb)
            self.after_contact()
            snaps = {"alpha": sa, "bravo": sb}
            self.after_last = snaps
            for name, s in snaps.items():
                if s.get("cockpit"):
                    speed = norm(s["cockpit"]["velocity"])
                    self.after_peak[name] = max(self.after_peak[name] or 0.0, speed)
                    y = s["cockpit"]["position"][1]
                    self.after_low[name] = y if self.after_low[name] is None else min(self.after_low[name], y)
            if not after_shot and elapsed >= p.after_s:
                after_shot = True
                self.marks["after"] = now
                for name, s in snaps.items():
                    if s.get("cockpit"):
                        self.after_speed[name] = norm(s["cockpit"]["velocity"])
                self.label_at("after", sb)
                self.shoot("after")
            for n in since:
                if not self.craft_settled(n, snaps[n]):
                    since[n] = None
                elif since[n] is None:
                    since[n] = elapsed
            settled_from = None if None in since.values() else max(since.values())
            answered = all(self.destroyed[n] is not None for n in ("alpha", "bravo"))
            if after_shot and after_done(elapsed, p, answered, settled_from):
                break
            time.sleep(0.05)
        self.settled_after = dict(since)
        self.after_held = {n: t is not None and elapsed - t >= p.settle_hold_s for n, t in since.items()}
        self.marks["settled"] = None if settled_from is None else first + settled_from
        self.marks["after_end"] = now
        print(f"  after phase ended {elapsed:.1f} s after the verdict; "
              + (f"settled from {settled_from:.1f} s" if settled_from is not None else "not settled"))

    def craft_settled(self, name, snap):
        """A destroyed craft is not flown and counts as settled; a flown one once it holds its
        retreat point. One whose point is not set yet is not settled."""
        if self.destroyed[name] is True:
            return True
        point, c = self.retreat.get(name), snap.get("cockpit")
        return point is not None and c is not None and settled(c, point, self.plan)

    def label_at(self, point, sb=None):
        sb = sb or self.b.telemetry()
        row = own_row(sb, "alpha")
        t = time.monotonic() - self.marks.get("bravo_launch", time.monotonic())
        self.marks[f"{point}_label"] = (f"{POINT_TITLES[point]}, {t:.1f} s after the pilot's launch",
                                        "bravo's marker: " + (row["label"] if row else "none"))

    def assertions(self, request_log, logs, bus_ports=None):
        p = self.plan
        va = self.verdicts["alpha"][0] if self.verdicts["alpha"] else None
        vb = self.verdicts["bravo"][0] if self.verdicts["bravo"] else None
        self.check("contact verdict on both buses", *compare_verdicts(va, vb))
        relayed = getattr(self, "relayed_count", None)
        self.check("one contact",
                   *one_contact([(v["seq"], v["universe_time"]) for v in self.verdicts["alpha"]],
                                [(v["seq"], v["universe_time"]) for v in self.verdicts["bravo"]], relayed))
        da, db = self.destroyed["alpha"], self.destroyed["bravo"]
        self.check("the survive/destroy answer on both buses",
                   da is not None and db is not None and da == db,
                   f"destroyed alpha={da} bravo={db}")
        notes = {}
        for n in ("alpha", "bravo"):
            peak, at_shot = self.after_peak.get(n), self.after_speed.get(n)
            held = self.settled_after.get(n)
            notes[n] = ", ".join([
                f"peak {peak:.2f} m/s" if peak is not None else "peak unread",
                f"{at_shot:.2f} m/s at the after shot" if at_shot is not None else "after-shot speed unread",
                f"settled {held:.1f} s after the verdict" if held is not None else "not settled"])
        self.check("the retreat settles",
                   *retreat_check(self.after_last, self.retreat, self.destroyed, self.after_held,
                                  self.gains.v_max_h, p.settle_radius_m, notes))
        self.check("marker agrees with telemetry", *marker_check(self.samples, dict(p.bounds)))
        self.check("the label reads the row", *label_check(self.samples))
        self.check("both instances stayed up", *getattr(self, "stayed_up", (False, "never checked")))
        ports = bus_ports or {self.a.port, self.b.port}
        self.check("keys only", *keys_only(request_log, self.marks["paired"], ports))
        for name, text in logs.items():
            ok, detail = log_present(text)
            self.check(f"logs clean: {name}", *(log_clean(text) if ok else (ok, detail)))
        missing = [f"{pt}-{n}" for pt in POINTS for n in ("alpha", "bravo")
                   if not (self.shots.get((pt, n)) and mp_e2e.png_whole(self.shots[(pt, n)].read_bytes()))]
        self.check("four screenshot pairs", not missing,
                   f"missing {missing}" if missing else "8 whole PNGs")

    def sheet(self):
        sys.path.insert(0, str(Path(__file__).resolve().parent / "lane"))
        import laneimg  # Pillow
        rows = []
        for pt in POINTS:
            label = "\n".join(self.marks.get(f"{pt}_label", (POINT_TITLES[pt] + ", not reached", "")))
            rows.append((label, [self.shots.get((pt, "alpha")), self.shots.get((pt, "bravo"))]))
        out = self.out / "sheet.jpg"
        laneimg.sheet(rows, out, "WI 3326 fly-in: bravo (pilot) flies into alpha (target)",
                      columns=("alpha, the target's view", "bravo, the pilot's view"))
        return out


# -- processes ------------------------------------------------------------------------------------

class Launcher(mp_e2e.Harness):
    """The server and two capture-mode `play` instances from built binaries, stopped by pid."""

    def __init__(self, args):
        super().__init__(args)
        self.bin = Path(args.bin_dir)
        self.tree = Path(args.tree)

    def preflight(self):
        a = self.args
        check_ports({"server": a.server_port, "server push": a.push_port,
                     "alpha bus": a.bus_a, "bravo bus": a.bus_b})
        check_binaries(self.bin)

    def spawn_instance(self, player, bus, log_name=None):
        a = self.args
        plan = self.out / f"plan-{player}.json"
        plan.write_text(json.dumps({"size": [1280, 720], "out_dir": str(self.out / f"cap-{player}"),
                                    "shots": [{"frame": 10_000_000, "name": "never"}]}))
        proc = self.spawn(log_name or player, [str(self.bin / "sounding"), "play"], {
            "BEVY_ASSET_ROOT": str(self.tree / "crates/app"),
            "SOUNDING_CAPTURE": str(plan),
            "SOUNDING_BUS_PORT": str(bus),
            "SOUNDING_SERVER": f"http://127.0.0.1:{a.server_port}",
            "SOUNDING_INVITE": a.token,
            "SOUNDING_PLAYER": player,
        })
        self.children[-1] = (player, proc, self.children[-1][2])
        mp_e2e.wait_for(f"{player} bus", lambda: self.alive(player, proc) and mp_e2e.listening(bus),
                        a.timeout)
        ss = subprocess.run(["ss", "-ltnpH", f"sport = :{bus}"], capture_output=True, text=True).stdout
        check_listener(f"{player} bus", bus, proc.pid, ss)
        code = None
        try:
            mp_e2e.http(bus, "/input", {"key": {"key": "no-such-key", "action": "tap"}})
        except urllib.error.HTTPError as e:
            code = e.code
        check_input_answer(player, code)
        mp_e2e.wait_for(f"{player} net link", lambda: self.alive(player, proc) and self.subspaces(bus),
                        a.timeout)
        return proc

    def launch(self):
        a = self.args
        server = self.spawn("server", [str(self.bin / "sounding_server"), "--invite-token", a.token,
                                       "--addr", f"127.0.0.1:{a.server_port}",
                                       "--push-addr", f"127.0.0.1:{a.push_port}"])
        mp_e2e.wait_for("server", lambda: self.alive("server", server) and
                        mp_e2e.listening(a.server_port), a.timeout)
        self.bundled_adjudicator("server", a.server_port)
        self.spawn_instance("alpha", a.bus_a)
        self.lead_by(a.bus_a)
        self.spawn_instance("bravo", a.bus_b)
        self.pair_up()

    def sim_rate(self, seconds=3.0):
        """Each instance's sim seconds per wall second over `seconds`."""
        a = self.args
        t0 = {b: (time.monotonic(), self.telemetry(b)["time"]) for b in (a.bus_a, a.bus_b)}
        time.sleep(seconds)
        rates = {}
        for b, (w0, s0) in t0.items():
            rates[b] = (self.telemetry(b)["time"] - s0) / (time.monotonic() - w0)
        return rates

    def alive_all(self):
        for name, proc, _ in self.children:
            self.alive(name, proc)
        return True


def write_fatal(out, error, fly, buses, final=None):
    """`fatal.json`: the error (an exception, or the failed checks' names), both buses' telemetry
    (`final` when the run already read it, else read now), and the last 20 marker samples."""
    reason = error if isinstance(error, str) else f"{type(error).__name__}: {error}"
    fatal = {"error": reason, "last_samples": fly.samples[-20:]}
    for name, bus in buses:
        if final and name in final:
            fatal[name] = final[name]
            continue
        try:
            fatal[name] = bus.telemetry()
        except OSError as e:
            fatal[name] = {"error": str(e)}
    (Path(out) / "fatal.json").write_text(json.dumps(fatal, indent=2))


def sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def tree_digest(tree):
    """(file count, sha256 over `<sha256>  <path>` lines in path order) of the tree's files, `tmp/`,
    build output, the instances' screenshot files and `.git` left out (a worktree's `.git` is a
    file): what identifies a tree copied by content, wherever it is checked out."""
    lines = []
    root = Path(tree)
    for dirpath, dirnames, filenames in os.walk(root):
        rel = Path(dirpath).relative_to(root)
        if rel == Path("."):
            dirnames[:] = [d for d in dirnames if d not in ("tmp", "target", ".git", ".worktrees")]
        for f in filenames:
            if rel == Path(".") and (f.startswith("sounding-screenshot") or f == ".git"):
                continue
            path = Path(dirpath) / f
            lines.append(f"{sha256(path)}  {path.relative_to(root)}")
    lines.sort(key=lambda line: line.split("  ", 1)[1])
    return len(lines), hashlib.sha256("\n".join(lines).encode()).hexdigest()


def adapter_lines(text):
    return sorted({m.group(0)[:200] for m in re.finditer(r"AdapterInfo \{[^\n]*", text)})


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--bin-dir", required=True, help="sounding, sounding_server, sounding_participant")
    ap.add_argument("--tree", required=True, help="the source tree the binaries were built from")
    ap.add_argument("--commit", required=True, help="the commit the tree holds, recorded as given")
    ap.add_argument("--server-port", type=int, default=7096)
    ap.add_argument("--push-port", type=int, default=7097)
    ap.add_argument("--bus-a", type=int, default=7098)
    ap.add_argument("--bus-b", type=int, default=7099)
    ap.add_argument("--token", default="flyin")
    ap.add_argument("--timeout", type=float, default=120.0, help="per-wait timeout for launch and pairing")
    ap.add_argument("--min-sim-rate", type=float, default=0.9)
    ap.add_argument("--out", default=f"tmp/flyin/{time.strftime('%Y%m%d-%H%M%S')}")
    args = ap.parse_args(argv)
    args.server2_port = None

    launcher = Launcher(args)
    out = launcher.out
    log = RequestLog()
    requests = log.entries
    alpha = Bus("alpha", args.bus_a)
    bravo = Bus("bravo", args.bus_b)
    watcher = {}
    fly = FlyIn(alpha, bravo, out, alive=launcher.alive_all,
                relayed=lambda: watcher["w"].push()["verdicts_relayed"])
    error = None
    log.install()
    try:
        launcher.preflight()
        print("== launch and pair ==")
        launcher.launch()
        fly.marks["paired"] = time.monotonic()
        rates = launcher.sim_rate()
        print(f"  sim rate {rates}")
        check_sim_rate(rates, args.min_sim_rate)
        watcher["w"] = mp_e2e.Watcher(args.server_port, args.token, CONTENT)
        fly.run()
    except Exception as e:  # recorded with the state it failed on
        error = e
        print(f"\nFATAL: {type(e).__name__}: {e}")
        write_fatal(out, e, fly, (("alpha", alpha), ("bravo", bravo)))
    finally:
        for f in fly.flights:
            f.stop.set()
        for f in fly.flights:
            f.join(timeout=10)
            f.keyboard.release_all()
        for th in fly.shot_threads:
            th.join(timeout=20)
        try:
            launcher.teardown()
        except Exception as e:
            print(f"  WARNING: teardown: {e}")
    logs = {}
    for name in ("server", "alpha", "bravo"):
        path = out / f"{name}.log"
        logs[name] = path.read_text(errors="replace") if path.exists() else ""
    log.remove()
    if error is None:
        fly.assertions(requests, logs, {args.bus_a, args.bus_b})
        failed = [n for n, ok, _ in fly.checks if not ok]
        if failed:
            write_fatal(out, "failed: " + ", ".join(failed), fly, (("alpha", alpha), ("bravo", bravo)),
                        final=getattr(fly, "final", None))
    try:
        sheet = fly.sheet()
        print(f"  sheet -> {sheet}")
    except Exception as e:
        print(f"  WARNING: no sheet ({e})")
    bins = {b: sha256(launcher.bin / b) for b in ("sounding", "sounding_server", "sounding_participant")
            if (launcher.bin / b).is_file()}
    count, digest = tree_digest(args.tree)
    record = {
        "result": "pass" if error is None and all(ok for _, ok, _ in fly.checks) else "fail",
        "error": None if error is None else f"{type(error).__name__}: {error}",
        "checks": [{"name": n, "ok": ok, "detail": d} for n, ok, d in fly.checks],
        "verdicts": fly.verdicts,
        "destroyed": fly.destroyed,
        "samples": fly.samples,
        "final": getattr(fly, "final", None),
        "retreats": {n: fly.retreat.get(n) for n in ("alpha", "bravo")},
        "after_low": fly.after_low,
        "after_peak": fly.after_peak,
        "after_speed": fly.after_speed,
        "settled_after": fly.settled_after,
        "after_held": fly.after_held,
        "pilot_trace": {f.bus.name: f.trace for f in fly.flights},
        "requests": requests,
        "marks": {k: v for k, v in fly.marks.items()},
        "plan": {k: getattr(fly.plan, k) for k in fly.plan.__dataclass_fields__},
        "gains": {k: getattr(fly.gains, k) for k in fly.gains.__dataclass_fields__},
        "host": platform.node(), "kernel": platform.release(),
        "adapters": adapter_lines(logs.get("alpha", "") + logs.get("bravo", "")),
        "commit": args.commit, "binaries_sha256": bins,
        "tree": {"files": count, "sha256": digest},
    }
    (out / "verdict.json").write_text(json.dumps(record, indent=2, default=str))
    code = exit_code(error)
    if code == 0 and not all(ok for _, ok, _ in fly.checks):
        code = 1
    print("\n== VERDICT ==")
    for n, ok, d in fly.checks:
        print(f"  {'PASS' if ok else 'FAIL'}  {n} — {d}")
    print(f"  exit {code}; evidence in {out}")
    return code


if __name__ == "__main__":
    sys.exit(main())
