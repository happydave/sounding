#!/usr/bin/env python3
"""Tests for the scripted fly-in (WI 3326): the pilot's keys, a rocket model it flies in the loop,
the verdict, marker and request checks, the preflight, and the failure path against stub buses.
Stdlib only; never starts the app."""

import json
import math
import socket
import sys
import tempfile
import threading
import time
import unittest
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import mp_e2e  # noqa: E402
import mp_flyin as fly  # noqa: E402

UP = [0.0, 0.0, 0.0, 1.0]


def qaxis(axis, deg):
    s = math.sin(math.radians(deg) / 2)
    n = fly.unit(axis)
    return [n[0] * s, n[1] * s, n[2] * s, math.cos(math.radians(deg) / 2)]


def tilted(toward, deg):
    """A unit axis `deg` from straight up toward the horizontal `toward`."""
    t = fly.unit(toward)
    r = math.radians(deg)
    return [t[0] * math.sin(r), math.cos(r), t[2] * math.sin(r)]


class AttitudeKeys(unittest.TestCase):
    def setUp(self):
        self.g = fly.Gains()

    def key(self, toward, deg=2.0, q=UP, omega=(0.0, 0.0, 0.0)):
        k = fly.attitude_key(q, tilted(toward, deg), list(omega), self.g)
        return k[0] if k else None

    def test_each_direction_has_its_key(self):
        self.assertEqual(self.key([0, 0, 1]), "w", "toward +z: W, a turn about +x")
        self.assertEqual(self.key([0, 0, -1]), "s")
        self.assertEqual(self.key([-1, 0, 0]), "a", "toward −x: A, a turn about +z")
        self.assertEqual(self.key([1, 0, 0]), "d")

    def test_on_the_axis_no_key(self):
        self.assertIsNone(fly.attitude_key(UP, [0.0, 1.0, 0.0], [0, 0, 0], self.g))

    def test_both_axes_give_one_key_on_the_larger(self):
        axis = fly.unit([-0.02, 1.0, 0.05])  # more toward +z than toward −x
        k = fly.attitude_key(UP, axis, [0, 0, 0], self.g)
        self.assertEqual(k[0], "w")
        axis = fly.unit([-0.05, 1.0, 0.02])
        self.assertEqual(fly.attitude_key(UP, axis, [0, 0, 0], self.g)[0], "a")

    def test_no_attitude_key_while_turning(self):
        self.assertEqual(self.key([0, 0, 1], omega=(0.0, 0.0, 0.005)), "w")
        self.assertIsNone(self.key([0, 0, 1], omega=(0.03, 0.0, 0.0)))

    def test_the_settle_time_ends_the_wait_for_a_still_craft(self):
        def snap(t, omega):
            return {"time": t, "cockpit": {"position": [0.0, 30.0, 0.0], "velocity": [0.0, 0.0, 0.0],
                                           "orientation": UP, "angular_velocity": list(omega),
                                           "throttle": 0.6}}
        pilot = fly.Pilot(self.g)
        aim = [40.0, 30.0, 0.0]
        first = [k for k, _, _ in pilot.decide(snap(10.0, (0, 0, 0)), aim) if k in "wasd"]
        self.assertTrue(first, "a still craft turns")
        free = pilot.attitude_free_at
        spin = (0.0, 0.03, 0.0)  # above the settle rate, and stays there
        self.assertFalse([k for k, _, _ in pilot.decide(snap(free + 0.1, spin), aim) if k in "wasd"],
                         "still turning, inside the settle time")
        later = pilot.settled_at + 0.1
        self.assertTrue([k for k, _, _ in pilot.decide(snap(later, spin), aim) if k in "wasd"],
                        "the settle time has passed")

    def test_the_doublet_turns_the_angle_and_stops(self):
        k = fly.attitude_key(UP, tilted([0, 0, 1], 2.0), [0, 0, 0], self.g)
        self.assertAlmostEqual(self.g.alpha * k[1] ** 2, math.radians(2.0), delta=math.radians(0.1))
        self.assertAlmostEqual(k[1] / fly.FRAME_S, round(k[1] / fly.FRAME_S), msg="whole frames")
        self.assertEqual(fly.attitude_doublet(*k), [("w", 0.0, k[1]), ("s", k[1], 2 * k[1])])
        # In the model: the nose ends 2° over, turning at under the settle rate.
        r = Rocket()
        r.held = set()
        sched = fly.attitude_doublet(*k)
        for frame in range(240):
            r.held = {key for key, start, end in sched
                      if round(start / fly.FRAME_S) <= frame < round(end / fly.FRAME_S)}
            r.step()
        self.assertAlmostEqual(math.degrees(math.acos(fly.nose(r.q)[1])), 2.0, delta=0.1)
        self.assertLess(fly.norm(r.w), self.g.settle_omega)

    def test_the_error_is_taken_in_the_body_frame(self):
        # Yawed 90° about the nose, body +z points along world +x: a lean toward world +z, a turn
        # about world +x, is a turn about body +z (A), where an unyawed craft would press W.
        q = qaxis([0, 1, 0], 90.0)
        self.assertEqual(fly.attitude_key(q, tilted([0, 0, 1], 2.0), [0, 0, 0], self.g)[0], "a")


class Guidance(unittest.TestCase):
    def test_the_tilt_stays_under_its_cap(self):
        g = fly.Gains()
        _, thrust = fly.guidance([0.0, 30.0, 0.0], [0.0, 0.0, 0.0], [500.0, 30.0, 0.0], [0.0, 0.0, 0.0], g)
        tilt = math.degrees(math.acos(fly.unit(thrust)[1]))
        self.assertGreater(tilt, g.tilt_max_deg - 0.01, "a far aim leans the craft all the way")
        self.assertLessEqual(tilt, g.tilt_max_deg + 1e-9)
        self.assertLessEqual(g.tilt_max_deg, 10.0)

    def test_the_closing_floor_holds_inside_the_final_range(self):
        g = fly.Gains()
        pos, aim = [0.0, 30.0, 0.0], [1.0, 30.0, 0.0]  # 1 m out: kp alone asks 0.2 m/s
        v_free, _ = fly.guidance(pos, [0.0] * 3, aim, [0.0] * 3, g, floor=False)
        v_floor, _ = fly.guidance(pos, [0.0] * 3, aim, [0.0] * 3, g, floor=True)
        self.assertLess(v_free[0], g.closing_floor)
        self.assertAlmostEqual(v_floor[0], g.closing_floor)


class Aims(unittest.TestCase):
    """The aim each pilot is handed per phase, from synthetic snapshots of its own bus."""

    def snap(self, pos, vel=(0.0, 0.0, 0.0), row=None):
        c = {"position": list(pos), "velocity": list(vel), "targets": [row] if row else []}
        return {"cockpit": c}

    def row(self, player, pos, vel=(0.0, 0.0, 0.0), rng=None):
        return {"player": player, "position": list(pos), "velocity": list(vel),
                "range": rng if rng is not None else 20.0}

    def setUp(self):
        self.f = fly.FlyIn(None, None, tempfile.gettempdir())

    def test_the_climb_is_straight_up_from_where_bravo_started(self):
        aim, vel, floor = self.f.aim_bravo(self.snap((1.0, 2.4, -1.0)))
        self.assertEqual(aim, [1.0, 2.4 + self.f.plan.climb_m, -1.0])
        aim, _, _ = self.f.aim_bravo(self.snap((1.0, 5.0, -1.0)))
        self.assertEqual(aim, [1.0, 2.4 + self.f.plan.climb_m, -1.0], "the start is kept")

    def test_steering_without_a_marker_holds_no_keys(self):
        self.f.phase["bravo"] = "steer"
        self.assertIsNone(self.f.aim_bravo(self.snap((0.0, 10.0, 0.0))))

    def test_the_level_point_is_on_bravos_side_at_alphas_height(self):
        self.f.phase["bravo"] = "steer"
        alpha = self.row("alpha", (25.0, 30.0, 20.0), rng=40.0)
        aim, vel, floor = self.f.aim_bravo(self.snap((0.0, 10.0, 20.0), row=alpha))
        self.assertAlmostEqual(aim[1], 30.0)
        self.assertAlmostEqual(aim[0], 25.0 - self.f.plan.standoff_m)
        self.assertAlmostEqual(aim[2], 20.0)
        self.assertFalse(floor)
        self.assertFalse(self.f.levelled)

    def test_levelled_latches_only_close_and_slow(self):
        self.f.phase["bravo"] = "steer"
        alpha = self.row("alpha", (25.0, 30.0, 20.0), rng=10.0)
        level = (25.0 - self.f.plan.standoff_m, 30.0, 20.0)
        self.f.aim_bravo(self.snap(level, vel=(1.0, 0.0, 0.0), row=alpha))
        self.assertFalse(self.f.levelled, "too fast")
        self.f.aim_bravo(self.snap((level[0] - 2.0, 30.0, 20.0), row=alpha))
        self.assertFalse(self.f.levelled, "too far")
        aim, _, floor = self.f.aim_bravo(self.snap(level, vel=(0.3, 0.0, 0.0), row=alpha))
        self.assertTrue(self.f.levelled)
        self.assertEqual(aim, [25.0, 30.0, 20.0], "then at the craft itself")
        self.assertTrue(floor, "inside the final range")
        far = self.row("alpha", (25.0, 30.0, 20.0), rng=self.f.gains.final_range_m + 1.0)
        self.assertFalse(self.f.aim_bravo(self.snap(level, row=far))[2])

    def test_both_retreats_back_off_horizontally_away_from_the_other(self):
        self.f.phase.update(alpha="retreat", bravo="retreat")
        a, _, _ = self.f.aim_alpha(self.snap((25.0, 30.0, 20.0), row=self.row("bravo", (24.0, 28.0, 20.0))))
        b, _, _ = self.f.aim_bravo(self.snap((24.0, 28.0, 20.0), row=self.row("alpha", (25.0, 30.0, 20.0))))
        self.assertEqual(a, [25.0 + self.f.plan.back_off_m, 30.0, 20.0])
        self.assertEqual(b, [24.0 - self.f.plan.back_off_m, 28.0, 20.0])

    def test_alpha_holds_its_point_until_the_contact(self):
        aim, _, floor = self.f.aim_alpha(self.snap((0.0, 2.4, 0.0)))
        self.assertEqual(aim, list(self.f.plan.hold_point))
        self.assertFalse(floor)


class ThrottleKeys(unittest.TestCase):
    def test_up_down_and_dead_band(self):
        g = fly.Gains()
        self.assertEqual(fly.throttle_key(0.5, 0.6, g), ("shift", 0.09999999999999998))
        self.assertEqual(fly.throttle_key(0.6, 0.5, g)[0], "ctrl")
        self.assertIsNone(fly.throttle_key(0.6, 0.61, g))
        self.assertEqual(fly.throttle_key(0.0, 1.0, g)[1], g.max_throttle_hold_s)


# -- the model --------------------------------------------------------------------------------------

class Rocket:
    """The sounding rocket as the game flies it, cut down to what the pilot's keys reach: thrust along
    the nose, gravity, propellant burn; attitude from W/S/A/D intent owning an axis only while held,
    SAS Hold on the rest with its target re-captured only when every attitude key is up, the PD law
    scaled by inertia, and the reaction wheels' torque cap (`attitude.rs`, `director.rs`)."""

    AUTHORITY = 5_000.0
    WHEEL_TORQUE = 8_000.0
    KP, KD = 8.0, 6.0
    THRUST = 210_000.0
    MDOT = 70.0

    def __init__(self, inertia=5_000.0 / 0.257, dry=8_420.0, propellant=5_000.0, swap_pitch=False):
        self.inertia = inertia
        self.dry, self.prop = dry, propellant
        self.p = [0.0, 2.4, 0.0]
        self.ground = self.p[1]
        self.v = [0.0, 0.0, 0.0]
        self.q = list(UP)
        self.w = [0.0, 0.0, 0.0]  # body frame
        self.target = list(UP)
        self.throttle = 0.0
        self.held = set()
        self.was_manual = False
        self.swap_pitch = swap_pitch
        self.t = 0.0

    def manual(self):
        m = [0.0, 0.0, 0.0]
        w, s = ("s", "w") if self.swap_pitch else ("w", "s")
        if w in self.held:
            m[0] += 1
        if s in self.held:
            m[0] -= 1
        if "a" in self.held:
            m[2] += 1
        if "d" in self.held:
            m[2] -= 1
        return m

    def tap(self, key):
        if key == "z":
            self.throttle = 1.0

    def step(self, dt=fly.FRAME_S):
        if "shift" in self.held:
            self.throttle = min(1.0, self.throttle + dt)
        if "ctrl" in self.held:
            self.throttle = max(0.0, self.throttle - dt)
        m = self.manual()
        active = any(m)
        if self.was_manual and not active:
            self.target = list(self.q)
        self.was_manual = active
        err_q = fly.qmul(fly.qconj(self.q), self.target)
        if err_q[3] < 0:
            err_q = [-c for c in err_q]
        vn = fly.norm(err_q[:3])
        angle = 2 * math.atan2(vn, err_q[3])
        err = fly.scale(err_q[:3], angle / vn) if vn > 0 else [0.0, 0.0, 0.0]
        torque = []
        for i in range(3):
            if m[i] != 0:
                tq = m[i] * self.AUTHORITY
            else:
                tq = self.inertia * (self.KP * err[i] - self.KD * self.w[i])
            torque.append(max(-self.WHEEL_TORQUE, min(self.WHEEL_TORQUE, tq)))
        self.w = fly.add(self.w, fly.scale(torque, dt / self.inertia))
        wn = fly.norm(self.w)
        if wn > 0:
            dq = fly.qmul(self.q, [*fly.scale(self.w, math.sin(wn * dt / 2) / wn), math.cos(wn * dt / 2)])
            n = math.sqrt(sum(c * c for c in dq))
            self.q = [c / n for c in dq]
        thrust = self.THRUST * self.throttle if self.prop > 0 else 0.0
        mass = self.dry + self.prop
        a = fly.add(fly.scale(fly.nose(self.q), thrust / mass), [0.0, -fly.G, 0.0])
        self.v = fly.add(self.v, fly.scale(a, dt))
        self.p = fly.add(self.p, fly.scale(self.v, dt))
        if self.p[1] < self.ground:
            self.p[1], self.v = self.ground, [0.0, 0.0, 0.0]
        self.prop = max(0.0, self.prop - self.MDOT * self.throttle * dt)
        self.t += dt

    def snapshot(self):
        return {"time": self.t, "cockpit": {
            "position": list(self.p), "velocity": list(self.v), "orientation": list(self.q),
            "angular_velocity": fly.qrot(self.q, self.w), "throttle": self.throttle,
            "propellant_kg": self.prop}}


def fly_model(target, seconds=60.0, swap_pitch=False, floor_range=15.0, alpha_scale=1.0):
    """Flies the rocket at a fixed `target` as the live loop does: a snapshot every third frame, the
    pilot deciding on the last one it saw, keys applied from the next frame. Returns the closest
    approach, the closing speed then, and the time."""
    rocket = Rocket(inertia=5_000.0 / (0.257 * alpha_scale), swap_pitch=swap_pitch)
    pilot = fly.Pilot()
    rocket.tap("z")
    snap = rocket.snapshot()
    events = []  # (frame, key, action)
    frame, free_from = 0, 0
    best = (math.inf, 0.0, 0.0)
    while rocket.t < seconds:
        due = sorted((e for e in events if e[0] == frame), key=lambda e: e[2] == "press")
        for ev in due:
            (rocket.held.add if ev[2] == "press" else rocket.held.discard)(ev[1])
        events = [e for e in events if e[0] > frame]
        rocket.step()
        frame += 1
        if frame % 3 == 0:
            snap = rocket.snapshot()
        if frame >= free_from:
            e = fly.sub(target, snap["cockpit"]["position"])
            keys = pilot.decide(snap, list(target), (0.0, 0.0, 0.0), fly.norm(e) <= floor_range)
            end = frame + 1
            for k, start, stop in keys:
                a = frame + 1 + round(start / fly.FRAME_S)
                b = max(a + 1, frame + 1 + round(stop / fly.FRAME_S))
                events += [(a, k, "press"), (b, k, "release")]
                end = max(end, b)
            free_from = end + 3
        d = fly.norm(fly.sub(target, rocket.p))
        if d < best[0]:
            closing = fly.dot(rocket.v, fly.unit(fly.sub(target, rocket.p)))
            best = (d, closing, rocket.t)
    return best


class ModelInTheLoop(unittest.TestCase):
    TARGET = (25.0, 32.4, 20.0)

    def test_the_pilot_reaches_a_hovering_craft(self):
        d, closing, t = fly_model(self.TARGET)
        self.assertLess(d, 1.0, f"closest {d:.2f} m at {t:.1f} s")
        self.assertLessEqual(closing, 3.0, f"closing {closing:.2f} m/s at the closest point")

    def test_a_wrong_alpha_estimate_still_gets_there(self):
        for scale in (0.7, 1.4):
            d, closing, t = fly_model(self.TARGET, alpha_scale=scale)
            self.assertLess(d, 1.0, f"α×{scale}: closest {d:.2f} m at {t:.1f} s")

    def test_swapped_pitch_keys_never_get_there(self):
        d, _, t = fly_model(self.TARGET, swap_pitch=True)
        self.assertGreater(d, 5.0, f"closest {d:.2f} m at {t:.1f} s with W and S swapped")

    def test_two_keys_released_apart_change_the_first_released_turn(self):
        """The model's own check: with W held 0.4 s and A 0.2 s together, A's axis goes back to SAS
        on its old target once A is up while W is still held, so A's turn ends far from the one A
        alone gives (½·α·t², kept by the re-capture on full release)."""
        def lean_after(keys):
            r = Rocket()
            r.throttle = 0.0
            frame = 0
            for k, secs in keys:
                r.held.add(k)
            ends = {k: round(secs / fly.FRAME_S) for k, secs in keys}
            while frame < 240:
                for k, n in ends.items():
                    if frame == n:
                        r.held.discard(k)
                r.step()
                frame += 1
            return fly.qrot(fly.qconj(r.target), fly.nose(r.q)), fly.nose(r.q)

        _, alone = lean_after([("a", 0.2)])
        _, both = lean_after([("w", 0.4), ("a", 0.2)])
        self.assertAlmostEqual(alone[0], -0.5 * Rocket().AUTHORITY / Rocket().inertia * 0.2 ** 2,
                               delta=0.001, msg="A alone keeps ½·α·t²")
        self.assertGreater(abs(both[0] - alone[0]), 0.3 * abs(alone[0]),
                           f"A's lean toward −x: {both[0]:.5f} with W still held, {alone[0]:.5f} alone")


# -- checks ------------------------------------------------------------------------------------------

def verdict(**kw):
    v = {"seq": 1, "universe_time": 51.25, "impulse": 812.5, "vessels": ["v-a", "v-b"],
         "applied_to_us": True, "delta_v_mps": 0.1, "destroyed": False}
    v.update(kw)
    return v


class Verdicts(unittest.TestCase):
    def test_equal_verdicts_pass(self):
        ok, _ = fly.compare_verdicts(verdict(), verdict(vessels=["v-b", "v-a"]))
        self.assertTrue(ok)

    def test_each_field_that_differs_fails_by_name(self):
        for field, value in (("seq", 2), ("universe_time", 51.3), ("impulse", 800.0),
                             ("vessels", ["v-a", "v-c"]), ("applied_to_us", False)):
            ok, detail = fly.compare_verdicts(verdict(), verdict(**{field: value}))
            self.assertFalse(ok, field)
            self.assertIn(field, detail)

    def test_a_missing_verdict_fails(self):
        self.assertFalse(fly.compare_verdicts(verdict(), None)[0])

    def test_one_contact(self):
        self.assertTrue(fly.one_contact([1], [1], 1)[0])
        self.assertFalse(fly.one_contact([1, 2], [1], 1)[0], "a second seq on one bus")
        self.assertFalse(fly.one_contact([1], [1], 2)[0], "two relayed")

    def test_a_verdict_stays_latched_when_the_block_goes(self):
        f = fly.FlyIn(None, None, tempfile.gettempdir())
        f.latch("alpha", {"engagement": {"last_verdict": verdict(destroyed=None)}})
        f.latch("alpha", {"engagement": None})
        f.latch("alpha", {"engagement": {"last_verdict": verdict(destroyed=True)}})
        self.assertEqual([v["seq"] for v in f.verdicts["alpha"]], [1])
        self.assertIs(f.destroyed["alpha"], True)
        f.latch("alpha", {"engagement": {"last_verdict": verdict(destroyed=False)}})
        self.assertIs(f.destroyed["alpha"], True, "the first answer stays")

    def test_a_reformed_engagements_seq_1_is_a_second_verdict(self):
        f = fly.FlyIn(None, None, tempfile.gettempdir())
        f.latch("alpha", {"engagement": {"last_verdict": verdict()}})
        f.latch("alpha", {"engagement": {"last_verdict": verdict(universe_time=80.5)}})
        self.assertEqual(len(f.verdicts["alpha"]), 2)
        keys = [(v["seq"], v["universe_time"]) for v in f.verdicts["alpha"]]
        self.assertFalse(fly.one_contact(keys, keys[:1], 1)[0])

    def test_a_destroyed_craft_is_no_longer_flown(self):
        f = fly.FlyIn(None, None, tempfile.gettempdir())
        f.after_contact()
        self.assertEqual(f.phase, {"alpha": "retreat", "bravo": "retreat"})
        f.latch("alpha", {"engagement": {"last_verdict": verdict(destroyed=True)}})
        f.latch("bravo", {"engagement": {"last_verdict": verdict(destroyed=False)}})
        f.after_contact()
        self.assertEqual(f.phase, {"alpha": "destroyed", "bravo": "retreat"})
        self.assertIsNone(f.aim_alpha({"cockpit": {"position": [0.0, 30.0, 0.0]}}))


def sample(dpos=(0.0, 0.0, 0.0), drange=0.0, dclosing=0.0, label=None):
    tr = {"position": [10.0, 30.0, 0.0], "range": 20.0, "closing": 1.5}
    row = {"position": fly.add(tr["position"], list(dpos)), "range": 20.0 + drange,
           "closing": 1.5 + dclosing, "velocity": [0.0, 0.0, 0.0]}
    row["label"] = label or fly.range_line(row["range"], row["closing"])
    return {"row": row, "truth": tr}


BOUNDS = {"position": 1.0, "range": 0.5, "closing": 0.5}


class MarkerCheck(unittest.TestCase):
    def test_within_the_bounds_passes(self):
        self.assertTrue(fly.marker_check([sample(dpos=(0.2, 0.1, 0.0))] * 10, BOUNDS)[0])

    def test_a_marker_above_the_truth_fails_position_not_range(self):
        s = sample(dpos=(0.0, 2.0, 0.0), drange=0.1)
        ok, detail = fly.marker_check([sample()] * 9 + [s], BOUNDS)
        self.assertFalse(ok)
        self.assertIn("position", detail)

    def test_range_and_closing_each_fail_by_name(self):
        for kw, name in (({"drange": 0.8}, "range"), ({"dclosing": 0.8}, "closing")):
            ok, detail = fly.marker_check([sample()] * 9 + [sample(**kw)], BOUNDS)
            self.assertFalse(ok, name)
            self.assertIn(name, detail)

    def test_too_few_samples_are_vacuous(self):
        ok, detail = fly.marker_check([sample()] * 9, BOUNDS)
        self.assertFalse(ok)
        self.assertIn("fewer than 10", detail)

    def test_a_label_that_does_not_read_its_row_fails(self):
        good = [sample()] * 9
        self.assertTrue(fly.label_check(good)[0])
        self.assertTrue(fly.marker_check(good + [sample(label="21 m · closing 2 m/s")], BOUNDS)[0],
                        "the marker bounds are not the label's check")
        ok, detail = fly.label_check(good + [sample(label="21 m · closing 2 m/s")])
        self.assertFalse(ok)
        self.assertIn("label", detail)

    def test_the_label_reads_as_the_game_formats_it(self):
        self.assertEqual(fly.range_line(1_234.0, -3.0), "1.23 km · opening 3 m/s")
        self.assertEqual(fly.range_line(392.4, -13.2), "392 m · opening 13 m/s")
        self.assertEqual(fly.range_line(14.0, 0.4), "14 m · steady")

    def test_truth_carries_the_target_to_the_own_clock(self):
        target = {"position": [10.0, 30.0, 0.0], "velocity": [1.0, 0.0, 0.0]}
        own = {"position": [0.0, 30.0, 0.0], "velocity": [3.0, 0.0, 0.0]}
        tr = fly.truth(target, 100.0, own, 100.5)
        self.assertEqual(tr["position"], [10.5, 30.0, 0.0])
        self.assertAlmostEqual(tr["range"], 10.5)
        self.assertAlmostEqual(tr["closing"], 2.0)


class KeysOnly(unittest.TestCase):
    PORTS = {7098, 7099}

    def log(self, *posts):
        return [{"t": 5.0, "method": "POST", "port": 7099, "path": p} for p in posts] + [
            {"t": 1.0, "method": "POST", "port": 7099, "path": "/debug"},
            {"t": 5.0, "method": "POST", "port": 7096, "path": "/handshake"}]

    def test_input_only_passes(self):
        self.assertTrue(fly.keys_only(self.log("/input", "/input"), 2.0, self.PORTS)[0])

    def test_a_command_post_fails(self):
        ok, detail = fly.keys_only(self.log("/input", "/command"), 2.0, self.PORTS)
        self.assertFalse(ok)
        self.assertIn("/command", detail)

    def test_no_posts_is_vacuous(self):
        self.assertFalse(fly.keys_only(self.log(), 2.0, self.PORTS)[0])


class Limits(unittest.TestCase):
    def test_propellant_and_power(self):
        self.assertIsNone(fly.limit_reason({"cockpit": {"propellant_kg": 900.0}}, 300.0))
        self.assertIn("propellant", fly.limit_reason({"cockpit": {"propellant_kg": 250.0}}, 300.0))
        self.assertIn("offline", fly.limit_reason(
            {"cockpit": {"propellant_kg": 900.0}, "active": {"assist_offline": True}}, 300.0))


class Preflight(unittest.TestCase):
    def test_a_held_port_refuses_by_name(self):
        with socket.socket() as s:
            s.bind(("127.0.0.1", 0))
            s.listen()
            port = s.getsockname()[1]
            with self.assertRaises(fly.Refused) as cm:
                fly.check_ports({"alpha bus": port})
        self.assertIn(f"alpha bus {port}", str(cm.exception))
        self.assertEqual(fly.exit_code(cm.exception), 2)

    def test_another_listener_refuses_naming_both_pids(self):
        ss = 'LISTEN 0 128 127.0.0.1:7098 0.0.0.0:* users:(("sounding",pid=4242,fd=31))'
        fly.check_listener("alpha bus", 7098, 4242, ss)
        with self.assertRaises(fly.Refused) as cm:
            fly.check_listener("alpha bus", 7098, 1111, ss)
        self.assertIn("4242", str(cm.exception))
        self.assertIn("1111", str(cm.exception))

    def test_a_missing_binary_refuses_by_name(self):
        with tempfile.TemporaryDirectory() as d:
            for b in ("sounding", "sounding_server"):
                (Path(d) / b).write_text("")
            with self.assertRaises(fly.Refused) as cm:
                fly.check_binaries(d)
            self.assertIn("sounding_participant", str(cm.exception))
            (Path(d) / "sounding_participant").write_text("")
            fly.check_binaries(d)

    def test_input_must_refuse_a_bad_key(self):
        fly.check_input_answer("alpha", 400)
        for code in (404, None):
            with self.assertRaises(fly.Refused):
                fly.check_input_answer("alpha", code)

    def test_a_slow_sim_refuses(self):
        fly.check_sim_rate({7098: 0.99, 7099: 0.95}, 0.9)
        with self.assertRaises(fly.Refused) as cm:
            fly.check_sim_rate({7098: 0.99, 7099: 0.6}, 0.9)
        self.assertIn("7099", str(cm.exception))

    def test_a_missing_or_empty_log_is_not_clean(self):
        self.assertFalse(fly.log_present("")[0])
        self.assertFalse(fly.log_present("  \n")[0])
        self.assertTrue(fly.log_present("INFO started")[0])

    def test_logs_clean(self):
        self.assertTrue(fly.log_clean("INFO ok\nWARN fine")[0])
        self.assertFalse(fly.log_clean("ERROR Path not found: assets/x.glb")[0])
        self.assertFalse(fly.log_clean("thread 'main' panicked at src/x.rs:1")[0])

    def test_the_tree_digest_ignores_where_the_tree_is_checked_out(self):
        with tempfile.TemporaryDirectory() as a, tempfile.TemporaryDirectory() as b:
            for root in (a, b):
                (Path(root) / "crates").mkdir()
                (Path(root) / "crates" / "lib.rs").write_text("fn main() {}")
                (Path(root) / "tmp").mkdir()
                (Path(root) / "tmp" / "run.log").write_text(root)
            (Path(a) / ".git").write_text("gitdir: /elsewhere")  # a worktree
            (Path(b) / ".git").mkdir()  # a clone
            (Path(b) / ".git" / "HEAD").write_text("ref: refs/heads/main")
            (Path(b) / "sounding-screenshot-7098.png").write_bytes(b"png")
            self.assertEqual(fly.tree_digest(a), fly.tree_digest(b))
            self.assertEqual(fly.tree_digest(a)[0], 1)
            (Path(a) / "crates" / "lib.rs").write_text("fn main() { }")
            self.assertNotEqual(fly.tree_digest(a), fly.tree_digest(b), "content still counts")

    def test_exit_codes(self):
        self.assertEqual(fly.exit_code(None), 0)
        self.assertEqual(fly.exit_code(fly.FlyInFailure("x")), 1)
        self.assertEqual(fly.exit_code(mp_e2e.ChildExited("x")), 1)


# -- the failure path against stub buses ---------------------------------------------------------

class StubBus:
    """A bus on loopback serving telemetry from `state(t)` and recording every POST."""

    def __init__(self, state):
        self.state, self.posts, self.t0 = state, [], time.monotonic()
        stub = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def do_GET(self):
                if self.path == "/screenshot":  # a capture that never arrives
                    body = json.dumps({"ok": True, "path": "/nonexistent/shot.png"}).encode()
                else:
                    body = json.dumps(stub.state(time.monotonic() - stub.t0)).encode()
                self.send_response(200)
                self.end_headers()
                self.wfile.write(body)

            def do_POST(self):
                n = int(self.headers.get("content-length", 0))
                stub.posts.append((self.path, json.loads(self.rfile.read(n) or b"{}")))
                self.send_response(200)
                self.end_headers()
                self.wfile.write(b'{"ok":true}')

        self.server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        self.port = self.server.server_address[1]
        threading.Thread(target=self.server.serve_forever, daemon=True).start()

    def close(self):
        self.server.shutdown()
        self.server.server_close()

    def keys(self):
        return [(b["key"]["key"], b["key"]["action"]) for p, b in self.posts if p == "/input"]


def cockpit_at(pos, t, propellant=4000.0, view="chase", targets=()):
    return {"time": t, "scenario": {"elapsed": t}, "cockpit": {
        "position": list(pos), "velocity": [0.0, 0.0, 0.0], "orientation": [0.0, 0.0, 0.0, 1.0],
        "angular_velocity": [0.0, 0.0, 0.0], "throttle": 0.3, "propellant_kg": propellant,
        "sas": "hold", "view": view, "targets": list(targets)}}


def plan(**kw):
    p = fly.Plan(settle_timeout=3.0, engage_timeout=1.0, view_timeout=1.0, contact_timeout=1.0)
    for k, v in kw.items():
        setattr(p, k, v)
    return p


class FailurePath(unittest.TestCase):
    def setUp(self):
        self.out = Path(tempfile.mkdtemp())
        # Alpha sits on its hold point; bravo on the pad, never engaged.
        self.alpha = StubBus(lambda t: cockpit_at((25.0, 30.0, 20.0), t))
        self.bravo = StubBus(lambda t: cockpit_at((0.0, 2.4, 0.0), t))
        self.log, self.lock = [], threading.Lock()

    def tearDown(self):
        self.alpha.close()
        self.bravo.close()

    def buses(self):
        return fly.Bus("alpha", self.alpha.port), fly.Bus("bravo", self.bravo.port)

    def run_bounded(self, f, seconds=20.0):
        """Runs `f.run()` on a thread under a deadline; returns the exception it ended with."""
        box = {}

        def go():
            try:
                f.run()
            except Exception as e:
                box["e"] = e
        th = threading.Thread(target=go, daemon=True)
        th.start()
        th.join(seconds)
        self.assertFalse(th.is_alive(), "the run did not end within its deadline")
        for fl in f.flights:
            fl.stop.set()
            fl.join(5)
        return box.get("e")

    def assert_every_press_released(self, stub):
        held = set()
        for k, action in stub.keys():
            if action == "press":
                held.add(k)
            elif action == "release":
                held.discard(k)
        self.assertEqual(held, set(), f"keys left held: {held}")

    def test_no_engagement_fails_the_wait_by_name(self):
        a, b = self.buses()
        f = fly.FlyIn(a, b, self.out, plan=plan())
        e = self.run_bounded(f)
        self.assertIsInstance(e, fly.FlyInFailure)
        self.assertIn("engagement", str(e))
        self.assertEqual(fly.exit_code(e), 1)
        self.assertIn(("z", "tap"), self.alpha.keys())
        self.assertIn(("z", "tap"), self.bravo.keys())
        self.assert_every_press_released(self.alpha)
        self.assert_every_press_released(self.bravo)

    def test_a_target_that_never_settles_fails_naming_the_wait(self):
        self.alpha.state = lambda t: cockpit_at((0.0, 2.4, 0.0), t)
        a, b = self.buses()
        e = self.run_bounded(fly.FlyIn(a, b, self.out, plan=plan()))
        self.assertIn("alpha holding its point", str(e))

    def test_propellant_under_the_floor_fails_naming_it(self):
        self.alpha.state = lambda t: cockpit_at((0.0, 2.4, 0.0), t, propellant=100.0)
        a, b = self.buses()
        e = self.run_bounded(fly.FlyIn(a, b, self.out, plan=plan()))
        self.assertIn("propellant", str(e))

    def test_a_child_that_exits_ends_the_run(self):
        def gone():
            raise mp_e2e.ChildExited("alpha (pid 1) exited with 1")
        a, b = self.buses()
        e = self.run_bounded(fly.FlyIn(a, b, self.out, plan=plan(), alive=gone))
        self.assertIsInstance(e, mp_e2e.ChildExited)
        self.assertEqual(fly.exit_code(e), 1)

    def test_a_failure_while_a_key_is_held_releases_it(self):
        a, _ = self.buses()
        kb = fly.Keyboard(a)
        original = a.key
        calls = []

        def key(k, action):
            calls.append((k, action))
            original(k, action)
            if action == "press" and k == "w":
                raise OSError("the bus went away mid-hold")
        a.key = key
        with self.assertRaises(OSError):
            kb.hold([("shift", 0.0, 0.05), ("w", 0.0, 0.2)])
        self.assertIn(("w", "release"), calls)
        self.assertIn(("shift", "release"), calls)
        self.assert_every_press_released(self.alpha)

    def test_screenshots_never_hold_up_the_caller(self):
        a, b = self.buses()
        f = fly.FlyIn(a, b, self.out, plan=plan())
        t0 = time.monotonic()
        f.shoot("finding")
        self.assertLess(time.monotonic() - t0, 1.0, "shoot returned only once the captures did")
        self.assertEqual(len(f.shot_threads), 2)

    def test_every_request_is_logged(self):
        """Through the bus client and through `mp_e2e`'s own helpers alike."""
        a, _ = self.buses()
        log = fly.RequestLog()
        log.install()
        try:
            a.key("z", "tap")
            a.telemetry()
            mp_e2e.http(self.bravo.port, "/debug", {"join_subspace": "x"})
        finally:
            log.remove()
        a.telemetry()  # after `remove`: not logged
        self.assertEqual([(r["method"], r["port"], r["path"]) for r in log.entries],
                         [("POST", self.alpha.port, "/input"), ("GET", self.alpha.port, "/telemetry"),
                          ("POST", self.bravo.port, "/debug")])
        self.assertEqual(log.entries[0]["body"], {"key": {"key": "z", "action": "tap"}})

    def test_shots_on_one_bus_never_overlap(self):
        a, b = self.buses()
        f = fly.FlyIn(a, b, self.out, plan=plan())
        live, worst, lock = {}, {}, threading.Lock()

        def slow_copy(src, dest, timeout):
            name = Path(dest).name.split("-")[1]
            with lock:
                live[name] = live.get(name, 0) + 1
                worst[name] = max(worst.get(name, 0), live[name])
            time.sleep(0.2)
            with lock:
                live[name] -= 1
        orig = mp_e2e.copy_whole_png
        mp_e2e.copy_whole_png = slow_copy
        try:
            f.shoot("approach")
            f.shoot("impact")
            for th in f.shot_threads:
                th.join(5)
        finally:
            mp_e2e.copy_whole_png = orig
        self.assertEqual(worst, {"alpha.png": 1, "bravo.png": 1})

    def test_sas_off_is_toggled_to_hold_once(self):
        state = {"sas": "off"}

        def bus_state(t):
            snap = cockpit_at((0.0, 2.4, 0.0), t)
            snap["cockpit"]["sas"] = state["sas"]
            if any(k == ("t", "tap") for k in self.alpha.keys()):
                state["sas"] = "hold"
            return snap
        self.alpha.state = bus_state
        a, b = self.buses()
        f = fly.FlyIn(a, b, self.out, plan=plan())
        f.ensure_sas_hold(a)
        self.assertEqual([k for k in self.alpha.keys() if k[0] == "t"], [("t", "tap")])
        f.ensure_sas_hold(b)
        self.assertEqual([k for k in self.bravo.keys() if k[0] == "t"], [], "hold already")

    def test_a_verdict_before_the_approach_refuses_it(self):
        engaged = lambda pos: (lambda t: {**cockpit_at(pos, t, view="target"), "engagement": {
            "members": [{"player": "alpha", "presence": True}], "last_verdict": verdict()}})
        self.alpha.state = engaged((25.0, 30.0, 20.0))
        self.bravo.state = engaged((0.0, 2.4, 0.0))
        a, b = self.buses()
        f = fly.FlyIn(a, b, self.out, plan=plan())
        e = self.run_bounded(f)
        self.assertIsInstance(e, fly.FlyInFailure)
        self.assertIn("before the approach", str(e))

    def test_write_fatal_holds_both_buses_and_the_failed_wait(self):
        """`write_fatal`, which `main` calls on any failure: the error, both buses' telemetry and
        the last marker samples."""
        a, b = self.buses()
        f = fly.FlyIn(a, b, self.out, plan=plan())
        e = self.run_bounded(f)
        fly.write_fatal(self.out, e, f, (("alpha", a), ("bravo", b)))
        fatal = json.loads((self.out / "fatal.json").read_text())
        self.assertIn("engagement", fatal["error"])
        self.assertIn("cockpit", fatal["alpha"])
        self.assertIn("cockpit", fatal["bravo"])
        self.assertIn("last_samples", fatal)

    def test_write_fatal_takes_the_runs_final_telemetry_for_a_failed_check(self):
        a, b = self.buses()
        f = fly.FlyIn(a, b, self.out, plan=plan())
        final = {"alpha": {"marker": "a"}, "bravo": {"marker": "b"}}
        fly.write_fatal(self.out, "failed: one contact", f, (("alpha", a), ("bravo", b)), final=final)
        fatal = json.loads((self.out / "fatal.json").read_text())
        self.assertEqual(fatal["error"], "failed: one contact")
        self.assertEqual((fatal["alpha"], fatal["bravo"]), (final["alpha"], final["bravo"]))


if __name__ == "__main__":
    unittest.main()
