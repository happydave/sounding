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

    def test_no_doublet_while_the_craft_spins(self):
        """Past the settle time a doublet still waits for the spin rate (WI 3343)."""
        def key(omega, settled):
            k = fly.attitude_key(UP, tilted([0, 0, 1], 2.0), list(omega), self.g, settled=settled)
            return k[0] if k else None
        self.assertIsNone(key((0.2, 0.0, 0.0), True), "spinning at 0.2 rad/s, settle time passed")
        self.assertEqual(key((0.03, 0.0, 0.0), True), "w", "under the spin rate, settle time passed")
        self.assertIsNone(key((0.03, 0.0, 0.0), False), "over the settle rate, inside the settle time")

    def test_one_doublet_can_undo_a_large_lean(self):
        """Recovering from the contact; otherwise the 0.6 s cap holds."""
        long = self.g.recover_hold_s
        k = fly.attitude_key(UP, tilted([0, 0, 1], 15.0), [0, 0, 0], self.g, max_hold=long)
        self.assertEqual(k[0], "w")
        self.assertAlmostEqual(k[1], 61 * fly.FRAME_S, msg="√(15°/α) = 1.009 s, in whole frames")
        self.assertAlmostEqual(fly.attitude_key(UP, tilted([0, 0, 1], 25.0), [0, 0, 0], self.g, max_hold=long)[1],
                               72 * fly.FRAME_S, msg="√(25°/α) = 1.303 s, held to the 1.2 s cap")
        self.assertAlmostEqual(fly.attitude_key(UP, tilted([0, 0, 1], 15.0), [0, 0, 0], self.g)[1], 0.6)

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


class SpinAbort(unittest.TestCase):
    """A turn the doublet did not make, measured against the doublet's own rate (WI 3343)."""

    def test_a_turn_beside_the_doublets_own(self):
        g = fly.Gains()
        own = g.alpha * 0.3  # W at τ 0.3 of a 0.6 s doublet: +0.0771 about x; threshold 0.1386

        def hit(omega, tau=0.3, hold=0.6):
            return fly.spin_abort(list(omega), UP, "w", tau, hold, g)
        self.assertFalse(hit((own + 0.13, 0.0, 0.0)))
        self.assertTrue(hit((own + 0.15, 0.0, 0.0)))
        self.assertTrue(hit((own - 0.15, 0.0, 0.0)), "a turn against the doublet; |ω| alone is 0.073")
        self.assertFalse(hit((0.0, 0.0, 0.09), tau=1.3), "past 2·hold the threshold is the margin")
        self.assertTrue(hit((0.0, 0.0, 0.11), tau=1.3))

    def test_the_rate_is_the_doublets_own_in_the_world_frame(self):
        g = fly.Gains()
        for got, want in zip(fly.doublet_rate("s", 0.9, 0.6, g), (-g.alpha * 0.3, 0.0, 0.0)):
            self.assertAlmostEqual(got, want, msg="S, falling: α·(2·hold − τ) about −x")
        self.assertEqual(fly.doublet_rate("a", 1.3, 0.6, g), [0.0, 0.0, 0.0])
        # Yawed 90°, body +x lies along a world horizontal other than +x. At the doublet's peak (τ 0.6,
        # own rate 0.154, threshold 0.177) the own turn left unrotated would be 0.218 away.
        yawed = qaxis([0.0, 1.0, 0.0], 90.0)
        own = fly.qrot(yawed, fly.doublet_rate("w", 0.6, 0.6, g))
        self.assertGreater(abs(own[2]), 0.15, "body +x lies along world z")
        self.assertFalse(fly.spin_abort(own, yawed, "w", 0.6, 0.6, g), "the doublet's own turn, in the world frame")
        self.assertTrue(fly.spin_abort([own[0] + 0.2, own[1], own[2]], yawed, "w", 0.6, 0.6, g))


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


class RecoveryThrottle(unittest.TestCase):
    """While recovering, a lean past `cut_lean_deg` cuts the throttle to the vertical component of
    the thrust the guidance wants; a craft sinking faster than `v_max_v` is not cut."""

    def decide(self, lean_deg, throttle=0.6, vy=0.0, recovering=True, pilot=None, t=0.0, doublet_due=False):
        """One decide for a still craft at its aim. No doublet is due unless `doublet_due`, as during
        the spin wait."""
        pilot = pilot or fly.Pilot()
        pilot.recovering = recovering
        if not doublet_due:
            pilot.attitude_free_at = math.inf
        snap = {"time": t, "cockpit": {
            "position": [0.0, 30.0, 0.0], "velocity": [0.0, vy, 0.0], "orientation": qaxis([1, 0, 0], lean_deg),
            "angular_velocity": [0.0, 0.0, 0.0], "throttle": throttle}}
        keys = pilot.decide(snap, [0.0, 30.0, 0.0])
        self.attitude = [k for k in keys if k[0] in fly.ATTITUDE_KEYS]
        return [k for k in keys if k[0] in ("shift", "ctrl")], pilot

    def test_a_lean_past_the_cut_throttles_back_to_the_vertical_component(self):
        keys, pilot = self.decide(30.0)
        # 0.62 · cos 30° = 0.5369; today's law asks 0.62, which is Shift.
        self.assertEqual(len(keys), 1)
        self.assertEqual(keys[0][0], "ctrl")
        self.assertAlmostEqual(keys[0][2], 0.6 - 0.62 * math.cos(math.radians(30.0)), places=6)
        self.assertAlmostEqual(pilot.last["lean"], 30.0, places=2)
        self.assertTrue(pilot.last["cut"])

    def test_no_cut_under_the_lean_or_outside_the_recovery(self):
        for lean, recovering in ((19.0, True), (30.0, False)):
            with self.subTest(lean=lean, recovering=recovering):
                keys, pilot = self.decide(lean, recovering=recovering)
                self.assertEqual([k[0] for k in keys], ["shift"])
                self.assertFalse(pilot.last["cut"])

    def test_a_lean_at_the_threshold_is_not_cut(self):
        _, probe = self.decide(25.0)
        pilot = fly.Pilot()
        pilot.gains.cut_lean_deg = probe.last["lean"]
        keys, pilot = self.decide(25.0, pilot=pilot)
        self.assertFalse(pilot.last["cut"], "the cut acts only past the threshold")
        self.assertEqual([k[0] for k in keys], ["shift"])

    def test_the_sink_guard(self):
        # Descending at 2.5 m/s the guidance asks 11.1042 m/s²: cut to 0.605, below the throttle.
        keys, pilot = self.decide(30.0, throttle=0.65, vy=-2.5)
        self.assertEqual([k[0] for k in keys], ["ctrl"])
        self.assertTrue(pilot.last["cut"])
        # Faster than v_max_v (3 m/s): today's law, 0.7301, above the throttle.
        keys, pilot = self.decide(30.0, throttle=0.65, vy=-3.5)
        self.assertEqual([k[0] for k in keys], ["shift"])
        self.assertFalse(pilot.last["cut"])

    def test_past_ninety_degrees_the_cut_throttle_is_zero(self):
        # Unclamped, cos 120° would ask −0.31 (Ctrl for the 0.4 s cap); |cos| would ask 0.31 (Shift).
        keys, _ = self.decide(120.0, throttle=0.1)
        self.assertEqual(len(keys), 1)
        self.assertEqual(keys[0][0], "ctrl")
        self.assertAlmostEqual(keys[0][2], 0.1)

    def test_the_hover_estimate_is_held_while_cut(self):
        for recovering, want in ((True, 0.62), (False, 0.62 + 0.03 * 2.5 * 0.5)):
            with self.subTest(recovering=recovering):
                pilot = fly.Pilot()
                self.decide(30.0, vy=-2.5, recovering=recovering, pilot=pilot, t=10.0)
                self.decide(30.0, vy=-2.5, recovering=recovering, pilot=pilot, t=10.5)
                self.assertAlmostEqual(pilot.hover, want)
                self.assertEqual(pilot.last_t, 10.5)

    def test_the_step_after_a_cut_does_not_integrate_the_hover_estimate(self):
        pilot = fly.Pilot()
        self.decide(30.0, vy=-2.5, pilot=pilot, t=10.0)
        self.assertTrue(pilot.last["cut"])
        keys, _ = self.decide(19.0, vy=-2.5, pilot=pilot, t=10.5)
        self.assertFalse(pilot.last["cut"])
        self.assertAlmostEqual(pilot.hover, 0.62, msg="the sink flown under the cut is not integrated")
        # Its throttle comes from the estimate before any integration: 0.62 · 11.1042 / G = 0.6986.
        self.assertEqual([k[0] for k in keys], ["shift"])
        self.assertAlmostEqual(keys[0][2], 0.62 * fly.norm(pilot.last["thrust"]) / fly.G - 0.6, places=6)
        self.assertAlmostEqual(keys[0][2], 0.0986, places=3)
        self.decide(19.0, vy=-2.5, pilot=pilot, t=11.0)
        self.assertAlmostEqual(pilot.hover, 0.62 + 0.03 * 2.5 * 0.5, msg="the next step integrates its own interval")
        self.assertEqual(pilot.last_t, 11.0)

    def test_a_step_that_presses_a_doublet_is_not_cut(self):
        keys, pilot = self.decide(30.0, doublet_due=True)
        self.assertTrue(self.attitude, "a doublet is due for a still craft 30° off its thrust")
        self.assertFalse(pilot.last["cut"])
        self.assertEqual([k[0] for k in keys], ["shift"], "today's law: 0.62, above the throttle")
        self.assertIsNotNone(pilot.hold)


class RecoveryBraking(unittest.TestCase):
    def test_the_recovery_brakes_at_ten_degrees(self):
        for recovering, want in ((True, 10.0), (False, 8.0)):
            with self.subTest(recovering=recovering):
                pilot = fly.Pilot()
                pilot.recovering = recovering
                snap = {"time": 0.0, "cockpit": {
                    "position": [0.0, 30.0, 0.0], "velocity": [0.0, 0.0, -10.0], "orientation": list(UP),
                    "angular_velocity": [0.0, 0.0, 0.0], "throttle": 0.6}}
                pilot.decide(snap, [0.0, 30.0, 0.0])
                tilt = math.degrees(math.acos(fly.unit(pilot.last["thrust"])[1]))
                self.assertAlmostEqual(tilt, want, places=2)

    def test_the_recovery_tilt_stays_under_the_ceiling(self):
        self.assertLessEqual(fly.Gains().recover_tilt_deg, 10.0)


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


def fly_model_hit(spin, key_at_hit=None, hold_point=(25.0, 30.0, 20.0), hit_at=40.0, after=25.0,
                  dv=(0.0, 0.0, 1.5), back=8.0, alpha_scale=1.0):
    """Flies the rocket to `hold_point`, hits it at `hit_at` (adds `dv` and a turn of `spin` rad/s
    about world +x), then flies the retreat `back` m along the hit, with `Flight`'s abort checked on
    each snapshot while an attitude key is held or due. `key_at_hit` is a doublet `(key, hold)` begun
    0.1 s before the hit. Returns the hit-relative time from which the craft stayed settled
    (`fly.settled`, default plan) to the end, or None; the peak speed after the hit; and the aborts
    before and after it."""
    rocket = Rocket(inertia=5_000.0 / (0.257 * alpha_scale))
    pilot = fly.Pilot()
    plan = fly.Plan()
    rocket.tap("z")
    snap = rocket.snapshot()
    events, frame, free_from, aim = [], 0, 0, list(hold_point)
    hit_frame = round(hit_at / fly.FRAME_S)
    hold, doublet = None, None  # the doublet being checked: its half-length, its first key and frame
    settled_from, peak, aborts = None, 0.0, [0, 0]
    while rocket.t < hit_at + after:
        if frame == hit_frame:
            pilot.recovering = True
            rocket.v = fly.add(rocket.v, list(dv))
            rocket.w = fly.add(rocket.w, fly.qrot(fly.qconj(rocket.q), [spin, 0.0, 0.0]))
            aim = fly.add(rocket.p, fly.scale(fly.unit([dv[0], 0.0, dv[2]]), back))
        if key_at_hit and frame == hit_frame - 6:
            k, hold = key_at_hit
            doublet = (k, frame)
            for kk, start, stop in fly.attitude_doublet(k, hold):
                events += [(frame + round(start / fly.FRAME_S), kk, "press"),
                           (frame + round(stop / fly.FRAME_S), kk, "release")]
            free_from = frame + round(2 * hold / fly.FRAME_S) + 3
        due = sorted((e for e in events if e[0] == frame), key=lambda e: e[2] == "press")
        for ev in due:
            (rocket.held.add if ev[2] == "press" else rocket.held.discard)(ev[1])
        events = [e for e in events if e[0] > frame]
        rocket.step()
        frame += 1
        if frame % 3 == 0:
            snap = rocket.snapshot()
            c = snap["cockpit"]
            attitude = [e for e in events if e[1] in fly.ATTITUDE_KEYS]
            if attitude and doublet and fly.spin_abort(c["angular_velocity"], c["orientation"], doublet[0],
                                                       (frame - doublet[1]) * fly.FRAME_S, hold, pilot.gains):
                aborts[frame > hit_frame] += 1
                events = [e for e in events if e[1] not in fly.ATTITUDE_KEYS]
                rocket.held -= fly.ATTITUDE_KEYS
                pilot.on_abort(snap["time"])
                free_from = frame + 1
        if frame >= free_from and not (key_at_hit and hit_frame - 6 <= frame < hit_frame):
            keys = pilot.decide(snap, list(aim), (0.0, 0.0, 0.0), False)
            if pilot.hold:
                hold = pilot.hold
                doublet = (next(k for k, start, _ in keys if k in fly.ATTITUDE_KEYS and start == 0.0), frame + 1)
            end = frame + 1
            for k, start, stop in keys:
                a = frame + 1 + round(start / fly.FRAME_S)
                b = max(a + 1, frame + 1 + round(stop / fly.FRAME_S))
                events += [(a, k, "press"), (b, k, "release")]
                end = max(end, b)
            free_from = end + 3
        if frame > hit_frame:
            t = rocket.t - hit_at
            peak = max(peak, fly.norm(rocket.v))
            if fly.settled({"position": rocket.p, "velocity": rocket.v}, aim, plan):
                settled_from = t if settled_from is None else settled_from
            else:
                settled_from = None
    return settled_from, peak, aborts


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

    def test_the_retreat_settles_after_a_hit_that_turns_the_craft(self):
        """A contact's Δv and turn, with no key held and with a doublet held through it (WI 3343's
        two live shapes): the craft settles at its retreat point and holds it for 2 s or more."""
        for key_at_hit in (None, ("s", 0.6), ("w", 0.6), ("a", 1.2)):
            with self.subTest(key_at_hit=key_at_hit):
                settled_from, peak, aborts = fly_model_hit(0.4, key_at_hit)
                self.assertIsNotNone(settled_from, f"never settled; peak {peak:.1f} m/s")
                self.assertLessEqual(settled_from, 23.0, f"settled from {settled_from:.1f} s; peak {peak:.1f} m/s")
                self.assertEqual(aborts[0], 0, "a release before the hit, of the pilot's own doublet")

    def test_the_retreat_settles_after_a_hit_that_leans_the_craft_25_degrees(self):
        """A 0.6 rad/s hit swings the craft to 24.8°: with the throttle cut and the 10° braking it
        settles within 38 s and holds for the last 2 s of the 40."""
        for spin in (0.6, -0.6):
            with self.subTest(spin=spin):
                settled_from, peak, _ = fly_model_hit(spin, None, after=40.0)
                self.assertIsNotNone(settled_from, f"never settled; peak {peak:.1f} m/s")
                self.assertLessEqual(settled_from, 38.0, f"settled from {settled_from:.1f} s; peak {peak:.1f} m/s")

    def test_the_pilots_own_doublets_are_not_released_with_alpha_off(self):
        """The tolerance covers an α off by half: with the craft turning 1.4 times faster than the
        pilot expects, a 0.2 rad/s hit still settles and no doublet is released before it."""
        settled_from, peak, aborts = fly_model_hit(0.2, None, alpha_scale=1.4)
        self.assertIsNotNone(settled_from, f"never settled; peak {peak:.1f} m/s")
        self.assertLessEqual(settled_from, 23.0)
        self.assertEqual(aborts[0], 0)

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


class AfterPhase(unittest.TestCase):
    """The after phase's end and the retreat assertion (WI 3343)."""

    def test_the_phase_ends_on_a_held_settle_or_the_timeout(self):
        p = fly.Plan()  # after_s 4, destroyed_timeout 10, after_timeout_s 40, settle_hold_s 2
        cases = [  # elapsed, answered, settled_from, ends
            (3.9, True, 0.0, False),
            (4.1, True, 2.0, True),
            (4.1, True, 3.0, False),   # settled for only 1.1 s
            (4.1, True, None, False),
            (10.1, True, None, False),  # the destroyed timeout does not end an unsettled phase
            (39.9, True, None, False),
            (40.1, True, None, True),
            (4.1, False, 2.0, False),
            (10.1, False, 2.0, True),
            (10.1, False, None, False),
        ]
        for elapsed, answered, settled_from, ends in cases:
            with self.subTest(elapsed=elapsed, answered=answered, settled_from=settled_from):
                self.assertEqual(fly.after_done(elapsed, p, answered, settled_from), ends)

    def test_the_retreat_settles_within_the_cap_at_its_point(self):
        points = {"alpha": [0.0, 30.0, 0.0], "bravo": [20.0, 30.0, 0.0]}
        flown = {"alpha": False, "bravo": False}
        both = {"alpha": True, "bravo": True}

        def last(speed_a, dist_a):
            return {"alpha": {"cockpit": {"velocity": [speed_a, 0.0, 0.0], "position": [dist_a, 30.0, 0.0]}},
                    "bravo": {"cockpit": {"velocity": [0.0, 0.0, 0.0], "position": [20.0, 30.0, 0.0]}}}
        ok, detail = fly.retreat_check(last(2.9, 2.5), points, flown, both, 3.0, 3.0)
        self.assertTrue(ok, detail)
        # Within the cap and the radius at the end, but the phase ended on its timeout with alpha not
        # held at its point.
        ok, detail = fly.retreat_check(last(2.0, 1.0), points, flown, {"alpha": False, "bravo": True}, 3.0, 3.0)
        self.assertFalse(ok)
        self.assertIn("alpha 2.00 m/s, 1.0 m — not held at its point", detail)
        self.assertNotIn("bravo 0.00 m/s, 0.0 m —", detail)
        ok, detail = fly.retreat_check(last(3.1, 2.5), points, flown, both, 3.0, 3.0)
        self.assertFalse(ok)
        self.assertIn("speed 3.10", detail)
        ok, detail = fly.retreat_check(last(0.5, 3.5), points, flown, both, 3.0, 3.0)
        self.assertFalse(ok)
        self.assertIn("3.5 m from its point", detail)
        ok, detail = fly.retreat_check(last(9.0, 50.0), {"alpha": None, "bravo": points["bravo"]},
                                       {"alpha": True, "bravo": False}, {"alpha": False, "bravo": True}, 3.0, 3.0)
        self.assertTrue(ok, detail)
        self.assertIn("alpha destroyed, not flown", detail)
        ok, detail = fly.retreat_check(last(0.0, 0.0), {"alpha": None, "bravo": points["bravo"]},
                                       flown, both, 3.0, 3.0)
        self.assertFalse(ok)
        self.assertIn("alpha: no retreat point", detail)
        ok, detail = fly.retreat_check({}, {}, {"alpha": True, "bravo": True}, {}, 3.0, 3.0)
        self.assertTrue(ok, detail)
        self.assertIn("no craft flown", detail)


class Settled(unittest.TestCase):
    def test_settled_needs_both_slow_and_close(self):
        p = fly.Plan()
        point = [0.0, 30.0, 0.0]

        def c(speed, dist):
            return {"velocity": [speed, 0.0, 0.0], "position": [dist, 30.0, 0.0]}
        self.assertTrue(fly.settled(c(0.9, 2.9), point, p))
        self.assertFalse(fly.settled(c(1.1, 2.9), point, p))
        self.assertFalse(fly.settled(c(0.9, 3.1), point, p))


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
    """A bus on loopback serving telemetry from `state(t)`, recording every POST with its time and
    counting the telemetry reads."""

    def __init__(self, state):
        self.state, self.posts, self.t0 = state, [], time.monotonic()
        self.post_times, self.reads = [], 0
        stub = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def do_GET(self):
                if self.path == "/screenshot":  # a capture that never arrives
                    body = json.dumps({"ok": True, "path": "/nonexistent/shot.png"}).encode()
                else:
                    stub.reads += 1
                    body = json.dumps(stub.state(time.monotonic() - stub.t0)).encode()
                self.send_response(200)
                self.end_headers()
                self.wfile.write(body)

            def do_POST(self):
                n = int(self.headers.get("content-length", 0))
                stub.posts.append((self.path, json.loads(self.rfile.read(n) or b"{}")))
                stub.post_times.append(time.monotonic())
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


def norm3(v):
    return math.sqrt(sum(c * c for c in v))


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
        f = fly.FlyIn(a, b, self.out, plan=plan())
        e = self.run_bounded(f)
        self.assertIn("alpha holding its point", str(e))
        # Alpha's steps carry alpha's phase, not bravo's ("climb").
        trace = f.flights[0].trace
        self.assertTrue(trace)
        self.assertEqual({x["phase"] for x in trace}, {"hold"})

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

    def presses(self, stub):
        return [k for k, action in stub.keys() if action == "press"]

    def post_at(self, stub, key, action):
        """The monotonic time at which `(key, action)` first reached the stub."""
        return stub.post_times[stub.keys().index((key, action))]

    def test_an_abort_drops_the_doublet_and_plays_the_throttle_out(self):
        a, _ = self.buses()
        kb = fly.Keyboard(a)
        keys = [("shift", 0.0, 0.25), ("w", 0.0, 0.3), ("s", 0.3, 0.6)]
        t0 = time.monotonic()
        reading = kb.hold(keys, abort=lambda tau: {"time": 1.0} if tau > 0.1 else None)
        self.assertEqual(reading, {"time": 1.0})
        self.assertEqual(sorted(self.presses(self.alpha)), ["shift", "w"], "the doublet's second half was dropped")
        self.assertLess(self.post_at(self.alpha, "w", "release") - t0, 0.16, "W released at the abort")
        self.assertGreaterEqual(self.post_at(self.alpha, "shift", "release") - t0, 0.2, "the throttle played out")
        self.assert_every_press_released(self.alpha)

    def test_without_an_abort_the_doublet_runs(self):
        a, _ = self.buses()
        self.assertIsNone(fly.Keyboard(a).hold([("shift", 0.0, 0.25), ("w", 0.0, 0.3), ("s", 0.3, 0.6)]))
        self.assertEqual(self.presses(self.alpha), ["shift", "w", "s"])

    def test_throttle_keys_alone_are_never_checked(self):
        a, _ = self.buses()
        calls = []

        def abort(tau):
            calls.append(tau)
            return {"time": 1.0}
        self.assertIsNone(fly.Keyboard(a).hold([("shift", 0.0, 0.2)], abort=abort))
        self.assertEqual(calls, [])
        self.assertEqual(self.presses(self.alpha), ["shift"])
        self.assert_every_press_released(self.alpha)

    def test_a_failed_abort_read_releases_every_key(self):
        a, _ = self.buses()

        def abort(tau):
            if tau > 0.1:
                raise OSError("the bus went away mid-hold")
            return None
        with self.assertRaises(OSError):
            fly.Keyboard(a).hold([("shift", 0.0, 0.25), ("w", 0.0, 0.3), ("s", 0.3, 0.6)], abort=abort)
        self.assert_every_press_released(self.alpha)

    def test_a_due_key_goes_before_the_next_check(self):
        """No abort check starts while a key event is due and unsent. The check answers at once, so
        the last wait before each event is shorter than the poll and ends on its due time."""
        a, _ = self.buses()
        calls = []

        def abort(tau):
            calls.append(time.monotonic())
            return None
        t0 = time.monotonic()
        fly.Keyboard(a).hold([("w", 0.0, 0.3), ("s", 0.3, 0.6)], abort=abort)
        for key, action, due in (("w", "release", 0.3), ("s", "press", 0.3), ("s", "release", 0.6)):
            sent = self.post_at(self.alpha, key, action)
            late = [c - t0 for c in calls if t0 + due <= c < sent]
            self.assertEqual(late, [], f"checks started while {key} {action} was due at {due} s")
        self.assertTrue(calls, "the check ran")

    def test_a_slow_abort_read_fails_within_its_timeout(self):
        """The abort's telemetry read gives up after `ABORT_READ_S`, so it cannot hold a key for
        the bus's own 5 s timeout."""
        state = self.alpha.state
        slow = {}

        def stalled(t):
            if any((b.get("key") or {}).get("key") in fly.ATTITUDE_KEYS for _, b in self.alpha.posts):
                slow.setdefault("t", time.monotonic())
                time.sleep(2.0)
            return state(t)
        self.alpha.state = stalled
        a, _ = self.buses()
        f = fly.Flight(a, fly.Pilot(), lambda snap: ([35.0, 30.0, 20.0], (0.0, 0.0, 0.0), False), 300.0)
        f.start()
        f.join(6)
        self.assertFalse(f.is_alive(), "the pilot loop did not end")
        self.assertIsInstance(f.error, OSError, f"error {f.error!r}")
        released = self.post_at(self.alpha, next(k for k, act in self.alpha.keys()
                                                if act == "press" and k in fly.ATTITUDE_KEYS), "release")
        self.assertLess(released - slow["t"], fly.ABORT_READ_S + 0.4, "the stalled read held the key")
        self.assert_every_press_released(self.alpha)

    def test_a_turn_the_pilot_did_not_make_releases_its_doublet(self):
        """Read from the flying craft's own bus only; the wait restarts at the abort reading. The
        craft is 10 m from its aim, so the guidance leans it with a doublet, whose half-length the
        step's trace entry gives."""
        pressed = {}

        def state(t):
            snap = cockpit_at((0.0, 30.0, 0.0), t)
            if "t" not in pressed:
                for (path, body), at in zip(self.alpha.posts, self.alpha.post_times):
                    if (body.get("key") or {}).get("key") in fly.ATTITUDE_KEYS:
                        pressed["t"] = at - self.alpha.t0
                        break
            if "t" in pressed and t > pressed["t"] + 0.15:
                snap["cockpit"]["angular_velocity"] = [1.0, 0.0, 0.0]
            return snap
        self.alpha.state = state
        a, _ = self.buses()
        pilot = fly.Pilot()
        aborted = []
        on_abort = pilot.on_abort

        def record(t):
            aborted.append(t)
            on_abort(t)
        pilot.on_abort = record
        f = fly.Flight(a, pilot, lambda snap: ([10.0, 30.0, 0.0], (0.0, 0.0, 0.0), False), 300.0)
        reads_b = self.bravo.reads
        f.start()
        deadline = time.monotonic() + 5.0
        while not aborted and time.monotonic() < deadline:
            time.sleep(0.02)
        after = time.monotonic() + 3.0  # the next step, which a broken t_after puts past the doublet's end
        while aborted and time.monotonic() < after and not any(e["abort"] for e in f.trace[:-1]):
            time.sleep(0.02)
        f.stop.set()
        f.join(5)
        self.assertIsNone(f.error)
        self.assertTrue(aborted, "no abort within 5 s")
        keys = self.alpha.keys()
        key = next(k for k, action in keys if action == "press" and k in fly.ATTITUDE_KEYS)
        i, j = keys.index((key, "press")), keys.index((key, "release"))
        n = next(i for i, e in enumerate(f.trace) if e["abort"])
        hold = next(end for k, start, end in f.trace[n]["keys"] if k == key and start == 0.0)
        self.assertLess(self.alpha.post_times[j] - self.alpha.post_times[i], hold - 0.2, "released before its end")
        self.assertNotIn((fly.OPPOSITE[key], "press"), keys[i:j + 1], "the second half never pressed")
        self.assertAlmostEqual(pilot.attitude_free_at, aborted[0] + pilot.gains.settle_s)
        self.assertAlmostEqual(pilot.settled_at, aborted[0] + pilot.gains.settle_max_s)
        self.assertEqual(self.bravo.reads, reads_b, "the other craft's bus was never read")
        self.assert_every_press_released(self.alpha)
        self.assertEqual(f.trace[n]["abort"]["time"], aborted[0])
        self.assertEqual(f.trace[n]["abort"]["angular_velocity"], [1.0, 0.0, 0.0])
        self.assertGreater(len(f.trace), n + 1, "no step after the abort")
        # The next step takes the first snapshot past the reading; the doublet's own end is later.
        end = f.trace[n]["time"] + max(e for _, _, e in f.trace[n]["keys"])
        self.assertGreater(end, aborted[0] + 0.5)
        self.assertLess(f.trace[n + 1]["time"], aborted[0] + 0.25,
                        "the next step waited for the doublet's end")

    def test_each_step_goes_into_the_trace(self):
        # The scenario clock runs 100 s ahead of the sim time, so the two fields cannot stand in for
        # each other.
        self.alpha.state = lambda t: {**cockpit_at((25.0, 30.0, 20.0), t), "scenario": {"elapsed": t + 100.0}}
        a, _ = self.buses()
        aim, aim_vel = [35.0, 35.0, 20.0], [0.5, 0.0, 0.0]
        f = fly.Flight(a, fly.Pilot(), lambda snap: (aim, tuple(aim_vel), False), 300.0,
                       phase=lambda: "retreat")
        f.start()
        deadline = time.monotonic() + 8.0
        while len(f.trace) < 2 and time.monotonic() < deadline:
            time.sleep(0.05)
        f.stop.set()
        f.join(5)
        self.assertIsNone(f.error)
        self.assertGreaterEqual(len(f.trace), 2, "fewer than two steps recorded")
        e = f.trace[0]
        for k in ("time", "elapsed", "wall", "phase", "cockpit", "aim", "aim_vel", "floor", "v_des",
                  "thrust", "hover", "lean", "cut", "keys", "abort"):
            self.assertIn(k, e)
        self.assertEqual(e["phase"], "retreat")
        self.assertEqual(set(e["cockpit"]),
                         {"position", "velocity", "orientation", "angular_velocity", "throttle", "sas"})
        self.assertEqual(e["cockpit"]["throttle"], 0.3)
        self.assertAlmostEqual(e["elapsed"], e["time"] + 100.0)
        self.assertEqual((e["aim"], e["aim_vel"], e["floor"]), (aim, aim_vel, False))
        self.assertIsNone(e["abort"])
        c = e["cockpit"]
        v_des, thrust = fly.guidance(c["position"], c["velocity"], aim, aim_vel, fly.Gains(),
                                     tilt_deg=fly.Gains().recover_tilt_deg)
        self.assertEqual(e["v_des"], v_des)
        self.assertEqual(e["thrust"], thrust)
        # The hover estimate is the one this step's guidance left: the gain's start on the first
        # step, then moved by the climb the second step asked for.
        g, e1 = fly.Gains(), f.trace[1]
        self.assertEqual(e["hover"], g.hover0)
        dt = max(0.0, min(1.0, e1["time"] - e["time"]))
        want = max(0.3, min(0.95, g.hover0 + g.hover_ki * (e1["v_des"][1] - e1["cockpit"]["velocity"][1]) * dt))
        self.assertNotEqual(want, g.hover0, "the second step leaves the estimate unmoved")
        self.assertAlmostEqual(e1["hover"], want)
        self.assertTrue(e["keys"], "a craft 10 m off its aim presses keys")
        # `Keyboard.hold` presses in (start, key) order.
        self.assertEqual(self.presses(self.alpha)[:len(e["keys"])],
                         [k for _, k in sorted((k[1], k[0]) for k in e["keys"])])

    def test_the_trace_records_the_lean_and_the_cut(self):
        def leaning(t):
            snap = cockpit_at((25.0, 30.0, 20.0), t)
            snap["cockpit"]["orientation"] = qaxis([1, 0, 0], 30.0)
            return snap
        self.alpha.state = leaning
        a, _ = self.buses()
        pilot = fly.Pilot()
        pilot.attitude_free_at = math.inf
        f = fly.Flight(a, pilot, lambda snap: ([25.0, 30.0, 20.0], (0.0, 0.0, 0.0), False), 300.0,
                       phase=lambda: "retreat")
        f.start()
        deadline = time.monotonic() + 8.0
        while not f.trace and time.monotonic() < deadline:
            time.sleep(0.05)
        f.stop.set()
        f.join(5)
        self.assertIsNone(f.error)
        self.assertTrue(f.trace, "no step recorded")
        self.assertAlmostEqual(f.trace[0]["lean"], 30.0, places=2)
        self.assertIs(f.trace[0]["cut"], True)

    def test_only_the_retreat_holds_a_doublet_past_the_approach_cap(self):
        """A craft 10 m from its aim leans by one doublet of more than 0.6 s: held whole while the
        craft retreats, and to the 0.6 s cap in any other phase."""
        def first_hold(phase):
            a, _ = self.buses()
            f = fly.Flight(a, fly.Pilot(), lambda snap: ([10.0, 30.0, 0.0], (0.0, 0.0, 0.0), False), 300.0,
                           phase=lambda: phase)
            f.start()
            deadline = time.monotonic() + 3.0
            while not f.trace and time.monotonic() < deadline:
                time.sleep(0.02)
            f.stop.set()
            f.join(5)
            self.assertIsNone(f.error)
            return next(end for k, start, end in f.trace[0]["keys"] if k in fly.ATTITUDE_KEYS and start == 0.0)
        self.assertGreater(first_hold("retreat"), 0.6)
        self.assertLessEqual(first_hold("steer"), 0.6)
        self.assertLessEqual(first_hold("hold"), 0.6)

    def test_a_step_with_no_aim_is_recorded_without_keys(self):
        a, _ = self.buses()
        f = fly.Flight(a, fly.Pilot(), lambda snap: None, 300.0, phase=lambda: "destroyed")
        f.start()
        time.sleep(0.2)
        f.stop.set()
        f.join(5)
        self.assertIsNone(f.error)
        self.assertTrue(f.trace)
        e = f.trace[0]
        self.assertEqual((e["phase"], e["keys"]), ("destroyed", []))
        self.assertNotIn("v_des", e)
        self.assertEqual(set(e["cockpit"]), set(fly.TRACE_COCKPIT))

    def after_phase(self, bravo_at, bravo_destroyed=False):
        """Runs `after_phase` against the stubs: alpha still on its point from the start, bravo at
        `bravo_at(seconds since the verdict)` (a position and a velocity). Returns the run, the
        verdict's wall time and the phase's length."""
        start = {}

        def alpha_state(t):
            return cockpit_at((0.0, 30.0, 0.0), t)

        def bravo_state(t):
            pos, vel = bravo_at(time.monotonic() - start["first"])
            snap = cockpit_at(pos, t)
            snap["cockpit"]["velocity"] = list(vel)
            return snap
        self.alpha.state, self.bravo.state = alpha_state, bravo_state
        a, b = self.buses()
        f = fly.FlyIn(a, b, self.out, plan=plan(after_s=0.5, settle_hold_s=0.5, after_timeout_s=3.0))
        f.retreat = {"alpha": [0.0, 30.0, 0.0], "bravo": [20.0, 30.0, 0.0]}
        f.destroyed = {"alpha": False, "bravo": bravo_destroyed}
        start["first"] = time.monotonic()
        box = {}

        def go():
            try:
                f.after_phase(start["first"])
            except Exception as e:
                box["e"] = e
        th = threading.Thread(target=go, daemon=True)
        th.start()
        th.join(10.0)
        self.assertFalse(th.is_alive(), "the after phase did not end within 10 s")
        self.assertNotIn("e", box)
        return f, start["first"], time.monotonic() - start["first"]

    def test_the_after_phase_waits_for_both_craft_to_hold_their_points(self):
        def bravo_at(t):
            return ((20.0, 30.0, 0.0), (0.0, 0.0, 0.0)) if t >= 1.5 else ((30.0, 30.0, 0.0), (2.0, 0.0, 0.0))
        f, first, length = self.after_phase(bravo_at)
        self.assertGreaterEqual(length, 2.0, "it ended before bravo held its point for settle_hold_s")
        self.assertLess(length, 2.6)
        self.assertAlmostEqual(f.marks["settled"], first + 1.5, delta=0.15)
        self.assertAlmostEqual(f.settled_after["bravo"], 1.5, delta=0.15)
        self.assertAlmostEqual(f.settled_after["alpha"], 0.0, delta=0.15)
        self.assertEqual(f.after_held, {"alpha": True, "bravo": True})
        self.assertEqual(f.after_peak["bravo"], 2.0)
        self.assertEqual(f.after_speed["bravo"], 2.0, "the speed at the after shot (0.5 s)")
        self.assertIn("after_end", f.marks)
        self.assertGreaterEqual(f.marks["after"] - first, 0.5, "the after shot waits for after_s")
        self.assertEqual(norm3(f.after_last["bravo"]["cockpit"]["velocity"]), 0.0, "the last poll")

    def test_the_after_phase_keeps_each_craft_s_lowest_height(self):
        def bravo_at(t):
            if 0.2 <= t < 0.4:
                return (20.0, 12.0, 0.0), (0.0, -2.0, 0.0)
            if t < 0.5:
                return (20.0, 20.0, 0.0), (0.0, 2.0, 0.0)
            return (20.0, 30.0, 0.0), (0.0, 0.0, 0.0)
        f, _, _ = self.after_phase(bravo_at)  # after_s 0.5, settle_hold_s 0.5, after_timeout_s 3.0
        self.assertEqual(f.after_low, {"alpha": 30.0, "bravo": 12.0})

    def test_a_craft_that_leaves_its_point_starts_the_hold_again(self):
        def bravo_at(t):
            if 0.6 <= t < 0.8 or t >= 1.5:
                return (20.0, 30.0, 0.0), (0.0, 0.0, 0.0)
            return (30.0, 30.0, 0.0), (2.0, 0.0, 0.0)
        f, first, length = self.after_phase(bravo_at)
        self.assertAlmostEqual(f.settled_after["bravo"], 1.5, delta=0.15)
        self.assertGreaterEqual(length, 2.0)

    def test_a_craft_with_no_retreat_point_is_not_settled(self):
        a, b = self.buses()
        f = fly.FlyIn(a, b, self.out, plan=plan())
        f.destroyed = {"alpha": False, "bravo": False}
        f.retreat = {"alpha": None}
        self.assertFalse(f.craft_settled("alpha", cockpit_at((0.0, 30.0, 0.0), 1.0)))
        f.retreat = {"alpha": [0.0, 30.0, 0.0]}
        self.assertTrue(f.craft_settled("alpha", cockpit_at((0.0, 30.0, 0.0), 1.0)))

    def test_the_after_phase_ends_at_its_timeout(self):
        f, first, length = self.after_phase(lambda t: ((30.0, 30.0, 0.0), (2.0, 0.0, 0.0)))
        self.assertAlmostEqual(length, 3.0, delta=0.3)
        self.assertIsNone(f.marks["settled"])
        self.assertIsNone(f.settled_after["bravo"])
        self.assertAlmostEqual(f.settled_after["alpha"], 0.0, delta=0.15)
        self.assertEqual(f.after_held, {"alpha": True, "bravo": False})

    def test_a_craft_settled_too_late_to_hold_is_not_held(self):
        def bravo_at(t):
            return ((20.0, 30.0, 0.0), (0.0, 0.0, 0.0)) if t >= 2.7 else ((30.0, 30.0, 0.0), (2.0, 0.0, 0.0))
        f, first, length = self.after_phase(bravo_at)
        self.assertAlmostEqual(length, 3.0, delta=0.3, msg="the timeout, 0.3 s into bravo's 0.5 s hold")
        self.assertAlmostEqual(f.settled_after["bravo"], 2.7, delta=0.15)
        self.assertEqual(f.after_held, {"alpha": True, "bravo": False})

    def test_a_destroyed_craft_counts_as_settled(self):
        f, first, length = self.after_phase(lambda t: ((30.0, 30.0, 0.0), (2.0, 0.0, 0.0)), bravo_destroyed=True)
        self.assertLess(length, 1.5, "alpha held from the start; bravo is not flown")
        self.assertAlmostEqual(f.settled_after["alpha"], 0.0, delta=0.15)

    def test_the_retreat_assertion_reads_the_last_poll(self):
        a, b = self.buses()
        f = fly.FlyIn(a, b, self.out, plan=plan())
        f.marks["paired"] = 0.0
        f.retreat = {"alpha": [0.0, 30.0, 0.0], "bravo": [20.0, 30.0, 0.0]}
        f.destroyed = {"alpha": False, "bravo": False}
        f.after_last = {"alpha": cockpit_at((0.0, 30.0, 0.0), 1.0), "bravo": cockpit_at((20.0, 30.0, 4.0), 1.0)}
        f.after_last["alpha"]["cockpit"]["velocity"] = [3.2, 0.0, 0.0]
        f.after_peak = {"alpha": 1.0, "bravo": 5.0}
        f.after_speed = {"alpha": 0.5, "bravo": 3.2}
        f.settled_after = {"alpha": 0.5, "bravo": None}
        f.after_held = {"alpha": True, "bravo": False}
        f.assertions([], {})
        check = next(c for c in f.checks if c[0] == "the retreat settles")
        self.assertFalse(check[1], "bravo 4 m from its point")
        self.assertIn("4.0 m from its point", check[2])
        self.assertIn("alpha 3.20 m/s, 0.0 m — speed 3.20 m/s over 3.0", check[2])
        self.assertIn("3.20 m/s at the after shot", check[2])
        self.assertIn("peak 5.00 m/s", check[2])
        self.assertIn("4.0 m from its point, over 3.0, not held at its point", check[2])
        self.assertIn("settled 0.5 s after the verdict", check[2], "alpha's own settle time")
        self.assertIn("3.20 m/s at the after shot, not settled", check[2], "bravo's")
        names = [c[0] for c in f.checks]
        self.assertEqual(names.index("the retreat settles"),
                         names.index("the survive/destroy answer on both buses") + 1)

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
