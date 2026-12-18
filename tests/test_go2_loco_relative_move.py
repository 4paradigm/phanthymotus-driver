"""Go2 loco_relative_move tests without ROS 2/DDS (run: python3 -m unittest).

The card and feedback modules are exec'd from unitree/go2 and driven by a small
kinematic simulation, so the real RelativeController, MotionSafety and
PoseFeedback code paths run. main.py is loaded with stubbed runtime modules to
test the Go2-specific admission and base-ownership closures.
"""
from pathlib import Path
import math
import sys
import threading
import time
import types
import unittest
from unittest import mock

ROOT = Path(__file__).resolve().parents[1]
GO2 = ROOT / "unitree/go2"


def _exec(name, path, extra_modules=None):
    module = types.ModuleType(name)
    with mock.patch.dict(sys.modules, extra_modules or {}):
        exec(compile("from __future__ import annotations\n" + path.read_text(), str(path), "exec"),
             module.__dict__)
    return module


feedback_mod = _exec("relative_feedback", GO2 / "relative_feedback.py")
card_mod = _exec("loco_relative_move", GO2 / "loco_relative_move.py",
                 {"relative_feedback": feedback_mod})
PoseFeedback = feedback_mod.PoseFeedback
RelativeController = feedback_mod.RelativeController
LocoRelativeMovePlugin = card_mod.LocoRelativeMovePlugin
PointBackend = card_mod.PointBackend


class Sim:
    """Backend with the card's interface (command/snapshot) over real PoseFeedback."""

    def __init__(self, converge=True):
        self.fb = PoseFeedback(timeout=.5)
        self.x = self.y = self.yaw = 0.
        self.cmd = (0., 0., 0.)
        self.converge, self.ret, self.frozen = converge, 0, False
        self.fake_motion_after_stop = 0  # Report speed despite zero command.
        self.sent = []
        self.lock = threading.Lock()

    def command(self, vx, vy, vyaw):
        with self.lock:
            self.cmd = (vx, vy, vyaw)
            self.sent.append(self.cmd)
        return self.ret

    def snapshot(self):
        with self.lock:
            vx, vy, vyaw = self.cmd
            if self.converge:
                c, s = math.cos(self.yaw), math.sin(self.yaw)
                self.x += (vx * c - vy * s) * .05
                self.y += (vx * s + vy * c) * .05
                self.yaw = math.atan2(math.sin(self.yaw + vyaw * .05), math.cos(self.yaw + vyaw * .05))
            speed = [vx, vy]
            if self.cmd == (0., 0., 0.) and self.fake_motion_after_stop:
                self.fake_motion_after_stop -= 1
                speed = [.4, 0.]
            if not self.frozen:
                self.fb.update_odom({"position": [self.x, self.y, 0.], "velocity": speed + [0.],
                                     "imu": {"rpy": [0., 0., self.yaw]}, "yaw_speed": vyaw})
        return self.fb.snapshot()


def make(sim=None, can_start=None, admission=None, **config):
    sim = sim or Sim()
    events = []
    cfg = dict(translation_speed=.3, rotation_speed=.5, min_translation_speed=.2,
               min_rotation_speed=.3, diagnostics_dir=str(Path(
                   __import__("tempfile").mkdtemp()) / "diag"), **config)
    plugin = LocoRelativeMovePlugin(
        cfg, sim, lambda ident, status, result, tool: events.append((ident, status, result, tool)),
        can_start=can_start or (lambda: {"available": True}),
        admission=admission or (lambda: {"admitted": True, "remote_controller_blocked": False}))
    return plugin, sim, events


def wait_idle(test, plugin, timeout=30., events=None):
    """Wait for the worker; with events, also for its ACP notify (sent after release)."""
    deadline = time.monotonic() + timeout
    while plugin.busy and time.monotonic() < deadline:
        time.sleep(.02)
    test.assertFalse(plugin.busy, "worker did not finish")
    if events is not None:
        wait_events(test, events)


def wait_events(test, events, n=1, timeout=5.):
    """Wait until at least n events have been appended by the worker thread."""
    deadline = time.monotonic() + timeout
    while len(events) < n and time.monotonic() < deadline:
        time.sleep(.02)
    test.assertGreaterEqual(len(events), n, f"expected {n} event(s), got {events}")


class TestContract(unittest.TestCase):
    def test_schema_matches_g1(self):
        tool = make()[0].get_tools()[0]
        schema = tool["inputSchema"]
        self.assertEqual(tool["name"], "loco_relative_move")
        self.assertEqual(schema["properties"]["action"]["enum"], ["move", "stop_move"])
        self.assertEqual(schema["properties"]["angle"]["enum"], [0, 30, 60, 90, 180])
        self.assertEqual(schema["x-resource"], "base")
        self.assertEqual(schema["x-completion"], {"actions": ["move"], "timeout": 300})

    def test_parameter_validation(self):
        plugin = make()[0]
        for bad in ({"x": .2}, {"x": 5.5}, {"y": -.1}, {"x": float("nan")},
                    {"angle": 45}, {"angle": True}, {"angle": "x"}, {"direction": "up"}):
            self.assertIn("error", plugin.dispatch("move", dict(bad)), bad)
        self.assertEqual(plugin.plan({"angle": "90", "direction": "right"})["yaw"], -math.pi / 2)
        self.assertEqual(plugin.dispatch("move", {}), {"ret": 0, "state": "idle", "noop": True})


class TestMotion(unittest.TestCase):
    def test_slow_straight_motion_sheds_steering_without_resetting_stall_timer(self):
        for direction in (-1, 1):
            initial = dict(x=0., y=0., yaw=0., odom_yaw=0.)
            target = dict(x=direction * .5, y=0., yaw=0.)
            ctrl = RelativeController(initial, target, .2, .4, 0.)
            pose = dict(initial, x=direction * .42, yaw=math.radians(-1.7))
            self.assertGreater(ctrl.step(pose, 0.)[0][2], 0.)
            pose["x"] += direction * .001
            self.assertEqual(ctrl.step(pose, .55), ((direction * .2, 0., 0.), False))
            pose["yaw"] = math.radians(-4.)
            self.assertGreater(ctrl.step(pose, .6)[0][2], 0.)
            with self.assertRaisesRegex(RuntimeError, "No progress"):
                ctrl.step(pose, 10.1)

    def test_resume_heading_control_when_long_leg_progress_returns(self):
        initial = dict(x=0., y=0., yaw=0., odom_yaw=0.)
        ctrl = RelativeController(initial, dict(x=2., y=0., yaw=0.), .2, .4, 0.)
        pose = dict(initial, x=.2, yaw=math.radians(1.))
        self.assertLess(ctrl.step(pose, 1.)[0][2], 0.)
        self.assertEqual(ctrl.step(pose, 1.55)[0][2], 0.)
        pose["x"] += .01
        self.assertEqual(ctrl.step(pose, 1.6)[0][2], 0.)
        self.assertLess(ctrl.step(pose, 1.85)[0][2], 0.)

    def test_translation_recovers_when_simulated_base_stalls_on_combined_command(self):
        initial = dict(x=0., y=0., yaw=0., odom_yaw=0.)
        ctrl = RelativeController(initial, dict(x=.5, y=0., yaw=0.), .2, .4, 0.)
        pose = dict(initial, x=.42, yaw=math.radians(-1.7), speed=0., angular_speed=0.)
        for i in range(40):
            pose["odom_stamp"] = i * .05
            (vx, vy, omega), done = ctrl.step(pose, i * .05)
            if done:
                break
            pose["speed"] = vx if omega == 0 else 0.
            pose["x"] += pose["speed"] * .05
        self.assertTrue(done)
        self.assertLessEqual(abs(.5 - pose["x"]), .05)

    def test_heading_hold_tracks_start_not_pending_turn(self):
        yaw = math.radians(179.)
        initial = dict(x=0., y=0., yaw=yaw, odom_yaw=yaw)
        for x in (.5, -.3):
            for drift in (-3., 3.):
                with self.subTest(x=x, drift=drift):
                    target = dict(x=x, y=0., yaw=math.radians(90))
                    ctrl = RelativeController(initial, target, .2, .4, 0.)
                    pose = dict(initial, yaw=yaw + math.radians(drift))
                    (vx, vy, omega), done = ctrl.step(pose, .1)
                    self.assertFalse(done)
                    self.assertGreater(vx * x, 0.)
                    self.assertEqual(vy, 0.)
                    self.assertLess(omega * drift, 0.)
                    self.assertLessEqual(abs(omega), .12)
                    pose["yaw"] = yaw + math.radians(.3)
                    self.assertEqual(ctrl.step(pose, .2)[0][2], 0.)

    def test_heading_hold_respects_cap_and_stops_at_settle(self):
        initial = dict(x=0., y=0., yaw=0., odom_yaw=0.)
        target = dict(x=.5, y=0., yaw=0.)
        ctrl = RelativeController(initial, target, .2, .08, 0., min_yaw_speed=.06)
        pose = dict(initial, yaw=math.radians(6.), speed=.1, angular_speed=.1, odom_stamp=.1)
        self.assertAlmostEqual(ctrl.step(pose, .1)[0][2], -.08)
        pose.update(x=.49, odom_stamp=.2)
        self.assertEqual(ctrl.step(pose, .2), ((0., 0., 0.), False))

    def test_straight_with_yaw_disturbance_settles_without_sidestep(self):
        for direction in (-1, 1):
            with self.subTest(direction=direction):
                initial = dict(x=0., y=0., yaw=0., odom_yaw=0.)
                goal = dict(x=direction * .5, y=0., yaw=0.)
                ctrl = RelativeController(initial, goal, .2, .4, 0.)
                pose = dict(initial, speed=0., angular_speed=0.)
                for i in range(160):
                    t = i * .05
                    pose["odom_stamp"] = t
                    (vx, vy, omega), done = ctrl.step(pose, t)
                    self.assertEqual(vy, 0.)
                    if done:
                        break
                    self.assertLessEqual(abs(omega), .12)
                    rate = omega + (math.radians(2.) if vx else 0.)
                    pose["x"] += vx * math.cos(pose["yaw"]) * .05
                    pose["y"] += vx * math.sin(pose["yaw"]) * .05
                    pose["yaw"] += rate * .05
                    pose.update(speed=abs(vx), angular_speed=abs(rate))
                self.assertTrue(done)
                self.assertLess(abs(pose["yaw"]), math.radians(2.))
                self.assertLess(math.hypot(pose["x"]-goal["x"], pose["y"]), .05)

    def test_previous_short_stops_do_not_complete(self):
        initial = dict(x=0., y=0., yaw=0., odom_yaw=0.)
        for distance, turn, x, y, angle in (
            (.30, 0, .22922, .01817, 4.90),
            (.30, 0, .28, .025, 0),
            (0, 30, 0., 0., 26.48),
            (0, -30, 0., 0., -26.48),
        ):
            with self.subTest(distance=distance, turn=turn, x=x):
                target = dict(x=distance, y=0., yaw=math.radians(turn))
                ctrl = RelativeController(initial, target, .2, .4, 0.)
                for t in (0., .6):
                    pose = dict(x=x, y=y, yaw=math.radians(angle), speed=0.,
                                angular_speed=0., odom_stamp=t)
                    cmd, done = ctrl.step(pose, t)
                    self.assertFalse(done)
                    if turn:
                        self.assertGreater(cmd[2] * turn, 0.)
                    else:
                        self.assertGreater(cmd[0] * (distance - x) - cmd[1] * y, 0.)

    def test_tolerances_follow_request_with_absolute_caps(self):
        initial = dict(x=0., y=0., yaw=0., odom_yaw=0.)
        for x, y, angle, meters, degrees in (
            (.3, 0, 0, .03, 5), (0, -.4, -30, .04, 3),
            (.3, .4, 60, .05, 5), (0, 0, 30, .08, 3), (-5., 0, 180, .08, 5),
        ):
            with self.subTest(x=x, y=y, angle=angle):
                target = dict(x=x, y=y, yaw=math.radians(angle))
                ctrl = RelativeController(initial, target, .2, .4, 0.)
                self.assertAlmostEqual(ctrl.position_tolerance, meters)
                self.assertAlmostEqual(math.degrees(ctrl.angle_tolerance), degrees)

    def test_combined_move_rechecks_planar_error_after_turn(self):
        initial = dict(x=0., y=0., yaw=0., odom_yaw=0.)
        target = dict(x=.3, y=.4, yaw=math.radians(30))
        ctrl = RelativeController(initial, target, .2, .4, 0.)

        def step(t, x, angle):
            pose = dict(x=x, y=.4, yaw=math.radians(angle), speed=0.,
                        angular_speed=0., odom_stamp=t)
            return ctrl.step(pose, t)

        step(0., .30, 0.)
        step(.6, .30, 0.)
        self.assertEqual(ctrl.phase, "rotate")
        step(.7, .36, 29.)
        self.assertEqual(step(1.3, .36, 29.), ((0., 0., 0.), False))
        self.assertEqual(ctrl.phase, "translate")
        step(1.4, .30, 26.9)
        self.assertEqual(step(2., .30, 26.9), ((0., 0., 0.), False))
        self.assertEqual(ctrl.phase, "rotate")

    def test_adaptive_brake_depends_on_rate_and_recoil_not_target_error(self):
        initial = dict(x=0., y=0., yaw=3.1, odom_yaw=3.1)
        for sign in (-1, 1):
            for angle in (30, 60, 90, 180):
                target = dict(x=0., y=0., yaw=sign * math.radians(angle))
                ctrl = RelativeController(initial, target, .2, .5, 0.)
                def step(deg, rate, now):
                    pose = dict(initial, yaw=3.1 + sign * math.radians(deg),
                                angular_speed=rate, speed=0., odom_stamp=now)
                    return ctrl.step(pose, now)

                self.assertGreater(sign * step(angle - 1, .1, .1)[0][2], 0.)
                self.assertEqual(step(angle - 1, .4, .2), ((0., 0., 0.), False))
                step(angle - 7, 0., .3)
                self.assertGreater(sign * step(angle - 7, 0., .9)[0][2], 0.)
                self.assertGreater(sign * step(angle, .1, 1.)[0][2], 0.)
                self.assertLessEqual(ctrl.error['turn_brake_offset_deg'],
                                     math.degrees(ctrl.angle_tolerance) / 2)
                self.assertEqual(step(angle + 2.5, .1, 1.1), ((0., 0., 0.), False))
                self.assertAlmostEqual(ctrl.error['angle_error_deg'], -sign * 2.5)
                step(angle - 1, 0., 1.2)
                self.assertTrue(step(angle - 1, 0., 1.8)[1])

    def test_driver_learns_only_for_completed_signed_turn(self):
        plugin, sim, events = make()
        plugin.dispatch("move", {"angle": 30, "direction": "right"})
        wait_idle(self, plugin, events=events)
        self.assertEqual(events[0][1], "completed")
        self.assertEqual(set(plugin.turn_recoil), {-math.radians(30)})
        self.assertEqual(make()[0].turn_recoil, {})

    def test_turn_keeps_a_margin_for_observed_post_stop_recoil(self):
        for direction in (-1, 1):
            with self.subTest(direction=direction):
                initial = dict(x=0., y=0., yaw=0., odom_yaw=0.)
                target = dict(x=0., y=0., yaw=direction * math.radians(40))
                controller = RelativeController(initial, target, .2, .4, 0.)

                def step(angle, now, angular_speed):
                    pose = dict(initial, yaw=direction * math.radians(angle),
                                speed=0., angular_speed=angular_speed, odom_stamp=now)
                    return controller.step(pose, now)

                # 37.12 degrees stopped too early on the Shanghai Go2.
                self.assertGreater(direction * step(37.12, 6.6, .07)[0][2], 0.)
                self.assertGreater(direction * step(38.05, 6.85, .07)[0][2], 0.)
                self.assertEqual(step(39.85, 7., .07), ((0., 0., 0.), False))
                self.assertEqual(step(36.32, 7.15, .02), ((0., 0., 0.), False))
                self.assertEqual(step(36.32, 7.70, .02), ((0., 0., 0.), True))

    def test_settled_exactly_at_relative_limit_requests_correction(self):
        initial = dict(x=0., y=0., yaw=0., odom_yaw=0.)
        for target, settled in (
            (dict(x=.625, y=0., yaw=0.), dict(x=.5625, yaw=0.)),
            (dict(x=0., y=0., yaw=.625), dict(x=0., yaw=.5625)),
        ):
            with self.subTest(target=target):
                ctrl = RelativeController(initial, target, .2, .4, 0.)
                pose = dict(initial, x=target["x"], yaw=target["yaw"],
                            speed=.06, angular_speed=.06, odom_stamp=.1)
                self.assertEqual(ctrl.step(pose, .1), ((0., 0., 0.), False))
                pose.update(settled, speed=0., angular_speed=0., odom_stamp=.2)
                self.assertEqual(ctrl.step(pose, .2), ((0., 0., 0.), False))
                pose["odom_stamp"] = .8
                command, complete = ctrl.step(pose, .8)
                self.assertFalse(complete)
                self.assertTrue(any(command))

    def test_turn_boundary_crossing_waits_for_stop_before_correcting(self):
        initial = dict(x=0., y=0., yaw=0., odom_yaw=0.)
        target = dict(x=0., y=0., yaw=math.radians(30))
        controller = RelativeController(initial, target, .2, .4, 0.)

        def step(angle, angular_speed, now):
            pose = dict(x=0., y=0., yaw=math.radians(angle),
                        speed=0., angular_speed=angular_speed, odom_stamp=now)
            return controller.step(pose, now)

        self.assertEqual(step(29.85, .07, 3.85), ((0., 0., 0.), False))
        self.assertEqual(step(26.9, .06, 4.05), ((0., 0., 0.), False))
        self.assertEqual(step(26.9, .02, 4.15), ((0., 0., 0.), False))
        self.assertEqual(step(26.9, .02, 4.75), ((0., 0., .3), False))
        self.assertEqual(step(27.4, .06, 4.95), ((0., 0., .3), False))
        self.assertEqual(step(31.5, .06, 5.15), ((0., 0., 0.), False))
        self.assertEqual(step(27.1, .02, 5.25), ((0., 0., 0.), False))
        self.assertEqual(step(27.1, .02, 5.85), ((0., 0., 0.), True))

    def test_settled_turn_still_corrects_position_outside_tolerance(self):
        initial = dict(x=0., y=0., yaw=0., odom_yaw=0.)
        target = dict(x=0., y=0., yaw=math.radians(30))
        controller = RelativeController(initial, target, .2, .4, 0.)
        pose = dict(x=.09, y=0., yaw=math.radians(28.6), speed=0.,
                    angular_speed=0., odom_stamp=6.3)

        self.assertEqual(controller.step(pose, 6.3), ((0., 0., 0.), False))
        pose["odom_stamp"] = 6.9
        self.assertEqual(controller.step(pose, 6.9), ((0., 0., 0.), False))
        self.assertEqual(controller.phase, "translate")
        pose["odom_stamp"] = 6.95
        command, done = controller.step(pose, 6.95)
        self.assertNotEqual(command[:2], (0., 0.))
        self.assertEqual(command[2], 0.)
        self.assertFalse(done)

    def test_slow_recoil_near_limit_defers_success_for_fresh_feedback(self):
        initial = dict(x=0., y=0., yaw=0., odom_yaw=0.)
        target = dict(x=0., y=0., yaw=-math.radians(30))
        for final in (26.84, 27.16):
            ctrl = RelativeController(initial, target, .2, .5, 0.)

            def step(angle, rate, stamp):
                pose = dict(initial, yaw=-math.radians(angle), angular_speed=rate,
                            speed=0., odom_stamp=stamp)
                return ctrl.step(pose, stamp)

            for sample in ((29.84, .20, .1), (28.18, .032, .45), (27.16, .022, .98)):
                self.assertEqual(step(*sample), ((0., 0., 0.), False))
            cmd, done = step(final, .01, 1.8)
            self.assertEqual(done, final > 27.)
            self.assertEqual(cmd[2], 0. if done else -.3)

    def test_recoil_uses_settled_yaw_for_bounded_retry(self):
        for sign in (-1, 1):
            initial = dict(x=0., y=0., yaw=0., odom_yaw=0.)
            target = dict(x=0., y=0., yaw=sign * math.radians(30))
            ctrl = RelativeController(initial, target, .2, .38, 0.)

            def settle(angle, t):
                brake = 30. if t == 0 or t == 8. else 31.5
                pose = dict(initial, yaw=sign * math.radians(brake),
                            speed=0., angular_speed=.1, odom_stamp=t)
                self.assertEqual(ctrl.step(pose, t), ((0., 0., 0.), False))
                pose.update(yaw=sign * math.radians(angle), angular_speed=0., odom_stamp=t+.2)
                self.assertEqual(ctrl.step(pose, t+.2), ((0., 0., 0.), False))
                pose['odom_stamp'] = t+.8
                return ctrl.step(pose, t+.8)

            # Repeated braking with almost no retained yaw, then an overshoot.
            for i, (angle, rate) in enumerate(((24.70, .35), (24.75, .38),
                                               (24.70, .38), (26.5, .38), (33.5, -.30))):
                cmd, done = settle(angle, i * 1.5)
                self.assertFalse(done)
                self.assertAlmostEqual(cmd[2], sign * rate)
            self.assertEqual(settle(29., 8.), ((0., 0., 0.), True))

    def test_large_recoil_near_tolerance_keeps_minimum_initial_retry(self):
        initial = dict(x=0., y=0., yaw=0., odom_yaw=0.)
        ctrl = RelativeController(initial, dict(x=0., y=0., yaw=math.radians(30)), .2, .5, 0.)
        for t, angle in ((0., 30.), (.1, 26.65), (.7, 26.65)):
            cmd, done = ctrl.step(dict(initial, yaw=math.radians(angle), speed=0.,
                                       angular_speed=0., odom_stamp=t), t)
            self.assertFalse(done)
            self.assertEqual(cmd, (0., 0., .3 if t == .7 else 0.))

    def test_large_recoil_retry_keeps_effective_floor_before_short_correction(self):
        initial = dict(x=0., y=0., yaw=0., odom_yaw=0.)
        for sign in (-1, 1):
            target = dict(x=0., y=0., yaw=sign * math.radians(30))
            ctrl = RelativeController(initial, target, .2, .5, 0.)

            def step(degrees, now, rate=0.):
                pose = dict(initial, yaw=sign * math.radians(degrees),
                            speed=0., angular_speed=rate, odom_stamp=now)
                return ctrl.step(pose, now)

            # The second correction ended in 0.51 s, before the 0.75 s ramp.
            for t, brake, retained, expected in (
                    (0., 29.9, 24.29, .35), (2., 32.03, 26.68, .40),
                    (4., 31.5, 26.63, .45), (6., 31.5, 26.65, .50),
                    (8., 31.5, 26.60, .50), (9., 31.5, 33.50, -.30)):
                self.assertEqual(step(brake, t, .15), ((0., 0., 0.), False))
                self.assertEqual(step(retained, t+.1), ((0., 0., 0.), False))
                cmd, done = step(retained, t+.7)
                self.assertFalse(done)
                self.assertEqual(cmd[:2], (0., 0.))
                self.assertAlmostEqual(cmd[2], sign * expected)
                if t == 0.:
                    self.assertAlmostEqual(step(25., 1.5, .1)[0][2], sign * .40)

    def test_repeated_recoil_does_not_extend_stall_deadline(self):
        initial = dict(x=0., y=0., yaw=0., odom_yaw=0.)
        ctrl = RelativeController(initial, dict(x=0., y=0., yaw=-.5), .2, .4, 0.)
        for t in range(10):
            for offset, yaw in ((0., -.49), (.1, -.4), (.7, -.4)):
                pose = dict(initial, yaw=yaw, speed=0., angular_speed=0., odom_stamp=t+offset)
                self.assertFalse(ctrl.step(pose, t+offset)[1])
        with self.assertRaisesRegex(RuntimeError, "No progress"):
            ctrl.step(dict(pose, odom_stamp=10.1), 10.1)

    def test_stalled_turn_increases_speed_within_configured_cap(self):
        initial = dict(x=0., y=0., yaw=0., odom_yaw=0.)
        for direction in (1, -1):
            with self.subTest(direction=direction):
                target = dict(x=0., y=0., yaw=direction * math.radians(30))
                controller = RelativeController(initial, target, .2, .4, 0.)

                def step(angle, now):
                    pose = dict(x=0., y=0., yaw=direction * math.radians(angle),
                                speed=0., angular_speed=0., odom_stamp=now)
                    return controller.step(pose, now)

                for angle, now, speed in ((18, 1., .30), (18.4, 1.5, .30),
                                          (18.5, 1.75, .35), (19, 2.5, .40),
                                          (19, 3.25, .40), (28.6, 3.5, 0.)):
                    command, done = step(angle, now)
                    self.assertEqual(command[:2], (0., 0.))
                    self.assertAlmostEqual(command[2], direction * speed)
                    self.assertFalse(done)
                self.assertEqual(step(28.6, 4.1), ((0., 0., 0.), True))

    def test_position_boundary_crossing_waits_for_stop_before_correcting(self):
        initial = dict(x=0., y=0., yaw=0., odom_yaw=0.)
        target = dict(x=.3, y=0., yaw=0.)
        controller = RelativeController(initial, target, .2, .3, 0.)

        def step(x, speed, now):
            pose = dict(x=x, y=0., yaw=0., speed=speed, angular_speed=0., odom_stamp=now)
            return controller.step(pose, now)

        self.assertEqual(step(.28, .09, 2.), ((0., 0., 0.), False))
        self.assertEqual(step(.269, .06, 2.1), ((0., 0., 0.), False))
        self.assertEqual(step(.269, .01, 2.2), ((0., 0., 0.), False))
        self.assertEqual(step(.269, .01, 2.8), ((.2, 0., 0.), False))
        self.assertEqual(step(.275, .06, 2.9), ((.2, 0., 0.), False))
        self.assertEqual(step(.281, .06, 3.), ((0., 0., 0.), False))
        self.assertEqual(step(.271, .01, 3.1), ((0., 0., 0.), False))
        self.assertEqual(step(.271, .01, 3.7), ((0., 0., 0.), True))

    def test_straight_move_finishes_after_one_settle_within_both_tolerances(self):
        initial = dict(x=0., y=0., yaw=0., odom_yaw=0.)
        target = dict(x=.3, y=0., yaw=0.)
        controller = RelativeController(initial, target, .2, .5, 0.)
        pose = dict(x=.282, y=0., yaw=math.radians(3.22),
                    speed=0., angular_speed=0., odom_stamp=4.25)
        self.assertEqual(controller.step(pose, 4.25), ((0., 0., 0.), False))
        pose["odom_stamp"] = 4.75
        self.assertEqual(controller.step(pose, 4.75), ((0., 0., 0.), True))

    def run_move(self, args):
        plugin, sim, events = make()
        result = plugin.dispatch("move", args)
        self.assertEqual((result["ret"], result["state"], result["control"]), (0, "moving", "closed_loop"))
        self.assertTrue(result["action_id"].startswith("go2_point_"))
        wait_idle(self, plugin, events=events)
        self.assertEqual(len(events), 1)
        ident, status, summary, tool = events[0]
        self.assertEqual((ident, status, tool), (result["action_id"], "completed", "loco_relative_move"))
        length = math.hypot(args.get("x", 0), args.get("y", 0))
        self.assertLessEqual(summary["position_error_m"], min(.08, length * .1) if length else .08)
        angle = args.get("angle", 0)
        self.assertLessEqual(abs(summary["angle_error_deg"]), min(5., angle * .1) if angle else 5.)
        self.assertLess(len(__import__("json").dumps(summary)), 600)
        for vx, vy, vyaw in sim.sent:
            if vx or vy:
                self.assertLessEqual(abs(vyaw), .12, "only heading hold may accompany translation")
        return sim

    def test_translate_then_turn_completes(self):
        sim = self.run_move({"x": .5, "angle": 90, "direction": "left"})
        self.assertAlmostEqual(sim.yaw, math.pi / 2, delta=math.radians(5))
        first_turn = next(i for i, c in enumerate(sim.sent) if c[2])
        self.assertTrue(all(c[2] == 0 for c in sim.sent[:first_turn]))
        self.assertGreater(first_turn, 0, "translation must come first")

    def test_lateral_move_completes(self):
        sim = self.run_move({"y": -.4})
        self.assertAlmostEqual(sim.y, -.4, delta=.04)


class TestStopAndFaults(unittest.TestCase):
    def test_stop_move_cancels_with_confirmation(self):
        plugin, sim, events = make(Sim(converge=False))
        plugin.dispatch("move", {"x": 3.})
        time.sleep(.3)
        stopped = plugin.dispatch("stop_move", {})
        self.assertEqual((stopped["ret"], stopped["state"]), (0, "idle"))
        self.assertTrue(stopped["stop_confirmed_by_feedback"])
        wait_events(self, events)
        self.assertEqual(events[-1][1], "cancelled")
        self.assertEqual(sim.sent[-1], (0., 0., 0.))

    def test_unconfirmed_stop_latches_until_confirmed(self):
        plugin, sim, _ = make()
        sim.snapshot()
        sim.fake_motion_after_stop = 10 ** 6
        failed = plugin.dispatch("stop_move", {})
        self.assertEqual((failed["ret"], failed["state"]), (None, "stop_failed"))
        self.assertIn("retry stop_move", plugin.dispatch("move", {"x": .5})["error"])
        sim.fake_motion_after_stop = 0
        self.assertEqual(plugin.dispatch("stop_move", {})["state"], "idle")
        self.assertFalse(plugin.faulted)

    def test_stale_feedback_stops_and_latches(self):
        plugin, sim, events = make(Sim(converge=False))
        plugin.dispatch("move", {"x": 3.})
        time.sleep(.2)
        sim.frozen = True
        wait_idle(self, plugin, events=events)
        self.assertEqual(events[-1][1], "error")
        self.assertEqual(events[-1][2]["safety_reason"], "feedback_stale")
        self.assertTrue(plugin.faulted)
        self.assertEqual(sim.sent[-1], (0., 0., 0.))

    def test_admission_loss_mid_run_stops_and_latches(self):
        state = {"admitted": True, "remote_controller_blocked": False}
        plugin, sim, events = make(Sim(converge=False), admission=lambda: dict(state))
        plugin.dispatch("move", {"x": 3.})
        time.sleep(.2)
        state["admitted"] = False  # e.g. remote controller takes over
        wait_idle(self, plugin, events=events)
        self.assertEqual(events[-1][2]["safety_reason"], "locomotion_not_ready")
        self.assertTrue(events[-1][2]["stop_confirmed_by_feedback"])
        self.assertTrue(plugin.faulted)

    def test_timeout_reports_error(self):
        plugin, _, events = make(Sim(converge=False))
        plugin.MAX_MOTION_SECONDS = .4
        plugin.dispatch("move", {"x": 3.})
        wait_idle(self, plugin, events=events)
        self.assertEqual(events[-1][1], "error")
        self.assertIn("deadline", events[-1][2]["error"])

    def test_send_failure_reports_error(self):
        plugin, sim, events = make()
        sim.ret = 3102
        plugin.dispatch("move", {"x": .5})
        wait_idle(self, plugin, events=events)
        self.assertEqual(events[-1][1], "error")
        self.assertTrue(plugin.faulted)


class Peer:
    def __init__(self, gate=None):
        self.actions, self.gate = [], gate

    def dispatch(self, action, args):
        self.actions.append(action)
        if self.gate:
            self.gate.wait(5)
        return {"ret": 0}


class TestBaseExclusion(unittest.TestCase):
    def test_running_card_rejects_motion_and_stop_cancels_it(self):
        plugin, _, events = make(Sim(converge=False))
        plugin.dispatch("move", {"x": 3.})
        peer = Peer()
        self.assertIn("error", plugin.dispatch_base(peer, "move", {}))
        self.assertEqual(plugin.dispatch_base(peer, "info", {}), {"ret": 0})
        self.assertEqual(plugin.dispatch_base(peer, "damp", {}), {"ret": 0})
        self.assertFalse(plugin.busy)
        wait_events(self, events)
        self.assertEqual(events[-1][1], "cancelled")
        self.assertEqual(peer.actions, ["info", "damp"])

    def test_blocking_peer_runs_outside_card_locks(self):
        plugin, sim, _ = make()
        sim.snapshot()
        gate = threading.Event()
        worker = threading.Thread(target=plugin.dispatch_base, args=(Peer(gate), "move", {}))
        worker.start()
        time.sleep(.1)
        self.assertIn("Another base action", plugin.dispatch("move", {"x": .5})["error"])
        started = time.monotonic()
        self.assertEqual(plugin.dispatch("stop_move", {})["state"], "idle")
        self.assertLess(time.monotonic() - started, 3.)
        gate.set()
        worker.join(5)
        self.assertEqual(plugin.peer_calls, 0)


class TestPointBackend(unittest.TestCase):
    def test_move_and_stop_use_sportclient_move(self):
        client = mock.Mock()
        client.Move.return_value = 0
        backend = PointBackend(client, PoseFeedback())
        self.assertEqual(backend.command(.3, 0., 0.), 0)
        backend.command(0., 0., 0.)
        self.assertEqual(client.Move.call_args_list, [mock.call(.3, 0., 0.), mock.call(0., 0., 0.)])
        client.StopMove.assert_not_called()


def load_main():
    stubs = {name: types.ModuleType(name) for name in (
        "yaml", "rclpy", "rclpy.executors", "rclpy.node", "rclpy.qos", "std_msgs", "std_msgs.msg",
        "unitree_sdk2py", "unitree_sdk2py.core", "unitree_sdk2py.core.channel", "rpc_proxy",
        "unitree_sdk2py.go2", "unitree_sdk2py.go2.sport", "unitree_sdk2py.go2.sport.sport_client")}
    stubs["unitree_sdk2py.core.channel"].ChannelFactoryInitialize = None
    stubs["rpc_proxy"].RpcProxy = object
    stubs["rclpy.node"].Node = lambda name: mock.Mock(name=name)
    stubs["rclpy.qos"].QoSProfile = lambda **kw: kw
    stubs["rclpy.qos"].ReliabilityPolicy = stubs["rclpy.qos"].HistoryPolicy = mock.Mock()
    stubs["std_msgs.msg"].String = object
    stubs["unitree_sdk2py.go2.sport.sport_client"].SportClient = mock.Mock
    stubs.update(relative_feedback=feedback_mod, loco_relative_move=card_mod)
    sys.path.insert(0, str(ROOT))
    with mock.patch.dict(sys.modules, stubs):
        main = _exec("go2_main_test", GO2 / "main.py", stubs)
        bundle = object.__new__(main.Go2DeviceBundle)
        return main, bundle, stubs


class TestMainWiring(unittest.TestCase):
    def build(self, sport=None, remote=None, nav=False, *, with_state=True, **cfg):
        main, bundle, stubs = load_main()
        loco_state = types.SimpleNamespace(PREFIX="loco_state", sport_mode=sport)
        loco = types.SimpleNamespace(PREFIX="loco", continuous_move_active=False)
        state = types.SimpleNamespace(PREFIX="state", motion_remote=remote)
        spatial = types.SimpleNamespace(PREFIX="spatial", nav_executing=nav)
        bundle._plugins = [loco_state, loco, spatial]
        if with_state:
            bundle._plugins.append(state)
        nodes = []
        executor = types.SimpleNamespace(add_node=nodes.append, remove_node=nodes.remove,
                                         get_nodes=lambda: list(nodes))
        with mock.patch.dict(sys.modules, stubs):
            plugin = bundle._load_relative_move({"enabled": True, **cfg}, "ns", executor)
        return plugin, loco, nodes

    def sport(self, mode=1, progress=0., age=0.):
        return {"mode": mode, "progress": progress, "gait_type": 1, "error_code": 0,
                "ts": time.monotonic() - age}

    def test_admission_modes_progress_age_and_remote(self):
        idle = dict(available=True, fresh=True, active=False)
        for fields, expected in [({}, True), ({"mode": 3}, False), ({"progress": 1.}, False),
                                 ({"age": 2.}, False), (None, False)]:
            sport = self.sport(**fields) if fields is not None else None
            plugin = self.build(sport, idle, allowed_modes=[1])[0]
            self.assertIs(plugin.admission()["admitted"], expected, fields)

    def test_state_required_before_feedback_registration(self):
        with mock.patch.object(feedback_mod, 'create_feedback_node') as create:
            with self.assertRaisesRegex(ValueError, 'state.enabled'):
                self.build(with_state=False, allowed_modes=[1])
            create.assert_not_called()

    def test_remote_must_be_present_fresh_and_explicitly_idle(self):
        idle = dict(available=True, fresh=True, active=False)
        for remote in (None, dict(idle, available=False), dict(idle, fresh=False),
                       dict(idle, active=True), {"available": True, "fresh": True}):
            with self.subTest(remote=remote):
                plugin = self.build(self.sport(), remote, allowed_modes=[1])[0]
                plugin.loco.feedback.update_odom({"position": [0, 0], "velocity": [0, 0],
                                                  "imu": {"rpy": [0, 0, 0]}, "yaw_speed": 0})
                result = plugin.dispatch("move", {"x": .5})
                self.assertTrue(result["locomotion_admission"]["remote_controller_blocked"])
                plugin.loco.client.Move.assert_not_called()

    def test_modes_require_explicit_opt_in(self):
        with self.assertRaisesRegex(ValueError, "allowed_modes"):
            self.build()
        for invalid in (None, [], "13", [True], [1.5], [-1], [256]):
            with self.subTest(modes=invalid), self.assertRaisesRegex(ValueError, "allowed_modes"):
                self.build(allowed_modes=invalid)

    def test_remote_feedback_fault_stops_and_operator_input_yields(self):
        for status in ("unavailable", "stale", "operator_input"):
            with self.subTest(status=status):
                remote = dict(available=True, fresh=True, active=False)
                wired = self.build(self.sport(), remote, allowed_modes=[1])[0]
                plugin, sim, events = make(Sim(converge=False), admission=wired.admission)

                def command(vx, vy, vyaw):
                    if vx and status == "unavailable":
                        remote.clear()
                    elif vx and status == "stale":
                        remote["fresh"] = False
                    elif vx:
                        remote.update(active=True, available=False, fresh=False)
                    return Sim.command(sim, vx, vy, vyaw)

                sim.command = command
                plugin.dispatch("move", {"x": 1.})
                wait_idle(self, plugin, events=events)
                self.assertTrue(plugin.faulted)
                self.assertEqual(events[0][1], "error")
                self.assertEqual(events[0][2]["safety_reason"], "remote_control_lost")
                self.assertEqual(events[0][2]["remote_controller_status"], status)
                self.assertNotEqual(sim.sent[0], (0., 0., 0.))
                if status == "operator_input":
                    self.assertEqual(len(sim.sent), 1)
                    self.assertFalse(events[0][2]["stop_confirmed_by_feedback"])
                else:
                    self.assertTrue(events[0][2]["stop_confirmed_by_feedback"])
                    self.assertTrue(sim.sent[1:])
                    self.assertEqual(set(sim.sent[1:]), {(0., 0., 0.)})

    def test_takeover_during_stop_confirmation_remains_passive_until_reset(self):
        state = dict(admitted=True, remote_controller_blocked=False)
        plugin, sim, _ = make(admission=lambda: dict(state))
        snapshot = sim.snapshot
        def takeover():
            state.update(admitted=False, remote_controller_blocked=True)
            return snapshot()
        sim.snapshot = takeover
        self.assertEqual(plugin.dispatch('stop_move', {})['state'], 'stop_failed')
        self.assertEqual(len(sim.sent), 2)
        sim.snapshot = snapshot
        state.update(admitted=True, remote_controller_blocked=False)
        plugin.dispatch('stop', {})
        self.assertTrue(plugin.faulted)
        self.assertEqual(plugin.dispatch('stop_move', {})['state'], 'idle')
        self.assertFalse(plugin.faulted)
        self.assertEqual(len(sim.sent), 2)

    def test_takeover_before_cancel_and_shutdown_never_writes(self):
        state = dict(admitted=True, remote_controller_blocked=False)
        plugin, sim, events = make(admission=lambda: dict(state))
        plugin.dispatch('move', {'x': 1.})
        with plugin.command_lock:
            state.update(admitted=False, remote_controller_blocked=True)
            sim.cmd = (0., 0., 0.)  # Operator stops independently.
            before = list(sim.sent)
        self.assertEqual(plugin.dispatch('stop_move', {})['state'], 'stop_failed')
        wait_events(self, events)
        self.assertEqual(events[0][1], 'error')
        self.assertTrue(events[0][2]['stop_confirmed_by_feedback'])
        self.assertTrue(plugin.faulted)
        plugin.stop()
        self.assertEqual(sim.sent, before)

    def test_base_available_checks_loco_nav_motion_and_feedback(self):
        plugin, loco, _ = self.build(self.sport(), allowed_modes=[1])
        self.assertIn("feedback_unavailable", plugin.can_start()["busy"][0])
        plugin.loco.feedback.update_odom({"position": [0, 0, 0], "velocity": [0, 0, 0],
                                          "imu": {"rpy": [0, 0, 0]}, "yaw_speed": 0})
        self.assertEqual(plugin.can_start(), {"available": True, "busy": []})
        loco.continuous_move_active = True
        self.assertEqual(plugin.can_start()["busy"], ["loco_continuous_move"])
        plugin = self.build(self.sport(), nav=True, allowed_modes=[1])[0]
        plugin.loco.feedback.update_odom({"position": [0, 0, 0], "velocity": [.3, 0, 0],
                                          "imu": {"rpy": [0, 0, 0]}, "yaw_speed": 0})
        self.assertEqual(plugin.can_start()["busy"], ["spatial_navigation", "base_moving"])

    def test_close_is_idempotent(self):
        plugin, _, nodes = self.build(self.sport(), allowed_modes=[1])
        self.assertEqual(len(nodes), 1)
        plugin.loco.close()
        plugin.loco.close()
        self.assertEqual(nodes, [])

    def test_base_tools_and_stop_order(self):
        main, bundle, _ = load_main()
        point = mock.Mock()
        peer = types.SimpleNamespace(get_tool=lambda: {
            "name": "future_base_tool", "type": "actuator", "inputSchema": {"x-resource": ["base", "arm"]},
        })
        bundle._point_card = point
        bundle._plugins = [peer]
        bundle.dispatch("future_base_tool", {"action": "move"})
        point.dispatch_base.assert_called_once_with(peer, "move", {"_tool_name": "future_base_tool"})
        order = []
        bundle._plugins = [types.SimpleNamespace(PREFIX=p, stop=lambda p=p: order.append(p))
                           for p in ("loco", "spatial", "loco_relative_move")]
        bundle.stop_all()
        self.assertEqual(order, ["loco_relative_move", "loco", "spatial"])


class TestManifest(unittest.TestCase):
    def test_unverified_card_disabled_and_unlisted(self):
        self.assertNotIn("loco_relative_move", (GO2 / "driver.yaml").read_text())
        block = (GO2 / "config.yaml").read_text().split("  loco_relative_move:\n", 1)[1]
        settings = [line.strip() for line in block.splitlines() if not line.strip().startswith('#')]
        self.assertEqual(settings[0], "enabled: false")
        self.assertIn("allowed_modes: []", settings)
        main, _, _ = load_main()
        bundle = main.Go2DeviceBundle({"plugins": {"loco_relative_move": {"enabled": False}}}, "ns", None, None)
        self.assertNotIn("loco_relative_move", [tool["name"] for tool in bundle.get_all_tools()])

    def test_image_includes_modules_for_verified_deployments(self):
        docker = (GO2 / "Dockerfile").read_text()
        for name in ("loco_relative_move.py", "relative_feedback.py"):
            self.assertIn(f"COPY {name} /work/{name}", docker)


if __name__ == "__main__":
    unittest.main()
