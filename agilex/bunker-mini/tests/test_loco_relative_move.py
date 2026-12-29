"""Unit tests for the loco_relative_move math layer (relative_math.py).

No ROS, no CAN, no robot. Run from agilex/bunker-mini:

    python -m pytest tests/test_loco_relative_move.py -q
"""

from __future__ import annotations

import math
import sys
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from relative_math import (  # noqa: E402
    BunkerPoseTracker,
    BunkerRelativeController,
    ControllerError,
    ControllerStalled,
    FeedbackMissing,
    MotionSafety,
    OdomReset,
    PositionResidual,
    SafetyViolation,
    wrap,
)


def snap(left_mm: float, right_mm: float, *, seq: int, age_ms: float = 0.0) -> dict:
    return {
        "wheel_odometry_raw": {
            "left_wheel_mm": left_mm,
            "right_wheel_mm": right_mm,
        },
        "wheel_odometry_seq": seq,
        "wheel_odometry_age_ms": age_ms,
    }


def pose(x: float = 0.0, y: float = 0.0, yaw: float = 0.0,
         *, stamp: float = 0.0, speed: float = 0.0, yaw_rate: float = 0.0,
         generation: int = 0, roll: float = 0.0, pitch: float = 0.0) -> dict:
    return {
        "x": x, "y": y, "yaw": yaw,
        "odom_yaw": wrap(yaw), "raw_yaw": wrap(yaw),
        "odom_stamp": stamp, "odom_generation": generation,
        "speed": speed, "yaw_rate": yaw_rate, "angular_speed": abs(yaw_rate),
        "roll": roll, "pitch": pitch,
    }


# ---------------------------------------------------------------------------
# Tracker
# ---------------------------------------------------------------------------


class TrackerTests(unittest.TestCase):
    def test_straight_one_metre(self):
        tracker = BunkerPoseTracker(0.575)
        tracker.update(snap(0, 0, seq=1), now=0.0)
        result = tracker.update(snap(1000, 1000, seq=2), now=1.0)
        self.assertAlmostEqual(result["x"], 1.0, places=6)
        self.assertAlmostEqual(result["y"], 0.0, places=6)
        self.assertAlmostEqual(result["yaw"], 0.0, places=6)
        self.assertAlmostEqual(result["speed"], 1.0, places=6)
        self.assertAlmostEqual(result["odom_yaw"], 0.0, places=6)

    def test_90_degree_turn(self):
        tracker = BunkerPoseTracker(0.575)
        tracker.update(snap(0, 0, seq=1), now=0.0)
        result = tracker.update(snap(0, 903, seq=2), now=1.0)
        # 903 mm / 575 mm = 1.570435 rad; close enough to 90 deg, but not
        # exactly pi/2 (the exact 90-degree differential is 903.2 mm).
        self.assertAlmostEqual(result["yaw"], math.pi / 2, delta=1e-3)
        d_theta = 0.903 / 0.575
        half = d_theta / 2.0
        ds = 0.903 / 2.0
        self.assertAlmostEqual(result["x"], ds * math.cos(half), places=6)
        self.assertAlmostEqual(result["y"], ds * math.sin(half), places=6)
        self.assertAlmostEqual(result["yaw_rate"], math.pi / 2, delta=1e-3)

    def test_duplicate_sequence_is_not_integrated_twice(self):
        tracker = BunkerPoseTracker(0.575)
        tracker.update(snap(0, 0, seq=1), now=0.0)
        tracker.update(snap(1000, 1000, seq=2), now=1.0)
        first = tracker.snapshot()
        second = tracker.update(snap(1000, 1000, seq=2), now=2.0)
        self.assertAlmostEqual(first["x"], second["x"], places=9)
        self.assertEqual(first["odom_stamp"], second["odom_stamp"])
        self.assertGreater(second["feedback_age_s"], 0.0)

    def test_distance_scale(self):
        tracker = BunkerPoseTracker(0.575, distance_scale=1.1, max_delta_m=2.0)
        tracker.update(snap(0, 0, seq=1), now=0.0)
        result = tracker.update(snap(1000, 1000, seq=2), now=1.0)
        self.assertAlmostEqual(result["x"], 1.1, places=6)

    def test_counter_jump_resets_and_raises(self):
        tracker = BunkerPoseTracker(0.575)
        tracker.update(snap(0, 0, seq=1), now=0.0)
        with self.assertRaises(OdomReset) as ctx:
            tracker.update(snap(2000, 2000, seq=2), now=1.0)
        self.assertEqual(ctx.exception.generation, 1)
        result = tracker.snapshot()
        self.assertAlmostEqual(result["x"], 0.0)
        self.assertAlmostEqual(result["y"], 0.0)
        self.assertEqual(result["odom_generation"], 1)

    def test_missing_raw_feedback(self):
        tracker = BunkerPoseTracker(0.575)
        with self.assertRaises(FeedbackMissing):
            tracker.update({"wheel_odometry_seq": 1, "wheel_odometry_age_ms": 0})

    def test_missing_seq_requires_can_runtime_change(self):
        tracker = BunkerPoseTracker(0.575)
        with self.assertRaises(FeedbackMissing):
            tracker.update({
                "wheel_odometry_raw": {"left_wheel_mm": 0, "right_wheel_mm": 0},
                "wheel_odometry_age_ms": 0,
            })

    def test_invalid_track_width(self):
        with self.assertRaises(ValueError):
            BunkerPoseTracker(0.0)

    def test_consumes_real_can_runtime_snapshot(self):
        """Contract check: BunkerCAN.snapshot() keys feed the tracker directly."""
        from can_runtime import BunkerCAN

        can = BunkerCAN({}, "can1")
        tracker = BunkerPoseTracker(0.575)

        def receive(left_mm, right_mm, received_at):
            # Mirrors the ODOMETRY_ID branch of BunkerCAN._receive_loop.
            can._wheel_odometry = {"left_wheel_mm": left_mm, "right_wheel_mm": right_mm}
            can._wheel_odometry_at = received_at
            can._wheel_odometry_seq += 1

        with self.assertRaises(FeedbackMissing):  # no 0x311 frame yet
            tracker.update(can.snapshot())

        t0 = time.monotonic()
        receive(0, 0, t0 - 1.0)
        tracker.update(can.snapshot())
        receive(500, 500, t0 - 0.5)
        result = tracker.update(can.snapshot())
        self.assertAlmostEqual(result["x"], 0.5, places=6)
        self.assertAlmostEqual(result["yaw"], 0.0, places=6)

        # Same frame read again (seq unchanged): no double integration,
        # and the age keeps growing so stale-feedback detection works.
        again = tracker.update(can.snapshot())
        self.assertAlmostEqual(again["x"], 0.5, places=6)
        self.assertGreaterEqual(again["feedback_age_s"], 0.5)


# ---------------------------------------------------------------------------
# Safety
# ---------------------------------------------------------------------------


class SafetyTests(unittest.TestCase):
    def make(self) -> MotionSafety:
        return MotionSafety(0.3, math.radians(25.0))

    def test_valid_pose_passes(self):
        safety = self.make()
        safety.check(pose(stamp=0.1), now=0.1)

    def test_stale_feedback(self):
        safety = self.make()
        with self.assertRaises(SafetyViolation) as ctx:
            safety.check(pose(stamp=0.0), now=0.6)
        self.assertEqual(ctx.exception.reason, "feedback_stale")

    def test_position_jump(self):
        safety = self.make()
        safety.check(pose(stamp=0.0), now=0.0)
        with self.assertRaises(SafetyViolation) as ctx:
            safety.check(pose(x=0.5, stamp=0.1), now=0.1)
        self.assertEqual(ctx.exception.reason, "position_jump")

    def test_heading_jump(self):
        safety = self.make()
        safety.check(pose(stamp=0.0), now=0.0)
        with self.assertRaises(SafetyViolation) as ctx:
            safety.check(pose(yaw=1.0, stamp=0.1), now=0.1)
        self.assertEqual(ctx.exception.reason, "attitude_jump")

    def test_odom_generation_change(self):
        safety = self.make()
        safety.check(pose(stamp=0.0, generation=0), now=0.0)
        with self.assertRaises(SafetyViolation) as ctx:
            safety.check(pose(stamp=0.1, generation=1), now=0.1)
        self.assertEqual(ctx.exception.reason, "odom_reset")

    def test_linear_overspeed_is_sustained(self):
        safety = self.make()
        with self.assertRaises(SafetyViolation) as ctx:
            for tick in range(5):
                safety.check(pose(speed=1.0, stamp=tick * 0.1), now=tick * 0.1)
        self.assertEqual(ctx.exception.reason, "linear_overspeed")

    def test_nonfinite_feedback(self):
        safety = self.make()
        with self.assertRaises(SafetyViolation) as ctx:
            safety.check(pose(x=float("nan")), now=0.0)
        self.assertEqual(ctx.exception.reason, "feedback_invalid")

    def test_tilt_is_inactive_without_imu(self):
        safety = self.make()
        safety.check(pose(stamp=0.0, roll=0.0, pitch=0.0), now=0.0)


# ---------------------------------------------------------------------------
# Controller
# ---------------------------------------------------------------------------


class Sim:
    """Differential robot for controller tests.

    Default is ideal (no slip, no lag). ``tau`` adds a first-order velocity
    lag and the dead bands drop small commands, as a heavy tracked base does.
    """

    def __init__(self, tau: float = 0.0, lin_deadband: float = 0.0,
                 yaw_deadband: float = 0.0):
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.speed = 0.0
        self.yaw_rate = 0.0
        self.vx = 0.0
        self.stamp = 0.0
        self.tau = tau
        self.lin_deadband = lin_deadband
        self.yaw_deadband = yaw_deadband

    def pose(self) -> dict:
        result = pose(self.x, self.y, self.yaw, stamp=self.stamp,
                      speed=self.speed, yaw_rate=self.yaw_rate)
        result["vx"] = self.vx
        return result

    def apply(self, vx: float, vyaw: float, dt: float = 0.05) -> None:
        if abs(vx) < self.lin_deadband:
            vx = 0.0
        if abs(vyaw) < self.yaw_deadband:
            vyaw = 0.0
        if self.tau > 0:
            k = min(1.0, dt / self.tau)
            vx = self.vx + (vx - self.vx) * k
            vyaw = self.yaw_rate + (vyaw - self.yaw_rate) * k
        mid = self.yaw + vyaw * dt / 2.0
        self.x += vx * dt * math.cos(mid)
        self.y += vx * dt * math.sin(mid)
        self.yaw += vyaw * dt
        self.vx = vx
        self.speed = abs(vx)
        self.yaw_rate = vyaw
        self.stamp += dt

    def coast(self, seconds: float = 1.5) -> None:
        for _ in range(int(seconds / 0.05)):
            self.apply(0.0, 0.0)


def run(controller: BunkerRelativeController, sim: Sim,
        max_steps: int = 4000, dt: float = 0.05) -> None:
    for _ in range(max_steps):
        vx, vyaw, done = controller.step(sim.pose(), sim.stamp)
        if done:
            return
        sim.apply(vx, vyaw, dt)
    raise AssertionError("controller did not converge")


def align_controller(controller: BunkerRelativeController, sim: Sim) -> None:
    """Run the explicit aim phase until the controller starts translation."""
    for _ in range(1000):
        if controller.phase != "align":
            return
        vx, vyaw, done = controller.step(sim.pose(), sim.stamp)
        assert not done
        sim.apply(vx, vyaw)
    raise AssertionError("controller did not finish the initial align phase")


def make_controller(sim: Sim, x: float, angle_deg: float,
                    *, sign: int = 1, y: float = 0.0,
                    **kwargs) -> BunkerRelativeController:
    return BunkerRelativeController(
        sim.pose(), x, math.radians(angle_deg) * sign,
        0.3, 0.08, math.radians(25.0), math.radians(10.0), sim.stamp,
        y=y, **kwargs,
    )


def final_error(controller: BunkerRelativeController, sim: Sim) -> tuple[float, float]:
    """Ground-truth error after the plant has coasted to rest."""
    sim.coast()
    position = math.hypot(controller.target_x - sim.x, controller.target_y - sim.y)
    angle = abs(math.degrees(controller.target_yaw - sim.yaw))
    return position, angle


# Aim band is 2 cm / 1.5 deg; allow a little discretization slack.
AIM_POS = 0.025
AIM_DEG = 2.0


class ControllerTests(unittest.TestCase):
    def test_noop(self):
        sim = Sim()
        controller = make_controller(sim, 0.0, 0.0)
        self.assertTrue(controller.done)
        self.assertEqual(controller.step(sim.pose(), 0.0), (0.0, 0.0, True))

    def test_forward_half_metre(self):
        sim = Sim()
        controller = make_controller(sim, 0.5, 0.0)
        run(controller, sim)
        self.assertLessEqual(controller.error["position_error_m"], 0.08)
        self.assertLessEqual(abs(math.degrees(wrap(sim.yaw))), 5.0)

    def test_forward_one_metre(self):
        sim = Sim()
        controller = make_controller(sim, 1.0, 0.0)
        run(controller, sim)
        self.assertLessEqual(controller.error["position_error_m"], 0.08)

    def test_pure_turn_90_left(self):
        sim = Sim()
        controller = make_controller(sim, 0.0, 90.0, sign=1)
        run(controller, sim)
        self.assertLessEqual(abs(math.degrees(wrap(sim.yaw - math.pi / 2))), 5.0)
        self.assertLessEqual(controller.error["position_error_m"], 0.08)

    def test_pure_turn_90_right(self):
        sim = Sim()
        controller = make_controller(sim, 0.0, 90.0, sign=-1)
        run(controller, sim)
        self.assertLessEqual(abs(math.degrees(wrap(sim.yaw + math.pi / 2))), 5.0)

    def test_forward_then_turn(self):
        sim = Sim()
        controller = make_controller(sim, 0.5, 90.0, sign=1)
        run(controller, sim)
        self.assertLessEqual(controller.error["position_error_m"], 0.08)
        self.assertLessEqual(
            abs(math.degrees(wrap(sim.yaw - math.pi / 2))), 5.0)

    def test_half_turn_left_keeps_direction(self):
        sim = Sim()
        controller = make_controller(sim, 0.0, 180.0, sign=1)
        run(controller, sim)
        self.assertLessEqual(abs(math.degrees(wrap(sim.yaw - math.pi))), 5.0)

    def test_half_turn_right_keeps_direction(self):
        sim = Sim()
        controller = make_controller(sim, 0.0, 180.0, sign=-1)
        run(controller, sim)
        self.assertLessEqual(abs(math.degrees(wrap(sim.yaw + math.pi))), 5.0)

    def test_stall_is_detected(self):
        sim = Sim()
        controller = make_controller(sim, 1.0, 0.0)
        controller.stall_s = 10.0
        with self.assertRaises(ControllerStalled):
            for tick in range(300):
                controller.step(sim.pose(), tick * 0.05)

    def test_deadline_is_enforced(self):
        sim = Sim()
        controller = make_controller(sim, 1.0, 0.0)
        controller.deadline = 0.2
        with self.assertRaises(ControllerError) as ctx:
            controller.step(sim.pose(), 0.3)
        self.assertEqual(ctx.exception.reason, "timeout")

    def test_reverse_then_signed_turn(self):
        sim = Sim()
        controller = make_controller(sim, -0.5, -32.5)
        align_controller(controller, sim)
        self.assertLess(controller.step(sim.pose(), sim.stamp)[0], 0)
        run(controller, sim)
        self.assertLessEqual(abs(sim.x + 0.5), 0.02)
        self.assertAlmostEqual(math.degrees(sim.yaw), -32.5, delta=1.5)

    def test_diagonal_goal_reaches_point_and_final_heading(self):
        for x, y, angle in ((1.0, 1.0, 0), (0.5, -0.5, 45), (1.2, 0.3, -90)):
            with self.subTest(x=x, y=y, angle=angle):
                sim = Sim()
                controller = make_controller(sim, x, angle, y=y)
                run(controller, sim)
                self.assertLessEqual(math.hypot(sim.x - x, sim.y - y), 0.02)
                self.assertAlmostEqual(math.degrees(sim.yaw), angle, delta=2.0)

    def test_diagonal_motion_has_distinct_align_translate_rotate_phases(self):
        sim = Sim()
        controller = make_controller(sim, 0.6, 25.0, y=0.3)
        vx, vyaw, done = controller.step(sim.pose(), sim.stamp)
        self.assertEqual(controller.phase, "align")
        self.assertEqual(vx, 0.0)
        self.assertNotEqual(vyaw, 0.0)
        self.assertFalse(done)
        align_controller(controller, sim)
        self.assertEqual(controller.phase, "translate")
        vx, vyaw, done = controller.step(sim.pose(), sim.stamp)
        self.assertGreater(vx, 0.0)
        self.assertAlmostEqual(vyaw, 0.0, delta=1e-6)
        self.assertFalse(done)
        run(controller, sim)
        self.assertLessEqual(math.hypot(sim.x - 0.6, sim.y - 0.3), 0.02)
        self.assertAlmostEqual(math.degrees(sim.yaw), 25.0, delta=2.0)

    def test_negative_x_faces_rear_to_target_then_reverses(self):
        sim = Sim()
        # Target behind and to the left: rear must face it (heading near
        # -26.6 deg) and the first nonzero linear command must be reverse.
        controller = make_controller(sim, -0.8, 0.0, y=0.4)
        align_controller(controller, sim)
        self.assertLess(controller.step(sim.pose(), sim.stamp)[0], 0)
        run(controller, sim)
        self.assertLessEqual(math.hypot(sim.x + 0.8, sim.y - 0.4), 0.02)
        self.assertAlmostEqual(math.degrees(sim.yaw), 0.0, delta=2.0)

    def test_reverse_travel_steers_toward_the_line_not_away(self):
        sim = Sim()
        controller = make_controller(sim, -1.0, 0.0)
        align_controller(controller, sim)
        # 3 cm off the line with 20 cm left: 8.5 deg, above the steering
        # dead band, so the sign of the correction is observable.
        sim.x, sim.y = -0.8, 0.03
        vx, vyaw, _done = controller.step(sim.pose(), sim.stamp)
        self.assertLessEqual(vx, 0.0)  # steers in place first at 8.5 deg error
        # Velocity direction in reverse is heading+pi, so a positive body yaw
        # moves the chassis toward -y, i.e. back to the line.
        self.assertGreater(vyaw, 0.0)
        run(controller, sim)
        self.assertLessEqual(math.hypot(sim.x + 1.0, sim.y), 0.02)

    def test_forward_overshoot_steers_back_toward_the_line(self):
        sim = Sim()
        controller = make_controller(sim, 1.0, 0.0)
        controller.phase = "translate"
        overshot = pose(1.05, 0.03, 0.0, stamp=0.0)
        vx, vyaw, _done = controller.step(overshot, 0.0)
        self.assertLessEqual(vx, 0.0)  # backing out of the overshoot
        self.assertGreater(vyaw, 0.0)  # and reversing toward -y, not away

    def test_reverse_overshoot_is_corrected_forward(self):
        controller = make_controller(Sim(), -0.5, 0)
        stopped = pose(-0.55, 0, 0)
        assert controller.reopen(stopped, 0.1)
        sim = Sim()
        sim.x = -0.55
        align_controller(controller, sim)
        vx, yaw, done = controller.step(stopped, 0.1)
        self.assertGreater(vx, 0)
        self.assertAlmostEqual(yaw, 0)
        self.assertFalse(done)

    def test_turn_uses_cumulative_angle_and_requested_sign(self):
        for angle in (270, -360):
            with self.subTest(angle=angle):
                sim = Sim()
                controller = make_controller(sim, 0, angle)
                run(controller, sim)
                self.assertAlmostEqual(math.degrees(sim.yaw), angle, delta=1.5)

    def test_short_nonzero_targets_do_not_finish_at_start(self):
        sim = Sim()
        for x, angle, axis in [(0.01, 0, 0), (-0.01, 0, 0), (0, 0.5, 1)]:
            controller = make_controller(sim, x, angle)
            if x:
                align_controller(controller, sim)
            command = controller.step(sim.pose(), 0)
            self.assertNotEqual(command[axis], 0)
            self.assertFalse(command[2])

    def test_reopen_after_stop(self):
        sim = Sim()
        controller = make_controller(sim, 0.0, 90.0)
        controller.done, controller.phase = True, "done"
        # On goal: nothing to do.
        self.assertFalse(controller.reopen(pose(0.0, 0.0, math.radians(90)), 1.0))
        # Heading drifted after stopping: back to rotate, one correction spent.
        self.assertTrue(controller.reopen(pose(0.0, 0.0, math.radians(80)), 2.0))
        self.assertEqual((controller.phase, controller.corrections, controller.done),
                         ("rotate", 1, False))
        # Position drifted: back to translate.
        self.assertTrue(controller.reopen(pose(0.2, 0.0, math.radians(90)), 3.0))
        self.assertEqual(controller.phase, "align")
        # Budget (2) exhausted: report the residual instead of claiming success.
        with self.assertRaises(PositionResidual):
            controller.reopen(pose(0.2, 0.0, math.radians(90)), 4.0)


GOALS = [(0.5, 0), (1.0, 0), (2.0, 0), (0.0, 30), (0.0, 90), (0.5, 90), (0.0, 180)]


class ConvergenceTests(unittest.TestCase):
    """Check final error with coasting and a dead band."""

    @staticmethod
    def run_like_device(controller, sim):
        """Mirror device._run_relative: run, stop and coast, re-check."""
        while True:
            run(controller, sim)
            sim.coast()
            if not controller.reopen(sim.pose(), sim.stamp):
                return

    def check(self, sim_kwargs, controller_kwargs=None, pos_max=AIM_POS, deg_max=AIM_DEG):
        corrections = 0
        for x, angle in GOALS:
            for sign in (1, -1):
                with self.subTest(x=x, angle=angle, sign=sign):
                    sim = Sim(**sim_kwargs)
                    controller = make_controller(sim, x, angle, sign=sign,
                                                 **(controller_kwargs or {}))
                    self.run_like_device(controller, sim)
                    position, heading = final_error(controller, sim)
                    self.assertLessEqual(position, pos_max)
                    self.assertLessEqual(heading, deg_max)
                    corrections += controller.corrections
        return corrections

    def test_ideal_plant_lands_in_aim_band(self):
        self.assertEqual(self.check({}), 0)

    def test_lag_and_dead_band_land_in_aim_band(self):
        self.assertEqual(
            self.check({"tau": 0.3, "lin_deadband": 0.04, "yaw_deadband": math.radians(8)}), 0)

    def test_heavy_lag_needs_stop_lead_to_reach_aim_band(self):
        heavy = {"tau": 0.5, "lin_deadband": 0.07, "yaw_deadband": math.radians(9.5)}
        # Without prediction the heading coasts past 5 deg; the post-stop
        # re-check catches it, at the cost of correction cycles.
        self.assertGreater(self.check(heavy, pos_max=0.02, deg_max=5.0), 0)
        # A calibrated stop_lead_s lands in the aim band first time.
        self.assertEqual(self.check(heavy, {"stop_lead_s": 0.5}), 0)

    def test_dead_band_above_min_speed_is_reported_as_stalled(self):
        # Commands below 0.09 m/s are swallowed but creep speed is 0.08: the
        # base cannot close the last 11 cm. Report it, never claim success.
        sim = Sim(lin_deadband=0.09)
        controller = make_controller(sim, 0.5, 0.0)
        with self.assertRaises(ControllerStalled):
            run(controller, sim)

    def test_raising_min_speed_beats_a_larger_dead_band(self):
        # The calibration remedy for the case above: raise min_speed_m_s
        # above the measured dead band and the move converges again.
        sim = Sim(lin_deadband=0.09)
        controller = BunkerRelativeController(
            sim.pose(), 0.5, 0.0, 0.3, 0.12, math.radians(25.0),
            math.radians(10.0), sim.stamp)
        self.assertEqual(controller.creep_speed, 0.12)
        self.assertEqual(controller.reverse_creep_speed, 0.08)
        run(controller, sim)
        position, _ = final_error(controller, sim)
        self.assertLessEqual(position, 0.08)

    def test_holds_inside_tolerance_when_aim_band_is_unreachable(self):
        # Stuck 1.5 cm short (inside 2 cm, outside the custom 1 cm aim band): after
        # creep_s the controller holds, settles and moves on to rotate.
        sim = Sim()
        controller = make_controller(sim, 1.0, 90.0, aim_position=0.01)
        align_controller(controller, sim)
        stuck = pose(0.985, 0.0, 0.0)
        t = 0.0
        while controller.phase == "translate":
            stuck["odom_stamp"] = t
            vx, _, _ = controller.step(stuck, t)
            t += 0.05
            self.assertLess(t, controller.creep_s + controller.settle_s + 0.5)
        self.assertEqual(controller.phase, "rotate")
        self.assertGreaterEqual(t, controller.creep_s)

    def test_hold_is_released_if_error_leaves_tolerance(self):
        sim = Sim()
        controller = make_controller(sim, 1.0, 0.0)
        align_controller(controller, sim)
        near = pose(0.99, 0.0, 0.0, stamp=1.0)
        controller.step(near, 1.0)
        self.assertTrue(controller.holding)
        far = pose(0.85, 0.0, 0.0, stamp=1.05, speed=0.1)
        vx, _, done = controller.step(far, 1.05)
        self.assertFalse(controller.holding)
        self.assertGreater(vx, 0.0)
        self.assertFalse(done)

    def test_creep_floor_inside_tolerance(self):
        sim = Sim()
        controller = make_controller(sim, 1.0, 0.0)
        align_controller(controller, sim)
        # 5 cm short: proportional term alone (0.04 m/s) would sit in the dead
        # band; the command is floored at the creep speed.
        vx, _, _ = controller.step(pose(0.95, 0.0, 0.0, stamp=1.0), 1.0)
        self.assertAlmostEqual(vx, 0.08)

    def test_invalid_aim_settings(self):
        sim = Sim()
        for kwargs in ({"aim_position": 0.1}, {"aim_angle": math.radians(6)},
                       {"aim_position": 0.0}, {"creep_s": 0.0}, {"stop_lead_s": -0.1}):
            with self.subTest(**kwargs), self.assertRaises(ValueError):
                make_controller(sim, 1.0, 0.0, **kwargs)


if __name__ == "__main__":
    unittest.main(verbosity=2)


# ---------------------------------------------------------------------------
# Card integration (device.py): schema, dispatch, arbitration, worker, ACP
# ---------------------------------------------------------------------------

import json  # noqa: E402
import threading  # noqa: E402
import types  # noqa: E402
from unittest.mock import patch  # noqa: E402

import pytest  # noqa: E402

import device as device_module  # noqa: E402
import protocol  # noqa: E402
from bunker_servo import BunkerServo  # noqa: E402
from device import BunkerMiniDevice, _acp_notify  # noqa: E402

TRACK = 0.47


class SimCAN:
    """BunkerCAN stand-in: integrates the commanded twist into track counters."""

    def __init__(self, odometry=True):
        self.lock = threading.Lock()
        self.left = self.right = 0.0
        self.seq = 0
        self.odometry = odometry
        self.received_at = time.monotonic()
        self.last = time.monotonic()
        self.target = None
        self.deadline = 0.0
        self.cancel_reason = None
        self.targets = []
        self.stops = 0
        self.mode_requests = 0
        self.inject_cancel_after = None  # (n_targets, reason)

    def _advance(self):
        now = time.monotonic()
        dt, self.last = now - self.last, now
        if self.target is not None and now < self.deadline:
            vx, wz = self.target
            centre, diff = vx * dt, wz * TRACK * dt
            self.left += (centre - diff / 2) * 1000
            self.right += (centre + diff / 2) * 1000
        elif self.target is not None:
            self.target, self.cancel_reason = None, "motion lease expired"
        if self.odometry:
            self.seq += 1
            self.received_at = now
        return now

    def snapshot(self):
        with self.lock:
            now = self._advance()
            if not self.odometry and self.seq == 0:
                return {"wheel_odometry_raw": None, "wheel_odometry_seq": 0,
                        "wheel_odometry_age_ms": None}
            return {"wheel_odometry_raw": {"left_wheel_mm": round(self.left),
                                           "right_wheel_mm": round(self.right)},
                    "wheel_odometry_seq": self.seq,
                    "wheel_odometry_age_ms": int((now - self.received_at) * 1000),
                    "motion_state": None, "motion_state_age_ms": None,
                    "last_tx_error": ""}

    def request_control_mode(self, mode=1):
        self.mode_requests += 1
        return {"changed": False, "control_mode": mode}

    def validate_target(self, linear, angular):
        return float(linear), float(angular)

    def set_target(self, linear, angular, lease_s):
        with self.lock:
            now = self._advance()
            self.targets.append((linear, angular, lease_s))
            self.target, self.deadline, self.cancel_reason = (linear, angular), now + lease_s, None
            if self.inject_cancel_after and len(self.targets) >= self.inject_cancel_after[0]:
                self.target, self.cancel_reason = None, self.inject_cancel_after[1]

    def target_status(self):
        with self.lock:
            self._advance()
            active = self.target is not None and time.monotonic() < self.deadline
            return {"active": active, "cancel_reason": self.cancel_reason, "last_tx_error": ""}

    def stop_motion(self):
        with self.lock:
            self._advance()
            self.stops += 1
            self.target, self.cancel_reason = None, "motion stopped"
            return {"state": "stopped", "zero_command_sent": True}


def make_device(can=None, **settings):
    device = BunkerMiniDevice.__new__(BunkerMiniDevice)
    device._motion_enabled = True
    device._motion_lock = threading.Lock()
    device._active_move_id = None
    device._active_move_stop = None
    device._direct_until = 0.0
    device._relative_worker = None
    device._relative_faulted = False
    device._relative_last_result = None
    device._response_lock = threading.Lock()
    device._response_events = {}
    device._response_hook_supported = True
    device.bridge = types.SimpleNamespace(
        _state_topic="/s", _battery_topic="/b", _remote_controller_topic="/r",
        _odom_topic="/o", bind_control=lambda topic, _cb: object(),
        unbind_control=lambda handle: None)
    device.config = {"max_linear_m_s": 1.0, "max_angular_deg_s": 60,
                     "loco_relative_move": {"wheel_track_m": TRACK, "settle_s": 0.1,
                                            "stop_confirm_timeout_s": 1.0,
                                            "calibrated": True, **settings}}
    device.can = can or SimCAN()
    device.servo = BunkerServo(device)
    return device


@pytest.fixture(autouse=True)
def fast_confirm(monkeypatch):
    monkeypatch.setattr(device_module, "STOP_WINDOW_S", 0.1)
    monkeypatch.setattr(device_module, "RELATIVE_BASELINE_TIMEOUT_S", 0.2)
    monkeypatch.setattr(device_module, "RELATIVE_RESPONSE_BARRIER_S", 2.0)
    monkeypatch.delenv("BUNKER_WHEEL_TRACK_M", raising=False)
    monkeypatch.delenv("BUNKER_DISTANCE_SCALE", raising=False)


def move(device, **args):
    return device.dispatch("move", {"_tool_name": "loco_relative_move", **args})


def run_to_end(device, notify, timeout=15.0):
    worker = device._relative_worker
    # Stand in for the MCP server: the worker must not publish its terminal
    # ACP event until the response carrying the action_id has been sent.
    worker.join(0.05)
    with device._response_lock:
        pending = list(device._response_events)
    for action_id in pending:
        device.response_sent(action_id)
    worker.join(timeout)
    assert not worker.is_alive(), "relative worker did not finish"
    notify.assert_called_once()
    (action_id, status, result), kwargs = notify.call_args
    assert kwargs == {"tool": "loco_relative_move"}
    return action_id, status, result


class DeferredThread:
    def __init__(self, target, args, **_kwargs):
        self.target, self.args = target, args

    def start(self):
        pass

    def is_alive(self):
        return False


def test_move_reply_action_id_is_response_marked():
    device = make_device()
    with patch("device.threading.Thread", DeferredThread):
        started = move(device, x=0.3)
    action_id = started["action_id"]
    assert type(action_id).response_mark == "relative_move_admitted"
    # The mark is a class attribute: the reply still carries the bare id.
    assert "response_mark" not in json.dumps(started)
    assert json.loads(json.dumps(started))["action_id"] == str(action_id)


def test_mcp_handler_releases_gate_after_the_reply():
    vr = pytest.importorskip("common.vendor_runtime")
    if not hasattr(vr, "marked_strings") \
            or not hasattr(vr.DriverBundle, "action_response_sent"):
        pytest.skip("this checkout's common/vendor_runtime.py predates response marks")
    import urllib.request
    from http.server import HTTPServer

    released = []

    class Bundle:
        def get_all_tools(self):
            return [{"name": "loco_relative_move", "type": "actuator",
                     "inputSchema": {"type": "object"}}]

        def dispatch(self, name, _arguments):
            return {"state": "moving",
                    "action_id": device_module.RelativeActionId("bunker_relative_aid")}

        def action_response_sent(self, action_id):
            released.append(action_id)

    server = HTTPServer(("127.0.0.1", 0),
                        vr.make_handler(lambda: Bundle(), "test", "test-driver"))
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        body = json.dumps({"jsonrpc": "2.0", "id": 1, "method": "tools/call",
                           "params": {"name": "loco_relative_move",
                                      "arguments": {"x": 0.3}}})
        request = urllib.request.Request(
            f"http://127.0.0.1:{server.server_port}/mcp", data=body.encode(),
            headers={"Content-Type": "application/json"}, method="POST")
        with urllib.request.urlopen(request, timeout=5) as response:
            payload = json.loads(response.read())
        text = payload["result"]["content"][0]["text"]
    finally:
        server.shutdown()
        server.server_close()
    assert json.loads(text)["action_id"] == "bunker_relative_aid"
    assert "response_mark" not in text
    assert released == ["bunker_relative_aid"]


def test_card_schema_contract():
    card = next(c for c in make_device().get_tools() if c["name"] == "loco_relative_move")
    schema = card["inputSchema"]
    assert card["type"] == "actuator" and card["multiInstance"] is False
    assert schema["properties"]["action"]["enum"] == ["move", "stop_move"]
    assert schema["properties"]["angle"]["type"] == "number"
    assert "enum" not in schema["properties"]["angle"]
    assert "direction" not in schema["properties"]
    assert schema["properties"]["y"]["type"] == "number"
    assert not {"minimum", "maximum"} & schema["properties"]["x"].keys()
    assert schema["x-action-params"]["move"]["params"] == ["x", "y", "angle"]
    assert schema["x-action-params"]["stop_move"]["params"] == []
    assert schema["x-resource"] == "base"
    assert schema["x-completion"] == {"actions": ["move"], "timeout": 300}
    assert schema["x-hooks"] == {"on_interrupt_motion": {"action": "stop_move"},
                                 "on_interrupt_all": {"action": "stop_move"}}
    assert "topic_in" not in card and "topic_out" not in card


@pytest.mark.parametrize("args", [
    {"x": 100}, {"x": -100}, {"x": True}, {"x": "abc"},
    {"x": float("nan")}, {"y": float("nan")}, {"y": True},
    {"angle": float("inf")}, {"angle": 10000},
    {"x": 1.0, "direction": "up"}, {"angle": -90, "direction": "left"},
])
def test_invalid_arguments_rejected_before_any_can_traffic(args):
    device = make_device()
    with pytest.raises(ValueError):
        move(device, **args)
    assert device.can.mode_requests == 0 and device.can.stops == 0
    assert device._active_move_id is None


def test_string_angle_from_canvas_is_accepted():
    device = make_device()
    with patch("device.threading.Thread", DeferredThread):
        result = move(device, x="0.5", angle="90", direction="right")
    assert result["state"] == "moving"
    assert result["target"] == {"x": 0.5, "y": 0.0, "angle_deg": -90}
    assert device._relative_worker.args[2]["angle_rad"] == pytest.approx(-math.pi / 2)


def test_diagonal_goal_passes_y_to_the_controller():
    device = make_device()
    with patch("device.threading.Thread", DeferredThread):
        result = move(device, x=0.6, y=-0.3, angle=15)
    assert result["target"] == {"x": 0.6, "y": -0.3, "angle_deg": 15}
    plan = device._relative_worker.args[2]
    assert plan["distance"] == pytest.approx(math.hypot(0.6, 0.3))
    assert device._relative_worker.args[3]["max_motion_s"] >= 1


def test_zero_goal_is_a_noop_without_worker_or_can():
    device = make_device()
    assert move(device, x=0, angle=0) == {"state": "idle", "noop": True}
    assert device.can.mode_requests == 0 and device._active_move_id is None


@pytest.mark.parametrize("track", [None, 0, -0.5, "abc", True])
def test_missing_wheel_track_fails_closed(track):
    device = make_device()
    device.config["loco_relative_move"]["wheel_track_m"] = track
    with pytest.raises(RuntimeError, match="wheel_track_m"):
        move(device, x=1.0)
    assert device.can.mode_requests == 0 and device._active_move_id is None


def test_uncalibrated_config_refuses_move_before_can():
    device = make_device()
    device.config["loco_relative_move"]["calibrated"] = False

    result = move(device, x=1.0)

    assert "not calibrated" in result["error"]
    assert device.can.mode_requests == 0 and device.can.stops == 0
    assert device.can.targets == []
    assert device._active_move_id is None
    assert device.dispatch("info", {"_tool_name": "loco_relative_move"})["calibrated"] is False


def test_wheel_track_env_override_for_calibration(monkeypatch):
    device = make_device()
    device.config["loco_relative_move"].pop("wheel_track_m")
    monkeypatch.setenv("BUNKER_WHEEL_TRACK_M", "0.61")
    with patch("device.threading.Thread", DeferredThread):
        move(device, x=1.0)
    assert device._relative_worker.args[3]["wheel_track_m"] == 0.61


def test_motion_disabled_rejects_move():
    device = make_device()
    device._motion_enabled = False
    with pytest.raises(RuntimeError, match="BUNKER_MOTION_ENABLED"):
        move(device, x=1.0)
    assert device.can.mode_requests == 0


def test_busy_base_rejects_relative_move():
    device = make_device()
    device._active_move_id = "bunker_move_other"
    result = move(device, x=1.0)
    assert "busy" in result["error"]
    assert device._active_move_id == "bunker_move_other"
    assert device.can.stops == 0 and device.can.targets == []


def test_relative_move_pauses_running_servo_and_blocks_other_sources():
    device = make_device()
    device.servo.dispatch("start", {"input_topic": "/actucore/navi/cmd"})
    assert device.servo.running and not device.servo.paused
    with patch("device.threading.Thread", DeferredThread):
        result = move(device, x=1.0)
    assert result["state"] == "moving"
    assert device.servo.paused
    with pytest.raises(RuntimeError):
        device.servo.dispatch("resume", {})
    busy = device.dispatch("move", {"_tool_name": "base_drive", "vx": 0.1, "duration_s": 1})
    assert "error" in busy
    assert device.can.targets == []


def test_closed_loop_move_completes_on_simulated_chassis():
    device = make_device()
    with patch("device._acp_notify") as notify:
        started = move(device, x=0.3, angle=30, direction="left")
        action_id, status, result = run_to_end(device, notify)
    assert action_id == started["action_id"]
    assert status == "completed", result
    assert result["position_error_m"] <= 0.02
    assert result["angle_error_deg"] <= 5
    assert result["stop_confirmed_by_feedback"] is True
    assert result["odom_source"] == "wheel_odometry"
    assert result["phase"] == "done"
    assert "safety_reason" not in result
    assert len(json.dumps(result)) < 600
    # Physical check against the simulated tracks, not just the controller.
    can = device.can
    yaw = (can.right - can.left) / 1000 / TRACK
    assert math.degrees(yaw) == pytest.approx(30, abs=5)
    assert device._active_move_id is None and not device._relative_faulted
    assert all(abs(vx) <= 0.3 + 1e-9 for vx, _, _ in can.targets)
    assert all(lease == 0.3 for _, _, lease in can.targets)


@pytest.mark.parametrize(("fault", "reason"), [
    ("drop_left", "feedback_stale"),
    ("drop_right_at_stop", "stop_unconfirmed"),
    ("reset_during_move", "odom_reset"),
    ("reset_at_stop", "odom_reset"),
    ("reset_in_error_cleanup", "odom_reset"),
    (None, None),
])
def test_pulse_can_frames_determine_relative_action_result(monkeypatch, fault, reason):
    import can as python_can
    from collections import deque

    scale = 200000.0

    class Bus:
        def __init__(self):
            self.frames = deque()
            self.lock = threading.Lock()
            self.position = 0.0
            self.vx = 0.0
            self.drove = False
            self.stopped = False
            self.cleanup_started = False
            self.sent = []

        def recv(self, timeout):
            if not self.frames:
                time.sleep(0.01)
                with self.lock:
                    self.position += self.vx * 0.01 * scale
                    reset = (fault == "reset_during_move" and self.drove or
                             fault == "reset_at_stop" and self.stopped or
                             fault == "reset_in_error_cleanup" and self.cleanup_started)
                    right = 0 if reset else 900000 + round(self.position)
                    left = 900000 - round(self.position)
                    states = [(protocol.SYSTEM_STATE_ID, bytes((0, 1, 0, 0, 0, 0, 0, 0)))]
                    if not (fault == "drop_right_at_stop" and self.stopped):
                        states.append((0x252, bytes(4) + right.to_bytes(4, "big", signed=True)))
                    if not (fault in ("drop_left", "reset_in_error_cleanup") and self.drove):
                        states.append((0x253, bytes(4) + left.to_bytes(4, "big", signed=True)))
                    self.frames.extend(python_can.Message(arbitration_id=identifier, data=data,
                                                          is_extended_id=False)
                                       for identifier, data in states)
            return self.frames.popleft()

        def send(self, frame, timeout=None):
            with self.lock:
                assert frame.arbitration_id == protocol.MOTION_COMMAND_ID
                self.vx = int.from_bytes(frame.data[:2], "big", signed=True) / 1000
                self.sent.append(self.vx)
                self.drove |= self.vx != 0
                self.stopped |= (self.drove and self.vx == 0 and
                                 not runtime.target_status()["active"])

        def shutdown(self):
            pass

    bus = Bus()
    monkeypatch.setattr(python_can, "Bus", lambda **kwargs: bus)
    # Use the actual stop window: a missing side can be younger than the
    # stale threshold early in that window, but it must not advance it.
    monkeypatch.setattr(device_module, "STOP_WINDOW_S", 0.5)
    runtime = device_module.BunkerCAN({"odometry_source": "pulse",
                                      "wheel_pulses_per_meter": scale}, "can1")
    device = make_device(runtime, stop_confirm_timeout_s=0.8)
    if fault == "reset_in_error_cleanup":
        snapshot = runtime.snapshot

        def reset_during_cleanup():
            result = snapshot()
            # The running action first fails on a stale left motor. Arm the
            # right motor reset only when sampling after the explicit stop.
            with bus.lock:
                if bus.stopped:
                    bus.cleanup_started = True
            return result

        monkeypatch.setattr(runtime, "snapshot", reset_during_cleanup)
    runtime.start()
    try:
        deadline = time.monotonic() + 2
        while runtime.snapshot()["wheel_odometry_seq"] == 0:
            assert time.monotonic() < deadline
            time.sleep(0.01)
        with patch("device._acp_notify") as notify:
            started = move(device, x=0.3)
            action_id, status, result = run_to_end(device, notify, timeout=8)
        assert action_id == started["action_id"]
        assert result["commanded"] and bus.drove and bus.sent[-1] == 0, result
        if fault is None:
            assert status == "completed", result
            assert result["stop_confirmed_by_feedback"] is True
        else:
            assert status == "error" and result["safety_reason"] == reason, result
            assert device._relative_faulted
            if fault.startswith("drop") or fault == "reset_in_error_cleanup":
                assert result["stop_confirmed_by_feedback"] is False
            if fault == "reset_in_error_cleanup":
                assert runtime.snapshot()["wheel_pulse_rebases"] == 1
                assert "during stop confirmation" in result["message"]
    finally:
        runtime.stop()


def test_cancel_before_worker_runs_never_commands_motion():
    device = make_device()
    with patch("device.threading.Thread", DeferredThread):
        started = move(device, x=1.0)
    device._active_move_stop.set()
    worker = device._relative_worker
    with patch("device._acp_notify") as notify:
        worker.target(*worker.args)
    assert device.can.targets == []
    (action_id, status, result), kwargs = notify.call_args
    assert (action_id, status, kwargs) == (started["action_id"], "cancelled",
                                           {"tool": "loco_relative_move"})
    assert not device._relative_faulted and device._active_move_id is None


def test_stop_move_cancels_and_no_velocity_follows():
    device = make_device()
    with patch("device._acp_notify") as notify:
        move(device, x=2.0)
        deadline = time.monotonic() + 3
        while not device.can.targets and time.monotonic() < deadline:
            time.sleep(0.01)
        assert device.can.targets
        stopped = device.dispatch("stop_move", {"_tool_name": "loco_relative_move"})
        sent_at_stop = len(device.can.targets)
        assert stopped["state"] == "stopping"
        _, status, result = run_to_end(device, notify)
    assert len(device.can.targets) == sent_at_stop
    assert status == "cancelled"
    assert result["stop_confirmed_by_feedback"] is True
    assert "safety_reason" not in result
    assert not device._relative_faulted


@pytest.mark.parametrize("exit_path", ["goal", "abort", "cancel"])
@pytest.mark.parametrize("failure", ["stale", "unsent", "exception"])
def test_relative_worker_latches_an_unconfirmed_zero(monkeypatch, exit_path, failure):
    device = make_device()
    can = device.can
    stop = can.stop_motion
    set_target = can.set_target
    attempts = []

    def plant_target(*args, **kwargs):
        set_target(*args, **kwargs)
        if exit_path == "cancel":
            device._active_move_stop.set()

    def stop_after_handoff():
        receipt = stop()
        if not can.targets:  # Initial handoff succeeded.
            return receipt
        attempts.append(len(can.targets))
        if failure == "exception":
            raise OSError("private bus detail")
        receipt.update(zero_command_required=True, zero_command_sent=False)
        if failure == "stale":
            receipt["zero_skipped"] = "feedback stale"
        return receipt

    monkeypatch.setattr(can, "stop_motion", stop_after_handoff)
    monkeypatch.setattr(can, "set_target", plant_target)
    if exit_path == "abort":
        can.inject_cancel_after = (1, "chassis left CAN control mode")
    with patch("device._acp_notify") as notify:
        started = move(device, x=.06)
        action_id, status, result = run_to_end(device, notify)
    assert action_id == started["action_id"] and result["commanded"]
    assert status == result["state"] == "error", result
    assert result["stop_failed"] and device.servo.stop_failed
    assert result["stop_error"] == device.servo.last_error == (
        "StopSkipped: feedback stale" if failure == "stale" else "StopFailed")
    assert result["safety_reason"] == ("control_mode_lost" if exit_path == "abort" else "stop_failed")
    assert "private bus detail" not in json.dumps(result)
    # Fresh simulated odometry still proves standstill independently of TX.
    assert result["stop_confirmed_by_feedback"] is True
    assert attempts == [len(can.targets)] and device._active_move_id is None
    info = device.dispatch("info", {"_tool_name": "loco_relative_move"})
    assert info["last_result"] == result and info["faulted"]
    assert device.servo.dispatch("info", {})["stop_failed"]
    with pytest.raises(RuntimeError, match="stop unconfirmed"):
        device.servo.dispatch("start", {"input_topic": "/nav/cmd"})
    assert "stop unconfirmed" in device.dispatch("move", {
        "_tool_name": "base_drive", "vx": .1, "duration_s": 1})["error"]
    assert "error" in move(device, x=.06)
    assert attempts == [len(can.targets)] and can.mode_requests == 1


def test_can_watchdog_cancellation_is_error_latched_and_cleared_by_stop_move():
    can = SimCAN()
    can.inject_cancel_after = (3, "chassis left CAN control mode")
    device = make_device(can)
    with patch("device._acp_notify") as notify:
        move(device, x=1.0)
        _, status, result = run_to_end(device, notify)
    assert status == "error"
    assert result["safety_reason"] == "control_mode_lost"
    assert device._relative_faulted
    assert "faulted" in move(device, x=1.0)["error"]

    cleared = device.dispatch("stop_move", {"_tool_name": "loco_relative_move"})
    assert cleared["state"] == "idle"
    assert cleared["stop_confirmed_by_feedback"] is True
    assert not device._relative_faulted


def test_terminal_acp_waits_for_mcp_response():
    device = make_device(SimCAN(odometry=False))
    with patch("device._acp_notify") as notify:
        started = move(device, x=1.0)
        worker = device._relative_worker
        worker.join(0.6)  # baseline times out and the worker reaches the gate
        assert worker.is_alive(), "ACP terminal overtook the MCP response"
        assert notify.call_count == 0
        device.response_sent(started["action_id"])
        worker.join(2.0)
        assert not worker.is_alive()
    notify.assert_called_once()
    (action_id, status, result), kwargs = notify.call_args
    assert action_id == started["action_id"]
    assert kwargs == {"tool": "loco_relative_move"}
    assert status == "error" and result["safety_reason"] == "feedback_missing"
    assert device._response_events == {}


def test_response_sent_for_unknown_action_is_a_noop():
    device = make_device()
    device.response_sent("bunker_relative_missing")
    assert device._response_events == {}


def test_no_response_hook_means_no_gate(monkeypatch):
    monkeypatch.setattr(device_module, "RELATIVE_RESPONSE_BARRIER_S", 30.0)
    device = make_device(SimCAN(odometry=False))
    device._response_hook_supported = False
    with patch("device._acp_notify") as notify:
        move(device, x=1.0)
        run_to_end(device, notify, timeout=3.0)  # must not wait for the gate
    notify.assert_called_once()


def test_missing_odometry_feedback_errors_without_moving():
    device = make_device(SimCAN(odometry=False))
    with patch("device._acp_notify") as notify:
        move(device, x=1.0)
        _, status, result = run_to_end(device, notify)
    assert status == "error"
    assert result["safety_reason"] == "feedback_missing"
    assert device.can.targets == []
    assert not device._relative_faulted  # never drove, nothing to latch


def test_lifecycle_stop_joins_worker_and_returns_idle():
    device = make_device()
    with patch("device._acp_notify") as notify:
        move(device, x=2.0)
        time.sleep(0.2)
        assert device.dispatch("stop", {"_tool_name": "loco_relative_move"})["state"] == "idle"
        assert not device._relative_worker.is_alive()
        assert notify.call_args[0][1] == "cancelled"
    assert device._active_move_id is None
    assert device.dispatch("start", {"_tool_name": "loco_relative_move"}) == {"state": "ready"}


def test_shipped_config_and_driver_yaml_are_consistent():
    import yaml
    from device import _relative_settings

    driver_dir = Path(__file__).resolve().parents[1]
    config = yaml.safe_load((driver_dir / "config.yaml").read_text(encoding="utf-8"))
    block = config["loco_relative_move"]
    assert block["wheel_track_m"] == TRACK
    assert block["geometry_source"] == "manual_nominal"
    assert block["calibrated"] is False
    device = make_device(**block)
    with patch("device.threading.Thread", DeferredThread):
        assert move(device, x=0.3)["state"] == "moving"
    assert block["speed_m_s"] == 0.3 and block["yaw_speed_deg_s"] == 25
    assert block["position_tolerance_m"] == 0.02
    assert block["angle_tolerance_deg"] == 5
    assert _relative_settings(config)["wheel_track_m"] == TRACK

    metadata = yaml.safe_load((driver_dir / "driver.yaml").read_text(encoding="utf-8"))
    cards = {card["name"]: card["type"] for card in metadata["cards"]}
    tools = {card["name"]: card["type"] for card in make_device().get_tools()}
    assert cards == tools


@pytest.mark.parametrize("block", [
    {"wheel_track_m": 0.575, "wheel_trak_m": 0.6},          # typo
    {"wheel_track_m": 0.575, "safety": {"feedback_timeot_s": 1}},
    {"wheel_track_m": 0.575, "speed_m_s": 1.5},               # above max_linear_m_s
    {"wheel_track_m": 0.575, "min_yaw_speed_deg_s": 30},      # above yaw_speed
    {"wheel_track_m": 0.575, "max_corrections": -1},
])
def test_invalid_config_is_rejected_before_can(block):
    device = make_device()
    device.config["loco_relative_move"] = block
    with pytest.raises(ValueError):
        move(device, x=1.0)
    assert device.can.mode_requests == 0


def test_stop_during_mode_negotiation_cancels_the_move():
    """request_control_mode can take ~2 s; a stop arriving then must win."""
    device = make_device()
    negotiate = device.can.request_control_mode

    def slow_negotiation(mode=1):
        # A second move during negotiation is refused: the slot is reserved.
        assert "busy" in move(device, x=1.0)["error"]
        device.dispatch("stop_move", {"_tool_name": "loco_relative_move"})
        return negotiate(mode)

    device.can.request_control_mode = slow_negotiation
    with patch("device._acp_notify") as notify:
        result = move(device, x=1.0)
    assert result["state"] == "cancelled"
    assert device.can.targets == []
    assert device._active_move_id is None and device._relative_worker is None
    notify.assert_not_called()
    # The slot is free again afterwards.
    device.can.request_control_mode = negotiate
    with patch("device.threading.Thread", DeferredThread):
        assert move(device, x=1.0)["state"] == "moving"


def test_base_drive_stop_during_mode_negotiation_cancels_the_move():
    device = make_device()
    negotiate = device.can.request_control_mode

    def slow_negotiation(mode=1):
        device.dispatch("stop", {"_tool_name": "base_drive"})
        return negotiate(mode)

    device.can.request_control_mode = slow_negotiation
    result = device.dispatch("move", {"_tool_name": "base_drive", "vx": 0.1,
                                      "duration_s": 1})
    assert result["state"] == "cancelled"
    assert device.can.targets == []
    assert device._active_move_id is None and device._direct_until == 0.0


def test_failed_mode_negotiation_releases_the_reservation():
    device = make_device()

    def refuse(mode=1):
        raise RuntimeError("未收到 CAN 控制模式反馈；检查遥控器控制权后重试")

    device.can.request_control_mode = refuse
    with pytest.raises(RuntimeError):
        move(device, x=1.0)
    assert device._active_move_id is None and device._active_move_stop is None
    with pytest.raises(RuntimeError):
        device.dispatch("move", {"_tool_name": "base_drive", "vx": 0.1, "duration_s": 1})
    assert device._active_move_id is None


def test_acp_notify_posts_tool_name():
    bodies = []

    class Response:
        def __enter__(self):
            return self

        def __exit__(self, *exc):
            return False

    def fake_urlopen(request, timeout, context):
        bodies.append(json.loads(request.data))
        return Response()

    with patch("device.urllib.request.urlopen", fake_urlopen):
        _acp_notify("a1", "completed", {"ok": True}, tool="loco_relative_move")
        _acp_notify("a2", "completed", {})
    assert bodies[0]["tool"] == "loco_relative_move"
    assert bodies[1]["tool"] == "base_drive"
