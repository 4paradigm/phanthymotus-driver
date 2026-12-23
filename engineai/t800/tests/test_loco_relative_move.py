"""Offline tests for the EngineAI T800 loco_relative_move card."""

from __future__ import annotations

import json
import math
import sys
import tempfile
import threading
import time
import types
import unittest
from pathlib import Path
from unittest import mock

ROOT = Path(__file__).resolve().parents[1]
REPO_ROOT = ROOT.parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

import loco_relative_move as lrm  # noqa: E402
from loco_relative_move import (  # noqa: E402
    LocoRelativeMovePlugin,
    MotionSafety,
    RelativeController,
    RelativePoseFeedback,
    SafetyViolation,
    wrap_angle,
)


def _make_config(diagnostics_dir: str, **overrides) -> dict:
    plugin_cfg = {
        "enabled": True,
        "translation_speed": 0.3,
        "min_translation_speed": 0.2,
        "rotation_speed": 0.5,
        "min_rotation_speed": 0.3,
        "min_distance_m": 0.3,
        "max_distance_m": 5.0,
        "position_tolerance_m": 0.08,
        "angle_tolerance_deg": 5.0,
        "settle_seconds": 0.5,
        "stall_timeout_s": 10.0,
        "max_motion_seconds": 120.0,
        "brake_lead_m": 0.0,
        "yaw_brake_lead_deg": 0.0,
        "control_rate_hz": 50.0,
        "diagnostics_dir": diagnostics_dir,
        "safety": {
            "feedback_timeout_s": 0.5,
            "tilt_threshold_deg": 25.0,
            "tilt_stop_deg": 35.0,
            "tilt_hold_s": 0.15,
            "fall_angular_speed_rad_s": 3.0,
            "speed_factor": 1.5,
            "speed_margin_m_s": 0.15,
            "yaw_margin_rad_s": 0.25,
            "overspeed_hold_s": 0.2,
            "position_jump_slack_m": 0.15,
            "angle_jump_slack_deg": 10.0,
        },
    }
    plugin_cfg.update(overrides)
    return {
        "control": {
            "velocity_rate_hz": 100.0,
            "max_vx": 2.0,
            "max_vy": 1.0,
            "max_vyaw": 2.0,
            "fall_angular_speed_rad_s": 3.0,
        },
        "topics": {
            "body_velocity": "/motion/body_vel_cmd",
            "odometry": "/manifold/ODIN2/device0/odometry",
        },
        "plugins": {
            "loco_relative_move": plugin_cfg,
        },
    }


def _healthy_imu(
    *,
    roll: float = 0.0,
    pitch: float = 0.0,
    wx: float = 0.0,
    wy: float = 0.0,
    wz: float = 0.0,
    age_sec: float = 0.02,
    stale: bool = False,
    imu_stamp: float | None = None,
) -> dict:
    payload = {
        "rpy_rad": [roll, pitch, 0.0],
        "angular_velocity_rad_s": [wx, wy, wz],
        "age_sec": age_sec,
        "stale": stale,
    }
    if imu_stamp is not None:
        payload["imu_stamp"] = imu_stamp
    return payload


def _pose(
    x: float = 0.0,
    y: float = 0.0,
    yaw: float = 0.0,
    *,
    speed: float = 0.0,
    yaw_rate: float = 0.0,
    stamp: float = 10.0,
    frame_id: str = "odom",
    source_stamp: float | None = None,
    generation: int = 0,
) -> dict:
    return {
        "x": x,
        "y": y,
        "yaw": yaw,
        "odom_yaw": yaw,
        "raw_yaw": wrap_angle(yaw),
        "vx": speed,
        "vy": 0.0,
        "speed": speed,
        "yaw_rate": yaw_rate,
        "angular_speed": abs(yaw_rate),
        "frame_id": frame_id,
        "source_stamp": source_stamp,
        "odom_stamp": stamp,
        "odom_generation": generation,
    }


def _odom_msg(
    x: float = 0.0,
    y: float = 0.0,
    yaw: float = 0.0,
    *,
    vx: float = 0.0,
    vy: float = 0.0,
    wz: float = 0.0,
    frame_id: str = "odom",
    sec: int = 10,
    nanosec: int = 0,
):
    return types.SimpleNamespace(
        header=types.SimpleNamespace(
            frame_id=frame_id,
            stamp=types.SimpleNamespace(sec=sec, nanosec=nanosec),
        ),
        pose=types.SimpleNamespace(
            pose=types.SimpleNamespace(
                position=types.SimpleNamespace(x=x, y=y, z=0.0),
                orientation=types.SimpleNamespace(
                    x=0.0,
                    y=0.0,
                    z=math.sin(yaw / 2.0),
                    w=math.cos(yaw / 2.0),
                ),
            )
        ),
        twist=types.SimpleNamespace(
            twist=types.SimpleNamespace(
                linear=types.SimpleNamespace(x=vx, y=vy, z=0.0),
                angular=types.SimpleNamespace(x=0.0, y=0.0, z=wz),
            )
        ),
    )


class FakeState:
    def __init__(self, motion: str = "rl_basic", *, stale: bool = False):
        self.lock = threading.Lock()
        self.motion = motion
        self.motion_stale = stale
        self.imu = _healthy_imu(age_sec=0.01, stale=False)

    def set_motion(self, motion: str, *, stale: bool = False) -> None:
        with self.lock:
            self.motion = motion
            self.motion_stale = stale

    def set_imu(self, imu: dict) -> None:
        with self.lock:
            self.imu = dict(imu)

    def dispatch(self, action: str, _args: dict) -> dict:
        with self.lock:
            if action == "motion_state":
                return {
                    "current_motion_task": self.motion,
                    "stale": self.motion_stale,
                }
            if action == "imu":
                return dict(self.imu)
        return {}


class FakeBodyVelMsg:
    def __init__(self):
        self.header = types.SimpleNamespace(stamp=None, frame_id="")
        self.linear_velocity = [0.0, 0.0]
        self.yaw_velocity = 0.0


class FakePublisher:
    def __init__(self, on_publish=None):
        self.messages = []
        self._lock = threading.Lock()
        self._on_publish = on_publish
        self.fail = False

    def publish(self, msg) -> None:
        if self.fail:
            raise RuntimeError("publish boom")
        with self._lock:
            self.messages.append((msg.linear_velocity[0], msg.linear_velocity[1], msg.yaw_velocity))
        if self._on_publish is not None:
            self._on_publish(msg)

    def last(self) -> tuple[float, float, float]:
        with self._lock:
            return self.messages[-1]


class FakeClock:
    def __init__(self, start: float = 100.0):
        self._now = start
        self._lock = threading.Lock()

    def __call__(self) -> float:
        with self._lock:
            return self._now

    def advance(self, dt: float) -> float:
        with self._lock:
            self._now += dt
            return self._now


class SchemaAndValidationTests(unittest.TestCase):
    def test_tool_schema_contract(self):
        with tempfile.TemporaryDirectory() as tmp:
            plugin = LocoRelativeMovePlugin(_make_config(tmp), "robot", None, FakeState())
            tool = plugin.get_tool()
        self.assertEqual("loco_relative_move", tool["name"])
        self.assertEqual("actuator", tool["type"])
        self.assertFalse(tool["multiInstance"])
        schema = tool["inputSchema"]
        self.assertEqual("base", schema["x-resource"])
        self.assertEqual({"action": "stop_move"}, schema["x-hooks"]["on_interrupt_motion"])
        self.assertEqual(["move"], schema["x-completion"]["actions"])
        props = schema["properties"]
        enum = set(props["action"]["enum"])
        for action_name, detail in schema["x-action-params"].items():
            self.assertIn(action_name, enum)
            for param in detail["params"]:
                self.assertIn(param, props)

    def test_config_validation_rejects_invalid_speeds_and_safety(self):
        with tempfile.TemporaryDirectory() as tmp:
            for overrides in (
                {"translation_speed": 1.5},  # exceeds control.max_vy=1.0
                {"min_translation_speed": 0.4, "translation_speed": 0.3},
                {"rotation_speed": 2.5},  # exceeds control.max_vyaw=2.0
                {"min_rotation_speed": 0.6, "rotation_speed": 0.5},
                {"min_distance_m": 2.0, "max_distance_m": 1.0},
                {"brake_lead_m": -0.1},
                {"safety": {"unknown_key": 1.0}},
                {"safety": {"tilt_threshold_deg": 40.0, "tilt_stop_deg": 35.0}},
                {"safety": {"feedback_timeout_s": True}},
            ):
                with self.subTest(overrides=overrides):
                    with self.assertRaises(ValueError):
                        LocoRelativeMovePlugin(
                            _make_config(tmp, **overrides), "robot", None, FakeState()
                        )

    def test_plan_rejects_invalid_inputs_and_accepts_noop(self):
        with tempfile.TemporaryDirectory() as tmp:
            plugin = LocoRelativeMovePlugin(_make_config(tmp), "robot", None, FakeState())
            self.assertEqual(
                {"ret": 0, "state": "idle", "noop": True},
                plugin.dispatch("move", {"x_m": 0, "y_m": 0, "yaw_deg": 0}),
            )
            for bad in (
                {"x_m": True},
                {"y_m": float("nan")},
                {"yaw_deg": float("inf")},
                {"x_m": "1.0"},
                {"x_m": 0.1},  # below min_distance_m
                {"x_m": 6.0},  # above max_distance_m
                {"yaw_deg": 2.0},  # below MIN_ANGLE_DEG
                {"yaw_deg": 200.0},  # above MAX_ANGLE_DEG
            ):
                with self.subTest(bad=bad):
                    res = plugin.dispatch("move", bad)
                    self.assertEqual("INVALID_ARGUMENT", res["code"])
            planned = plugin.plan({"x_m": 0.5, "y_m": -0.4, "yaw_deg": -90})
            self.assertAlmostEqual(-math.pi / 2, planned["yaw_rad"])


class FeedbackTests(unittest.TestCase):
    def test_unwraps_heading_across_pi_and_tracks_generation_on_frame_reset(self):
        clock = FakeClock(10.0)
        fb = RelativePoseFeedback(clock=clock, timeout=0.5)
        with self.assertRaises(SafetyViolation) as ctx:
            fb.snapshot()
        self.assertEqual("feedback_missing", ctx.exception.reason)

        self.assertTrue(fb.update_odometry(_odom_msg(0.0, 0.0, math.radians(170.0), sec=1)))
        clock.advance(0.1)
        self.assertTrue(fb.update_odometry(_odom_msg(0.1, 0.0, math.radians(-170.0), sec=1, nanosec=100_000_000)))
        snap = fb.snapshot()
        self.assertAlmostEqual(math.radians(190.0), snap["yaw"], places=6)
        gen = snap["odom_generation"]

        # Duplicate source timestamp is ignored without refreshing odom_stamp.
        old_stamp = snap["odom_stamp"]
        clock.advance(0.1)
        self.assertFalse(fb.update_odometry(_odom_msg(0.2, 0.0, math.radians(-170.0), sec=1, nanosec=100_000_000)))
        self.assertEqual(old_stamp, fb.snapshot()["odom_stamp"])

        # Backwards source timestamp resets and increments generation.
        clock.advance(0.05)
        self.assertFalse(fb.update_odometry(_odom_msg(0.2, 0.0, 0.0, sec=1, nanosec=50_000_000)))
        with self.assertRaises(SafetyViolation) as ctx:
            fb.snapshot()
        self.assertEqual("feedback_missing", ctx.exception.reason)

        # New sample after reset carries higher generation.
        self.assertTrue(fb.update_odometry(_odom_msg(0.0, 0.0, 0.0, sec=2, frame_id="odom")))
        self.assertGreater(fb.snapshot()["odom_generation"], gen)

        # Frame change increments generation again.
        gen2 = fb.snapshot()["odom_generation"]
        clock.advance(0.05)
        self.assertTrue(fb.update_odometry(_odom_msg(0.0, 0.0, 0.0, sec=2, nanosec=50_000_000, frame_id="map")))
        self.assertGreater(fb.snapshot()["odom_generation"], gen2)

    def test_stale_and_non_finite_samples(self):
        clock = FakeClock(10.0)
        fb = RelativePoseFeedback(clock=clock, timeout=0.5)
        fb.update_odometry(_odom_msg(0.0, 0.0, 0.0, sec=1))
        clock.advance(0.6)
        with self.assertRaises(SafetyViolation) as ctx:
            fb.snapshot()
        self.assertEqual("feedback_stale", ctx.exception.reason)

        self.assertFalse(fb.update_odometry(_odom_msg(float("nan"), 0.0, 0.0, sec=2)))
        with self.assertRaises(SafetyViolation) as ctx:
            fb.snapshot()
        self.assertEqual("feedback_missing", ctx.exception.reason)


class MotionSafetyTests(unittest.TestCase):
    def _expect_reason(self, expected: str, fn):
        with self.assertRaises(SafetyViolation) as ctx:
            fn()
        self.assertEqual(expected, ctx.exception.reason)

    def test_stale_invalid_imu_and_pose_checks(self):
        safety = MotionSafety(0.3, 0.5)
        self._expect_reason("feedback_invalid", lambda: safety.check(None, _healthy_imu(), 10.0))

        safety = MotionSafety(0.3, 0.5)
        self._expect_reason("feedback_stale", lambda: safety.check(_pose(stamp=9.0), _healthy_imu(), 10.0))

        safety = MotionSafety(0.3, 0.5)
        self._expect_reason(
            "imu_stale",
            lambda: safety.check(_pose(stamp=10.0), _healthy_imu(stale=True), 10.0),
        )

        safety = MotionSafety(0.3, 0.5)
        self._expect_reason(
            "imu_invalid",
            lambda: safety.check(_pose(stamp=10.0), _healthy_imu(roll=float("nan")), 10.0),
        )

    def test_tilt_fall_risk_jumps_reset_and_overspeed(self):
        # Severe tilt
        safety = MotionSafety(0.3, 0.5)
        self._expect_reason(
            "tilt",
            lambda: safety.check(_pose(stamp=10.0), _healthy_imu(roll=math.radians(36.0)), 10.0),
        )
        # Violation is latched.
        self._expect_reason(
            "tilt",
            lambda: safety.check(_pose(stamp=10.1), _healthy_imu(), 10.1),
        )

        # Sustained moderate tilt
        safety = MotionSafety(0.3, 0.5)
        safety.check(_pose(stamp=10.0), _healthy_imu(pitch=math.radians(26.0), imu_stamp=10.0), 10.0)
        self._expect_reason(
            "tilt",
            lambda: safety.check(_pose(stamp=10.2), _healthy_imu(pitch=math.radians(26.0), imu_stamp=10.2), 10.2),
        )

        # Fall angular speed
        safety = MotionSafety(0.3, 0.5)
        self._expect_reason(
            "fall_risk",
            lambda: safety.check(_pose(stamp=10.0), _healthy_imu(wx=2.0, wy=2.0, wz=1.5), 10.0),
        )

        # Odometry reset (generation or frame_id)
        safety = MotionSafety(0.3, 0.5)
        safety.check(_pose(stamp=10.0, generation=0), _healthy_imu(imu_stamp=10.0), 10.0)
        self._expect_reason(
            "odom_reset",
            lambda: safety.check(_pose(stamp=10.1, generation=1), _healthy_imu(imu_stamp=10.1), 10.1),
        )
        safety = MotionSafety(0.3, 0.5)
        safety.check(_pose(stamp=10.0, frame_id="odom"), _healthy_imu(imu_stamp=10.0), 10.0)
        self._expect_reason(
            "odom_reset",
            lambda: safety.check(_pose(stamp=10.1, frame_id="map"), _healthy_imu(imu_stamp=10.1), 10.1),
        )

        # Position jump & heading jump
        safety = MotionSafety(0.3, 0.5)
        safety.check(_pose(x=0.0, stamp=10.0), _healthy_imu(imu_stamp=10.0), 10.0)
        self._expect_reason(
            "position_jump",
            lambda: safety.check(_pose(x=0.8, stamp=10.1), _healthy_imu(imu_stamp=10.1), 10.1),
        )
        safety = MotionSafety(0.3, 0.5)
        safety.check(_pose(yaw=0.0, stamp=10.0), _healthy_imu(imu_stamp=10.0), 10.0)
        with self.assertRaises(SafetyViolation) as ctx:
            safety.check(_pose(yaw=0.9, stamp=10.1), _healthy_imu(imu_stamp=10.1), 10.1)
        self.assertEqual("attitude_jump", ctx.exception.reason)
        self.assertIn("odom_heading_jump", ctx.exception.details)

        # Sustained linear and angular overspeed
        safety = MotionSafety(0.3, 0.5)
        safety.check(_pose(stamp=10.0, speed=1.2), _healthy_imu(imu_stamp=10.0), 10.0)
        self._expect_reason(
            "linear_overspeed",
            lambda: safety.check(_pose(stamp=10.25, speed=1.2), _healthy_imu(imu_stamp=10.25), 10.25),
        )
        safety = MotionSafety(0.3, 0.5)
        safety.check(_pose(stamp=10.0, yaw_rate=1.5), _healthy_imu(imu_stamp=10.0), 10.0)
        self._expect_reason(
            "angular_overspeed",
            lambda: safety.check(_pose(stamp=10.25, yaw_rate=1.5), _healthy_imu(imu_stamp=10.25), 10.25),
        )


class RelativeControllerTests(unittest.TestCase):
    def test_translate_never_commands_yaw_and_respects_speed_bounds(self):
        ctrl = RelativeController(
            _pose(0.0, 0.0, 0.0, stamp=0.0),
            {"x_m": 1.0, "y_m": 1.0, "yaw_rad": math.radians(90)},
            speed=0.3,
            yaw_speed=0.5,
            now=0.0,
            min_speed=0.2,
            min_yaw_speed=0.3,
        )
        vel, done = ctrl.step(_pose(0.0, 0.0, 0.0, stamp=0.0), 0.0)
        self.assertFalse(done)
        self.assertEqual(0.0, vel[2])
        self.assertGreaterEqual(abs(vel[0]), 0.2)
        self.assertGreaterEqual(abs(vel[1]), 0.2)
        self.assertLessEqual(math.hypot(vel[0], vel[1]), 0.3 + 1e-9)

    def test_twist_zero_with_moving_pose_does_not_settle(self):
        ctrl = RelativeController(
            _pose(0.0, 0.0, 0.0, stamp=0.0),
            {"x_m": 0.5, "y_m": 0.0, "yaw_rad": 0.0},
            speed=0.3,
            yaw_speed=0.5,
            now=0.0,
            settle_seconds=0.5,
        )
        # Inside tolerance with twist=0, but pose drifts > 5mm each tick.
        for i in range(10):
            t = i * 0.2
            vel, done = ctrl.step(_pose(0.45 + 0.01 * i, 0.0, 0.0, speed=0.0, stamp=t), t)
            self.assertEqual((0.0, 0.0, 0.0), vel)
            self.assertFalse(done)
        # Now hold pose completely quiet for >= 0.5s.
        for t in (2.0, 2.3, 2.55):
            vel, done = ctrl.step(_pose(0.50, 0.0, 0.0, speed=0.0, stamp=t), t)
        self.assertTrue(done)
        self.assertEqual((0.0, 0.0, 0.0), vel)

    def test_translate_settle_rotate_and_drift_correction(self):
        ctrl = RelativeController(
            _pose(0.0, 0.0, 0.0, stamp=0.0),
            {"x_m": 0.5, "y_m": 0.0, "yaw_rad": math.radians(90)},
            speed=0.3,
            yaw_speed=0.5,
            now=0.0,
            settle_seconds=0.5,
            max_correction_cycles=2,
        )
        # Arrive at position and settle -> enter rotate phase.
        ctrl.step(_pose(0.5, 0.0, 0.0, stamp=1.0), 1.0)
        vel, done = ctrl.step(_pose(0.5, 0.0, 0.0, stamp=1.6), 1.6)
        self.assertEqual("rotate", ctrl.phase)
        self.assertFalse(done)
        self.assertEqual((0.0, 0.0, 0.0), vel)

        # Rotate emits only yaw_rate.
        vel, done = ctrl.step(_pose(0.5, 0.0, 0.0, stamp=1.7), 1.7)
        self.assertEqual(0.0, vel[0])
        self.assertEqual(0.0, vel[1])
        self.assertGreater(vel[2], 0.0)
        self.assertFalse(done)

        # Finish turn with 0.2m drift -> triggers translation correction.
        ctrl.step(_pose(0.3, 0.0, math.radians(90), stamp=2.0), 2.0)
        vel, done = ctrl.step(_pose(0.3, 0.0, math.radians(90), stamp=2.6), 2.6)
        self.assertEqual("translate", ctrl.phase)
        self.assertEqual(1, ctrl.correction_cycles)
        self.assertFalse(done)

        # Reach target again and settle -> complete.
        ctrl.step(_pose(0.5, 0.0, math.radians(90), stamp=3.0), 3.0)
        vel, done = ctrl.step(_pose(0.5, 0.0, math.radians(90), stamp=3.6), 3.6)
        self.assertTrue(done)
        self.assertEqual((0.0, 0.0, 0.0), vel)

    def test_correction_cycle_limit_raises(self):
        ctrl = RelativeController(
            _pose(0.0, 0.0, 0.0, stamp=0.0),
            {"x_m": 0.0, "y_m": 0.0, "yaw_rad": math.radians(90)},
            speed=0.3,
            yaw_speed=0.5,
            now=0.0,
            settle_seconds=0.5,
            max_correction_cycles=0,
        )
        ctrl.step(_pose(0.2, 0.0, math.radians(90), stamp=1.0), 1.0)
        with self.assertRaisesRegex(RuntimeError, "correction limit"):
            ctrl.step(_pose(0.2, 0.0, math.radians(90), stamp=1.6), 1.6)

    def test_half_turn_preserves_requested_direction(self):
        ctrl = RelativeController(
            _pose(0.0, 0.0, 0.0, stamp=0.0),
            {"x_m": 0.0, "y_m": 0.0, "yaw_rad": -math.pi},
            speed=0.3,
            yaw_speed=0.5,
            now=0.0,
        )
        vel, done = ctrl.step(_pose(0.0, 0.0, -0.02, stamp=0.1), 0.1)
        self.assertFalse(done)
        self.assertLess(vel[2], 0.0)

    def test_brake_lead_stops_early_and_releases_for_trim(self):
        ctrl = RelativeController(
            _pose(0.0, 0.0, 0.0, stamp=0.0),
            {"x_m": 0.5, "y_m": 0.0, "yaw_rad": 0.0},
            speed=0.3,
            yaw_speed=0.5,
            now=0.0,
            brake_lead_m=0.1,
            settle_seconds=0.5,
        )
        # distance = 0.15 <= 0.08 + 0.10 -> pre-braking emits zero.
        vel, done = ctrl.step(_pose(0.35, 0.0, 0.0, stamp=0.5), 0.5)
        self.assertEqual((0.0, 0.0, 0.0), vel)
        self.assertFalse(done)
        # After settling short of tolerance, releases to trim forward.
        vel, done = ctrl.step(_pose(0.35, 0.0, 0.0, stamp=1.1), 1.1)
        self.assertGreater(vel[0], 0.0)
        self.assertFalse(done)

    def test_stall_timeout_raises(self):
        ctrl = RelativeController(
            _pose(0.0, 0.0, 0.0, stamp=0.0),
            {"x_m": 1.0, "y_m": 0.0, "yaw_rad": 0.0},
            speed=0.3,
            yaw_speed=0.5,
            now=0.0,
            stall_timeout_s=2.0,
        )
        ctrl.step(_pose(0.0, 0.0, 0.0, stamp=0.0), 0.0)
        with self.assertRaisesRegex(RuntimeError, "No progress"):
            ctrl.step(_pose(0.0, 0.0, 0.0, stamp=2.5), 2.5)


class PluginEndToEndTests(unittest.TestCase):
    def _build_plugin(self, tmpdir: str, state: FakeState, **overrides):
        events = []
        done = threading.Event()

        def notify(action_id, status, result, tool):
            events.append((action_id, status, result, tool))
            done.set()

        plugin = LocoRelativeMovePlugin(
            _make_config(tmpdir, **overrides),
            "robot",
            None,
            state,
            acp_notify=notify,
        )
        plugin._message_type = FakeBodyVelMsg
        pub = FakePublisher()
        plugin._publisher = pub
        return plugin, pub, events, done

    def test_end_to_end_move_and_turn_completes_with_bounded_acp_payload(self):
        with tempfile.TemporaryDirectory() as tmp:
            state = FakeState("rl_basic")
            plugin, pub, events, done = self._build_plugin(tmp, state, settle_seconds=0.15)
            self.addCleanup(plugin.stop)

            x = y = yaw = 0.0
            lock = threading.Lock()
            running = threading.Event()
            running.set()

            def sim():
                nonlocal x, y, yaw
                dt = 0.02
                while running.is_set():
                    vx, vy, wz = pub.last() if pub.messages else (0.0, 0.0, 0.0)
                    with lock:
                        x += (vx * math.cos(yaw) - vy * math.sin(yaw)) * dt
                        y += (vx * math.sin(yaw) + vy * math.cos(yaw)) * dt
                        yaw += wz * dt
                    plugin._feedback.update_sample(x, y, wrap_angle(yaw), vx, vy, wz, frame_id="odom")
                    time.sleep(dt)

            sim_thread = threading.Thread(target=sim, daemon=True)
            sim_thread.start()
            self.addCleanup(lambda: (running.clear(), sim_thread.join(timeout=1.0)))
            time.sleep(0.05)

            started = plugin.dispatch("move", {"x_m": 0.4, "y_m": 0.0, "yaw_deg": 45.0})
            self.assertEqual("moving", started["state"])
            self.assertTrue(done.wait(timeout=10.0), f"events={events}")
            action_id, status, summary, tool = events[0]
            self.assertEqual(started["action_id"], action_id)
            self.assertEqual("completed", status)
            self.assertEqual("loco_relative_move", tool)
            self.assertTrue(summary["stop_confirmed_by_feedback"])
            self.assertLess(len(json.dumps(summary, ensure_ascii=True)), 600)
            diag_file = Path(summary["diagnostics_file"])
            self.assertTrue(diag_file.is_file())
            self.assertEqual((0.0, 0.0, 0.0), pub.last())
            # No tick should command translation and rotation simultaneously.
            for vx, vy, wz in pub.messages:
                self.assertFalse((vx != 0.0 or vy != 0.0) and wz != 0.0)

    def test_admission_rejection_and_runtime_mode_exit(self):
        with tempfile.TemporaryDirectory() as tmp:
            state = FakeState("pd_stand")
            plugin, pub, events, done = self._build_plugin(tmp, state, settle_seconds=0.1)
            self.addCleanup(plugin.stop)
            plugin._feedback.update_sample(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, frame_id="odom")
            rejected = plugin.dispatch("move", {"x_m": 0.5})
            self.assertEqual("locomotion_not_ready", rejected["safety_reason"])

            state.set_motion("rl_basic", stale=True)
            rejected_stale = plugin.dispatch("move", {"x_m": 0.5})
            self.assertEqual("locomotion_not_ready", rejected_stale["safety_reason"])

            # Now start validly, then exit walking mode mid-run.
            state.set_motion("rl_basic", stale=False)
            running = threading.Event()
            running.set()

            def feed():
                while running.is_set():
                    plugin._feedback.update_sample(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, frame_id="odom")
                    time.sleep(0.02)

            feed_thread = threading.Thread(target=feed, daemon=True)
            feed_thread.start()
            self.addCleanup(lambda: (running.clear(), feed_thread.join(timeout=1.0)))
            time.sleep(0.04)

            started = plugin.dispatch("move", {"x_m": 0.6})
            self.assertEqual("moving", started["state"])
            time.sleep(0.06)
            state.set_motion("pd_stand", stale=False)
            self.assertTrue(done.wait(timeout=5.0))
            self.assertEqual("error", events[0][1])
            self.assertEqual("locomotion_not_ready", events[0][2]["safety_reason"])
            self.assertEqual((0.0, 0.0, 0.0), pub.last())

    def test_stop_move_cancels_and_fault_recovery_works(self):
        with tempfile.TemporaryDirectory() as tmp:
            state = FakeState("rl_basic")
            plugin, pub, events, done = self._build_plugin(tmp, state, settle_seconds=0.1)
            self.addCleanup(plugin.stop)

            running = threading.Event()
            running.set()

            def feed():
                while running.is_set():
                    plugin._feedback.update_sample(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, frame_id="odom")
                    time.sleep(0.02)

            feed_thread = threading.Thread(target=feed, daemon=True)
            feed_thread.start()
            self.addCleanup(lambda: (running.clear(), feed_thread.join(timeout=1.0)))
            time.sleep(0.04)

            started = plugin.dispatch("move", {"x_m": 1.0})
            self.assertEqual("moving", started["state"])
            time.sleep(0.06)
            stopped = plugin.dispatch("stop_move", {})
            self.assertEqual("idle", stopped["state"])
            self.assertTrue(stopped["stop_confirmed_by_feedback"])
            self.assertTrue(done.wait(timeout=3.0))
            self.assertEqual("cancelled", events[0][1])

            # Simulate unconfirmed stop fault -> blocks new move until cleared.
            running.clear()
            feed_thread.join(timeout=1.0)
            plugin._faulted = True
            self.assertTrue(plugin.motion_active())
            blocked = plugin.dispatch("move", {"x_m": 0.5})
            self.assertIn("retry stop_move", blocked["error"])

            # Without fresh feedback, stop_move stays faulted.
            failed = plugin.dispatch("stop_move", {})
            self.assertEqual("stop_failed", failed["state"])
            self.assertTrue(plugin.motion_active())

            # Restore fresh stationary feedback -> stop_move clears fault.
            running.set()
            feed_thread2 = threading.Thread(target=feed, daemon=True)
            feed_thread2.start()
            self.addCleanup(lambda: (running.clear(), feed_thread2.join(timeout=1.0)))
            time.sleep(0.04)
            recovered = plugin.dispatch("stop_move", {})
            self.assertEqual("idle", recovered["state"])
            self.assertFalse(plugin.motion_active())

    def test_idle_halt_without_odometry_does_not_latch_fault(self):
        with tempfile.TemporaryDirectory() as tmp:
            plugin, pub, _events, _done = self._build_plugin(tmp, FakeState("rl_basic"))
            result = plugin.halt()
            self.assertEqual("stopped", result["state"])
            self.assertFalse(result["was_active"])
            self.assertFalse(plugin.motion_active())
            self.assertEqual((0.0, 0.0, 0.0), pub.last())

            # Publish failure still fails closed.
            pub.fail = True
            failed = plugin.halt()
            self.assertEqual("stop_failed", failed["state"])
            self.assertTrue(plugin.motion_active())

    def test_bundle_interrupt_group_and_safety_soft_stop_integration(self):
        fake_rclpy = types.ModuleType("rclpy")
        fake_node_mod = types.ModuleType("rclpy.node")
        fake_qos_mod = types.ModuleType("rclpy.qos")
        fake_exec_mod = types.ModuleType("rclpy.executors")
        fake_ctx_mod = types.ModuleType("rclpy.context")
        fake_std = types.ModuleType("std_msgs")
        fake_std_msg = types.ModuleType("std_msgs.msg")
        fake_if = types.ModuleType("interface_protocol")
        fake_if_msg = types.ModuleType("interface_protocol.msg")

        class _Node:
            def __init__(self, name, context=None):
                self.name = name

            def create_publisher(self, *_args, **_kwargs):
                return FakePublisher()

            def create_subscription(self, *_args, **_kwargs):
                return None

            def create_timer(self, *_args, **_kwargs):
                return None

            def get_clock(self):
                return types.SimpleNamespace(now=lambda: types.SimpleNamespace(to_msg=lambda: None))

        class _DummyQoS:
            def __init__(self, **_kwargs):
                pass

        fake_node_mod.Node = _Node
        fake_qos_mod.DurabilityPolicy = types.SimpleNamespace(VOLATILE=0)
        fake_qos_mod.HistoryPolicy = types.SimpleNamespace(KEEP_LAST=0)
        fake_qos_mod.QoSProfile = _DummyQoS
        fake_qos_mod.ReliabilityPolicy = types.SimpleNamespace(BEST_EFFORT=0, RELIABLE=1)
        fake_exec_mod.MultiThreadedExecutor = object
        fake_ctx_mod.Context = object
        fake_std_msg.String = object
        fake_std_msg.UInt8MultiArray = object
        fake_if_msg.BodyVelCmd = FakeBodyVelMsg
        fake_if_msg.JointCommand = object
        fake_if_msg.JointOverrideCommand = object
        fake_if_msg.MotionStateRequest = object

        modules = {
            "rclpy": fake_rclpy,
            "rclpy.node": fake_node_mod,
            "rclpy.qos": fake_qos_mod,
            "rclpy.executors": fake_exec_mod,
            "rclpy.context": fake_ctx_mod,
            "std_msgs": fake_std,
            "std_msgs.msg": fake_std_msg,
            "interface_protocol": fake_if,
            "interface_protocol.msg": fake_if_msg,
        }
        with mock.patch.dict(sys.modules, modules):
            import importlib.util

            dev_spec = importlib.util.spec_from_file_location(
                "t800_device_lrm_test", ROOT / "device.py"
            )
            device = importlib.util.module_from_spec(dev_spec)
            dev_spec.loader.exec_module(device)
            main_spec = importlib.util.spec_from_file_location(
                "t800_main_lrm_test", ROOT / "main.py"
            )
            main = importlib.util.module_from_spec(main_spec)
            main_spec.loader.exec_module(main)
            with mock.patch.dict(sys.modules, {"device": device, "main": main}):
                with tempfile.TemporaryDirectory() as tmp:
                    cfg = _make_config(tmp)
                    cfg["topics"].update({
                        "joint_command": "/hardware/joint_command",
                        "joint_override": "/motion/joint_override_command",
                        "motion_request": "/motion/set_motion_state",
                    })
                    cfg["plugins"]["state"] = {"enabled": True}
                    cfg["plugins"]["locomotion"] = {"enabled": True}
                    cfg["plugins"]["safety"] = {"enabled": True}
                    cfg["ros"] = {"source_timeout_sec": 1.0}
                    ros2 = types.SimpleNamespace(
                        ctx_robot=object(),
                        ctx_core=object(),
                        executor_robot=types.SimpleNamespace(add_node=lambda _n: None),
                        executor_core=types.SimpleNamespace(add_node=lambda _n: None),
                    )
                    bundle = main.T800DeviceBundle(cfg, "robot", ros2)
                    self.assertIn("loco_relative_move", bundle._MOTION_OUTPUT_TOOLS)
                    rel = next(p for p in bundle._plugins if isinstance(p, LocoRelativeMovePlugin))
                    safety = next(p for p in bundle._plugins if isinstance(p, device.SafetyControlPlugin))
                    bundle._active_plugins = list(bundle._plugins)
                    safety.start()

                    # Mutual exclusion: active loco_relative_move blocks loco.move.
                    rel._faulted = True
                    blocked = bundle.dispatch("loco", {"action": "move", "vx": 0.2, "duration": 1.0})
                    self.assertIn("active or still settling", blocked["error"])
                    self.assertIn("loco_relative_move", blocked["blocking_outputs"])

                    # SafetyControlPlugin.soft_stop must halt loco_relative_move.
                    rel_halt = mock.Mock(return_value={"state": "stopped"})
                    rel.halt = rel_halt
                    soft = safety.dispatch("soft_stop", {})
                    rel_halt.assert_called_once()
                    self.assertIn("LocoRelativeMovePlugin", soft["stopped_streams"])


if __name__ == "__main__":
    unittest.main()
