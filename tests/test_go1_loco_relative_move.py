"""Offline unit tests for Unitree Go1 loco_relative_move, SDK UDP reconnect, and base arbitration."""
from __future__ import annotations

import json
import math
import os
import queue
import ssl
import sys
import tempfile
import threading
import time
import types
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[1]
GO1_DIR = ROOT / "unitree" / "go1"
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
if str(GO1_DIR) not in sys.path:
    sys.path.insert(0, str(GO1_DIR))

import controllers  # noqa: E402
import go1_sdk_client  # noqa: E402
import loco_relative_move as lrm  # noqa: E402
import sdk_proxy  # noqa: E402

try:
    import yaml
    import main as go1_main
except ImportError:  # pragma: no cover - optional in bare stdlib host python
    yaml = None
    go1_main = None


def make_pose(x=0.0, y=0.0, yaw=0.0, odom_yaw=None, roll=0.0, pitch=0.0,
              speed=0.0, rate=0.0, stamp=10.0, gen=0):
    if odom_yaw is None:
        odom_yaw = lrm.wrap(yaw)
    return {
        "x": x,
        "y": y,
        "vx": speed,
        "vy": 0.0,
        "speed": speed,
        "odom_yaw": odom_yaw,
        "yaw": yaw,
        "raw_yaw": odom_yaw,
        "roll": roll,
        "pitch": pitch,
        "yaw_rate": rate,
        "angular_speed": abs(rate),
        "odom_stamp": stamp,
        "recv_seq": 1,
        "odom_generation": gen,
        "mode": 1,
        "mode_name": "force_stand",
    }


def make_snapshot(*, x=0.0, y=0.0, vx=0.0, vy=0.0, yaw=0.0, roll=0.0, pitch=0.0,
                  yaw_speed=0.0, mode=1, mode_name="force_stand", fresh=True,
                  received_monotonic_s=10.0, recv_seq=1, quat=(1.0, 0.0, 0.0, 0.0)):
    return {
        "fresh": fresh,
        "control_level": "HIGHLEVEL",
        "mode": mode,
        "mode_name": mode_name,
        "position": [x, y, 0.3],
        "velocity": [vx, vy, 0.0],
        "yaw_speed": yaw_speed,
        "imu": {
            "quaternion_wxyz": list(quat) if quat is not None else None,
            "rpy_rad": [roll, pitch, yaw],
        },
        "received_monotonic_s": received_monotonic_s,
        "recv_seq": recv_seq,
        "telemetry_age_sec": 0.01,
    }


class SimulatedGo1Client:
    """In-memory Go1 HIGHLEVEL client that integrates commanded body velocity."""

    def __init__(self, *, x=0.0, y=0.0, yaw=0.0, mode=1, dt=0.05,
                 slip_x=1.0, slip_y=1.0, slip_yaw=1.0, auto_advance=True):
        self._lock = threading.Lock()
        self.x = float(x)
        self.y = float(y)
        self.yaw = float(yaw)
        self.vx = 0.0
        self.vy = 0.0
        self.yaw_speed = 0.0
        self.roll = 0.0
        self.pitch = 0.0
        self.mode = mode
        self.dt = dt
        self.slip_x = slip_x
        self.slip_y = slip_y
        self.slip_yaw = slip_yaw
        self.auto_advance = auto_advance
        self.fresh = True
        self.recv_seq = 1
        self.move_calls: list[tuple] = []
        self.stop_calls = 0
        self.posture_calls: list[tuple] = []
        self.move_reply_override = None
        self.stop_reply_override = None
        self._desired_gait = 1
        self.moved_event = threading.Event()
        self._last_stamp = time.monotonic()

    def snapshot(self):
        with self._lock:
            if not self.fresh:
                return {"fresh": False}
            if self.auto_advance:
                self.recv_seq += 1
                self._last_stamp = time.monotonic()
            return make_snapshot(
                x=self.x,
                y=self.y,
                vx=self.vx,
                vy=self.vy,
                yaw=lrm.wrap(self.yaw),
                roll=self.roll,
                pitch=self.pitch,
                yaw_speed=self.yaw_speed,
                mode=self.mode,
                mode_name=go1_sdk_client.MODE_NAMES.get(self.mode, "unknown"),
                fresh=True,
                received_monotonic_s=self._last_stamp,
                recv_seq=self.recv_seq,
            )

    def move(self, vx=0.0, vy=0.0, vyaw=0.0, gait=None):
        with self._lock:
            self.move_calls.append((vx, vy, vyaw, gait))
            self.moved_event.set()
            if self.move_reply_override is not None:
                return self.move_reply_override
            bx = vx * self.slip_x
            by = vy * self.slip_y
            w = vyaw * self.slip_yaw
            c, s = math.cos(self.yaw), math.sin(self.yaw)
            self.x += (c * bx - s * by) * self.dt
            self.y += (s * bx + c * by) * self.dt
            self.yaw += w * self.dt
            self.vx = bx
            self.vy = by
            self.yaw_speed = w
            self.mode = 2
            eff_gait = self._desired_gait if gait is None else int(gait)
            return {"vx": vx, "vy": vy, "vyaw": vyaw, "gait": eff_gait}

    def set_gait(self, gait):
        with self._lock:
            self._desired_gait = int(gait)
            return self._desired_gait

    def desired_gait(self):
        with self._lock:
            return self._desired_gait

    def stop_move(self):
        with self._lock:
            self.stop_calls += 1
            if self.stop_reply_override is not None:
                return self.stop_reply_override
            self.vx = 0.0
            self.vy = 0.0
            self.yaw_speed = 0.0
            self.mode = 1
            return {"stopped": True}

    def set_posture(self, mode, euler=(0.0, 0.0, 0.0), body_height=0.0,
                    foot_raise=0.0, speed_level=0):
        with self._lock:
            self.posture_calls.append((mode, euler, body_height, foot_raise, speed_level))
            self.mode = int(mode)
            return {"mode": int(mode)}


class TestGo1PoseTracker(unittest.TestCase):
    def test_unwraps_yaw_across_pi_and_avoids_duplicate_packet_double_unwrap(self):
        now = [10.0]
        snaps = [
            make_snapshot(yaw=3.10, received_monotonic_s=10.0, recv_seq=1),
            make_snapshot(yaw=-3.10, received_monotonic_s=10.05, recv_seq=2),
            make_snapshot(yaw=-3.10, received_monotonic_s=10.05, recv_seq=2),
        ]
        idx = [0]
        client = SimpleNamespace(snapshot=lambda: snaps[idx[0]])
        tracker = lrm.Go1PoseTracker(client, clock=lambda: now[0], timeout=0.5)

        p1, _ = tracker.read_pose()
        self.assertAlmostEqual(p1["yaw"], 3.10)
        idx[0] = 1
        now[0] = 10.06
        p2, _ = tracker.read_pose()
        self.assertGreater(p2["yaw"], math.pi)
        idx[0] = 2
        p3, _ = tracker.read_pose()
        self.assertAlmostEqual(p3["yaw"], p2["yaw"])

    def test_gap_rebaselines_generation_and_triggers_odom_reset(self):
        now = [10.0]
        snap = [make_snapshot(yaw=3.0, received_monotonic_s=10.0, recv_seq=1)]
        client = SimpleNamespace(snapshot=lambda: snap[0])
        tracker = lrm.Go1PoseTracker(client, clock=lambda: now[0], timeout=0.5)
        safety = lrm.MotionSafety(0.3, 0.5)

        first, _ = tracker.read_pose()
        safety.check(first, now[0])
        self.assertEqual(first["odom_generation"], 0)

        now[0] = 11.0
        snap[0] = make_snapshot(yaw=-2.0, received_monotonic_s=10.95, recv_seq=2)
        recovered, _ = tracker.read_pose()
        self.assertEqual(recovered["odom_generation"], 1)
        self.assertAlmostEqual(recovered["yaw"], -2.0)
        with self.assertRaises(lrm.SafetyViolation) as caught:
            safety.check(recovered, now[0])
        self.assertEqual(caught.exception.reason, "odom_reset")

    def test_rejects_missing_stale_future_backwards_and_bad_quaternion(self):
        now = [10.0]
        snap = [{"fresh": False}]
        client = SimpleNamespace(snapshot=lambda: snap[0])
        tracker = lrm.Go1PoseTracker(client, clock=lambda: now[0], timeout=0.5)

        with self.assertRaises(lrm.SafetyViolation) as c:
            tracker.read_pose()
        self.assertEqual(c.exception.reason, "feedback_missing")

        snap[0] = make_snapshot(received_monotonic_s=9.0)
        with self.assertRaises(lrm.SafetyViolation) as c:
            tracker.read_pose()
        self.assertEqual(c.exception.reason, "feedback_stale")

        snap[0] = make_snapshot(received_monotonic_s=10.5)
        with self.assertRaises(lrm.SafetyViolation) as c:
            tracker.read_pose()
        self.assertEqual(c.exception.reason, "feedback_invalid")

        snap[0] = make_snapshot(received_monotonic_s=10.0, quat=(0.0, 0.0, 0.0, 0.0))
        with self.assertRaises(lrm.SafetyViolation) as c:
            tracker.read_pose()
        self.assertEqual(c.exception.reason, "feedback_invalid")

        snap[0] = make_snapshot(received_monotonic_s=10.0, recv_seq=1)
        tracker.read_pose()
        snap[0] = make_snapshot(received_monotonic_s=9.9, recv_seq=2)
        with self.assertRaises(lrm.SafetyViolation) as c:
            tracker.read_pose()
        self.assertEqual(c.exception.reason, "feedback_invalid")

class TestMotionSafety(unittest.TestCase):
    def test_shared_controller_and_strict_safety_defaults(self):
        import common.relative_motion as common_rm

        self.assertIs(lrm.MotionSafety, common_rm.MotionSafety)
        self.assertIs(lrm.RelativeController, common_rm.RelativeController)
        self.assertIs(lrm.SafetyViolation, common_rm.SafetyViolation)
        self.assertIs(lrm.MotionTrace, common_rm.MotionTrace)
        self.assertIs(lrm.wrap, common_rm.wrap)
        self.assertEqual(common_rm.MotionSafety.DEFAULTS["speed_factor"], 1.5)
        self.assertEqual(common_rm.MotionSafety.DEFAULTS["speed_margin_m_s"], 0.1)
        self.assertEqual(common_rm.MotionSafety.DEFAULTS["yaw_margin_rad_s"], 0.2)
        self.assertEqual(common_rm.MotionSafety.DEFAULTS["position_jump_slack_m"], 0.1)
        self.assertEqual(common_rm.MotionSafety.DEFAULTS["angle_jump_slack_deg"], 10.0)

    def test_invalid_config_rejected(self):
        with self.assertRaises(ValueError):
            lrm.MotionSafety(0.3, 0.5, {"unknown_key": 1.0})
        with self.assertRaises(ValueError):
            lrm.MotionSafety(0.3, 0.5, {"tilt_threshold_deg": 30.0, "tilt_stop_deg": 20.0})
        with self.assertRaises(ValueError):
            lrm.MotionSafety(0.3, 0.5, {"feedback_timeout_s": True})

    def test_tilt_sustained_and_immediate_stop(self):
        safety = lrm.MotionSafety(0.3, 0.5)
        safety.check(make_pose(roll=math.radians(26.0), stamp=1.0), 1.0)
        with self.assertRaises(lrm.SafetyViolation) as c:
            safety.check(make_pose(roll=math.radians(26.0), stamp=1.2), 1.2)
        self.assertEqual(c.exception.reason, "tilt")

        safety2 = lrm.MotionSafety(0.3, 0.5)
        with self.assertRaises(lrm.SafetyViolation) as c:
            safety2.check(make_pose(pitch=math.radians(36.0), stamp=1.0), 1.0)
        self.assertEqual(c.exception.reason, "tilt")

    def test_position_and_heading_jump_detection(self):
        safety = lrm.MotionSafety(0.3, 0.5)
        safety.check(make_pose(x=0.0, stamp=1.0), 1.0)
        with self.assertRaises(lrm.SafetyViolation) as c:
            safety.check(make_pose(x=0.5, stamp=1.05), 1.05)
        self.assertEqual(c.exception.reason, "position_jump")

        safety2 = lrm.MotionSafety(0.3, 0.5)
        safety2.check(make_pose(yaw=0.0, stamp=1.0), 1.0)
        with self.assertRaises(lrm.SafetyViolation) as c:
            safety2.check(make_pose(yaw=1.0, stamp=1.05), 1.05)
        self.assertEqual(c.exception.reason, "attitude_jump")
        self.assertIn("odom_heading_jump", c.exception.details)


class TestRelativeController(unittest.TestCase):
    def test_tight_tolerances_and_decoupled_translate_then_rotate(self):
        initial = make_pose(stamp=0.0)
        ctrl = lrm.RelativeController(
            initial,
            {"x": 1.0, "y": 0.0, "yaw": math.pi / 2},
            0.30,
            0.50,
            0.0,
            position_tolerance=0.04,
            angle_tolerance_rad=math.radians(2.0),
        )
        cmd, done = ctrl.step(make_pose(x=0.0, stamp=0.0), 0.0)
        self.assertGreater(cmd[0], 0.0)
        self.assertEqual(cmd[2], 0.0)
        self.assertFalse(done)

        # Within 4 cm, must settle for 0.5 s before rotating.
        self.assertEqual(ctrl.step(make_pose(x=0.97, stamp=1.0), 1.0), ((0.0, 0.0, 0.0), False))
        self.assertEqual(ctrl.step(make_pose(x=0.97, stamp=1.6), 1.6), ((0.0, 0.0, 0.0), False))
        self.assertEqual(ctrl.phase, "rotate")

        cmd, done = ctrl.step(make_pose(x=0.97, yaw=0.0, stamp=1.65), 1.65)
        self.assertEqual(cmd[:2], (0.0, 0.0))
        self.assertGreater(cmd[2], 0.0)
        self.assertFalse(done)

        # 3.5 deg error still keeps rotating under 2 deg tolerance.
        cmd, done = ctrl.step(
            make_pose(x=0.97, yaw=math.pi / 2 - math.radians(3.5), stamp=2.0), 2.0
        )
        self.assertGreater(cmd[2], 0.0)
        self.assertFalse(done)

        # Within 1.5 deg -> settle -> complete.
        self.assertFalse(
            ctrl.step(make_pose(x=0.97, yaw=math.pi / 2 - math.radians(1.5), stamp=2.5), 2.5)[1]
        )
        self.assertTrue(
            ctrl.step(make_pose(x=0.97, yaw=math.pi / 2 - math.radians(1.5), stamp=3.1), 3.1)[1]
        )

    def test_lateral_disabled_raises_lateral_residual_when_off_track(self):
        ctrl = lrm.RelativeController(
            make_pose(stamp=0.0),
            {"x": 1.0, "y": 0.0, "yaw": 0.0},
            0.30,
            0.50,
            0.0,
            position_tolerance=0.04,
            allow_lateral=False,
        )
        with self.assertRaises(lrm.SafetyViolation) as caught:
            ctrl.step(make_pose(x=0.99, y=0.09, stamp=1.0), 1.0)
        self.assertEqual(caught.exception.reason, "lateral_residual")

    def test_lateral_enabled_corrects_lateral_and_diagonal_displacement(self):
        ctrl = lrm.RelativeController(
            make_pose(stamp=0.0),
            {"x": 0.5, "y": 0.5, "yaw": 0.0},
            0.30,
            0.50,
            0.0,
            min_speed=0.18,
            position_tolerance=0.04,
            allow_lateral=True,
        )
        (vx, vy, vyaw), done = ctrl.step(make_pose(stamp=0.0), 0.0)
        self.assertFalse(done)
        self.assertEqual(vyaw, 0.0)
        self.assertGreater(vx, 0.0)
        self.assertGreater(vy, 0.0)
        self.assertLessEqual(math.hypot(vx, vy), 0.30 + 1e-9)

        # Pure lateral residual correction when x is already reached.
        (vx2, vy2, vyaw2), done2 = ctrl.step(make_pose(x=0.5, y=0.42, stamp=0.5), 0.5)
        self.assertFalse(done2)
        self.assertEqual(vx2, 0.0)
        self.assertGreaterEqual(vy2, 0.18 - 1e-9)
        self.assertEqual(vyaw2, 0.0)

    def test_half_turn_wrap_preserves_requested_direction(self):
        for direction in (1.0, -1.0):
            ctrl = lrm.RelativeController(
                make_pose(yaw=3.1, stamp=0.0),
                {"x": 0.0, "y": 0.0, "yaw": direction * math.pi},
                0.30,
                0.50,
                0.0,
            )
            cmd, _ = ctrl.step(make_pose(yaw=lrm.wrap(3.1 - direction * 0.01), stamp=0.1), 0.1)
            self.assertGreater(cmd[2] * direction, 0.0)

    def test_simulated_slip_converges_for_multiple_targets(self):
        for target in (
            {"x": 0.6, "y": 0.0, "yaw": 0.0},
            {"x": 0.0, "y": 0.4, "yaw": 0.0},
            {"x": 0.5, "y": -0.4, "yaw": math.pi / 2},
            {"x": 0.0, "y": 0.0, "yaw": -math.pi},
        ):
            with self.subTest(target=target):
                initial = make_pose(x=1.5, y=-0.8, yaw=2.8, odom_yaw=0.5, stamp=0.0)
                ctrl = lrm.RelativeController(
                    initial,
                    target,
                    0.30,
                    0.50,
                    0.0,
                    position_tolerance=0.04,
                    angle_tolerance_rad=math.radians(2.0),
                    allow_lateral=True,
                )
                cur = dict(initial)
                done = False
                for step in range(2400):
                    now = step * 0.05
                    cur["odom_stamp"] = now
                    (vx, vy, w), done = ctrl.step(cur, now)
                    self.assertFalse((vx or vy) and w)
                    if done:
                        break
                    heading = 0.5 + (cur["yaw"] - initial["yaw"])
                    bx = 0.7 * vx + 0.01 * w
                    by = 0.75 * vy - 0.01 * w
                    cur["x"] += (math.cos(heading) * bx - math.sin(heading) * by) * 0.05
                    cur["y"] += (math.sin(heading) * bx + math.cos(heading) * by) * 0.05
                    rate = 0.85 * w - 0.01 * abs(vx)
                    cur["yaw"] += rate * 0.05
                    cur["speed"] = math.hypot(bx, by)
                    cur["yaw_rate"] = rate
                    cur["angular_speed"] = abs(rate)
                self.assertTrue(done)
                self.assertLessEqual(ctrl.error["position_error_m"], 0.04)
                self.assertLessEqual(abs(ctrl.error["angle_error_deg"]), 2.0)

    def test_frozen_timestamp_never_settles_and_stalls(self):
        ctrl = lrm.RelativeController(make_pose(stamp=0.0), {"x": 0.0, "y": 0.0, "yaw": 0.0}, 0.3, 0.5, 0.0)
        for now in (0.0, 0.6, 1.2):
            self.assertFalse(ctrl.step(make_pose(stamp=0.0), now)[1])
        with self.assertRaisesRegex(RuntimeError, "settling timed out"):
            ctrl.step(make_pose(stamp=0.0), 10.5)


class TestLocoRelativeMovePlugin(unittest.TestCase):
    def _make_card(self, client=None, config=None, peers=None):
        client = client or SimulatedGo1Client()
        notices = []
        done = threading.Event()

        def notify(action_id, status, result, tool=lrm.CARD_LOCO_RELATIVE_MOVE):
            notices.append((action_id, status, result, tool))
            done.set()

        cfg = {
            "allow_lateral": True,
            "position_tolerance_m": 0.04,
            "angle_tolerance_deg": 2.0,
            "settle_seconds": 0.05,
            **(config or {}),
        }
        card = lrm.LocoRelativeMovePlugin(
            cfg, "unitree5990", None, client, notify=notify, peer_plugins=peers
        )
        card.CONTROL_PERIOD_S = 0.01
        return card, client, notices, done

    def test_tool_schema_and_validation(self):
        card, _, _, _ = self._make_card(config={"allow_lateral": True})
        tool = card.get_tool()
        schema = tool["inputSchema"]
        self.assertEqual(tool["name"], "loco_relative_move")
        self.assertEqual(tool["type"], "actuator")
        self.assertEqual(schema["x-resource"], "base")
        self.assertFalse(card.is_busy())
        self.assertFalse(card.is_busy(snapshot={"fresh": True, "mode": 1}))
        self.assertEqual(set(schema["properties"]["action"]["enum"]), set(schema["x-action-params"]))
        self.assertEqual(schema["x-hooks"]["on_interrupt_motion"], {"action": "stop_move"})
        self.assertEqual(schema["x-hooks"]["on_interrupt_all"], {"action": "stop_move"})
        self.assertEqual(schema["x-completion"]["actions"], ["move"])
        self.assertEqual(schema["properties"]["y"]["maximum"], 5.0)
        self.assertNotIn("default", schema["properties"]["direction"])

        # Validation cases
        self.assertAlmostEqual(card.plan({"x": 0.5, "y": -0.3, "angle": 90, "direction": "right"})["yaw"],
                               -math.pi / 2)
        self.assertAlmostEqual(card.plan({"angle": 90, "direction": None})["yaw"], math.pi / 2)
        self.assertAlmostEqual(card.plan({"angle": -90})["yaw"], -math.pi / 2)
        self.assertAlmostEqual(card.plan({"angle": -90, "direction": None})["yaw"], -math.pi / 2)
        for bad in (
            {"x": 0.05},
            {"x": 6.0},
            {"y": 0.05},
            {"x": True},
            {"x": float("nan")},
            {"angle": 5},
            {"angle": 181},
            {"angle": 270},
            {"angle": 359},
            {"angle": 360},
            {"angle": -360},
            {"angle": 400},
            {"angle": -90, "direction": "left"},
            {"angle": -90, "direction": "right"},
            {"angle": 90, "direction": "up"},
        ):
            res = card.dispatch("move", bad)
            self.assertEqual(res["code"], "INVALID_ARGUMENT", msg=f"args={bad} res={res}")

        # allow_lateral=False schema + rejection
        card_no_lat, _, _, _ = self._make_card(config={"allow_lateral": False})
        y_prop = card_no_lat.get_tool()["inputSchema"]["properties"]["y"]
        self.assertEqual(y_prop["minimum"], 0)
        self.assertEqual(y_prop["maximum"], 0)
        self.assertIn("allow_lateral=false", y_prop["description"])
        self.assertEqual(card_no_lat.dispatch("move", {"y": 0.3})["code"], "INVALID_ARGUMENT")

    def test_info_freshness_matches_feedback_timeout(self):
        now = [100.0]
        # Snapshot claims fresh=True (within 1.0 s SNAPSHOT_STALE_S) but is 0.7 s old (> 0.5 s timeout).
        client = SimpleNamespace(
            snapshot=lambda: make_snapshot(mode=1, fresh=True, received_monotonic_s=99.3),
        )
        card = lrm.LocoRelativeMovePlugin(
            {"safety": {"feedback_timeout_s": 0.5}},
            "unitree5990",
            None,
            client,
            clock=lambda: now[0],
        )
        info = card.dispatch("info", {})
        self.assertFalse(info["feedback"]["fresh"])
        self.assertFalse(info["feedback"]["admitted"])
        self.assertEqual(card.dispatch("move", {"x": 0.3})["safety_reason"], "feedback_stale")

        now[0] = 99.6
        info_fresh = card.dispatch("info", {})
        self.assertTrue(info_fresh["feedback"]["fresh"])
        self.assertTrue(info_fresh["feedback"]["admitted"])

        # Non-int modes (None / bool) must never be reported as admitted.
        for bad_mode in (None, True, "1"):
            bad_client = SimpleNamespace(
                snapshot=lambda m=bad_mode: make_snapshot(mode=m, fresh=True, received_monotonic_s=99.5),
            )
            bad_card = lrm.LocoRelativeMovePlugin({}, "unitree5990", None, bad_client, clock=lambda: now[0])
            self.assertFalse(bad_card.dispatch("info", {})["feedback"]["admitted"])

    def test_noop_and_unknown_action(self):
        client = SimulatedGo1Client()
        client.fresh = False
        card, _, notices, _ = self._make_card(client=client)
        self.assertIsNone(card.dispatch("nonexistent", {}))
        res = card.dispatch("move", {"x": 0, "y": 0, "angle": 0})
        self.assertTrue(res["ok"] and res["noop"] and res["state"] == "idle")
        self.assertNotIn("action_id", res)
        self.assertEqual(client.move_calls, [])
        self.assertEqual(notices, [])

    def test_mode_admission_rejects_non_standing_modes(self):
        for mode in (5, 7, 8, 10, 11):
            client = SimulatedGo1Client(mode=mode)
            card, _, _, _ = self._make_card(client=client)
            res = card.dispatch("move", {"x": 0.5})
            self.assertEqual(res["code"], "PRECONDITION_FAILED")
            self.assertEqual(res["safety_reason"], "locomotion_not_ready")
            self.assertEqual(client.move_calls, [])

    def test_closed_loop_completion_forward_lateral_and_turn_and_response_ordering(self):
        for args in (
            {"x": 0.3, "y": 0.0, "angle": 0},
            {"x": 0.0, "y": 0.3, "angle": 0},
            {"x": 0.3, "y": -0.3, "angle": 45, "direction": "left"},
            {"x": 0.0, "y": 0.0, "angle": 90, "direction": "right"},
        ):
            with self.subTest(args=args):
                card, client, notices, done = self._make_card()
                reply = card.dispatch("move", args)
                self.assertTrue(reply["ok"] and reply["state"] == "moving")
                # Worker must hold ACP notify until response_sent(action_id) is signalled.
                self.assertFalse(done.wait(0.05))
                card.response_sent(reply["action_id"])
                self.assertTrue(done.wait(5.0), msg=f"did not finish for {args}")
                action_id, status, summary, tool = notices[0]
                self.assertEqual(action_id, reply["action_id"])
                self.assertEqual(status, "completed", msg=summary)
                self.assertEqual(tool, "loco_relative_move")
                self.assertTrue(summary["stop_confirmed_by_feedback"])
                self.assertGreater(client.stop_calls, 0)
                self.assertFalse(card.faulted)
                self.assertNotIn(action_id, card._completion_gate._events)

        # Even when stop_move() transitions HighState.mode to 0 (idle) during the settle
        # window (matching Go1HighSdkClient._compose_cmd), the converged move must complete
        # cleanly rather than faulting with locomotion_not_ready.
        client_idle = SimulatedGo1Client()
        orig_stop_idle = client_idle.stop_move

        def stop_to_idle():
            res = orig_stop_idle()
            client_idle.mode = 0
            return res

        client_idle.stop_move = stop_to_idle
        card_idle, _, notices_idle, done_idle = self._make_card(client=client_idle)
        started_idle = card_idle.dispatch("move", {"x": 0.3})
        self.assertTrue(started_idle["ok"], msg=started_idle)
        card_idle.response_sent(started_idle["action_id"])
        self.assertTrue(done_idle.wait(5.0))
        self.assertEqual(notices_idle[0][1], "completed", msg=notices_idle[0])
        self.assertFalse(card_idle.faulted)

    def test_stop_move_cancels_active_move_and_lifecycle_stop_returns_idle(self):
        client = SimulatedGo1Client(slip_x=0.05)
        card, _, notices, done = self._make_card(client=client)
        reply = card.dispatch("move", {"x": 2.0})
        self.assertTrue(reply["ok"])
        card.response_sent(reply["action_id"])
        self.assertTrue(client.moved_event.wait(1.0))

        stop_res = card.dispatch("stop_move", {})
        self.assertTrue(stop_res["ok"] and stop_res["state"] == "idle")
        self.assertTrue(stop_res["stop_confirmed_by_feedback"])
        self.assertTrue(done.wait(3.0))
        self.assertEqual(notices[0][1], "cancelled")
        self.assertFalse(card.faulted)

        # Lifecycle stop must return {"state": "idle"} even if feedback is missing,
        # while still latching internal faulted state.
        card.STOP_CONFIRM_TIMEOUT_S = 0.08
        client.fresh = False
        lifecycle = card.dispatch("stop", {})
        self.assertEqual(lifecycle["state"], "idle")
        self.assertFalse(lifecycle["stop_confirmed_by_feedback"])
        self.assertIn("error", lifecycle)
        self.assertTrue(card.faulted)
        self.assertEqual(card.dispatch("move", {"x": 0.5})["code"], "FAULT_LATCHED")

        # Restoring fresh feedback and calling stop_move clears the fault latch.
        card.STOP_CONFIRM_TIMEOUT_S = 3.0
        client.fresh = True
        cleared = card.dispatch("stop_move", {})
        self.assertTrue(cleared["ok"] and cleared["state"] == "idle")
        self.assertFalse(card.faulted)

    def test_confirm_stop_retries_transient_hiccup_and_completion_stop_failure_errors(self):
        # Transient stale packet inside _confirm_stop should retry and still confirm standstill.
        client = SimulatedGo1Client()
        card, _, _, _ = self._make_card(client=client)
        orig_snapshot = client.snapshot
        calls = [0]

        def flaky_snapshot():
            calls[0] += 1
            if calls[0] == 1:
                return {"fresh": False}
            return orig_snapshot()

        client.snapshot = flaky_snapshot
        self.assertTrue(card._confirm_stop())
        self.assertGreaterEqual(calls[0], 2)

        # If stop_move fails right as the controller finishes settling (done=True),
        # the action must fail with stop_confirmed_by_feedback=False and latch faulted.
        client2 = SimulatedGo1Client()
        card2, _, notices, done = self._make_card(client=client2)
        card2.STOP_CONFIRM_TIMEOUT_S = 0.1
        orig_stop = client2.stop_move
        stop_count = [0]

        def fail_after_settling_starts():
            stop_count[0] += 1
            # Let the first stop tick settle velocity to 0, then fail subsequent stops.
            if stop_count[0] >= 2:
                return {"stopped": False, "error": "UDP transport is not sending"}
            return orig_stop()

        client2.stop_move = fail_after_settling_starts
        with tempfile.TemporaryDirectory() as tmpdir:
            card2.diagnostics_dir = Path(tmpdir)
            reply = card2.dispatch("move", {"x": 0.3})
            self.assertTrue(reply["ok"])
            card2.response_sent(reply["action_id"])
            self.assertTrue(done.wait(5.0))
        _, status, summary, _ = notices[0]
        self.assertEqual(status, "error")
        self.assertFalse(summary["stop_confirmed_by_feedback"])
        self.assertTrue(card2.faulted)

    def test_non_latching_goal_residual_allows_next_move_without_fault_latch(self):
        client = SimulatedGo1Client(x=0.0, y=0.0, slip_x=1.0)
        card, _, notices, done = self._make_card(
            client=client, config={"allow_lateral": False}
        )
        # Inject lateral drift while forward distance converges.
        orig_move = client.move

        def drifting_move(vx=0.0, vy=0.0, vyaw=0.0, gait=None):
            res = orig_move(vx, vy, vyaw, gait=gait)
            client.y = 0.09
            return res

        client.move = drifting_move
        with tempfile.TemporaryDirectory() as tmpdir:
            card.diagnostics_dir = Path(tmpdir)
            reply = card.dispatch("move", {"x": 0.3})
            self.assertTrue(reply["ok"])
            card.response_sent(reply["action_id"])
            self.assertTrue(done.wait(5.0))
            _, status, summary, _ = notices[0]
            self.assertEqual(status, "error")
            self.assertEqual(summary["safety_reason"], "lateral_residual")
            self.assertTrue(summary["stop_confirmed_by_feedback"])
            self.assertFalse(card.faulted)
            self.assertLess(len(json.dumps(summary, ensure_ascii=True)), 560)
            diag_path = Path(summary["diagnostics_file"])
            self.assertTrue(diag_path.exists())
            saved = json.loads(diag_path.read_text())
            self.assertIn("motion_trace", saved["result"])
            self.assertFalse(list(Path(tmpdir).glob("*.tmp")))

    def test_deadline_expiry_stops_and_errors(self):
        client = SimulatedGo1Client(slip_x=0.01)
        card, _, notices, done = self._make_card(client=client)
        card.MAX_MOTION_SECONDS = 0.05
        with tempfile.TemporaryDirectory() as tmpdir:
            card.diagnostics_dir = Path(tmpdir)
            reply = card.dispatch("move", {"x": 2.0})
            card.response_sent(reply["action_id"])
            self.assertTrue(done.wait(3.0))
        self.assertEqual(notices[0][1], "error")
        self.assertIn("deadline", notices[0][2]["error"])

    def test_acp_notify_delegates_to_shared_helper_with_strict_loopback_tls(self):
        import common.snapshot_archive as snapshot_archive

        cases = [
            ("https://localhost:15678", True),
            ("https://localhost:15678/", True),
            ("https://127.0.0.1:15678", True),
            ("https://[::1]:15678", False),
            ("https://localhost.attacker.example:15678", False),
            ("https://localhost:15678@attacker.example", False),
            ("https://core.example:15678", False),
            ("http://localhost:15678", False),
        ]
        for url, expect_bypass in cases:
            with self.subTest(url=url):
                resp = Mock()
                resp.status = 200
                resp.__enter__ = Mock(return_value=resp)
                resp.__exit__ = Mock(return_value=False)
                with patch.dict("os.environ", {"AGENT_CORE_URL": url}), \
                        patch.object(snapshot_archive.urllib.request, "urlopen",
                                     return_value=resp) as mock_open:
                    ok = lrm.acp_notify("go1_rel_tls", "completed", {"ok": True})
                    self.assertTrue(ok)
                    req = mock_open.call_args.args[0]
                    self.assertFalse("//api/acp/complete" in req.full_url)
                    self.assertTrue(req.full_url.endswith("/api/acp/complete"))
                    ctx = mock_open.call_args.kwargs["context"]
                    self.assertEqual(ctx.check_hostname, not expect_bypass)
                    self.assertEqual(
                        ctx.verify_mode,
                        ssl.CERT_NONE if expect_bypass else ssl.CERT_REQUIRED,
                    )


class TestBasePeerArbitration(unittest.TestCase):
    def test_busy_loco_blocks_relative_move_and_stop_move_hands_off(self):
        client = SimulatedGo1Client()
        loco = controllers.make_loco({}, "unitree5990", None, client)
        card = lrm.LocoRelativeMovePlugin(
            {"settle_seconds": 0.05}, "unitree5990", None, client,
            notify=lambda *a, **k: None, peer_plugins=[loco],
        )
        card.CONTROL_PERIOD_S = 0.01

        # A timed loco move makes loco busy and blocks loco_relative_move.
        res = loco.dispatch("move", {"vx": 0.2, "duration": 2.0})
        self.assertTrue(res["ok"])
        self.assertTrue(loco.is_busy())
        blocked = card.dispatch("move", {"x": 0.5})
        self.assertEqual(blocked["code"], "BASE_BUSY")
        self.assertEqual(blocked["owner"], "loco")

        # stop_move on loco_relative_move hands off and stops busy loco cleanly.
        stopped = card.dispatch("stop_move", {})
        self.assertTrue(stopped["ok"] and stopped["state"] == "idle")
        self.assertFalse(loco.is_busy())

    def test_loco_plugin_fail_closed_confirmations_and_uniform_peer_contract(self):
        client = SimulatedGo1Client(mode=5)
        loco = controllers.make_loco({}, "unitree5990", None, client)
        body_pose = controllers.make_body_pose({}, "unitree5990", None, client)
        switch_gait = controllers.make_switch_gait({}, "unitree5990", None, client)
        gesture = controllers.make_gesture({}, "unitree5990", None, client)
        special = controllers.make_special_motion({}, "unitree5990", None, client)

        for peer in (loco, body_pose, switch_gait, gesture, special):
            self.assertFalse(peer.is_busy())
            self.assertEqual(peer.get_tool()["inputSchema"].get("x-resource"), "base")
        for peer in (loco, gesture, special):
            self.assertTrue(peer.stop_for_handoff()["ok"])
        self.assertFalse(hasattr(body_pose, "stop_for_handoff"))
        self.assertFalse(hasattr(switch_gait, "stop_for_handoff"))

        # stand_up clears busy once HighState.mode confirms standing, so the documented
        # loco.stand_up -> loco_relative_move.move sequence succeeds without an extra stop.
        client.mode = 5
        card = lrm.LocoRelativeMovePlugin(
            {"settle_seconds": 0.05}, "unitree5990", None, client,
            notify=lambda *a, **k: None, peer_plugins=[loco, body_pose, switch_gait],
        )
        card.CONTROL_PERIOD_S = 0.01
        self.assertEqual(card.dispatch("move", {"x": 0.3})["code"], "PRECONDITION_FAILED")
        orig_set_posture = client.set_posture
        # Simulate posture still transitioning (mode remains stand_down=5).
        client.set_posture = lambda mode, **kw: {"mode": int(mode)}
        self.assertTrue(loco.dispatch("stand_up", {})["ok"])
        self.assertTrue(loco.is_busy())
        # Pending posture must NOT expire by wall clock or clear on pre-command idle (mode=0).
        future_now = time.monotonic() + 60.0
        with patch.object(controllers.time, "monotonic", return_value=future_now):
            self.assertTrue(loco.is_busy(snapshot={"fresh": True, "mode": 5}))
            self.assertTrue(loco.is_busy(snapshot={"fresh": True, "mode": 0}))
            self.assertTrue(loco.is_busy(snapshot={"fresh": False}))
        self.assertEqual(card.dispatch("move", {"x": 0.3})["code"], "BASE_BUSY")
        # loco's own move must also reject while stand_up is awaiting HighState confirmation
        # instead of cancelling the stance with stop_move().
        stops_before_move = client.stop_calls
        pending_move = loco.dispatch("move", {"vx": 0.3})
        self.assertFalse(pending_move["ok"])
        self.assertEqual(pending_move["code"], "PRECONDITION_FAILED")
        self.assertIn("awaiting HighState confirmation", pending_move["error"])
        self.assertEqual(client.stop_calls, stops_before_move)
        self.assertTrue(loco.is_busy())
        # Once HighState reports force_stand (mode=1), loco is no longer busy.
        client.mode = 1
        self.assertFalse(loco.is_busy())
        moved = card.dispatch("move", {"x": 0.3})
        self.assertTrue(moved["ok"] and moved["state"] == "moving")
        card.response_sent(moved["action_id"])
        self.assertTrue(card.dispatch("stop_move", {})["ok"])
        client.set_posture = orig_set_posture

        # Explicit SDK refusal (e.g. protected posture) surfaces the SDK reason with
        # PRECONDITION_FAILED and must NOT arm the 0.5 s velocity watchdog or start a timed worker.
        orig_move = client.move
        client.move = lambda *a, **k: {"error": "Robot is in protected posture mode=7; stand up before moving"}
        for move_args in ({"vx": 0.2}, {"vx": 0.2, "duration": 2.0}):
            refused = loco.dispatch("move", move_args)
            self.assertFalse(refused["ok"])
            self.assertEqual(refused["code"], "PRECONDITION_FAILED")
            self.assertIn("protected posture", refused["error"])
            self.assertFalse(loco.is_busy())
        client.move = orig_move

        # STUB mode (client.available = False) must NOT permanently latch _stop_unconfirmed.
        client.available = False
        client.stop_reply_override = {"stopped": False, "error": "UDP transport is not sending"}
        stub_stop = loco.dispatch("stop", {})
        self.assertTrue(stub_stop["ok"], msg=stub_stop)
        self.assertFalse(loco.is_busy())
        client.available = True
        client.stop_reply_override = None

        # MOVE_UNCONFIRMED when SDK returns non-dict/None, and watchdog keeps loco busy.
        client.move = lambda *a, **k: None
        res = loco.dispatch("move", {"vx": 0.2})
        self.assertFalse(res["ok"])
        self.assertEqual(res["code"], "MOVE_UNCONFIRMED")
        self.assertTrue(loco.is_busy())
        client.move = orig_move

        # Subsequent stand_up while _move_busy_until is active must send stop_move first.
        stops_before = client.stop_calls
        up_res = loco.dispatch("stand_up", {})
        self.assertTrue(up_res["ok"])
        self.assertEqual(client.stop_calls, stops_before + 1)
        self.assertFalse(loco.is_busy())

        # STOP_UNCONFIRMED when SDK does not acknowledge stop_move, and BASE_BUSY surfaces reason.
        client.stop_reply_override = False
        stop_fail = loco.dispatch("stop", {})
        self.assertFalse(stop_fail["ok"])
        self.assertEqual(stop_fail["code"], "STOP_UNCONFIRMED")
        self.assertTrue(loco.is_busy())
        blocked_unconfirmed = card.dispatch("move", {"x": 0.3})
        self.assertEqual(blocked_unconfirmed["code"], "BASE_BUSY")
        self.assertEqual(blocked_unconfirmed["owner"], "loco")
        self.assertIn("STOP_UNCONFIRMED", blocked_unconfirmed["message"])
        self.assertIn("STOP_UNCONFIRMED", blocked_unconfirmed.get("peer_reason", ""))

        # Restoring stop ack clears busy, then POSTURE_UNCONFIRMED latches stop_unconfirmed.
        client.stop_reply_override = None
        self.assertTrue(loco.dispatch("stop", {})["ok"])
        self.assertFalse(loco.is_busy())
        client.set_posture = lambda *a, **k: {"mode": 999}
        posture_fail = loco.dispatch("stand_up", {})
        self.assertFalse(posture_fail["ok"])
        self.assertEqual(posture_fail["code"], "POSTURE_UNCONFIRMED")
        self.assertTrue(loco.is_busy())
        self.assertTrue(loco.dispatch("stop", {})["ok"])
        self.assertFalse(loco.is_busy())

    def test_dispatch_peer_arbitration_and_bundle_wiring(self):
        if go1_main is None:
            self.skipTest("PyYAML not installed in host Python")
        client = SimulatedGo1Client(slip_x=0.05)
        cfg = {
            "plugins": {
                "loco": {"enabled": True},
                "body_pose": {"enabled": True},
                "switch_gait": {"enabled": True},
                "gesture": {"enabled": True},
                "special_motion": {"enabled": True},
                "loco_relative_move": {"enabled": True, "settle_seconds": 0.05},
            }
        }
        bundle = go1_main.Go1Bundle(cfg, "unitree5990", None, client)
        rel = bundle._relative_move_plugin
        self.assertIsNotNone(rel)
        self.assertEqual(len(bundle._base_peers), 5)
        notified = threading.Event()
        rel._notify = lambda *a, **k: notified.set()
        rel.CONTROL_PERIOD_S = 0.01

        # Start relative move; peer motion commands (and unknown "pause") must be blocked,
        # info allowed, and stop cancels cleanly.
        started = bundle.dispatch("loco_relative_move", {"action": "move", "x": 2.0})
        self.assertTrue(started["ok"])
        self.assertTrue(client.moved_event.wait(1.0))

        self.assertEqual(bundle.dispatch("loco", {"action": "move", "vx": 0.2})["code"], "BASE_BUSY")
        self.assertEqual(bundle.dispatch("loco", {"action": "pause"})["code"], "BASE_BUSY")
        self.assertTrue(bundle.dispatch("loco", {"action": "info"})["ok"])
        # Stopping any base peer (e.g. gesture.stop barge-in) cancels the active relative move.
        stop_via_peer = bundle.dispatch("gesture", {"action": "stop"})
        self.assertTrue(stop_via_peer["ok"])
        self.assertFalse(rel.busy)
        self.assertFalse(notified.wait(0.05))
        bundle.action_response_sent(started["action_id"])
        self.assertTrue(notified.wait(2.0))
        # Go1Bundle.dispatch follows DriverBundle's `_tool_name` contract.
        seen_args = []

        class SpyCardPlugin:
            def get_tool(self):
                return {"name": "spy_card", "type": "actuator",
                        "inputSchema": {"properties": {"action": {"type": "string"}}}}

            def dispatch(self, action, args):
                seen_args.append((action, dict(args)))
                return {"ok": True}

            def stop(self):
                pass

        bundle.plugins.append(SpyCardPlugin())
        self.assertTrue(bundle.dispatch("spy_card", {"action": "ping", "value": 1})["ok"])
        self.assertEqual(seen_args, [("ping", {"value": 1, "_tool_name": "spy_card"})])

        orig_loco_dispatch = bundle._base_peers[0].dispatch
        loco_seen_args = []

        def spy_loco_dispatch(action, args):
            loco_seen_args.append(dict(args))
            return orig_loco_dispatch(action, args)

        bundle._base_peers[0].dispatch = spy_loco_dispatch
        self.assertTrue(bundle.dispatch("loco", {"action": "info"})["ok"])
        self.assertEqual(loco_seen_args, [{"_tool_name": "loco"}])
        bundle.stop_all()

        # Disabled config must not construct loco_relative_move.
        disabled_bundle = go1_main.Go1Bundle(
            {"plugins": {"loco": {"enabled": True}, "loco_relative_move": {"enabled": False}}},
            "unitree5990", None, client,
        )
        self.assertIsNone(disabled_bundle._relative_move_plugin)
        self.assertEqual([t["name"] for t in disabled_bundle.get_all_tools()], ["loco"])
        disabled_bundle.stop_all()

        # _tool_uses_base / _plugin_uses_base discover only actuator base cards.
        self.assertTrue(go1_main._tool_uses_base(
            {"name": "loco", "type": "actuator", "inputSchema": {"x-resource": "base"}}
        ))
        self.assertFalse(go1_main._tool_uses_base(
            {"name": "loco_state", "type": "sensor", "inputSchema": {"x-resource": "base"}}
        ))
        self.assertFalse(go1_main._tool_uses_base(
            {"name": "speaker", "type": "actuator", "inputSchema": {"x-resource": "mouth"}}
        ))

    def test_peer_contract_validation_and_nonblocking_snapshot_reuse(self):
        client = SimulatedGo1Client()

        class MissingIsBusyPeer:
            def get_tool(self):
                return {"name": "rogue_base", "type": "actuator",
                        "inputSchema": {"properties": {"action": {"enum": ["move"]}},
                                        "x-resource": "base"}}

        with self.assertRaises(TypeError):
            lrm.LocoRelativeMovePlugin({}, "unitree5990", None, client,
                                       peer_plugins=[MissingIsBusyPeer()])

        # A peer whose is_busy() omits the required `snapshot` parameter must also fail fast.
        class ZeroArgIsBusyPeer:
            def get_tool(self):
                return {"name": "zero_arg_base", "type": "actuator",
                        "inputSchema": {"properties": {"action": {"enum": ["move"]}},
                                        "x-resource": "base"}}

            def is_busy(self):
                return False

        with self.assertRaises(TypeError):
            lrm.LocoRelativeMovePlugin({}, "unitree5990", None, client,
                                       peer_plugins=[ZeroArgIsBusyPeer()])

        class MissingStopForHandoffPeer:
            def get_tool(self):
                return {"name": "rogue_stop", "type": "actuator",
                        "inputSchema": {"properties": {"action": {"enum": ["move", "stop"]}},
                                        "x-resource": "base"}}

            def is_busy(self, snapshot=None):
                return False

        with self.assertRaises(TypeError):
            lrm.LocoRelativeMovePlugin({}, "unitree5990", None, client,
                                       peer_plugins=[MissingStopForHandoffPeer()])

        # Busy peer without stop_for_handoff fails closed during stop_move.
        class UnstoppableBusyPeer:
            def get_tool(self):
                return {"name": "busy_no_stop", "type": "actuator",
                        "inputSchema": {"properties": {"action": {"enum": ["drive"]}},
                                        "x-resource": "base"}}

            def is_busy(self, snapshot=None):
                return True

        card_unstoppable = lrm.LocoRelativeMovePlugin(
            {"settle_seconds": 0.05}, "unitree5990", None, client,
            notify=lambda *a, **k: None, peer_plugins=[UnstoppableBusyPeer()],
        )
        stop_fail = card_unstoppable.dispatch("stop_move", {})
        self.assertFalse(stop_fail["ok"])
        self.assertEqual(stop_fail["code"], "STOP_UNCONFIRMED")
        self.assertTrue(card_unstoppable.faulted)

        # LocoRelativeMovePlugin uses peer_base_guard rather than invoking peer.dispatch directly.
        self.assertFalse(hasattr(card_unstoppable, "dispatch_peer"))
        self.assertTrue(callable(getattr(card_unstoppable, "peer_base_guard", None)))

        # LocoPlugin.is_busy(snapshot=snap) settles pending posture without calling client.snapshot().
        loco = controllers.make_loco({}, "unitree5990", None, client)
        orig_set_posture = client.set_posture
        client.mode = 5
        client.set_posture = lambda mode, **kw: {"mode": int(mode)}
        self.assertTrue(loco.dispatch("stand_up", {})["ok"])
        client.set_posture = orig_set_posture

        snap_calls = [0]
        orig_snapshot = client.snapshot

        def counting_snapshot():
            snap_calls[0] += 1
            return orig_snapshot()

        client.snapshot = counting_snapshot
        settled_snap = {"fresh": True, "mode": 1}
        self.assertFalse(loco.is_busy(snapshot=settled_snap))
        self.assertEqual(snap_calls[0], 0)

        # Move admission fetches snapshot and checks peer.is_busy outside command_lock,
        # and reuses the single snapshot without extra SDK RPCs.
        client.mode = 1
        client.set_posture = lambda mode, **kw: {"mode": int(mode)}
        self.assertTrue(loco.dispatch("stand_up", {})["ok"])
        client.set_posture = orig_set_posture

        card = lrm.LocoRelativeMovePlugin(
            {"settle_seconds": 0.05}, "unitree5990", None, client,
            notify=lambda *a, **k: None, peer_plugins=[loco],
        )
        card.CONTROL_PERIOD_S = 0.01
        lock_free_during_snapshot = []
        lock_free_during_is_busy = []

        def check_command_lock_free(out_list):
            acquired = [False]

            def probe():
                got = card.command_lock.acquire(blocking=False)
                acquired[0] = got
                if got:
                    card.command_lock.release()

            t = threading.Thread(target=probe)
            t.start()
            t.join(timeout=1.0)
            out_list.append(acquired[0])

        snap_calls[0] = 0

        def instrumented_snapshot():
            snap_calls[0] += 1
            if snap_calls[0] == 1:
                check_command_lock_free(lock_free_during_snapshot)
            return orig_snapshot()

        orig_is_busy = loco.is_busy

        def instrumented_is_busy(snapshot=None):
            check_command_lock_free(lock_free_during_is_busy)
            return orig_is_busy(snapshot=snapshot)

        client.snapshot = instrumented_snapshot
        loco.is_busy = instrumented_is_busy
        res = card.dispatch("move", {"x": 0.5})
        self.assertTrue(res["ok"])
        self.assertEqual(lock_free_during_snapshot, [True])
        self.assertEqual(lock_free_during_is_busy, [True])
        # info does not block on handoff_lock.
        with card.handoff_lock:
            info_result = [None]
            t = threading.Thread(target=lambda: info_result.__setitem__(0, card.dispatch("info", {})))
            t.start()
            t.join(timeout=1.0)
            self.assertFalse(t.is_alive())
            self.assertTrue(info_result[0]["ok"])
        card.response_sent(res["action_id"])
        self.assertTrue(card.dispatch("stop_move", {})["ok"])

        # While LocoPlugin has a pending posture, stop/stop_for_handoff, stop_move,
        # damp, and stand_down must never block on client.snapshot() RPCs.
        for emergency_action in ("stop", "damp", "stand_down"):
            client.set_posture = lambda mode, **kw: {"mode": int(mode)}
            self.assertTrue(loco.dispatch("stand_up", {})["ok"])
            client.set_posture = orig_set_posture
            snap_calls[0] = 0
            client.snapshot = counting_snapshot
            loco.is_busy = orig_is_busy
            out = loco.dispatch(emergency_action, {})
            self.assertTrue(out["ok"], msg=(emergency_action, out))
            self.assertEqual(snap_calls[0], 0, msg=emergency_action)

        # Full stop_move handoff into a posture-pending LocoPlugin must make zero
        # client.snapshot() RPCs before/during peer stop_for_handoff().
        client.set_posture = lambda mode, **kw: {"mode": int(mode)}
        self.assertTrue(loco.dispatch("stand_up", {})["ok"])
        client.set_posture = orig_set_posture
        snap_calls[0] = 0
        client.snapshot = counting_snapshot
        snap_calls_during_handoff = []
        orig_stop_for_handoff = loco.stop_for_handoff

        def wrapped_stop_for_handoff():
            before = snap_calls[0]
            out = orig_stop_for_handoff()
            snap_calls_during_handoff.append((before, snap_calls[0]))
            return out

        loco.stop_for_handoff = wrapped_stop_for_handoff
        card._confirm_stop = lambda *a, **k: True
        handoff_stop = card.dispatch("stop_move", {})
        self.assertTrue(handoff_stop["ok"], msg=handoff_stop)
        self.assertEqual(snap_calls_during_handoff, [(0, 0)])
        self.assertFalse(loco.is_busy(snapshot={"fresh": False}))

    def test_go1_actuators_uniform_x_resource(self):
        import ext_devices
        import sensors
        import vision_capture

        client = SimulatedGo1Client()
        expected_actuators = {
            "beep": (ext_devices.make_beep({}, "unitree5990", None, client), "mouth"),
            "speaker": (ext_devices.make_speaker({}, "unitree5990", None, client), "mouth"),
            "face_light": (ext_devices.make_face_light({}, "unitree5990", None, client), "face_light"),
            "vision_capture": (vision_capture.make_vision_capture({}, "unitree5990", None, client), "camera"),
        }
        for name, (plugin, resource) in expected_actuators.items():
            tool = plugin.get_tool()
            self.assertEqual(tool["name"], name)
            self.assertEqual(tool["type"], "actuator")
            self.assertEqual(tool["inputSchema"].get("x-resource"), resource)

        # Read-only activity_monitor and system_health keep type="actuator" with deliberately
        # undeclared x-resource (no viewer-role widening and no invented virtual channels).
        activity_tool = sensors.make_activity_monitor({}, "unitree5990", None, client).get_tool()
        self.assertEqual(activity_tool["name"], "activity_monitor")
        self.assertEqual(activity_tool["type"], "actuator")
        self.assertNotIn("x-resource", activity_tool["inputSchema"])

        health_tool = ext_devices.make_system_health({}, "unitree5990", None, client).get_tool()
        self.assertEqual(health_tool["name"], "system_health")
        self.assertEqual(health_tool["type"], "actuator")
        self.assertNotIn("x-resource", health_tool["inputSchema"])

        # Retired G1 feedback_skew_s config key is tolerated for backwards compatibility.
        safety = lrm.MotionSafety(0.3, 0.5, {"feedback_skew_s": 0.5})
        self.assertNotIn("feedback_skew_s", safety.config)

    def test_special_motion_interrupt_handoff_and_nonblocking_peer_guard(self):
        client = SimulatedGo1Client(mode=1)
        special = controllers.make_special_motion(
            {"jump_yaw_left_duration_s": 3.0, "stabilize_settle_s": 0.05},
            "unitree5990", None, client,
        )
        card = lrm.LocoRelativeMovePlugin(
            {"settle_seconds": 0.05}, "unitree5990", None, client,
            notify=lambda *a, **k: None, peer_plugins=[special],
        )
        card.CONTROL_PERIOD_S = 0.01

        entered_special = threading.Event()
        orig_set_posture = client.set_posture

        def tracking_set_posture(mode, **kw):
            if mode == 10:
                entered_special.set()
            return orig_set_posture(mode, **kw)

        client.set_posture = tracking_set_posture

        # Simulate Go1Bundle.dispatch running special_motion inside peer_base_guard.
        sm_result = {}

        def run_special():
            with card.peer_base_guard("special_motion", "jump_yaw_left") as guard:
                self.assertIsNone(guard.blocked)
                sm_result["reply"] = guard.finalize(
                    special.dispatch("jump_yaw_left", {"confirm": True})
                )

        t = threading.Thread(target=run_special, daemon=True)
        t.start()
        self.assertTrue(entered_special.wait(2.0), "special_motion did not enter mode=10")

        # Concurrent relative move must be blocked while special_motion is in flight.
        blocked = card.dispatch("move", {"x": 0.3})
        self.assertEqual(blocked["code"], "BASE_BUSY")
        self.assertEqual(blocked["owner"], "special_motion")

        # stop_move must NOT block for the remaining 3 s of special_motion;
        # it interrupts special_motion immediately and leaves no trailing mode=10 calls.
        t0 = time.monotonic()
        stopped = card.dispatch("stop_move", {})
        elapsed = time.monotonic() - t0
        self.assertTrue(stopped["ok"] and stopped["state"] == "idle", msg=stopped)
        self.assertLess(elapsed, 1.5)
        t.join(timeout=1.5)
        self.assertFalse(t.is_alive())
        self.assertEqual(sm_result["reply"]["state"], "cancelled")
        self.assertFalse(special.is_busy())
        posture_count_after_stop = len(client.posture_calls)
        time.sleep(0.25)
        self.assertEqual(
            [m for m, *_ in client.posture_calls[posture_count_after_stop:] if m == 10],
            [],
        )

        # If SDK fails to acknowledge return to balance_stand, stop_for_handoff fails closed.
        client.set_posture = lambda *a, **k: {"error": "transport down"}
        fail_stop = special.stop_for_handoff()
        self.assertFalse(fail_stop["ok"])
        self.assertEqual(fail_stop["code"], "STOP_UNCONFIRMED")

    def test_damp_and_stand_down_preempt_immediately_without_overwriting_posture(self):
        for action, expected_mode in (("damp", 7), ("stand_down", 5)):
            with self.subTest(action=action):
                client = SimulatedGo1Client(slip_x=0.05)
                loco = controllers.make_loco({}, "unitree5990", None, client)
                done = threading.Event()
                notices = []

                def notify(aid, status, summary, tool=None):
                    notices.append((aid, status, summary, tool))
                    done.set()

                card = lrm.LocoRelativeMovePlugin(
                    {"settle_seconds": 0.05}, "unitree5990", None, client,
                    notify=notify, peer_plugins=[loco],
                )
                card.CONTROL_PERIOD_S = 0.01
                confirm_called = [False]

                def slow_confirm(*a, **k):
                    confirm_called[0] = True
                    time.sleep(3.0)
                    return False

                card._confirm_stop = slow_confirm
                with tempfile.TemporaryDirectory() as tmpdir:
                    card.diagnostics_dir = Path(tmpdir)
                    started = card.dispatch("move", {"x": 2.0})
                    self.assertTrue(started["ok"])
                    card.response_sent(started["action_id"])
                    self.assertTrue(client.moved_event.wait(1.0))

                    t0 = time.monotonic()
                    with card.peer_base_guard("loco", action, {}) as guard:
                        self.assertIsNone(guard.blocked)
                        res = guard.finalize(loco.dispatch(action, {}))
                    elapsed = time.monotonic() - t0
                    self.assertTrue(res["ok"], msg=res)
                    self.assertLess(elapsed, 0.5)
                    self.assertFalse(confirm_called[0])
                    self.assertTrue(done.wait(2.0))
                    # Worker must NOT issue a trailing stop_move() that clears damp/stand_down.
                    self.assertEqual(client.mode, expected_mode)
                    self.assertTrue(card.faulted)
                    self.assertFalse(notices[0][2]["stop_confirmed_by_feedback"])

        # Even if a stalled SDK RPC holds command_lock for 1.5 s inside a worker tick,
        # emergency preemption must bound the wait (<= 0.2 s) and let damp proceed promptly.
        client_stall = SimulatedGo1Client(slip_x=0.05)
        loco_stall = controllers.make_loco({}, "unitree5990", None, client_stall)
        card_stall = lrm.LocoRelativeMovePlugin(
            {"settle_seconds": 0.05}, "unitree5990", None, client_stall,
            notify=lambda *a, **k: None, peer_plugins=[loco_stall],
        )
        stalled_job = {
            "id": "stalled",
            "cancel": threading.Event(),
            "preempted_by_emergency": threading.Event(),
        }
        card_stall.active = stalled_job
        lock_held = threading.Event()
        release_lock = threading.Event()

        def hold_command_lock():
            with card_stall.command_lock:
                lock_held.set()
                release_lock.wait(2.0)

        holder = threading.Thread(target=hold_command_lock, daemon=True)
        holder.start()
        self.assertTrue(lock_held.wait(1.0))
        try:
            t0 = time.monotonic()
            with card_stall.peer_base_guard("loco", "damp", {}) as guard:
                res = guard.finalize(loco_stall.dispatch("damp", {}))
            elapsed = time.monotonic() - t0
            self.assertTrue(res["ok"])
            self.assertLess(elapsed, 0.7)
            self.assertTrue(stalled_job["cancel"].is_set())
            self.assertTrue(stalled_job["preempted_by_emergency"].is_set())
            self.assertEqual(client_stall.mode, 7)
            self.assertTrue(card_stall.faulted)
        finally:
            card_stall.active = None
            release_lock.set()
            holder.join(timeout=2.0)

        # Even when LocoPlugin has a live timed-move worker blocked in client.move()
        # for >0.2 s, BOTH damp and stand_down must still issue set_posture(7|5)
        # instead of returning BASE_BUSY.
        for em_action, em_mode in (("damp", 7), ("stand_down", 5)):
            with self.subTest(timed_worker_preempt=em_action):
                client_tw = SimulatedGo1Client()
                loco_tw = controllers.make_loco({}, "unitree5990", None, client_tw)
                move_in_worker = threading.Event()
                release_worker_move = threading.Event()
                orig_tw_move = client_tw.move
                tw_calls = [0]

                def blocking_tw_move(*a, **k):
                    tw_calls[0] += 1
                    if tw_calls[0] == 2:
                        move_in_worker.set()
                        release_worker_move.wait(1.0)
                    return orig_tw_move(*a, **k)

                client_tw.move = blocking_tw_move
                self.assertTrue(loco_tw.dispatch("move", {"vx": 0.1, "duration": 5.0})["ok"])
                self.assertTrue(move_in_worker.wait(1.0))
                try:
                    t0 = time.monotonic()
                    res_em = loco_tw.dispatch(em_action, {})
                    elapsed_em = time.monotonic() - t0
                    self.assertTrue(res_em["ok"], msg=res_em)
                    self.assertLess(elapsed_em, 0.5)
                    self.assertEqual(client_tw.mode, em_mode)
                finally:
                    release_worker_move.set()
                    loco_tw.stop()

        # In-flight move() that lands AFTER emergency damp/stand_down must NOT overwrite
        # the protected posture on Go1HighSdkClient.
        created_udps = []

        class FakeCmd:
            mode = 0
            gaitType = 0
            velocity = [0.0, 0.0]
            yawSpeed = 0.0
            euler = [0.0, 0.0, 0.0]
            bodyHeight = 0.0
            footRaiseHeight = 0.0
            speedLevel = 0

        class FakeState:
            mode = 1
            gaitType = 1
            progress = 0.0
            bodyHeight = 0.3
            footRaiseHeight = 0.0
            yawSpeed = 0.0
            velocity = [0.0, 0.0, 0.0]
            position = [0.0, 0.0, 0.3]
            imu = None
            motorState = None
            footForce = None
            footPosition2Body = None
            footSpeed2Body = None
            rangeObstacle = None
            wirelessRemote = None
            bms = None

        class SimpleUDP:
            def __init__(self, *a):
                created_udps.append(self)

            def SetIpPort(self, *a):
                pass

            def InitCmdData(self, cmd):
                cmd.mode = 0

        fake_sdk = types.ModuleType("robot_interface")
        fake_sdk.UDP = SimpleUDP
        fake_sdk.HighCmd = FakeCmd
        fake_sdk.HighState = FakeState

        with patch.dict("sys.modules", {"robot_interface": fake_sdk}):
            sdk_client = go1_sdk_client.Go1HighSdkClient()
            move_entered = threading.Event()
            allow_late_move = threading.Event()
            orig_move = sdk_client.move
            late_reply = []

            def delayed_move():
                move_entered.set()
                allow_late_move.wait(2.0)
                late_reply.append(orig_move(0.3, 0.0, 0.0, gait=1))

            t_move = threading.Thread(target=delayed_move, daemon=True)
            t_move.start()
            self.assertTrue(move_entered.wait(1.0))
            # Emergency damp arrives first and sets protected posture mode=7.
            sdk_client.set_posture(7)
            allow_late_move.set()
            t_move.join(timeout=2.0)
            self.assertIn("error", late_reply[0])
            self.assertIsNone(sdk_client._move_cmd)
            self.assertEqual(sdk_client._posture["mode"], 7)
            sdk_client._compose_cmd()
            self.assertEqual(sdk_client._cmd.mode, 7)

            # Once stand_up/balance_stand explicitly clears damp, move() works again.
            sdk_client.set_posture(1)
            ok_move = sdk_client.move(0.2, 0.0, 0.0, gait=1)
            self.assertNotIn("error", ok_move)
            sdk_client._compose_cmd()
            self.assertEqual(sdk_client._cmd.mode, 2)

    def test_emergency_damp_not_blocked_by_move_admission_snapshot_rpc(self):
        client = SimulatedGo1Client()
        loco = controllers.make_loco({}, "unitree5990", None, client)
        card = lrm.LocoRelativeMovePlugin(
            {"settle_seconds": 0.05}, "unitree5990", None, client,
            notify=lambda *a, **k: None, peer_plugins=[loco],
        )

        snap_entered = threading.Event()
        release_snap = threading.Event()
        orig_snapshot = client.snapshot
        standing_snap = orig_snapshot()

        def slow_snapshot():
            snap_entered.set()
            release_snap.wait(2.0)
            return dict(standing_snap)

        client.snapshot = slow_snapshot
        move_result = []
        t_move = threading.Thread(
            target=lambda: move_result.append(card.dispatch("move", {"x": 0.5})),
            daemon=True,
        )
        t_move.start()
        self.assertTrue(snap_entered.wait(1.0))

        # While move admission is stalled inside client.snapshot(), emergency damp
        # must acquire handoff_lock and command mode=7 immediately (not queue for 2 s).
        t0 = time.monotonic()
        with card.peer_base_guard("loco", "damp", {}) as guard:
            self.assertIsNone(guard.blocked)
            damp_res = guard.finalize(loco.dispatch("damp", {}))
        elapsed = time.monotonic() - t0
        self.assertTrue(damp_res["ok"], msg=damp_res)
        self.assertLess(elapsed, 0.3)
        self.assertEqual(client.mode, 7)

        # Even when the stale pre-damp snapshot returns mode=1, move admission must
        # detect the stop epoch preemption and refuse without starting a worker.
        release_snap.set()
        t_move.join(timeout=2.0)
        self.assertFalse(t_move.is_alive())
        self.assertFalse(move_result[0]["ok"])
        self.assertEqual(move_result[0]["code"], "BASE_BUSY")
        self.assertFalse(card.busy)
        self.assertEqual(client.mode, 7)
        self.assertEqual(client.move_calls, [])

        # A snapshot captured before stand_up was commanded must not falsely clear
        # LocoPlugin._pending_posture_mode even if its mode is 1.
        older_ts = time.monotonic() - 1.0
        self.assertTrue(loco.dispatch("stand_up", {})["ok"])
        older_snap = make_snapshot(mode=1, received_monotonic_s=older_ts)
        self.assertTrue(loco.is_busy(snapshot=older_snap))
        newer_snap = make_snapshot(mode=1, received_monotonic_s=time.monotonic() + 0.1)
        self.assertFalse(loco.is_busy(snapshot=newer_snap))

    def test_streamed_loco_move_does_not_interleave_stop_and_damp_bypasses_snapshot_lock(self):
        client = SimulatedGo1Client()
        loco = controllers.make_loco({}, "unitree5990", None, client)
        card = lrm.LocoRelativeMovePlugin(
            {"settle_seconds": 0.05}, "unitree5990", None, client,
            notify=lambda *a, **k: None, peer_plugins=[loco],
        )

        # Back-to-back untimed loco.move updates within the 0.5 s watchdog must NOT
        # interleave stop_move() / idle frames or extra desired_gait() IPC round-trips,
        # yet loco.is_busy() stays True for peers.
        desired_gait_calls = [0]
        orig_desired_gait = client.desired_gait

        def counting_desired_gait():
            desired_gait_calls[0] += 1
            return orig_desired_gait()

        client.desired_gait = counting_desired_gait
        for vx in (0.15, 0.20, 0.25):
            res = loco.dispatch("move", {"vx": vx})
            self.assertTrue(res["ok"], msg=res)
        self.assertEqual(desired_gait_calls[0], 0)
        self.assertEqual(client.stop_calls, 0)
        self.assertEqual(len(client.move_calls), 3)
        self.assertTrue(loco.is_busy())
        self.assertEqual(card.dispatch("move", {"x": 0.3})["code"], "BASE_BUSY")

        # Even when stop_move() would report unconfirmed (e.g. STUB image where UDP is not
        # running), streamed untimed loco.move continues without hitting STOP_UNCONFIRMED.
        client.stop_reply_override = {"stopped": False, "error": "UDP transport is not sending"}
        res_stub = loco.dispatch("move", {"vx": 0.30})
        self.assertTrue(res_stub["ok"], msg=res_stub)
        self.assertEqual(client.stop_calls, 0)
        client.stop_reply_override = None

        # Switching from a timed move worker to untimed move DOES cancel & stop cleanly.
        self.assertTrue(loco.dispatch("move", {"vx": 0.1, "duration": 5.0})["ok"])
        self.assertTrue(loco.dispatch("move", {"vx": 0.2})["ok"])
        self.assertEqual(client.stop_calls, 1)
        self.assertTrue(loco.dispatch("stop", {})["ok"])

        # While LocoPlugin.dispatch("stand_up") is stalled in client.snapshot() outside
        # _dispatch_lock, emergency loco.damp must proceed immediately and preempt it.
        orig_set_posture = client.set_posture
        client.set_posture = lambda mode, **kw: {"mode": int(mode)}
        self.assertTrue(loco.dispatch("stand_up", {})["ok"])
        client.set_posture = orig_set_posture

        snap_entered = threading.Event()
        release_snap = threading.Event()
        orig_snapshot = client.snapshot

        def slow_loco_snapshot():
            snap_entered.set()
            release_snap.wait(2.0)
            return orig_snapshot()

        client.snapshot = slow_loco_snapshot
        stand_result = []
        t_stand = threading.Thread(
            target=lambda: stand_result.append(loco.dispatch("stand_up", {})),
            daemon=True,
        )
        t_stand.start()
        self.assertTrue(snap_entered.wait(1.0))

        t0 = time.monotonic()
        damp_res = loco.dispatch("damp", {})
        elapsed = time.monotonic() - t0
        self.assertTrue(damp_res["ok"], msg=damp_res)
        self.assertLess(elapsed, 0.3)
        self.assertEqual(client.mode, 7)

        release_snap.set()
        t_stand.join(timeout=2.0)
        self.assertFalse(t_stand.is_alive())
        self.assertFalse(stand_result[0]["ok"])
        self.assertEqual(stand_result[0]["code"], "BASE_BUSY")
        self.assertEqual(client.mode, 7)

    def test_ordinary_peer_stop_during_confirmation_does_not_latch_fault(self):
        card = lrm.LocoRelativeMovePlugin({}, "unitree5990", None, SimulatedGo1Client())
        card.faulted = True

        def confirm(**kwargs):
            # A peer announces its stop before waiting for the handoff lock.
            card._bump_stop_epoch()
            return True

        with patch.object(card, "_confirm_stop", side_effect=confirm):
            result = card.dispatch("stop_move", {})
        self.assertTrue(result["ok"], result)
        self.assertFalse(card.faulted)

    def test_timed_worker_refusal_is_reported(self):
        loco = controllers.make_loco({}, "unitree5990", None, SimulatedGo1Client())
        with patch.object(loco, "_start_timed", return_value=False):
            result = loco.dispatch("move", {"vx": 0.1, "duration": 1.0})
        self.assertEqual(result.get("code"), "BASE_BUSY", result)
        self.assertTrue(loco.is_busy())

    def test_tilt_fault_latch_clears_on_standstill_and_emergency_damp_bypasses_stop_move_handoff_lock(self):
        # 1. A tilted/fallen robot at standstill must be able to clear the fault latch via
        #    stop_move so loco.recovery_stand / loco.stand_up is reachable, while
        #    loco_relative_move.move remains blocked by tilt admission.
        client = SimulatedGo1Client()
        loco = controllers.make_loco({}, "unitree5990", None, client)
        card = lrm.LocoRelativeMovePlugin(
            {"settle_seconds": 0.05}, "unitree5990", None, client,
            notify=lambda *a, **k: None, peer_plugins=[loco],
        )
        card.CONTROL_PERIOD_S = 0.01
        client.roll = math.radians(40.0)
        card.faulted = True

        with card.peer_base_guard("loco", "recovery_stand", {}) as guard:
            self.assertIsNotNone(guard.blocked)
            self.assertEqual(guard.blocked["code"], "BASE_BUSY")

        cleared = card.dispatch("stop_move", {})
        self.assertTrue(cleared["ok"], msg=cleared)
        self.assertEqual(cleared["state"], "idle")
        self.assertFalse(card.faulted)

        # loco.recovery_stand is now reachable, while relative move still rejects tilt.
        with card.peer_base_guard("loco", "recovery_stand", {}) as guard:
            self.assertIsNone(guard.blocked)
            rec = guard.finalize(loco.dispatch("recovery_stand", {}))
        self.assertTrue(rec["ok"], msg=rec)
        client.mode = 1
        self.assertTrue(loco.dispatch("stop", {})["ok"])
        blocked_tilt = card.dispatch("move", {"x": 0.3})
        self.assertFalse(blocked_tilt["ok"])
        self.assertEqual(blocked_tilt["code"], "PRECONDITION_FAILED")
        self.assertEqual(blocked_tilt["safety_reason"], "tilt")

        # 2. Emergency damp must not queue behind a concurrent stop_move holding handoff_lock.
        confirm_entered = threading.Event()
        release_confirm = threading.Event()

        def slow_confirm(*a, **k):
            confirm_entered.set()
            release_confirm.wait(2.0)
            return True

        card._confirm_stop = slow_confirm
        stop_out = []
        t_stop = threading.Thread(
            target=lambda: stop_out.append(card.dispatch("stop_move", {})),
            daemon=True,
        )
        t_stop.start()
        self.assertTrue(confirm_entered.wait(1.0))

        t0 = time.monotonic()
        with card.peer_base_guard("loco", "damp", {}) as guard:
            self.assertIsNone(guard.blocked)
            damp_res = guard.finalize(loco.dispatch("damp", {}))
        elapsed = time.monotonic() - t0
        self.assertTrue(damp_res["ok"], msg=damp_res)
        self.assertLess(elapsed, 0.3)
        self.assertEqual(client.mode, 7)

        release_confirm.set()
        t_stop.join(timeout=2.0)
        self.assertFalse(t_stop.is_alive())
        self.assertFalse(stop_out[0]["ok"])
        self.assertEqual(stop_out[0]["state"], "stop_failed")
        self.assertFalse(stop_out[0]["stop_confirmed_by_feedback"])
        self.assertEqual(client.mode, 7)
        self.assertTrue(card.faulted)

        # 3. Even if a stalled SDK RPC holds LocoPlugin._dispatch_lock for 1.5 s,
        #    emergency loco.damp must bound the wait (<= 0.2 s) and command mode=7 promptly.
        lock_held = threading.Event()
        release_lock = threading.Event()

        def hold_dispatch_lock():
            with loco._dispatch_lock:
                lock_held.set()
                release_lock.wait(2.0)

        holder = threading.Thread(target=hold_dispatch_lock, daemon=True)
        holder.start()
        self.assertTrue(lock_held.wait(1.0))
        try:
            client.mode = 1
            t0 = time.monotonic()
            damp_fast = loco.dispatch("damp", {})
            elapsed = time.monotonic() - t0
            self.assertTrue(damp_fast["ok"], msg=damp_fast)
            self.assertLess(elapsed, 0.5)
            self.assertEqual(client.mode, 7)
        finally:
            release_lock.set()
            holder.join(timeout=2.0)

        # 4. While a stopping peer (e.g. gesture.stop) is inside peer_base_guard,
        #    concurrent loco_relative_move.move must be rejected with BASE_BUSY.
        client.mode = 1
        client.roll = 0.0
        self.assertTrue(card.dispatch("stop_move", {})["ok"])
        with card.peer_base_guard("gesture", "stop", {}) as guard:
            self.assertIsNone(guard.blocked)
            blocked_during_stop = card.dispatch("move", {"x": 0.3})
            self.assertFalse(blocked_during_stop["ok"])
            self.assertEqual(blocked_during_stop["code"], "BASE_BUSY")
            self.assertEqual(blocked_during_stop["owner"], "gesture")

        # 5. A stalled client.snapshot() (>1 s) inside the 20 Hz worker tick must NOT
        #    hold command_lock, so stop_move() sends stop immediately and completes
        #    within HANDOFF_TIMEOUT once the snapshot returns.
        client2 = SimulatedGo1Client(slip_x=0.05)
        card2 = lrm.LocoRelativeMovePlugin(
            {"settle_seconds": 0.05}, "unitree5990", None, client2,
            notify=lambda *a, **k: None,
        )
        card2.CONTROL_PERIOD_S = 0.01
        tick_snap_entered = threading.Event()
        release_tick_snap = threading.Event()
        orig_snap2 = client2.snapshot
        snap_count2 = [0]

        def stalling_tick_snapshot():
            snap_count2[0] += 1
            if snap_count2[0] == 2:
                tick_snap_entered.set()
                release_tick_snap.wait(1.2)
            return orig_snap2()

        client2.snapshot = stalling_tick_snapshot
        started2 = card2.dispatch("move", {"x": 2.0})
        self.assertTrue(started2["ok"])
        card2.response_sent(started2["action_id"])
        self.assertTrue(tick_snap_entered.wait(1.0))

        # command_lock must be free while the worker tick is stalled in client.snapshot().
        got_lock = card2.command_lock.acquire(blocking=False)
        self.assertTrue(got_lock)
        if got_lock:
            card2.command_lock.release()

        # Concurrent stop_move() completes cleanly within HANDOFF_TIMEOUT.
        t_rel = threading.Timer(0.15, release_tick_snap.set)
        t_rel.start()
        try:
            t0 = time.monotonic()
            stopped2 = card2.dispatch("stop_move", {})
            elapsed2 = time.monotonic() - t0
            self.assertTrue(stopped2["ok"], msg=stopped2)
            self.assertLess(elapsed2, card2.HANDOFF_TIMEOUT)
            self.assertFalse(card2.busy)
        finally:
            t_rel.cancel()
            release_tick_snap.set()

    def test_gesture_stop_for_handoff_is_transport_honest(self):
        client = SimulatedGo1Client()
        gesture = controllers.make_gesture({}, "unitree5990", None, client)

        # Healthy transport cancels running gesture and confirms stop.
        self.assertTrue(gesture.dispatch("nod", {"times": 5})["ok"])
        self.assertTrue(gesture.is_busy())
        ok_stop = gesture.stop_for_handoff()
        self.assertTrue(ok_stop["ok"], msg=ok_stop)
        self.assertFalse(gesture.is_busy())

        # Unacknowledged stop_move fails closed with STOP_UNCONFIRMED.
        client.stop_reply_override = {"stopped": False, "error": "UDP transport is not sending"}
        fail_stop = gesture.stop_for_handoff()
        self.assertFalse(fail_stop["ok"])
        self.assertEqual(fail_stop["code"], "STOP_UNCONFIRMED")
        client.stop_reply_override = None

        # Unacknowledged return-to-stand posture also fails closed with STOP_UNCONFIRMED.
        orig_set_posture = client.set_posture
        client.set_posture = lambda *a, **k: {"error": "transport down"}
        fail_posture = gesture.stop_for_handoff()
        self.assertFalse(fail_posture["ok"])
        self.assertEqual(fail_posture["code"], "STOP_UNCONFIRMED")
        client.set_posture = orig_set_posture

    def test_switch_gait_applies_to_loco_while_relative_move_stays_trot(self):
        client = SimulatedGo1Client()
        loco = controllers.make_loco({}, "unitree5990", None, client)
        switch_gait = controllers.make_switch_gait({}, "unitree5990", None, client)
        card = lrm.LocoRelativeMovePlugin(
            {"settle_seconds": 0.05}, "unitree5990", None, client,
            notify=lambda *a, **k: None, peer_plugins=[loco, switch_gait],
        )
        card.CONTROL_PERIOD_S = 0.01

        switched = switch_gait.dispatch("trot_run", {"confirm": True})
        self.assertTrue(switched["ok"])
        self.assertEqual(client.desired_gait(), 2)

        # Untimed loco.move passes gait=None so client uses desired_gait (2).
        mv = loco.dispatch("move", {"vx": 0.2})
        self.assertTrue(mv["ok"])
        self.assertEqual(mv["applied"]["gait"], 2)
        self.assertIsNone(client.move_calls[-1][3])
        self.assertTrue(loco.dispatch("stop", {})["ok"])

        # Timed loco.move also passes gait=None so switch_gait takes effect.
        client.move_calls.clear()
        tmv = loco.dispatch("move", {"vx": 0.2, "duration": 0.3})
        self.assertTrue(tmv["ok"])
        self.assertEqual(tmv["applied"]["gait"], 2)
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline and not client.move_calls:
            time.sleep(0.01)
        self.assertTrue(client.move_calls)
        self.assertIsNone(client.move_calls[-1][3])
        self.assertTrue(loco.dispatch("stop", {})["ok"])

        # loco_relative_move still explicitly commands trot (gait=1).
        client.move_calls.clear()
        rel = card.dispatch("move", {"x": 0.3})
        self.assertTrue(rel["ok"])
        self.assertTrue(client.moved_event.wait(1.0))
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline and not client.move_calls:
            time.sleep(0.01)
        self.assertEqual(client.move_calls[0][3], 1)
        card.response_sent(rel["action_id"])
        self.assertTrue(card.dispatch("stop_move", {})["ok"])


class TestGo1SdkClientAndPackaging(unittest.TestCase):
    def test_udp_reconnects_after_persistent_send_errors_and_honors_explicit_gait(self):
        created_udps = []

        class FakeCmd:
            mode = 0
            gaitType = 0
            velocity = [0.0, 0.0]
            yawSpeed = 0.0
            euler = [0.0, 0.0, 0.0]
            bodyHeight = 0.0
            footRaiseHeight = 0.0
            speedLevel = 0

        class FakeState:
            mode = 1
            gaitType = 1
            progress = 0.0
            bodyHeight = 0.3
            footRaiseHeight = 0.0
            yawSpeed = 0.0
            velocity = [0.0, 0.0, 0.0]
            position = [0.0, 0.0, 0.3]
            imu = None
            motorState = None
            footForce = None
            footPosition2Body = None
            footSpeed2Body = None
            rangeObstacle = None
            wirelessRemote = None
            bms = None

        class FakeUDP:
            def __init__(self, level, local_port, target_ip, target_port):
                self.instance_idx = len(created_udps)
                self.set_ip_calls = 0
                self.recv_count = 0
                self.last_cmd = None
                created_udps.append(self)

            def SetIpPort(self, ip, port):
                self.set_ip_calls += 1

            def InitCmdData(self, cmd):
                cmd.mode = 0

            def received_packet_count(self):
                return self.recv_count

            def Recv(self):
                if self.instance_idx >= 1:
                    self.recv_count += 1
                    return 0
                return -1

            def GetRecv(self, state):
                pass

            def SetSend(self, cmd):
                self.last_cmd = (cmd.mode, cmd.gaitType, list(cmd.velocity), cmd.yawSpeed)

            def Send(self):
                # First UDP fails (simulating boot-time ENETUNREACH); reconnected UDP succeeds.
                return -1 if self.instance_idx == 0 else 1

        fake_sdk = types.ModuleType("robot_interface")
        fake_sdk.UDP = FakeUDP
        fake_sdk.HighCmd = FakeCmd
        fake_sdk.HighState = FakeState

        with patch.dict("sys.modules", {"robot_interface": fake_sdk}), \
                patch.object(go1_sdk_client, "RECONNECT_SEND_ERRORS", 3), \
                patch.object(go1_sdk_client, "RECONNECT_COOLDOWN_S", 0.01), \
                patch.object(go1_sdk_client, "LOOP_HZ", 200.0):
            client = go1_sdk_client.Go1HighSdkClient()
            self.assertTrue(client.available)
            # Before the loop is actively sending, stop_move must honestly report not confirmed.
            self.assertFalse(client.stop_move()["stopped"])
            client.set_gait(3)
            client.move(0.2, 0.0, 0.0, gait=1)
            client._compose_cmd()
            self.assertEqual(client._cmd.gaitType, 1)

            client.start()
            try:
                deadline = time.monotonic() + 2.0
                while time.monotonic() < deadline:
                    if len(created_udps) >= 2 and client.diagnostics()["send_count"] > 0:
                        break
                    time.sleep(0.01)
                self.assertGreaterEqual(len(created_udps), 2)
                self.assertGreater(client.diagnostics()["send_count"], 0)
                self.assertTrue(client.diagnostics()["accessible"])
                self.assertTrue(client.snapshot()["fresh"])
                # Reconnect cleared any pre-existing move target.
                self.assertIsNone(client._move_cmd)
                self.assertEqual(client.stop_move(), {"stopped": True})

                # stop_move() clears ordinary posture (force_stand=1) back to idle,
                # but preserves protective damp (7) and stand_down (5) postures.
                client.set_posture(1)
                self.assertEqual(client.stop_move(), {"stopped": True})
                self.assertIsNone(client._posture)

                for protected_mode in (5, 7):
                    client.set_posture(protected_mode)
                    self.assertEqual(client.stop_move(), {"stopped": True})
                    self.assertIsNotNone(client._posture)
                    self.assertEqual(client._posture["mode"], protected_mode)
            finally:
                client.stop()

    def test_udp_reconnects_after_initial_constructor_failure(self):
        attempts = [0]

        class FakeCmd:
            mode = 0
            gaitType = 0
            velocity = [0.0, 0.0]
            yawSpeed = 0.0

        class FakeState:
            mode = 1
            gaitType = 1
            progress = 0.0
            bodyHeight = 0.3
            footRaiseHeight = 0.0
            yawSpeed = 0.0
            velocity = [0.0, 0.0, 0.0]
            position = [0.0, 0.0, 0.3]
            imu = None
            motorState = None
            footForce = None
            footPosition2Body = None
            footSpeed2Body = None
            rangeObstacle = None
            wirelessRemote = None
            bms = None

        class FlakyUDP:
            def __init__(self, level, local_port, target_ip, target_port):
                attempts[0] += 1
                if attempts[0] == 1:
                    raise OSError("Network is unreachable")
                self.recv_count = 0

            def SetIpPort(self, ip, port):
                pass

            def InitCmdData(self, cmd):
                cmd.mode = 0

            def received_packet_count(self):
                return self.recv_count

            def Recv(self):
                self.recv_count += 1
                return 0

            def GetRecv(self, state):
                pass

            def SetSend(self, cmd):
                pass

            def Send(self):
                return 1

        fake_sdk = types.ModuleType("robot_interface")
        fake_sdk.UDP = FlakyUDP
        fake_sdk.HighCmd = FakeCmd
        fake_sdk.HighState = FakeState

        with patch.dict("sys.modules", {"robot_interface": fake_sdk}), \
                patch.object(go1_sdk_client, "RECONNECT_COOLDOWN_S", 0.01), \
                patch.object(go1_sdk_client, "LOOP_HZ", 200.0):
            client = go1_sdk_client.Go1HighSdkClient()
            self.assertTrue(client.available)
            self.assertIsNone(client._udp)
            client.start()
            try:
                deadline = time.monotonic() + 2.0
                while time.monotonic() < deadline:
                    if client.diagnostics()["send_count"] > 0:
                        break
                    time.sleep(0.01)
                self.assertGreaterEqual(attempts[0], 2)
                self.assertGreater(client.diagnostics()["send_count"], 0)
                self.assertTrue(client.snapshot()["fresh"])
            finally:
                client.stop()

    def test_sdk_proxy_worker_matches_request_id_and_rejects_expired_motion(self):
        cmd_q: queue.Queue = queue.Queue()
        res_q: queue.Queue = queue.Queue()
        fake_client = SimulatedGo1Client()
        fake_client.available = True
        fake_client.start = lambda: None
        fake_client.stop = lambda: None

        with patch.object(go1_sdk_client, "Go1HighSdkClient", return_value=fake_client):
            worker = threading.Thread(
                target=sdk_proxy._sdk_worker,
                args=(cmd_q, res_q, "", "127.0.0.1", 8082, 8090),
                daemon=True,
            )
            worker.start()
            ready = res_q.get(timeout=2.0)
            self.assertTrue(ready["available"])

            cmd_q.put({
                "request_id": 7,
                "cmd": "move",
                "deadline": time.monotonic() - 1.0,
                "args": [0.3, 0.0, 0.0, 1],
                "kwargs": {},
            })
            expired = res_q.get(timeout=2.0)
            self.assertEqual(expired["request_id"], 7)
            self.assertIn("expired", expired["error"])
            self.assertEqual(fake_client.move_calls, [])

            cmd_q.put({
                "request_id": 8,
                "cmd": "stop_move",
                "deadline": time.monotonic() + 2.0,
                "args": [],
                "kwargs": {},
            })
            stopped = res_q.get(timeout=2.0)
            self.assertEqual(stopped["request_id"], 8)
            self.assertEqual(stopped["result"], {"stopped": True})

            # Late set_posture (carries emergency damp/stand_down) must NOT be discarded
            # even if its queue deadline elapsed.
            cmd_q.put({
                "request_id": 9,
                "cmd": "set_posture",
                "deadline": time.monotonic() - 1.0,
                "args": [7],
                "kwargs": {},
            })
            posture = res_q.get(timeout=2.0)
            self.assertEqual(posture["request_id"], 9)
            self.assertEqual(posture["result"], {"mode": 7})
            self.assertEqual(fake_client.mode, 7)

            cmd_q.put(None)
            worker.join(timeout=2.0)
            self.assertFalse(worker.is_alive())

    def test_udp_loop_error_is_throttled_and_invalidates_stop_move(self):
        class FakeCmd:
            mode = 0

        class FakeState:
            pass

        class ThrowingUDP:
            def __init__(self, level, local_port, target_ip, target_port):
                pass

            def SetIpPort(self, ip, port):
                pass

            def InitCmdData(self, cmd):
                pass

            def received_packet_count(self):
                return 0

            def Recv(self):
                raise RuntimeError("persistent recv boom")

        fake_sdk = types.ModuleType("robot_interface")
        fake_sdk.UDP = ThrowingUDP
        fake_sdk.HighCmd = FakeCmd
        fake_sdk.HighState = FakeState

        logged = []

        def fake_print(*args, **kwargs):
            logged.append(" ".join(str(a) for a in args))

        self.assertGreater(go1_sdk_client.SEND_STALE_S, 0.0)
        with patch.dict("sys.modules", {"robot_interface": fake_sdk}), \
                patch.object(go1_sdk_client, "LOOP_HZ", 200.0), \
                patch("builtins.print", side_effect=fake_print):
            client = go1_sdk_client.Go1HighSdkClient()
            client._last_send_ok_at = time.monotonic()
            client.start()
            try:
                deadline = time.monotonic() + 2.0
                while time.monotonic() < deadline and client.diagnostics()["send_error"] < 15:
                    time.sleep(0.01)
                self.assertGreaterEqual(client.diagnostics()["send_error"], 15)
                self.assertFalse(client.stop_move()["stopped"])
            finally:
                client.stop()

        loop_error_lines = [line for line in logged if "[Go1HighSdk] loop error:" in line]
        self.assertEqual(len(loop_error_lines), 1)

    def test_udp_reconnects_after_persistent_loop_exceptions(self):
        created = []

        class FakeCmd:
            mode = 0
            gaitType = 0
            velocity = [0.0, 0.0]
            yawSpeed = 0.0
            euler = [0.0, 0.0, 0.0]
            bodyHeight = 0.0
            footRaiseHeight = 0.0
            speedLevel = 0

        class FakeState:
            mode = 1
            gaitType = 1
            progress = 0.0
            bodyHeight = 0.3
            footRaiseHeight = 0.0
            yawSpeed = 0.0
            velocity = [0.0, 0.0, 0.0]
            position = [0.0, 0.0, 0.3]
            imu = None
            motorState = None
            footForce = None
            footPosition2Body = None
            footSpeed2Body = None
            rangeObstacle = None
            wirelessRemote = None
            bms = None

        class RecoveringRecvUDP:
            def __init__(self, level, local_port, target_ip, target_port):
                self.instance_id = len(created)
                self.recv_count = 0
                created.append(self)

            def SetIpPort(self, ip, port):
                pass

            def InitCmdData(self, cmd):
                cmd.mode = 0

            def received_packet_count(self):
                return self.recv_count

            def Recv(self):
                if self.instance_id == 0:
                    raise RuntimeError("broken socket recv")
                self.recv_count += 1
                return 0

            def GetRecv(self, state):
                pass

            def SetSend(self, cmd):
                pass

            def Send(self):
                return 1

        fake_sdk = types.ModuleType("robot_interface")
        fake_sdk.UDP = RecoveringRecvUDP
        fake_sdk.HighCmd = FakeCmd
        fake_sdk.HighState = FakeState

        with patch.dict("sys.modules", {"robot_interface": fake_sdk}), \
                patch.object(go1_sdk_client, "LOOP_HZ", 200.0), \
                patch.object(go1_sdk_client, "RECONNECT_SEND_ERRORS", 3), \
                patch.object(go1_sdk_client, "RECONNECT_COOLDOWN_S", 0.01):
            client = go1_sdk_client.Go1HighSdkClient()
            client.start()
            try:
                deadline = time.monotonic() + 2.0
                while time.monotonic() < deadline and client.diagnostics()["send_count"] < 2:
                    time.sleep(0.01)
                self.assertGreaterEqual(len(created), 2)
                self.assertGreaterEqual(client.diagnostics()["send_error"], 3)
                self.assertGreaterEqual(client.diagnostics()["send_count"], 2)
                self.assertTrue(client.stop_move()["stopped"])
            finally:
                client.stop()

    def test_udp_state_poll_is_throttled_off_500hz_hot_path(self):
        udp_state_reads = [0]

        class FakeCmd:
            mode = 0
            gaitType = 0
            velocity = [0.0, 0.0]
            yawSpeed = 0.0

        class FakeState:
            mode = 1
            gaitType = 1
            progress = 0.0
            bodyHeight = 0.3
            footRaiseHeight = 0.0
            yawSpeed = 0.0
            velocity = [0.0, 0.0, 0.0]
            position = [0.0, 0.0, 0.3]
            imu = None
            motorState = None
            footForce = None
            footPosition2Body = None
            footSpeed2Body = None
            rangeObstacle = None
            wirelessRemote = None
            bms = None

        class CountingUDP:
            def __init__(self, level, local_port, target_ip, target_port):
                self.recv_count = 0

            def SetIpPort(self, ip, port):
                pass

            def InitCmdData(self, cmd):
                cmd.mode = 0

            def received_packet_count(self):
                return self.recv_count

            def Recv(self):
                self.recv_count += 1
                return 0

            def GetRecv(self, state):
                pass

            def SetSend(self, cmd):
                pass

            def Send(self):
                return 1

            @property
            def udpState(self):
                udp_state_reads[0] += 1
                return SimpleNamespace(FlagError=1, RecvCRCError=2, RecvLoseError=3)

        fake_sdk = types.ModuleType("robot_interface")
        fake_sdk.UDP = CountingUDP
        fake_sdk.HighCmd = FakeCmd
        fake_sdk.HighState = FakeState

        with patch.dict("sys.modules", {"robot_interface": fake_sdk}), \
                patch.object(go1_sdk_client, "LOOP_HZ", 500.0), \
                patch.object(go1_sdk_client, "UDP_STATE_POLL_TICKS", 20):
            client = go1_sdk_client.Go1HighSdkClient()
            client.start()
            try:
                deadline = time.monotonic() + 2.0
                while time.monotonic() < deadline and client.diagnostics()["send_count"] < 25:
                    time.sleep(0.01)
                diag = client.diagnostics()
                self.assertGreaterEqual(diag["send_count"], 25)
                self.assertEqual((diag["flag_error"], diag["recv_crc_error"], diag["recv_lose_error"]), (1, 2, 3))
                self.assertLessEqual(udp_state_reads[0], diag["send_count"] // 10 + 2)
            finally:
                client.stop()

    def test_packaging_files_and_yaml_metadata(self):
        dockerfile = (GO1_DIR / "Dockerfile").read_text()
        self.assertIn("COPY loco_relative_move.py /work/loco_relative_move.py", dockerfile)
        self.assertIn("received_packet_count", dockerfile)
        self.assertIn("udpState", dockerfile)
        cpp = (GO1_DIR / "unitree_legged_sdk/python_wrapper/python_interface.cpp").read_text()
        self.assertIn("received_packet_count", cpp)
        self.assertIn("udpState", cpp)

        if yaml is not None:
            cfg = yaml.safe_load((GO1_DIR / "config.yaml").read_text())
            rel_cfg = cfg["plugins"]["loco_relative_move"]
            self.assertIn("loco_relative_move", cfg["plugins"])
            self.assertIs(rel_cfg.get("enabled"), False)
            if "safety" in rel_cfg:
                self.assertTrue(
                    set(rel_cfg["safety"].items()) <= set(lrm.MotionSafety.DEFAULTS.items())
                )

            driver = yaml.safe_load((GO1_DIR / "driver.yaml").read_text())
            matches = [c for c in driver["cards"] if c["name"] == "loco_relative_move"]
            self.assertEqual(len(matches), 1)
            self.assertEqual(matches[0]["type"], "actuator")

    def test_diagnostics_fallback_avoids_log_flood_and_bounds_trace_records(self):
        trace = lrm.MotionTrace(
            initial=make_pose(),
            target={"x": 0.5, "y": 0.0, "yaw": 0.0},
            settings={"speed": 0.25},
            max_full_records=25,
        )
        trace.add("start", admission="ok")
        for i in range(39):
            trace.add("control", index=i)
        exported = trace.export(full=True)
        self.assertEqual(exported["record_count"], 40)
        self.assertEqual(len(exported["records"]), 25)
        self.assertEqual(exported["dropped_records"], 15)
        # Head (start/admission) and tail (latest control ticks) are both preserved.
        self.assertEqual(exported["records"][0]["event"], "start")
        self.assertEqual(exported["records"][-1]["index"], 38)

        client = SimulatedGo1Client()
        card = lrm.LocoRelativeMovePlugin(
            {"settle_seconds": 0.05}, "unitree5990", None, client,
            notify=lambda *a, **k: None,
        )
        large_result = {"error": "boom", "motion_trace": exported, "pad": "x" * 2000}

        # Default Go1 diagnostics write failure logs a single compact line (bytes=/chunks=),
        # with zero [RelativeMotionData] log dump lines unless the env flag is set.
        with patch.dict(os.environ, {}, clear=False):
            os.environ.pop("RELATIVE_MOTION_LOG_DIAGNOSTICS_FALLBACK", None)
            with patch.object(Path, "mkdir", side_effect=OSError("read-only filesystem")), \
                    patch("builtins.print") as output:
                summary = card._save_diagnostics("go1_rel_ro", "error", large_result)
        self.assertIn("diagnostics_error", summary)
        self.assertIn("omitted", summary["diagnostics_error"])
        self.assertLess(len(json.dumps(summary, ensure_ascii=True)), 600)
        printed = [call.args[0] for call in output.call_args_list]
        self.assertEqual(len(printed), 1)
        self.assertIn("bytes=", printed[0])
        self.assertIn("chunks=", printed[0])
        self.assertFalse(any(line.startswith("[RelativeMotionData]") for line in printed))

        # Explicit env flag opt-in dumps reconstructable chunks for debugging.
        with patch.dict(os.environ, {"RELATIVE_MOTION_LOG_DIAGNOSTICS_FALLBACK": "1"}), \
                patch.object(Path, "mkdir", side_effect=OSError("read-only filesystem")), \
                patch("builtins.print") as output:
            card._save_diagnostics("go1_rel_ro", "error", large_result)
        chunks = [call.args[0].split(" ", 3)[3] for call in output.call_args_list
                  if call.args[0].startswith("[RelativeMotionData]")]
        self.assertGreater(len(chunks), 1)
        self.assertEqual(json.loads("".join(chunks))["result"], large_result)

        # Even with dump_chunks_on_failure=True (G1 compatibility), payloads over
        # max_fallback_log_bytes skip the chunk dump unless the env flag is set.
        with patch.dict(os.environ, {}, clear=False):
            os.environ.pop("RELATIVE_MOTION_LOG_DIAGNOSTICS_FALLBACK", None)
            with patch.object(Path, "mkdir", side_effect=OSError("read-only filesystem")), \
                    patch("builtins.print") as output:
                lrm.save_motion_diagnostics(
                    Path("/nonexistent"), "g1_big", "error", large_result,
                    dump_chunks_on_failure=True, max_fallback_log_bytes=256,
                )
        printed_capped = [call.args[0] for call in output.call_args_list]
        self.assertEqual(len(printed_capped), 1)
        self.assertFalse(any(line.startswith("[RelativeMotionData]") for line in printed_capped))

        # Non-finite values in result are caught inside save_motion_diagnostics and still
        # return a compact summary rather than raising out of the helper.
        with patch("builtins.print"):
            nan_summary = lrm.save_motion_diagnostics(
                Path("/nonexistent"), "go1_nan", "error", {"error": "nan", "val": float("nan")},
            )
        self.assertIn("diagnostics_error", nan_summary)
        self.assertLess(len(json.dumps(nan_summary, ensure_ascii=True)), 600)

    def test_late_timed_move_reasserts_emergency_posture_after_damp(self):
        import controllers
        in_move = threading.Event()
        release_move = threading.Event()
        calls = []

        class _RacingClient:
            def __init__(self):
                self._move_count = 0

            def move(self, vx, vy, vyaw):
                self._move_count += 1
                calls.append(("move", self._move_count))
                if self._move_count == 2:
                    in_move.set()
                    release_move.wait(timeout=2.0)
                return {"gait": 1}

            def set_posture(self, mode):
                calls.append(("set_posture", mode))
                return {"mode": mode}

            def stop_move(self):
                calls.append(("stop_move",))
                return {"stopped": True}

            def snapshot(self):
                return {"fresh": True, "mode": 7, "received_monotonic_s": time.monotonic()}

        loco = controllers.LocoPlugin({}, "unitree5990", None, _RacingClient())
        res = loco.dispatch("move", {"vx": 0.2, "duration": 2.0})
        self.assertTrue(res["ok"])
        self.assertTrue(in_move.wait(timeout=2.0))

        # damp joins for 0.2 s, times out while worker is blocked in move(), and sends set_posture(7).
        damp_res = loco.dispatch("damp", {})
        self.assertTrue(damp_res["ok"])
        release_move.set()
        if loco._thread is not None:
            loco._thread.join(timeout=2.0)

        # After the late move() returns, the worker must immediately re-assert damp (mode=7).
        self.assertEqual(calls[-1], ("set_posture", 7))
        self.assertGreaterEqual(calls.count(("set_posture", 7)), 2)

    def test_standing_posture_settles_on_walk_mode_and_reports_clear_action(self):
        import controllers

        class _SnapClient:
            def __init__(self):
                self.snap = {"fresh": False, "mode": 0}

            def set_posture(self, mode):
                return {"mode": mode}

            def stop_move(self):
                return {"stopped": True}

            def snapshot(self):
                return dict(self.snap)

        client = _SnapClient()
        loco = controllers.LocoPlugin({}, "unitree5990", None, client)
        res = loco.dispatch("stand_up", {})
        self.assertTrue(res["ok"])
        self.assertTrue(loco.is_busy())
        self.assertIn("loco.stop", loco.busy_reason())

        # Fresh HighState showing walk (mode=2) clears the pending stand_up latch.
        client.snap = {"fresh": True, "mode": 2, "received_monotonic_s": time.monotonic() + 1.0}
        self.assertFalse(loco.is_busy())


if __name__ == "__main__":
    unittest.main()
