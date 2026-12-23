"""Offline unit tests for Panther's head_gesture semantic actuator card."""

from __future__ import annotations

import json
import math
import re
import sys
import threading
import time
import unittest
import urllib.request
from http.server import ThreadingHTTPServer
from pathlib import Path
from types import ModuleType, SimpleNamespace
from unittest.mock import patch

import yaml

DRIVER = Path(__file__).resolve().parents[1]
ROOT = DRIVER.parents[1]
for path in (str(ROOT), str(DRIVER)):
    if path not in sys.path:
        sys.path.insert(0, path)

import contracts
import device as device_module
import plugins
from common.snapshot_archive import CompletionGate
from common.vendor_runtime import DriverBundle, make_handler


def _real_config() -> dict:
    return yaml.safe_load((DRIVER / "config.yaml").read_text(encoding="utf-8"))


def _fake_ros_modules():
    std_msgs = ModuleType("std_msgs")
    std_msgs_msg = ModuleType("std_msgs.msg")

    class Float64MultiArray:
        def __init__(self):
            self.data = []

    std_msgs_msg.Float64MultiArray = Float64MultiArray
    std_msgs.msg = std_msgs_msg
    return {"std_msgs": std_msgs, "std_msgs.msg": std_msgs_msg}


def _bundled_limits_rad() -> dict[str, tuple[float, float]]:
    return contracts.parse_joint_limits((DRIVER / "resource" / "panther.urdf").read_text(encoding="utf-8"))


def _bundled_limits_deg() -> dict[str, tuple[float, float]]:
    return {
        name: (math.degrees(lo), math.degrees(hi))
        for name, (lo, hi) in _bundled_limits_rad().items()
    }


def _make_device(
    *,
    head_cfg: dict | None = None,
    gesture_cfg: dict | None = None,
    current_deg: tuple[float, float] = (0.0, 0.0),
    model_limits_deg: dict[str, tuple[float, float]] | None = None,
    live_limits_deg: dict[str, tuple[float, float]] | None = None,
    controller_state: str = "active",
    ready_for_motion: bool = True,
):
    device = object.__new__(device_module.PantherDevice)
    cfg = {
        "enabled": True,
        "yaw_min_deg": -90.0,
        "yaw_max_deg": 90.0,
        "pitch_min_deg": -86.0,
        "pitch_max_deg": 20.0,
        "high_speed_deg_s": 200.0,
        "low_speed_deg_s": 100.0,
        "publish_rate_hz": 200.0,
        "home_pose_deg": {"yaw_deg": 0.0, "pitch_deg": 0.0},
    }
    if head_cfg:
        cfg.update(head_cfg)
    device._cfg = {
        "plugins": {
            "head": cfg,
            "head_gesture": {"enabled": True, **(gesture_cfg or {})},
        }
    }
    device._lock = threading.RLock()
    device._head_lock = threading.RLock()
    device._head_arb_lock = threading.RLock()
    device._head_gesture_gate = CompletionGate()
    device._head_active = None
    if model_limits_deg is None:
        device._model_joint_limits = _bundled_limits_rad()
    else:
        device._model_joint_limits = {
            name: (math.radians(lo), math.radians(hi)) for name, (lo, hi) in model_limits_deg.items()
        }
    limits = live_limits_deg or {
        "joint_head0": (-19.94, 85.94),
        "joint_head1": (-89.95, 89.95),
    }
    device._joint_limits = {
        name: (math.radians(lo), math.radians(hi)) for name, (lo, hi) in limits.items()
    }
    now = time.monotonic()
    joint_msg = SimpleNamespace(
        name=["joint_head0", "joint_head1"],
        position=[math.radians(current_deg[0]), math.radians(current_deg[1])],
    )
    controllers = {"head_forward_position_controller": controller_state}
    device._cache = {
        "joints": (joint_msg, now),
        "controllers": (controllers, now),
    }
    device.robot_state = lambda: {"ready_for_motion": ready_for_motion}
    device.controller_states = lambda max_cache_age_s=2.0: dict(device._cache["controllers"][0])
    published = []
    device._head_pub = SimpleNamespace(publish=lambda msg: published.append(list(msg.data)))
    return device, published


class PantherHeadGestureSchemaTest(unittest.TestCase):
    def test_schema_manifest_and_mcp_discovery(self):
        cfg = _real_config()
        self.assertTrue(cfg["plugins"]["head_gesture"]["enabled"])
        driver_yaml = yaml.safe_load((DRIVER / "driver.yaml").read_text(encoding="utf-8"))
        self.assertIn({"name": "head_gesture", "type": "actuator"}, driver_yaml["cards"])

        bundled_deg = _bundled_limits_deg()

        class FakeDevice:
            topics = {}

            def schema_joint_limits_deg(self):
                return dict(bundled_deg)

            def __getattr__(self, _name):
                return lambda *_args, **_kwargs: None

        built = plugins.build_plugins(
            {
                "plugins": {
                    "head": cfg["plugins"]["head"],
                    "head_gesture": cfg["plugins"]["head_gesture"],
                }
            },
            "test",
            FakeDevice(),
        )
        bundle = DriverBundle(built)
        tools = {tool["name"]: tool for tool in bundle.get_all_tools()}
        self.assertIn("head_gesture", tools)
        head_yaw_prop = tools["head"]["inputSchema"]["properties"]["yaw_deg"]
        self.assertEqual(head_yaw_prop["minimum"], -19.9)
        self.assertEqual(head_yaw_prop["maximum"], 84.9)

        tool = tools["head_gesture"]
        encoded = json.dumps(tool, allow_nan=False)
        self.assertIsNone(re.search(r"[\u4e00-\u9fff]", encoded))
        self.assertNotIn("confirm_motion", encoded)
        self.assertEqual(tool["type"], "actuator")
        self.assertFalse(tool["multiInstance"])

        schema = tool["inputSchema"]
        self.assertEqual(
            schema["properties"]["action"]["enum"],
            ["start", "info", "nod", "shake", "scan", "reset", "cancel", "stop"],
        )
        self.assertIn("cancel", schema["x-action-params"])
        self.assertEqual(schema["properties"]["shake_amplitude_deg"]["maximum"], 15.0)
        self.assertEqual(schema["properties"]["shake_amplitude_deg"]["default"], 15.0)
        self.assertEqual(schema["properties"]["scan_amplitude_deg"]["maximum"], 15.0)
        self.assertEqual(schema["properties"]["scan_amplitude_deg"]["default"], 15.0)
        speed_prop = schema["properties"]["speed"]
        self.assertEqual(speed_prop["enum"], ["low", "medium", "high"])
        self.assertEqual(speed_prop["default"], "high")
        for token in ("0.3", "0.6", "1.0", "default"):
            self.assertIn(token, speed_prop["title"])
        for prop_name in (
            "cycles",
            "nod_amplitude_deg",
            "shake_amplitude_deg",
            "scan_amplitude_deg",
            "scan_hold_s",
            "speed",
        ):
            self.assertIn("default", schema["properties"][prop_name]["description"])
        self.assertEqual(schema["x-resource"], "head")
        self.assertEqual(
            schema["x-hooks"],
            {
                "on_interrupt_motion": {"action": "stop"},
                "on_interrupt_all": {"action": "stop"},
            },
        )
        self.assertEqual(
            set(schema["x-action-params"]),
            {"start", "info", "nod", "shake", "scan", "reset", "cancel", "stop"},
        )
        self.assertEqual(
            schema["x-completion"]["actions"],
            ["nod", "shake", "scan", "reset"],
        )

    def test_head_gesture_skipped_when_head_disabled(self):
        class FakeDevice:
            topics = {}

            def schema_joint_limits_deg(self):
                return _bundled_limits_deg()

            def __getattr__(self, _name):
                return lambda *_args, **_kwargs: None

        built = plugins.build_plugins(
            {"plugins": {"head": {"enabled": False}, "head_gesture": {"enabled": True}}},
            "test",
            FakeDevice(),
        )
        self.assertNotIn("head_gesture", {p.name for p in built})

    def test_worst_case_duration_fits_declared_completion_timeout(self):
        cfg = _real_config()
        head_cfg = {**cfg["plugins"]["head"], **cfg["plugins"]["head_gesture"]}
        bundled_deg = _bundled_limits_deg()
        declared_timeout = contracts.head_gesture_completion_timeout_s(head_cfg, bundled_deg)
        worst = contracts.head_gesture_worst_case_duration_s(head_cfg, bundled_deg)
        # Exact 7-segment worst case for scan (cycles=3, amp=15 deg, hold=1.0 s,
        # low=6 deg/s) from corner (-20.0 deg, -86.0 deg):
        #   451 steps (22.55 s) to +15 + 5 x 158 steps (39.50 s) of 30 deg sweeps
        #   + 6 x 1.0 s holds (6.00 s) + 79 steps (3.95 s) return to 0 = 72.00 s.
        self.assertAlmostEqual(worst, 72.0, places=6)
        self.assertEqual(declared_timeout, 87)
        self.assertLess(worst, declared_timeout)

        # Slower configured high_speed_deg_s must automatically stretch completion timeout.
        slower_cfg = {**head_cfg, "high_speed_deg_s": 10.0}
        slower_worst = contracts.head_gesture_worst_case_duration_s(slower_cfg, bundled_deg)
        slower_timeout = contracts.head_gesture_completion_timeout_s(slower_cfg, bundled_deg)
        self.assertLess(slower_worst, slower_timeout)
        self.assertGreater(slower_timeout, declared_timeout)

    def test_default_gestures_validate_against_bundled_panther_urdf(self):
        cfg = _real_config()["plugins"]["head"]
        bundled_rad = _bundled_limits_rad()
        bundled_deg = _bundled_limits_deg()
        configured = {
            contracts.HEAD_YAW_JOINT: (
                math.radians(cfg["yaw_min_deg"]),
                math.radians(cfg["yaw_max_deg"]),
            ),
            contracts.HEAD_PITCH_JOINT: (
                math.radians(cfg["pitch_min_deg"]),
                math.radians(cfg["pitch_max_deg"]),
            ),
        }
        live_rad = {
            contracts.HEAD_YAW_JOINT: (math.radians(-19.94), math.radians(85.94)),
            contracts.HEAD_PITCH_JOINT: (math.radians(-89.95), math.radians(89.95)),
        }
        effective = contracts.intersect_joint_limits(
            contracts.HEAD_JOINTS,
            configured,
            contracts.intersect_joint_limits(contracts.HEAD_JOINTS, bundled_rad, live_rad),
        )
        current = {contracts.HEAD_YAW_JOINT: 0.0, contracts.HEAD_PITCH_JOINT: 0.0}
        for action in contracts.HEAD_GESTURE_ACTIONS:
            with self.subTest(action=action):
                waypoints, _meta = contracts.plan_head_gesture(
                    action, {}, cfg, model_limits_deg=bundled_deg
                )
                for yaw_rad, pitch_rad, _hold_s in waypoints:
                    contracts.validate_joint_target(
                        contracts.HEAD_JOINTS, [yaw_rad, pitch_rad], effective, current
                    )


class PantherHeadGesturePlanningTest(unittest.TestCase):
    def setUp(self):
        self.head_cfg = _real_config()["plugins"]["head"]

    def test_waypoints_and_signs(self):
        nod_pts, nod_meta = contracts.plan_head_gesture(
            "nod", {"cycles": 2, "nod_amplitude_deg": 15.0}, self.head_cfg
        )
        self.assertEqual(nod_meta, {"speed": "high", "cycles": 2, "amplitude_deg": 15.0})
        self.assertEqual(len(nod_pts), 4)
        # Positive pitch nods downward on Panther.
        self.assertAlmostEqual(math.degrees(nod_pts[0][1]), 15.0)
        self.assertAlmostEqual(math.degrees(nod_pts[1][1]), 0.0)
        self.assertAlmostEqual(math.degrees(nod_pts[2][1]), 15.0)
        self.assertAlmostEqual(math.degrees(nod_pts[3][1]), 0.0)

        shake_pts, shake_meta = contracts.plan_head_gesture(
            "shake", {"cycles": 2, "shake_amplitude_deg": 15.0, "speed": "low"}, self.head_cfg
        )
        self.assertEqual(shake_meta, {"speed": "low", "cycles": 2, "amplitude_deg": 15.0})
        self.assertEqual(
            [round(math.degrees(yaw), 3) for yaw, _pitch, _hold in shake_pts],
            [15.0, -15.0, 15.0, -15.0, 0.0],
        )

        scan_pts, scan_meta = contracts.plan_head_gesture(
            "scan", {"cycles": 1, "scan_amplitude_deg": 15.0, "scan_hold_s": 1.0}, self.head_cfg
        )
        self.assertEqual(
            scan_meta,
            {"speed": "high", "cycles": 1, "amplitude_deg": 15.0, "hold_s": 1.0},
        )
        self.assertEqual(
            [(round(math.degrees(y), 3), round(h, 3)) for y, _p, h in scan_pts],
            [(15.0, 1.0), (-15.0, 1.0), (0.0, 0.0)],
        )

        reset_pts, reset_meta = contracts.plan_head_gesture("reset", {}, self.head_cfg)
        self.assertEqual(reset_meta, {"speed": "low"})
        self.assertEqual(reset_pts, [(0.0, 0.0, 0.0)])

    def test_rejects_invalid_parameters(self):
        bad_calls = [
            ("tilt", {}),
            ("nod", {"cycles": 0}),
            ("nod", {"cycles": 4}),
            ("nod", {"cycles": True}),
            ("nod", {"cycles": 1.5}),
            ("nod", {"nod_amplitude_deg": 25.0}),
            ("nod", {"nod_amplitude_deg": float("nan")}),
            ("shake", {"shake_amplitude_deg": 16.0}),
            ("scan", {"scan_amplitude_deg": 16.0}),
            ("scan", {"scan_hold_s": 0.1}),
            ("scan", {"scan_hold_s": 1.1}),
            ("nod", {"speed": "turbo"}),
        ]
        for action, args in bad_calls:
            with self.subTest(action=action, args=args), self.assertRaises(ValueError):
                contracts.plan_head_gesture(action, args, self.head_cfg)

    def test_cosine_easing_peak_velocity_is_bounded(self):
        start = (0.0, 0.0)
        target = (math.radians(45.0), math.radians(-15.0))
        speed_rad_s = math.radians(20.0)
        rate_hz = 20.0
        steps, duration_s = contracts.head_gesture_segment_steps(
            start, target, speed_rad_s, rate_hz
        )
        self.assertAlmostEqual(duration_s, steps / rate_hz)
        prev = start
        max_vel = 0.0
        for index in range(1, steps + 1):
            alpha = 0.5 * (1.0 - math.cos(math.pi * index / steps))
            pos = (
                start[0] + (target[0] - start[0]) * alpha,
                start[1] + (target[1] - start[1]) * alpha,
            )
            vel = max(abs(pos[0] - prev[0]), abs(pos[1] - prev[1])) * rate_hz
            max_vel = max(max_vel, vel)
            prev = pos
        self.assertLessEqual(max_vel, speed_rad_s + 1e-9)
        self.assertAlmostEqual(prev[0], target[0])
        self.assertAlmostEqual(prev[1], target[1])


class PantherHeadGestureRuntimeTest(unittest.TestCase):
    def test_preflight_checks_and_invalid_call_preserves_active_motion(self):
        device, _ = _make_device(ready_for_motion=False)
        with self.assertRaisesRegex(RuntimeError, "fresh joint and hardware state"):
            device.head_gesture({"action": "nod"})

        device, _ = _make_device(controller_state="inactive")
        with self.assertRaisesRegex(RuntimeError, "head_forward_position_controller"):
            device.head_gesture({"action": "nod"})

        device, _ = _make_device(
            live_limits_deg={"joint_head0": (-90.0, 90.0), "joint_head1": (-86.0, 10.0)}
        )
        sentinel_stop = threading.Event()
        device._head_active = {"action_id": "keep-me", "stop": sentinel_stop}
        with self.assertRaisesRegex(ValueError, "outside URDF limit"):
            device.head_gesture({"action": "nod", "nod_amplitude_deg": 15.0})
        self.assertFalse(sentinel_stop.is_set())
        self.assertEqual(device._head_active["action_id"], "keep-me")

        # Missing live URDF limits must raise RuntimeError (-32603 not-ready),
        # not ValueError (-32602 invalid params), matching head info.
        device_no_urdf, _ = _make_device()
        device_no_urdf._joint_limits = {}
        with self.assertRaisesRegex(RuntimeError, "live URDF limits are required for:"):
            device_no_urdf.head({"action": "look", "yaw_deg": 0.0, "pitch_deg": 0.0})
        with self.assertRaisesRegex(RuntimeError, "live URDF limits are required for:"):
            device_no_urdf.head_gesture({"action": "nod"})

    def test_rejects_out_of_limit_starting_pose_without_publishing_or_disrupting_active_motion(self):
        for case, current_deg, live_limits_deg in (
            ("exceeds_configured_yaw", (100.0, 0.0), {"joint_head0": (-120.0, 120.0), "joint_head1": (-86.0, 20.0)}),
            ("exceeds_live_urdf_pitch", (0.0, 18.0), {"joint_head0": (-90.0, 90.0), "joint_head1": (-86.0, 15.0)}),
        ):
            with self.subTest(case=case):
                device, published = _make_device(
                    current_deg=current_deg,
                    live_limits_deg=live_limits_deg,
                )
                sentinel_stop = threading.Event()
                device._head_active = {"action_id": "keep-active", "stop": sentinel_stop}
                with self.assertRaisesRegex(ValueError, "outside URDF limit"):
                    device.head_gesture({"action": "nod", "nod_amplitude_deg": 10.0})
                self.assertEqual(published, [])
                self.assertFalse(sentinel_stop.is_set())
                self.assertEqual(device._head_active["action_id"], "keep-active")

    def test_nod_executes_smoothly_and_notifies_completion(self):
        device, published = _make_device(current_deg=(5.0, 0.0))
        done = threading.Event()
        completions = []

        def on_complete(action_id, status, result, tool):
            completions.append((action_id, status, result, tool))
            done.set()

        with patch.dict(sys.modules, _fake_ros_modules()), patch.object(
            device_module, "_notify_completion", side_effect=on_complete
        ):
            started = device.head_gesture(
                {"action": "nod", "cycles": 1, "nod_amplitude_deg": 10.0, "speed": "high"}
            )
            device.head_gesture_response_sent(started["action_id"])
            self.assertEqual(started["state"], "queued")
            self.assertEqual(started["waypoints"], 2)
            self.assertGreater(started["estimated_duration_s"], 0.0)
            self.assertNotIn("expected_duration_s", started)
            self.assertTrue(done.wait(3.0))

        self.assertEqual(len(completions), 1)
        action_id, status, result, tool = completions[0]
        self.assertEqual(action_id, started["action_id"])
        self.assertEqual(status, "completed")
        self.assertEqual(tool, "head_gesture")
        self.assertEqual(result["completed_waypoints"], 2)
        self.assertIsNone(device._head_active)
        self.assertGreater(len(published), 2)
        self.assertAlmostEqual(published[-1][0], 0.0, places=5)
        self.assertAlmostEqual(published[-1][1], 0.0, places=5)

    def test_stop_cancels_during_scan_hold_and_returns_idle(self):
        device, _ = _make_device(
            head_cfg={"high_speed_deg_s": 500.0, "publish_rate_hz": 200.0}
        )
        done = threading.Event()
        completions = []

        def on_complete(action_id, status, result, tool):
            completions.append((action_id, status, result, tool))
            done.set()

        with patch.dict(sys.modules, _fake_ros_modules()), patch.object(
            device_module, "_notify_completion", side_effect=on_complete
        ):
            plugin = plugins.ActuatorPlugin(
                device, "head_gesture", "test", {}, device.head_gesture
            )
            started = plugin.dispatch(
                "scan",
                {"cycles": 2, "scan_amplitude_deg": 15.0, "scan_hold_s": 0.9, "speed": "high"},
            )
            plugin.response_sent(started["action_id"])
            self.assertEqual(started["state"], "queued")
            time.sleep(0.15)
            info = plugin.dispatch("info", {})
            self.assertEqual(info["state"], "moving")
            self.assertEqual(info["active"]["action_id"], started["action_id"])

            self.assertIsNone(plugin.stop())
            stopped = plugin.dispatch("info", {})
            self.assertEqual(stopped["state"], "ready")
            self.assertTrue(done.wait(2.0))

        self.assertEqual(completions[0][1], "cancelled")
        self.assertEqual(completions[0][3], "head_gesture")
        self.assertIsNone(device._head_active)
        self.assertEqual(plugin.dispatch("stop", {})["state"], "idle")

    def test_head_and_head_gesture_arbitrate_shared_head_resource(self):
        device, _ = _make_device(
            head_cfg={"high_speed_deg_s": 20.0, "publish_rate_hz": 100.0}
        )
        events = []

        def on_complete(action_id, status, result, tool):
            events.append((action_id, status, tool))

        with patch.dict(sys.modules, _fake_ros_modules()), patch.object(
            device_module, "_notify_completion", side_effect=on_complete
        ):
            g1 = device.head_gesture(
                {"action": "shake", "cycles": 3, "shake_amplitude_deg": 15.0, "speed": "low"}
            )
            device.head_gesture_response_sent(g1["action_id"])
            time.sleep(0.05)
            h1 = device.head({"action": "look", "yaw_deg": 10.0, "pitch_deg": 0.0, "speed": "high"})
            time.sleep(0.05)
            device.head({"action": "stop"})

        statuses = {aid: (status, tool) for aid, status, tool in events}
        self.assertEqual(statuses[g1["action_id"]], ("cancelled", "head_gesture"))
        self.assertIn(h1["action_id"], statuses)

    def test_runtime_aborts_when_joint_states_go_stale(self):
        device, _ = _make_device(
            head_cfg={"high_speed_deg_s": 20.0, "publish_rate_hz": 100.0}
        )
        done = threading.Event()
        completions = []

        def on_complete(action_id, status, result, tool):
            completions.append((action_id, status, result, tool))
            done.set()

        with patch.dict(sys.modules, _fake_ros_modules()), patch.object(
            device_module, "_notify_completion", side_effect=on_complete
        ):
            started = device.head_gesture(
                {"action": "shake", "cycles": 2, "shake_amplitude_deg": 15.0, "speed": "low"}
            )
            device.head_gesture_response_sent(started["action_id"])
            time.sleep(0.04)
            joint_msg, _ = device._cache["joints"]
            device._cache["joints"] = (joint_msg, time.monotonic() - 10.0)
            self.assertTrue(done.wait(2.0))

        self.assertEqual(completions[0][1], "error")
        self.assertIn("/joint_states", completions[0][2]["error"])

    def test_runtime_aborts_when_controller_becomes_inactive(self):
        device, _ = _make_device(
            head_cfg={"high_speed_deg_s": 20.0, "publish_rate_hz": 100.0}
        )
        done = threading.Event()
        completions = []

        def on_complete(action_id, status, result, tool):
            completions.append((action_id, status, result, tool))
            done.set()

        with patch.dict(sys.modules, _fake_ros_modules()), patch.object(
            device_module, "_notify_completion", side_effect=on_complete
        ):
            started = device.head_gesture(
                {"action": "shake", "cycles": 2, "shake_amplitude_deg": 15.0, "speed": "low"}
            )
            device.head_gesture_response_sent(started["action_id"])
            time.sleep(0.04)
            device._cache["controllers"] = (
                {"head_forward_position_controller": "inactive"},
                time.monotonic(),
            )
            self.assertTrue(done.wait(2.0))

        self.assertEqual(completions[0][1], "error")
        self.assertIn("head_forward_position_controller", completions[0][2]["error"])

    def test_runtime_aborts_when_controller_cache_is_stale_or_missing(self):
        for case, stale_entry in (
            ("stale", ({"head_forward_position_controller": "active"}, time.monotonic() - 10.0)),
            ("missing", None),
        ):
            with self.subTest(case=case):
                device, _ = _make_device(
                    head_cfg={"high_speed_deg_s": 20.0, "publish_rate_hz": 100.0}
                )
                done = threading.Event()
                completions = []

                def on_complete(action_id, status, result, tool):
                    completions.append((action_id, status, result, tool))
                    done.set()

                with patch.dict(sys.modules, _fake_ros_modules()), patch.object(
                    device_module, "_notify_completion", side_effect=on_complete
                ):
                    started = device.head_gesture(
                        {"action": "shake", "cycles": 2, "shake_amplitude_deg": 15.0, "speed": "low"}
                    )
                    device.head_gesture_response_sent(started["action_id"])
                    time.sleep(0.04)
                    if stale_entry is None:
                        device._cache.pop("controllers", None)
                    else:
                        device._cache["controllers"] = stale_entry
                    self.assertTrue(done.wait(2.0))

                self.assertEqual(completions[0][1], "error")
                self.assertIn("controller_manager", completions[0][2]["error"])

        # A single missed 1 Hz poll cycle (2.5 s cache age) must NOT abort a healthy gesture.
        device_ok, _ = _make_device(
            head_cfg={"low_speed_deg_s": 500.0, "high_speed_deg_s": 500.0, "publish_rate_hz": 500.0}
        )
        done_ok = threading.Event()
        completions_ok = []
        with patch.dict(sys.modules, _fake_ros_modules()), patch.object(
            device_module, "_notify_completion", side_effect=lambda *a: (completions_ok.append(a), done_ok.set())
        ):
            device_ok._cache["controllers"] = (
                {"head_forward_position_controller": "active"},
                time.monotonic() - 2.5,
            )
            started_ok = device_ok.head_gesture({"action": "reset"})
            device_ok.head_gesture_response_sent(started_ok["action_id"])
            self.assertTrue(done_ok.wait(2.0))
        self.assertEqual(completions_ok[0][1], "completed")

    def test_concurrent_head_and_head_gesture_starts_never_overlap(self):
        device, _ = _make_device(
            head_cfg={"high_speed_deg_s": 30.0, "low_speed_deg_s": 20.0, "publish_rate_hz": 100.0}
        )
        running_threads = set()
        overlap_detected = False
        track_lock = threading.Lock()
        events = []

        orig_run_head = device._run_head_motion
        orig_run_gesture = device._run_head_gesture

        def tracked_head(*args):
            nonlocal overlap_detected
            tid = threading.get_ident()
            with track_lock:
                if running_threads:
                    overlap_detected = True
                running_threads.add(tid)
            try:
                orig_run_head(*args)
            finally:
                with track_lock:
                    running_threads.discard(tid)

        def tracked_gesture(*args):
            nonlocal overlap_detected
            tid = threading.get_ident()
            with track_lock:
                if running_threads:
                    overlap_detected = True
                running_threads.add(tid)
            try:
                orig_run_gesture(*args)
            finally:
                with track_lock:
                    running_threads.discard(tid)

        device._run_head_motion = tracked_head
        device._run_head_gesture = tracked_gesture

        with patch.dict(sys.modules, _fake_ros_modules()), patch.object(
            device_module, "_notify_completion", side_effect=lambda *a: events.append(a)
        ):
            for _ in range(5):
                barrier = threading.Barrier(2)
                results = []
                errors = []

                def call_head():
                    try:
                        barrier.wait(timeout=2.0)
                        results.append(device.head({"action": "look", "yaw_deg": 20.0, "pitch_deg": 0.0}))
                    except Exception as exc:
                        errors.append(exc)

                def call_gesture():
                    try:
                        barrier.wait(timeout=2.0)
                        res = device.head_gesture({"action": "nod", "cycles": 1, "nod_amplitude_deg": 10.0})
                        device.head_gesture_response_sent(res["action_id"])
                        results.append(res)
                    except Exception as exc:
                        errors.append(exc)

                t1 = threading.Thread(target=call_head)
                t2 = threading.Thread(target=call_gesture)
                t1.start()
                t2.start()
                t1.join(timeout=5.0)
                t2.join(timeout=5.0)
                self.assertEqual(errors, [])
                self.assertEqual(len(results), 2)
                device.head({"action": "stop"})

        self.assertFalse(overlap_detected)
        self.assertIsNone(device._head_active)

    def test_replacement_refused_when_previous_worker_still_stopping(self):
        device, _ = _make_device()
        sentinel_stop = threading.Event()
        device._head_active = {"action_id": "stuck", "stop": sentinel_stop}
        with patch.object(
            device,
            "_stop_head",
            return_value={"state": "stopping", "stopped": True, "action_id": "stuck"},
        ):
            with self.assertRaisesRegex(RuntimeError, "still stopping"):
                device.head_gesture({"action": "nod"})
            with self.assertRaisesRegex(RuntimeError, "still stopping"):
                device.head({"action": "look", "yaw_deg": 10.0, "pitch_deg": 0.0})
        self.assertEqual(device._head_active["action_id"], "stuck")

    def test_reset_always_runs_at_low_speed_even_when_speed_arg_is_high(self):
        cfg = _real_config()["plugins"]["head"]
        pts, meta = contracts.plan_head_gesture("reset", {"speed": "high"}, cfg)
        self.assertEqual(meta, {"speed": "low"})
        self.assertEqual(pts, [(0.0, 0.0, 0.0)])

        device, _ = _make_device()
        done = threading.Event()
        completions = []
        with patch.dict(sys.modules, _fake_ros_modules()), patch.object(
            device_module, "_notify_completion", side_effect=lambda *a: (completions.append(a), done.set())
        ):
            started = device.head_gesture({"action": "reset", "speed": "high"})
            device.head_gesture_response_sent(started["action_id"])
            self.assertEqual(started["speed"], "low")
            self.assertTrue(done.wait(2.0))
        self.assertEqual(completions[0][1], "completed")
        self.assertEqual(completions[0][2]["speed"], "low")

    def test_three_speed_tiers_and_cancel_action(self):
        cfg = _real_config()["plugins"]["head"]
        self.assertEqual(
            contracts.head_gesture_speeds_deg_s(cfg),
            {"low": 6.0, "medium": 12.0, "high": 20.0},
        )
        device, _ = _make_device(
            head_cfg={"high_speed_deg_s": 200.0, "publish_rate_hz": 200.0}
        )
        done = threading.Event()
        completions = []

        def on_complete(action_id, status, result, tool):
            completions.append((action_id, status, result, tool))
            done.set()

        with patch.dict(sys.modules, _fake_ros_modules()), patch.object(
            device_module, "_notify_completion", side_effect=on_complete
        ):
            med = device.head_gesture({"action": "nod", "cycles": 1, "speed": "medium"})
            device.head_gesture_response_sent(med["action_id"])
            self.assertEqual(med["speed"], "medium")
            self.assertAlmostEqual(med["speed_deg_s"], 120.0)
            self.assertTrue(done.wait(3.0))
            self.assertEqual(completions[-1][1], "completed")

            done.clear()
            scan = device.head_gesture({"action": "scan", "cycles": 3, "scan_hold_s": 1.0, "speed": "low"})
            device.head_gesture_response_sent(scan["action_id"])
            self.assertAlmostEqual(scan["speed_deg_s"], 60.0)
            time.sleep(0.05)
            cancelled = device.head_gesture({"action": "cancel"})
            self.assertEqual(cancelled["state"], "idle")
            self.assertTrue(done.wait(2.0))
            self.assertEqual(completions[-1][1], "cancelled")

    def test_scan_hold_elapses_before_advancing_and_completing(self):
        device, published = _make_device(
            head_cfg={"high_speed_deg_s": 2000.0, "publish_rate_hz": 500.0}
        )
        done = threading.Event()
        completions = []

        def on_complete(action_id, status, result, tool):
            completions.append((action_id, status, result, tool))
            done.set()

        hold_s = 0.25
        with patch.dict(sys.modules, _fake_ros_modules()), patch.object(
            device_module, "_notify_completion", side_effect=on_complete
        ):
            t0 = time.monotonic()
            started = device.head_gesture(
                {"action": "scan", "cycles": 1, "scan_amplitude_deg": 10.0, "scan_hold_s": hold_s}
            )
            device.head_gesture_response_sent(started["action_id"])
            self.assertTrue(done.wait(3.0))
            elapsed = time.monotonic() - t0

        self.assertEqual(completions[0][1], "completed")
        self.assertEqual(completions[0][2]["completed_waypoints"], 3)
        # Two held waypoints (left + right), each waiting hold_s.
        self.assertGreaterEqual(elapsed, 2 * hold_s * 0.85)
        self.assertGreater(len(published), 2)

    def test_failed_thread_start_does_not_wedge_head_or_head_gesture(self):
        device, _ = _make_device()
        done = threading.Event()
        completions = []

        def on_complete(action_id, status, result, tool):
            completions.append((action_id, status, result, tool))
            done.set()

        with patch.dict(sys.modules, _fake_ros_modules()), patch.object(
            device_module, "_notify_completion", side_effect=on_complete
        ):
            with patch.object(
                threading.Thread, "start", side_effect=RuntimeError("can't start new thread")
            ):
                with self.assertRaisesRegex(RuntimeError, "can't start new thread"):
                    device.head_gesture({"action": "nod", "cycles": 1})

            # State must be rolled back cleanly so stop and subsequent head commands work.
            self.assertIsNone(device._head_active)
            self.assertEqual(device.head({"action": "stop"})["state"], "idle")

            started = device.head_gesture({"action": "reset"})
            device.head_gesture_response_sent(started["action_id"])
            self.assertTrue(done.wait(2.0))
            self.assertEqual(completions[0][1], "completed")

            head_res = device.head({"action": "home"})
            self.assertEqual(head_res["state"], "queued")
            self.assertEqual(device.head({"action": "stop"})["state"], "idle")

    def test_acp_completion_waits_for_mcp_response_write_via_make_handler(self):
        # Fast one-step reset finishes before the HTTP response write completes;
        # the completion gate must hold _notify_completion until make_handler
        # finishes writing the MCP reply and calls action_response_sent().
        device, published = _make_device(
            head_cfg={"low_speed_deg_s": 500.0, "high_speed_deg_s": 500.0, "publish_rate_hz": 500.0},
            current_deg=(0.0, 0.0),
        )
        plugin = plugins.build_plugins(
            {"plugins": {"head": device._cfg["plugins"]["head"], "head_gesture": {"enabled": True}}},
            "test",
            device,
        )
        bundle = DriverBundle([p for p in plugin if p.name == "head_gesture"])

        write_entered = threading.Event()
        allow_write = threading.Event()
        notified = threading.Event()
        completions = []

        def on_complete(action_id, status, result, tool):
            completions.append((action_id, status, result, tool))
            notified.set()

        base_handler = make_handler(lambda: bundle, "panther-test", "unixai-panther-driver")

        class GatedHandler(base_handler):
            def send_json(self, code, data):
                write_entered.set()
                allow_write.wait(timeout=3.0)
                super().send_json(code, data)

            def log_message(self, format, *args):
                pass

        server = ThreadingHTTPServer(("127.0.0.1", 0), GatedHandler)
        port = server.server_address[1]
        server_thread = threading.Thread(target=server.serve_forever, daemon=True)
        server_thread.start()
        self.addCleanup(server.server_close)
        self.addCleanup(lambda: (server.shutdown(), server_thread.join(timeout=2.0)))

        rpc_body = json.dumps({
            "jsonrpc": "2.0",
            "id": 1,
            "method": "tools/call",
            "params": {"name": "head_gesture", "arguments": {"action": "reset"}},
        }).encode("utf-8")

        http_reply = {}

        def send_request():
            req = urllib.request.Request(
                f"http://127.0.0.1:{port}/mcp",
                data=rpc_body,
                headers={"Content-Type": "application/json"},
                method="POST",
            )
            with urllib.request.urlopen(req, timeout=5.0) as resp:
                http_reply["body"] = json.loads(resp.read().decode("utf-8"))

        with patch.dict(sys.modules, _fake_ros_modules()), patch.object(
            device_module, "_notify_completion", side_effect=on_complete
        ):
            client_thread = threading.Thread(target=send_request, daemon=True)
            client_thread.start()

            self.assertTrue(write_entered.wait(timeout=2.0))
            # Wait for the fast 1-step reset worker to finish publishing and clear _head_active.
            deadline = time.monotonic() + 2.0
            while time.monotonic() < deadline and (not published or device._head_active is not None):
                time.sleep(0.01)
            self.assertGreaterEqual(len(published), 1)
            self.assertIsNone(device._head_active)

            # Worker has completed, but HTTP reply has NOT been written yet -> ACP must be held!
            self.assertFalse(notified.wait(timeout=0.15))
            self.assertEqual(completions, [])

            # Release HTTP response write -> make_handler fires action_response_sent -> ACP fires!
            allow_write.set()
            client_thread.join(timeout=3.0)
            self.assertTrue(notified.wait(timeout=2.0))

        payload = json.loads(http_reply["body"]["result"]["content"][0]["text"])
        self.assertEqual(payload["state"], "queued")
        self.assertIsInstance(payload["action_id"], str)
        self.assertEqual(len(completions), 1)
        self.assertEqual(completions[0][0], payload["action_id"])
        self.assertEqual(completions[0][1], "completed")
        self.assertEqual(completions[0][3], "head_gesture")

    def test_preflight_rejects_waypoint_beyond_bundled_urdf_when_live_is_wider(self):
        # Even if live /robot_description reports wider +-90 deg yaw bounds,
        # the bundled vendor URDF (joint_head0: [-20.0, 84.9] deg) must remain binding.
        device, published = _make_device(
            live_limits_deg={"joint_head0": (-90.0, 90.0), "joint_head1": (-86.0, 20.0)}
        )
        with self.assertRaisesRegex(ValueError, "outside URDF limit"):
            device.head({"action": "look", "yaw_deg": -25.0, "pitch_deg": 0.0})
        self.assertEqual(published, [])

        device_oob_start, published2 = _make_device(
            current_deg=(-25.0, 0.0),
            live_limits_deg={"joint_head0": (-90.0, 90.0), "joint_head1": (-86.0, 20.0)},
        )
        with self.assertRaisesRegex(ValueError, "outside URDF limit"):
            device_oob_start.head_gesture({"action": "nod"})
        self.assertEqual(published2, [])

    def test_stop_preserves_response_gate_barrier_until_mcp_reply_sent(self):
        device, _ = _make_device(
            head_cfg={"low_speed_deg_s": 500.0, "high_speed_deg_s": 500.0, "publish_rate_hz": 500.0}
        )
        notified = threading.Event()
        completions = []
        stop_result = {}

        def on_complete(action_id, status, result, tool):
            completions.append((action_id, status, result, tool))
            notified.set()

        with patch.dict(sys.modules, _fake_ros_modules()), patch.object(
            device_module, "_notify_completion", side_effect=on_complete
        ):
            # Start without releasing the response gate (simulating stop racing send_json).
            started = device.head_gesture({"action": "scan", "cycles": 3, "scan_hold_s": 1.0})
            stopper = threading.Thread(
                target=lambda: stop_result.update(device.head_gesture({"action": "stop"})),
                daemon=True,
            )
            stopper.start()
            # Cancelled completion must stay held until response_sent releases the gate.
            self.assertFalse(notified.wait(timeout=0.15))
            self.assertEqual(completions, [])
            self.assertTrue(stopper.is_alive())

            device.head_gesture_response_sent(started["action_id"])
            self.assertTrue(notified.wait(timeout=1.0))
            stopper.join(timeout=1.0)

        self.assertEqual(stop_result["state"], "idle")
        self.assertEqual(completions[0][0], started["action_id"])
        self.assertEqual(completions[0][1], "cancelled")
        self.assertEqual(completions[0][3], "head_gesture")

    def test_client_supplied_action_id_is_ignored_to_avoid_gate_collision(self):
        device, _ = _make_device()
        done = threading.Event()

        with patch.dict(sys.modules, _fake_ros_modules()), patch.object(
            device_module, "_notify_completion", side_effect=lambda *a: done.set()
        ):
            r1 = device.head_gesture({"action": "reset", "action_id": "dup"})
            device.head_gesture_response_sent(r1["action_id"])
            self.assertTrue(done.wait(2.0))
            done.clear()
            r2 = device.head_gesture({"action": "reset", "action_id": "dup"})
            device.head_gesture_response_sent(r2["action_id"])
            self.assertTrue(done.wait(2.0))

        self.assertNotEqual(r1["action_id"], "dup")
        self.assertNotEqual(r2["action_id"], "dup")
        self.assertNotEqual(r1["action_id"], r2["action_id"])

    def test_build_plugins_falls_back_on_misconfigured_head_config(self):
        class FakeDevice:
            topics = {}

            def schema_joint_limits_deg(self):
                return _bundled_limits_deg()

            def __getattr__(self, _name):
                return lambda *_args, **_kwargs: None

        bad_cases = (
            ("missing_home_pose", {"enabled": True, "low_speed_deg_s": 10.0, "high_speed_deg_s": 20.0}),
            ("non_positive_speed", {
                "enabled": True, "low_speed_deg_s": 10.0, "high_speed_deg_s": 0.0,
                "home_pose_deg": {"yaw_deg": 0.0, "pitch_deg": 0.0},
            }),
            ("non_overlapping_limits", {
                "enabled": True, "yaw_min_deg": 90.0, "yaw_max_deg": 90.0,
                "home_pose_deg": {"yaw_deg": 0.0, "pitch_deg": 0.0},
            }),
            ("non_numeric_yaw", {
                "enabled": True, "yaw_min_deg": "bad",
                "home_pose_deg": {"yaw_deg": 0.0, "pitch_deg": 0.0},
            }),
        )
        for name, bad_head in bad_cases:
            with self.subTest(case=name):
                built = plugins.build_plugins(
                    {"plugins": {"head": bad_head, "head_gesture": {"enabled": True}}},
                    "test",
                    FakeDevice(),
                )
                names = {p.name for p in built}
                self.assertEqual(names, {"head", "head_gesture"})
                gesture = next(p for p in built if p.name == "head_gesture")
                tool = gesture.get_tool()
                self.assertEqual(tool["inputSchema"]["x-completion"]["timeout"], 120)
                self.assertEqual(tool["inputSchema"]["properties"]["shake_amplitude_deg"]["default"], 15.0)

    def test_late_response_sent_after_gate_timeout_is_clean_noop(self):
        device, _ = _make_device(
            head_cfg={"high_speed_deg_s": 500.0, "publish_rate_hz": 500.0}
        )
        done = threading.Event()
        completions = []
        with patch.dict(sys.modules, _fake_ros_modules()), patch.object(
            device_module, "HEAD_GESTURE_RESPONSE_BARRIER_S", 0.05
        ), patch.object(
            device_module,
            "_notify_completion",
            side_effect=lambda *a: (completions.append(a), done.set()),
        ):
            started = device.head_gesture({"action": "reset"})
            self.assertTrue(done.wait(2.0))
            self.assertEqual(completions[0][1], "completed")
            # Late response_sent after wait() timed out must not raise or resurrect the entry.
            device.head_gesture_response_sent(started["action_id"])
            self.assertNotIn(str(started["action_id"]), device._head_gesture_gate._events)


if __name__ == "__main__":
    unittest.main()
