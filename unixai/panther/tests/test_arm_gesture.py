"""Offline unit tests for Panther's arm_gesture semantic actuator card."""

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

import arm_gesture
import contracts
import device as device_module
import plugins
from common.snapshot_archive import AdmittedAction, CompletionGate
from common.vendor_runtime import DriverBundle, make_handler


def _real_config() -> dict:
    return yaml.safe_load((DRIVER / "config.yaml").read_text(encoding="utf-8"))


def _bundled_limits_rad() -> dict[str, tuple[float, float]]:
    return contracts.parse_joint_limits(
        (DRIVER / "resource" / "panther.urdf").read_text(encoding="utf-8")
    )


def _bundled_limits_deg() -> dict[str, tuple[float, float]]:
    return {
        name: (math.degrees(lo), math.degrees(hi))
        for name, (lo, hi) in _bundled_limits_rad().items()
    }


def _fake_ros_trajectory_modules():
    builtin_interfaces = ModuleType("builtin_interfaces")
    builtin_interfaces_msg = ModuleType("builtin_interfaces.msg")

    class Duration:
        def __init__(self, sec=0, nanosec=0):
            self.sec = sec
            self.nanosec = nanosec

    builtin_interfaces_msg.Duration = Duration
    builtin_interfaces.msg = builtin_interfaces_msg

    control_msgs = ModuleType("control_msgs")
    control_msgs_action = ModuleType("control_msgs.action")

    class FollowJointTrajectory:
        class Goal:
            def __init__(self):
                self.trajectory = None

    control_msgs_action.FollowJointTrajectory = FollowJointTrajectory
    control_msgs.action = control_msgs_action

    trajectory_msgs = ModuleType("trajectory_msgs")
    trajectory_msgs_msg = ModuleType("trajectory_msgs.msg")

    class JointTrajectory:
        def __init__(self):
            self.joint_names = []
            self.points = []

    class JointTrajectoryPoint:
        def __init__(self):
            self.positions = []
            self.time_from_start = None

    trajectory_msgs_msg.JointTrajectory = JointTrajectory
    trajectory_msgs_msg.JointTrajectoryPoint = JointTrajectoryPoint
    trajectory_msgs.msg = trajectory_msgs_msg

    return {
        "builtin_interfaces": builtin_interfaces,
        "builtin_interfaces.msg": builtin_interfaces_msg,
        "control_msgs": control_msgs,
        "control_msgs.action": control_msgs_action,
        "trajectory_msgs": trajectory_msgs,
        "trajectory_msgs.msg": trajectory_msgs_msg,
    }


class _ImmediateFuture:
    def __init__(self, value=None, event: threading.Event | None = None):
        self.value = value
        self.event = event


class _FakeGoalHandle:
    def __init__(
        self,
        *,
        accepted: bool = True,
        error_code: int = 0,
        error_string: str = "",
        block_event: threading.Event | None = None,
    ):
        self.accepted = accepted
        self.error_code = error_code
        self.error_string = error_string
        self.block_event = block_event
        self.cancelled = False
        self.result_started = threading.Event()

    def cancel_goal_async(self):
        self.cancelled = True
        if self.block_event is not None:
            self.block_event.set()
        return _ImmediateFuture(True)

    def get_result_async(self):
        self.result_started.set()
        wrapped = SimpleNamespace(
            status=5 if self.cancelled else 4,
            result=SimpleNamespace(
                error_code=self.error_code,
                error_string=self.error_string,
            ),
        )
        return _ImmediateFuture(wrapped, event=self.block_event)


class _FakeArmActionClient:
    def __init__(self, side: str, sent_goals: list, *, server_ready: bool = True, handle_factory=None):
        self.side = side
        self.sent_goals = sent_goals
        self.server_ready = server_ready
        self.handle_factory = handle_factory

    def wait_for_server(self, timeout_sec=3.0):
        del timeout_sec
        return self.server_ready

    def send_goal_async(self, goal):
        point = goal.trajectory.points[0]
        dur = point.time_from_start.sec + point.time_from_start.nanosec / 1_000_000_000.0
        self.sent_goals.append(
            {
                "side": self.side,
                "joint_names": list(goal.trajectory.joint_names),
                "positions": list(point.positions),
                "duration_s": dur,
            }
        )
        handle = self.handle_factory(self.side, len(self.sent_goals)) if self.handle_factory else _FakeGoalHandle()
        return _ImmediateFuture(handle)


def _make_device(
    *,
    arm_cfg_override: dict | None = None,
    current_left_deg: list[float] | None = None,
    current_right_deg: list[float] | None = None,
    ready_for_motion: bool = True,
    controllers: dict[str, str] | None = None,
    live_limits_rad: dict[str, tuple[float, float]] | None = None,
    server_ready: bool = True,
    handle_factory=None,
    switch_side_effect=None,
):
    device = object.__new__(device_module.PantherDevice)
    real_cfg = _real_config()
    arm_cfg = dict(real_cfg["plugins"]["arm_control"])
    if arm_cfg_override:
        arm_cfg.update(arm_cfg_override)
    device._cfg = {
        "plugins": {
            "arm_control": arm_cfg,
            "arm_gesture": {"enabled": True},
        }
    }
    device._lock = threading.RLock()
    device._arm_lock = threading.RLock()
    device._arm_active = None
    device._arm_gesture_gate = CompletionGate()
    device._teleop_active = False
    device._teleop_grippers_owned = False
    device._closed = False

    bundled = _bundled_limits_rad()
    device._model_joint_limits = dict(bundled)
    device._joint_limits = dict(bundled) if live_limits_rad is None else dict(live_limits_rad)

    left_deg = current_left_deg if current_left_deg is not None else [0.0] * 8
    right_deg = current_right_deg if current_right_deg is not None else [0.0] * 8
    now = time.monotonic()
    joint_msg = SimpleNamespace(
        name=[*contracts.LEFT_ARM_JOINTS, *contracts.RIGHT_ARM_JOINTS],
        position=[math.radians(v) for v in (*left_deg, *right_deg)],
    )
    ctrl_states = controllers or {
        "dual_arm_forward_position_controller": "active",
        "left_arm_joint_trajectory_position_controller": "inactive",
        "right_arm_joint_trajectory_position_controller": "inactive",
    }
    device._cache = {
        "joints": (joint_msg, now),
        "controllers": (dict(ctrl_states), now),
    }

    ready_flag = {"ready": ready_for_motion}
    device.robot_state = lambda: {"ready_for_motion": ready_flag["ready"]}
    device.controller_states = lambda max_cache_age_s=2.0: dict(device._cache["controllers"][0])

    switches: list[tuple[list[str], list[str]]] = []

    def _switch(activate, deactivate):
        if switch_side_effect is not None:
            switch_side_effect(activate, deactivate)
        switches.append((list(activate), list(deactivate)))
        state_map = dict(device._cache["controllers"][0])
        for name in activate:
            state_map[name] = "active"
        for name in deactivate:
            state_map[name] = "inactive"
        device._cache["controllers"] = (state_map, time.monotonic())

    device._switch_controllers_exact = _switch

    def _wait_future(future, timeout_s):
        if future.event is not None:
            future.event.wait(timeout=timeout_s)
        return future.value

    device._wait_future = _wait_future

    sent_goals: list[dict] = []
    device._arm_actions = {
        "left": _FakeArmActionClient("left", sent_goals, server_ready=server_ready, handle_factory=handle_factory),
        "right": _FakeArmActionClient("right", sent_goals, server_ready=server_ready, handle_factory=handle_factory),
    }
    return device, sent_goals, switches, ready_flag


class PantherArmGestureSchemaAndPlanningTest(unittest.TestCase):
    def test_schema_manifest_and_mcp_discovery(self):
        cfg = _real_config()
        self.assertTrue(cfg["plugins"]["arm_gesture"]["enabled"])
        driver_yaml = yaml.safe_load((DRIVER / "driver.yaml").read_text(encoding="utf-8"))
        self.assertIn({"name": "arm_gesture", "type": "actuator"}, driver_yaml["cards"])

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
                    "arm_control": cfg["plugins"]["arm_control"],
                    "arm_gesture": cfg["plugins"]["arm_gesture"],
                }
            },
            "test",
            FakeDevice(),
        )
        bundle = DriverBundle(built)
        tools = {tool["name"]: tool for tool in bundle.get_all_tools()}
        self.assertIn("arm_gesture", tools)

        tool = tools["arm_gesture"]
        encoded = json.dumps(tool, allow_nan=False)
        self.assertIsNone(re.search(r"[\u4e00-\u9fff]", encoded))
        self.assertEqual(tool["type"], "actuator")
        self.assertFalse(tool["multiInstance"])

        schema = tool["inputSchema"]
        self.assertEqual(
            schema["properties"]["action"]["enum"],
            ["start", "info", "wave", "welcome", "raise", "handshake", "reset", "stop_move", "stop"],
        )
        self.assertIn("stop_move", schema["x-action-params"])
        self.assertNotIn("cancel", schema["properties"]["action"]["enum"])
        self.assertEqual(schema["x-resource"], ["arm_l", "arm_r"])
        self.assertEqual(
            schema["x-completion"]["actions"],
            ["wave", "welcome", "raise", "handshake", "reset"],
        )
        self.assertEqual(
            schema["x-hooks"],
            {
                "on_interrupt_motion": {"action": "stop"},
                "on_interrupt_all": {"action": "stop"},
            },
        )
        self.assertFalse(schema["additionalProperties"])

    def test_arm_gesture_skipped_when_arm_control_disabled(self):
        class FakeDevice:
            topics = {}

            def schema_joint_limits_deg(self):
                return _bundled_limits_deg()

            def __getattr__(self, _name):
                return lambda *_args, **_kwargs: None

        built = plugins.build_plugins(
            {"plugins": {"arm_control": {"enabled": False}, "arm_gesture": {"enabled": True}}},
            "test",
            FakeDevice(),
        )
        self.assertNotIn("arm_gesture", {p.name for p in built})

    def test_build_plugins_falls_back_on_misconfigured_arm_control_config(self):
        class FakeDevice:
            topics = {}

            def schema_joint_limits_deg(self):
                return _bundled_limits_deg()

            def __getattr__(self, _name):
                return lambda *_args, **_kwargs: None

        bad_cases = (
            ("missing_home_pose", {"enabled": True, "max_duration_s": 20.0, "max_speed_deg_s": 30.0}),
            (
                "non_positive_speed",
                {
                    "enabled": True,
                    "max_duration_s": 20.0,
                    "max_speed_deg_s": 0.0,
                    "home_pose_deg": {name: 0.0 for name in (*contracts.LEFT_ARM_JOINTS, *contracts.RIGHT_ARM_JOINTS)},
                },
            ),
            (
                "incomplete_home_pose",
                {
                    "enabled": True,
                    "max_duration_s": 20.0,
                    "max_speed_deg_s": 30.0,
                    "home_pose_deg": {"joint_la0": 0.0},
                },
            ),
            (
                "nan_speed",
                {
                    "enabled": True,
                    "max_duration_s": 20.0,
                    "max_speed_deg_s": float("nan"),
                    "home_pose_deg": {name: 0.0 for name in (*contracts.LEFT_ARM_JOINTS, *contracts.RIGHT_ARM_JOINTS)},
                },
            ),
        )
        for name, bad_arm in bad_cases:
            with self.subTest(case=name):
                built = plugins.build_plugins(
                    {"plugins": {"arm_control": bad_arm, "arm_gesture": {"enabled": True}}},
                    "test",
                    FakeDevice(),
                )
                names = {p.name for p in built}
                self.assertEqual(names, {"arm_control"})

    def test_all_preset_gestures_validate_against_bundled_panther_urdf_and_mirror(self):
        arm_cfg = _real_config()["plugins"]["arm_control"]
        bundled = _bundled_limits_rad()
        zero_current = {name: 0.0 for name in (*contracts.LEFT_ARM_JOINTS, *contracts.RIGHT_ARM_JOINTS)}

        for action in arm_gesture.ARM_GESTURE_ACTIONS:
            for side in arm_gesture.ARM_GESTURE_ALLOWED_SIDES[action]:
                waypoints, meta = arm_gesture.plan_arm_gesture(action, {"side": side}, arm_cfg)
                self.assertEqual(meta["side"], side)
                self.assertGreaterEqual(len(waypoints), 1)
                for wp in waypoints:
                    for arm_side, target_rad in wp.targets_rad.items():
                        names = contracts.LEFT_ARM_JOINTS if arm_side == "left" else contracts.RIGHT_ARM_JOINTS
                        validated = contracts.validate_joint_target(
                            names,
                            target_rad,
                            bundled,
                            zero_current,
                            commanded_joint_names=set(names),
                            hold_limit_tolerance_rad=0.0,
                        )
                        self.assertEqual(len(validated), 8)
                    if "left" in wp.targets_rad and "right" in wp.targets_rad and wp.label != "home":
                        left_deg = [math.degrees(v) for v in wp.targets_rad["left"]]
                        expected_right = contracts.mirrored_arm_degrees(left_deg)
                        actual_right = [math.degrees(v) for v in wp.targets_rad["right"]]
                        for expected, actual in zip(expected_right, actual_right):
                            self.assertAlmostEqual(expected, actual, places=6)

    def test_worst_case_duration_fits_completion_timeout(self):
        arm_cfg = _real_config()["plugins"]["arm_control"]
        bundled = _bundled_limits_rad()
        worst = arm_gesture.arm_gesture_worst_case_duration_s(arm_cfg, bundled)
        timeout = arm_gesture.arm_gesture_completion_timeout_s(arm_cfg, bundled)
        self.assertLess(worst, timeout)

        slower_cfg = {**arm_cfg, "max_speed_deg_s": 15.0}
        slower_timeout = arm_gesture.arm_gesture_completion_timeout_s(slower_cfg, bundled)
        self.assertGreater(slower_timeout, timeout)

    def test_validation_rejects_invalid_arguments_and_forces_reset_low_speed(self):
        arm_cfg = _real_config()["plugins"]["arm_control"]

        _, reset_meta = arm_gesture.plan_arm_gesture("reset", {"speed": "low"}, arm_cfg)
        self.assertEqual(reset_meta["speed"], "low")
        self.assertEqual(reset_meta["side"], "both")

        with self.assertRaises(ValueError):
            arm_gesture.plan_arm_gesture("handshake", {"side": "both"}, arm_cfg)
        with self.assertRaises(ValueError):
            arm_gesture.plan_arm_gesture("wave", {"side": "both"}, arm_cfg)
        with self.assertRaises(ValueError):
            arm_gesture.plan_arm_gesture("raise", {"side": "both"}, arm_cfg)
        with self.assertRaises(ValueError):
            arm_gesture.plan_arm_gesture("wave", {"speed": "medium"}, arm_cfg)
        with self.assertRaises(ValueError):
            arm_gesture.plan_arm_gesture("wave", {"speed": "high"}, arm_cfg)
        with self.assertRaises(ValueError):
            arm_gesture.plan_arm_gesture("wave", {"cycles": 0}, arm_cfg)
        with self.assertRaises(ValueError):
            arm_gesture.plan_arm_gesture("wave", {"cycles": 4}, arm_cfg)
        with self.assertRaises(ValueError):
            arm_gesture.plan_arm_gesture("wave", {"cycles": True}, arm_cfg)
        with self.assertRaises(ValueError):
            arm_gesture.plan_arm_gesture("welcome", {"hold_s": 0.1}, arm_cfg)
        with self.assertRaises(ValueError):
            arm_gesture.plan_arm_gesture("raise", {"hold_s": 2.0}, arm_cfg)
        with self.assertRaises(ValueError):
            arm_gesture.plan_arm_gesture("raise", {"hold_s": float("nan")}, arm_cfg)
        with self.assertRaises(ValueError):
            arm_gesture.plan_arm_gesture("wave", {"speed": "turbo"}, arm_cfg)
        with self.assertRaises(ValueError):
            arm_gesture.plan_arm_gesture("unknown", {}, arm_cfg)
        with self.assertRaises(RuntimeError):
            arm_gesture.plan_arm_gesture("reset", {}, {})


class PantherArmGestureExecutionTest(unittest.TestCase):
    def test_info_and_start_preflight_failures(self):
        device, _, _, _ = _make_device()
        info = device.arm_gesture({"action": "start"})
        self.assertEqual(info["state"], "ready")
        self.assertTrue(info["joint_state_fresh"])
        self.assertTrue(info["limits_loaded"])

        stale_device, _, _, _ = _make_device()
        msg, _ = stale_device._cache["joints"]
        stale_device._cache["joints"] = (msg, time.monotonic() - 10.0)
        with self.assertRaisesRegex(RuntimeError, "fresh /joint_states"):
            stale_device.arm_gesture({"action": "info"})

        nolim_device, _, _, _ = _make_device(live_limits_rad={})
        with self.assertRaisesRegex(RuntimeError, "live /robot_description"):
            nolim_device.arm_gesture({"action": "start"})

    def test_wave_executes_all_waypoints_restores_controllers_and_gates_completion(self):
        device, sent_goals, switches, _ = _make_device()
        completions: list[tuple] = []
        done = threading.Event()

        def _capture(action_id, status, result, card):
            completions.append((action_id, status, result, card))
            done.set()

        with (
            patch.dict(sys.modules, _fake_ros_trajectory_modules()),
            patch.object(device_module, "_notify_completion", side_effect=_capture),
        ):
            reply = device.arm_gesture({"action": "wave", "side": "right", "cycles": 2, "speed": "low"})
            self.assertEqual(reply["state"], "queued")
            self.assertIsInstance(reply["action_id"], AdmittedAction)
            self.assertEqual(reply["side"], "right")
            self.assertEqual(reply["cycles"], 2)
            self.assertEqual(reply["waypoints"], 7)

            # Plain str must not release the completion barrier.
            device.arm_gesture_response_sent(str(reply["action_id"]))
            self.assertFalse(done.wait(timeout=0.15))

            # Marked AdmittedAction releases the gate immediately.
            device.arm_gesture_response_sent(reply["action_id"])
            self.assertTrue(done.wait(timeout=3.0))

        self.assertEqual(len(completions), 1)
        action_id, status, result, card = completions[0]
        self.assertEqual(card, "arm_gesture")
        self.assertEqual(action_id, str(reply["action_id"]))
        self.assertEqual(status, "completed")
        self.assertEqual(result["completed_waypoints"], 7)
        self.assertTrue(result["controllers_restored"])
        self.assertIsNone(device._arm_active)

        # Single-arm wave activates only right trajectory controller and restores forward controller.
        self.assertEqual(
            switches[0],
            (["right_arm_joint_trajectory_position_controller"], ["dual_arm_forward_position_controller"]),
        )
        self.assertEqual(
            switches[-1],
            (["dual_arm_forward_position_controller"], ["right_arm_joint_trajectory_position_controller"]),
        )
        self.assertEqual(len(sent_goals), 7)
        self.assertTrue(all(goal["side"] == "right" for goal in sent_goals))

    def test_starting_joint_resting_slightly_outside_urdf_recovers_into_valid_targets(self):
        # Observed on real Panther Pro (10.100.129.74): resting elbow joint_ra4
        # can read +4.75 deg while URDF limit is [-127.77, 0.00] deg. Since all
        # 8 arm joints are explicitly commanded to strictly validated in-limit
        # targets (matching arm_control.home), arm_gesture must recover cleanly
        # while still sizing the first segment from the actual starting pose.
        device, sent_goals, _, _ = _make_device(
            current_right_deg=[0.0, 0.0, 0.0, 0.0, 4.75, 0.0, 0.0, 0.0]
        )
        completions: list[tuple] = []
        done = threading.Event()

        def _capture(action_id, status, result, card):
            completions.append((action_id, status, result, card))
            done.set()

        with (
            patch.dict(sys.modules, _fake_ros_trajectory_modules()),
            patch.object(device_module, "_notify_completion", side_effect=_capture),
        ):
            reply = device.arm_gesture({"action": "raise", "side": "right", "hold_s": 0.5, "speed": "low"})
            device.arm_gesture_response_sent(reply["action_id"])
            self.assertTrue(done.wait(timeout=3.0))

        self.assertEqual(completions[0][1], "completed")
        self.assertEqual(len(sent_goals), 4)
        self.assertAlmostEqual(sent_goals[-1]["positions"][4], 0.0, places=6)

        # Also verify reset recovers cleanly from the same out-of-limit resting elbow.
        device2, sent_goals2, _, _ = _make_device(
            current_right_deg=[0.0, 0.0, 0.0, 0.0, 4.75, 0.0, 0.0, 0.0]
        )
        completions2: list[tuple] = []
        done2 = threading.Event()

        def _capture2(action_id, status, result, card):
            completions2.append((action_id, status, result, card))
            done2.set()

        with (
            patch.dict(sys.modules, _fake_ros_trajectory_modules()),
            patch.object(device_module, "_notify_completion", side_effect=_capture2),
        ):
            reply2 = device2.arm_gesture({"action": "reset", "side": "right"})
            device2.arm_gesture_response_sent(reply2["action_id"])
            self.assertTrue(done2.wait(timeout=3.0))

        self.assertEqual(completions2[0][1], "completed")
        self.assertEqual(len(sent_goals2), 1)
        self.assertAlmostEqual(sent_goals2[0]["positions"][4], 0.0, places=6)

    def test_stale_joint_states_during_hold_aborts_and_restores_controllers(self):
        device, _, switches, _ = _make_device()
        completions: list[tuple] = []
        done = threading.Event()

        def _capture(action_id, status, result, card):
            completions.append((action_id, status, result, card))
            done.set()

        with (
            patch.dict(sys.modules, _fake_ros_trajectory_modules()),
            patch.object(device_module, "_notify_completion", side_effect=_capture),
        ):
            reply = device.arm_gesture({"action": "handshake", "side": "right", "hold_s": 1.5, "speed": "low"})
            device.arm_gesture_response_sent(reply["action_id"])
            time.sleep(0.08)
            # Expire /joint_states while the worker is holding at gesture peak.
            msg, _ = device._cache["joints"]
            device._cache["joints"] = (msg, time.monotonic() - 10.0)
            self.assertTrue(done.wait(timeout=2.0))

        self.assertEqual(completions[0][1], "error")
        self.assertIn("fresh /joint_states lost", completions[0][2]["error"])
        self.assertTrue(completions[0][2]["controllers_restored"])
        self.assertEqual(len(switches), 2)
        self.assertIsNone(device._arm_active)

    def test_welcome_both_arms_and_handshake_single_arm_speed_bounds(self):
        device, sent_goals, switches, _ = _make_device()
        completions: list[tuple] = []
        done = threading.Event()

        def _capture(action_id, status, result, card):
            completions.append((action_id, status, result, card))
            done.set()

        with (
            patch.dict(sys.modules, _fake_ros_trajectory_modules()),
            patch.object(device_module, "_notify_completion", side_effect=_capture),
        ):
            reply = device.arm_gesture({"action": "welcome", "side": "both", "hold_s": 0.5, "speed": "low"})
            device.arm_gesture_response_sent(reply["action_id"])
            self.assertTrue(done.wait(timeout=3.0))

        self.assertEqual(completions[0][1], "completed")
        self.assertEqual(completions[0][2]["completed_waypoints"], 4)
        self.assertEqual(len(sent_goals), 8)  # 4 waypoints x 2 arms
        self.assertEqual(
            set(switches[0][0]),
            {
                "left_arm_joint_trajectory_position_controller",
                "right_arm_joint_trajectory_position_controller",
            },
        )

    def test_bidirectional_arbitration_with_arm_control_and_teleop(self):
        block = threading.Event()
        handles: list[_FakeGoalHandle] = []

        def _make_handle(_side, _seq):
            h = _FakeGoalHandle(block_event=block)
            handles.append(h)
            return h

        device, _, _, _ = _make_device(handle_factory=_make_handle)
        completions: list[tuple] = []
        done = threading.Event()

        def _capture(action_id, status, result, card):
            completions.append((action_id, status, result, card))
            done.set()

        with (
            patch.dict(sys.modules, _fake_ros_trajectory_modules()),
            patch.object(device_module, "_notify_completion", side_effect=_capture),
        ):
            reply = device.arm_gesture({"action": "raise", "side": "left", "hold_s": 0.5})
            device.arm_gesture_response_sent(reply["action_id"])
            deadline = time.monotonic() + 2.0
            while not handles and time.monotonic() < deadline:
                time.sleep(0.01)
            self.assertTrue(handles)
            self.assertTrue(handles[0].result_started.wait(timeout=2.0))

            # In-flight info reports state=moving and active metadata.
            moving_info = device.arm_gesture({"action": "info"})
            self.assertEqual(moving_info["state"], "moving")
            self.assertEqual(moving_info["active"]["action_id"], str(reply["action_id"]))
            self.assertEqual(moving_info["active"]["action"], "raise")

            # Active arm_gesture blocks a second arm_gesture, arm_control, and live teleop_prepare.
            with self.assertRaisesRegex(RuntimeError, "already active"):
                device.arm_gesture({"action": "wave"})
            with self.assertRaisesRegex(RuntimeError, "already active"):
                device.arm({"action": "home", "side": "left"})
            with self.assertRaisesRegex(RuntimeError, "cannot start while arm motion"):
                device.teleop_prepare(live=True)

            # stop_move cancels the in-flight goal handle cleanly and restores controllers.
            stop_res = device.arm_gesture({"action": "stop_move"})
            self.assertTrue(stop_res["stopped"])
            self.assertEqual(stop_res["state"], "idle")
            self.assertIn("reset", stop_res["note"])
            self.assertTrue(handles[0].cancelled)
            self.assertTrue(done.wait(timeout=2.0))

        self.assertEqual(completions[0][1], "cancelled")
        self.assertTrue(completions[0][2]["controllers_restored"])
        self.assertIsNone(device._arm_active)

        # Active teleop blocks arm_gesture.
        device._teleop_active = True
        with self.assertRaisesRegex(RuntimeError, "teleop_control is active"):
            device.arm_gesture({"action": "wave"})

    def test_arm_gesture_stop_does_not_cancel_active_arm_control_motion(self):
        block = threading.Event()
        handles: list[_FakeGoalHandle] = []

        def _make_handle(_side, _seq):
            h = _FakeGoalHandle(block_event=block)
            handles.append(h)
            return h

        device, _, _, _ = _make_device(
            current_left_deg=[0.0, -30.0, 15.0, 0.0, -40.0, 0.0, 0.0, 0.0],
            handle_factory=_make_handle,
        )
        completions: list[tuple] = []
        done = threading.Event()

        def _capture(action_id, status, result, card):
            completions.append((action_id, status, result, card))
            done.set()

        with (
            patch.dict(sys.modules, _fake_ros_trajectory_modules()),
            patch.object(device_module, "_notify_completion", side_effect=_capture),
        ):
            device.arm({"action": "home", "side": "left"})
            deadline = time.monotonic() + 2.0
            while not handles and time.monotonic() < deadline:
                time.sleep(0.01)
            self.assertTrue(handles)
            self.assertTrue(handles[0].result_started.wait(timeout=2.0))

            # arm_gesture.stop_move must leave arm_control's active goal untouched.
            res = device.arm_gesture({"action": "stop_move"})
            self.assertFalse(res["stopped"])
            self.assertEqual(res["state"], "idle")
            self.assertFalse(handles[0].cancelled)
            self.assertIsNotNone(device._arm_active)

            # Releasing arm_control's goal allows it to finish normally as completed.
            block.set()
            self.assertTrue(done.wait(timeout=2.0))

        self.assertEqual(completions[0][3], "arm_control")
        self.assertEqual(completions[0][1], "completed")
        self.assertTrue(completions[0][2]["controllers_restored"])

    def test_stop_during_hold_cancels_promptly(self):
        device, _, _, _ = _make_device()
        completions: list[tuple] = []
        done = threading.Event()

        def _capture(action_id, status, result, card):
            completions.append((action_id, status, result, card))
            done.set()

        with (
            patch.dict(sys.modules, _fake_ros_trajectory_modules()),
            patch.object(device_module, "_notify_completion", side_effect=_capture),
        ):
            reply = device.arm_gesture({"action": "handshake", "side": "right", "hold_s": 1.5, "speed": "low"})
            device.arm_gesture_response_sent(reply["action_id"])
            time.sleep(0.12)
            t0 = time.monotonic()
            stop_res = device.arm_gesture({"action": "stop"})
            elapsed = time.monotonic() - t0
            self.assertTrue(done.wait(timeout=2.0))

        self.assertTrue(stop_res["stopped"])
        self.assertLess(elapsed, 1.0)
        self.assertEqual(completions[0][1], "cancelled")
        self.assertIsNone(device._arm_active)

    def test_runtime_faults_and_restore_failure_release_arm_active(self):
        # 1. Trajectory error code fails closed and restores controllers.
        device, _, switches, _ = _make_device(
            handle_factory=lambda _s, _n: _FakeGoalHandle(error_code=-4, error_string="path tolerance violated")
        )
        completions: list[tuple] = []
        done = threading.Event()

        def _capture(action_id, status, result, card):
            completions.append((action_id, status, result, card))
            done.set()

        with (
            patch.dict(sys.modules, _fake_ros_trajectory_modules()),
            patch.object(device_module, "_notify_completion", side_effect=_capture),
        ):
            reply = device.arm_gesture({"action": "reset", "side": "left"})
            device.arm_gesture_response_sent(reply["action_id"])
            self.assertTrue(done.wait(timeout=2.0))

        self.assertEqual(completions[0][1], "error")
        self.assertIn("path tolerance violated", completions[0][2]["error"])
        self.assertTrue(completions[0][2]["controllers_restored"])
        self.assertEqual(len(switches), 2)
        self.assertIsNone(device._arm_active)

        # 2. Restore failure still releases _arm_active and marks status=error.
        call_count = {"n": 0}

        def _fail_on_restore(_activate, _deactivate):
            call_count["n"] += 1
            if call_count["n"] == 2:
                raise RuntimeError("controller manager lost")

        device2, _, _, _ = _make_device(switch_side_effect=_fail_on_restore)
        completions2: list[tuple] = []
        done2 = threading.Event()

        def _capture2(action_id, status, result, card):
            completions2.append((action_id, status, result, card))
            done2.set()

        with (
            patch.dict(sys.modules, _fake_ros_trajectory_modules()),
            patch.object(device_module, "_notify_completion", side_effect=_capture2),
        ):
            reply2 = device2.arm_gesture({"action": "reset", "side": "right"})
            device2.arm_gesture_response_sent(reply2["action_id"])
            self.assertTrue(done2.wait(timeout=2.0))

        self.assertEqual(completions2[0][1], "error")
        self.assertFalse(completions2[0][2]["controllers_restored"])
        self.assertIsNone(device2._arm_active)

    def test_existing_arm_control_home_works_through_shared_trajectory_helper(self):
        device, sent_goals, switches, _ = _make_device(current_left_deg=[0.0, -30.0, 15.0, 0.0, -40.0, 0.0, 0.0, 0.0])
        completions: list[tuple] = []
        done = threading.Event()

        def _capture(action_id, status, result, card):
            completions.append((action_id, status, result, card))
            done.set()

        with (
            patch.dict(sys.modules, _fake_ros_trajectory_modules()),
            patch.object(device_module, "_notify_completion", side_effect=_capture),
        ):
            reply = device.arm({"action": "home", "side": "left"})
            self.assertEqual(reply["state"], "queued")
            self.assertTrue(done.wait(timeout=2.0))

        self.assertEqual(completions[0][3], "arm_control")
        self.assertEqual(completions[0][1], "completed")
        self.assertTrue(completions[0][2]["controllers_restored"])
        self.assertEqual(len(sent_goals), 1)
        self.assertEqual(len(switches), 2)
        self.assertIsNone(device._arm_active)

    def test_http_mcp_roundtrip_releases_completion_gate_after_response(self):
        device, _, _, _ = _make_device()
        cfg = _real_config()
        built = plugins.build_plugins(
            {
                "plugins": {
                    "arm_control": cfg["plugins"]["arm_control"],
                    "arm_gesture": cfg["plugins"]["arm_gesture"],
                }
            },
            "test",
            device,
        )
        bundle = DriverBundle(built)
        server = ThreadingHTTPServer(
            ("127.0.0.1", 0),
            make_handler(lambda: bundle, "panther-test", "unixai-panther-driver"),
        )
        port = server.server_address[1]
        srv_thread = threading.Thread(target=server.serve_forever, daemon=True)
        srv_thread.start()

        completions: list[tuple] = []
        done = threading.Event()

        def _capture(action_id, status, result, card):
            completions.append((action_id, status, result, card))
            done.set()

        try:
            with (
                patch.dict(sys.modules, _fake_ros_trajectory_modules()),
                patch.object(device_module, "_notify_completion", side_effect=_capture),
            ):
                payload = json.dumps(
                    {
                        "jsonrpc": "2.0",
                        "id": 1,
                        "method": "tools/call",
                        "params": {
                            "name": "arm_gesture",
                            "arguments": {"action": "reset", "side": "left"},
                        },
                    }
                ).encode("utf-8")
                req = urllib.request.Request(
                    f"http://127.0.0.1:{port}/mcp",
                    data=payload,
                    headers={"Content-Type": "application/json"},
                )
                with urllib.request.urlopen(req, timeout=5.0) as resp:
                    body = json.loads(resp.read().decode("utf-8"))
                parsed = json.loads(body["result"]["content"][0]["text"])
                self.assertEqual(parsed["state"], "queued")
                self.assertTrue(parsed["action_id"].startswith("panther_arm_gesture_"))
                self.assertTrue(done.wait(timeout=3.0))
                self.assertEqual(completions[0][1], "completed")
                self.assertEqual(completions[0][0], parsed["action_id"])
        finally:
            server.shutdown()
            server.server_close()


if __name__ == "__main__":
    unittest.main()
