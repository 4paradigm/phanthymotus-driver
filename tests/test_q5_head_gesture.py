"""Offline head-gesture regression tests; no ROS or robot connection is used."""

from __future__ import annotations

import importlib.util
import json
import math
from pathlib import Path
import re
import sys
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch


ROOT = Path(__file__).resolve().parents[1]
DRIVER = ROOT / "robotera" / "q5_bundle"


def _load_module(name: str, filename: str):
    spec = importlib.util.spec_from_file_location(name, DRIVER / filename)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class _FakeRouter:
    """In-process BodyCommandRouter mirror preserving its re-entrant owner lease."""

    def __init__(self, on_publish=None, available: bool = True):
        self._lock = threading.Lock()
        self._owner = None
        self.available = available
        self.published: list[dict[str, float]] = []
        self.acquire_calls: list[str] = []
        self.release_calls: list[str] = []
        self.fail_publish = False
        self._on_publish = on_publish

    @property
    def owner(self):
        with self._lock:
            return self._owner

    def status(self):
        return {
            "ros_publisher_available": self.available,
            "active_owner": self.owner,
            "topic": "/wr1_controller/commands",
        }

    def acquire(self, owner: str) -> bool:
        with self._lock:
            self.acquire_calls.append(owner)
            if self._owner not in (None, owner):
                return False
            self._owner = owner
            return True

    def release(self, owner: str) -> None:
        with self._lock:
            self.release_calls.append(owner)
            if self._owner == owner:
                self._owner = None

    def publish(self, positions: dict[str, float]) -> bool:
        if self.fail_publish:
            return False
        cmd = dict(positions)
        self.published.append(cmd)
        if self._on_publish is not None:
            self._on_publish(cmd)
        return True


class _FakeClient:
    def __init__(self, yaw: float = 0.0, pitch: float = 0.0, prepared: bool = True):
        self.joints = {"neck_yaw_joint": yaw, "neck_pitch_joint": pitch}
        self.fresh = True
        self.lifecycle = "active"
        self.fsm_state = 4  # ACTIVE
        self.fsm_fresh = True
        self.follow_commands = True
        self.q5_position_control_prepared = prepared

    def get_lifecycle_state(self) -> str:
        return self.lifecycle

    def snapshot(self) -> dict:
        return {"fresh": self.fresh, "joints": dict(self.joints)}

    def sensor_snapshot(self, name: str) -> dict:
        if name == "robot_status":
            return {"available": True, "fresh": self.fsm_fresh, "state": self.fsm_state}
        return {"available": False, "fresh": False}

    def apply_command(self, cmd: dict[str, float]) -> None:
        if self.follow_commands:
            self.joints.update(cmd)


with patch.dict(sys.modules, {
    "body_command": SimpleNamespace(get_router=lambda client, _exec: client.router),
    "control_contract": _load_module("q5_head_gesture_control_contract", "control_contract.py"),
    "joint_limits": _load_module("q5_head_gesture_joint_limits", "joint_limits.py"),
    "q5_acp": _load_module("q5_head_gesture_acp", "q5_acp.py"),
}):
    hg = _load_module("q5_head_gesture_test", "head_gesture.py")


class TestQ5HeadGesture(unittest.TestCase):
    def _make(self, yaw: float = 0.0, pitch: float = 0.0, prepared: bool = True, **cfg):
        client = _FakeClient(yaw=yaw, pitch=pitch, prepared=prepared)
        router = _FakeRouter(on_publish=client.apply_command)
        client.router = router
        plugin_cfg = {
            "max_step_rad": 0.045,
            "publish_rate_hz": 20.0,
            "hold_repetitions": 1,
            "limit_margin_rad": 0.01,
            "settle_tolerance_rad": 0.04,
            "settle_timeout_s": 0.2,
            **cfg,
        }
        plugin = hg.Plugin(plugin_cfg, "q5", None, client)
        return plugin, client, router

    def _wait_idle(self, plugin, timeout: float = 8.0, notify_event: threading.Event | None = None):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            t = plugin._motion_thread
            thread_done = t is None or not t.is_alive()
            notified = notify_event is None or notify_event.is_set()
            if thread_done and notified:
                return
            time.sleep(0.01)
        self.fail("head_gesture worker thread did not finish within timeout")

    def test_schema_and_bundle_registration(self):
        plugin, _, _ = self._make()
        tool = plugin.get_tool()
        schema = tool["inputSchema"]
        self.assertEqual(tool["name"], "head_gesture")
        self.assertEqual(tool["type"], "actuator")
        self.assertEqual(schema["x-resource"], "head")
        self.assertEqual(schema["x-completion"]["actions"], ["nod", "shake", "reset"])
        actions = set(schema["properties"]["action"]["enum"])
        self.assertEqual(actions, {"start", "nod", "shake", "reset", "cancel", "info"})
        self.assertEqual(actions, {x["const"] for x in schema["properties"]["action"]["oneOf"]})
        self.assertEqual(actions, set(schema["x-action-params"]))
        self.assertIn("3-25 deg", schema["x-action-params"]["nod"]["description"])
        self.assertIn("3-15 deg", schema["x-action-params"]["shake"]["description"])
        self.assertEqual(schema["x-action-params"]["nod"]["params"], ["cycles", "nod_amplitude_deg", "speed"])
        self.assertEqual(schema["x-action-params"]["shake"]["params"], ["cycles", "shake_amplitude_deg", "speed"])
        self.assertEqual(schema["properties"]["nod_amplitude_deg"]["maximum"], 25.0)
        self.assertEqual(schema["properties"]["shake_amplitude_deg"]["maximum"], 15.0)
        self.assertNotIn("amplitude_deg", schema["properties"])
        # All user-facing tool metadata must be English-only (no CJK characters).
        self.assertIsNone(re.search(r"[\u4e00-\u9fff]", json.dumps(tool, ensure_ascii=False)))
        self.assertIn("head_gesture", (DRIVER / "config.yaml").read_text(encoding="utf-8"))
        self.assertIn("name: head_gesture", (DRIVER / "driver.yaml").read_text(encoding="utf-8"))
        self.assertIn("COPY head_gesture.py /work/head_gesture.py", (DRIVER / "Dockerfile").read_text(encoding="utf-8"))

    def test_worst_case_duration_fits_within_declared_timeout(self):
        plugin, _, _ = self._make(publish_rate_hz=20.0, hold_repetitions=3, settle_timeout_s=1.0)
        timeout = plugin.get_tool()["inputSchema"]["x-completion"]["timeout"]
        slowest = min(hg.SPEED_RADPS.values())
        hold_s = (plugin._hold_repetitions - 1) / plugin._rate

        worst_s = 0.0
        cases = [
            ("nod", {"neck_yaw_joint": 0.0, "neck_pitch_joint": 0.0}, 5, hg._NOD_MAX_DEG),
            ("shake", {"neck_yaw_joint": 0.0, "neck_pitch_joint": 0.0}, 5, hg._SHAKE_MAX_DEG),
            ("reset", {"neck_yaw_joint": 0.79, "neck_pitch_joint": 0.70}, 1, 0.0),
        ]
        for action, start_pose, cycles, amp_deg in cases:
            frames = hg._build_frames(action, start_pose, cycles, amp_deg)
            prev = dict(start_pose)
            total_s = 0.0
            for target, verify in frames:
                max_delta = max(abs(target[j] - prev[j]) for j in hg.HEAD_JOINTS)
                total_s += max(0.15, max_delta / slowest) if max_delta > 1e-6 else 0.1
                total_s += hold_s
                if verify:
                    total_s += plugin._settle_timeout
                prev = dict(target)
            worst_s = max(worst_s, total_s)

        self.assertLess(worst_s, timeout)

    def test_action_id_is_unique_and_ignores_caller_override(self):
        plugin, _, _ = self._make()
        ids = []
        with patch.object(hg, "_acp_notify") as notify:
            for _ in range(2):
                res = plugin.dispatch("nod", {"cycles": 1, "nod_amplitude_deg": 5.0, "speed": "fast",
                                              "action_id": "caller-supplied-id"})
                self.assertTrue(res["ok"])
                self.assertNotEqual(res["action_id"], "caller-supplied-id")
                ids.append(res["action_id"])
                self._wait_idle(plugin)

        self.assertEqual(len(set(ids)), 2)
        self.assertEqual([call.args[0] for call in notify.call_args_list], ids)

    def test_nod_executes_within_step_limit_and_verifies_feedback(self):
        plugin, client, router = self._make()
        with patch.object(hg, "_acp_notify") as notify:
            res = plugin.dispatch("nod", {"cycles": 1, "nod_amplitude_deg": 8.0, "speed": "fast"})
            self.assertTrue(res["ok"])
            self._wait_idle(plugin)

        notify.assert_called_once()
        aid, status, payload, tool_name = notify.call_args.args
        self.assertEqual((aid, status, tool_name), (res["action_id"], "completed", "head_gesture"))
        self.assertTrue(payload["feedback_verified"])
        self.assertEqual(payload["verified_points"], 2)
        self.assertIsNone(router.owner)
        # Reached positive pitch (Q5 hardware nod down) and returned to 0.
        max_pitch = max(cmd["neck_pitch_joint"] for cmd in router.published)
        self.assertAlmostEqual(max_pitch, math.radians(8.0), places=3)
        self.assertAlmostEqual(router.published[-1]["neck_pitch_joint"], 0.0, places=4)
        # Every consecutive step obeys max_step_rad.
        for prev, curr in zip(router.published, router.published[1:]):
            for joint in hg.HEAD_JOINTS:
                self.assertLessEqual(abs(curr[joint] - prev[joint]), 0.045 + 1e-6)

    def test_shake_three_cycles_preserves_initial_pose(self):
        plugin, _, router = self._make(yaw=0.1, pitch=0.15)
        with patch.object(hg, "_acp_notify") as notify:
            res = plugin.dispatch("shake", {"cycles": 3, "shake_amplitude_deg": 12.0, "speed": "fast", "action_id": "shake-3"})
            self.assertTrue(res["ok"])
            self._wait_idle(plugin)

        notify.assert_called_once()
        self.assertEqual(notify.call_args.args[1], "completed")
        self.assertEqual(notify.call_args.args[2]["verified_points"], 3)
        max_yaw = max(cmd["neck_yaw_joint"] for cmd in router.published)
        min_yaw = min(cmd["neck_yaw_joint"] for cmd in router.published)
        self.assertAlmostEqual(max_yaw, 0.1 + math.radians(12.0), places=3)
        self.assertAlmostEqual(min_yaw, 0.1 - math.radians(12.0), places=3)
        self.assertAlmostEqual(router.published[-1]["neck_yaw_joint"], 0.1, places=4)
        self.assertAlmostEqual(router.published[-1]["neck_pitch_joint"], 0.15, places=4)

    def test_nod_from_nonzero_initial_pose_returns_to_origin(self):
        plugin, _, router = self._make(yaw=-0.2, pitch=0.2)
        with patch.object(hg, "_acp_notify") as notify:
            res = plugin.dispatch("nod", {"cycles": 1, "nod_amplitude_deg": 6.0, "speed": "fast", "action_id": "nod-nz"})
            self.assertTrue(res["ok"])
            self._wait_idle(plugin)

        self.assertEqual(notify.call_args.args[1], "completed")
        for cmd in router.published:
            self.assertAlmostEqual(cmd["neck_yaw_joint"], -0.2, places=5)
        self.assertAlmostEqual(router.published[-1]["neck_pitch_joint"], 0.2, places=4)

    def test_rejects_trajectory_exceeding_urdf_limit_from_current_pitch(self):
        # Current pitch = +34 deg; nodding +8 deg down hits +42 deg > +40.1 deg URDF limit.
        plugin, _, router = self._make(pitch=math.radians(34.0))
        res = plugin.dispatch("nod", {"cycles": 1, "nod_amplitude_deg": 8.0})
        self.assertFalse(res["ok"])
        self.assertEqual(res["code"], "LIMIT_EXCEEDED")
        self.assertEqual(router.published, [])
        self.assertIsNone(router.owner)

    def test_cancel_and_stop_hold_last_command_release_lease_and_notify_once(self):
        for stop_action in ("cancel", "stop"):
            with self.subTest(stop_action=stop_action):
                plugin, client, router = self._make(publish_rate_hz=20.0)
                client.follow_commands = False  # Simulate lagging feedback at 0.0 while commands advance.
                with patch.object(hg, "_acp_notify") as notify:
                    res = plugin.dispatch(
                        "shake",
                        {"cycles": 5, "shake_amplitude_deg": 15.0, "speed": "slow", "action_id": f"{stop_action}-1"},
                    )
                    self.assertTrue(res["ok"])
                    time.sleep(0.08)
                    stop_res = plugin.dispatch(stop_action, {})
                    self.assertEqual(stop_res, {"state": "idle"})
                    self._wait_idle(plugin)

                notify.assert_called_once()
                self.assertEqual(notify.call_args.args[1], "cancelled")
                self.assertIsNone(router.owner)
                self.assertGreater(abs(router.published[-1]["neck_yaw_joint"]), 0.0)
                self.assertEqual(plugin.stop(), {"state": "idle"})

    def test_stop_is_immediate_and_returns_idle_even_when_acp_blocks(self):
        plugin, _, router = self._make(publish_rate_hz=20.0)
        unblock_acp = threading.Event()

        def _slow_acp(*_args, **_kwargs):
            unblock_acp.wait(timeout=2.0)

        with patch.object(hg, "_acp_notify", side_effect=_slow_acp):
            res = plugin.dispatch("shake", {"cycles": 5, "shake_amplitude_deg": 15.0, "speed": "slow"})
            self.assertTrue(res["ok"])
            time.sleep(0.05)
            started = time.monotonic()
            stop_res = plugin.stop()
            elapsed = time.monotonic() - started
            self.assertEqual(stop_res, {"state": "idle"})
            self.assertLess(elapsed, 0.2)
            unblock_acp.set()
            self._wait_idle(plugin)

        self.assertIsNone(router.owner)
        self.assertEqual(plugin.stop(), {"state": "idle"})

    def test_duplicate_call_rejected_without_releasing_active_router_lease(self):
        plugin, _, router = self._make(publish_rate_hz=20.0)
        with patch.object(hg, "_acp_notify") as notify:
            first = plugin.dispatch("shake", {"cycles": 3, "shake_amplitude_deg": 15.0, "speed": "slow"})
            self.assertTrue(first["ok"])
            time.sleep(0.03)
            second = plugin.dispatch("nod", {"cycles": 1, "nod_amplitude_deg": 5.0})
            self.assertFalse(second["ok"])
            self.assertEqual(second["code"], "MOTION_IN_PROGRESS")
            # Active lease must remain held by head_gesture until the first motion finishes.
            self.assertEqual(router.owner, "head_gesture")
            self.assertEqual(router.release_calls, [])
            plugin.dispatch("cancel", {})
            self._wait_idle(plugin)

        notify.assert_called_once()
        self.assertEqual(notify.call_args.args[0], first["action_id"])
        self.assertIsNone(router.owner)

    def test_router_busy_by_other_card_returns_command_in_progress(self):
        plugin, _, router = self._make()
        self.assertTrue(router.acquire("arm_gesture"))
        res = plugin.dispatch("nod", {"cycles": 1, "nod_amplitude_deg": 6.0})
        self.assertFalse(res["ok"])
        self.assertEqual(res["code"], "COMMAND_IN_PROGRESS")
        self.assertEqual(router.owner, "arm_gesture")
        self.assertEqual(router.published, [])

    def test_runtime_estop_aborts_without_sending_hold_and_reports_error(self):
        plugin, client, router = self._make(publish_rate_hz=50.0)
        pub_count = 0

        def _trip_estop(cmd):
            nonlocal pub_count
            client.apply_command(cmd)
            pub_count += 1
            if pub_count == 2:
                client.fsm_state = 7  # E_STOP

        router._on_publish = _trip_estop
        with patch.object(hg, "_acp_notify") as notify:
            res = plugin.dispatch("shake", {"cycles": 3, "shake_amplitude_deg": 15.0, "speed": "slow", "action_id": "estop-1"})
            self.assertTrue(res["ok"])
            self._wait_idle(plugin)

        notify.assert_called_once()
        self.assertEqual(notify.call_args.args[1], "error")
        self.assertEqual(notify.call_args.args[2]["error"]["code"], "Q5_FSM_NOT_READY")
        self.assertEqual(len(router.published), 2)
        self.assertIsNone(router.owner)

    def test_runtime_stale_joint_state_aborts_without_hold(self):
        plugin, client, router = self._make(publish_rate_hz=20.0)
        pub_count = 0

        def _make_stale(cmd):
            nonlocal pub_count
            client.apply_command(cmd)
            pub_count += 1
            if pub_count == 2:
                client.fresh = False

        router._on_publish = _make_stale
        with patch.object(hg, "_acp_notify") as notify:
            res = plugin.dispatch("nod", {"cycles": 2, "nod_amplitude_deg": 8.0, "speed": "slow", "action_id": "stale-1"})
            self.assertTrue(res["ok"])
            self._wait_idle(plugin)

        notify.assert_called_once()
        self.assertEqual(notify.call_args.args[1], "error")
        self.assertEqual(notify.call_args.args[2]["error"]["code"], "JOINT_STATE_STALE")
        self.assertEqual(len(router.published), 2)
        self.assertIsNone(router.owner)

    def test_unresponsive_joints_report_settle_timeout_not_completed(self):
        plugin, client, router = self._make(settle_timeout_s=0.05)
        client.follow_commands = False  # Robot ignores commands; joint angles stay frozen at 0.
        with patch.object(hg, "_acp_notify") as notify:
            res = plugin.dispatch("nod", {"cycles": 1, "nod_amplitude_deg": 8.0, "speed": "fast", "action_id": "stuck-1"})
            self.assertTrue(res["ok"])
            self._wait_idle(plugin)

        notify.assert_called_once()
        self.assertEqual(notify.call_args.args[1], "error")
        self.assertEqual(notify.call_args.args[2]["error"]["code"], "SETTLE_TIMEOUT")
        self.assertIsNone(router.owner)

    def test_reset_returns_both_axes_to_zero(self):
        plugin, _, router = self._make(yaw=0.35, pitch=0.25)
        with patch.object(hg, "_acp_notify") as notify:
            res = plugin.dispatch("reset", {"speed": "fast", "action_id": "reset-1"})
            self.assertTrue(res["ok"])
            self._wait_idle(plugin)

        notify.assert_called_once()
        self.assertEqual(notify.call_args.args[1], "completed")
        self.assertAlmostEqual(router.published[-1]["neck_yaw_joint"], 0.0, places=4)
        self.assertAlmostEqual(router.published[-1]["neck_pitch_joint"], 0.0, places=4)

    def test_unprepared_position_control_blocks_and_auto_prepares(self):
        # Without a preparer, fail closed with POSITION_CONTROL_NOT_PREPARED and expose flag in info.
        plugin, client, router = self._make(prepared=False)
        info = plugin.dispatch("info", {})
        self.assertFalse(info["safety"]["position_control_prepared"])
        blocked = plugin.dispatch("nod", {"cycles": 1, "nod_amplitude_deg": 5.0, "speed": "fast"})
        self.assertFalse(blocked["ok"])
        self.assertEqual(blocked["code"], "POSITION_CONTROL_NOT_PREPARED")
        self.assertEqual(router.published, [])

        # With a preparer attached, auto-prepare succeeds and unlocks execution.
        def _do_prepare():
            client.q5_position_control_prepared = True
            return {"ok": True, "state": "active", "position_control_prepared": True}

        plugin._preparer = SimpleNamespace(_prepare=_do_prepare)
        done = threading.Event()
        with patch.object(hg, "_acp_notify", side_effect=lambda *_: done.set()) as notify:
            res = plugin.dispatch("nod", {"cycles": 1, "nod_amplitude_deg": 5.0, "speed": "fast"})
            self.assertTrue(res["ok"])
            self._wait_idle(plugin, notify_event=done)
        self.assertTrue(client.q5_position_control_prepared)
        notify.assert_called_once()
        self.assertEqual(notify.call_args.args[1], "completed")

    def test_invalid_arguments_rejected(self):
        plugin, _, _ = self._make()
        self.assertEqual(plugin.dispatch("nod", {"cycles": 0})["code"], "INVALID_ARGUMENT")
        self.assertEqual(plugin.dispatch("nod", {"cycles": True})["code"], "INVALID_ARGUMENT")
        self.assertEqual(plugin.dispatch("nod", {"nod_amplitude_deg": 30.0})["code"], "INVALID_ARGUMENT")
        self.assertEqual(plugin.dispatch("shake", {"shake_amplitude_deg": 20.0})["code"], "INVALID_ARGUMENT")
        self.assertEqual(plugin.dispatch("nod", {"speed": "turbo"})["code"], "INVALID_ARGUMENT")
        self.assertEqual(plugin.dispatch("nod", {"speed": ["fast"]})["code"], "INVALID_ARGUMENT")
        self.assertIsNone(plugin.dispatch("tilt", {}))


if __name__ == "__main__":
    unittest.main()
