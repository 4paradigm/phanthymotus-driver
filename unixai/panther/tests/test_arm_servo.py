"""Offline tests for Panther's 16-DoF arms-only arm_servo card."""

from __future__ import annotations

import queue
import sys
import threading
import unittest
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT.parents[1])]

import arm_servo
from arm_servo import (
    ALL_JOINTS,
    ArmServoPlugin,
    FORWARD,
    JTC,
    _limits,
    build_descriptor,
)
from contracts import parse_joint_limits


def _limits_from_urdf():
    return parse_joint_limits((ROOT / "resource" / "panther.urdf").read_text())


class FakePub:
    def __init__(self):
        self.count = 1

    def get_subscription_count(self):
        return self.count


class FakeDevice:
    def __init__(self):
        self._arm_lock = threading.RLock()
        self._model_joint_limits = _limits_from_urdf()
        self._joint_limits = dict(self._model_joint_limits)
        self._arm_active = None
        self._teleop_active = False
        self._teleop_grippers_owned = False
        self.measured = [0.0] * 16
        self.controller_map = {FORWARD: "active", **{name: "inactive" for name in JTC}}
        self.switches = []
        self.published = []
        self._dual_arm_pub = FakePub()
        self._closed = False

    def arm_joint_positions(self, *, max_age_s=2.0):
        return list(self.measured) if self.measured is not None else None

    def _ensure_motion_ready(self):
        return None

    def controller_states(self, max_cache_age_s=2.0):
        return dict(self.controller_map)

    def _switch_controllers_exact(self, activate, deactivate):
        self.switches.append((tuple(activate), tuple(deactivate)))
        for name in deactivate:
            self.controller_map[name] = "inactive"
        for name in activate:
            self.controller_map[name] = "active"

    def _require_states(self, states, expected):
        failures = [f"{name}={states.get(name)!r}, expected {state!r}"
                    for name, state in expected.items() if states.get(name) != state]
        if failures:
            raise RuntimeError("controller readiness failed: " + "; ".join(failures))

    def _publish_arm_positions(self, positions):
        self.published.append(tuple(positions))


class FakeEvent:
    def __init__(self):
        self._set = False

    def set(self):
        self._set = True

    def is_set(self):
        return self._set

    def wait(self, timeout=None):
        return self._set


class FakeProcess:
    def __init__(self, target=None, args=(), daemon=True, name=None):
        self.target = target
        self.args = args
        self.pid = 123
        self._alive = False

    def start(self):
        self._alive = True
        # _receive(topic, domain, profile, inbox, ready, closing)
        if len(self.args) >= 5 and isinstance(self.args[4], FakeEvent):
            self.args[4].set()

    def is_alive(self):
        return self._alive

    def join(self, timeout=None):
        self._alive = False

    def terminate(self):
        self._alive = False


class FakeContext:
    def Queue(self, maxsize=0):
        return queue.Queue(maxsize=maxsize)

    def Event(self):
        return FakeEvent()

    def Process(self, target=None, args=(), daemon=True, name=None):
        return FakeProcess(target, args, daemon, name)


class Clock:
    def __init__(self):
        self.now = 1000.0

    def mono(self):
        return self.now

    def wall(self):
        return self.now + 100_000.0

    def advance(self, seconds):
        self.now += seconds


def command(clock, seq=1, values=None, **overrides):
    wall = int(clock.wall() * 1000)
    msg = dict(
        schema="motus.control/1",
        mode="joint_position",
        dof=16,
        source="actucore:ik",
        seq=seq,
        values=values if values is not None else [0.0] * 16,
        stamp_ms=wall,
        obs_stamp_ms=wall,
        ttl_ms=150,
    )
    msg.update(overrides)
    return msg


class DescriptorTest(unittest.TestCase):
    def test_descriptor_is_16_dof_arms_only_with_urdf_topic(self):
        device = FakeDevice()
        plugin = ArmServoPlugin(device, {"dry_run": True}, "unixai_panther")
        tool = plugin.get_tool()
        desc = tool["control_interface"]
        self.assertEqual(desc["control_interface"], "motus.control/1")
        self.assertEqual(desc["mode"], "joint_position")
        self.assertEqual(desc["dof"], 16)
        self.assertEqual(desc["joint_names"], list(ALL_JOINTS))
        self.assertEqual(desc["groups"][0]["name"], "arm_l")
        self.assertEqual(desc["groups"][0]["count"], 8)
        self.assertEqual(desc["groups"][0]["tip_link"], "link_lf")
        self.assertEqual(desc["groups"][1]["name"], "arm_r")
        self.assertEqual(desc["groups"][1]["tip_link"], "link_rf")
        self.assertEqual(desc["urdf_topic"], "/unixai_panther/panther/arm_servo/urdf")
        self.assertNotIn("hand_l", desc["groups"][0].get("resource", ""))
        self.assertNotIn("gripper", " ".join(desc["joint_names"]))
        self.assertEqual(desc["rate"]["expected_hz"], 30.0)
        self.assertEqual(desc["rate"]["max_command_ttl_ms"], 500)
        self.assertEqual(tool["inputSchema"]["x-resource"], ["arm_l", "arm_r"])
        self.assertTrue(tool["inputSchema"]["x-is-dangerous"])
        self.assertEqual(tool["inputSchema"]["x-hooks"]["on_interrupt_motion"], {"action": "pause"})

    def test_limits_fall_back_to_model_until_live_urdf_arrives(self):
        device = FakeDevice()
        device._joint_limits = {}
        limits, verified = _limits(device)
        self.assertFalse(verified)
        self.assertEqual(set(limits), set(ALL_JOINTS))
        raw = build_descriptor(limits, arm_speed=0.35, urdf_topic="/x/urdf")
        self.assertEqual(raw["limits"]["max_velocity"], [0.35] * 16)
        self.assertEqual(len(raw["limits"]["max_delta_per_step"]), 16)


class ConfigConflictTest(unittest.TestCase):
    def test_default_dry_run_is_true(self):
        plugin = ArmServoPlugin(FakeDevice(), {}, "ns")
        self.assertTrue(plugin.dispatch("info")["dry_run"])

    def test_live_start_refused_when_arm_control_or_teleop_active(self):
        device = FakeDevice()
        plugin = ArmServoPlugin(device, {"dry_run": False}, "ns")
        device._arm_active = {"action": "move"}
        res = plugin.dispatch("start", {"input_topic": "/test/ik"})
        self.assertEqual(res["state"], "error")
        self.assertIn("arm_control", res["error"])
        device._arm_active = None
        device._teleop_active = True
        res = plugin.dispatch("start", {"input_topic": "/test/ik"})
        self.assertEqual(res["state"], "error")
        self.assertIn("teleop_control", res["error"])

    def test_live_start_refused_while_grasp_task_active_but_local_start_allowed(self):
        device = FakeDevice()
        plugin = ArmServoPlugin(device, {"dry_run": False}, "ns")

        class ActiveGraspTask:
            def is_active(self):
                return True

        device._grasp_task = ActiveGraspTask()
        res = plugin.dispatch("start", {"input_topic": "/test/ik"})
        self.assertEqual(res["state"], "error")
        self.assertIn("grasp", res["error"])
        # The grasp task itself calls start_local, which must not reject itself.
        plugin._check_conflict(allow_grasp_task=True)

    def test_start_in_progress_is_refused_and_stop_cancels_it(self):
        device = FakeDevice()
        plugin = ArmServoPlugin(device, {"dry_run": True}, "ns")
        plugin._starting = True
        plugin._start_generation = 7
        res = plugin.dispatch("start", {"input_topic": "/test/ik"})
        self.assertEqual(res["state"], "error")
        self.assertIn("in progress", res["error"])
        res = plugin.dispatch("stop", {})
        self.assertEqual(res["state"], "idle")
        self.assertFalse(plugin._starting)
        self.assertEqual(plugin._start_generation, 8)

    def test_live_start_requires_fresh_measured_joints_and_live_limits(self):
        device = FakeDevice()
        plugin = ArmServoPlugin(device, {"dry_run": False}, "ns")
        device.measured = None
        res = plugin.dispatch("start", {"input_topic": "/test/ik"})
        self.assertEqual(res["state"], "error")
        self.assertIn("joint", res["error"].lower())
        device.measured = [0.0] * 16
        device._joint_limits = {}
        res = plugin.dispatch("start", {"input_topic": "/test/ik"})
        self.assertEqual(res["state"], "error")
        self.assertIn("limits", res["error"])

    def test_config_validation_and_running_guard(self):
        plugin = ArmServoPlugin(FakeDevice(), {"dry_run": True}, "ns")
        res = plugin.dispatch("config", {"arm_speed": 100.0})
        self.assertEqual(res["state"], "error")
        res = plugin.dispatch("config", {"dry_run": "false"})
        self.assertEqual(res["state"], "error")
        res = plugin.dispatch("config", {"dry_run": False, "arm_speed": 0.5})
        self.assertEqual(res["status"], "ok")
        self.assertEqual(res["arm_speed"], 0.5)
        self.assertFalse(res["dry_run"])
        plugin._running = True
        res = plugin.dispatch("config", {"arm_speed": 0.2})
        self.assertEqual(res["state"], "error")
        self.assertIn("stop", res["error"])


class DryRunStreamTest(unittest.TestCase):
    def test_valid_16_dof_command_applies_and_bad_commands_reject(self):
        clock = Clock()
        with patch.object(arm_servo.time, "monotonic", clock.mono), \
             patch.object(arm_servo.time, "time", clock.wall):
            device = FakeDevice()
            plugin = ArmServoPlugin(device, {"dry_run": True}, "ns")
            plugin._running = True
            plugin._inbox = queue.Queue()
            plugin._arm_session()
            self.assertEqual(plugin._info()["state"], "ready")
            plugin._inbox.put((command(clock), clock.mono()))
            plugin._step()
            self.assertEqual(plugin._info()["dry_run_applied"], 1)
            self.assertEqual(plugin._last_command["verdict"], "applied")
            self.assertEqual(plugin._info()["state"], "running")
            self.assertEqual(device.published, [])  # dry run never writes hardware

            bad = command(clock, seq=2, dof=14)
            plugin._inbox.put((bad, clock.mono()))
            plugin._step()
            self.assertEqual(plugin._last_command["verdict"], "rejected")

            out_of_limits = command(clock, seq=3, values=[100.0] + [0.0] * 15)
            plugin._inbox.put((out_of_limits, clock.mono()))
            plugin._step()
            # The sink's per-step clamp bounds the huge request before it reaches the limiter.
            self.assertEqual(plugin._last_command["verdict"], "clamped")
            self.assertLess(abs(plugin._limiter.q[0]), 0.02)

    def test_missing_observation_stamp_is_rejected(self):
        clock = Clock()
        with patch.object(arm_servo.time, "monotonic", clock.mono), \
             patch.object(arm_servo.time, "time", clock.wall):
            plugin = ArmServoPlugin(FakeDevice(), {"dry_run": True}, "ns")
            plugin._running = True
            plugin._inbox = queue.Queue()
            plugin._arm_session()
            msg = command(clock)
            msg.pop("obs_stamp_ms")
            plugin._inbox.put((msg, clock.mono()))
            plugin._step()
            self.assertEqual(plugin._last_command["verdict"], "rejected")
            self.assertEqual(plugin._info()["dry_run_applied"], 0)


class LiveStreamTest(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.patches = [
            patch.object(arm_servo.time, "monotonic", self.clock.mono),
            patch.object(arm_servo.time, "time", self.clock.wall),
            patch.object(arm_servo.mp, "get_context", return_value=FakeContext()),
            patch.object(ArmServoPlugin, "_loop", lambda _self: None),
            patch.object(ArmServoPlugin, "_ensure_urdf_publisher", lambda _self: None),
        ]
        for p in self.patches:
            p.start()
            self.addCleanup(p.stop)
        self.device = FakeDevice()
        self.plugin = ArmServoPlugin(self.device, {"dry_run": False, "arm_speed": 0.35}, "ns")

    def _start_with_forward_inactive(self):
        self.device.controller_map = {FORWARD: "inactive", **{name: "inactive" for name in JTC}}
        self.device.controller_map[JTC[0]] = "active"
        res = self.plugin.dispatch("start", {"input_topic": "/test/ik"})
        self.assertNotEqual(res.get("state"), "error", res)
        return res

    def test_live_start_switches_controller_publishes_bounded_and_stop_restores(self):
        self._start_with_forward_inactive()
        self.assertEqual(self.device.controller_map[FORWARD], "active")
        self.assertEqual(self.device.controller_map[JTC[0]], "inactive")
        self.assertIn(([FORWARD], [JTC[0]]), [(list(a), list(d)) for a, d in self.device.switches])
        self.assertEqual(self.plugin._info()["state"], "ready")

        target = [0.5] + [0.0] * 15
        self.plugin._inbox.put((command(self.clock, values=target), self.clock.mono()))
        for _ in range(40):
            self.clock.advance(0.02)
            self.plugin._step()
        self.assertTrue(self.device.published)
        first = self.device.published[0]
        self.assertEqual(len(first), 16)
        # first published target starts from the measured pose and is speed bounded
        self.assertLessEqual(abs(first[0]), 0.35 * 0.02 + 1e-9)
        last = self.device.published[-1]
        self.assertGreater(last[0], 0.0)
        self.assertLessEqual(last[0], 0.5)
        for before, after in zip(self.device.published, self.device.published[1:]):
            for b, a in zip(before, after):
                self.assertLessEqual(abs(a - b), 0.35 * 0.02 + 1e-6)

        res = self.plugin.dispatch("stop", {})
        self.assertEqual(res["state"], "idle")
        self.assertEqual(self.device.controller_map[JTC[0]], "active")
        self.assertEqual(self.device.controller_map[FORWARD], "inactive")
        self.assertEqual(self.plugin._info()["state"], "idle")

    def test_watchdog_holds_pose_and_next_command_resumes(self):
        self._start_with_forward_inactive()
        target = [0.4] + [0.0] * 15
        self.plugin._inbox.put((command(self.clock, values=target), self.clock.mono()))
        for _ in range(15):
            self.clock.advance(0.02)
            self.plugin._step()
        moving = self.plugin._info()["held_pose"]
        self.assertGreater(moving[0], 0.0)
        # Advance well past ttl/watchdog: sink watchdog / expiry sets hold target.
        self.clock.advance(2.0)
        self.plugin._step()
        held = self.plugin._info()["held_pose"]
        count = len(self.device.published)
        for _ in range(5):
            self.clock.advance(0.02)
            self.plugin._step()
        self.assertEqual(self.plugin._info()["held_pose"], held)
        self.assertEqual(len(self.device.published), count + 5)
        self.assertTrue(all(abs(v - h) < 1e-9 for v, h in zip(self.device.published[-1], held)))
        # New valid command can move again.
        self.device.measured = list(held)
        self.plugin._inbox.put((command(self.clock, seq=2, values=[0.0] * 16), self.clock.monotonic() if hasattr(self.clock, "monotonic") else self.clock.mono()))
        self.clock.advance(0.02)
        self.plugin._step()
        self.assertEqual(self.plugin._last_command["verdict"], "applied")

    def test_pause_for_explicit_command_restores_and_resume_rearms(self):
        self._start_with_forward_inactive()
        self.plugin.pause_for_explicit_command()
        self.assertTrue(self.plugin._info()["state"] == "paused")
        self.assertEqual(self.device.controller_map[JTC[0]], "active")
        self.assertEqual(self.device.controller_map[FORWARD], "inactive")
        res = self.plugin.dispatch("resume", {})
        self.assertEqual(res["state"], "ready")
        self.assertEqual(self.device.controller_map[FORWARD], "active")
        self.assertEqual(self.device.controller_map[JTC[0]], "inactive")

    def test_start_pause_resume_stop_dispatch_lifecycle(self):
        res = self.plugin.dispatch("start", {"input_topic": "/test/ik"})
        self.assertNotEqual(res.get("state"), "error", res)
        self.assertEqual(res["state"], "ready")
        res = self.plugin.dispatch("start", {"input_topic": "/other/ik"})
        self.assertEqual(res["state"], "error")
        self.assertEqual(self.plugin.dispatch("pause")["state"], "paused")
        self.assertEqual(self.plugin.dispatch("resume")["state"], "ready")
        res = self.plugin.dispatch("stop")
        self.assertEqual(res["state"], "idle")
        res = self.plugin.dispatch("stop")
        self.assertEqual(res["state"], "idle")

    def test_publisher_unmatched_pauses_and_restores(self):
        self._start_with_forward_inactive()
        self.device._dual_arm_pub.count = 0
        self.clock.advance(0.02)
        self.plugin._step()
        self.assertEqual(self.plugin._info()["state"], "paused")
        self.assertIn("subscriber", self.plugin._info()["error"])
        self.assertEqual(self.device.controller_map[JTC[0]], "active")


class LocalStreamTest(unittest.TestCase):
    def test_local_stream_uses_same_sink_limiter_and_publisher(self):
        device = FakeDevice()
        plugin = ArmServoPlugin(device, {"dry_run": True, "arm_speed": 0.35}, "ns")
        with patch.object(ArmServoPlugin, "_loop", lambda _self: None):
            started = plugin.start_local(dry_run=False)
            self.assertEqual(started["state"], "ready")
            self.assertTrue(started["local_mode"])
            self.assertEqual(started["input"], "")
            self.assertEqual(started["urdf_published"], False)
            submitted = plugin.submit_local([0.1] + [0.0] * 15)
            self.assertTrue(submitted["applied"])
            self.assertEqual(plugin._info()["state"], "running")
            plugin._last_step -= 0.02  # let the limiter advance one control period
            plugin._step()
            self.assertTrue(device.published)
            self.assertEqual(len(device.published[-1]), 16)
            self.assertGreater(abs(device.published[-1][0]), 0.0)
            self.assertEqual(device.published[-1][0], plugin._info()["last_values"][0])
            stopped = plugin.stop_local()
            self.assertEqual(stopped["state"], "idle")
            self.assertFalse(plugin._info()["local_mode"])
            self.assertIsNone(plugin._sink)

    def test_local_live_start_switches_controller_and_stop_restores_it(self):
        device = FakeDevice()
        device.controller_map = {FORWARD: "inactive", JTC[0]: "active", JTC[1]: "inactive"}
        plugin = ArmServoPlugin(device, {"dry_run": True}, "ns")
        with patch.object(ArmServoPlugin, "_loop", lambda _self: None):
            started = plugin.start_local(dry_run=False)
            self.assertEqual(started["state"], "ready")
            self.assertEqual(device.controller_map[FORWARD], "active")
            self.assertEqual(device.controller_map[JTC[0]], "inactive")
            plugin.stop_local()
            self.assertEqual(device.controller_map[FORWARD], "inactive")
            self.assertEqual(device.controller_map[JTC[0]], "active")

    def test_local_live_start_respects_teleop_owner_and_requires_feedback(self):
        device = FakeDevice()
        plugin = ArmServoPlugin(device, {"dry_run": True}, "ns")
        device._teleop_active = True
        with self.assertRaisesRegex(RuntimeError, "teleop_control"):
            plugin.start_local(dry_run=False)
        device._teleop_active = False
        device.measured = None
        with self.assertRaisesRegex(RuntimeError, "joint"):
            plugin.start_local(dry_run=False)
        self.assertFalse(plugin._running)


if __name__ == "__main__":
    unittest.main()
