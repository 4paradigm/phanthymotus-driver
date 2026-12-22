"""Unit tests for the Franka FR3 motus.control/1 servo card."""

from __future__ import annotations

from pathlib import Path
import sys
import threading
import types
import time
import unittest
from unittest import mock

import yaml

from common.control import Verdict, parse_descriptor
from common.vendor_runtime import DriverBundle
from franka.fr3 import hardware
from franka.fr3.servo import (
    ARM_JOINT_NAMES,
    FrankaServoPlugin,
    GRIPPER_JOINT_NAME,
    NODE_DESTROY_GRACE_S,
    build_descriptor,
)


class FakeClock:
    def __init__(self, now_ms: int = 1_000_000):
        self.now = now_ms

    def __call__(self) -> int:
        return self.now

    def advance(self, ms: int):
        self.now += ms


def make_command(clock: FakeClock, values, *, seq=1, ttl_ms=100, **overrides):
    vals = list(values)
    payload = {
        "schema": "motus.control/1",
        "seq": seq,
        "stamp_ms": clock.now,
        "obs_stamp_ms": clock.now,
        "ttl_ms": ttl_ms,
        "source": "vla",
        "priority": 50,
        "mode": "joint_position",
        "dof": len(vals),
        "values": vals,
    }
    payload.update(overrides)
    return payload


class _FakeArmSession:
    def __init__(self, q=None):
        self.q = list(q) if q is not None else [0.0, -0.2, 0.0, -1.5, 0.0, 1.5, 0.0]
        self.targets = []
        self.stopped = []
        self.waited = []
        self._seq = 0

    def start_servo(self, owner, *, max_speed_rad_s, watchdog_s):
        self._seq += 1
        return f"servo-{self._seq}"

    def send_servo_target(self, owner, command_id, target_rad):
        self.targets.append(list(target_rad))

    def stop_motion(self, owner=None, command_id=None):
        self.stopped.append((owner, command_id))
        return {"status": "stopping"}

    def wait(self, command_id, timeout=None):
        self.waited.append((command_id, timeout))
        return {"status": "idle"}

    def snapshot(self):
        return {
            "connected": True,
            "q": list(self.q),
            "data_age_ms": 5,
            "timestamp_ms": 1000,
            "capture_timestamp_ms": 1000,
        }


class _FakeGripperSession:
    def __init__(self, width=0.08):
        self.width = width
        self.max_width = 0.08
        self.commands = []
        self.stops = 0

    def snapshot(self):
        return {
            "connected": True,
            "control_ready": True,
            "width": self.width,
            "max_width": self.max_width,
            "data_age_ms": 5,
            "timestamp_ms": 1000,
            "capture_timestamp_ms": 1000,
            "motion": {"status": "idle"},
        }

    def command(self, owner, action, **kwargs):
        self.commands.append(kwargs.get("width_m"))
        return f"grip-{len(self.commands)}"

    def stop_gripper(self, owner):
        self.stops += 1
        return {"command_id": f"stop-{self.stops}", "status": "succeeded"}

    def motion(self, command_id):
        return {"command_id": command_id, "status": "succeeded"}

    def wait(self, command_id, timeout=None):
        return {"command_id": command_id, "status": "succeeded"}


class _FakeMgr:
    def __init__(self, sess):
        self.sess = sess
        self.acquired = []
        self.released = []

    def acquire(self, ip, owner):
        self.acquired.append((ip, owner))
        return self.sess

    def release(self, ip, owner):
        self.released.append((ip, owner))


class FrankaServoTests(unittest.TestCase):
    def setUp(self):
        self.clock = FakeClock()
        self.arm_sess = _FakeArmSession()
        self.grip_sess = _FakeGripperSession()
        self.arm_mgr = _FakeMgr(self.arm_sess)
        self.grip_mgr = _FakeMgr(self.grip_sess)
        self.measured_state = [0.0, -0.2, 0.0, -1.5, 0.0, 1.5, 0.0, 0.0]
        self.plugin = FrankaServoPlugin(
            {},
            namespace="franka",
            ros2=object(),
            manager=self.arm_mgr,
            gripper_manager=self.grip_mgr,
            clock=self.clock,
            wall_clock=self.clock,
        )
        self.plugin._open = lambda *_args: None
        self.addCleanup(self.plugin.stop)
        self.bundle = DriverBundle([self.plugin])

    def test_pause_does_not_wait_for_blocked_command_and_resume_waits_for_drain(self):
        entered = threading.Event()
        release = threading.Event()
        paused = threading.Event()
        results = []

        def blocked_start_servo(*_args, **_kwargs):
            entered.set()
            release.wait(5)
            return "servo-blocked"

        self.arm_sess.start_servo = blocked_start_servo
        self.assertEqual(self.plugin.dispatch("start", {
            "input_topic": "/vla/control/joint", "confirm_motion": True,
            "robot_ip": "172.16.0.3",
        })["state"], "running")
        worker = threading.Thread(target=lambda: results.append(
            self.plugin.ingest(make_command(self.clock, self.measured_state))))

        def pause():
            self.plugin.dispatch("pause", {})
            paused.set()

        worker.start()
        interrupt = threading.Thread(target=pause)
        try:
            self.assertTrue(entered.wait(1))
            interrupt.start()
            self.assertTrue(paused.wait(1))
            self.assertEqual(self.grip_sess.stops, 1)
            self.assertEqual(self.plugin.dispatch("resume", {})["state"], "error")
        finally:
            release.set()
            worker.join(2)
            if interrupt.ident is not None:
                interrupt.join(2)
        self.assertEqual(results, [None])
        self.assertEqual(self.plugin.dispatch("resume", {})["state"], "running")

    def test_persistent_apply_failures_are_counted_and_sampled(self):
        def fail(*_args, **_kwargs):
            raise RuntimeError("PRIVATE\nexception detail")

        self.grip_sess.command = fail
        self.assertEqual(self.plugin.dispatch("start", {
            "input_topic": "/vla/control/joint", "confirm_motion": True,
            "robot_ip": "172.16.0.3",
        })["state"], "running")
        cmd = list(self.measured_state)
        cmd[7] = 1.0
        with self.assertLogs("franka.fr3.servo", level="WARNING") as captured:
            for seq in range(1, 106):
                verdict = self.plugin.ingest(make_command(self.clock, cmd, seq=seq))
                self.assertEqual(verdict.verdict, Verdict.REJECTED)
        self.assertEqual(len(captured.output), 2)
        self.assertNotIn("PRIVATE", "\n".join(captured.output))

    def test_pause_serializes_with_an_in_flight_arm_write(self):
        entered, release, paused = (threading.Event() for _ in range(3))
        self.assertEqual(self.plugin.dispatch("start", {
            "input_topic": "/vla/control/joint", "confirm_motion": True,
            "robot_ip": "172.16.0.3",
        })["state"], "running")
        session = mock.Mock()
        target = self.measured_state[:7]
        sink = self.plugin._sink

        def write(*_):
            entered.set()
            release.wait(3)

        def pause():
            self.plugin.dispatch("pause", {})
            paused.set()

        session.send_servo_target.side_effect = write
        sender = threading.Thread(target=self.plugin._send_arm_target,
                                  args=(sink, session, "active", target))
        interrupt = threading.Thread(target=pause)
        sender.start()
        try:
            self.assertTrue(entered.wait(1))
            interrupt.start()
            self.assertFalse(paused.wait(0.05))
        finally:
            release.set()
            sender.join(2)
            if interrupt.ident is not None:
                interrupt.join(2)
        self.assertTrue(paused.is_set())
        with self.assertRaisesRegex(RuntimeError, "cancelled"):
            self.plugin._send_arm_target(sink, session, "active", target)
        self.assertEqual(session.send_servo_target.call_count, 1)

    def test_short_frame_interval_clamps_joint_speed_instead_of_rejecting(self):
        self.assertEqual(self.plugin.dispatch("start", {
            "input_topic": "/vla/control/joint", "confirm_motion": True,
            "robot_ip": "172.16.0.3",
        })["state"], "running")
        self.plugin.ingest(make_command(self.clock, self.measured_state, seq=1))
        self.clock.advance(27)
        target = list(self.measured_state)
        target[0] += 0.02
        outcome = self.plugin.ingest(make_command(self.clock, target, seq=2))
        self.assertEqual(outcome.verdict, Verdict.CLAMPED)
        self.assertAlmostEqual(self.arm_sess.targets[-1][0], hardware.MAX_JOINT_SPEED_RAD_S * 0.027)

    def test_watchdog_escalation_does_not_hold_the_command_lock_during_stop(self):
        entered = threading.Event()
        release = threading.Event()
        self.addCleanup(release.set)

        def blocked_stop():
            entered.set()
            release.wait(3)

        self.assertEqual(self.plugin.dispatch("start", {
            "input_topic": "/vla/control/joint", "confirm_motion": True,
            "robot_ip": "172.16.0.3",
        })["state"], "running")
        self.assertEqual(self.plugin.ingest(
            make_command(self.clock, self.measured_state)).verdict, Verdict.APPLIED)
        self.plugin._stop_and_wait = lambda *_: blocked_stop()
        for _ in range(10):
            self.clock.advance(250)
            self.plugin._tick()
        self.assertTrue(entered.wait(0.5))
        try:
            self.assertTrue(self.plugin._command_lock.acquire(blocking=False))
            self.plugin._command_lock.release()
            self.assertTrue(self.plugin.dispatch("info", {})["sink"]["stood_down"])
            self.assertIsNone(self.plugin.ingest(
                make_command(self.clock, self.measured_state, seq=2)))
            self.assertEqual(self.plugin.dispatch("resume", {})["state"], "error")
        finally:
            release.set()

    def test_open_registers_on_executor_core_and_stop_removes_and_destroys_node(self):
        fake_executor = mock.Mock()
        fake_ros2 = mock.Mock(ctx_core=object(), executor_core=fake_executor)
        fake_node = mock.Mock()
        fake_node.create_publisher.return_value = mock.Mock()
        rclpy_mod = types.ModuleType("rclpy")
        rclpy_node_mod = types.ModuleType("rclpy.node")
        rclpy_node_mod.Node = mock.Mock(return_value=fake_node)
        rclpy_qos_mod = types.ModuleType("rclpy.qos")
        rclpy_qos_mod.QoSProfile = mock.Mock(return_value=object())
        rclpy_qos_mod.ReliabilityPolicy = types.SimpleNamespace(BEST_EFFORT=1)
        rclpy_qos_mod.HistoryPolicy = types.SimpleNamespace(KEEP_LAST=1)
        rclpy_qos_mod.DurabilityPolicy = types.SimpleNamespace(VOLATILE=1)
        std_msgs_mod = types.ModuleType("std_msgs")
        std_msgs_msg_mod = types.ModuleType("std_msgs.msg")
        std_msgs_msg_mod.String = object
        plugin = FrankaServoPlugin(
            {},
            namespace="franka",
            ros2=fake_ros2,
            manager=self.arm_mgr,
            gripper_manager=self.grip_mgr,
            clock=self.clock,
            wall_clock=self.clock,
        )
        self.addCleanup(plugin.stop)
        with mock.patch.dict(sys.modules, {
            "rclpy": rclpy_mod,
            "rclpy.node": rclpy_node_mod,
            "rclpy.qos": rclpy_qos_mod,
            "std_msgs": std_msgs_mod,
            "std_msgs.msg": std_msgs_msg_mod,
        }):
            started = plugin.dispatch(
                "start",
                {
                    "_tool_name": "servo",
                    "input_topic": "/vla/control/joint",
                    "robot_ip": "172.16.0.3",
                    "confirm_motion": True,
                },
            )
        self.assertEqual(started["state"], "running")
        fake_executor.add_node.assert_called_once_with(fake_node)
        plugin.dispatch("stop", {})
        fake_executor.remove_node.assert_called_once_with(fake_node)
        fake_node.destroy_node.assert_called_once()

    def test_concurrent_stop_during_open_destroys_node_and_avoids_double_release(self):
        entered = threading.Event()
        release = threading.Event()
        self.addCleanup(release.set)
        fake_executor = mock.Mock()
        fake_executor.add_node.side_effect = lambda _node: (entered.set(), release.wait(2))
        fake_ros2 = mock.Mock(ctx_core=object(), executor_core=fake_executor)
        fake_node = mock.Mock()
        fake_node.create_publisher.return_value = mock.Mock()
        rclpy_mod = types.ModuleType("rclpy")
        rclpy_node_mod = types.ModuleType("rclpy.node")
        rclpy_node_mod.Node = mock.Mock(return_value=fake_node)
        rclpy_qos_mod = types.ModuleType("rclpy.qos")
        rclpy_qos_mod.QoSProfile = mock.Mock(return_value=object())
        rclpy_qos_mod.ReliabilityPolicy = types.SimpleNamespace(BEST_EFFORT=1)
        rclpy_qos_mod.HistoryPolicy = types.SimpleNamespace(KEEP_LAST=1)
        rclpy_qos_mod.DurabilityPolicy = types.SimpleNamespace(VOLATILE=1)
        std_msgs_mod = types.ModuleType("std_msgs")
        std_msgs_msg_mod = types.ModuleType("std_msgs.msg")
        std_msgs_msg_mod.String = object
        arm_mgr = _FakeMgr(self.arm_sess)
        grip_mgr = _FakeMgr(self.grip_sess)
        plugin = FrankaServoPlugin(
            {},
            namespace="franka",
            ros2=fake_ros2,
            manager=arm_mgr,
            gripper_manager=grip_mgr,
            clock=self.clock,
            wall_clock=self.clock,
        )
        self.addCleanup(plugin.stop)
        start_out = []
        with mock.patch.dict(sys.modules, {
            "rclpy": rclpy_mod,
            "rclpy.node": rclpy_node_mod,
            "rclpy.qos": rclpy_qos_mod,
            "std_msgs": std_msgs_mod,
            "std_msgs.msg": std_msgs_msg_mod,
        }):
            t = threading.Thread(
                target=lambda: start_out.append(
                    plugin.dispatch(
                        "start",
                        {"input_topic": "/vla/control/joint", "robot_ip": "172.16.0.3", "confirm_motion": True},
                    )
                )
            )
            t.start()
            self.assertTrue(entered.wait(1))
            stop_res = plugin.dispatch("stop", {})
            release.set()
            t.join(2)
        self.assertEqual(stop_res["state"], "idle")
        self.assertEqual(start_out[0]["state"], "idle")
        self.assertIsNone(plugin._node)
        fake_executor.remove_node.assert_called_once_with(fake_node)
        fake_node.destroy_node.assert_called_once()
        self.assertEqual(len(arm_mgr.released), 1)
        self.assertEqual(len(grip_mgr.released), 1)

    def test_descriptor_conforms_to_motus_control_1(self):
        raw = build_descriptor(30.0, include_gripper=True)
        parsed = parse_descriptor(raw)
        self.assertEqual(parsed.dof, 8)
        self.assertEqual(list(parsed.joint_names), [*ARM_JOINT_NAMES, GRIPPER_JOINT_NAME])
        self.assertEqual([g["name"] for g in raw["groups"]], ["arm", "gripper"])
        self.assertEqual(parsed.resources, ("arm",))
        self.assertEqual(raw["limits"]["max_velocity"][:7],
                         [hardware.MAX_JOINT_SPEED_RAD_S] * 7)
        self.assertIsNone(raw["force_torque"])
        self.assertNotIn("urdf_ref", raw)
        self.assertEqual(raw["control_interface"], "motus.control/1")

        arm_only = build_descriptor(30.0, include_gripper=False)
        parsed_arm = parse_descriptor(arm_only)
        self.assertEqual(parsed_arm.dof, 7)
        self.assertEqual([g["name"] for g in arm_only["groups"]], ["arm"])
        self.assertEqual(arm_only["urdf_ref"], "model")

    def test_tool_schema_and_interrupt_hooks(self):
        tools = self.bundle.get_all_tools()
        self.assertEqual(len(tools), 1)
        spec = tools[0]
        self.assertEqual(spec["name"], "servo")
        self.assertEqual(spec["type"], "actuator")
        self.assertEqual(set(spec["inputSchema"]["properties"]["action"]["enum"]), {"pause", "resume"})
        self.assertEqual(spec["inputSchema"]["x-hooks"]["on_interrupt_motion"], {"action": "pause"})
        self.assertEqual(spec["inputSchema"]["x-hooks"]["on_interrupt_all"], {"action": "pause"})
        self.assertEqual(spec["inputSchema"]["x-resource"], ["arm"])
        self.assertEqual(spec["topic_in"][0]["format"], "control/joint")
        self.assertEqual(spec["topic_out"][0]["format"], "state/joint")
        self.assertEqual(spec["topic_out"][0]["topic"], "/franka/servo/state")

    def test_start_requires_operator_confirmation(self):
        missing = self.plugin.dispatch(
            "start",
            {"_tool_name": "servo", "input_topic": "/vla/control/joint", "robot_ip": "172.16.0.3"},
        )
        self.assertEqual(missing["state"], "error")
        self.assertIn("confirm_motion", missing["message"])
        self.assertEqual(self.plugin.dispatch("info", {"_tool_name": "servo"})["state"], "idle")

        # Configuring confirm_motion via canvas configSchema allows canvas start without extra start args.
        self.plugin.dispatch(
            "config",
            {"_tool_name": "servo", "confirm_motion": True, "robot_ip": "172.16.0.3"},
        )
        started = self.plugin.dispatch(
            "start",
            {"_tool_name": "servo", "input_topic": "/vla/control/joint"},
        )
        self.assertEqual(started["state"], "running")
        self.plugin.dispatch("stop", {"_tool_name": "servo"})

    def test_start_ingest_pause_resume_and_hard_limit_rejection(self):
        started = self.plugin.dispatch(
            "start",
            {
                "_tool_name": "servo",
                "input_topic": "/vla/control/joint",
                "robot_ip": "172.16.0.3",
                "confirm_motion": True,
            },
        )
        self.assertEqual(started["state"], "running")

        valid_q = [0.0, -0.2, 0.0, -1.5, 0.0, 1.5, 0.0, 0.0]
        outcome = self.plugin.ingest(make_command(self.clock, valid_q, seq=1))
        self.assertEqual(outcome.verdict, Verdict.APPLIED)
        self.assertEqual(len(self.arm_sess.targets), 1)

        # Out-of-range joint 4 (above -0.1169 rad) must be rejected by ControlSink.
        self.clock.advance(33)
        bad_q = [0.0, -0.2, 0.0, 0.5, 0.0, 1.5, 0.0, 0.0]
        rejected = self.plugin.ingest(make_command(self.clock, bad_q, seq=2))
        self.assertEqual(rejected.verdict, Verdict.REJECTED)
        self.assertEqual(len(self.arm_sess.targets), 1)

        # Pause halts motion and drops incoming frames until resumed.
        with self.assertLogs("franka.fr3.servo", level="WARNING") as pause_logs:
            paused = self.plugin.dispatch("pause", {"_tool_name": "servo"})
        self.assertEqual(paused["state"], "paused")
        self.assertGreaterEqual(len(self.arm_sess.stopped), 1)
        self.assertGreaterEqual(self.grip_sess.stops, 1)
        self.assertTrue(any("transition=held reason=pause" in line for line in pause_logs.output))
        self.clock.advance(33)
        self.assertIsNone(self.plugin.ingest(make_command(self.clock, valid_q, seq=3)))

        # Resume announces armed state; first applied command announces motion_resumed.
        with self.assertLogs("franka.fr3.servo", level="WARNING") as resume_logs:
            resumed = self.plugin.dispatch("resume", {"_tool_name": "servo"})
            self.assertEqual(resumed["state"], "running")
            self.clock.advance(33)
            outcome2 = self.plugin.ingest(make_command(self.clock, valid_q, seq=4))
        self.assertEqual(outcome2.verdict, Verdict.APPLIED)
        self.assertEqual(len(self.arm_sess.targets), 2)
        self.assertTrue(any("transition=resume_armed" in line for line in resume_logs.output))
        self.assertTrue(any("transition=motion_resumed reason=first_command_after_pause" in line for line in resume_logs.output))

        # Watchdog expiry announces held once across repeated silent periods,
        # and next valid command announces motion_resumed.
        with self.assertLogs("franka.fr3.servo", level="WARNING") as wd_logs:
            self.clock.advance(250)
            self.plugin._sink.tick()
            self.clock.advance(250)
            self.plugin._sink.tick()
            self.clock.advance(33)
            outcome3 = self.plugin.ingest(make_command(self.clock, valid_q, seq=5))
        self.assertEqual(outcome3.verdict, Verdict.APPLIED)
        self.assertEqual(sum("transition=held reason=watchdog" in l for l in wd_logs.output), 1)
        self.assertTrue(any("transition=motion_resumed reason=first_command_after_watchdog" in l for l in wd_logs.output))

        stopped = self.plugin.dispatch("stop", {"_tool_name": "servo"})
        self.assertEqual(stopped["state"], "idle")
        # _stop() waits for native stop confirmation before releasing sessions.
        self.assertGreaterEqual(len(self.arm_sess.waited), 1)
        self.assertEqual(len(self.arm_mgr.released), 1)

    def test_manifest_and_dockerfile_include_servo(self):
        driver_dir = Path(__file__).resolve().parents[1] / "franka" / "fr3"
        manifest = yaml.safe_load((driver_dir / "driver.yaml").read_text(encoding="utf-8"))
        cards = {entry["name"]: entry["type"] for entry in manifest["cards"]}
        self.assertEqual(cards.get("servo"), "actuator")
        dockerfile = (driver_dir / "Dockerfile").read_text(encoding="utf-8")
        self.assertIn("servo.py", dockerfile)

    def test_native_session_streaming_servo_lifecycle(self):
        class FakeNativeSession:
            def __init__(self):
                self.started = []
                self.targets = []
                self.stopped = []
                self._seq = 0

            def start_servo(self, owner, *, max_speed_rad_s, watchdog_s):
                self._seq += 1
                cmd_id = f"servo-cmd-{self._seq}"
                self.started.append((owner, cmd_id, max_speed_rad_s, watchdog_s))
                return cmd_id

            def send_servo_target(self, owner, command_id, target_rad):
                self.targets.append((owner, command_id, list(target_rad)))

            def stop_motion(self, owner=None, command_id=None):
                self.stopped.append((owner, command_id))
                return {"status": "stopping"}

            def snapshot(self):
                return {
                    "connected": True,
                    "q": [0.0, -0.2, 0.0, -1.5, 0.0, 1.5, 0.0],
                    "data_age_ms": 5,
                    "timestamp_ms": 1000,
            "capture_timestamp_ms": 1000,
                }

        class FakeManager:
            def __init__(self, sess):
                self.sess = sess
                self.acquired = []
                self.released = []

            def acquire(self, ip, owner):
                self.acquired.append((ip, owner))
                return self.sess

            def release(self, ip, owner):
                self.released.append((ip, owner))

        fake_sess = FakeNativeSession()
        fake_mgr = FakeManager(fake_sess)
        clock = FakeClock()
        plugin = FrankaServoPlugin(
            {},
            namespace="franka",
            ros2=None,
            manager=fake_mgr,
            clock=clock,
            wall_clock=clock,
        )
        # Allow unit test without ROS context by bypassing _subscribe directly.
        plugin._open = lambda *_args: None
        plugin._ros2 = object()
        self.addCleanup(plugin.stop)

        started = plugin.dispatch(
            "start",
            {
                "_tool_name": "servo",
                "input_topic": "/vla/control/joint",
                "robot_ip": "172.16.0.3",
                "confirm_motion": True,
            },
        )
        self.assertEqual(started["state"], "running")
        self.assertEqual(len(fake_mgr.acquired), 1)

        q1 = [0.0, -0.2, 0.0, -1.5, 0.0, 1.5, 0.0]
        q2 = [0.002, -0.2, 0.0, -1.5, 0.0, 1.5, 0.0]
        self.assertEqual(plugin.ingest(make_command(clock, q1, seq=1)).verdict, Verdict.APPLIED)
        clock.advance(33)
        self.assertEqual(plugin.ingest(make_command(clock, q2, seq=2)).verdict, Verdict.APPLIED)
        # Single SERVO_START reused across multiple streamed targets (7 arm joints forwarded).
        self.assertEqual(len(fake_sess.started), 1)
        self.assertEqual(len(fake_sess.targets), 2)
        self.assertEqual(len(fake_sess.targets[0][2]), 7)
        self.assertEqual(fake_sess.targets[0][1], "servo-cmd-1")
        self.assertEqual(fake_sess.targets[1][1], "servo-cmd-1")

        # Pause stops active native servo; resume starts a fresh native servo session on next command.
        plugin.dispatch("pause", {"_tool_name": "servo"})
        self.assertEqual(len(fake_sess.stopped), 1)
        plugin.dispatch("resume", {"_tool_name": "servo"})
        clock.advance(33)
        self.assertEqual(plugin.ingest(make_command(clock, q2, seq=3)).verdict, Verdict.APPLIED)
        self.assertEqual(len(fake_sess.started), 2)
        self.assertEqual(fake_sess.targets[2][1], "servo-cmd-2")

        plugin.dispatch("stop", {"_tool_name": "servo"})
        self.assertEqual(len(fake_mgr.released), 1)

    def test_async_native_servo_rejection_transitions_session_and_rearms_or_rejects(self):
        """Exercise real RobotSession._accept_event on async native servo/rejected."""
        sent_lines = []
        session = object.__new__(hardware.RobotSession)
        session.address = "172.16.0.3"
        session._stale_after = 2.0
        session._motion_stop_timeout = 1.0
        session._stop_timeout = 0.5
        session._lock = threading.Lock()
        session._changed = threading.Condition(session._lock)
        session._stop = threading.Event()
        session._closing = False
        session._had_motion = False
        session._connection_broken = False
        session._owners = set()
        session._motions = {}
        session._active = None
        session._latest_motion = None
        session._state = "connected"
        session._error = None
        session._received = time.monotonic()
        session._sample = {
            "q": [0.0, -0.2, 0.0, -1.5, 0.0, 1.5, 0.0],
            "q_d": [0.0, -0.2, 0.0, -1.5, 0.0, 1.5, 0.0],
            "dq": [0.0] * 7,
            "tau_J": [0.0] * 7,
            "robot_mode": 1,
            "control_ready": True,
            "control_error": None,
            "timestamp_ms": 1000,
            "capture_timestamp_ms": 1000,
        }
        session._send_locked = sent_lines.append

        class SingleSessionManager:
            def acquire(self, _ip, owner):
                session.register_owner(owner)
                return session

            def release(self, _ip, owner):
                session.release_owner(owner)

        clock = FakeClock()
        plugin = FrankaServoPlugin(
            {},
            namespace="franka",
            ros2=object(),
            manager=SingleSessionManager(),
            clock=clock,
            wall_clock=clock,
        )
        plugin._open = lambda *_args: None
        self.addCleanup(plugin.stop)

        started = plugin.dispatch(
            "start",
            {
                "_tool_name": "servo",
                "input_topic": "/vla/control/joint",
                "robot_ip": "172.16.0.3",
                "confirm_motion": True,
            },
        )
        self.assertEqual(started["state"], "running")

        q1 = [0.0, -0.2, 0.0, -1.5, 0.0, 1.5, 0.0]
        self.assertEqual(plugin.ingest(make_command(clock, q1, seq=1)).verdict, Verdict.APPLIED)
        first_cmd_id = plugin._servo_command_id
        self.assertIsNotNone(first_cmd_id)

        # Waiter watching first_cmd_id must be woken when native emits servo/rejected.
        wait_results = []
        waiter = threading.Thread(
            target=lambda: wait_results.append(session.wait(first_cmd_id, timeout=1.0))
        )
        waiter.start()
        session._accept_event(
            {
                "event": "servo",
                "command_id": first_cmd_id,
                "status": "rejected",
                "error": "No active servo session matches this ID",
            }
        )
        waiter.join(timeout=1.0)
        self.assertFalse(waiter.is_alive())
        self.assertEqual(wait_results[0]["status"], "rejected")
        self.assertIn("No active servo session", wait_results[0]["error"])
        self.assertIsNone(session._active)

        # While control_ready remains True, the next frame detects terminal "rejected"
        # and re-arms a fresh SERVO_START rather than streaming against the dead ID.
        session._received = time.monotonic()
        clock.advance(33)
        q2 = [0.002, -0.2, 0.0, -1.5, 0.0, 1.5, 0.0]
        self.assertEqual(plugin.ingest(make_command(clock, q2, seq=2)).verdict, Verdict.APPLIED)
        second_cmd_id = plugin._servo_command_id
        self.assertNotEqual(second_cmd_id, first_cmd_id)
        self.assertTrue(any(line.startswith(f"SERVO_START {second_cmd_id} ") for line in sent_lines))

        # If native rejects again AND hardware is no longer control_ready, ingest()
        # must NOT falsely report APPLIED — it must surface Verdict.REJECTED.
        session._accept_event(
            {
                "event": "servo",
                "command_id": second_cmd_id,
                "status": "rejected",
                "error": "Robot entered reflex mode",
            }
        )
        session._sample["control_ready"] = False
        session._sample["control_error"] = "Robot is in reflex mode"
        session._received = time.monotonic()
        clock.advance(33)
        q3 = [0.004, -0.2, 0.0, -1.5, 0.0, 1.5, 0.0]
        failed_outcome = plugin.ingest(make_command(clock, q3, seq=3))
        self.assertEqual(failed_outcome.verdict, Verdict.REJECTED)
        self.assertIn("reflex mode", failed_outcome.reason)
        info = plugin.dispatch("info", {"_tool_name": "servo"})
        self.assertEqual(info["last_outcome"]["verdict"], "rejected")
        self.assertEqual(info["sink"]["counters"].get("applied"), 2)
        self.assertEqual(info["apply_errors"], 1)

    def test_gripper_availability_gating_and_matching_state_feedback(self):
        class FakeArmSession:
            def __init__(self):
                self.targets = []

            def start_servo(self, owner, *, max_speed_rad_s, watchdog_s):
                return "arm-servo-1"

            def send_servo_target(self, owner, command_id, target_rad):
                self.targets.append(list(target_rad))

            def stop_motion(self, owner=None, command_id=None):
                return {"status": "stopping"}

            def snapshot(self):
                return {
                    "connected": True,
                    "q": [0.1, -0.2, 0.0, -1.5, 0.0, 1.5, 0.0],
                    "timestamp_ms": 2000,
                    "capture_timestamp_ms": 1900,
                }

        class FakeGripperSession:
            def __init__(self):
                self.control_ready = True
                self.fail_command = False
                self.width = 0.04
                self.max_width = 0.08
                self.commands = []

            def snapshot(self):
                return {
                    "connected": True,
                    "control_ready": self.control_ready,
                    "control_error": None if self.control_ready else "Gripper not homed",
                    "width": self.width,
                    "max_width": self.max_width,
                    "timestamp_ms": 1950,
                    "capture_timestamp_ms": 1925,
                    "motion": {"status": "idle"},
                }

            def command(self, owner, action, **kwargs):
                if self.fail_command:
                    raise RuntimeError("Franka Hand disconnected during command")
                self.commands.append((owner, action, kwargs))

        class FakeMgr:
            def __init__(self, sess, fail=False):
                self.sess = sess
                self.fail = fail
                self.released = []

            def acquire(self, ip, owner):
                if self.fail:
                    raise RuntimeError("hand disconnected")
                return self.sess

            def release(self, ip, owner):
                self.released.append((ip, owner))

        # 1) Start must fail and release the arm session if advertised gripper cannot be acquired.
        arm_mgr = FakeMgr(FakeArmSession())
        bad_grip_mgr = FakeMgr(None, fail=True)
        clock = FakeClock()
        failing = FrankaServoPlugin(
            {},
            namespace="franka",
            ros2=object(),
            manager=arm_mgr,
            gripper_manager=bad_grip_mgr,
            clock=clock,
            wall_clock=clock,
        )
        failing._open = lambda *_args: None
        self.addCleanup(failing.stop)
        err = failing.dispatch(
            "start",
            {
                "_tool_name": "servo",
                "input_topic": "/vla/control/joint",
                "robot_ip": "172.16.0.3",
                "confirm_motion": True,
            },
        )
        self.assertEqual(err["state"], "error")
        self.assertIn("gripper", err["message"].lower())
        self.assertEqual(len(arm_mgr.released), 1)

        # 2) When gripper is ready, 8-DOF commands apply and state_vector() matches descriptor;
        #    when gripper becomes not control_ready, ingest() returns Verdict.REJECTED.
        arm_sess = FakeArmSession()
        grip_sess = FakeGripperSession()
        ok_plugin = FrankaServoPlugin(
            {},
            namespace="franka",
            ros2=object(),
            manager=FakeMgr(arm_sess),
            gripper_manager=FakeMgr(grip_sess),
            clock=clock,
            wall_clock=clock,
        )
        ok_plugin._open = lambda *_args: None
        self.addCleanup(ok_plugin.stop)
        started = ok_plugin.dispatch(
            "start",
            {
                "_tool_name": "servo",
                "input_topic": "/vla/control/joint",
                "robot_ip": "172.16.0.3",
                "confirm_motion": True,
            },
        )
        self.assertEqual(started["state"], "running")

        state = ok_plugin.state_vector()
        self.assertIsNotNone(state)
        values, stamp_ms = state
        self.assertEqual(len(values), 8)
        self.assertAlmostEqual(values[7], 0.5, places=6)
        self.assertEqual(stamp_ms, 1900)

        q_ok = [0.1, -0.2, 0.0, -1.5, 0.0, 1.5, 0.0, 1.0]
        self.assertEqual(ok_plugin.ingest(make_command(clock, q_ok, seq=1)).verdict, Verdict.CLAMPED)
        self.assertEqual(len(grip_sess.commands), 1)
        expected_first_closure = 0.5 + (hardware.DEFAULT_GRIPPER_SPEED_M_S / 0.08) / 30.0
        self.assertAlmostEqual(grip_sess.commands[0][2]["width_m"], round(0.08 * (1.0 - expected_first_closure), 4), places=4)

        grip_sess.control_ready = False
        clock.advance(150)
        q_fail = [0.1, -0.2, 0.0, -1.5, 0.0, 1.5, 0.0, 0.0]
        rej = ok_plugin.ingest(make_command(clock, q_fail, seq=2))
        self.assertEqual(rej.verdict, Verdict.REJECTED)
        self.assertIn("not homed", rej.reason.lower())
        # Preflight must reject before sending any arm target for the failed 8-DOF frame.
        self.assertEqual(len(arm_sess.targets), 1)

        # Even when snapshot reports ready, if grip.command() raises during dispatch,
        # the frame must be rejected and no arm target may be transmitted.
        grip_sess.control_ready = True
        grip_sess.fail_command = True
        # Step until clamped gripper travel crosses GRIPPER_MIN_DELTA_M (4 mm) and dispatches.
        q_cmd_fail = [0.105, -0.2, 0.0, -1.5, 0.0, 1.5, 0.0, 0.0]
        rej_dispatch = None
        arm_targets_before_fail = len(arm_sess.targets)
        for s in range(3, 15):
            clock.advance(33)
            arm_targets_before_fail = len(arm_sess.targets)
            res = ok_plugin.ingest(make_command(clock, q_cmd_fail, seq=s))
            if res.verdict == Verdict.REJECTED:
                rej_dispatch = res
                break
        self.assertIsNotNone(rej_dispatch)
        self.assertEqual(rej_dispatch.verdict, Verdict.REJECTED)
        self.assertIn("disconnected during command", rej_dispatch.reason.lower())
        self.assertEqual(len(arm_sess.targets), arm_targets_before_fail)

        grip_sess.fail_command = False
        arm_sess.send_servo_target = mock.Mock(side_effect=RuntimeError("Arm pipe failed"))
        grip_sess.stop_gripper = mock.Mock()
        arm_sess.stop_motion = mock.Mock()
        clock.advance(33)
        rejected = ok_plugin.ingest(make_command(clock, q_cmd_fail, seq=s + 1))
        self.assertEqual(rejected.verdict, Verdict.REJECTED)
        self.assertIn("after Hand submission", rejected.reason)
        self.assertEqual(ok_plugin.dispatch("info", {})["state"], "paused")
        with ok_plugin._lock:
            worker = ok_plugin._abort_worker
        if worker is not None:
            worker.join(1)
        grip_sess.stop_gripper.assert_called_once()
        arm_sess.stop_motion.assert_called_once()
        self.assertIsNone(ok_plugin.ingest(make_command(clock, q_cmd_fail, seq=s + 2)))
        self.assertEqual(ok_plugin.dispatch("resume", {})["state"], "running")

    def test_resume_rejects_commands_stamped_before_resume(self):
        started = self.plugin.dispatch(
            "start",
            {
                "_tool_name": "servo",
                "input_topic": "/vla/control/joint",
                "robot_ip": "172.16.0.3",
                "confirm_motion": True,
            },
        )
        self.assertEqual(started["state"], "running")
        self.clock.advance(10)
        self.assertEqual(
            self.plugin.ingest(make_command(self.clock, self.measured_state, seq=1)).verdict,
            Verdict.APPLIED,
        )
        # A command generated before pause but delayed in transit.
        self.clock.advance(10)
        stale = make_command(self.clock, self.measured_state, seq=2)
        self.plugin.dispatch("pause", {"_tool_name": "servo"})
        self.clock.advance(20)
        self.plugin.dispatch("resume", {"_tool_name": "servo"})
        applied_before = len(self.arm_sess.targets)
        self.clock.advance(5)
        outcome = self.plugin.ingest(stale)
        self.assertEqual(outcome.verdict, Verdict.REJECTED)
        self.assertIn("predates", outcome.reason)
        self.assertEqual(len(self.arm_sess.targets), applied_before)
        # A fresh post-resume command is accepted.
        fresh = make_command(self.clock, self.measured_state, seq=3)
        self.assertEqual(self.plugin.ingest(fresh).verdict, Verdict.APPLIED)

    def test_native_failures_are_collected_and_rearm_is_rate_limited(self):
        class FailingNativeSession:
            def __init__(self):
                self.records = {}
                self.started = 0
                self.targets = 0

            def snapshot(self):
                return {
                    "connected": True,
                    "q": [0.0, -0.2, 0.0, -1.5, 0.0, 1.5, 0.0],
                    "data_age_ms": 5,
                    "timestamp_ms": 1000,
            "capture_timestamp_ms": 1000,
                }

            def start_servo(self, owner, *, max_speed_rad_s, watchdog_s):
                self.started += 1
                cmd = f"s{self.started}"
                self.records[cmd] = {"status": "running", "consumed": False}
                return cmd

            def send_servo_target(self, owner, command_id, target_rad):
                self.targets += 1
                # Native session dies immediately (e.g. libfranka reflex).
                self.records[command_id]["status"] = "failed"
                self.records[command_id]["error"] = "joint_motion_generator_velocity_discontinuity"

            def motion(self, command_id):
                rec = self.records[command_id]
                return {"status": rec["status"], "error": rec.get("error")}

            def wait(self, command_id, timeout=None):
                self.records[command_id]["consumed"] = True
                return self.motion(command_id)

            def stop_motion(self, owner=None, command_id=None):
                return {"status": "idle"}

        class Mgr:
            def __init__(self, sess):
                self.sess = sess

            def acquire(self, ip, owner):
                return self.sess

            def release(self, ip, owner):
                pass

        sess = FailingNativeSession()
        clock = FakeClock()
        plugin = FrankaServoPlugin(
            {"servo": {"gripper": False}},
            namespace="franka",
            ros2=object(),
            manager=Mgr(sess),
            clock=clock,
            wall_clock=clock,
        )
        plugin._open = lambda *_args: None
        self.addCleanup(plugin.stop)
        started = plugin.dispatch(
            "start",
            {
                "_tool_name": "servo",
                "input_topic": "/vla/control/joint",
                "robot_ip": "172.16.0.3",
                "confirm_motion": True,
            },
        )
        self.assertEqual(started["state"], "running")
        q = [0.0, -0.2, 0.0, -1.5, 0.0, 1.5, 0.0]
        verdicts = []
        for seq in range(1, 31):
            clock.advance(33)
            verdicts.append(plugin.ingest(make_command(clock, q, seq=seq)).verdict)
        # One immediate re-arm is allowed, then back-to-back fast failures stop
        # hammering SERVO_START at the 30 Hz command rate.
        self.assertLessEqual(sess.started, 2)
        self.assertIn(Verdict.REJECTED, verdicts)
        # Every terminal native record that was replaced has been collected.
        replaced = [cmd for cmd, rec in sess.records.items() if rec["status"] == "failed"]
        self.assertTrue(all(sess.records[c]["consumed"] for c in replaced[:-1]))
        info = plugin.dispatch("info", {"_tool_name": "servo"})
        self.assertEqual(info["last_native_end"]["status"], "failed")
        self.assertIn("discontinuity", info["last_native_end"]["error"])
        self.assertIn("discontinuity", info["recent_rejects"][-1])

    def test_first_step_rebase_observation_requirement_and_max_ttl(self):
        # 1) Start must fail when no valid/fresh measured pose is available for rebase.
        bad_arm = _FakeArmSession()
        bad_arm.snapshot = lambda: {"connected": False}
        bad_plugin = FrankaServoPlugin(
            {"servo": {"gripper": False}},
            namespace="franka",
            ros2=object(),
            manager=_FakeMgr(bad_arm),
            clock=self.clock,
            wall_clock=self.clock,
        )
        bad_plugin._open = lambda _topic: None
        self.addCleanup(bad_plugin.stop)
        with mock.patch("franka.fr3.servo.STATE_READY_TIMEOUT_S", 0.0):
            bad_start = bad_plugin.dispatch(
                "start",
                {
                    "_tool_name": "servo",
                    "input_topic": "/vla/control/joint",
                    "robot_ip": "172.16.0.3",
                    "confirm_motion": True,
                },
            )
        self.assertEqual(bad_start["state"], "error")
        self.assertIn("measured joint state", bad_start["message"].lower())

        # 2) Starting from a nonzero measured pose clamps a distant first command to
        #    measured_pose + max_delta_per_step, and rejects missing obs_stamp_ms or over-limit TTL.
        self.arm_sess.q = [0.3, -0.4, 0.2, -1.8, 0.1, 1.9, -0.2]
        self.grip_sess.width = 0.064
        started = self.plugin.dispatch(
            "start",
            {
                "_tool_name": "servo",
                "input_topic": "/vla/control/joint",
                "robot_ip": "172.16.0.3",
                "confirm_motion": True,
            },
        )
        self.assertEqual(started["state"], "running")
        self.assertEqual(started["control_interface"]["rate"]["max_command_ttl_ms"], 200)

        # Missing obs_stamp_ms must be rejected without applying motion.
        no_obs = make_command(self.clock, [0.3, -0.4, 0.2, -1.8, 0.1, 1.9, -0.2, 0.2], seq=1)
        del no_obs["obs_stamp_ms"]
        rej_obs = self.plugin.ingest(no_obs)
        self.assertEqual(rej_obs.verdict, Verdict.REJECTED)
        self.assertIn("obs_stamp_ms", rej_obs.reason)
        self.assertEqual(len(self.arm_sess.targets), 0)

        # Over-limit ttl_ms (> 200 ms) must be rejected without applying motion.
        over_ttl = make_command(self.clock, [0.3, -0.4, 0.2, -1.8, 0.1, 1.9, -0.2, 0.2], seq=2, ttl_ms=500)
        rej_ttl = self.plugin.ingest(over_ttl)
        self.assertEqual(rej_ttl.verdict, Verdict.REJECTED)
        self.assertIn("ttl_ms", rej_ttl.reason)
        self.assertEqual(len(self.arm_sess.targets), 0)

        # Distant in-limit first command must be step-clamped relative to the rebased pose.
        distant = [0.9, -0.4, 0.2, -1.8, 0.1, 1.9, -0.2, 0.2]
        clamped_out = self.plugin.ingest(make_command(self.clock, distant, seq=3))
        self.assertEqual(clamped_out.verdict, Verdict.CLAMPED)
        self.assertTrue(any("step clamped" in w for w in clamped_out.warnings))
        self.assertEqual(len(self.arm_sess.targets), 1)
        max_delta = started["control_interface"]["limits"]["max_delta_per_step"][0]
        self.assertAlmostEqual(self.arm_sess.targets[0][0], 0.3 + max_delta, places=6)

    def test_changed_gripper_target_while_busy_rejects_whole_frame(self):
        class FakeArmSession:
            def __init__(self):
                self.targets = []

            def start_servo(self, owner, *, max_speed_rad_s, watchdog_s):
                return "arm-1"

            def send_servo_target(self, owner, command_id, target_rad):
                self.targets.append(list(target_rad))

            def stop_motion(self, owner=None, command_id=None):
                return {"status": "stopping"}

            def snapshot(self):
                return {
                    "connected": True,
                    "q": [0.0, -0.2, 0.0, -1.5, 0.0, 1.5, 0.0],
                    "data_age_ms": 5,
                    "timestamp_ms": 1000,
            "capture_timestamp_ms": 1000,
                }

        class FakeGripperSession:
            def __init__(self):
                self.status = "idle"
                self.commands = []

            def snapshot(self):
                return {
                    "connected": True,
                    "control_ready": True,
                    "width": 0.08,
                    "max_width": 0.08,
                    "data_age_ms": 5,
                    "timestamp_ms": 1000,
            "capture_timestamp_ms": 1000,
                    "motion": {"status": self.status},
                }

            def command(self, owner, action, **kwargs):
                self.commands.append(kwargs["width_m"])

        class Mgr:
            def __init__(self, sess):
                self.sess = sess

            def acquire(self, ip, owner):
                return self.sess

            def release(self, ip, owner):
                pass

        arm = FakeArmSession()
        grip = FakeGripperSession()
        clock = FakeClock()
        plugin = FrankaServoPlugin(
            {},
            namespace="franka",
            ros2=object(),
            manager=Mgr(arm),
            gripper_manager=Mgr(grip),
            clock=clock,
            wall_clock=clock,
        )
        plugin._open = lambda *_args: None
        self.addCleanup(plugin.stop)
        started = plugin.dispatch(
            "start",
            {
                "_tool_name": "servo",
                "input_topic": "/vla/control/joint",
                "robot_ip": "172.16.0.3",
                "confirm_motion": True,
            },
        )
        self.assertEqual(started["state"], "running")

        # 1) First command begins closing gripper while Hand transitions to running.
        q_close = [0.0, -0.2, 0.0, -1.5, 0.0, 1.5, 0.0, 1.0]
        self.assertEqual(plugin.ingest(make_command(clock, q_close, seq=1)).verdict, Verdict.CLAMPED)
        self.assertEqual(len(grip.commands), 1)
        first_width = grip.commands[0]
        grip.status = "running"

        # Accumulate > GRIPPER_MIN_DELTA_M (4 mm) of clamped closure while Hand is busy.
        seq = 1
        rejected = None
        for _ in range(10):
            clock.advance(33)
            seq += 1
            res = plugin.ingest(make_command(clock, [0.002, -0.2, 0.0, -1.5, 0.0, 1.5, 0.0, 1.0], seq=seq))
            if res.verdict == Verdict.REJECTED:
                rejected = res
                break
        self.assertIsNotNone(rejected)
        self.assertEqual(rejected.verdict, Verdict.REJECTED)
        self.assertEqual(grip.commands, [first_width])
        grip.status = "idle"
        plugin._tick()
        self.assertEqual(grip.commands, [first_width])
        clock.advance(33)
        seq += 1
        self.assertIn(
            plugin.ingest(make_command(clock, [0.002, -0.2, 0.0, -1.5, 0.0, 1.5, 0.0, 1.0], seq=seq)).verdict,
            (Verdict.APPLIED, Verdict.CLAMPED),
        )
        self.assertEqual(len(grip.commands), 2)

        class BadMsg:
            def __init__(self, data):
                self.data = data

        with self.assertLogs("franka.fr3.servo", level="WARNING") as captured:
            for i in range(105):
                plugin._on_ros_message(BadMsg(f"UNTRUSTED_SECRET_{i}"))
        self.assertEqual(len(captured.output), 1)  # First warning was the busy frame.
        self.assertFalse(any("UNTRUSTED_SECRET" in line for line in captured.output))

        # Pause can issue the native arm stop while a Hand write is in flight.
        # Completing that old write must not then send a paired arm target.
        entered, release = threading.Event(), threading.Event()
        native_stop = threading.Event()
        arm.stop_motion = lambda **kwargs: native_stop.set()
        # Advance 5 frames (< 4 mm) then let sender step until grip.command blocks.
        for _ in range(5):
            clock.advance(33)
            seq += 1
            plugin.ingest(make_command(clock, q_close, seq=seq))
        grip.command = lambda *args, **kwargs: (entered.set(), release.wait(5))
        before_holder = [len(arm.targets)]

        def _send_until_gripper_blocks():
            nonlocal seq
            for _ in range(5):
                clock.advance(33)
                seq += 1
                before_holder[0] = len(arm.targets)
                plugin.ingest(make_command(clock, q_close, seq=seq))
                if entered.is_set():
                    break

        sender = threading.Thread(target=_send_until_gripper_blocks)
        pauser = threading.Thread(target=lambda: plugin.dispatch("pause", {}))
        sender.start()
        try:
            self.assertTrue(entered.wait(1))
            pauser.start()
            self.assertTrue(native_stop.wait(1))
        finally:
            release.set()
            sender.join(2)
            if pauser.ident is not None:
                pauser.join(2)
        self.assertEqual(len(arm.targets), before_holder[0])

    def test_pnp_and_standalone_routing_schema_and_configure_validation(self):
        class FakeControllerConfig:
            def __init__(self, arm_ips=None, error=None):
                self.arm_ips = arm_ips if arm_ips is not None else {"left": "172.16.0.3", "right": "172.16.0.4"}
                self.error = error

            def snapshot(self):
                if self.error is not None:
                    raise self.error
                return ("ok", dict(self.arm_ips))

        # 1) PNP mode: schema exposes only arm (not robot_ip), rejects robot_ip bypass,
        #    never falls back to static config["motion_arm_ips"], and catches RuntimeError.
        ctrl = FakeControllerConfig()
        pnp = FrankaServoPlugin(
            {"motion_arm_ips": {"left": "10.0.0.99", "right": "10.0.0.98"}, "servo": {"gripper": False}},
            namespace="franka",
            ros2=object(),
            manager=self.arm_mgr,
            controller_configuration=ctrl,
            clock=self.clock,
            wall_clock=self.clock,
        )
        pnp._open = lambda *_args: None
        self.addCleanup(pnp.stop)
        spec = pnp.get_tools()[0]
        self.assertIn("arm", spec["inputSchema"]["properties"])
        self.assertNotIn("robot_ip", spec["inputSchema"]["properties"])
        self.assertIn("arm", spec["configSchema"]["properties"])
        self.assertNotIn("robot_ip", spec["configSchema"]["properties"])

        # Reject invalid config via ValueError (JSON-RPC -32602 contract) & invalid start
        with self.assertRaises(ValueError):
            pnp.dispatch("config", {"robot_ip": "172.16.0.3"})
        with self.assertRaises(ValueError):
            pnp.dispatch("config", {"arm": "middle"})
        with self.assertRaises(ValueError):
            pnp.dispatch("config", {"confirm_motion": "yes"})
        self.assertEqual(
            pnp.dispatch("start", {"input_topic": "/vla/control/joint", "confirm_motion": True, "robot_ip": "172.16.0.3"})["state"],
            "error",
        )
        # Non-absolute topic and input_topics=[None] are cleanly rejected without AttributeError.
        self.assertEqual(
            pnp.dispatch("start", {"input_topics": [None], "confirm_motion": True, "arm": "left"})["state"],
            "error",
        )
        self.assertEqual(
            pnp.dispatch("start", {"input_topic": "relative/topic", "confirm_motion": True, "arm": "left"})["state"],
            "error",
        )
        # RuntimeError from controller_configuration.snapshot() returns error dict instead of raising.
        ctrl.error = RuntimeError("PNP discovery not ready")
        err = pnp.dispatch("start", {"input_topic": "/vla/control/joint", "confirm_motion": True, "arm": "left"})
        self.assertEqual(err["state"], "error")
        self.assertIn("PNP discovery not ready", err["message"])
        # Empty verified arm_ips must NOT fall back to config["motion_arm_ips"].
        ctrl.error = None
        ctrl.arm_ips = {}
        err2 = pnp.dispatch("start", {"input_topic": "/vla/control/joint", "confirm_motion": True, "arm": "left"})
        self.assertEqual(err2["state"], "error")
        # Verified arm succeeds and uses controller_configuration IP, not static config IP.
        ctrl.arm_ips = {"left": "172.16.0.3", "right": "172.16.0.4"}
        self.assertEqual(pnp.dispatch("config", {"confirm_motion": True, "arm": "right"})["state"], "idle")
        started = pnp.dispatch("start", {"input_topic": "/vla/control/joint"})
        self.assertEqual(started["state"], "running")
        self.assertEqual(started["robot_ip"], "172.16.0.4")
        # Cannot reconfigure while running.
        with self.assertRaises(ValueError):
            pnp.dispatch("config", {"arm": "left"})
        pnp.dispatch("stop", {})

        # 2) Standalone mode: schema exposes robot_ip (not arm), rejects arm.
        spec_sa = self.plugin.get_tools()[0]
        self.assertIn("robot_ip", spec_sa["inputSchema"]["properties"])
        self.assertNotIn("arm", spec_sa["inputSchema"]["properties"])
        with self.assertRaises(ValueError):
            self.plugin.dispatch("config", {"arm": "left"})
        with self.assertRaises(ValueError):
            self.plugin.dispatch("config", {"robot_ip": "not-an-ip"})
        self.assertEqual(
            self.plugin.dispatch("start", {"input_topic": "/vla/control/joint", "confirm_motion": True, "arm": "left"})["state"],
            "error",
        )

    def test_partial_frame_abort_sets_paused_even_when_abort_worker_active(self):
        entered = threading.Event()
        release = threading.Event()
        self.addCleanup(release.set)
        self.assertEqual(self.plugin.dispatch("start", {
            "input_topic": "/vla/control/joint", "confirm_motion": True,
            "robot_ip": "172.16.0.3",
        })["state"], "running")
        self.plugin._stop_and_wait = lambda *_: (entered.set(), release.wait(2))
        self.plugin._on_abort("abort")
        self.assertTrue(entered.wait(1))
        self.assertFalse(self.plugin._paused)
        self.plugin._on_abort("partial_frame")
        self.assertTrue(self.plugin._paused)
        release.set()
        with self.plugin._lock:
            worker = self.plugin._abort_worker
        if worker is not None:
            worker.join(1)

    def test_gripper_motions_collected_past_256_and_stopped_on_pause_abort_stop(self):
        class CappedGripperSession:
            def __init__(self):
                self._seq = 0
                self._motions = {}
                self.stops = 0

            def snapshot(self):
                return {
                    "connected": True,
                    "control_ready": True,
                    "width": 0.04,
                    "max_width": 0.08,
                    "data_age_ms": 5,
                    "timestamp_ms": 1000,
            "capture_timestamp_ms": 1000,
                    "motion": {"status": "idle"},
                }

            def _submit(self):
                unconsumed = sum(1 for m in self._motions.values() if not m["consumed"])
                if unconsumed >= 256:
                    raise RuntimeError("Collect previous motion results before submitting another move")
                self._seq += 1
                cid = f"grip-{self._seq}"
                self._motions[cid] = {"command_id": cid, "status": "succeeded", "consumed": False}
                return cid

            def command(self, owner, action, **kwargs):
                return self._submit()

            def stop_gripper(self, owner):
                self.stops += 1
                cid = self._submit()
                return dict(self._motions[cid])

            def motion(self, command_id):
                return dict(self._motions[command_id])

            def wait(self, command_id, timeout=None):
                self._motions[command_id]["consumed"] = True
                return dict(self._motions[command_id])

        class FakeArmSession:
            def start_servo(self, owner, *, max_speed_rad_s, watchdog_s):
                return "arm-1"

            def send_servo_target(self, owner, command_id, target_rad):
                pass

            def stop_motion(self, owner=None, command_id=None):
                return {"status": "idle"}

            def snapshot(self):
                return {
                    "connected": True,
                    "q": [0.0, -0.2, 0.0, -1.5, 0.0, 1.5, 0.0],
                    "data_age_ms": 5,
                    "timestamp_ms": 1000,
            "capture_timestamp_ms": 1000,
                }

        class Mgr:
            def __init__(self, sess):
                self.sess = sess

            def acquire(self, ip, owner):
                return self.sess

            def release(self, ip, owner):
                pass

        arm = FakeArmSession()
        grip = CappedGripperSession()
        clock = FakeClock()
        plugin = FrankaServoPlugin(
            {},
            namespace="franka",
            ros2=object(),
            manager=Mgr(arm),
            gripper_manager=Mgr(grip),
            clock=clock,
            wall_clock=clock,
        )
        plugin._open = lambda *_args: None
        self.addCleanup(plugin.stop)
        self.assertEqual(
            plugin.dispatch("start", {"input_topic": "/vla/control/joint", "confirm_motion": True, "robot_ip": "172.16.0.3"})["state"],
            "running",
        )
        # Issue enough frames to dispatch > 256 physical gripper commands (past the 256 cap);
        # all must succeed without table overflow.
        seq = 0
        target_closure = 1.0
        while len(grip._motions) < 270:
            clock.advance(150)
            seq += 1
            if seq % 120 == 0:
                target_closure = 0.0 if target_closure == 1.0 else 1.0
            q = [0.0, -0.2, 0.0, -1.5, 0.0, 1.5, 0.0, target_closure]
            verdict = plugin.ingest(make_command(clock, q, seq=seq)).verdict
            self.assertIn(verdict, (Verdict.APPLIED, Verdict.CLAMPED))
            if seq > 5000:
                self.fail("Expected > 256 gripper commands")
        unconsumed = sum(1 for m in grip._motions.values() if not m["consumed"])
        self.assertLessEqual(unconsumed, 1)

        # Pause, abort, and stop must all invoke stop_gripper.
        plugin.dispatch("pause", {})
        self.assertEqual(grip.stops, 1)
        plugin.dispatch("resume", {})
        plugin._on_abort()
        with plugin._lock:
            worker = plugin._abort_worker
        if worker is not None:
            worker.join(timeout=1)
        self.assertEqual(grip.stops, 2)
        plugin.dispatch("stop", {})
        self.assertEqual(grip.stops, 3)

    def test_stop_cancels_in_flight_start_without_waiting_for_baseline_timeout(self):
        self._check_interrupt_cancels_start("stop")

    def test_pause_cancels_in_flight_start_without_waiting_for_baseline_timeout(self):
        self._check_interrupt_cancels_start("pause")

    def _check_interrupt_cancels_start(self, action):
        class SlowArmSession:
            def snapshot(self):
                return {"connected": False}

        class Mgr:
            def __init__(self, sess):
                self.sess = sess
                self.acquired = threading.Event()
                self.released = threading.Event()

            def acquire(self, ip, owner):
                self.acquired.set()
                return self.sess

            def release(self, ip, owner):
                self.released.set()

        mgr = Mgr(SlowArmSession())
        clock = FakeClock()
        plugin = FrankaServoPlugin(
            {"servo": {"gripper": False}},
            namespace="franka",
            ros2=object(),
            manager=mgr,
            clock=clock,
            wall_clock=clock,
        )
        plugin._open = lambda *_args: None
        start_result = []
        t = threading.Thread(
            target=lambda: start_result.append(
                plugin.dispatch(
                    "start",
                    {"input_topic": "/vla/control/joint", "confirm_motion": True, "robot_ip": "172.16.0.3"},
                )
            )
        )
        t.start()
        self.assertTrue(mgr.acquired.wait(1.0))
        t0 = time.monotonic()
        stop_res = plugin.dispatch(action, {})
        elapsed = time.monotonic() - t0
        self.assertEqual(stop_res["state"], "idle")
        self.assertLess(elapsed, 0.5)
        t.join(timeout=1.0)
        self.assertFalse(t.is_alive())
        self.assertTrue(mgr.released.wait(1.0))
        self.assertEqual(start_result[0]["state"], "idle")
        # Card must remain re-armable after a cancelled start (not wedged with _starting=True).
        mgr.sess.snapshot = lambda: {
            "connected": True,
            "q": [0.0, -0.2, 0.0, -1.5, 0.0, 1.5, 0.0],
            "data_age_ms": 5,
            "timestamp_ms": 1000,
            "capture_timestamp_ms": 1000,
        }
        restarted = plugin.dispatch(
            "start",
            {"input_topic": "/vla/control/joint", "confirm_motion": True, "robot_ip": "172.16.0.3"},
        )
        self.assertEqual(restarted["state"], "running")
        plugin.dispatch("stop", {})

    def test_stop_waits_grace_period_before_destroying_detached_node(self):
        events = []

        class FakeExecutor:
            def remove_node(self, node):
                events.append(("remove", time.monotonic()))

        class FakeNode:
            def destroy_node(self):
                events.append(("destroy", time.monotonic()))

        class DummySession:
            def snapshot(self):
                return {
                    "connected": True,
                    "q": [0.0, -0.2, 0.0, -1.5, 0.0, 1.5, 0.0],
                    "data_age_ms": 5,
                    "timestamp_ms": 1000,
            "capture_timestamp_ms": 1000,
                }

            def stop_motion(self, _cid):
                pass

            def wait(self, _cid, timeout=None):
                return {"status": "cancelled"}

        class DummyManager:
            def acquire(self, _ip, _owner):
                return DummySession()

            def release(self, _ip, _owner):
                pass

        clock = FakeClock()
        ros2 = types.SimpleNamespace(executor_core=FakeExecutor())
        plugin = FrankaServoPlugin(
            {"servo": {"gripper": False}},
            namespace="franka",
            ros2=ros2,
            manager=DummyManager(),
            clock=clock,
            wall_clock=clock,
        )
        fake_node = FakeNode()
        plugin._open = lambda _topic, _epoch=None: setattr(plugin, "_node", fake_node)
        res = plugin.dispatch(
            "start",
            {"input_topic": "/vla/control/joint", "confirm_motion": True, "robot_ip": "172.16.0.3"},
        )
        self.assertEqual(res["state"], "running")
        stopped = plugin.dispatch("stop", {})
        self.assertEqual(stopped["state"], "idle")
        self.assertEqual([e[0] for e in events], ["remove", "destroy"])
        self.assertGreaterEqual(events[1][1] - events[0][1], NODE_DESTROY_GRACE_S * 0.8)

    def test_state_vector_requires_capture_timestamp_ms(self):
        arm = _FakeArmSession()
        grip = _FakeGripperSession()
        arm.snapshot = lambda: {"connected": True, "q": list(arm.q), "data_age_ms": 5, "timestamp_ms": 1000}
        plugin = FrankaServoPlugin({"servo": {"gripper": True}}, namespace="franka", ros2=object())
        self.assertIsNone(plugin._state_vector_from(arm, grip))

        arm.snapshot = lambda: {
            "connected": True, "q": list(arm.q), "data_age_ms": 5,
            "timestamp_ms": 1000, "capture_timestamp_ms": 950,
        }
        grip.snapshot = lambda: {
            "connected": True, "control_ready": True, "width": 0.04, "max_width": 0.08,
            "data_age_ms": 5, "timestamp_ms": 1000,
        }
        self.assertIsNone(plugin._state_vector_from(arm, grip))

    def test_descriptor_gripper_velocity_matches_physical_hand_speed(self):
        desc = build_descriptor(include_gripper=True)
        self.assertAlmostEqual(
            desc["limits"]["max_velocity"][7],
            hardware.DEFAULT_GRIPPER_SPEED_M_S / 0.08,
            places=6,
        )

    def test_call_shaped_cards_pause_running_servo_on_same_robot(self):
        arm = _FakeArmSession()
        grip = _FakeGripperSession()

        class Mgr:
            def __init__(self, sess):
                self.sess = sess

            def acquire(self, _ip, _owner):
                return self.sess

            def release(self, _ip, _owner):
                pass

        clock = FakeClock()
        servo = FrankaServoPlugin(
            {"servo": {"gripper": True}},
            namespace="franka",
            ros2=object(),
            manager=Mgr(arm),
            gripper_manager=Mgr(grip),
            clock=clock,
            wall_clock=clock,
        )
        servo._open = lambda *_args: None
        self.addCleanup(servo.stop)
        started = servo.dispatch(
            "start",
            {"input_topic": "/vla/control/joint", "confirm_motion": True, "robot_ip": "172.16.0.3"},
        )
        self.assertEqual(started["state"], "running")

        # Moving a different robot must not pause this servo stream.
        servo.pause_for_robot("172.16.0.4")
        self.assertEqual(servo.dispatch("info", {})["state"], "running")

        # Moving the same robot via a call-shaped card pauses the servo stream first.
        servo.pause_for_robot("172.16.0.3")
        self.assertEqual(servo.dispatch("info", {})["state"], "paused")


if __name__ == "__main__":
    unittest.main()
