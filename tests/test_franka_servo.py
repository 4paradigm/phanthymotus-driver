"""Unit tests for the Franka FR3 motus.control/1 servo card."""

from __future__ import annotations

from pathlib import Path
import os
import unittest
from unittest import mock

import yaml

from common.control import Verdict, parse_descriptor
from common.vendor_runtime import DriverBundle
from franka.fr3.servo import FrankaServoPlugin, JOINT_NAMES, build_descriptor


class FakeClock:
    def __init__(self, now_ms: int = 1_000_000):
        self.now = now_ms

    def __call__(self) -> int:
        return self.now

    def advance(self, ms: int):
        self.now += ms


def make_command(clock: FakeClock, values, *, seq=1, ttl_ms=100, **overrides):
    payload = {
        "schema": "motus.control/1",
        "seq": seq,
        "stamp_ms": clock.now,
        "obs_stamp_ms": clock.now,
        "ttl_ms": ttl_ms,
        "source": "vla",
        "priority": 50,
        "mode": "joint_position",
        "dof": 8,
        "values": list(values),
    }
    payload.update(overrides)
    return payload


class FrankaServoTests(unittest.TestCase):
    def setUp(self):
        self.clock = FakeClock()
        self.applied = []
        self.transitions = []
        self.stops = 0
        self.plugin = FrankaServoPlugin(
            {},
            namespace="franka",
            apply_fn=lambda values, gripper: self.applied.append((values, gripper)),
            stop_fn=self._on_stop,
            on_transition=self.transitions.append,
            clock=self.clock,
            wall_clock=self.clock,
        )
        self.addCleanup(self.plugin.stop)
        self.bundle = DriverBundle([self.plugin])

    def _on_stop(self):
        self.stops += 1

    def test_descriptor_conforms_to_motus_control_1(self):
        raw = build_descriptor(30.0)
        parsed = parse_descriptor(raw)
        self.assertEqual(parsed.dof, 8)
        self.assertEqual(list(parsed.joint_names), list(JOINT_NAMES))
        self.assertEqual([g["name"] for g in raw["groups"]], ["arm", "gripper"])
        self.assertIsNone(raw["force_torque"])
        self.assertEqual(raw["urdf_ref"], "model")
        self.assertEqual(raw["control_interface"], "motus.control/1")

    def test_tool_schema_and_interrupt_hooks(self):
        tools = self.bundle.get_all_tools()
        self.assertEqual(len(tools), 1)
        spec = tools[0]
        self.assertEqual(spec["name"], "servo")
        self.assertEqual(spec["type"], "actuator")
        self.assertEqual(set(spec["inputSchema"]["properties"]["action"]["enum"]), {"pause", "resume"})
        self.assertEqual(spec["inputSchema"]["x-hooks"]["on_interrupt_motion"], {"action": "pause"})
        self.assertEqual(spec["inputSchema"]["x-hooks"]["on_interrupt_all"], {"action": "pause"})
        self.assertEqual(spec["topic_in"][0]["format"], "control/joint")

    def test_start_requires_operator_confirmation_and_motion_gate(self):
        missing = self.plugin.dispatch(
            "start",
            {"_tool_name": "servo", "input_topic": "/vla/control/joint", "robot_ip": "172.16.0.3"},
        )
        self.assertEqual(missing["state"], "error")
        self.assertIn("confirm_motion", missing["message"])
        self.assertEqual(self.plugin.dispatch("info", {"_tool_name": "servo"})["state"], "idle")

        with mock.patch.dict(os.environ, {"FRANKA_MOTION_ENABLED": "0"}):
            blocked = self.plugin.dispatch(
                "start",
                {
                    "_tool_name": "servo",
                    "input_topic": "/vla/control/joint",
                    "robot_ip": "172.16.0.3",
                    "confirm_motion": True,
                },
            )
        self.assertEqual(blocked["state"], "error")
        self.assertIn("FRANKA_MOTION_ENABLED", blocked["message"])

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
        self.assertEqual(len(self.applied), 1)

        # Out-of-range joint 4 (above -0.1169 rad) must be rejected by ControlSink.
        self.clock.advance(33)
        bad_q = [0.0, -0.2, 0.0, 0.5, 0.0, 1.5, 0.0, 0.0]
        rejected = self.plugin.ingest(make_command(self.clock, bad_q, seq=2))
        self.assertEqual(rejected.verdict, Verdict.REJECTED)
        self.assertEqual(len(self.applied), 1)

        # Pause halts motion and announces transition; drops incoming frames until resumed.
        paused = self.plugin.dispatch("pause", {"_tool_name": "servo"})
        self.assertEqual(paused["state"], "paused")
        self.assertGreaterEqual(self.stops, 1)
        self.assertEqual(self.transitions[-1]["event"], "held")
        self.assertEqual(self.transitions[-1]["reason"], "pause")
        self.clock.advance(33)
        self.assertIsNone(self.plugin.ingest(make_command(self.clock, valid_q, seq=3)))

        # Resume announces armed state; first applied command announces motion_resumed.
        resumed = self.plugin.dispatch("resume", {"_tool_name": "servo"})
        self.assertEqual(resumed["state"], "running")
        self.assertEqual(self.transitions[-1]["event"], "resume_armed")
        self.clock.advance(33)
        outcome2 = self.plugin.ingest(make_command(self.clock, valid_q, seq=4))
        self.assertEqual(outcome2.verdict, Verdict.APPLIED)
        self.assertEqual(len(self.applied), 2)
        self.assertEqual(self.transitions[-1]["event"], "motion_resumed")
        self.assertEqual(self.transitions[-1]["reason"], "first_command_after_pause")

        # Watchdog expiry announces held, and next valid command announces motion_resumed.
        self.clock.advance(250)
        self.plugin._sink.tick()
        self.assertEqual(self.transitions[-1]["event"], "held")
        self.assertEqual(self.transitions[-1]["reason"], "watchdog")
        self.clock.advance(33)
        outcome3 = self.plugin.ingest(make_command(self.clock, valid_q, seq=5))
        self.assertEqual(outcome3.verdict, Verdict.APPLIED)
        self.assertEqual(self.transitions[-1]["event"], "motion_resumed")
        self.assertEqual(self.transitions[-1]["reason"], "first_command_after_watchdog")

        stopped = self.plugin.dispatch("stop", {"_tool_name": "servo"})
        self.assertEqual(stopped["state"], "idle")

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
        plugin._subscribe = lambda _topic: None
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

        q1 = [0.0, -0.2, 0.0, -1.5, 0.0, 1.5, 0.0, 0.0]
        q2 = [0.002, -0.2, 0.0, -1.5, 0.0, 1.5, 0.0, 0.5]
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


if __name__ == "__main__":
    unittest.main()
