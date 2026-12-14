"""Unit tests for the Franka FR3 motus.control/1 servo card."""

from __future__ import annotations

from pathlib import Path
import unittest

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
        "dof": 7,
        "values": list(values),
    }
    payload.update(overrides)
    return payload


class FrankaServoTests(unittest.TestCase):
    def setUp(self):
        self.clock = FakeClock()
        self.applied = []
        self.stops = 0
        self.plugin = FrankaServoPlugin(
            {},
            namespace="franka",
            apply_fn=lambda values, gripper: self.applied.append((values, gripper)),
            stop_fn=self._on_stop,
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
        self.assertEqual(parsed.dof, 7)
        self.assertEqual(list(parsed.joint_names), list(JOINT_NAMES))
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

    def test_start_ingest_pause_resume_and_hard_limit_rejection(self):
        started = self.plugin.dispatch(
            "start",
            {"_tool_name": "servo", "input_topic": "/vla/control/joint", "robot_ip": "172.16.0.3"},
        )
        self.assertEqual(started["state"], "running")

        valid_q = [0.0, -0.2, 0.0, -1.5, 0.0, 1.5, 0.0]
        outcome = self.plugin.ingest(make_command(self.clock, valid_q, seq=1))
        self.assertEqual(outcome.verdict, Verdict.APPLIED)
        self.assertEqual(len(self.applied), 1)

        # Out-of-range joint 4 (above -0.1169 rad) must be rejected by ControlSink.
        self.clock.advance(33)
        bad_q = [0.0, -0.2, 0.0, 0.5, 0.0, 1.5, 0.0]
        rejected = self.plugin.ingest(make_command(self.clock, bad_q, seq=2))
        self.assertEqual(rejected.verdict, Verdict.REJECTED)
        self.assertEqual(len(self.applied), 1)

        # Pause halts motion and drops incoming frames until resumed.
        paused = self.plugin.dispatch("pause", {"_tool_name": "servo"})
        self.assertEqual(paused["state"], "paused")
        self.assertGreaterEqual(self.stops, 1)
        self.clock.advance(33)
        self.assertIsNone(self.plugin.ingest(make_command(self.clock, valid_q, seq=3)))

        resumed = self.plugin.dispatch("resume", {"_tool_name": "servo"})
        self.assertEqual(resumed["state"], "running")
        self.clock.advance(33)
        outcome2 = self.plugin.ingest(make_command(self.clock, valid_q, seq=4))
        self.assertEqual(outcome2.verdict, Verdict.APPLIED)
        self.assertEqual(len(self.applied), 2)

        stopped = self.plugin.dispatch("stop", {"_tool_name": "servo"})
        self.assertEqual(stopped["state"], "idle")

    def test_manifest_and_dockerfile_include_servo(self):
        driver_dir = Path(__file__).resolve().parents[1] / "franka" / "fr3"
        manifest = yaml.safe_load((driver_dir / "driver.yaml").read_text(encoding="utf-8"))
        cards = {entry["name"]: entry["type"] for entry in manifest["cards"]}
        self.assertEqual(cards.get("servo"), "actuator")
        dockerfile = (driver_dir / "Dockerfile").read_text(encoding="utf-8")
        self.assertIn("servo.py", dockerfile)


if __name__ == "__main__":
    unittest.main()
