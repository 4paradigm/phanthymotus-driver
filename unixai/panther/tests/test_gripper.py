"""Gripper card: feedback clamping, opening width in mm and holding judgement."""
import itertools
import math
import sys
import threading
import time
import types
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT.parents[1])]
import device as device_module
import gripper_model
import plugins
from gripper_model import WidthCurve, clamp_negative, clamp_negatives, judge_holding, settled

CONFIG = yaml.safe_load((ROOT / "config.yaml").read_text())
RIGHT = CONFIG["plugins"]["gripper"]["width_calibration"]["right"]


def feedback(position, effort=0.3):
    return types.SimpleNamespace(name=["joint_rf"], position=[position], velocity=[], effort=[effort])


class FakeRos:
    """Stand-ins for the vendor message classes the card publishes."""

    def __enter__(self):
        sensor = types.ModuleType("sensor_msgs.msg")
        sensor.JointState = type("JointState", (), {})
        unix = types.ModuleType("unix_msgs.msg")
        unix.GripperCommand = type("GripperCommand", (), {})
        self._patch = patch.dict(sys.modules, {
            "sensor_msgs": types.ModuleType("sensor_msgs"), "sensor_msgs.msg": sensor,
            "unix_msgs": types.ModuleType("unix_msgs"), "unix_msgs.msg": unix})
        self._patch.start()
        return self

    def __exit__(self, *exc):
        self._patch.stop()


def make_device(**gripper_cfg):
    device = object.__new__(device_module.PantherDevice)
    cfg = {**CONFIG["plugins"]["gripper"], **gripper_cfg}
    device._cfg = {"plugins": {"gripper": cfg}}
    device._lock = threading.RLock()
    device._cache = {}
    device._gripper_commands = {}
    device._gripper_since_command = {}
    device._gripper_busy = {"left": threading.Lock(), "right": threading.Lock()}
    device._gripper_clamped = {"left": 0, "right": 0}
    device._publish_cached_joints = Mock()
    device._publish_robot_state = Mock()
    device._ensure_motion_ready = Mock()
    device.controller_states = Mock(return_value={
        "left_unix_gripper3_controller": "active", "right_unix_gripper3_controller": "active"})
    device._left_gripper_pub = Mock()
    device._right_gripper_pub = Mock()
    return device


def sent(publisher):
    return [call.args[0].command.position[0] for call in publisher.publish.call_args_list]


class ClampTest(unittest.TestCase):
    def test_negative_readings_become_zero(self):
        for value in (-32.748, -32.768, -32.8, -0.02, -1.0):
            with self.subTest(value=value):
                self.assertEqual(clamp_negative(value), (0.0, True))
        self.assertEqual(clamp_negatives([-32.76, 0.0, 0.5, -0.008]), ([0.0, 0.0, 0.5, 0.0], 2))

    def test_other_readings_pass_through(self):
        for value in (0.0, 0.024, 0.927, 1.0, float("nan"), True):
            with self.subTest(value=value):
                out, fixed = clamp_negative(value)
                self.assertFalse(fixed)
                self.assertTrue(out is value or (math.isnan(out) and math.isnan(value)))


class WidthCurveTest(unittest.TestCase):
    def test_curve_matches_the_measured_points(self):
        curve = WidthCurve(RIGHT)
        for position, width in ((0.0, 97), (0.316, 73), (0.67, 27), (0.927, 0)):
            with self.subTest(position=position):
                self.assertAlmostEqual(curve.width(position), width, delta=1.0)
        self.assertAlmostEqual(curve.width(0.5), 50, delta=3.0)

    def test_width_and_position_round_trip(self):
        curve = WidthCurve(RIGHT)
        for width in (0, 10, 27, 50, 73, 97):
            with self.subTest(width=width):
                self.assertAlmostEqual(curve.width(curve.position(width)), width, delta=0.1)
        with self.assertRaisesRegex(ValueError, r"width_mm must be in \[0, 97\]"):
            curve.position(120)

    def test_bad_calibration_is_refused(self):
        with self.assertRaisesRegex(ValueError, "missing: closed_position"):
            WidthCurve({k: v for k, v in RIGHT.items() if k != "closed_position"})
        with self.assertRaisesRegex(ValueError, "not monotonic"):
            WidthCurve({**RIGHT, "rate_rad": 4.0})
        with self.assertRaisesRegex(ValueError, "finite"):
            WidthCurve({**RIGHT, "offset_mm": float("nan")})


class JudgementTest(unittest.TestCase):
    def test_fingers_stopped_short_mean_holding(self):
        self.assertTrue(judge_holding(0.72, 0.67, 0.927, 0.012))
        self.assertFalse(judge_holding(0.72, 0.715, 0.927, 0.012))
        self.assertIsNone(judge_holding(0.72, None, 0.927, 0.012))
        self.assertIsNone(judge_holding(0.72, -32.7, 0.927, 0.012))

    def test_close_past_the_empty_stop_is_not_holding(self):
        self.assertFalse(judge_holding(1.0, 0.927, 0.927, 0.012))
        self.assertTrue(judge_holding(1.0, 0.67, 0.927, 0.012))
        self.assertFalse(judge_holding(0.0, 0.0, 0.927, 0.012))

    def test_settled_needs_consecutive_small_steps(self):
        self.assertFalse(settled([0.1, 0.4, 0.66, 0.67]))
        self.assertTrue(settled([0.1, 0.4, 0.669, 0.67, 0.67, 0.671]))
        self.assertFalse(settled([0.67, 0.67, None, 0.67]))


class DeviceGripperTest(unittest.TestCase):
    def test_feedback_is_clamped_where_it_arrives(self):
        device = make_device()
        device._on_gripper("right", feedback(-32.748, -32.758))
        state = device.gripper_state()
        self.assertEqual(state["right"]["position"], 0.0)
        self.assertEqual(state["right"]["effort"], 0.0)
        self.assertEqual(state["right"]["width_mm"], 97.0)
        self.assertEqual(state["feedback_clamping"],
                         {"negative_to_zero": True, "clamped_values": {"left": 0, "right": 2}})

        raw = make_device(clamp_negative_feedback=False)
        raw._on_gripper("right", feedback(-32.748))
        self.assertEqual(raw.gripper_state()["right"]["position"], -32.748)

    def test_set_by_width_uses_the_side_calibration(self):
        device = make_device()
        with FakeRos():
            result = device.gripper({"action": "set", "side": "right", "width_mm": 50})
            self.assertEqual(result["width_mm"], 50)
            self.assertAlmostEqual(WidthCurve(RIGHT).width(sent(device._right_gripper_pub)[0]), 50, delta=0.1)
            for args, message in (
                ({"side": "left", "width_mm": 50}, "left gripper has no width_calibration"),
                ({"side": "both", "width_mm": 50}, "left gripper has no width_calibration"),
                ({"side": "right", "width_mm": 120}, r"width_mm must be in"),
                ({"side": "right", "width_mm": 50, "position": 0.5}, "not both"),
            ):
                with self.subTest(args=args), self.assertRaisesRegex(ValueError, message):
                    device.gripper({"action": "set", **args})
            self.assertEqual(len(sent(device._right_gripper_pub)), 1)
            self.assertEqual(sent(device._left_gripper_pub), [])
            device.gripper({"action": "set", "side": "left", "position": 0.3})
            self.assertEqual(sent(device._left_gripper_pub), [0.3])

    def grasp(self, device, stop_at, tick=None, **args):
        targets = []

        def arrive():
            device._on_gripper("right", feedback(stop_at(targets[-1]), 0.5))

        def publish(message):
            targets.append(message.command.position[0])
            arrive()

        device._right_gripper_pub.publish.side_effect = publish
        # A live topic: one new feedback message arrives during each wait.
        tick = tick or arrive
        with FakeRos(), patch.object(device_module.time, "sleep", side_effect=lambda _s: tick()):
            return device.gripper({"action": "grasp", "side": "right", **args})

    def test_grasp_reports_holding_when_the_fingers_stop_at_the_object(self):
        device = make_device()
        result = self.grasp(device, lambda _target: 0.67, width_mm=27)
        self.assertEqual(result["state"], "settled")
        self.assertTrue(result["holding"])
        self.assertEqual(result["commanded_width_mm"], 22.0)
        self.assertAlmostEqual(result["stopped_width_mm"], 27, delta=1.0)
        self.assertEqual(result["effort"], 0.5)

    def test_grasp_reports_empty_when_the_fingers_reach_the_command(self):
        device = make_device()
        result = self.grasp(device, lambda target: target, width_mm=27, squeeze_mm=3)
        self.assertEqual(result["commanded_width_mm"], 24.0)
        self.assertFalse(result["holding"])

    def test_grasp_without_steady_feedback_does_not_guess(self):
        device = make_device(grasp_settle_timeout_s=0.01)
        positions = (0.1 * i for i in itertools.count())
        still_moving = lambda: device._on_gripper("right", feedback(next(positions)))
        result = self.grasp(device, lambda target: target, still_moving, width_mm=27)
        self.assertEqual(result["state"], "not_settled")
        self.assertIsNone(result["holding"])

    def test_a_quiet_topic_is_not_taken_for_still_fingers(self):
        device = make_device(grasp_settle_timeout_s=0.01)
        result = self.grasp(device, lambda target: target, lambda: None, width_mm=27)
        self.assertEqual(result["state"], "not_settled")
        self.assertIsNone(result["holding"])

    def test_grasp_rejects_unsupported_requests_before_moving(self):
        device = make_device()
        with FakeRos():
            for args, message in (
                ({"side": "both", "width_mm": 27}, "one side"),
                ({"side": "left", "width_mm": 27}, "no width_calibration"),
                ({"side": "right", "width_mm": 120}, r"width_mm must be in \(0, 97\]"),
                ({"side": "right", "width_mm": 27, "squeeze_mm": 20}, "squeeze_mm"),
                ({"side": "right"}, "width_mm must be a number"),
            ):
                with self.subTest(args=args), self.assertRaisesRegex(ValueError, message):
                    device.gripper({"action": "grasp", **args})
        self.assertEqual(sent(device._right_gripper_pub), [])
        self.assertEqual(sent(device._left_gripper_pub), [])

    def test_info_reports_width_and_holding_after_the_fingers_settle(self):
        device = make_device()
        with FakeRos():
            device.gripper({"action": "close", "side": "right"})
        for _ in range(4):
            device._on_gripper("right", feedback(0.67))
        self.assertIsNone(device.gripper_state()["right"]["holding"])  # just commanded
        device._gripper_commands["right"] = (1.0, time.monotonic() - 2)
        state = device.gripper_state()["right"]
        self.assertTrue(state["holding"])
        self.assertAlmostEqual(state["width_mm"], 27, delta=1.0)
        self.assertEqual(state["last_command_position"], 1.0)
        device._on_gripper("right", feedback(0.927))
        self.assertIsNone(device.gripper_state()["right"]["holding"])  # moving again
        for _ in range(3):
            device._on_gripper("right", feedback(0.927))
        self.assertFalse(device.gripper_state()["right"]["holding"])
        left = device.gripper_state()["left"]
        self.assertFalse(left["width_calibrated"])
        self.assertIsNone(left["holding"])


    def test_info_does_not_judge_from_feedback_older_than_the_command(self):
        device = make_device()
        for _ in range(4):
            device._on_gripper("right", feedback(0.67))  # holding something before
        with FakeRos():
            device.gripper({"action": "close", "side": "right"})
        device._gripper_commands["right"] = (1.0, time.monotonic() - 2)  # settle time has passed
        state = device.gripper_state()["right"]
        self.assertTrue(state["fresh"])
        self.assertIsNone(state["holding"])

    def test_commands_during_a_grasp_are_refused_as_busy(self):
        device = make_device(grasp_settle_timeout_s=5.0)
        commanded, release, results = threading.Event(), threading.Event(), {}

        def publish(message):
            device._on_gripper("right", feedback(0.67, 0.5))
            commanded.set()

        def tick(_seconds):
            release.wait(5)
            device._on_gripper("right", feedback(0.67, 0.5))

        device._right_gripper_pub.publish.side_effect = publish
        with FakeRos(), patch.object(device_module.time, "sleep", side_effect=tick):
            worker = threading.Thread(target=lambda: results.update(grasp=device.gripper(
                {"action": "grasp", "side": "right", "width_mm": 27})))
            worker.start()
            self.assertTrue(commanded.wait(5))
            for args in ({"action": "set", "side": "right", "width_mm": 50},
                         {"action": "open", "side": "both"},
                         {"action": "grasp", "side": "right", "width_mm": 73}):
                with self.subTest(args=args), self.assertRaisesRegex(RuntimeError, "right gripper is busy"):
                    device.gripper(args)
            device.gripper({"action": "set", "side": "left", "position": 0.3})  # other side is free
            release.set()
            worker.join(5)
        self.assertFalse(worker.is_alive())
        self.assertTrue(results["grasp"]["holding"])
        self.assertEqual(len(sent(device._right_gripper_pub)), 1)
        self.assertEqual(sent(device._left_gripper_pub), [0.3])
        with FakeRos():
            device.gripper({"action": "open", "side": "right"})  # released afterwards
        self.assertEqual(sent(device._right_gripper_pub)[-1], 0.0)


class SchemaTest(unittest.TestCase):
    def test_card_exposes_grasp_and_width(self):
        device = types.SimpleNamespace(gripper=lambda payload: payload)
        tool = {plugin.name: plugin.get_tool()
                for plugin in plugins.build_plugins({"plugins": {"gripper": CONFIG["plugins"]["gripper"]}},
                                                    "test", device)}["gripper"]
        schema = tool["inputSchema"]
        self.assertIn("grasp", schema["properties"]["action"]["enum"])
        self.assertEqual(schema["x-action-params"]["grasp"]["params"], ["side", "width_mm", "squeeze_mm"])
        self.assertEqual(schema["x-action-params"]["set"]["params"], ["side", "position", "width_mm"])
        self.assertEqual(schema["properties"]["squeeze_mm"]["default"], 5.0)
        self.assertNotIn("x-hooks", schema)

    def test_module_is_shipped_in_the_image(self):
        self.assertIn("gripper_model.py", (ROOT / "Dockerfile").read_text())
        self.assertTrue(callable(gripper_model.clamp_negatives))


if __name__ == "__main__":
    unittest.main()
