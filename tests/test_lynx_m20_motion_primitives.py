"""Offline contracts for the M20 closed-loop motion primitive card."""

from __future__ import annotations

import importlib.util
import math
import sys
import threading
import time
import unittest
from pathlib import Path
from unittest.mock import Mock, patch


ROOT = Path(__file__).resolve().parents[1]
DRIVER = ROOT / "deep_robotics/lynx_m20"
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(DRIVER))


def load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader
    spec.loader.exec_module(module)
    return module


primitives = load("lynx_m20_motion_primitives", DRIVER / "motion_primitives.py")
plugin_module = load("lynx_m20_motion_primitives_plugin", DRIVER / "motion_primitives_plugin.py")
m20 = load("lynx_m20_primitives_device", DRIVER / "device.py")


def yaw_quaternion(yaw):
    return {"x": 0.0, "y": 0.0, "z": math.sin(yaw / 2.0), "w": math.cos(yaw / 2.0)}


class FakePrimitiveNodes:
    """Simulated base: one ownership slot, integration per 20 Hz update."""

    is_pro = True
    x_scale = 2.0
    y_scale = 2.0
    yaw_scale = 3.0

    def __init__(self):
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.motion_state = 17
        self.estop = 0
        self.owner = None
        self.command = None
        self.commands = []
        self.stops = []
        self.available = True

    def fresh_stream_value(self, key, max_age=0.3):
        if not self.available:
            return None, None
        if key == "motion_info":
            return {"data": {"motion_state": {"state": self.motion_state}}}, 0.0
        if key == "hard_estop":
            return {"value": self.estop}, 0.0
        if key == "odometry":
            if not self.is_pro:
                return None, None
            return {"pose": {"pose": {
                "position": {"x": self.x, "y": self.y},
                "orientation": yaw_quaternion(self.yaw),
            }}}, 0.0
        if key == "imu":
            return {"orientation": yaw_quaternion(self.yaw), "orientation_covariance": [0.0] * 9}, 0.0
        return None, None

    def start_owned_velocity(self, owner, values, duration):
        if self.owner is not None:
            raise RuntimeError("motion stream is busy")
        self.owner = owner
        self.command = dict(values)
        self.commands.append(dict(values))
        return {"state": "published"}

    def update_owned_velocity(self, owner, values):
        if self.owner != owner:
            return False
        self.command = dict(values)
        self.commands.append(dict(values))
        self.x += values.get("X", 0.0) * self.x_scale * primitives.CONTROL_INTERVAL_S
        self.y += values.get("Y", 0.0) * self.y_scale * primitives.CONTROL_INTERVAL_S
        self.yaw = math.remainder(self.yaw + values.get("Yaw", 0.0) * self.yaw_scale * primitives.CONTROL_INTERVAL_S,
                                  math.tau)
        return True

    def stop_owned_velocity(self, owner, reason="command"):
        if self.owner != owner:
            return False
        self.owner = None
        self.command = None
        self.stops.append(reason)
        return True


class MotionPrimitiveMathTests(unittest.TestCase):
    def test_validation_limits(self):
        for kwargs in (
            {"distance_m": 0},
            {"distance_m": 11},
            {"distance_m": 1, "speed": 0},
            {"distance_m": 1, "speed": 0.9},
            {"distance_m": 1, "timeout_s": 0.5},
            {"distance_m": 1, "timeout_s": 61},
            {"distance_m": 1, "tolerance": 0.001},
            {"distance_m": True},
        ):
            action = "move_distance"
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                primitives.MotionPrimitive(action, **kwargs)
        for angle in (0, 181, -181):
            with self.assertRaises(ValueError):
                primitives.MotionPrimitive("turn_angle", angle_deg=angle)
        with self.assertRaises(ValueError):
            primitives.MotionPrimitive("unknown")

    def test_move_distance_closes_on_odometry_and_completes(self):
        primitive = primitives.MotionPrimitive("move_distance", distance_m=0.5, speed=0.5, tolerance=0.02)
        now = 0.0
        x = 0.0
        primitive.begin((x, 0.0, 0.0), now)
        self.assertGreater(primitive.command["X"], 0)
        for _ in range(300):
            now += primitives.CONTROL_INTERVAL_S
            x += primitive.command["X"] * 2.0 * primitives.CONTROL_INTERVAL_S
            primitive.update((x, 0.0, 0.0), now)
            if primitive.phase == "completed":
                break
        self.assertEqual("completed", primitive.phase)
        self.assertLessEqual(abs(primitive.remaining), 0.02 + 1e-9)
        self.assertAlmostEqual(0.5, primitive.progress, delta=0.03)
        self.assertEqual({"X": 0.0, "Y": 0.0, "Z": 0.0, "Roll": 0.0, "Pitch": 0.0, "Yaw": 0.0}, primitive.command)
        self.assertEqual("completed", primitive.status(now)["phase"])

    def test_reverse_move_commands_negative_axis(self):
        primitive = primitives.MotionPrimitive("move_distance", distance_m=-0.3)
        primitive.begin((0.0, 0.0, 0.0), 0.0)
        self.assertLess(primitive.command["X"], 0)
        self.assertEqual(0.0, primitive.command["Yaw"])

    def test_turn_uses_yaw_across_pi_wrap(self):
        primitive = primitives.MotionPrimitive("turn_angle", angle_deg=30.0, speed=0.5, tolerance=1.0)
        now = 0.0
        yaw = math.pi - 0.05
        primitive.begin(yaw, now)
        self.assertGreater(primitive.command["Yaw"], 0)
        for _ in range(300):
            now += primitives.CONTROL_INTERVAL_S
            yaw = math.remainder(yaw + primitive.command["Yaw"] * 1.0 * primitives.CONTROL_INTERVAL_S, math.tau)
            primitive.update(yaw, now)
            if primitive.phase == "completed":
                break
        self.assertEqual("completed", primitive.phase)
        self.assertAlmostEqual(30.0, math.degrees(primitive.progress), delta=1.0)

    def test_stall_marks_failed_without_progress(self):
        primitive = primitives.MotionPrimitive("move_distance", distance_m=1.0)
        primitive.begin((0.0, 0.0, 0.0), 0.0)
        now = 0.0
        for _ in range(int(6.0 / primitives.CONTROL_INTERVAL_S)):
            now += primitives.CONTROL_INTERVAL_S
            primitive.update((0.0, 0.0, 0.0), now)
            if primitive.phase == "failed":
                break
        self.assertEqual("failed", primitive.phase)
        self.assertEqual("NO_PROGRESS", primitive.failure_code)
        self.assertEqual(0.0, primitive.command["X"])

    def test_imu_yaw_rejects_unavailable_orientation(self):
        self.assertAlmostEqual(0.0, primitives.imu_yaw({"orientation": yaw_quaternion(0.0)}), places=6)
        self.assertAlmostEqual(math.pi / 2, primitives.imu_yaw({"orientation": yaw_quaternion(math.pi / 2)}), places=6)
        covariance = [-1.0] + [0.0] * 8
        self.assertIsNone(primitives.imu_yaw({"orientation": yaw_quaternion(0.0), "orientation_covariance": covariance}))
        self.assertIsNone(primitives.imu_yaw({"orientation": {"w": 0.0, "x": 0.0, "y": 0.0, "z": 0.0}}))
        self.assertIsNone(primitives.imu_yaw(None))

    def test_odometry_pose_and_estop_parsing(self):
        payload = {"pose": {"pose": {"position": {"x": 1.5, "y": -2.0}, "orientation": yaw_quaternion(0.4)}}}
        x, y, yaw = primitives.odometry_pose(payload)
        self.assertAlmostEqual(1.5, x)
        self.assertAlmostEqual(-2.0, y)
        self.assertAlmostEqual(0.4, yaw)
        self.assertIsNone(primitives.odometry_pose({"pose": {"pose": {}}}))
        self.assertFalse(primitives.estop_active({"value": 0}))
        self.assertTrue(primitives.estop_active({"value": 1}))
        self.assertFalse(primitives.estop_active(None))


class MotionPrimitivesCardTests(unittest.TestCase):
    def make_plugin(self, nodes=None):
        nodes = nodes or FakePrimitiveNodes()
        plugin = plugin_module.M20MotionPrimitivesPlugin(nodes)
        self.addCleanup(plugin.stop)
        return plugin, nodes

    @staticmethod
    def wait_finished(plugin, timeout=4.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            status = plugin.dispatch("status", {})
            if status.get("state") not in ("running", "accepted"):
                return status
            time.sleep(0.02)
        raise AssertionError("motion primitive did not finish in time")

    def test_dockerfile_and_marketplace_list_include_the_card(self):
        dockerfile = (DRIVER / "Dockerfile").read_text(encoding="utf-8")
        self.assertIn("motion_primitives.py", dockerfile)
        self.assertIn("motion_primitives_plugin.py", dockerfile)
        manifest = (DRIVER / "driver.yaml").read_text(encoding="utf-8")
        self.assertIn("name: motion_primitives", manifest)

    def test_schema_exposes_completion_and_relative_actions(self):
        plugin, _ = self.make_plugin()
        definition = plugin.get_tools()[0]
        self.assertEqual(("motion_primitives", "actuator"), (definition["name"], definition["type"]))
        schema = definition["inputSchema"]
        self.assertEqual(["move_distance", "turn_angle", "stop", "status"], schema["properties"]["action"]["enum"])
        self.assertEqual(["move_distance", "turn_angle"], schema["x-completion"]["actions"])
        self.assertEqual(["distance_m", "speed", "tolerance_m", "timeout_s"],
                         schema["x-action-params"]["move_distance"]["params"])
        self.assertEqual(["angle_deg", "rate", "tolerance_deg", "timeout_s"],
                         schema["x-action-params"]["turn_angle"]["params"])
        self.assertEqual(60, schema["properties"]["timeout_s"]["maximum"])
        self.assertEqual("stop", schema["x-hooks"]["on_interrupt_motion"]["action"])

    @patch.object(plugin_module, "_notify_acp_async")
    def test_move_distance_card_completes_closed_loop(self, _notify):
        plugin, nodes = self.make_plugin()
        accepted = plugin.dispatch("move_distance", {
            "distance_m": 0.2, "speed": 0.5, "tolerance_m": 0.02, "timeout_s": 10,
        })
        self.assertEqual("accepted", accepted["state"])
        self.assertTrue(accepted["action_id"].startswith("m20_motion_move_distance_"))
        self.assertEqual("m20_motion_primitive_admitted", type(accepted["action_id"]).response_mark)
        result = self.wait_finished(plugin)
        self.assertEqual("completed", result["state"])
        self.assertIsNone(nodes.owner)
        self.assertTrue(nodes.stops)
        self.assertIn("primitive_completed", nodes.stops[-1])
        self.assertTrue(any(command["X"] > 0 for command in nodes.commands))
        self.assertAlmostEqual(0.2, nodes.x, delta=0.03)

    @patch.object(plugin_module, "_notify_acp_async")
    def test_turn_angle_card_completes_closed_loop(self, _notify):
        plugin, nodes = self.make_plugin()
        accepted = plugin.dispatch("turn_angle", {
            "angle_deg": 20.0, "rate": 0.5, "tolerance_deg": 1.0, "timeout_s": 10,
        })
        self.assertEqual("accepted", accepted["state"])
        result = self.wait_finished(plugin)
        self.assertEqual("completed", result["state"])
        self.assertAlmostEqual(math.radians(20.0), nodes.yaw, delta=math.radians(1.0))
        self.assertIsNone(nodes.owner)

    @patch.object(plugin_module, "_notify_acp_async")
    def test_busy_start_rejected_and_stop_cancels(self, _notify):
        plugin, nodes = self.make_plugin()
        plugin.dispatch("move_distance", {"distance_m": 1.0, "speed": 0.05, "timeout_s": 10})
        with self.assertRaises(ValueError) as caught:
            plugin.dispatch("turn_angle", {"angle_deg": 10.0})
        self.assertIn("another motion primitive is running", str(caught.exception))
        stopped = plugin.dispatch("stop", {})
        self.assertEqual("cancelled", stopped["state"])
        self.assertIsNone(nodes.owner)

    @patch.object(plugin_module, "_notify_acp_async")
    def test_hard_estop_aborts(self, _notify):
        plugin, nodes = self.make_plugin()
        nodes.estop = 1
        with self.assertRaises(ValueError):
            plugin.dispatch("move_distance", {"distance_m": 0.2})
        nodes.estop = 0
        plugin.dispatch("move_distance", {"distance_m": 0.5, "speed": 0.05, "timeout_s": 10})
        nodes.estop = 1
        result = self.wait_finished(plugin)
        self.assertEqual("error", result["state"])
        self.assertEqual("HARD_ESTOP", result["code"])
        self.assertIsNone(nodes.owner)

    @patch.object(plugin_module, "_notify_acp_async")
    def test_stale_feedback_and_preemption_are_cancelled(self, _notify):
        plugin, nodes = self.make_plugin()
        plugin.dispatch("move_distance", {"distance_m": 0.5, "speed": 0.05, "timeout_s": 10})
        nodes.available = False
        result = self.wait_finished(plugin)
        self.assertEqual("error", result["state"])
        self.assertEqual("SENSOR_STALE", result["code"])
        self.assertIsNone(nodes.owner)

        nodes.available = True
        plugin.dispatch("move_distance", {"distance_m": 0.5, "speed": 0.05, "timeout_s": 10})
        nodes.owner = "another_card"
        result = self.wait_finished(plugin)
        self.assertEqual("cancelled", result["state"])
        self.assertEqual("STREAM_PREEMPTED", result["code"])
        self.assertEqual("another_card", nodes.owner)

    def test_move_requires_pro_and_standing(self):
        nodes = FakePrimitiveNodes()
        nodes.is_pro = False
        plugin, _ = self.make_plugin(nodes)
        with self.assertRaises(ValueError) as pro_error:
            plugin.dispatch("move_distance", {"distance_m": 0.2})
        self.assertIn("M20 Pro odometry", str(pro_error.exception))
        nodes.is_pro = True
        nodes.motion_state = 4
        with self.assertRaises(ValueError) as standing_error:
            plugin.dispatch("turn_angle", {"angle_deg": 10.0})
        self.assertIn("must be standing", str(standing_error.exception))

    @patch.object(plugin_module, "_notify_acp_async")
    def test_completion_waits_for_mcp_response(self, notify):
        plugin, _ = self.make_plugin()
        accepted = plugin.dispatch("turn_angle", {"angle_deg": 5.0, "rate": 0.5, "timeout_s": 5})
        action_id = accepted["action_id"]
        result = self.wait_finished(plugin)
        self.assertEqual("completed", result["state"])
        time.sleep(0.1)
        notify.assert_not_called()
        plugin.response_sent(action_id)
        deadline = time.monotonic() + 1.0
        while not notify.called and time.monotonic() < deadline:
            time.sleep(0.02)
        notify.assert_called_once()

    @patch.object(plugin_module, "_notify_acp_async")
    def test_timeout_stops_the_stream(self, _notify):
        plugin, nodes = self.make_plugin()
        plugin.dispatch("move_distance", {"distance_m": 2.0, "speed": 0.05, "timeout_s": 1.0})
        result = self.wait_finished(plugin, timeout=3.0)
        self.assertEqual("error", result["state"])
        self.assertEqual("TIMEOUT", result["code"])
        self.assertIsNone(nodes.owner)
        self.assertTrue(nodes.stops)


class OwnedVelocityStreamTests(unittest.TestCase):
    def test_owned_stream_refuses_busy_and_updates_in_place(self):
        class FakeUdp:
            def __init__(self):
                self.sent = []

            def sendto(self, payload, address):
                self.sent.append((payload, address))

        class FakeNative:
            def __init__(self):
                self.velocity_calls = []

            def send_velocity(self, command, items):
                self.velocity_calls.append((command, dict(items)))
                return {"command": command, "items": items}

        nodes = object.__new__(m20.M20Nodes)
        nodes.config = {"velocity_command_timeout": 0.5, "topics": {"nav_cmd": "/NAV_CMD"}}
        nodes.native = FakeNative()
        nodes.native_velocity_command = 25
        nodes._motion_condition = threading.Condition(threading.Lock())
        nodes.chassis_command_lock = threading.Lock()
        nodes.sleep_state_known = True
        nodes.sleep_interlock = False
        nodes._motion_command = None
        nodes._motion_shutdown = False
        nodes._active_motion = None
        nodes._publish_nav_cmd = lambda velocity: None
        nodes.publish_motion_event = lambda event, **data: None
        nodes._motion_thread = threading.Thread(target=nodes._motion_stream_loop, daemon=True)
        nodes._motion_thread.start()
        self.addCleanup(self.shutdown, nodes)

        zero = {"X": 0.0, "Y": 0.0, "Z": 0.0, "Roll": 0.0, "Pitch": 0.0, "Yaw": 0.0}
        nodes.sleep_interlock = True
        nodes.refresh_sleep_interlock = lambda: False
        with self.assertRaisesRegex(RuntimeError, "sleep_not_cleared"):
            nodes.start_owned_velocity("card_a", zero, duration=1.0)
        self.assertEqual([], nodes.native.velocity_calls)
        nodes.sleep_interlock = False
        nodes.start_owned_velocity("card_a", zero, duration=1.0)
        with self.assertRaises(RuntimeError):
            nodes.start_owned_velocity("card_b", zero, duration=1.0)
        self.assertTrue(nodes.update_owned_velocity("card_a", {**zero, "X": 0.25}))
        self.assertFalse(nodes.update_owned_velocity("card_b", {**zero, "X": 0.5}))
        time.sleep(0.12)  # let the 20 Hz stream thread send the updated values
        self.assertTrue(nodes.stop_owned_velocity("card_a", "test_done"))
        self.assertFalse(nodes.stop_owned_velocity("card_a", "second_stop"))
        self.assertTrue(any(items["X"] == 0.25 for _, items in nodes.native.velocity_calls))
        self.assertIsNone(nodes._motion_command)

    @staticmethod
    def shutdown(nodes):
        with nodes._motion_condition:
            nodes._motion_shutdown = True
            nodes._motion_condition.notify_all()
        nodes._motion_thread.join(1.0)


if __name__ == "__main__":
    unittest.main()
