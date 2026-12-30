"""Integration checks for the Panther arm_servo + eef_grasp cards."""

from __future__ import annotations

import json
import sys
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace

import yaml

DRIVER = Path(__file__).resolve().parents[1]
ROOT = DRIVER.parents[1]
sys.path[:0] = [str(DRIVER), str(ROOT)]

import core_bridge
import device as device_module
import plugins
from contracts import parse_joint_limits


class FakeDevice:
    def __init__(self):
        self._arm_lock = threading.RLock()
        self._model_joint_limits = parse_joint_limits(
            (DRIVER / "resource" / "panther.urdf").read_text()
        )
        self._joint_limits = {}
        self._cfg = {"plugins": {}}
        self.topics = {}


class RegistrationTest(unittest.TestCase):
    def test_build_plugins_registers_arm_servo_and_eef_grasp(self):
        config = {
            "plugins": {
                "arm_servo": {"enabled": True, "dry_run": True},
                "eef_grasp": {"enabled": True, "dry_run": True},
                "grasp": {"enabled": True, "dry_run": True},
            }
        }
        device = FakeDevice()
        built = plugins.build_plugins(config, "unixai_panther", device)
        tools = {p.get_tool()["name"]: p.get_tool() for p in built}
        self.assertIn("arm_servo", tools)
        self.assertIn("eef_grasp", tools)
        self.assertIn("grasp", tools)
        self.assertIs(device._arm_servo, next(p for p in built if p.get_tool()["name"] == "arm_servo"))
        self.assertIs(device._eef_grasp, next(p for p in built if p.get_tool()["name"] == "eef_grasp"))
        self.assertIs(device._grasp_task, next(p for p in built if p.get_tool()["name"] == "grasp"))
        json.dumps(tools, allow_nan=False)
        # arm_servo owns only the arms; eef_grasp owns only the grippers.
        self.assertEqual(tools["arm_servo"]["inputSchema"]["x-resource"], ["arm_l", "arm_r"])
        self.assertEqual(tools["eef_grasp"]["inputSchema"]["x-resource"], ["hand_l", "hand_r"])
        self.assertEqual(
            tools["arm_servo"]["control_interface"]["groups"][0]["tip_link"], "link_lf"
        )
        self.assertEqual(
            tools["eef_grasp"]["topic_out"][0]["topic"], "/unixai_panther/panther/eef_grasp/state"
        )

    def test_shipped_config_enables_both_cards_safely(self):
        config = yaml.safe_load((DRIVER / "config.yaml").read_text())
        arm = config["plugins"]["arm_servo"]
        eef = config["plugins"]["eef_grasp"]
        self.assertTrue(arm["enabled"])
        self.assertTrue(arm["dry_run"])
        self.assertEqual(arm["expected_hz"], 30.0)
        self.assertTrue(eef["enabled"])
        self.assertTrue(eef["dry_run"])
        grasp = config["plugins"]["grasp"]
        self.assertTrue(grasp["enabled"])
        self.assertTrue(grasp["dry_run"])
        self.assertEqual(eef["approach_mode"], "side")
        self.assertIn("right", eef["width_calibration"])
        self.assertEqual(set(eef["force_levels"]), {"gentle", "medium", "firm"})
        self.assertEqual(eef["force_levels"]["medium"]["squeeze_mm"], 5.0)

    def test_driver_manifest_lists_the_new_cards(self):
        manifest = yaml.safe_load((DRIVER / "driver.yaml").read_text(encoding="utf-8"))
        names = {card["name"] for card in manifest["cards"]}
        self.assertIn("arm_servo", names)
        self.assertIn("eef_grasp", names)
        self.assertIn("grasp", names)
        self.assertIn("arm_control", names)
        self.assertIn("gripper", names)

    def test_bridge_declares_state_grasp_output_topic(self):
        topics = core_bridge.output_topics("unixai_panther")
        self.assertEqual(
            topics["eef_grasp_state"],
            {"topic": "/unixai_panther/panther/eef_grasp/state", "format": "state/grasp"},
        )
        encoded = core_bridge.encode_bridge_payload(
            "eef_grasp_state", {"schema": "motus.grasp/1", "held": True}
        )
        self.assertEqual(encoded["kind"], "string")
        self.assertEqual(json.loads(encoded["data"])["held"], True)


class GripperGuardTest(unittest.TestCase):
    def _fake_device(self, holding):
        dev = object.__new__(device_module.PantherDevice)
        dev._arm_lock = threading.RLock()
        dev._teleop_grippers_owned = False
        dev._eef_grasp = SimpleNamespace(is_holding=lambda side="both": holding)
        dev._cfg = {"plugins": {"gripper": {"open_position": 0.0, "closed_position": 1.0}}}
        dev._ensure_motion_ready = lambda: None
        dev.controller_states = lambda: {
            "left_unix_gripper3_controller": "active",
            "right_unix_gripper3_controller": "active",
        }
        dev._published = []
        dev._publish_gripper_position = lambda side, position: dev._published.append((side, position))
        return dev

    def test_regular_gripper_card_refuses_while_eef_grasp_holds(self):
        dev = self._fake_device(True)
        with self.assertRaisesRegex(RuntimeError, "eef_grasp is holding"):
            device_module.PantherDevice.gripper(dev, {"action": "set", "side": "right", "position": 0.2})
        self.assertEqual(dev._published, [])
        # release/reset of the holding latch unblocks the regular card
        dev._eef_grasp = SimpleNamespace(is_holding=lambda side="both": False)
        res = device_module.PantherDevice.gripper(dev, {"action": "open", "side": "right"})
        self.assertEqual(res["state"], "commanded")
        self.assertEqual(dev._published, [("right", 0.0)])

    def test_regular_gripper_card_refuses_while_grasp_task_is_moving(self):
        dev = self._fake_device(False)
        dev._grasp_task = SimpleNamespace(is_active=lambda: True)
        with self.assertRaisesRegex(RuntimeError, "grasp task is active"):
            device_module.PantherDevice.gripper(dev, {"action": "set", "side": "right", "position": 0.2})
        self.assertEqual(dev._published, [])


if __name__ == "__main__":
    unittest.main()
