import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

from common.vendor_runtime import DriverBundle

DRIVER = Path(__file__).resolve().parents[1] / "deep_robotics/lynx_m20"
with patch.object(sys, "path", [str(DRIVER), *sys.path]):
    from deep_robotics.lynx_m20 import device


def _ack(code=0):
    return {"PatrolDevice": {"Type": 1101, "Command": 2, "Items": {"ErrorCode": code}}}


class LightCardTests(unittest.TestCase):
    def setUp(self):
        self.native = Mock()
        nodes = SimpleNamespace(native=self.native)
        self.bundle = DriverBundle([device.M20LightsPlugin(nodes), device.M20DevicePlugin(nodes)])

    def call(self, action, **arguments):
        return self.bundle.dispatch("lights", {"action": action, **arguments})

    def test_explicit_set_and_all_shortcuts_send_both_vendor_fields(self):
        self.native.request.return_value = _ack(0)
        front_only = self.call("set", front="on", rear="off")
        self.native.request.assert_called_with(1101, 2, {"Front": 1, "Back": 0})
        self.assertEqual(("acknowledged", True, False), (front_only["state"], front_only["requested_front"], front_only["requested_rear"]))
        self.assertFalse(front_only["physical_state_confirmed"])

        rear_only = self.call("set", front="off", rear="on")
        self.native.request.assert_called_with(1101, 2, {"Front": 0, "Back": 1})
        self.assertEqual((False, True), (rear_only["requested_front"], rear_only["requested_rear"]))

        all_on = self.call("all_on")
        self.native.request.assert_called_with(1101, 2, {"Front": 1, "Back": 1})
        self.assertEqual(("acknowledged", True, True), (all_on["state"], all_on["requested_front"], all_on["requested_rear"]))

        all_off = self.call("all_off")
        self.native.request.assert_called_with(1101, 2, {"Front": 0, "Back": 0})
        self.assertEqual(("acknowledged", False, False), (all_off["state"], all_off["requested_front"], all_off["requested_rear"]))

    def test_invalid_action_or_switch_value_sends_no_command(self):
        for args in (
            {"action": "set", "front": "on"},
            {"action": "set", "front": "true", "rear": "off"},
            {"action": "set", "front": True, "rear": False},
            {"action": "set", "front": "off", "rear": 1},
            {"action": "set", "front": None, "rear": "off"},
            {"action": "on", "target": "front"},
            {"action": "lights_status"},
        ):
            with self.subTest(args=args):
                with self.assertRaises(ValueError):
                    self.bundle.dispatch("lights", args)
        self.native.request.assert_not_called()

    def test_reply_classification_and_errors(self):
        for items, expected in (
            ({"Front": 1, "Back": 0}, "unconfirmed"),
            ({"ErrorCode": False}, "invalid_reply"),
            ({"ErrorCode": "0"}, "acknowledged"),
            ({"ErrorCode": "7"}, "rejected"),
        ):
            with self.subTest(items=items):
                self.native.request.return_value = {"PatrolDevice": {"Type": 1101, "Command": 2, "Items": items}}
                result = self.call("set", front="on", rear="off")
                self.assertEqual(expected, result["state"])
                self.assertFalse(result["physical_state_confirmed"])

        self.native.request.return_value = {
            "PatrolDevice": {"Type": 1101, "Command": 2, "Items": {"ErrorCode": 0}},
            "ErrorCode": 9,
        }
        outer = self.call("all_on")
        self.assertEqual(("rejected", 9), (outer["state"], outer["vendor_error_code"]))

        self.native.request.side_effect = TimeoutError
        timeout = self.call("set", front="on", rear="off")
        self.assertEqual(("unconfirmed", "reply_timeout"), (timeout["state"], timeout["reason"]))

        self.native.request.side_effect = OSError("link down")
        transport = self.call("all_off")
        self.assertEqual(("unconfirmed", "transport_error"), (transport["state"], transport["reason"]))

    def test_schema_and_lifecycle_never_write_lights(self):
        tools = {item["name"]: item for item in self.bundle.get_all_tools()}
        lights = tools["lights"]
        self.assertEqual("actuator", lights["type"])
        schema = lights["inputSchema"]
        self.assertEqual(["set", "all_on", "all_off"], list(schema["x-action-params"]))
        self.assertEqual(["front", "rear"], schema["x-action-params"]["set"]["params"])
        self.assertEqual([], schema["x-action-params"]["all_on"]["params"])
        self.assertEqual([], schema["x-action-params"]["all_off"]["params"])
        for prop_name in ("front", "rear"):
            prop = schema["properties"][prop_name]
            self.assertEqual("string", prop["type"])
            self.assertEqual(["off", "on"], prop["enum"])
            self.assertEqual("off", prop["default"])

        self.assertEqual("ready", self.call("start")["state"])
        self.assertEqual("ready", self.call("info")["state"])
        self.assertEqual("idle", self.call("stop")["state"])
        self.native.request.assert_not_called()

    def test_device_hides_lights_in_schema_but_keeps_legacy_dispatch_compat(self):
        tools = {item["name"]: item for item in self.bundle.get_all_tools()}
        device_schema = tools["device"]["inputSchema"]
        self.assertNotIn("lights", device_schema["x-action-params"])
        self.assertNotIn("lights_status", device_schema["x-action-params"])
        self.assertNotIn("front", device_schema["properties"])
        self.assertNotIn("rear", device_schema["properties"])

        self.native.request.return_value = _ack(0)
        legacy = self.bundle.dispatch("device", {"action": "lights", "front": True, "rear": False})
        self.native.request.assert_called_once_with(1101, 2, {"Front": 1, "Back": 0})
        self.assertEqual("acknowledged", legacy["state"])
        self.assertTrue(legacy["deprecated"])
        self.assertEqual("lights", legacy["replacement_card"])

        with self.assertRaises(ValueError):
            self.bundle.dispatch("device", {"action": "lights", "front": "yes", "rear": False})
        with self.assertRaises(ValueError):
            self.bundle.dispatch("device", {"action": "lights_status"})
