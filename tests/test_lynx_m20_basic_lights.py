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

    def test_on_and_off_preserve_other_lamp_only_after_ack(self):
        self.native.request.return_value = _ack(0)
        res = self.call("on", target="front")
        self.native.request.assert_called_with(1101, 2, {"Front": 1, "Back": 0})
        self.assertEqual(("acknowledged", "front", True, False), (res["state"], res["target"], res["requested_front"], res["requested_rear"]))
        self.assertFalse(res["physical_state_confirmed"])

        self.call("on", target="rear")
        self.native.request.assert_called_with(1101, 2, {"Front": 1, "Back": 1})

        # Rejected write must not mutate tracked lamp state.
        self.native.request.return_value = _ack(3)
        rejected = self.call("off", target="front")
        self.assertEqual(("rejected", 3), (rejected["state"], rejected["vendor_error_code"]))

        self.native.request.return_value = _ack(0)
        self.call("off", target="rear")
        self.native.request.assert_called_with(1101, 2, {"Front": 1, "Back": 0})

        self.call("off", target="both")
        self.native.request.assert_called_with(1101, 2, {"Front": 0, "Back": 0})

    def test_invalid_action_or_target_sends_no_command(self):
        for args in (
            {"action": "on"},
            {"action": "on", "target": "left"},
            {"action": "off", "target": True},
            {"action": "off", "target": None},
            {"action": "lights", "target": "front"},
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
                result = self.call("on", target="front")
                self.assertEqual(expected, result["state"])
                self.assertFalse(result["physical_state_confirmed"])

        self.native.request.return_value = {
            "PatrolDevice": {"Type": 1101, "Command": 2, "Items": {"ErrorCode": 0}},
            "ErrorCode": 9,
        }
        outer = self.call("on", target="both")
        self.assertEqual(("rejected", 9), (outer["state"], outer["vendor_error_code"]))

        self.native.request.side_effect = TimeoutError
        timeout = self.call("on", target="front")
        self.assertEqual(("unconfirmed", "reply_timeout"), (timeout["state"], timeout["reason"]))

        self.native.request.side_effect = OSError("link down")
        transport = self.call("off", target="both")
        self.assertEqual(("unconfirmed", "transport_error"), (transport["state"], transport["reason"]))

    def test_schema_and_lifecycle_never_write_lights(self):
        tools = {item["name"]: item for item in self.bundle.get_all_tools()}
        lights = tools["lights"]
        self.assertEqual("actuator", lights["type"])
        schema = lights["inputSchema"]
        self.assertEqual(["on", "off"], list(schema["x-action-params"]))
        self.assertEqual(["target"], schema["x-action-params"]["on"]["params"])
        self.assertEqual(["target"], schema["x-action-params"]["off"]["params"])
        target_prop = schema["properties"]["target"]
        self.assertEqual("string", target_prop["type"])
        self.assertEqual(["front", "rear", "both"], target_prop["enum"])
        self.assertEqual("front", target_prop["default"])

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
