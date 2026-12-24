import importlib.util
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

ROOT = Path(__file__).resolve().parents[1]
DRIVER = ROOT / "deep_robotics/lynx_m20"
for entry in (str(ROOT), str(DRIVER)):
    if entry not in sys.path:
        sys.path.insert(0, entry)

from common.vendor_runtime import DriverBundle


def _load_device():
    existing = sys.modules.get("lynx_m20_contract")
    if existing is not None:
        return existing
    spec = importlib.util.spec_from_file_location("lynx_m20_contract", DRIVER / "device.py")
    module = importlib.util.module_from_spec(spec)
    assert spec and spec.loader
    sys.modules["lynx_m20_contract"] = module
    spec.loader.exec_module(module)
    return module


device = _load_device()


def _ack(code=0):
    return {"PatrolDevice": {"Type": 1101, "Command": 2, "Items": {"ErrorCode": code}}}


class LightCardTests(unittest.TestCase):
    def setUp(self):
        self.native = Mock()
        nodes = SimpleNamespace(native=self.native)
        nodes.run_motion = Mock(side_effect=lambda command, *args: command(*args))
        self.bundle = DriverBundle([device.M20LightsPlugin(nodes), device.M20HibernatePlugin(nodes)])

    def call(self, **arguments):
        return self.bundle.dispatch("lights", arguments)

    def test_explicit_front_and_rear_switches_send_both_vendor_fields(self):
        self.native.request.return_value = _ack(0)
        for front, rear, expected in (
            ("on", "off", (1, 0, True, False)),
            ("off", "on", (0, 1, False, True)),
            ("on", "on", (1, 1, True, True)),
            ("off", "off", (0, 0, False, False)),
        ):
            with self.subTest(front=front, rear=rear):
                result = self.call(front=front, rear=rear, instance_id="card-1")
                self.native.request.assert_called_with(1101, 2, {"Front": expected[0], "Back": expected[1]})
                self.assertEqual(
                    ("acknowledged", expected[2], expected[3]),
                    (result["state"], result["requested_front"], result["requested_rear"]),
                )
                self.assertFalse(result["physical_state_confirmed"])

    def test_invalid_action_or_switch_value_sends_no_command(self):
        for args in (
            {},
            {"front": "on"},
            {"front": "true", "rear": "off"},
            {"front": True, "rear": False},
            {"front": "off", "rear": 1},
            {"front": None, "rear": "off"},
            {"action": "set", "front": "on", "rear": "off"},
            {"action": "all_on"},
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
                result = self.call(front="on", rear="off")
                self.assertEqual(expected, result["state"])
                self.assertFalse(result["physical_state_confirmed"])

        # Non-dict native replies and disabled basic_server state
        for raw_reply, expected in (
            (None, "invalid_reply"),
            ("ok", "invalid_reply"),
            (["unexpected"], "invalid_reply"),
            ({"state": "disabled"}, "disabled"),
        ):
            with self.subTest(raw_reply=raw_reply):
                self.native.request.return_value = raw_reply
                result = self.call(front="on", rear="off")
                self.assertEqual(expected, result["state"])
                self.assertFalse(result["physical_state_confirmed"])

        self.native.request.return_value = {
            "PatrolDevice": {"Type": 1101, "Command": 2, "Items": {"ErrorCode": 0}},
            "ErrorCode": 9,
        }
        outer = self.call(front="on", rear="on")
        self.assertEqual(("rejected", 9), (outer["state"], outer["vendor_error_code"]))

        self.native.request.side_effect = TimeoutError
        timeout = self.call(front="on", rear="off")
        self.assertEqual(("unconfirmed", "reply_timeout"), (timeout["state"], timeout["reason"]))

        self.native.request.side_effect = OSError("link down")
        transport = self.call(front="off", rear="off")
        self.assertEqual(("unconfirmed", "transport_error"), (transport["state"], transport["reason"]))

        self.native.request.side_effect = ValueError("malformed frame")
        malformed = self.call(front="off", rear="off")
        self.assertEqual("invalid_reply", malformed["state"])
        self.assertFalse(malformed["physical_state_confirmed"])

    def test_schema_and_lifecycle_never_write_lights(self):
        tools = {item["name"]: item for item in self.bundle.get_all_tools()}
        lights = tools["lights"]
        self.assertEqual("actuator", lights["type"])
        schema = lights["inputSchema"]
        self.assertNotIn("action", schema["properties"])
        self.assertNotIn("x-action-params", schema)
        self.assertEqual(["front", "rear"], list(schema["properties"]))
        self.assertEqual(["front", "rear"], schema["required"])
        for prop_name in ("front", "rear"):
            prop = schema["properties"][prop_name]
            self.assertEqual("string", prop["type"])
            self.assertEqual(["off", "on"], prop["enum"])
            self.assertEqual("off", prop["default"])

        self.assertEqual("ready", self.call(action="start")["state"])
        self.assertEqual("ready", self.call(action="info")["state"])
        self.assertEqual("idle", self.call(action="stop")["state"])
        self.native.request.assert_not_called()

    def test_hibernation_omits_and_rejects_lights_actions(self):
        tools = {item["name"]: item for item in self.bundle.get_all_tools()}
        schema = tools["hibernation"]["inputSchema"]
        self.assertNotIn("device", tools)
        self.assertNotIn("lights", schema["x-action-params"])
        self.assertNotIn("lights_status", schema["x-action-params"])
        self.assertNotIn("front", schema["properties"])
        self.assertNotIn("rear", schema["properties"])

        for action in ("lights", "lights_status"):
            with self.subTest(action=action):
                with self.assertRaises(ValueError):
                    self.bundle.dispatch("hibernation", {"action": action, "front": True, "rear": False})
        self.native.request.assert_not_called()


if __name__ == "__main__":
    unittest.main()
