import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

from common.vendor_runtime import DriverBundle

DRIVER = Path(__file__).resolve().parents[1] / "deep_robotics/lynx_m20"
with patch.object(sys, "path", [str(DRIVER), *sys.path]):
    import basic_server
    from basic_server import BasicServerClient, encode_frame

    from deep_robotics.lynx_m20 import device


class LightCommandTests(unittest.TestCase):
    def setUp(self):
        self.native = Mock()
        nodes = SimpleNamespace(native=self.native)
        self.bundle = DriverBundle([device.M20LightsPlugin(nodes), device.M20DevicePlugin(nodes)])

    def call(self, action, **arguments):
        return self.bundle.dispatch("lights", {"action": action, **arguments})

    def test_switch_dropdown_inputs_are_sent_as_independent_vendor_fields(self):
        self.native.request.return_value = {
            "PatrolDevice": {
                "Type": 1101,
                "Command": 2,
                "Items": {"ErrorCode": 0},
            }
        }
        result = self.call("lights", front="off", rear="on")
        self.native.request.assert_called_once_with(1101, 2, {"Front": 0, "Back": 1})
        self.assertEqual(0, result["PatrolDevice"]["Items"]["ErrorCode"])
        self.assertEqual("acknowledged", result["state"])
        self.assertEqual((False, True), (result["requested_front"], result["requested_rear"]))
        self.assertFalse(result["physical_state_confirmed"])

    def test_missing_or_invalid_switch_values_do_not_send_a_command(self):
        for args in (
            {"front": "on"},
            {"front": "false", "rear": "on"},
            {"front": "off", "rear": 1},
            {"front": True, "rear": False},
            {"front": None, "rear": "off"},
            {"front": "ON", "rear": "off"},
        ):
            with self.subTest(args=args):
                with self.assertRaises(ValueError):
                    self.call("lights", **args)
        self.native.request.assert_not_called()

    def test_rejection_and_timeout_are_distinct(self):
        self.native.request.return_value = {
            "PatrolDevice": {
                "Type": 1101,
                "Command": 2,
                "Items": {"ErrorCode": 3},
            }
        }
        rejected = self.call("lights", front="on", rear="off")
        self.assertEqual(("rejected", 3), (rejected["state"], rejected["vendor_error_code"]))
        self.native.request.side_effect = TimeoutError
        timeout = self.call("lights", front="on", rear="off")
        self.assertEqual(("unconfirmed", "reply_timeout"), (timeout["state"], timeout["reason"]))
        self.assertFalse(timeout["physical_state_confirmed"])

    def test_command_never_infers_success_from_an_echo_or_a_bad_code(self):
        for items, expected in (
            ({"Front": 1, "Back": 0}, "unconfirmed"),
            ({"ErrorCode": False}, "invalid_reply"),
            ({"ErrorCode": "0"}, "acknowledged"),
            ({"ErrorCode": "7"}, "rejected"),
        ):
            with self.subTest(items=items):
                self.native.request.return_value = {
                    "PatrolDevice": {"Type": 1101, "Command": 2, "Items": items}
                }
                result = self.call("lights", front="on", rear="off")
                self.assertEqual(expected, result["state"])
                self.assertEqual(
                    (True, False), (result["requested_front"], result["requested_rear"])
                )
                self.assertFalse(result["physical_state_confirmed"])

    def test_outer_error_overrides_nested_success(self):
        self.native.request.return_value = {
            "PatrolDevice": {"Type": 1101, "Command": 2, "Items": {"ErrorCode": 0}},
            "ErrorCode": 9,
        }
        result = self.call("lights", front="on", rear="off")
        self.assertEqual("rejected", result["state"])
        self.assertEqual(9, result["vendor_error_code"])

    def test_lifecycle_never_writes_lights(self):
        tools = {item["name"]: item for item in self.bundle.get_all_tools()}
        self.assertIn("lights", tools)
        self.assertEqual("actuator", tools["lights"]["type"])
        lights_schema = tools["lights"]["inputSchema"]
        actions = lights_schema["x-action-params"]
        self.assertEqual(["lights", "lights_status"], list(actions))
        self.assertEqual(["front", "rear"], actions["lights"]["params"])
        self.assertEqual([], actions["lights_status"]["params"])
        for prop_name in ("front", "rear"):
            prop = lights_schema["properties"][prop_name]
            self.assertEqual("string", prop["type"])
            self.assertEqual(["off", "on"], prop["enum"])
            self.assertEqual("off", prop["default"])
            self.assertEqual(
                [{"const": "off", "title": "关"}, {"const": "on", "title": "开"}],
                prop["oneOf"],
            )
        self.assertEqual("ready", self.call("start")["state"])
        self.assertEqual("ready", self.call("info")["state"])
        self.assertEqual("idle", self.call("stop")["state"])
        with self.assertRaises(ValueError):
            self.call("unknown")
        self.native.request.assert_not_called()

    def test_device_card_no_longer_exposes_lights_actions(self):
        tools = {item["name"]: item for item in self.bundle.get_all_tools()}
        device_schema = tools["device"]["inputSchema"]
        self.assertNotIn("lights", device_schema["x-action-params"])
        self.assertNotIn("lights_status", device_schema["x-action-params"])
        self.assertNotIn("front", device_schema["properties"])
        self.assertNotIn("rear", device_schema["properties"])
        for action in ("lights", "lights_status"):
            with self.subTest(action=action):
                with self.assertRaises(ValueError):
                    self.bundle.dispatch("device", {"action": action, "front": "on", "rear": "off"})
        self.native.request.assert_not_called()


class LightStatusTests(unittest.TestCase):
    def setUp(self):
        self.native = BasicServerClient({})
        self.link = Mock()
        self.native._tcp = self.link
        self.bundle = DriverBundle([device.M20LightsPlugin(SimpleNamespace(native=self.native))])

    def status(self):
        return self.bundle.dispatch("lights", {"action": "lights_status"})

    def test_report_following_heartbeat_ack_is_read_without_writes(self):
        self.link.recv.return_value = encode_frame(1, 100, 100) + encode_frame(
            42,
            1002,
            5,
            {"Led": {"Fill": {"Front": 0, "Back": 1}}},
        )
        self.native.request(100, 100)
        status = self.status()
        self.assertEqual(
            ("reported", False, True), (status["state"], status["front"], status["rear"])
        )
        self.link.sendall.assert_called_once()

    def test_waiting_stale_and_invalid_are_not_reported_as_off(self):
        self.assertEqual("waiting", self.status()["state"])
        report = {
            "PatrolDevice": {
                "Type": 1002,
                "Command": 5,
                "Items": {"Led": {"Fill": {"Front": 0, "Back": 0}}},
            }
        }
        now = [10.0]
        with patch.object(basic_server.time, "monotonic", side_effect=lambda: now[0]):
            self.native._remember(report)
            now[0] = 13.0
            stale = self.status()
        self.assertEqual(("stale", None, None), (stale["state"], stale["front"], stale["rear"]))
        self.native._remember(
            {
                "PatrolDevice": {
                    "Type": 1002,
                    "Command": 5,
                    "Items": {"Led": {"Fill": {"Front": True, "Back": 3}}},
                }
            }
        )
        self.assertEqual("invalid", self.status()["state"])
        self.native.enabled = False
        self.assertEqual("disabled", self.status()["state"])
        self.link.sendall.assert_not_called()

    def test_disconnect_discards_status_and_partial_frame_without_retrying(self):
        frame = encode_frame(42, 1002, 5, {"Led": {"Fill": {"Front": 1, "Back": 0}}})
        self.link.recv.side_effect = [frame + encode_frame(1, 100, 100), frame[:20], b""]
        self.native.request(100, 100)
        self.assertEqual("reported", self.status()["state"])
        result = self.bundle.dispatch(
            "lights", {"action": "lights", "front": "off", "rear": "off"}
        )
        self.assertEqual("transport_error", result["reason"])
        self.assertEqual("waiting", self.status()["state"])
        self.assertEqual({}, self.native.snapshot()["reports"])
        self.assertEqual(2, self.link.sendall.call_count)
        self.link.close.assert_called_once()
        self.assertFalse(self.native._decoder.buffer)

    def test_send_timeout_resets_tcp_session(self):
        frame = encode_frame(42, 1002, 5, {"Led": {"Fill": {"Front": 1, "Back": 0}}})
        self.link.recv.return_value = frame + encode_frame(1, 100, 100)
        self.native.request(100, 100)
        self.assertEqual("reported", self.status()["state"])
        self.link.sendall.side_effect = TimeoutError()
        result = self.bundle.dispatch("lights", {"action": "lights", "front": "off", "rear": "off"})
        self.assertEqual(("unconfirmed", "reply_timeout"), (result["state"], result["reason"]))
        self.assertEqual("waiting", self.status()["state"])
        self.assertEqual({}, self.native.snapshot()["reports"])
        self.link.close.assert_called_once()

    def test_failed_device_report_cannot_supply_lamp_values(self):
        items = {"ErrorCode": 5, "Led": {"Fill": {"Front": 1, "Back": 0}}}
        self.link.recv.return_value = encode_frame(3, 1002, 5, items) + encode_frame(1, 100, 100)
        self.native.request(100, 100)
        result = self.status()
        self.assertEqual("invalid", result["state"])
        self.assertIsNone(result["front"])
        self.assertIsNone(result["rear"])

    def test_timeout_preserves_unsolicited_report_without_retrying(self):
        frame = encode_frame(42, 1002, 5, {"Led": {"Fill": {"Front": 0, "Back": 1}}})
        self.link.recv.side_effect = [frame, TimeoutError()]
        result = self.bundle.dispatch("lights", {"action": "lights", "front": "on", "rear": "off"})
        self.assertEqual("unconfirmed", result["state"])
        self.link.sendall.assert_called_once()
        status = self.status()
        self.assertEqual((False, True), (status["front"], status["rear"]))
