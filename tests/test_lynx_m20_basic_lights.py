from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch
import sys
import unittest

DRIVER = Path(__file__).resolve().parents[1] / "deep_robotics/lynx_m20"
sys.path.insert(0, str(DRIVER))
import device
from basic_server import BasicServerClient, encode_frame
from common.vendor_runtime import DriverBundle


class LightCommandTests(unittest.TestCase):
    def setUp(self):
        self.native = Mock()
        self.bundle = DriverBundle([device.M20DevicePlugin(SimpleNamespace(native=self.native))])

    def call(self, action, **arguments):
        return self.bundle.dispatch("device", {"action": action, **arguments})

    def test_boolean_inputs_are_sent_as_independent_vendor_fields(self):
        self.native.request.return_value = {"PatrolDevice": {
            "Type": 1101, "Command": 2, "Items": {"ErrorCode": 0},
        }}
        result = self.call("lights", front=False, rear=True)
        self.native.request.assert_called_once_with(1101, 2, {"Front": 0, "Back": 1})
        self.assertEqual(0, result["PatrolDevice"]["Items"]["ErrorCode"])
        self.assertEqual("acknowledged", result["state"])
        self.assertFalse(result["physical_state_confirmed"])

    def test_missing_or_coerced_values_do_not_send_a_command(self):
        for args in ({"front": True}, {"front": "false", "rear": True},
                     {"front": False, "rear": 1}, {"front": None, "rear": False}):
            with self.subTest(args=args):
                with self.assertRaises(ValueError):
                    self.call("lights", **args)
        self.native.request.assert_not_called()

    def test_rejection_and_timeout_are_distinct(self):
        self.native.request.return_value = {"PatrolDevice": {
            "Type": 1101, "Command": 2, "Items": {"ErrorCode": 3},
        }}
        rejected = self.call("lights", front=True, rear=False)
        self.assertEqual(("rejected", 3), (rejected["state"], rejected["vendor_error_code"]))
        self.native.request.side_effect = TimeoutError
        timeout = self.call("lights", front=True, rear=False)
        self.assertEqual(("unconfirmed", "reply_timeout"), (timeout["state"], timeout["reason"]))
        self.assertFalse(timeout["physical_state_confirmed"])

    def test_lifecycle_never_writes_lights(self):
        for action in ("start", "info", "stop"):
            self.call(action)
        self.native.request.assert_not_called()


class LightStatusTests(unittest.TestCase):
    def setUp(self):
        self.native = BasicServerClient({})
        self.link = Mock()
        self.native._tcp = self.link
        self.bundle = DriverBundle([device.M20DevicePlugin(SimpleNamespace(native=self.native))])

    def status(self):
        return self.bundle.dispatch("device", {"action": "lights_status"})

    def test_report_following_heartbeat_ack_is_read_without_writes(self):
        self.link.recv.return_value = encode_frame(1, 100, 100) + encode_frame(
            42, 1002, 5, {"Led": {"Fill": {"Front": 0, "Back": 1}}},
        )
        self.native.request(100, 100)
        status = self.status()
        self.assertEqual(("reported", False, True), (status["state"], status["front"], status["rear"]))
        self.link.sendall.assert_called_once()

    def test_waiting_stale_and_invalid_are_not_reported_as_off(self):
        self.assertEqual("waiting", self.status()["state"])
        report = {"PatrolDevice": {"Type": 1002, "Command": 5,
                                   "Items": {"Led": {"Fill": {"Front": 0, "Back": 0}}}}}
        with patch.object(device.time, "monotonic", side_effect=[10, 13]):
            self.native._remember(report)
            stale = self.status()
        self.assertEqual(("stale", None, None), (stale["state"], stale["front"], stale["rear"]))
        self.native._remember({"PatrolDevice": {"Type": 1002, "Command": 5,
                                               "Items": {"Led": {"Fill": {"Front": True, "Back": 3}}}}})
        self.assertEqual("invalid", self.status()["state"])
        self.native.enabled = False
        self.assertEqual("disabled", self.status()["state"])
        self.link.sendall.assert_not_called()
