from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock
import json
import sys
import unittest

DRIVER = Path(__file__).resolve().parents[1] / "deep_robotics/lynx_m20"
sys.path.insert(0, str(DRIVER))
import device

class LightCommandTests(unittest.TestCase):
    def setUp(self):
        self.native = Mock()
        self.plugin = device.M20DevicePlugin(SimpleNamespace(native=self.native))

    def test_boolean_inputs_are_sent_as_independent_vendor_fields(self):
        self.native.request.return_value = {"PatrolDevice": {"Items": {"ErrorCode": 0}}}
        result = self.plugin.dispatch("lights", {"front": False, "rear": True})
        self.native.request.assert_called_once_with(1101, 2, {"Front": 0, "Back": 1})
        self.assertEqual(0, result["PatrolDevice"]["Items"]["ErrorCode"])
        self.assertFalse(result["physical_state_confirmed"])

    def test_missing_or_coerced_values_do_not_send_a_command(self):
        for args in ({"front": True}, {"front": "false", "rear": True},
                     {"front": False, "rear": 1}, {"front": None, "rear": False}):
            with self.subTest(args=args):
                self.assertEqual("error", self.plugin.dispatch("lights", args)["state"])
        self.native.request.assert_not_called()
