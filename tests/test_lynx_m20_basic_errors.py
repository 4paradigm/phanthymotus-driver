from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock
import json
import sys
import unittest

DRIVER = Path(__file__).resolve().parents[1] / "deep_robotics/lynx_m20"
sys.path.insert(0, str(DRIVER))
import device

class FaultListTests(unittest.TestCase):
    def setUp(self):
        self.native = Mock()
        self.plugin = device.M20StatePlugin(SimpleNamespace(native=self.native, streams={}, rtsp_streams={}))

    def result(self):
        return self.plugin.dispatch("errors", {"_tool_name": "errors"})

    def test_confirmed_empty_response_is_distinct_from_missing_list(self):
        self.native.request.return_value = {"PatrolDevice": {"Items": {"ErrorList": []}}}
        self.assertEqual({"state": "received", "fault_count": 0}, self.result()["fault_readout"])
        self.native.request.assert_called_once_with(1002, 3)
        self.native.request.return_value = {"PatrolDevice": {"Items": {}}}
        self.assertEqual({"state": "invalid_reply", "fault_count": None}, self.result()["fault_readout"])

    def test_raw_fault_entries_are_preserved(self):
        items = {"ErrorList": [{"Code": 4}]}
        self.native.request.return_value = {"PatrolDevice": {"Items": items}}
        result = self.result()
        self.assertEqual(items, result["PatrolDevice"]["Items"])
        self.assertEqual(1, result["fault_readout"]["fault_count"])

    def test_device_error_is_not_hidden_by_an_empty_list(self):
        self.native.request.return_value = {"PatrolDevice": {"ErrorCode": 4, "Items": {"ErrorList": []}}}
        self.assertEqual("device_error", self.result()["fault_readout"]["state"])

    def test_timeout_and_disabled_are_distinct(self):
        self.native.request.side_effect = TimeoutError("timed out")
        self.assertEqual("timeout", self.result()["fault_readout"]["state"])
        self.native.request.side_effect = None
        self.native.request.return_value = {"state": "disabled"}
        self.assertEqual("disabled", self.result()["fault_readout"]["state"])
