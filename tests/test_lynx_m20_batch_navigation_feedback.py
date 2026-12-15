from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch
import json
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "deep_robotics/lynx_m20"))
import device

class NavigationInputTest(unittest.TestCase):
    def setUp(self):
        self.native = Mock()
        self.plugin = device.M20ProNavigationPlugin(SimpleNamespace(native=self.native))

    def test_unknown_action_and_invalid_input_do_not_call_robot(self):
        for action, args in (("bogus", {"x": 0, "y": 0, "yaw": 0}),
                             ("goal", {"x": float("nan"), "y": 0, "yaw": 0}),
                             ("goal", {"x": 0, "y": 0, "yaw": 0, "map_id": True})):
            self.assertEqual("error", self.plugin.dispatch(action, args)["state"])
        self.native.request.assert_not_called()

    def test_verified_map_id_is_forwarded_without_claiming_arrival(self):
        self.native.request.return_value = {"PatrolDevice": {"Items": {}}}
        result = self.plugin.dispatch("goal", {"x": 0, "y": 2, "yaw": 0, "map_id": 7})
        args = self.native.request.call_args.args
        self.assertEqual((1003, 1, 7), (args[0], args[1], args[2]["MapID"]))
        self.assertFalse(result["arrival_confirmed"])

    def test_status_and_cancel_keep_distinct_native_requests(self):
        self.plugin.dispatch("status", {})
        self.native.request.assert_called_with(1007, 1)
        self.plugin.dispatch("cancel", {})
        self.native.request.assert_called_with(1004, 1)
