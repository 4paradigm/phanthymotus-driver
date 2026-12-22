import unittest
from unittest.mock import Mock

from common.config_errors import ConfigErrorAdapter


class ConfigErrorAdapterTests(unittest.TestCase):
    def setUp(self):
        self.plugin = Mock()
        self.adapter = ConfigErrorAdapter(self.plugin)

    def test_rejected_config_raises_with_message(self):
        self.plugin.dispatch.return_value = {"ok": False, "message": "invalid speed"}
        with self.assertRaisesRegex(ValueError, "^invalid speed$"):
            self.adapter.dispatch("config", {"speed": -1})

    def test_error_state_raises(self):
        self.plugin.dispatch.return_value = {"state": "error", "message": "busy"}
        with self.assertRaisesRegex(ValueError, "^busy$"):
            self.adapter.dispatch("config", {})

    def test_missing_message_uses_tool_name(self):
        self.plugin.dispatch.return_value = {"ok": False}
        with self.assertRaisesRegex(ValueError, "^loco_servo configuration failed$"):
            self.adapter.dispatch("config", {"_tool_name": "loco_servo"})

    def test_successful_config_and_non_config_errors_pass_through(self):
        for action, result in [("config", {"ok": True}), ("start", {"ok": False, "state": "error"})]:
            with self.subTest(action=action):
                self.plugin.dispatch.return_value = result
                self.assertIs(self.adapter.dispatch(action, {}), result)
                self.plugin.dispatch.assert_called_with(action, {})

    def test_attributes_delegate_to_plugin(self):
        self.assertIs(self.adapter.get_tool, self.plugin.get_tool)
