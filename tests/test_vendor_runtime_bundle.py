"""Shared DriverBundle accepts ordered plugin collections and mappings."""

from __future__ import annotations

import sys
import unittest
from collections import OrderedDict
from pathlib import Path
from unittest.mock import Mock

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from common.vendor_runtime import DriverBundle  # noqa: E402


class DriverBundleCollectionTests(unittest.TestCase):
    def test_mapping_registers_plugin_values_not_string_keys(self):
        first, second = object(), object()
        bundle = DriverBundle(OrderedDict((('first', first), ('second', second))))
        self.assertEqual(bundle.plugins, [first, second])

    def test_list_registration_remains_unchanged(self):
        plugin = object()
        bundle = DriverBundle([plugin])
        self.assertEqual(bundle.plugins, [plugin])

    def test_live_discovery_hook_is_used_only_for_tools_list(self):
        plugin = Mock(spec=["get_tool", "get_tool_for_discovery", "dispatch"])
        plugin.get_tool.return_value = {"name": "motion", "type": "actuator"}
        plugin.get_tool_for_discovery.return_value = {
            **plugin.get_tool.return_value,
            "inputSchema": {"properties": {"skill": {"enum": ["wave"]}}},
        }
        bundle = DriverBundle([plugin])

        self.assertEqual(bundle.get_all_tools(), [plugin.get_tool_for_discovery.return_value])
        plugin.get_tool.assert_not_called()
        self.assertIs(bundle.dispatch("motion", {"action": "execute", "skill": "wave"}),
                      plugin.dispatch.return_value)
        plugin.get_tool.assert_called_once_with()
        plugin.get_tool_for_discovery.assert_called_once_with()
        plugin.dispatch.assert_called_once_with("execute", {"skill": "wave", "_tool_name": "motion"})


if __name__ == "__main__":
    unittest.main()
