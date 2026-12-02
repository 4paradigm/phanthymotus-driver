"""Shared DriverBundle accepts ordered plugin collections and mappings."""

from __future__ import annotations

import sys
import unittest
from collections import OrderedDict
from pathlib import Path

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


class ActionResponseHookTests(unittest.TestCase):
    def test_hook_reaches_only_plugins_that_define_it(self):
        class WithHook:
            def __init__(self):
                self.seen = []

            def response_sent(self, action_id):
                self.seen.append(action_id)

        hook, plain = WithHook(), object()
        DriverBundle([hook, plain]).action_response_sent("aid")
        self.assertEqual(hook.seen, ["aid"])

    def test_hook_exception_does_not_escape(self):
        class Bad:
            def response_sent(self, action_id):
                raise RuntimeError("boom")

        DriverBundle([Bad()]).action_response_sent("aid")  # must not raise

    def test_empty_action_id_is_ignored(self):
        class WithHook:
            def __init__(self):
                self.seen = []

            def response_sent(self, action_id):
                self.seen.append(action_id)

        hook = WithHook()
        DriverBundle([hook]).action_response_sent(None)
        self.assertEqual(hook.seen, [])


if __name__ == "__main__":
    unittest.main()
