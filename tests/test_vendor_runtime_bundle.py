"""Shared DriverBundle accepts ordered plugin collections and mappings."""

from __future__ import annotations

import sys
import unittest
from collections import OrderedDict
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from common.vendor_runtime import DriverBundle, DualDomainROS2  # noqa: E402


class DriverBundleCollectionTests(unittest.TestCase):
    def test_mapping_registers_plugin_values_not_string_keys(self):
        first, second = object(), object()
        bundle = DriverBundle(OrderedDict((('first', first), ('second', second))))
        self.assertEqual(bundle.plugins, [first, second])

    def test_list_registration_remains_unchanged(self):
        plugin = object()
        bundle = DriverBundle([plugin])
        self.assertEqual(bundle.plugins, [plugin])


class DualDomainExecutorStatusTests(unittest.TestCase):
    def test_invalid_handle_recovers_and_reports_running(self):
        import threading
        from types import ModuleType, SimpleNamespace

        class FakeInvalidHandle(Exception):
            pass

        done = threading.Event()
        calls = [0]
        alive = [True]

        class FakeExecutor:
            def spin_once(self, timeout_sec=0.1):
                calls[0] += 1
                if calls[0] == 1:
                    raise FakeInvalidHandle("destroyed")
                done.set()
                alive[0] = False

        fake_exc_mod = ModuleType("rclpy.exceptions")
        fake_exc_mod.InvalidHandle = FakeInvalidHandle
        prev = sys.modules.get("rclpy.exceptions")
        sys.modules["rclpy.exceptions"] = fake_exc_mod
        try:
            ros2 = DualDomainROS2.__new__(DualDomainROS2)
            ros2.rclpy = SimpleNamespace(ok=lambda context=None: alive[0])
            ros2.ctx_robot = object()
            ros2.executor_robot = FakeExecutor()
            ros2.ctx_core = None
            ros2.executor_core = None
            ros2._threads = []
            ros2._domain_threads = {}
            ros2._health_lock = threading.Lock()
            ros2._health = {}
            ros2.start_spin()
            self.assertTrue(done.wait(2.0))
            ros2._threads[0].join(timeout=2.0)
            status = ros2.executor_status("robot")
            self.assertEqual(status["recoveries"], 1)
            self.assertEqual(status["state"], "error")  # context now shut down
        finally:
            if prev is None:
                sys.modules.pop("rclpy.exceptions", None)
            else:
                sys.modules["rclpy.exceptions"] = prev


if __name__ == "__main__":
    unittest.main()
