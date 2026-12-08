"""Dedicated IPC preserves packets while actual child stdout/stderr log safely."""
from collections import deque
import io
import json
from pathlib import Path
import socket
import subprocess
import sys
import threading
import types
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from agibot.A3.teleop_bridge import PreviewBridge
from agibot.A3.teleop_worker import python_command


class LoggingTests(unittest.TestCase):
    def test_real_bridge_entry_is_logsafe_and_large_json_survives(self):
        fixture = Path(__file__).with_name("teleop_bridge_log_fixture.py")
        for role in ("core", "robot"):
            parent, child = socket.socketpair()
            process = subprocess.Popen(python_command()+[str(fixture), role, str(child.fileno())],
                pass_fds=(child.fileno(),), stdin=subprocess.DEVNULL,
                stdout=subprocess.PIPE, stderr=subprocess.PIPE)
            child.close()
            parent.settimeout(5)
            try:
                with parent.makefile("rb") as stream:
                    packets = [json.loads(line) for line in stream]
                stdout, stderr = process.communicate(timeout=5)
                self.assertEqual(process.returncode, 0, stderr.decode())
                self.assertIn(b"ROS diagnostic", stdout)
                self.assertIn(b"native stdout diagnostic", stdout)
                self.assertIn(b"stderr diagnostic", stderr)
                for output in (stdout, stderr):
                    self.assertNotIn(b"\x1b", output)
                    self.assertNotIn(b"\x00", output)
                self.assertEqual(packets[-1]["kind"], "ready")
                if role == "core":
                    self.assertEqual(len(packets), 2)
                    self.assertEqual(len(json.loads(packets[0]["data"])["payload"]), 20000)
                else:
                    self.assertEqual(len(packets), 1)
            finally:
                parent.close()
                if process.poll() is None:
                    process.kill()
                process.wait(timeout=2)

    def test_invalid_protocol_record_fails_closed_without_automatic_restart(self):
        bridge = object.__new__(PreviewBridge)
        bridge.lock = threading.Lock()
        bridge.events = deque(maxlen=128)
        bridge.closed = threading.Event()
        bridge.ready = set()
        bridge.fault = None
        bridge.children = []
        stream = io.StringIO('unexpected protocol diagnostic\n{"kind":"ready"}\n')
        bridge._read(types.SimpleNamespace(), "core", stream)
        self.assertIsNotNone(bridge.fault)
        self.assertEqual(bridge.ready, set())
        self.assertEqual(len(bridge.events), 0)
        with self.assertRaises(ValueError):
            bridge.drain()


if __name__ == "__main__":
    unittest.main()
