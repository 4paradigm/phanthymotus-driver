"""The loopback RPC contract is testable without importing vendor ROSA."""

from __future__ import annotations

import importlib.util
from pathlib import Path
import threading
import sys
import unittest
from http.server import ThreadingHTTPServer

from device import WorkerClient, WorkerError


WORKER_PATH = Path(__file__).parent / "deploy" / "worker" / "main.py"
sys.path.insert(0, str(WORKER_PATH.parent))
SPEC = importlib.util.spec_from_file_location("cruzr_y1_worker", WORKER_PATH)
worker_module = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(worker_module)


class FakeBackend:
    async def dispatch(self, method, params):
        if method == "test.echo":
            return params
        raise ValueError("unknown_method")


class WorkerRpcTests(unittest.TestCase):
    def setUp(self):
        self.runner = worker_module.AsyncRunner()
        self.server = ThreadingHTTPServer(
            ("127.0.0.1", 0),
            worker_module.make_handler(FakeBackend(), self.runner),
        )
        self.server.daemon_threads = True
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        self.client = WorkerClient(f"http://127.0.0.1:{self.server.server_port}")

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(timeout=2)
        self.runner.close()

    def test_rpc_round_trip(self):
        self.assertEqual({"value": 7}, self.client.call("test.echo", value=7))

    def test_rpc_reports_worker_errors(self):
        with self.assertRaisesRegex(WorkerError, "unknown_method"):
            self.client.call("test.missing")

    def test_camera_frame_is_json_safe(self):
        class Frame:
            stream_id = "color"
            frame_id = "camera-head-rgbd"
            timestamp = 123
            width = 1
            height = 1
            encoding = "rgb8"
            is_big_endian = False
            step = 3
            data = b"rgb"

        payload = worker_module.RosaBackend._camera_frame(Frame())
        self.assertEqual("color", payload["stream_id"])
        self.assertEqual("cmdi", payload["data_b64"])


if __name__ == "__main__":
    unittest.main()
