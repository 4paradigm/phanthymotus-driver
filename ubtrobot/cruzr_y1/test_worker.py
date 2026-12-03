"""The loopback RPC contract is testable without importing vendor ROSA."""

from __future__ import annotations

import threading
import unittest
from http.server import ThreadingHTTPServer

from device import WorkerClient, WorkerError


import rpc as worker_module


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



if __name__ == "__main__":
    unittest.main()
