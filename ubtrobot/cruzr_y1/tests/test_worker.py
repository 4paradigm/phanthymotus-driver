"""The loopback RPC contract is testable without importing vendor ROSA."""

from __future__ import annotations

import threading
import unittest
import json
import struct
from io import BytesIO
from unittest.mock import patch
from http.server import ThreadingHTTPServer

from device import WorkerClient, WorkerError


import rpc as worker_module


class FakeBackend:
    async def dispatch(self, method, params):
        if method == "test.echo":
            return params
        if method == 'camera.capture_frame':
            return {'data_bytes':bytes(range(256))*1024,'width':256,'height':1024,
                    'encoding':'mono8','step':256,'source_stamp_ns':12345}
        if method == 'mapping.grid':
            return {'data_bytes':bytes([0,100,255,50]),'width':2,'height':2,'sequence':7}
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

    def test_binary_camera_round_trip_preserves_every_byte_and_metadata(self):
        frame=self.client.call('camera.capture_frame')
        self.assertEqual(bytes(range(256))*1024,frame.pop('data_bytes'))
        self.assertEqual({'width':256,'height':1024,'encoding':'mono8','step':256,
                          'source_stamp_ns':12345},frame)

    def test_binary_occupancy_grid_preserves_unknown_cells(self):
        frame=self.client.call('mapping.grid')
        self.assertEqual(bytes([0,100,255,50]),frame.pop('data_bytes'))
        self.assertEqual({'width':2,'height':2,'sequence':7},frame)

    def test_binary_camera_rejects_truncated_or_oversized_frames(self):
        for raw in (b'\x00',struct.pack('!I',65537)):
            response=BytesIO(raw)
            response.headers={'Content-Type':'application/vnd.cruzr.camera-frame'}
            with patch('device.urlopen',return_value=response):
                with self.assertRaises(WorkerError):self.client.call('camera.capture_frame')
        for length,data in ((5,b'ab'),(16*1024*1024+1,b'')):
            header=json.dumps({'id':1,'result':{'data_length':length}}).encode()
            response=BytesIO(struct.pack('!I',len(header))+header+data)
            response.headers={'Content-Type':'application/vnd.cruzr.camera-frame'}
            with patch('device.urlopen',return_value=response):
                with self.assertRaises(WorkerError):self.client.call('camera.capture_frame')



if __name__ == "__main__":
    unittest.main()
