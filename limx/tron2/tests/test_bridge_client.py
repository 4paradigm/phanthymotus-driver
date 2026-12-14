"""Offline unit tests for Tron4BridgeClient (RUA1 wire protocol & ref-counted lifecycle)."""

from __future__ import annotations

import json
from pathlib import Path
import socket
import sys
import threading
import time
import unittest
from unittest.mock import patch
import zlib

DRIVER = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(DRIVER.parents[1]))
sys.path.insert(0, str(DRIVER))

from bridge_client import (
    CAMERA_PAIR_HEADER,
    MSG_CAMERA_PAIR,
    MSG_META,
    MSG_TELEMETRY,
    PACKET_HEADER,
    WIRE_MAGIC,
    Tron4BridgeClient,
    resolve_bridge_config,
)


def _pack(msg_type: int, payload: bytes, *, cam_id: int = 0) -> bytes:
    return PACKET_HEADER.pack(WIRE_MAGIC, msg_type, cam_id, 0, 0, len(payload), time.time_ns()) + payload


class _FakeBridgeServer:
    def __init__(self) -> None:
        self._srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._srv.bind(('127.0.0.1', 0))
        self._srv.listen(4)
        self._srv.settimeout(0.2)
        self.port = self._srv.getsockname()[1]
        self._stop = threading.Event()
        self.modes_received: list[str] = []
        self.connections = 0
        self.client_closed = threading.Event()
        self._conns: list[socket.socket] = []
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                conn, _ = self._srv.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            self.connections += 1
            conn.settimeout(0.2)
            self._conns.append(conn)
            threading.Thread(target=self._serve_client, args=(conn,), daemon=True).start()

    def _serve_client(self, conn: socket.socket) -> None:
        try:
            meta = {
                'bridge_version': 2,
                'cameras': {
                    'head': {
                        'rgb_intrinsics': {'width': 640, 'height': 480, 'K': [600.0, 0, 320, 0, 600.0, 240, 0, 0, 1], 'D': [0.0] * 5, 'distortion_model': 'plumb_bob'},
                        'depth_intrinsics': {'width': 640, 'height': 480, 'K': [380.0, 0, 320, 0, 380.0, 240, 0, 0, 1], 'D': [0.0] * 5, 'distortion_model': 'plumb_bob'},
                        'depth_to_color': {'rotation': [[1, 0, 0], [0, 1, 0], [0, 0, 1]], 'translation': [0.01, 0.0, 0.0]},
                    },
                },
            }
            conn.sendall(_pack(MSG_META, json.dumps(meta).encode('utf-8')))
            tel = {'joint_states': {'name': [], 'position': [0.0] * 16, 'recv_ns': time.time_ns()}}
            conn.sendall(_pack(MSG_TELEMETRY, json.dumps(tel).encode('utf-8')))

            buf = bytearray()
            while not self._stop.is_set():
                try:
                    chunk = conn.recv(1024)
                except socket.timeout:
                    continue
                except OSError:
                    break
                if not chunk:
                    break
                buf.extend(chunk)
                while b'\n' in buf:
                    line, _, rest = buf.partition(b'\n')
                    buf = bytearray(rest)
                    cmd = json.loads(line.decode('utf-8'))
                    if cmd.get('cmd') == 'mode':
                        self.modes_received.append(cmd['mode'])
                        if cmd['mode'] == 'stream':
                            jpeg = b'\xff\xd8\xff\xc0\x00\x0b\x08\x01\xe0\x02\x80\x01\x01\x11\x00\xff\xda\x00\x08\x01\x01\x00\x00\x3f\x00\x01\x02\xff\xd9'
                            depth_raw = (b'\xe8\x03') * (640 * 480)  # 1000 mm
                            depth_z = zlib.compress(depth_raw, level=1)
                            ts = time.time_ns()
                            body = CAMERA_PAIR_HEADER.pack(ts, ts + 5_000_000, 640, 480, len(jpeg), len(depth_z)) + jpeg + depth_z
                            conn.sendall(_pack(MSG_CAMERA_PAIR, body, cam_id=0))
        except OSError:
            pass
        finally:
            self.client_closed.set()
            try:
                conn.close()
            except OSError:
                pass

    def close(self) -> None:
        self._stop.set()
        for c in self._conns:
            try:
                c.close()
            except OSError:
                pass
        try:
            self._srv.close()
        except OSError:
            pass
        self._thread.join(timeout=2.0)


class BridgeClientTests(unittest.TestCase):
    def test_resolve_bridge_config_defaults_and_env_override(self):
        with patch.dict('os.environ', {}, clear=False):
            host, port, enabled = resolve_bridge_config({'host': '10.192.1.4', 'port': 19400, 'enabled': True})
            self.assertEqual((host, port, enabled), ('10.192.1.4', 19400, True))
        with patch.dict('os.environ', {'TRON2_BRIDGE_HOST': '127.0.0.1', 'TRON2_BRIDGE_PORT': '19501'}):
            host, port, enabled = resolve_bridge_config({'host': '10.192.1.4', 'port': 19400})
            self.assertEqual((host, port, enabled), ('127.0.0.1', 19501, True))
        with self.assertRaises(ValueError):
            resolve_bridge_config({'port': 99999})

    def test_ref_counted_lifecycle_and_rua1_packet_decoding(self):
        srv = _FakeBridgeServer()
        client = Tron4BridgeClient('127.0.0.1', srv.port, reconnect_delay_s=0.1, connect_timeout_s=1.0)
        received_pairs = []
        client.add_pair_listener('test', lambda *args: received_pairs.append(args))
        try:
            self.assertEqual(client.ref_count, 0)
            self.assertFalse(client.connected)

            # First consumer (telemetry only) starts connection in telemetry mode.
            client.acquire('action_states', need_stream=False)
            deadline = time.monotonic() + 2.0
            while time.monotonic() < deadline and (not client.connected or client.get_metadata() is None or client.get_latest_telemetry() is None):
                time.sleep(0.02)
            self.assertTrue(client.connected)
            self.assertIsNotNone(client.get_metadata())
            self.assertIsNotNone(client.get_latest_telemetry())
            self.assertIn('telemetry', srv.modes_received)

            # Second consumer requesting stream switches mode -> stream and delivers MSG_CAMERA_PAIR.
            client.acquire('depth:head', need_stream=True)
            deadline = time.monotonic() + 2.0
            while time.monotonic() < deadline and not received_pairs:
                time.sleep(0.02)
            self.assertTrue(received_pairs)
            self.assertEqual(received_pairs[0][0], 'head')
            self.assertIn('stream', srv.modes_received)
            self.assertIsNotNone(client.get_latest_rgb('head'))
            self.assertIsNotNone(client.get_latest_depth_zlib('head'))

            # Releasing stream consumer keeps TCP open in telemetry mode for remaining consumer.
            client.release('depth:head')
            self.assertEqual(client.ref_count, 1)
            self.assertTrue(client.connected)

            # Releasing last consumer stops thread and closes socket cleanly.
            client.release('action_states')
            self.assertEqual(client.ref_count, 0)
            self.assertFalse(client.connected)
            self.assertTrue(srv.client_closed.wait(timeout=2.0))
        finally:
            client.close()
            srv.close()

    def test_graceful_degradation_when_bridge_offline(self):
        # Bind and immediately close to get a guaranteed unused local port.
        s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        s.bind(('127.0.0.1', 0))
        unused_port = s.getsockname()[1]
        s.close()

        client = Tron4BridgeClient('127.0.0.1', unused_port, reconnect_delay_s=0.1, connect_timeout_s=0.2)
        try:
            client.acquire('test', need_stream=False)
            time.sleep(0.25)
            self.assertFalse(client.connected)
            self.assertIsNone(client.get_latest_telemetry())
            self.assertIsNone(client.get_metadata())
            st = client.status()
            self.assertFalse(st['connected'])
            self.assertEqual(st['ref_count'], 1)
        finally:
            client.release('test')
            client.close()

    def test_half_open_tcp_triggers_read_idle_reconnect(self):
        """I4 regression: silent half-open TCP socket triggers read_idle_timeout_s reconnect."""
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind(('127.0.0.1', 0))
        srv.listen(4)
        srv.settimeout(0.2)
        port = srv.getsockname()[1]
        accepted = []
        stop = threading.Event()

        def _accept():
            while not stop.is_set():
                try:
                    c, _ = srv.accept()
                    accepted.append(c)
                except socket.timeout:
                    continue
                except OSError:
                    break

        t = threading.Thread(target=_accept, daemon=True)
        t.start()
        client = Tron4BridgeClient(
            '127.0.0.1', port, reconnect_delay_s=0.05, connect_timeout_s=0.5, read_idle_timeout_s=0.2,
        )
        try:
            client.acquire('test', need_stream=False)
            deadline = time.monotonic() + 2.0
            while time.monotonic() < deadline and len(accepted) < 2:
                time.sleep(0.02)
            self.assertGreaterEqual(len(accepted), 2, 'Expected half-open TCP socket to reconnect')
        finally:
            client.close()
            stop.set()
            for c in accepted:
                try:
                    c.close()
                except OSError:
                    pass
            srv.close()
            t.join(timeout=1.0)

    def test_bridge_select_camera_pair_strict_tolerance_and_no_reuse(self):
        """B5 regression: reject stale, out-of-tolerance (>22ms), and already-used RGB frames."""
        from tools.tron4_readonly_bridge import select_camera_pair

        now_ns = 1_700_000_000_000_000_000
        # Tuple layout: (seq, capture_stamp_ns, recv_ns, width, height, payload)
        d_fresh = (10, now_ns - 5_000_000, now_ns - 2_000_000, 640, 480, b'd')
        r_good = (20, now_ns - 15_000_000, now_ns - 2_000_000, 640, 480, b'r')  # 10ms skew <= 22ms
        r_far = (21, now_ns - 80_000_000, now_ns - 2_000_000, 640, 480, b'r_far')  # 75ms skew > 22ms
        r_stale = (22, now_ns - 10_000_000, now_ns - 2_000_000_000, 640, 480, b'r_stale')  # recv_ns 2s old

        # 1. Fresh pair within 22ms succeeds and preserves exact capture timestamps.
        pair = select_camera_pair([d_fresh], [r_good], last_sent_depth_seq=9, last_sent_rgb_seq=19, now_ns=now_ns)
        self.assertIsNotNone(pair)
        self.assertEqual(pair[0][1], d_fresh[1])
        self.assertEqual(pair[1][1], r_good[1])

        # 2. Already-used RGB seq is NOT reused even when depth advances.
        d_next = (11, now_ns - 4_000_000, now_ns - 1_000_000, 640, 480, b'd2')
        self.assertIsNone(
            select_camera_pair([d_next], [r_good], last_sent_depth_seq=10, last_sent_rgb_seq=20, now_ns=now_ns)
        )

        # 3. Out-of-tolerance (>22ms) RGB is rejected (never force-paired).
        self.assertIsNone(
            select_camera_pair([d_fresh], [r_far], last_sent_depth_seq=9, last_sent_rgb_seq=19, now_ns=now_ns)
        )

        # 4. Stale RGB (recv_ns > 1s old) is rejected.
        self.assertIsNone(
            select_camera_pair([d_fresh], [r_stale], last_sent_depth_seq=9, last_sent_rgb_seq=19, now_ns=now_ns)
        )

        # 5. B5 regression: 61s-old wall-clock capture timestamp MUST be rejected (never treated as fresh).
        d_old_cap = (12, now_ns - 61_000_000_000, now_ns - 2_000_000, 640, 480, b'd_old')
        r_old_cap = (23, now_ns - 61_000_000_000, now_ns - 2_000_000, 640, 480, b'r_old')
        self.assertIsNone(
            select_camera_pair([d_old_cap], [r_old_cap], last_sent_depth_seq=11, last_sent_rgb_seq=22, now_ns=now_ns)
        )

        # 6. B5 polish: 500ms future wall-clock capture timestamp MUST be rejected (>50ms future tolerance).
        d_future_cap = (13, now_ns + 500_000_000, now_ns - 2_000_000, 640, 480, b'd_fut')
        r_future_cap = (24, now_ns + 500_000_000, now_ns - 2_000_000, 640, 480, b'r_fut')
        self.assertIsNone(
            select_camera_pair([d_future_cap], [r_future_cap], last_sent_depth_seq=12, last_sent_rgb_seq=23, now_ns=now_ns)
        )

    def test_concurrent_status_and_release_no_deadlock(self):
        """I5 regression: concurrent status() + acquire/release/disconnect never deadlocks on lock order."""
        srv = _FakeBridgeServer()
        client = Tron4BridgeClient('127.0.0.1', srv.port, reconnect_delay_s=0.02, connect_timeout_s=0.5)
        stop = threading.Event()
        errors = []

        def _poll_status():
            try:
                while not stop.is_set():
                    client.status()
            except Exception as exc:
                errors.append(exc)

        poller = threading.Thread(target=_poll_status, daemon=True)
        poller.start()
        try:
            for i in range(15):
                client.acquire(f'c{i}', need_stream=(i % 2 == 0))
                time.sleep(0.01)
                client.release(f'c{i}')
        finally:
            stop.set()
            poller.join(timeout=2.0)
            client.close()
            srv.close()
        self.assertFalse(poller.is_alive(), 'status() poller deadlocked')
        self.assertEqual(errors, [])


if __name__ == '__main__':
    unittest.main()
