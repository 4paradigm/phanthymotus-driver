"""Offline unit tests for TRON2 15 Hz image/depth-zlib depth camera cards."""

from __future__ import annotations

import array
import asyncio
from pathlib import Path
import sys
import time
import unittest
from unittest.mock import patch
import zlib

DRIVER = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(DRIVER.parents[1]))
sys.path.insert(0, str(DRIVER))

import depth_camera
from depth_camera import (
    DEPTH_BYTES,
    DEPTH_CAMERA_SOURCES,
    DEPTH_HEIGHT,
    DEPTH_MSG_FORMAT,
    DEPTH_TOPIC_FORMAT,
    DEPTH_WIDTH,
    DepthCameraStream,
    compress_depth_u16_le,
    resize_depth_nearest_u16,
    scale_camera_matrix,
    validate_depth_zlib,
)
from device import Adapter


def _make_depth_raw(width: int, height: int, value: int) -> bytes:
    arr = array.array('H', [value] * (width * height))
    if sys.byteorder != 'little':
        arr.byteswap()
    return arr.tobytes()


class _FakeBridge:
    def __init__(self) -> None:
        self.connected = True
        self.acquired: dict[str, bool] = {}
        self.listeners: dict[str, object] = {}
        self.meta = {
            'head': {
                'depth_frame_id': 'top_depth_optical_frame',
                'rgb_intrinsics': {'width': 640, 'height': 480, 'K': [600.0, 0, 320, 0, 600.0, 240, 0, 0, 1], 'D': [0.0] * 5, 'distortion_model': 'plumb_bob'},
                'depth_intrinsics': {'width': 640, 'height': 480, 'K': [380.0, 0, 320, 0, 380.0, 240, 0, 0, 1], 'D': [0.0] * 5, 'distortion_model': 'plumb_bob'},
                'depth_to_color': {'rotation': [[1, 0, 0], [0, 1, 0], [0, 0, 1]], 'translation': [0.015, 0.0, 0.0]},
            },
            'left_wrist': {
                'depth_frame_id': 'left_depth_optical_frame',
                'rgb_intrinsics': {'width': 848, 'height': 480, 'K': [424.0, 0, 424.0, 0, 424.0, 240.0, 0, 0, 1], 'D': [0.0] * 5, 'distortion_model': 'plumb_bob'},
                'depth_intrinsics': {'width': 848, 'height': 480, 'K': [424.0, 0, 424.0, 0, 424.0, 240.0, 0, 0, 1], 'D': [0.0] * 5, 'distortion_model': 'plumb_bob'},
                'depth_to_color': {'rotation': [[1, 0, 0], [0, 1, 0], [0, 0, 1]], 'translation': [0.0, 0.0, 0.0]},
            },
        }

    def acquire(self, cid: str, *, need_stream: bool = False) -> None:
        self.acquired[cid] = need_stream

    def release(self, cid: str) -> None:
        self.acquired.pop(cid, None)

    def add_pair_listener(self, lid: str, cb) -> None:
        self.listeners[lid] = cb

    def remove_pair_listener(self, lid: str) -> None:
        self.listeners.pop(lid, None)

    def get_camera_meta(self, cam_name: str):
        return self.meta.get(cam_name)

    def emit(self, cam_name: str, depth_zlib: bytes) -> None:
        ts = time.time_ns()
        for cb in list(self.listeners.values()):
            cb(cam_name, ts, ts, 640, 480, b'', depth_zlib, ts)

    def close(self) -> None:
        pass


class DepthFormatTests(unittest.TestCase):
    def test_validate_depth_zlib_enforces_exact_614400_bytes_and_rejects_bad_frames(self):
        good = zlib.compress(_make_depth_raw(640, 480, 1200), level=1)
        self.assertTrue(validate_depth_zlib(good))
        self.assertEqual(len(zlib.decompress(good)), DEPTH_BYTES)

        # Reject all-0 and all-65535 bad frames.
        all_zero = zlib.compress(_make_depth_raw(640, 480, 0), level=1)
        all_max = zlib.compress(_make_depth_raw(640, 480, 65535), level=1)
        self.assertFalse(validate_depth_zlib(all_zero))
        self.assertFalse(validate_depth_zlib(all_max))

        # Reject wrong dimensions, oversized zip-bomb payload, and corrupt zlib.
        wrong_size = zlib.compress(_make_depth_raw(320, 240, 500), level=1)
        oversized = zlib.compress(b'\x01' * (DEPTH_BYTES + 1024), level=1)
        self.assertFalse(validate_depth_zlib(wrong_size))
        self.assertFalse(validate_depth_zlib(oversized))
        self.assertFalse(validate_depth_zlib(b'not-zlib'))
        self.assertFalse(validate_depth_zlib(b''))

    def test_d405_inter_nearest_resize_and_proportional_k_scaling(self):
        # 848x480 with a sharp edge between 0 (invalid) and 1500 mm:
        # INTER_NEAREST must NEVER create intermediate interpolated values!
        arr = array.array('H', [0] * (848 * 480))
        for y in range(480):
            for x in range(424, 848):
                arr[y * 848 + x] = 1500
        if sys.byteorder != 'little':
            arr.byteswap()
        resized = resize_depth_nearest_u16(arr.tobytes(), 848, 480, DEPTH_WIDTH, DEPTH_HEIGHT)
        self.assertEqual(len(resized), DEPTH_BYTES)
        out = array.array('H')
        out.frombytes(resized)
        if sys.byteorder != 'little':
            out.byteswap()
        self.assertEqual(set(out), {0, 1500})

        # Proportional K scaling for 848x480 -> 640x480.
        k_scaled = scale_camera_matrix([424.0, 0.0, 424.0, 0.0, 424.0, 240.0, 0.0, 0.0, 1.0], 848, 480, 640, 480)
        self.assertAlmostEqual(k_scaled[0], 320.0, places=4)
        self.assertAlmostEqual(k_scaled[2], 320.0, places=4)
        self.assertAlmostEqual(k_scaled[4], 424.0, places=4)
        self.assertAlmostEqual(k_scaled[5], 240.0, places=4)

        # compress_depth_u16_le rejects all-invalid buffers.
        with self.assertRaises(ValueError):
            compress_depth_u16_le(_make_depth_raw(640, 480, 0))


class DepthStreamLifecycleTests(unittest.IsolatedAsyncioTestCase):
    async def test_depth_stream_publishes_valid_skips_bad_and_declares_motus_camera_v1(self):
        bridge = _FakeBridge()
        published = []
        stream = DepthCameraStream(
            'camera_left_depth', '/limx_tron2/camera_left_depth', 'left_wrist',
            'left_depth_optical_frame', lambda t, d: published.append((t, d)), bridge,
        )
        good_z = zlib.compress(_make_depth_raw(640, 480, 850), level=1)
        bad_z = zlib.compress(_make_depth_raw(640, 480, 0), level=1)

        with patch.multiple(depth_camera, START_TIMEOUT=0.5, FRAME_TIMEOUT=1.0):
            start_task = asyncio.create_task(stream.call('start'))
            await asyncio.sleep(0.02)
            # Bad frame is skipped and does NOT satisfy first_frame.
            bridge.emit('left_wrist', bad_z)
            await asyncio.sleep(0.02)
            self.assertEqual(len(published), 0)
            self.assertEqual(stream.bad_frames_skipped, 1)

            # Good frame satisfies start and publishes exact zlib bytes.
            bridge.emit('left_wrist', good_z)
            info = await start_task

        self.assertTrue(info['available'])
        self.assertEqual(info['publish_fps_limit'], 15)
        self.assertEqual(info['topic_out'], [{'topic': '/limx_tron2/camera_left_depth', 'format': DEPTH_TOPIC_FORMAT}])
        self.assertEqual(len(published), 1)
        self.assertEqual(published[0], ('/limx_tron2/camera_left_depth', good_z))

        from common import camera_info as common_camera_info
        self.assertIsInstance(info['camera_info'], list)
        self.assertEqual(len(info['camera_info']), 1)
        # B4 regression: Depth camera_info passes real common.camera_info.for_topic / parse().
        parsed = common_camera_info.for_topic(info['camera_info'], '/limx_tron2/camera_left_depth')
        self.assertIsNotNone(parsed)
        self.assertEqual(parsed.source, 'vendor-spec')
        self.assertEqual(parsed.distortion_model, 'pinhole')
        self.assertAlmostEqual(parsed.K[0], 320.0, places=3)
        ci = info['camera_info'][0]
        self.assertEqual(ci['schema'], 'motus.camera/1')
        self.assertEqual(ci['topic'], '/limx_tron2/camera_left_depth')
        self.assertEqual(ci['format'], 'image/depth-zlib')
        self.assertFalse(ci['depth_aligned_to_rgb'])
        self.assertEqual(ci['depth_scale_m'], 0.001)
        self.assertEqual(ci['depth_unit'], 'mm')
        self.assertEqual(ci['invalid_depth_values'], [0, 65535])
        self.assertIsNotNone(ci['rgb_intrinsics'])
        self.assertIsNotNone(ci['depth_intrinsics'])
        self.assertIsNotNone(ci['extrinsics']['depth_to_color'])
        # Left wrist 848x480 K automatically scaled to 640x480!
        self.assertAlmostEqual(ci['K'][0], 320.0, places=3)

        stopped = await stream.call('stop')
        self.assertFalse(stopped['active'])
        self.assertEqual(bridge.acquired, {})

    def test_adapter_exposes_three_depth_tools_with_image_depth_zlib(self):
        settings = {
            'enabled_cards': list(DEPTH_CAMERA_SOURCES),
            'url': 'ws://127.0.0.1:5000',
            'serial': '',
            'poll_interval_seconds': 0.5,
            'response_timeout_seconds': 5,
            'stale_after_seconds': 5,
            'bridge': {'host': '127.0.0.1', 'port': 19400, 'enabled': False},
        }
        adapter = Adapter(lambda *a: None, settings)
        tools = {t['name']: t for t in adapter.tools()}
        self.assertEqual(set(tools), set(DEPTH_CAMERA_SOURCES))
        for name, (topic, _, _) in DEPTH_CAMERA_SOURCES.items():
            self.assertEqual(tools[name]['type'], 'sensor')
            self.assertEqual(tools[name]['topic_out'], [{'topic': topic, 'format': 'image/depth-zlib'}])
            self.assertNotIn('depth-z16', str(tools[name]))


if __name__ == '__main__':
    unittest.main()
