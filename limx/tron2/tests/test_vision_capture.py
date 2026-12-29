"""Offline tests for TRON2 vision_capture (multi-view fresh capture + ROI crop)."""
import asyncio
import base64
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

import aiohttp
from aiohttp import web
from PIL import Image

DRIVER = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(DRIVER.parents[1]))
sys.path.insert(0, str(DRIVER))

import camera
import device
import main as tron2_main
import vision_capture
from vision_capture import (
    CAMERA_ORDER,
    crop_jpeg,
    normalize_bbox,
    resolve_requested_cameras,
    tool as vc_tool,
    validate_arguments,
)


def _make_jpeg(width=160, height=120, color=(200, 40, 20)):
    img = Image.new('RGB', (width, height), color=color)
    # Paint distinct quadrant colors so crop pixels can be verified accurately.
    for x in range(width // 2, width):
        for y in range(height // 2, height):
            img.putpixel((x, y), (20, 40, 220))
    buf = io.BytesIO()
    img.save(buf, format='JPEG', quality=95)
    return buf.getvalue()


def _part(jpeg_bytes):
    return (
        b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '
        + str(len(jpeg_bytes)).encode()
        + b'\r\n\r\n'
        + jpeg_bytes
        + b'\r\n'
    )


class VisionCaptureUnitTests(unittest.TestCase):
    def test_schema_and_settings_validation(self):
        schema = vc_tool(device.metadata_properties())
        self.assertEqual(schema['name'], 'vision_capture')
        self.assertEqual(schema['type'], 'actuator')
        self.assertFalse(schema['multiInstance'])
        inp = schema['inputSchema']
        self.assertEqual(inp.get('x-resource'), ['camera'])
        self.assertEqual(set(inp['x-action-params']), {'capture_photo', 'list_cameras', 'info'})
        for act in ('capture_photo', 'list_cameras', 'info'):
            self.assertTrue(inp['x-action-params'][act]['readOnly'])

        with tempfile.TemporaryDirectory() as tmp:
            cfg = Path(tmp) / 'config.yaml'
            cfg.write_text(
                'mcp_port: 15791\n'
                'robot:\n  url: ws://10.192.1.2:5000\n  serial: ""\n'
                'plugins:\n  vision_capture: {enabled: true}\n'
            )
            with patch.dict('os.environ', {'CONFIG_PATH': str(cfg)}):
                loaded = tron2_main.load_settings()
            self.assertEqual(loaded['enabled_cards'], ['vision_capture'])

    def test_argument_and_bbox_validation(self):
        self.assertEqual(resolve_requested_cameras({}), list(CAMERA_ORDER))
        self.assertEqual(resolve_requested_cameras({'camera': 'head'}), ['head'])
        self.assertEqual(resolve_requested_cameras({'camera': 'camera_right'}), ['right_wrist'])
        self.assertEqual(
            resolve_requested_cameras({'cameras': ['head', 'right_wrist', 'head']}),
            ['head', 'right_wrist'],
        )
        self.assertEqual(normalize_bbox([0.1, 0.2, 0.5, 0.8]), [0.1, 0.2, 0.5, 0.8])
        self.assertEqual(
            validate_arguments({'action': 'capture_photo', 'camera': 'head', 'bbox': [0.5, 0.5, 1.0, 1.0]})['status'],
            'validated',
        )

        bad_cases = [
            {'action': 'unknown'},
            {'action': 'info', 'camera': 'head'},
            {'action': 'list_cameras', 'camera': 'head'},
            {'action': 'capture_photo', 'camera': 'head', 'cameras': ['head']},
            {'action': 'capture_photo', 'camera': 'rear'},
            {'action': 'capture_photo', 'cameras': []},
            {'action': 'capture_photo', 'camera': 'all', 'bbox': [0.1, 0.1, 0.5, 0.5]},
            {'action': 'capture_photo', 'cameras': ['head', 'right_wrist'], 'bbox': [0.1, 0.1, 0.5, 0.5]},
            {'action': 'capture_photo', 'camera': 'head', 'bbox': [0.5, 0.1, 0.4, 0.5]},
            {'action': 'capture_photo', 'camera': 'head', 'bbox': [0.1, 0.1, 0.11, 0.5]},
            {'action': 'capture_photo', 'camera': 'head', 'bbox': [-0.1, 0.0, 0.5, 0.5]},
            {'action': 'capture_photo', 'camera': 'head', 'bbox': [0.0, 0.0, 1.1, 0.5]},
        ]
        for args in bad_cases:
            with self.subTest(args=args), self.assertRaises(ValueError):
                validate_arguments(args)

    def test_crop_jpeg_extracts_exact_pixels(self):
        raw = _make_jpeg(160, 120)
        cropped, size, pixels = crop_jpeg(raw, [0.5, 0.5, 1.0, 1.0])
        self.assertEqual(size, (80, 60))
        self.assertEqual(pixels, [80, 60, 160, 120])
        with Image.open(io.BytesIO(cropped)) as im:
            self.assertEqual(im.size, (80, 60))
            r, g, b = im.getpixel((40, 30))
            # Bottom-right quadrant was painted blue (20, 40, 220).
            self.assertGreater(b, 180)
            self.assertLess(r, 60)


class VisionCaptureAsyncTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.frame_versions = {'top': 0, 'left': 0, 'right': 0}
        self.stream_hits = {'top': 0, 'left': 0, 'right': 0}
        self.jpegs = {
            'top': [_make_jpeg(160, 120, (200, 30, 30)), _make_jpeg(160, 120, (30, 200, 30))],
            'left': [_make_jpeg(128, 96, (180, 180, 20)), _make_jpeg(128, 96, (20, 180, 180))],
            'right': [_make_jpeg(128, 96, (180, 20, 180)), _make_jpeg(128, 96, (100, 100, 220))],
        }
        self.session = aiohttp.ClientSession(trust_env=False)
        app = web.Application()
        app.router.add_get('/stream', self._handle_stream)
        self.runner = web.AppRunner(app)
        await self.runner.setup()
        site = web.TCPSite(self.runner, '127.0.0.1', 0)
        await site.start()
        port = site._server.sockets[0].getsockname()[1]
        self.base_url = f'http://127.0.0.1:{port}/stream'

        settings = {
            'serial': 'DACH_TRON2A_TEST',
            'url': 'ws://10.192.1.2:5000',
            'poll_interval_seconds': 0.5,
            'response_timeout_seconds': 5,
            'stale_after_seconds': 5,
            'enabled_cards': ['joints', 'camera', 'camera_left', 'camera_right', 'vision_capture'],
            'loco_servo_arm': {},
            'camera_urls': {
                'camera': self.base_url + '?source=top',
                'camera_left': self.base_url + '?source=left',
                'camera_right': self.base_url + '?source=right',
            },
            'camera_url': self.base_url + '?source=top',
        }
        self.adapter = device.Adapter(lambda topic, data: None, settings, session=self.session)
        self.timing = patch.multiple(camera, FRAME_TIMEOUT=1.0, START_TIMEOUT=1.5)
        self.timing.start()

    async def asyncTearDown(self):
        for stream in self.adapter.cameras.values():
            await stream.close()
        await self.session.close()
        await self.runner.cleanup()
        self.timing.stop()

    async def _handle_stream(self, request):
        src = request.query.get('source', 'top')
        self.stream_hits[src] += 1
        response = web.StreamResponse(headers={
            'Content-Type': 'multipart/x-mixed-replace; boundary=frame',
        })
        await response.prepare(request)
        try:
            for _ in range(200):
                idx = min(self.frame_versions[src], len(self.jpegs[src]) - 1)
                await response.write(_part(self.jpegs[src][idx]))
                await asyncio.sleep(0.015)
        except (ConnectionError, RuntimeError):
            pass
        return response

    async def test_on_demand_multiview_capture_when_streams_idle(self):
        # Streams are NOT started; vision_capture fetches fresh frames on-demand and closes cleanly.
        app = web.Application()
        app.router.add_post('/mcp', self.adapter.rpc)
        runner = web.AppRunner(app)
        await runner.setup()
        site = web.TCPSite(runner, '127.0.0.1', 0)
        await site.start()
        port = site._server.sockets[0].getsockname()[1]
        try:
            async with self.session.post(f'http://127.0.0.1:{port}/mcp', json={
                'jsonrpc': '2.0', 'id': 1, 'method': 'tools/call',
                'params': {'name': 'vision_capture', 'arguments': {'action': 'capture_photo', 'camera': 'all'}},
            }) as resp:
                body = await resp.json()
            self.assertFalse(body['result']['isError'])
            content = body['result']['content']
            # 1 text metadata block + 3 inline JPEG image blocks.
            self.assertEqual(len(content), 4)
            self.assertEqual(content[0]['type'], 'text')
            meta = json.loads(content[0]['text'])
            self.assertTrue(meta['ok'])
            self.assertFalse(meta['motion_sent'])
            self.assertNotIn('_mcp_images', meta)
            self.assertEqual([item['camera'] for item in meta['images']], ['head', 'left_wrist', 'right_wrist'])
            for i, img_item in enumerate(content[1:]):
                self.assertEqual(img_item['type'], 'image')
                self.assertEqual(img_item['mimeType'], 'image/jpeg')
                raw = base64.b64decode(img_item['data'])
                self.assertTrue(raw.startswith(b'\xff\xd8') and raw.endswith(b'\xff\xd9'))
                self.assertEqual(len(raw), meta['images'][i]['bytes'])
        finally:
            await runner.cleanup()

    async def test_active_stream_reuse_returns_strictly_post_request_frame(self):
        # Start the head camera stream first.
        await self.adapter.execute_tool('camera', {'action': 'start'})
        self.assertEqual(self.stream_hits['top'], 1)
        # Switch the frame served by the camera; capture_photo must wait for the new frame,
        # NOT reuse a stale pre-switch frame, and must NOT open a second HTTP connection.
        self.frame_versions['top'] = 1
        await asyncio.sleep(0.05)  # allow new frame to be produced
        res = await self.adapter.execute_tool('vision_capture', {
            'action': 'capture_photo', 'camera': 'head',
        })
        self.assertEqual(self.stream_hits['top'], 1)  # reused existing relay!
        raw = base64.b64decode(res['_mcp_images'][0]['data'])
        self.assertEqual(raw, self.jpegs['top'][1])

    async def test_stopping_active_stream_mid_capture_fails_without_opening_new_get(self):
        # Start head camera stream and hold further frames so capture_fresh waits on the active relay.
        hold_gate = asyncio.Event()
        orig_handle = self._handle_stream

        async def _gated_handle(request):
            src = request.query.get('source', 'top')
            if src != 'top':
                return await orig_handle(request)
            self.stream_hits['top'] += 1
            response = web.StreamResponse(headers={
                'Content-Type': 'multipart/x-mixed-replace; boundary=frame',
            })
            await response.prepare(request)
            try:
                # Send initial frame so start() succeeds, then pause until closed.
                await response.write(_part(self.jpegs['top'][0]))
                await hold_gate.wait()
            except (ConnectionError, RuntimeError):
                pass
            return response

        self._handle_stream = _gated_handle
        # Recreate server route pointing at gated handler
        app = web.Application()
        app.router.add_get('/stream', _gated_handle)
        runner = web.AppRunner(app)
        await runner.setup()
        site = web.TCPSite(runner, '127.0.0.1', 0)
        await site.start()
        port = site._server.sockets[0].getsockname()[1]
        self.adapter.cameras['camera'].url = f'http://127.0.0.1:{port}/stream?source=top'
        try:
            await self.adapter.execute_tool('camera', {'action': 'start'})
            self.assertEqual(self.stream_hits['top'], 1)
            cap_task = asyncio.create_task(
                self.adapter.cameras['camera'].capture_fresh(timeout=2.0)
            )
            await asyncio.sleep(0.05)
            await self.adapter.cameras['camera'].close()
            with self.assertRaises(ValueError):
                await cap_task
            # Must NOT fall through and open an on-demand GET after being stopped.
            self.assertEqual(self.stream_hits['top'], 1)
        finally:
            hold_gate.set()
            await runner.cleanup()

    async def test_single_camera_bbox_crop_via_mcp(self):
        app = web.Application()
        app.router.add_post('/mcp', self.adapter.rpc)
        runner = web.AppRunner(app)
        await runner.setup()
        site = web.TCPSite(runner, '127.0.0.1', 0)
        await site.start()
        port = site._server.sockets[0].getsockname()[1]
        try:
            async with self.session.post(f'http://127.0.0.1:{port}/mcp', json={
                'jsonrpc': '2.0', 'id': 2, 'method': 'tools/call',
                'params': {
                    'name': 'vision_capture',
                    'arguments': {'action': 'capture_photo', 'camera': 'head', 'bbox': [0.5, 0.5, 1.0, 1.0]},
                },
            }) as resp:
                body = await resp.json()
            self.assertFalse(body['result']['isError'])
            content = body['result']['content']
            self.assertEqual(len(content), 2)
            meta = json.loads(content[0]['text'])
            self.assertEqual(meta['images'][0]['original_width'], 160)
            self.assertEqual(meta['images'][0]['width'], 80)
            self.assertEqual(meta['images'][0]['height'], 60)
            self.assertEqual(meta['images'][0]['crop_pixels'], [80, 60, 160, 120])
            raw = base64.b64decode(content[1]['data'])
            with Image.open(io.BytesIO(raw)) as im:
                self.assertEqual(im.size, (80, 60))
        finally:
            await runner.cleanup()

    async def test_lifecycle_list_cameras_and_info(self):
        start_res = await self.adapter.execute_tool('vision_capture', {'action': 'start'})
        self.assertEqual(start_res['state'], 'ready')
        self.assertFalse(start_res['motion_sent'])
        listed = await self.adapter.execute_tool('vision_capture', {'action': 'list_cameras'})
        self.assertEqual([c['camera'] for c in listed['cameras']], ['head', 'left_wrist', 'right_wrist'])
        info = await self.adapter.execute_tool('vision_capture', {'action': 'info'})
        self.assertEqual(info['state'], 'ready')
        stop_res = await self.adapter.execute_tool('vision_capture', {'action': 'stop'})
        self.assertEqual(stop_res['state'], 'idle')


if __name__ == '__main__':
    unittest.main()
