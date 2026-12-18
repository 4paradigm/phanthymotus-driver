"""Offline TRON2 photo capture over loopback MJPEG and MCP; no robot or DDS."""
import asyncio
import base64
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import AsyncMock, Mock, patch

import aiohttp
from aiohttp import web
from aiohttp.test_utils import TestServer as LocalServer
from PIL import Image

DRIVER = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(DRIVER.parents[1]))
sys.path.insert(0, str(DRIVER))

from device import Adapter
from main import load_settings
from vision_capture import CAMERA_ORDER, resolve_requested_cameras, validate_arguments

CARD = 'vision_capture'
PHOTO = {'action': 'capture_photo', 'camera': 'head'}


def jpeg(color='red'):
    img = Image.new('RGB', (160, 120), color)
    img.paste('blue', (80, 60, 160, 120))
    out = io.BytesIO()
    img.save(out, format='JPEG', quality=95)
    return out.getvalue()


HEAD, LEFT, RIGHT = (jpeg(c) for c in ('red', 'green', 'yellow'))
FRAMES = {'camera': HEAD, 'camera_left': LEFT, 'camera_right': RIGHT}


def part(jpeg_bytes):
    return (
        b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '
        + str(len(jpeg_bytes)).encode()
        + b'\r\n\r\n'
        + jpeg_bytes
        + b'\r\n'
    )


class CaptureArguments(unittest.TestCase):
    def test_capture_only_settings_and_schema(self):
        with tempfile.TemporaryDirectory() as tmp:
            cfg = Path(tmp) / 'config.yaml'
            cfg.write_text('mcp_port: 15791\nplugins:\n  vision_capture: {enabled: true}\n')
            with patch.dict('os.environ', CONFIG_PATH=str(cfg), TRON2_ROBOT_URL='ws://127.0.0.1:5000'):
                settings = load_settings()
        self.assertEqual(settings['enabled_cards'], [CARD])
        adapter = Adapter(Mock(), settings)
        tool, = adapter.tools()
        self.assertEqual((tool['name'], tool['type'], tool['multiInstance']), (CARD, 'actuator', False))
        schema = tool['inputSchema']
        self.assertEqual(schema['x-resource'], ['camera'])
        self.assertNotIn('x-completion', schema)
        self.assertEqual(set(schema['x-action-params']), {'capture_photo', 'list_cameras', 'info'})
        self.assertTrue(all(a['readOnly'] for a in schema['x-action-params'].values()))
        self.assertTrue(adapter.health_data()['read_only'])

    def test_selection_and_invalid_arguments(self):
        self.assertEqual(resolve_requested_cameras({}), list(CAMERA_ORDER))
        self.assertEqual(resolve_requested_cameras({'cameras': ['right_wrist', 'head', 'right_wrist']}),
                         ['right_wrist', 'head'])
        for box in (None, '0,0,1,1', [0, 0, 1], [0, 0, 1, True], [0, 0, 1, float('nan')],
                    [-.1, 0, 1, 1], [0, 0, 1.1, 1], [.5, .2, .4, .8], [0, 0, .01, 1], [0, .9, 1, .91]):
            with self.subTest(bbox=box), self.assertRaises(ValueError):
                validate_arguments(dict(PHOTO, bbox=box))
        for args in (dict(action='other'), dict(action='info', camera='head'),
                     dict(action='list_cameras', bbox=[0, 0, 1, 1]), dict(PHOTO, cameras=['head']),
                     dict(PHOTO, camera='rear'), dict(PHOTO, camera=None), dict(PHOTO, input_topic='/x'),
                     dict(action='capture_photo', cameras=[]), dict(action='capture_photo', cameras=['head']*4)):
            with self.subTest(args=args), self.assertRaises(ValueError):
                validate_arguments(args)


class CaptureTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.session = aiohttp.ClientSession(trust_env=False)
        self.requests = []
        self.gated = False
        self.next_frame, self.finish = asyncio.Event(), asyncio.Event()
        settings = dict(enabled_cards=['joints', *FRAMES, CARD], serial='', url='ws://127.0.0.1:5000',
                        poll_interval_seconds=.5, response_timeout_seconds=5, stale_after_seconds=5)
        self.adapter = Adapter(Mock(), settings, session=self.session)
        app = web.Application()
        app.router.add_get('/stream/{name}', self.stream)
        app.router.add_post('/mcp', self.adapter.rpc)
        self.server = LocalServer(app)
        await self.server.start_server()
        for name, stream in self.adapter.cameras.items():
            stream.url = str(self.server.make_url('/stream/' + name))

    async def asyncTearDown(self):
        self.next_frame.set()
        self.finish.set()
        await asyncio.gather(*(s.close() for s in self.adapter.cameras.values()))
        await self.session.close()
        await self.server.close()

    async def stream(self, request):
        name = request.match_info['name']
        self.requests.append(name)
        if name == 'redirect':
            raise web.HTTPFound('/stream/camera')
        headers = {'Content-Type': 'multipart/x-mixed-replace; boundary=frame'}
        if not self.gated:
            return web.Response(body=part(FRAMES[name]) + b'--frame--\r\n', headers=headers)
        response = web.StreamResponse(headers=headers)
        await response.prepare(request)
        await response.write(part(HEAD))
        await self.next_frame.wait()
        if not self.finish.is_set():
            await response.write(part(LEFT))
            await self.finish.wait()
        return response

    async def rpc(self, args):
        body = {'jsonrpc': '2.0', 'id': 1, 'method': 'tools/call', 'params': {'name': CARD, 'arguments': args}}
        async with self.session.post(self.server.make_url('/mcp'), json=body) as response:
            result = (await response.json())['result']
        text, *images = result['content']
        self.assertEqual(text['type'], 'text')
        meta = json.loads(text['text'])
        self.assertNotIn('_mcp_images', meta)
        self.assertIs(meta['read_only'], True)
        self.assertIs(meta['motion_sent'], False)
        return result['isError'], meta, images

    async def test_canvas_lifecycle_and_metadata(self):
        for action, state in [('start', 'ready'), ('info', 'ready'), ('stop', 'idle')]:
            args = dict(action=action, input_topic='/x', input_topics=['/x'], camera_info={'/x': {}},
                        instance_id='canvas', _trace_id='private-trace')
            error, meta, images = await self.rpc(args)
            self.assertFalse(error or images)
            self.assertEqual(meta['state'], state)
            self.assertNotIn('private-trace', json.dumps(meta))
        error, meta, images = await self.rpc(dict(action='list_cameras'))
        self.assertFalse(error or images)
        self.assertEqual([c['camera'] for c in meta['cameras']], list(CAMERA_ORDER))
        for args in (dict(action='info', instance_id=3), dict(action='start', url='http://external.invalid'),
                     dict(PHOTO, _trace_id='x'*129), dict(PHOTO, instance_id='bad\n'),
                     dict(PHOTO, camera='all', bbox=[0, 0, 1, 1]),
                     dict(action='capture_photo', cameras=['head', 'left_wrist'], bbox=[0, 0, 1, 1])):
            error, _, images = await self.rpc(args)
            self.assertTrue(error, args)
            self.assertFalse(images)
        self.adapter.enabled.remove(CARD)
        self.assertNotIn(CARD, [t['name'] for t in self.adapter.tools()])
        error, _, images = await self.rpc(PHOTO)
        self.assertTrue(error)
        self.assertFalse(images or self.requests)

    async def test_idle_multiview_returns_ordered_inline_jpegs_without_streaming(self):
        error, meta, images = await self.rpc(dict(PHOTO, camera='all'))
        self.assertFalse(error)
        self.assertCountEqual(self.requests, list(FRAMES))
        self.assertEqual([m['camera'] for m in meta['images']], list(CAMERA_ORDER))
        self.assertEqual(len(images), 3)
        for i, image in enumerate(images):
            self.assertEqual((image['type'], image['mimeType']), ('image', 'image/jpeg'))
            raw = base64.b64decode(image['data'], validate=True)
            self.assertEqual(raw, FRAMES[meta['images'][i]['source']])
            self.assertEqual(len(raw), meta['images'][i]['bytes'])
        self.assertFalse(any(s.active or s.task or s.last_frame for s in self.adapter.cameras.values()))
        self.adapter.publish.assert_not_called()
        self.assertNotIn('_mcp_images', json.dumps(self.adapter.health_data()))

    async def test_bbox_native_dimensions_and_color(self):
        error, meta, images = await self.rpc(dict(PHOTO, bbox=[.5, .5, 1, 1]))
        self.assertFalse(error)
        photo, = meta['images']
        self.assertEqual(photo['crop_pixels'], [80, 60, 160, 120])
        self.assertEqual((photo['original_width'], photo['original_height']), (160, 120))
        self.assertEqual((photo['width'], photo['height']), (80, 60))
        image, = images
        with Image.open(io.BytesIO(base64.b64decode(image['data']))) as roi:
            self.assertEqual(roi.size, (80, 60))
            self.assertGreater(roi.getpixel((40, 30))[2], 200)

    async def test_active_stream_waits_for_next_frame_even_if_publish_throttled(self):
        self.gated = True
        stream = self.adapter.camera
        with patch('camera.PUBLISH_INTERVAL', 60):
            await stream.call('start')
            seq, generation = stream.frame_seq, stream.generation
            with patch('vision_capture.CAPTURE_TIMEOUT_S', .02), self.assertRaisesRegex(ValueError, 'Timed out'):
                await self.adapter.execute_tool(CARD, PHOTO)
            self.assertFalse(stream._frame_waiters)
            pending = asyncio.create_task(stream.capture_fresh())
            await asyncio.sleep(0)
            self.assertTrue(stream._frame_waiters)
            self.next_frame.set()
            data, size, _ = await asyncio.wait_for(pending, 1)
        self.assertEqual((data, size), (LEFT, (160, 120)))
        self.assertGreater(stream.frame_seq, seq)
        self.assertEqual((stream.generation, stream.frames_published), (generation, 1))
        self.assertEqual(self.requests, ['camera'])

    async def test_stop_wakes_waiters_and_never_falls_back_to_get(self):
        self.gated = True
        stream = self.adapter.camera
        await stream.call('start')
        waiting = [asyncio.create_task(stream.capture_fresh()) for _ in range(2)]
        await asyncio.sleep(0)
        self.assertEqual(len(stream._frame_waiters), 2)
        await stream.call('stop')
        for task in waiting:
            with self.assertRaisesRegex(ValueError, 'stopped'):
                await asyncio.wait_for(task, .5)
        self.assertFalse(stream._frame_waiters)
        self.assertIsNone(stream.last_frame)
        self.assertEqual(self.requests, ['camera'])

    async def test_failed_view_cancels_pending_sibling_without_partial_results(self):
        self.gated = True
        await self.adapter.camera.call('start')
        self.adapter.cameras['camera_left'].url = str(self.server.make_url('/stream/redirect'))
        error, _, images = await self.rpc(dict(action='capture_photo', cameras=['head', 'left_wrist']))
        self.assertTrue(error)
        self.assertFalse(images or self.adapter.camera._frame_waiters)
        self.assertTrue(self.adapter.camera.active)
        self.assertIsNone(self.adapter.vision_capture.last_capture)

    async def test_idle_get_refuses_redirects(self):
        self.adapter.camera.url = str(self.server.make_url('/stream/redirect'))
        error, _, images = await self.rpc(PHOTO)
        self.assertTrue(error)
        self.assertFalse(images)
        self.assertEqual(self.requests, ['redirect'])

    async def test_diagnostic_capture_does_not_preempt_or_unlock_motion(self):
        a = self.adapter
        self.assertTrue(a.health_data()['read_only'])
        a.enabled.extend(['loco_servo_arm', 'vision_pick_and_drop'])
        self.assertFalse(a.health_data()['read_only'])
        a.arm_servo.preempt = AsyncMock()
        a._report_completion = AsyncMock()
        for state in ('running', 'blocked_requires_operator_check'):
            owner = a.pick_place.active = dict(state=state)
            a.pick_place.blocked = state != 'running'
            result = await a.execute_tool(CARD, PHOTO)
            self.assertTrue(result['ok'] and result['read_only'])
            self.assertFalse(result['motion_sent'])
            self.assertNotIn('action_id', result)
            self.assertIs(a.pick_place.active, owner)
            self.assertEqual(a.pick_place.blocked, state != 'running')
        a.arm_servo.preempt.assert_not_awaited()
        a._report_completion.assert_not_awaited()
        a.pick_place.closed = True
        error, _, images = await self.rpc(PHOTO)
        self.assertTrue(error)
        self.assertFalse(images)
        self.assertEqual(self.requests, ['camera', 'camera'])

    async def test_acp_never_forwards_image_payloads(self):
        a = self.adapter
        result = await a.execute_tool(CARD, PHOTO)
        with patch.object(self.session, 'post') as post:
            self.assertFalse(await a._report_completion(CARD, 'id', 'success', result))
            post.assert_not_called()
            reply = post.return_value.__aenter__.return_value
            reply.status = 200
            reply.json = AsyncMock(return_value={'ok': True, 'action_id': 'id'})
            self.assertTrue(await a._report_completion('pose', 'id', 'success', result))
            self.assertNotIn('_mcp_images', post.call_args.kwargs['json']['result'])
            self.assertIn('_mcp_images', result)
