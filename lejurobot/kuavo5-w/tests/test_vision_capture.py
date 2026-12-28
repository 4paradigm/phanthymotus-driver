"""Kuavo vision_capture through the bundle and simulated rosbridge receivers."""
import base64
import os
import struct
import tempfile
import threading
import time
import unittest
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from unittest.mock import patch

from test_driver import FakeNode, FakeRos1, driver, peripherals_module


def jpeg(width=640):
    return b'\xff\xd8\xff\xc0' + struct.pack('>HBHHB', 8, 8, 480, width, 0) + b'\xff\xd9'


class VisionCaptureTests(unittest.TestCase):
    def setUp(self):
        root = tempfile.TemporaryDirectory()
        self.addCleanup(root.cleanup)
        self.photos = Path(root.name) / 'vision_capture' / 'kuavo5w' / 'photos'
        env = patch.dict(os.environ, KUAVO_DATA_DIR=root.name, PHANTHY_CHANNEL_OUTPUT_DIR='/channel')
        env.start()
        self.addCleanup(env.stop)
        self.make_bundle()

    def make_bundle(self, **plugins):
        config = {'host_runtime': {'enabled': False}}
        if plugins:
            config['plugins'] = plugins
        self.ros = FakeRos1()
        self.bundle = driver.KuavoBundle(config, 'test', self.ros, FakeNode())
        self.addCleanup(self.bundle.close)

    def call(self, action, **args):
        return self.bundle.dispatch('vision_capture', {'action': action, **args})

    def schema(self):
        return next((t['inputSchema'] for t in self.bundle.get_all_tools()
                     if t['name'] == 'vision_capture'), None)

    def source(self, camera):
        self.bundle.dispatch(camera, {'action': 'start'})
        topic = peripherals_module.CAMERAS[camera][0]
        return self.ros.subscriptions[topic][1]

    def capture(self, receiver, frame, **args):
        message = {'data': base64.b64encode(frame).decode()}
        with ThreadPoolExecutor(max_workers=1) as pool:
            result = pool.submit(self.call, 'capture_photo', **args)
            deadline = time.monotonic() + 1
            while not result.done() and time.monotonic() < deadline:
                receiver(message)
                time.sleep(.005)
            return result.result(timeout=1)

    def test_schema_and_existing_config_only_expose_enabled_rgb_sources(self):
        schema = self.schema()
        props = schema['properties']
        self.assertEqual(set(props['action']['enum']), {'start', 'stop', 'info',
                         'capture_photo', 'record_video', 'cancel', 'list', 'delete'})
        completion = schema['x-completion']
        self.assertEqual(completion['actions'], ['record_video'])
        self.assertIs(completion['background'], True)
        self.assertFalse(completion.get('silent_completion'))
        self.assertEqual(completion['timeout'], props['duration_s']['maximum'] + completion['grace'])
        self.assertEqual(schema['x-hooks'], {'on_interrupt_vision_capture': {'action': 'cancel'}})
        self.assertEqual(schema['x-resource'], 'vision_capture')
        self.assertIn('camera', schema['x-action-params']['capture_photo']['params'])
        self.assertEqual(set(props['camera']['enum']), {'camera_head', 'camera_left', 'camera_right'})
        self.assertEqual(props['camera']['default'], 'camera_head')
        self.make_bundle(camera_head={'enabled': False}, camera_right={}, camera_depth={})
        camera = self.schema()['properties']['camera']
        self.assertEqual(camera['enum'], ['camera_right'])
        self.assertEqual(camera['default'], 'camera_right')
        info = self.call('info')
        self.assertNotIn('camera', info)
        self.assertEqual([c['camera'] for c in info['cameras']], ['camera_right'])
        for unavailable in ('camera_head', 'camera_depth', 'external'):
            self.assertEqual(self.call('capture_photo', camera=unavailable)['state'], 'error')
        self.make_bundle(camera_depth={})
        self.assertIsNone(self.schema())
        self.make_bundle(camera_head={}, vision_capture={'enabled': False})
        self.assertIsNone(self.schema())
        self.assertIsNone(self.call('info'))

    def test_vision_capture_enabled_requires_a_yaml_boolean(self):
        invalid_flags = [{'enabled': value} for value in ('false', 'true', 0, 1, None, [], {})]
        for config in invalid_flags + [None, False, 'false', []]:
            with self.subTest(vision_capture=config), self.assertRaisesRegex(
                    ValueError, r'plugins\.vision_capture\.enabled must be a YAML boolean'):
                self.make_bundle(camera_head={}, vision_capture=config)

    def test_vision_capture_default_and_explicit_enable_respect_rgb_availability(self):
        for config in ({}, {'enabled': True}):
            with self.subTest(vision_capture=config):
                self.make_bundle(camera_rgb={}, vision_capture=config)
                self.assertEqual(self.schema()['properties']['camera']['enum'], ['camera_left'])
                self.make_bundle(camera_head={'enabled': False}, camera_depth={}, vision_capture=config)
                self.assertIsNone(self.schema())
                self.assertIsNone(self.call('info'))

    def test_recording_cancel_scope_is_disjoint_from_motion_resources(self):
        schemas = {tool['name']: tool['inputSchema'] for tool in self.bundle.get_all_tools()}
        self.assertEqual(schemas['vision_capture']['x-hooks'],
                         {'on_interrupt_vision_capture': {'action': 'cancel'}})
        scope = {schemas['vision_capture']['x-resource']}
        expected = {'arm': {'arm_l', 'arm_r'}, 'leg': {'lower_body'},
                    'head': {'head'}, 'base_drive': {'base'}, 'controlled_spatial': {'base'}}
        for name, resources in expected.items():
            with self.subTest(card=name):
                declared = schemas[name].get('x-resource')
                actual = {declared} if isinstance(declared, str) else set(declared or [])
                self.assertEqual(actual, resources)
                self.assertTrue(scope.isdisjoint(actual))

    def test_only_new_frames_from_the_selected_camera_are_saved(self):
        head = self.source('camera_head')
        left = self.source('camera_left')
        head({'data': base64.b64encode(jpeg(320)).decode()})
        with patch('vision_capture.FIRST_FRAME_S', .05):
            self.assertEqual(self.call('capture_photo')['state'], 'error')
        result = self.capture(left, jpeg(800), camera='camera_left')
        self.assertEqual(Path(result['file_path']).read_bytes(), jpeg(800))
        result = self.capture(head, jpeg())
        self.assertEqual((result['image_width'], result['image_height']), (640, 480))
        self.assertEqual(Path(result['file_path']).read_bytes(), jpeg())
        self.assertEqual(len(self.call('list')['files']), 2)

    def test_reconnect_does_not_reuse_old_subscription_or_cached_frame(self):
        previous = self.source('camera_head')
        previous({'data': base64.b64encode(jpeg()).decode()})
        self.ros.connection = (True, 2)
        self.bundle.peripherals.tick()
        with patch('vision_capture.FIRST_FRAME_S', .05):
            self.assertEqual(self.capture(previous, jpeg())['state'], 'error')
        self.assertEqual(self.call('list')['files'], [])

    def test_named_photo_persists_across_restarts_and_delete_requires_a_basename(self):
        # The canvas submits hidden controls from previous actions. Agent Core
        # may also include the trace ID and instance identity in every call.
        fields = dict(camera='camera_head', image_name='abc', duration_s=5,
                      _trace_id='test-trace', instance_id='test-card')
        result = self.capture(self.source('camera_head'), jpeg(), **fields)
        self.assertEqual(result['state'], 'captured')
        self.assertEqual(result['filename'], 'abc.jpg')
        photo = self.photos / 'abc.jpg'
        self.assertEqual(Path(result['file_path']), photo)
        self.assertEqual(result['channel_reply_path'], '/channel/kuavo5w/photos/abc.jpg')
        self.assertEqual(self.call('capture_photo', image_name='abc')['state'], 'error')
        self.bundle.close()
        self.make_bundle()
        self.assertEqual([f['filename'] for f in self.call('list', **fields)['files']], ['abc.jpg'])
        self.assertEqual(self.call('list')['files'][0]['channel_reply_path'], result['channel_reply_path'])
        with patch.dict(os.environ, PHANTHY_CHANNEL_OUTPUT_DIR='/other-channel'):
            self.assertEqual(self.call('list')['files'][0]['channel_reply_path'],
                             '/other-channel/kuavo5w/photos/abc.jpg')
        with patch.dict(os.environ) as env:
            env.pop('PHANTHY_CHANNEL_OUTPUT_DIR')
            self.assertEqual(self.call('list')['files'][0]['channel_reply_path'],
                             '/work/resource/vision_capture/kuavo5w/photos/abc.jpg')
        self.assertEqual(self.call('delete', **fields)['state'], 'error')
        for name in ('../photos/abc.jpg', str(photo), 'abc'):
            self.assertEqual(self.call('delete', name=name)['state'], 'error')
        self.assertEqual(self.call('capture_photo', image_name='../abc')['state'], 'error')
        self.assertEqual(photo.read_bytes(), jpeg())
        self.assertEqual(self.call('delete', name='abc.jpg', **fields)['state'], 'deleted')
        self.assertFalse(photo.exists())
        self.assertEqual(self.call('list')['files'], [])

    def test_stop_requires_restart_and_preserves_the_shared_camera(self):
        head = self.source('camera_head')
        waiting = threading.Event()
        read = self.bundle.peripherals.rgb_frame

        def observed_read(camera):
            waiting.set()
            return read(camera)

        with patch.object(self.bundle.peripherals, 'rgb_frame', observed_read), ThreadPoolExecutor(1) as pool:
            photo = pool.submit(self.call, 'capture_photo')
            self.assertTrue(waiting.wait(1))
            self.assertEqual(self.call('info')['state'], 'ready')
            self.assertEqual(self.call('capture_photo')['state'], 'error')
            self.call('stop')
            self.assertEqual(photo.result(timeout=1)['code'], 'STOPPED')
        self.assertEqual(self.call('capture_photo')['state'], 'error')
        head({'data': base64.b64encode(jpeg()).decode()})
        self.assertTrue(self.bundle.dispatch('camera_head', {'action': 'info'})['feedback']['valid'])
        self.call('start')
        self.assertEqual(self.capture(head, jpeg())['state'], 'captured')
        self.assertFalse(self.ros.published)

    def test_stop_during_cache_read_discards_the_late_photo(self):
        plugin = next(p for p in self.bundle.plugins if p.PREFIX == 'vision_capture')
        reading = threading.Event()

        def delayed_frame(camera):
            reading.set()
            self.assertTrue(plugin._stopped.wait(2))
            return True, (time.monotonic(), jpeg())

        with patch.object(self.bundle.peripherals, 'rgb_frame', delayed_frame), ThreadPoolExecutor(1) as pool:
            photo = pool.submit(self.call, 'capture_photo')
            self.assertTrue(reading.wait(1))
            self.assertEqual(self.call('stop'), {'state': 'idle'})
            self.assertEqual(photo.result(timeout=1)['code'], 'STOPPED')
        self.assertEqual(list(self.photos.iterdir()), [])

    def test_stopped_card_can_manage_existing_files_but_cannot_capture(self):
        result = self.capture(self.source('camera_head'), jpeg(), image_name='saved')
        self.assertEqual(self.call('stop'), {'state': 'idle'})
        self.assertEqual(self.call('info')['last_capture'], result)
        self.assertEqual(self.call('capture_photo')['code'], 'STOPPED')
        self.assertEqual(self.call('record_video')['code'], 'STOPPED')
        self.assertEqual([item['filename'] for item in self.call('list')['files']], ['saved.jpg'])
        self.assertEqual(self.call('delete', name='saved.jpg')['state'], 'deleted')
        self.assertEqual(self.call('list')['files'], [])
        self.assertEqual(self.call('info')['state'], 'idle')

    def test_symlinked_photo_directory_cannot_redirect_archive_operations(self):
        self.photos.parent.mkdir(parents=True)
        with tempfile.TemporaryDirectory() as other:
            existing = Path(other) / 'outside.jpg'
            existing.write_bytes(jpeg())
            self.photos.symlink_to(other, target_is_directory=True)
            for action, args in [('list', {}), ('delete', {'name': existing.name}),
                                 ('capture_photo', {'image_name': 'new'})]:
                self.assertEqual(self.call(action, **args)['code'], 'STORAGE_ERROR')
            self.assertEqual(list(Path(other).iterdir()), [existing])

    def test_low_storage_prevents_photo_without_touching_the_camera(self):
        with patch('shutil.disk_usage') as usage, patch.object(self.bundle.peripherals, 'rgb_frame') as read, \
                patch('vision_capture.MIN_FREE_BYTES', 96 * 1024**2):
            usage.return_value.free = 97 * 1024**2
            self.assertEqual(self.call('capture_photo')['code'], 'INSUFFICIENT_STORAGE')
            self.assertIn('98 MiB', self.call('capture_photo')['message'])
            read.assert_not_called()
        self.assertEqual(list(self.photos.iterdir()), [])

    def test_removed_actions_and_parameters_are_rejected(self):
        self.assertEqual(self.call('list_cameras')['code'], 'UNKNOWN_ACTION')
        self.assertEqual(self.call('capture_photo', photo_name='old')['code'], 'INVALID_ARGUMENT')
