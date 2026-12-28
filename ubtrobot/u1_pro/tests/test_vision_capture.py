"""U1 Pro vision capture contracts without ROS or physical cameras."""

import io
import os
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock, Mock, patch

from PIL import Image

_HERE = Path(__file__).resolve()
for _idx in (1, 3):
    if _idx < len(_HERE.parents):
        _candidate = str(_HERE.parents[_idx])
        if _candidate not in sys.path:
            sys.path.append(_candidate)

import device
import vision_capture as vision
from common.vendor_runtime import DriverBundle, marked_strings


def jpeg(width=64, progressive=False):
    output = io.BytesIO()
    Image.new('RGB', (width, 48), 'green').save(output, 'JPEG', progressive=progressive)
    return output.getvalue()


class CameraTests(unittest.TestCase):
    def test_passthrough_jpeg_padding_and_missing_eoi(self):
        data = jpeg(progressive=True)
        self.assertEqual(device._jpeg_from_frame(data + b'\x00' * 16, {}), data)
        self.assertIsNone(vision.jpeg_dimensions(device._jpeg_from_frame(data[:-2], {})))

    def test_frame_snapshot_and_stop(self):
        eye = device.EyeCameraPlugin(SimpleNamespace(namespace='test', CompressedImage=SimpleNamespace), 'left')
        self.assertEqual(eye.latest_frame(), (False, None))
        eye.running = True
        self.assertEqual(eye.latest_frame(), (True, None))
        eye._publisher = Mock()
        msg = SimpleNamespace(Header=lambda: SimpleNamespace(stamp=SimpleNamespace()))
        data = jpeg()
        received = time.monotonic() - 1
        with patch.dict(sys.modules, {'std_msgs.msg': msg}):
            eye._publish_frame(data, {}, 100, received)
        running, (stamp, frame) = eye.latest_frame()
        self.assertTrue(running)
        self.assertEqual(stamp, received)
        self.assertIs(frame, data)
        eye.stop()
        self.assertEqual(eye.latest_frame(), (False, None))
        self.assertIsNone(eye._latest_jpeg)
        self.assertIsNone(eye._latest_frame_monotonic)

    def test_frame_age_includes_queue_and_conversion(self):
        for entry in ('dds', 'shared'):
            with self.subTest(entry=entry):
                eye = device.EyeCameraPlugin(
                    SimpleNamespace(namespace='test', CompressedImage=SimpleNamespace), 'left')
                eye.running, eye._publisher, eye._frame_worker = True, Mock(), Mock()
                data = jpeg()
                clock = Mock(return_value=100.0)
                msg = SimpleNamespace(Header=lambda: SimpleNamespace(stamp=SimpleNamespace()))

                def convert(payload, _metadata):
                    clock.return_value = 100.8
                    return payload

                with patch.object(device.time, 'monotonic', clock), \
                        patch.object(device, '_jpeg_from_frame', side_effect=convert), \
                        patch.dict(sys.modules, {'std_msgs.msg': msg}):
                    if entry == 'dds':
                        eye._on_frame(SimpleNamespace(width=len(data), height=1, step=len(data),
                                                      encoding='jpeg', data=data))
                    else:
                        eye._on_shared_frame(data, {'eye': 'left'}, 0)
                    clock.return_value = 100.4
                    eye._publish_frame(*eye._frame_queue.get_nowait())
                # A request made at 100.1 must not accept this older frame.
                self.assertEqual(eye.latest_frame(), (True, (100.0, data)))

    def test_conversion_finishing_after_stop_is_not_cached(self):
        eye = device.EyeCameraPlugin(SimpleNamespace(namespace='test', CompressedImage=SimpleNamespace), 'left')
        eye.running, eye._publisher = True, Mock()
        eye._frame_worker_stop.set()
        msg = SimpleNamespace(Header=lambda: SimpleNamespace(stamp=SimpleNamespace()))
        with patch.dict(sys.modules, {'std_msgs.msg': msg}):
            eye._publish_frame(jpeg(), {}, 100, time.monotonic())
        self.assertEqual(eye._last_error, '')
        self.assertEqual(eye.latest_frame(), (True, None))
        self.assertFalse(eye._frame_ready.is_set())

    def test_registration_reuses_both_eyes(self):
        nodes = SimpleNamespace(namespace='test', mic_topic='/mic', initialize_robot=Mock(),
                                add_playback_listener=Mock())
        with patch.object(device, 'U1Nodes', return_value=nodes):
            plugins = device.build_plugins({}, 'test', None)
        cards = {p.PREFIX: p for p in plugins}
        capture = cards['vision_capture']
        self.assertIs(plugins[-1], capture)
        for name in ('camera_left', 'camera_right'):
            self.assertIs(capture._cameras[name], cards[name])
        tool = capture.get_tool()
        self.assertEqual(tool['type'], 'actuator')
        schema = tool['inputSchema']
        camera = schema['properties']['camera']
        self.assertEqual(camera['enum'], ['camera_left', 'camera_right'])
        self.assertEqual(camera['default'], 'camera_left')
        self.assertEqual(set(schema['properties']['action']['enum']),
                         {'start', 'stop', 'info', 'capture_photo', 'record_video', 'list', 'delete', 'cancel'})
        self.assertEqual(schema['x-resource'], 'vision_capture')
        self.assertEqual(schema['x-hooks'], {'on_interrupt_vision_capture': {'action': 'cancel'}})
        self.assertTrue(schema['x-completion']['background'])
        self.assertEqual(schema['x-completion']['actions'], ['record_video'])


class CaptureTests(unittest.TestCase):
    def setUp(self):
        root = tempfile.TemporaryDirectory()
        self.addCleanup(root.cleanup)
        self.output = Path(root.name) / 'vision_capture' / 'u1_pro'
        self.videos = self.output / 'videos'
        self.use(patch.dict(os.environ, U1_PRO_DATA_DIR=root.name, PHANTHY_CHANNEL_OUTPUT_DIR='/channel'))
        if not hasattr(os, 'fchmod'):
            self.use(patch.object(vision.os, 'fchmod', lambda *_: None, create=True))
        self.notify = self.use(patch.object(vision.archive, 'acp_notify'))
        self.left, self.right = Mock(), Mock()
        self.data = jpeg()
        self.other = jpeg(80, progressive=True)
        self.left.latest_frame.side_effect = lambda: (True, (time.monotonic(), self.data))
        self.right.latest_frame.side_effect = lambda: (True, (time.monotonic(), self.other))
        with patch.object(vision, 'ffmpeg_executable', return_value='test-ffmpeg'):
            self.card = vision.VisionCapturePlugin({'camera_left': self.left, 'camera_right': self.right})
        self.bundle = DriverBundle([self.card])
        self.addCleanup(self.bundle.stop_all)

    def use(self, patcher):
        result = patcher.start()
        self.addCleanup(patcher.stop)
        return result

    def call(self, action, **args):
        return self.bundle.dispatch('vision_capture', dict(action=action, **args))

    def admit(self, **args):
        reply = self.call('record_video', duration_s=1, **args)
        self.assertEqual(reply['state'], 'queued', reply)
        self.assertEqual(marked_strings(reply), [reply['action_id']])
        self.addCleanup(self.bundle.action_response_sent, reply['action_id'])
        return reply['action_id']

    def finish(self, aid, status):
        self.bundle.action_response_sent(aid)
        deadline = time.monotonic() + 5
        while self.card._recorder.active_action_id and time.monotonic() < deadline:
            time.sleep(.01)
        self.assertIsNone(self.card._recorder.active_action_id)
        last = self.call('info')['last_recording']
        self.assertEqual((last['action_id'], last['status']), (aid, status), last)
        self.notify.assert_called_once_with(aid, status, last['result'], 'vision_capture', retries=2)
        self.notify.reset_mock()
        return last['result']

    def test_photos_and_channel_paths(self):
        left = self.call('capture_photo')
        self.assertTrue(left['filename'].startswith('camera_left_'))
        self.assertEqual(Path(left['file_path']).read_bytes(), self.data)
        right = self.call('capture_photo', camera='camera_right', image_name='eye_2', duration_s=1)
        self.assertEqual((right['image_width'], right['image_height']), (80, 48))
        self.assertEqual(Path(right['file_path']).read_bytes(), self.other)
        self.assertEqual(Path(right['channel_reply_path']), Path('/channel/u1_pro/photos/eye_2.jpg'))
        info = self.call('info')
        self.assertEqual(info['last_capture'], right)
        self.assertEqual(Path(info['output_dir']), self.output)
        self.assertTrue(all(c['valid'] for c in info['cameras']))
        self.assertEqual(self.call('capture_photo', image_name='eye_2')['code'], 'FILE_EXISTS')
        with patch.dict(os.environ, PHANTHY_CHANNEL_OUTPUT_DIR='/new'):
            self.assertTrue(all(Path(f['channel_reply_path']).parts[1] == 'new' for f in self.call('list')['files']))

    def test_reject_invalid_names_and_cameras(self):
        for name in ('../bad', '/tmp/file', 'x.jpg', 'a\\b', '.hidden', 'x' * 101, 5):
            self.assertEqual(self.call('capture_photo', image_name=name)['code'], 'INVALID_ARGUMENT')
        for action in ('capture_photo', 'record_video'):
            self.assertEqual(self.call(action, camera='camera_head')['code'], 'INVALID_CAMERA')
        self.left.latest_frame.assert_not_called()

    def test_unavailable_stale_and_malformed(self):
        self.left.latest_frame.side_effect = lambda: (False, None)
        for action in ('capture_photo', 'record_video'):
            self.assertIn('camera_left', self.call(action)['message'])
        self.use(patch.object(vision, 'FIRST_FRAME_S', .04))
        stale = time.monotonic()
        for read in (lambda: (True, (stale, self.data)), lambda: (True, None),
                     lambda: (True, (time.monotonic(), self.data[:10])),
                     lambda: (True, (time.monotonic(), b'\xff\xd8bad\xff\xd9'))):
            self.left.latest_frame.side_effect = read
            self.assertEqual(self.call('capture_photo')['code'], 'CAMERA_UNAVAILABLE')
            result = self.finish(self.admit(), 'error')
            self.assertEqual(result['code'], 'CAMERA_UNAVAILABLE', result)
        self.assertFalse(self.call('list')['files'])

    def test_stop_drains_waiting_photo_and_preserves_cameras(self):
        reading = threading.Event()

        def read():
            reading.set()
            return True, None

        with patch.object(self.left, 'latest_frame', read), ThreadPoolExecutor(1) as pool:
            waiting = pool.submit(self.call, 'capture_photo')
            self.assertTrue(reading.wait(1))
            self.assertEqual(self.call('capture_photo')['code'], 'CAPTURE_IN_PROGRESS')
            self.assertEqual(self.call('stop')['state'], 'idle')
            self.assertEqual(waiting.result(timeout=1)['code'], 'STOPPED')
        self.assertEqual(self.call('record_video')['code'], 'STOPPED')
        self.assertEqual(self.call('start')['state'], 'ready')
        self.assertEqual(self.call('capture_photo')['state'], 'captured')
        for eye in (self.left, self.right):
            eye.stop.assert_not_called()
            eye.start.assert_not_called()

    def test_record_list_order_and_safe_delete(self):
        photo = self.call('capture_photo', image_name='older')
        os.utime(photo['file_path'], (1000000000, 1000000000))

        def encode(session, source, output, limit, executable):
            self.assertEqual(source.take_frame().data, self.other)
            Path(output).write_bytes(b'clip')

        with patch.object(vision, '_encode', encode):
            result = self.finish(self.admit(camera='camera_right'), 'completed')
        self.assertFalse(result['include_audio'])
        self.assertEqual(result['camera'], 'camera_right')
        self.call('stop')
        self.assertEqual([f['filename'] for f in self.call('list')['files']], [result['filename'], 'older.jpg'])
        for name in ('../photos/older.jpg', photo['file_path'], '.recording-x.mp4', 'older', None):
            self.assertEqual(self.call('delete', name=name)['code'], 'INVALID_ARGUMENT')
        for name in ('older.jpg', result['filename']):
            self.assertEqual(self.call('delete', name=name)['state'], 'deleted')
        self.assertFalse(self.call('list')['files'])

    @unittest.skipUnless(os.name == 'posix', 'requires POSIX symlinks')
    def test_symlink_cannot_redirect_storage(self):
        self.output.mkdir(parents=True)
        with tempfile.TemporaryDirectory() as other:
            outside = Path(other) / 'existing.jpg'
            outside.write_bytes(self.data)
            (self.output / 'photos').symlink_to(other, target_is_directory=True)
            for action in ('capture_photo', 'list', 'delete'):
                self.assertEqual(self.call(action, name=outside.name)['code'], 'STORAGE_ERROR')
            self.assertEqual(list(Path(other).iterdir()), [outside])

    def test_cancel_and_stop_remove_only_unfinished_clip(self):
        self.videos.mkdir(parents=True)
        old = self.videos / 'old.mp4'
        old.write_bytes(b'old')
        entered = threading.Event()

        def encode(session, source, output, limit, executable):
            Path(output).write_bytes(b'partial')
            entered.set()
            session.cancel_event.wait(3)

        self.use(patch.object(vision, '_encode', encode))
        for action in ('cancel', 'stop'):
            entered.clear()
            aid = self.admit()
            self.bundle.action_response_sent(aid)
            self.assertTrue(entered.wait(1))
            self.assertEqual(len(list(self.videos.iterdir())), 2)
            self.assertEqual(len(self.call('list')['files']), 1)
            busy = self.call('record_video', camera='camera_right')
            self.assertEqual(busy['code'], 'RECORD_IN_PROGRESS')
            self.assertNotIn('action_id', busy)
            self.assertEqual(self.call(action)['state'], 'idle')
            self.assertEqual(self.finish(aid, 'cancelled')['code'], 'RECORD_CANCELLED')
            self.assertEqual(list(self.videos.iterdir()), [old])
            self.left.stop.assert_not_called()
            self.right.stop.assert_not_called()

    def test_duration_and_missing_encoder(self):
        for duration in (True, 0, 301, 1.5, '1'):
            self.assertEqual(self.call('record_video', duration_s=duration)['code'], 'INVALID_DURATION')
        with patch.object(vision, 'ffmpeg_executable', return_value=None):
            card = vision.VisionCapturePlugin({'camera_left': self.left, 'camera_right': self.right})
        self.assertFalse(card.dispatch('info', {})['encoder_available'])
        self.assertEqual(card.dispatch('record_video', {})['code'], 'ENCODER_UNAVAILABLE')
        self.notify.assert_not_called()

    def test_disk_full_waits_for_marked_response(self):
        usage = self.use(patch('shutil.disk_usage'))
        usage.return_value.free = 0
        self.assertEqual(self.call('capture_photo')['code'], 'INSUFFICIENT_STORAGE')
        aid = self.admit()
        self.bundle.action_response_sent(str(aid))
        deadline = time.monotonic() + 1
        while not self.card._recorder.last and time.monotonic() < deadline:
            time.sleep(.01)
        self.assertEqual(self.call('info')['active_recording']['phase'], 'notifying')
        self.notify.assert_not_called()
        self.assertEqual(self.finish(aid, 'error')['code'], 'INSUFFICIENT_STORAGE')

    def test_resolution_and_stream_loss(self):
        self.use(patch.object(vision.socket, 'socketpair', return_value=(MagicMock(), MagicMock())))
        spawn = self.use(patch.object(vision.subprocess, 'Popen'))
        self.data = jpeg(65)
        self.assertEqual(self.finish(self.admit(), 'error')['code'], 'UNSUPPORTED_RESOLUTION')
        spawn.assert_not_called()
        for next_frame in (lambda: (time.monotonic(), self.other),
                           lambda: (time.monotonic() - (vision.MAX_GAP_S + 0.5), jpeg()),
                           lambda: None, lambda: (time.monotonic(), b'bad')):
            data = jpeg()
            spawn.reset_mock()

            def read():
                # Clock resolution varies. Switch only after FFmpeg received a valid first frame.
                if spawn.called:
                    return True, next_frame()
                return True, (time.monotonic(), data)

            self.left.latest_frame.side_effect = read
            result = self.finish(self.admit(), 'error')
            self.assertEqual(result['code'], 'CAMERA_UNAVAILABLE', result)
            self.assertFalse(list(self.videos.iterdir()))

    def test_video_size_and_frame_count(self):
        self.use(patch.object(vision, 'MAX_VIDEO_BYTES', 8))
        self.use(patch.object(vision, 'FPS', 1))
        self.use(patch.object(vision.socket, 'socketpair', return_value=(MagicMock(), MagicMock())))

        def launch(command, **kwargs):
            self.assertEqual(command[command.index('-fs') + 1], '8')
            self.assertIn('-an', command)
            self.assertIn('libx264', command)
            Path(command[-1]).write_bytes(b'x' * size)
            process = MagicMock(returncode=0)
            process.communicate.return_value = (f'frame={count}\n'.encode(), None)
            return process

        self.use(patch.object(vision.subprocess, 'Popen', launch))
        for size, count in ((0, 1), (9, 1), (8, 0)):
            self.assertEqual(self.finish(self.admit(), 'error')['code'], 'RECORD_FAILED')
            self.assertFalse(list(self.videos.iterdir()))
        size, count = 8, 1
        self.assertEqual(self.finish(self.admit(), 'completed')['size'], 8)
        # Trailing bytes after EOI are trimmed at _jpeg_from_frame so both
        # capture_photo and record_video accept the same cached frame.
        trimmed = device._jpeg_from_frame(jpeg() + b'\x00\x00', {})
        self.assertTrue(trimmed.endswith(b'\xff\xd9'))
        self.data = trimmed
        photo = self.call('capture_photo', image_name='trimmed_eoi')
        self.assertEqual(photo['state'], 'captured', photo)
        self.assertEqual(self.finish(self.admit(), 'completed')['size'], 8)
        # Falling behind real-time pacing aborts cleanly with RECORD_FAILED and no temp file.
        with patch.object(vision, 'MAX_GAP_S', -1.0):
            behind = self.finish(self.admit(), 'error')
            self.assertEqual(behind['code'], 'RECORD_FAILED', behind)
            self.assertIn('behind real time', behind['message'])
            self.assertFalse([p for p in self.videos.iterdir() if p.name.startswith('.')])

    @unittest.skipUnless(os.name == 'posix' and vision.ffmpeg_executable(), 'requires POSIX FFmpeg')
    def test_stop_reaps_real_encoder(self):
        self.card._encoder_executable = vision.ffmpeg_executable()
        started = threading.Event()
        processes = []
        popen = subprocess.Popen

        def launch(*args, **kwargs):
            processes.append(popen(*args, **kwargs))
            started.set()
            return processes[-1]

        with patch.object(vision.subprocess, 'Popen', launch):
            aid = self.admit()
            self.bundle.action_response_sent(aid)
            self.assertTrue(started.wait(2))
            self.assertEqual(self.call('stop')['state'], 'idle')
            self.finish(aid, 'cancelled')
        self.assertIsNotNone(processes[0].poll())
        self.assertFalse(list(self.videos.iterdir()))

    @unittest.skipUnless(os.name == 'posix' and vision.ffmpeg_executable(), 'requires POSIX FFmpeg')
    def test_real_h264_decode(self):
        executable = vision.ffmpeg_executable()
        self.card._encoder_executable = executable
        result = self.finish(self.admit(), 'completed')
        self.assertEqual(result['fps'], 5)
        self.assertEqual(result['frames'], 5)
        decoded = subprocess.check_output([
            executable, '-nostdin', '-v', 'error', '-xerror', '-c:v', 'h264', '-i', result['file_path'],
            '-f', 'framemd5', 'pipe:1'], timeout=5)
        self.assertEqual(len([line for line in decoded.splitlines() if not line.startswith(b'#')]), vision.FPS)


if __name__ == '__main__':
    unittest.main()
