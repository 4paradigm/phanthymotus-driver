"""Recording admission, ACP delivery and real ffmpeg checks without ROS hardware."""
import os
import shutil
import struct
import subprocess
import tempfile
import threading
import time
import unittest
from pathlib import Path
from unittest.mock import patch

from test_driver import FakeNode, FakeRos1, driver, wait_until
from common.vendor_runtime import marked_strings
import vision_capture as vision


class RecordingTests(unittest.TestCase):
    def setUp(self):
        root = tempfile.TemporaryDirectory()
        self.addCleanup(root.cleanup)
        self.videos = Path(root.name) / 'vision_capture' / 'kuavo5w' / 'videos'
        env = patch.dict(os.environ, KUAVO_DATA_DIR=root.name, PHANTHY_CHANNEL_OUTPUT_DIR='/channel')
        env.start()
        self.addCleanup(env.stop)
        self.bundle = driver.KuavoBundle({'host_runtime': {'enabled': False}}, 'test', FakeRos1(), FakeNode())
        self.bundle.dispatch('camera_head', {'action': 'start'})
        self.events = []
        notify = patch.object(vision.archive, 'acp_notify', side_effect=lambda *args, **kw: self.events.append(args))
        notify.start()
        self.addCleanup(notify.stop)
        self.addCleanup(self.bundle.close)

    def call(self, action, **args):
        return self.bundle.dispatch('vision_capture', dict(action=action, **args))

    def admit(self, seconds=1):
        reply = self.call('record_video', duration_s=seconds, image_name='last_photo', _trace_id='test')
        self.assertEqual(reply['state'], 'queued', reply)
        self.assertEqual(reply['expected_duration_s'], seconds)
        self.assertEqual(marked_strings(reply), [reply['action_id']])
        self.addCleanup(self.bundle.action_response_sent, reply['action_id'])
        return reply['action_id']

    def event(self, action_id, status):
        self.assertTrue(wait_until(lambda: self.events, timeout=5))
        self.assertEqual(len(self.events), 1)
        aid, outcome, result, tool = self.events[0]
        self.assertEqual((aid, outcome, tool), (action_id, status, 'vision_capture'))
        return result

    def test_reject_bad_arguments_camera_and_missing_encoder_before_admission(self):
        for value in (True, 0, 301, 2.5, '1'):
            self.assertEqual(self.call('record_video', duration_s=value)['code'], 'INVALID_DURATION')
        for camera in ('camera_depth', 'camera_right', '../foo'):
            self.assertEqual(self.call('record_video', camera=camera)['state'], 'error')
        with patch('shutil.which', return_value=None):
            self.assertEqual(self.call('record_video')['code'], 'ENCODER_UNAVAILABLE')
        self.assertFalse(self.events)
        self.assertFalse(self.videos.exists())

    @patch('shutil.which', return_value='/fake/ffmpeg')
    def test_odd_resolution_is_reported_without_starting_encoder(self, _):
        image = b'\xff\xd8\xff\xc0' + struct.pack('>HBHHB', 8, 8, 480, 641, 0) + b'\xff\xd9'
        with patch.object(self.bundle.peripherals, 'rgb_frame',
                          side_effect=lambda card: (True, (time.monotonic(), image))), \
                patch.object(vision.subprocess, 'Popen') as spawn:
            aid = self.admit()
            self.bundle.action_response_sent(aid)
            result = self.event(aid, 'error')
            self.assertEqual(result['code'], 'UNSUPPORTED_RESOLUTION')
            self.assertIn('641x480', result['message'])
            spawn.assert_not_called()
        self.assertFalse(list(self.videos.iterdir()))

    @patch('shutil.which', return_value='/fake/ffmpeg')
    def test_fast_failure_waits_for_admission_and_busy_reply_cannot_release_it(self, _):
        with patch('shutil.disk_usage') as usage:
            usage.return_value.free = 0
            aid = self.admit()
            self.assertTrue(wait_until(lambda: self.call('info')['last_recording']))
            busy = self.call('record_video')
            self.assertEqual(busy['code'], 'RECORD_IN_PROGRESS')
            self.assertNotIn('action_id', busy)
            self.bundle.action_response_sent(str(aid))  # An unmarked copy must not release the gate.
            self.assertFalse(self.events)
            self.bundle.action_response_sent(aid)
            self.assertEqual(self.event(aid, 'error')['code'], 'INSUFFICIENT_STORAGE')

    @patch('shutil.which', return_value='/fake/ffmpeg')
    def test_cancel_interrupts_first_frame_wait_and_removes_only_its_own_file(self, _):
        self.videos.mkdir(parents=True)
        older = self.videos / 'older.mp4'
        older.write_bytes(b'old')
        aid = self.admit(300)
        self.bundle.action_response_sent(aid)
        self.assertTrue(wait_until(lambda: len(list(self.videos.iterdir())) == 2))
        self.assertEqual(self.call('info')['active_recording']['action_id'], aid)
        self.assertEqual([f['filename'] for f in self.call('list')['files']], [older.name])
        self.assertEqual(self.call('cancel')['state'], 'idle')
        self.assertEqual(self.event(aid, 'cancelled')['code'], 'RECORD_CANCELLED')
        self.assertEqual(list(self.videos.iterdir()), [older])
        self.assertEqual(older.read_bytes(), b'old')
        self.assertEqual(self.call('info')['state'], 'ready')

    @patch('shutil.which', return_value='/fake/ffmpeg')
    def test_shutdown_drains_recording_even_if_encoder_writes_after_stop(self, _):
        writing = threading.Event()

        def encode(session, source, output):
            writing.set()
            session.cancel_event.wait(2)
            Path(output).write_bytes(b'partial')

        with patch.object(vision, '_encode', encode):
            aid = self.admit()
            self.bundle.action_response_sent(aid)
            self.assertTrue(writing.wait(1))
            self.bundle.close()
        self.event(aid, 'cancelled')
        self.assertFalse(list(self.videos.iterdir()))

    @patch('shutil.which', return_value='/fake/ffmpeg')
    def test_stop_timeout_blocks_restart_until_the_old_thread_exits(self, _):
        plugin = next(p for p in self.bundle.plugins if p.PREFIX == 'vision_capture')
        for action in ('stop', 'cancel'):
            with self.subTest(action=action):
                entered, release = threading.Event(), threading.Event()

                def encode(session, source, output):
                    entered.set()
                    release.wait(3)
                    Path(output).write_bytes(b'late output')

                join_timeout = plugin._recorder._join_timeout_s
                try:
                    with patch.object(vision, '_encode', encode):
                        aid = self.admit()
                        self.bundle.action_response_sent(aid)
                        self.assertTrue(entered.wait(1))
                        plugin._recorder._join_timeout_s = .02
                        result = self.call(action)
                        self.assertEqual(result['state'], 'error')
                        self.assertEqual(result['code'], 'RECORD_STOP_TIMEOUT')
                        self.assertEqual(self.call('info')['state'], 'error')
                        self.assertEqual(self.call('start')['code'], 'RECORD_STOP_TIMEOUT')
                        self.assertEqual(self.call('capture_photo')['code'], 'STOPPED')
                        self.assertEqual(self.call('record_video')['code'], 'STOPPED')
                        plugin._recorder._join_timeout_s = join_timeout
                        release.set()
                        self.assertEqual(self.call('stop'), {'state': 'idle'})
                finally:
                    release.set()
                    plugin._recorder._join_timeout_s = join_timeout
                self.event(aid, 'cancelled')
                self.assertFalse(list(self.videos.iterdir()))
                self.assertEqual(self.call('start'), {'state': 'ready'})
                self.events.clear()

    @unittest.skipUnless(shutil.which('ffmpeg'), 'needs ffmpeg with libx264')
    def test_real_encoder_and_decode(self):
        image = self.image()
        with patch.object(self.bundle.peripherals, 'rgb_frame',
                          side_effect=lambda card: (True, (time.monotonic(), image))):
            aid = self.admit()
            self.bundle.action_response_sent(aid)
            result = self.event(aid, 'completed')
        path = self.videos / result['filename']
        self.assertEqual(result['channel_reply_path'], f'/channel/kuavo5w/videos/{path.name}')
        self.assertEqual(result['size'], path.stat().st_size)
        self.assertEqual(self.call('info')['last_recording']['result'], result)
        self.assertEqual(self.call('list')['files'][0]['path'], str(path))
        decoded = subprocess.check_output([
            'ffmpeg', '-nostdin', '-loglevel', 'error', '-xerror', '-i', str(path),
            '-f', 'framemd5', 'pipe:1'], timeout=5)
        self.assertEqual(len([line for line in decoded.splitlines() if not line.startswith(b'#')]), vision.FPS)
        self.assertEqual(self.call('delete', name=path.name)['state'], 'deleted')
        self.assertFalse(list(self.videos.iterdir()))

    @unittest.skipUnless(shutil.which('ffmpeg'), 'needs ffmpeg with libx264')
    def test_stop_during_encoding_reaps_ffmpeg_and_does_not_publish(self):
        image = self.image()
        started = threading.Event()
        processes = []
        popen = subprocess.Popen

        def launch(*args, **kwargs):
            processes.append(popen(*args, **kwargs))
            started.set()
            return processes[-1]

        with patch.object(self.bundle.peripherals, 'rgb_frame',
                          side_effect=lambda card: (True, (time.monotonic(), image))), \
                patch.object(vision.subprocess, 'Popen', launch):
            aid = self.admit(30)
            self.bundle.action_response_sent(aid)
            self.assertTrue(started.wait(2))
            self.assertEqual(self.call('stop')['state'], 'idle')
        self.event(aid, 'cancelled')
        self.assertIsNotNone(processes[0].poll())
        self.assertFalse(list(self.videos.iterdir()))

    @unittest.skipUnless(shutil.which('ffmpeg'), 'needs ffmpeg with libx264')
    def test_frozen_frame_cannot_become_a_successful_recording(self):
        image = self.image()
        frame = None

        def frozen(camera):
            nonlocal frame
            if frame is None and threading.current_thread() is not threading.main_thread():
                frame = (time.monotonic(), image)
            return True, frame

        with patch.object(self.bundle.peripherals, 'rgb_frame', frozen):
            aid = self.admit()
            self.bundle.action_response_sent(aid)
            self.assertEqual(self.event(aid, 'error')['code'], 'CAMERA_UNAVAILABLE')
        self.assertFalse(list(self.videos.iterdir()))

    @staticmethod
    def image():
        return subprocess.check_output([
            'ffmpeg', '-nostdin', '-loglevel', 'error', '-f', 'lavfi', '-i', 'testsrc2=size=320x240',
            '-frames:v', '1', '-f', 'mjpeg', 'pipe:1'], timeout=5)
