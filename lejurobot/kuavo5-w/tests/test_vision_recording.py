"""Recording admission, ACP delivery and real ffmpeg checks without ROS hardware."""
import os
import stat
import sys
import types
import struct
import subprocess
import tempfile
import threading
import time
import unittest
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from unittest.mock import MagicMock, patch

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
        self.events = []
        notify = patch.object(vision.archive, 'acp_notify', side_effect=lambda *args, **kw: self.events.append(args))
        notify.start()
        self.addCleanup(notify.stop)
        with patch.object(vision, 'ffmpeg_executable', return_value='/fake/ffmpeg'):
            self.make_bundle()

    def make_bundle(self):
        if hasattr(self, 'bundle'):
            self.bundle.close()
        self.bundle = driver.KuavoBundle({'host_runtime': {'enabled': False}}, 'test', FakeRos1(), FakeNode())
        self.bundle.dispatch('camera_head', {'action': 'start'})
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

    def simulated_frames(self, width=640):
        image = b'\xff\xd8\xff\xc0' + struct.pack('>HBHHB', 8, 8, 480, width, 0) + b'\xff\xd9'
        return patch.object(self.bundle.peripherals, 'rgb_frame',
                            side_effect=lambda card: (True, (time.monotonic(), image)))

    def test_reject_bad_arguments_camera_and_missing_encoder_before_admission(self):
        for value in (True, 0, 301, 2.5, '1'):
            self.assertEqual(self.call('record_video', duration_s=value)['code'], 'INVALID_DURATION')
        for camera in ('camera_depth', 'camera_right', '../foo'):
            self.assertEqual(self.call('record_video', camera=camera)['state'], 'error')
        with patch.object(vision, 'ffmpeg_executable', return_value=None):
            self.make_bundle()
            self.assertFalse(self.call('info')['encoder_available'])
            self.assertEqual(self.call('record_video')['code'], 'ENCODER_UNAVAILABLE')
        self.assertFalse(self.events)
        self.assertFalse(self.videos.exists())

    def test_wheel_encoder_without_a_path_entry_is_used_for_recording(self):
        executable = '/site/imageio_ffmpeg/binaries/ffmpeg'
        wheel = types.SimpleNamespace(get_ffmpeg_exe=lambda: executable)
        with patch.dict(sys.modules, imageio_ffmpeg=wheel), \
                patch('shutil.which', return_value=None) as lookup, \
                patch.object(vision.subprocess, 'Popen', side_effect=OSError('test launch failure')) as spawn:
            self.make_bundle()
            with self.simulated_frames():
                self.assertTrue(self.call('info')['encoder_available'])
                aid = self.admit()
                self.bundle.action_response_sent(aid)
                self.assertEqual(self.event(aid, 'error')['message'], 'test launch failure')
                self.assertEqual(spawn.call_args.args[0][0], executable)
                lookup.assert_not_called()

    def test_cached_encoder_keeps_requests_and_cancellation_out_of_resolver(self):
        with patch.object(vision, 'ffmpeg_executable', return_value='/fake/ffmpeg') as initial_probe:
            self.make_bundle()
            initial_probe.assert_called_once()
        release = threading.Event()

        def stalled_probe():
            release.wait(5)
            return '/fake/ffmpeg'

        with patch.object(vision, 'ffmpeg_executable', side_effect=stalled_probe) as resolve, \
                ThreadPoolExecutor(2) as pool:
            try:
                info = pool.submit(self.call, 'info').result(timeout=2)
                self.assertTrue(info['encoder_available'])
                reply = pool.submit(self.call, 'record_video', duration_s=300).result(timeout=2)
                self.assertEqual(reply['state'], 'queued')
                aid = reply['action_id']
                self.bundle.action_response_sent(aid)
                self.assertEqual(pool.submit(self.call, 'cancel').result(timeout=2)['state'], 'idle')
                self.event(aid, 'cancelled')
                self.assertEqual(pool.submit(self.call, 'stop').result(timeout=2), {'state': 'idle'})
                resolve.assert_not_called()
            finally:
                release.set()

    def test_odd_resolution_is_reported_without_starting_encoder(self):
        with self.simulated_frames(width=641), patch.object(vision.subprocess, 'Popen') as spawn:
            aid = self.admit()
            self.bundle.action_response_sent(aid)
            result = self.event(aid, 'error')
            self.assertEqual(result['code'], 'UNSUPPORTED_RESOLUTION')
            self.assertIn('641x480', result['message'])
            spawn.assert_not_called()
        self.assertFalse(list(self.videos.iterdir()))

    def test_fast_failure_waits_for_admission_and_busy_reply_cannot_release_it(self):
        with patch('shutil.disk_usage') as usage:
            usage.return_value.free = 0
            aid = self.admit()
            self.assertTrue(wait_until(lambda: self.call('info')['last_recording']))
            self.assertEqual(self.call('info')['active_recording']['action_id'], aid)
            busy = self.call('record_video')
            self.assertEqual(busy['code'], 'RECORD_IN_PROGRESS')
            self.assertNotIn('action_id', busy)
            self.bundle.action_response_sent(str(aid))  # An unmarked copy must not release the gate.
            self.assertFalse(self.events)
            self.bundle.action_response_sent(aid)
            self.assertEqual(self.event(aid, 'error')['code'], 'INSUFFICIENT_STORAGE')

    def test_cancel_and_stop_during_notification_preserve_the_finished_clip(self):
        entered, release = threading.Event(), threading.Event()
        plugin = next(p for p in self.bundle.plugins if p.PREFIX == 'vision_capture')

        def encode(session, source, output, limit, executable):
            Path(output).write_bytes(b'finished clip')

        def notify(*args, **kwargs):
            self.events.append(args)
            entered.set()
            release.wait(3)

        with patch.object(vision.archive, 'acp_notify', notify), patch.object(vision, '_encode', encode), \
                patch.object(plugin._recorder, '_join_timeout_s', .02):
            aid = self.admit()
            self.bundle.action_response_sent(aid)
            try:
                self.assertTrue(entered.wait(1))
                clip = Path(self.event(aid, 'completed')['file_path'])
                for action, state in [('cancel', 'ready'), ('stop', 'idle')]:
                    with self.subTest(action=action):
                        result = self.call(action)
                        self.assertEqual(result['state'], 'idle')
                        self.assertTrue(result['completion_pending'])
                        self.assertEqual(marked_strings(result), [])
                        info = self.call('info')
                        self.assertEqual(info['state'], state)
                        self.assertNotIn('stop_error', info)
                        self.assertEqual(info['last_recording']['action_id'], aid)
                        self.assertEqual(info['active_recording']['action_id'], aid)
                        self.assertEqual(info['active_recording']['phase'], 'notifying')
                        self.assertEqual(clip.read_bytes(), b'finished clip')
                        self.assertEqual(self.call('record_video')['code'],
                                         'RECORD_IN_PROGRESS' if action == 'cancel' else 'STOPPED')
                self.assertEqual(self.call('start'), {'state': 'ready'})
                self.assertEqual(self.call('record_video')['code'], 'RECORD_IN_PROGRESS')
            finally:
                release.set()
            self.assertTrue(wait_until(lambda: self.call('info')['active_recording'] is None))
            self.assertEqual(self.call('info')['last_recording']['status'], 'completed')
            self.assertEqual(len(self.events), 1)
        next_aid = self.admit()
        self.bundle.action_response_sent(next_aid)
        self.assertEqual(self.call('cancel')['state'], 'idle')

    def test_slot_released_between_join_timeout_and_phase_check_is_idle(self):
        plugin = next(p for p in self.bundle.plugins if p.PREFIX == 'vision_capture')
        with patch.object(plugin._recorder, 'stop', return_value=vision.archive.ok('stopping')):
            self.assertEqual(self.call('stop'), {'state': 'idle'})
            self.assertEqual(self.call('info')['state'], 'idle')

    def test_five_minute_disk_budget_matches_ffmpeg_limit(self):
        limit = vision._video_limit(300)
        self.assertEqual(limit, vision.MAX_VIDEO_BYTES)
        self.assertEqual(limit, 128 * 1024**2)
        required = vision.MIN_FREE_BYTES + limit
        with patch('shutil.disk_usage') as usage, self.simulated_frames(), \
                patch.object(vision.subprocess, 'Popen', side_effect=OSError('test launch failure')) as spawn:
            usage.return_value.free = required - 1
            aid = self.admit(300)
            self.bundle.action_response_sent(aid)
            self.assertEqual(self.event(aid, 'error')['code'], 'INSUFFICIENT_STORAGE')
            spawn.assert_not_called()
            self.assertEqual(self.call('cancel')['state'], 'idle')
            self.events.clear()
            usage.return_value.free = required
            aid = self.admit(300)
            self.bundle.action_response_sent(aid)
            self.assertEqual(self.event(aid, 'error')['message'], 'test launch failure')
            command = spawn.call_args.args[0]
            self.assertEqual(command[command.index('-fs') + 1], str(limit))
        self.assertFalse(list(self.videos.iterdir()))

    def test_encoder_backpressure_reports_camera_and_cleans_up(self):
        reader, writer = MagicMock(), MagicMock()
        writer.sendall.side_effect = vision.socket.timeout('timed out')
        with self.simulated_frames(), \
                patch.object(vision.socket, 'socketpair', return_value=(reader, writer)), \
                patch.object(vision.subprocess, 'Popen') as spawn:
            spawn.return_value.poll.return_value = None
            aid = self.admit()
            self.bundle.action_response_sent(aid)
            result = self.event(aid, 'error')
            self.assertEqual(result['code'], 'RECORD_FAILED')
            self.assertIn('camera_head', result['message'])
            self.assertIn('写入 FFmpeg 超时', result['message'])
            spawn.return_value.terminate.assert_called_once()
        self.assertFalse(list(self.videos.iterdir()))

    def test_exact_size_limit_requires_all_requested_frames(self):
        # FFmpeg can exit successfully even if -fs cut off the recording.
        def launch(command, **kwargs):
            Path(command[-1]).write_bytes(b'x' * size)
            process = MagicMock(returncode=0)
            process.communicate.return_value = (f'frame={frames}\nprogress=end\n'.encode(), None)
            return process

        cases = [(0, 1, 'error'), (9, 1, 'error'), (8, 0, 'error'), (8, 1, 'completed')]
        for size, frames, outcome in cases:
            with self.subTest(size=size, frames=frames), self.simulated_frames(), \
                    patch.object(vision, 'MAX_VIDEO_BYTES', 8), patch.object(vision, 'FPS', 1), \
                    patch.object(vision.socket, 'socketpair', return_value=(MagicMock(), MagicMock())), \
                    patch.object(vision.subprocess, 'Popen', launch), patch('builtins.print') as logged:
                aid = self.admit()
                self.bundle.action_response_sent(aid)
                result = self.event(aid, outcome)
                self.assertEqual(self.call('cancel')['state'], 'idle')
                logged.assert_called_once_with(
                    f'[vision_capture] action_id={aid} status={outcome} '
                    f'state={result.get("state", outcome)}', flush=True)
                self.assertEqual(vision.archive.acp_notify.call_args.kwargs['retries'], 2)
                self.events.clear()
                if outcome == 'completed':
                    self.assertEqual(result['size'], size)
                    self.assertEqual(Path(result['file_path']).stat().st_size, size)
                    channel_path = f"/channel/kuavo5w/videos/{result['filename']}"
                    self.assertEqual(result['channel_reply_path'], channel_path)
                    self.assertEqual(self.call('list')['files'][0]['channel_reply_path'], channel_path)
                else:
                    self.assertEqual(result['code'], 'RECORD_FAILED')
                    self.assertFalse(list(self.videos.iterdir()))

    def test_cancel_interrupts_first_frame_wait_and_removes_only_its_own_file(self):
        self.videos.mkdir(parents=True)
        older = self.videos / 'older.mp4'
        older.write_bytes(b'old')
        with patch('shutil.disk_usage') as usage:
            usage.return_value.free = vision.MIN_FREE_BYTES + vision.MAX_VIDEO_BYTES
            aid = self.admit(300)
            self.bundle.action_response_sent(aid)
            self.assertTrue(wait_until(lambda: len(list(self.videos.iterdir())) == 2))
        partial = next(path for path in self.videos.iterdir() if path.name.startswith('.recording-'))
        self.assertEqual(stat.S_IMODE(partial.stat().st_mode), 0o600)
        active = self.call('info')['active_recording']
        self.assertEqual(active['action_id'], aid)
        self.assertEqual(active['phase'], 'recording')
        self.assertEqual(self.call('record_video')['code'], 'RECORD_IN_PROGRESS')
        self.assertEqual([f['filename'] for f in self.call('list')['files']], [older.name])
        with patch('builtins.print') as logged:
            self.assertEqual(self.call('cancel')['state'], 'idle')
        logged.assert_called_once_with(
            f'[vision_capture] action_id={aid} status=cancelled state=cancelled', flush=True)
        self.assertEqual(self.event(aid, 'cancelled')['code'], 'RECORD_CANCELLED')
        self.assertEqual(list(self.videos.iterdir()), [older])
        self.assertEqual(older.read_bytes(), b'old')
        self.assertEqual(self.call('info')['state'], 'ready')

    def test_shutdown_drains_recording_even_if_encoder_writes_after_stop(self):
        writing = threading.Event()

        def encode(session, source, output, limit, executable):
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

    def test_stop_timeout_does_not_wait_for_the_cleanup_lock_again(self):
        plugin = next(p for p in self.bundle.plugins if p.PREFIX == 'vision_capture')
        encoding, cleaning, release = threading.Event(), threading.Event(), threading.Event()
        photo_started, photo_waiting = threading.Event(), threading.Event()
        remove = vision.archive.remove_partial

        def encode(session, source, output, limit, executable):
            encoding.set()
            session.cancel_event.wait(3)

        def blocked_cleanup(path):
            cleaning.set()
            release.wait(3)
            return remove(path)

        def finish_photo():
            # A concurrent photo publishes its result under the slot lock.
            with plugin._photo:
                photo_started.set()
                self.assertTrue(cleaning.wait(2))
                photo_waiting.set()
                with plugin._recorder.lock:
                    pass

        with patch.object(vision, '_encode', encode), \
                patch.object(vision.archive, 'remove_partial', blocked_cleanup), \
                patch.object(plugin._recorder, '_join_timeout_s', .1), ThreadPoolExecutor(2) as pool:
            aid = self.admit()
            self.bundle.action_response_sent(aid)
            self.assertTrue(encoding.wait(1))
            photo = pool.submit(finish_photo)
            try:
                self.assertTrue(photo_started.wait(1))
                stopping = pool.submit(self.call, 'stop')
                self.assertTrue(photo_waiting.wait(1))
                result = stopping.result(timeout=1)
                self.assertFalse(photo.done())
                self.assertEqual(result['state'], 'error')
                self.assertEqual(result['code'], 'RECORD_STOP_TIMEOUT')
            finally:
                release.set()
                photo.result(timeout=2)
        self.event(aid, 'cancelled')
        self.assertEqual(self.call('start'), {'state': 'ready'})
        self.assertNotIn('stop_error', self.call('info'))
        self.assertFalse(list(self.videos.iterdir()))

    def test_stop_timeout_blocks_restart_until_the_old_thread_exits(self):
        plugin = next(p for p in self.bundle.plugins if p.PREFIX == 'vision_capture')
        for action in ('stop', 'cancel'):
            with self.subTest(action=action):
                entered, release = threading.Event(), threading.Event()

                def encode(session, source, output, limit, executable):
                    entered.set()
                    release.wait(3)
                    Path(output).write_bytes(b'late output')

                join_timeout = plugin._recorder._join_timeout_s
                try:
                    with patch.object(vision, '_encode', encode):
                        aid = self.admit()
                        self.bundle.action_response_sent(aid)
                        self.assertTrue(entered.wait(1))
                        before = self.call('info')
                        plugin._recorder._join_timeout_s = .02
                        result = self.call(action)
                        self.assertEqual(result['state'], 'error')
                        self.assertEqual(result['code'], 'RECORD_STOP_TIMEOUT')
                        info = self.call('info')
                        self.assertIs(info['ok'], True)
                        self.assertEqual(info['state'], 'idle')
                        self.assertEqual(info['stop_error'], {'code': result['code'], 'message': result['message']})
                        self.assertNotIn('code', info)
                        self.assertNotIn('message', info)
                        self.assertEqual(info['active_recording']['action_id'], aid)
                        for key in ('cameras', 'output_dir', 'encoder_available', 'last_capture', 'last_recording'):
                            self.assertEqual(info[key], before[key])
                        self.assertEqual(self.call('start'), result)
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
                info = self.call('info')
                self.assertEqual(info['state'], 'ready')
                self.assertNotIn('stop_error', info)
                self.events.clear()

    @unittest.skipUnless(vision.ffmpeg_executable(), 'needs ffmpeg with libx264')
    def test_real_encoder_and_decode(self):
        self.make_bundle()
        image = self.image()
        publish = vision.archive.publish_file

        def publish_readable_clip(temporary, destination):
            self.assertEqual(stat.S_IMODE(os.stat(temporary).st_mode), 0o644)
            publish(temporary, destination)

        with patch.object(self.bundle.peripherals, 'rgb_frame',
                          side_effect=lambda card: (True, (time.monotonic(), image))), \
                patch.object(vision.archive, 'publish_file', publish_readable_clip):
            aid = self.admit()
            self.bundle.action_response_sent(aid)
            result = self.event(aid, 'completed')
        path = self.videos / result['filename']
        self.assertEqual(stat.S_IMODE(path.stat().st_mode), 0o644)
        self.assertEqual(result['channel_reply_path'], f'/channel/kuavo5w/videos/{path.name}')
        self.assertEqual(result['size'], path.stat().st_size)
        info = self.call('info')
        self.assertNotIn('stop_error', info)
        self.assertEqual(info['last_recording']['result'], result)
        self.assertEqual(self.call('list')['files'][0]['path'], str(path))
        self.assertEqual(self.call('list')['files'][0]['channel_reply_path'], result['channel_reply_path'])
        decoded = subprocess.check_output([
            vision.ffmpeg_executable(), '-nostdin', '-loglevel', 'error', '-xerror', '-i', str(path),
            '-f', 'framemd5', 'pipe:1'], timeout=5)
        self.assertEqual(len([line for line in decoded.splitlines() if not line.startswith(b'#')]), vision.FPS)
        self.assertEqual(self.call('delete', name=path.name)['state'], 'deleted')
        self.assertFalse(list(self.videos.iterdir()))

    def test_permission_failure_does_not_publish_or_leave_a_partial_clip(self):
        def encode(session, source, output, limit, executable):
            Path(output).write_bytes(b'finished clip')

        with patch.object(vision, '_encode', encode), \
                patch.object(vision.os, 'fchmod', side_effect=PermissionError('test chmod failure')), \
                patch.object(vision.archive, 'publish_file') as publish:
            aid = self.admit()
            self.bundle.action_response_sent(aid)
            result = self.event(aid, 'error')
            self.assertEqual(result['code'], 'RECORD_FAILED')
            self.assertIn('test chmod failure', result['message'])
            publish.assert_not_called()
        self.assertFalse(list(self.videos.iterdir()))

    @unittest.skipUnless(vision.ffmpeg_executable(), 'needs ffmpeg with libx264')
    def test_stop_during_encoding_reaps_ffmpeg_and_does_not_publish(self):
        self.make_bundle()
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

    @unittest.skipUnless(vision.ffmpeg_executable(), 'needs ffmpeg with libx264')
    def test_frozen_frame_cannot_become_a_successful_recording(self):
        self.make_bundle()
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
            vision.ffmpeg_executable(), '-nostdin', '-loglevel', 'error', '-f', 'lavfi', '-i', 'testsrc2=size=320x240',
            '-frames:v', '1', '-f', 'mjpeg', 'pipe:1'], timeout=5)
