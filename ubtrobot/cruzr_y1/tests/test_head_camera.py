"""Offline replay of the two 030 clocks. No device, DDS or network access."""
import json
import sys
import threading
import unittest
from types import SimpleNamespace as Obj
from unittest.mock import Mock, patch

from device import CameraPlugin, DepthCameraPlugin
from factory_ros import FactorySensors, Subscription
from head_calibration import HEAD_FRAME
from head_camera import HEAD_ID, MS, HeadTimeline
from telemetry import source_timing

SOURCE = 1777324167635670000
OFFSET = 21305201735000000
RAW = dict(header={'frame_id': HEAD_FRAME, 'stamp': {'sec': 1777321481, 'nanosec': 977783000}},
           width=640, height=360, k=[346.181, 0, 322.866, 0, 346.135, 180.64, 0, 0, 1],
           d=[.00529156, -.0444696, .000118237, .000207309, .0309481, 0, 0, 0])


def joint(ms, q, *, epoch=SOURCE):
    sec, ns = divmod(epoch + ms*MS, 10**9)
    return {'header': {'stamp': {'sec': sec, 'nanosec': ns}},
            'name': ['wrist', 'prismatic_joint'], 'position': [0., q]}


def feedback(timeline, first=-100, last=240, delay=0, q=.30):
    for ms in range(first, last + 1, 20):
        timeline.observe(joint(ms, q + ms*.0001), SOURCE+OFFSET+(ms+delay)*MS,
                         10 + (ms+delay)/1000)


def frame(ms=5, *, stream='depth', receipt=230):
    t = SOURCE + ms*MS
    return dict(frame_id=HEAD_FRAME, width=640, height=360, step=1280, source='factory_rosbridge',
                stream_id=stream, encoding='16UC1' if stream == 'depth' else 'YUY2',
                data_bytes=bytes(1280*360), camera_info_raw=RAW,
                timing=source_timing({'source_stamp_ns': t}, SOURCE+OFFSET+receipt*MS,
                                     receipt_monotonic_s=10+receipt/1000))


class HeadCameraTests(unittest.TestCase):
    def setUp(self):
        self.history = HeadTimeline()
        self.set_clock(250)
        feedback(self.history)
        self.events = []
        self.depth = self.sensor(DepthCameraPlugin)
        self.rgb = self.sensor(CameraPlugin)
        modules = patch.dict(sys.modules, {
            'std_msgs.msg': Obj(Header=lambda: Obj(stamp=Obj()), String=Obj),
            'sensor_msgs.msg': Obj(CompressedImage=Obj)})
        modules.start()
        self.addCleanup(modules.stop)

    def set_clock(self, ms):
        if not hasattr(self, 'now'):
            wall = patch('time.time_ns')
            mono = patch('time.monotonic')
            self.now, self.mono = wall.start(), mono.start()
            self.addCleanup(wall.stop)
            self.addCleanup(mono.stop)
        self.now.return_value = SOURCE + OFFSET + ms*MS
        self.mono.return_value = 10 + ms/1000

    def sensor(self, cls):
        sensor = cls({'camera_id': HEAD_ID}, 'nvidia_desktop', Mock(), None)
        sensor._running = True
        sensor._publisher = Mock()
        sensor._publisher.publish.side_effect = lambda img: self.events.append(('image', img))
        if cls is DepthCameraPlugin:
            sensor._head.publisher = Mock()
            sensor._head.publisher.publish.side_effect = lambda msg: self.events.append(
                ('mount', json.loads(msg.data)))
        return sensor

    def send(self, ms=5, sensor=None, **kwargs):
        raw = frame(ms, **kwargs)
        raw['head_sync'] = self.history.pair(SOURCE + ms*MS)
        (sensor or self.depth)._publish_frame(raw)

    def test_real_offset_and_interpolation_before_depth(self):
        self.send()
        self.assertEqual(['mount', 'image'], [t for t, _ in self.events])
        packet, msg = [obj for _, obj in self.events]
        stamp = msg.header.stamp
        self.assertEqual(packet['stamp_ns'], stamp.sec*10**9 + stamp.nanosec)
        self.assertEqual(SOURCE + OFFSET + 5*MS, packet['stamp_ns'])
        self.assertAlmostEqual(1.1773393863875268 + .0292 + .3005, packet['matrix'][2][3])
        state = self.depth._state()
        self.assertEqual('available', state['body_mount_status']['status'])
        self.assertEqual(SOURCE + 5*MS, state['metadata']['timing']['source_stamp_ns'])
        self.assertFalse(state['metadata']['timing']['clock_mapping']['verified'])
        info, = state['camera_info']
        self.assertAlmostEqual(240.64, info['K'][5])
        vendor = info['vendor']
        self.assertTrue(vendor['body_mount_required'])
        self.assertEqual('host_realtime', vendor['clock_reference']['timestamp_basis'])
        self.assertEqual('source_capture_mapped', vendor['timestamp_semantics'])
        mount = dict(vendor['body_mount'])
        self.assertEqual('/nvidia_desktop/camera/head/depth/body_mount', mount.pop('topic'))
        self.assertEqual('motus.camera_mount/1', mount['schema'])
        self.assertEqual('ground_projected', mount['origin'])
        self.assertEqual('body_from_camera', mount['transform_direction'])
        self.assertEqual(msg.header.frame_id, mount['child_frame'])
        self.assertFalse(mount['accuracy_validated'])
        self.assertEqual(mount, {k: packet[k] for k in mount})
        self.send()
        self.assertEqual(2, len(self.events))
        self.send(35, sensor=self.rgb, stream='color')
        rgb = self.events[-1][1].header.stamp
        self.assertEqual(30*MS, (rgb.sec-stamp.sec)*10**9+rgb.nanosec-stamp.nanosec)
        self.assertNotIn('body_mount', self.rgb._state()['camera_info'][0]['vendor'])

    def test_disconnect_fails_closed_then_reacquires_with_same_declaration(self):
        self.send()
        info = self.depth._state()['camera_info']
        self.history.reset()
        self.send(25)
        self.assertEqual('unavailable', self.events[-1][1]['status'])
        self.assertNotIn('matrix', self.events[-1][1])
        self.assertNotIn('previous_measurement', self.events[-1][1])
        self.assertEqual(1, self.depth._frames)
        feedback(self.history, first=60)
        self.send(45)
        self.assertEqual('capture_outside_lift_history', self.depth._last_error)
        self.send(105)
        self.assertEqual(2, self.depth._frames)
        self.assertEqual(info, self.depth._state()['camera_info'])
        self.history.reset()
        self.send(125, self.rgb, stream='color')
        self.rgb._publisher.publish.assert_not_called()
        self.assertIsNotNone(self.rgb.latest_rgb()[1])

    def test_exposure_stale_future_or_regressing_does_not_pass_as_recent(self):
        self.send(105)
        self.send(45)
        self.assertEqual('head_capture_clock_regression', self.depth._last_error)
        self.send(215, receipt=210)
        self.assertEqual('head_capture_stale_or_future', self.depth._last_error)
        feedback(self.history, first=260, last=660)
        self.set_clock(670)
        self.send(145, receipt=650)
        self.assertEqual('head_capture_stale_or_future', self.depth._last_error)
        self.assertEqual(1, self.depth._frames)
        self.send(505, receipt=650)
        self.assertEqual(2, self.depth._frames)

    def test_disconnect_changed_calibration_and_no_silent_clock_switch(self):
        self.send()
        old = self.depth._state()['camera_info']
        for ms, change in [(25, {'width': 640.}), (45, {'header': {}, 'frame_id': HEAD_FRAME})]:
            self.depth._publish_frame(dict(frame(ms), camera_info_raw={**RAW, **change}))
            self.assertEqual('camera_calibration_changed_restart_required', self.depth._last_error)
        self.assertEqual(1, self.depth._frames)
        self.assertEqual(old, self.depth._state()['camera_info'])
        self.assertEqual('unavailable', self.depth._state()['body_mount_status']['status'])

    def test_replays_missing_joint_gaps_and_clock_steps(self):
        self.assertIn('error', self.history.pair(None))
        self.history.observe(joint(240, .324), self.now.return_value, 10.25)
        self.set_clock(366)
        self.assertEqual('stale_lift_feedback', self.history.pair(SOURCE)['error'])
        self.set_clock(250)
        self.now.return_value += 60*MS
        self.assertEqual('host_clock_discontinuity', self.history.pair(SOURCE)['error'])
        self.set_clock(250)
        for msg in (joint(260, float('nan')), joint(260, .41),
                    dict(joint(260, .326), name=['wrist', 'elbow']), joint(-350, .3),
                    joint(360, .3), joint(260, .1)):
            with self.subTest(sample=msg):
                self.history.reset()
                feedback(self.history)
                self.history.observe(msg, SOURCE+OFFSET+260*MS, 10.26)
                self.assertIn('error', self.history.pair(SOURCE))

    def test_delay_is_not_silently_absorbed_as_clock_offset(self):
        feedback(self.history, first=260, last=1800, delay=70, q=.10)
        self.set_clock(1880)
        self.assertEqual('unstable_lift_clock', self.history.pair(SOURCE+1660*MS)['error'])

    def test_other_optics_and_wrist_never_get_030_mount(self):
        self.depth._publish_frame(dict(frame(), camera_info_raw=dict(RAW, d=[0.]*8)))
        self.assertNotIn('body_mount', self.depth._state()['camera_info'][0]['vendor'])
        self.depth._head.publisher.publish.assert_not_called()
        wrist = DepthCameraPlugin({'camera_id': 'camera-left-arm-rgbd'}, 'test', Mock(), None)
        self.assertIsNone(wrist._head)

    def test_publisher_failure_blocks_depth(self):
        self.depth._head.publisher.publish.side_effect = RuntimeError('transport')
        self.send()
        self.assertEqual('head_mount_publish_failed', self.depth._last_error)
        self.depth._publisher.publish.assert_not_called()

    def test_factory_lifecycle_does_not_borrow_the_joints_or_recording_stream(self):
        f = FactorySensors()
        self.addCleanup(f.close)
        with patch.object(Subscription, 'start', lambda self: self):
            f.start()
            joints = f.readers['joints', '']
            for stream in ['color', 'depth', 'record_color']:
                f.start(HEAD_ID, stream)
                r = f.readers[HEAD_ID, stream]
                r.latest, r.info, r.received = frame(stream=stream), RAW, 10.23
            f.read(HEAD_ID, 'record_color')
            f.read(HEAD_ID, 'color')
            self.assertIsNone(f.head_feedback)
            first = f.read(HEAD_ID, 'depth', head_sync=True)
            self.assertIn('error', first['head_sync'])
            reader = f.head_feedback
            feedback(reader.head_timeline)
            result = f.read(HEAD_ID, 'color', head_sync=True)
            self.assertAlmostEqual(.3005, result['head_sync']['lift_m'])
            self.assertIs(reader, f.head_feedback)
            f.stop(HEAD_ID, 'depth')
            self.assertFalse(reader.stop_event.is_set())
            f.stop(HEAD_ID, 'color')
            self.assertTrue(reader.stop_event.is_set())
            self.assertFalse(joints.stop_event.is_set())
            self.assertFalse(f.readers[HEAD_ID, 'record_color'].stop_event.is_set())

    def test_late_handshake_keeps_one_epoch_and_publishes_no_raw_stamp(self):
        self.depth._publish_frame(dict(frame(), camera_info_raw=None))
        self.assertEqual([], self.events)
        self.history.reset()
        self.send(15)
        self.assertEqual('unavailable', self.events[-1][1]['status'])
        before = self.depth._state()['camera_info'][0]['vendor']['body_mount']
        self.depth._publisher.publish.assert_not_called()
        feedback(self.history)
        self.send(25)
        after = self.depth._state()['camera_info'][0]['vendor']['body_mount']
        self.assertEqual(before, after)
        self.assertTrue(self.depth._calibration_ready.is_set())
        self.depth._head.reset()
        self.assertNotEqual(before['epoch'], self.depth._head.epoch)

    def test_one_late_joint_then_recovery(self):
        self.history.observe(joint(260, .326), SOURCE+OFFSET+320*MS, 10.32)
        self.set_clock(325)
        self.assertEqual('unstable_lift_clock', self.history.pair(SOURCE+120*MS)['error'])
        feedback(self.history, first=280, last=320, delay=50)
        self.history.observe(joint(340, .334), SOURCE+OFFSET+375*MS, 10.375)
        self.set_clock(380)
        pair = self.history.pair(SOURCE + 120*MS)
        self.assertEqual(OFFSET, pair['offset_ns'])
        self.assertAlmostEqual(.312, pair['lift_m'])

    def test_head_frame_just_ahead_of_joint_gets_real_bracket(self):
        f = FactorySensors()
        self.addCleanup(f.close)
        with patch.object(Subscription, 'start', lambda self: self):
            for stream in ('color', 'depth'):
                f.start(HEAD_ID, stream)
                reader = f.readers[HEAD_ID, stream]
                reader.latest = frame(245, stream=stream, receipt=248)
                reader.received, reader.info = 10.248, RAW
            f.read(HEAD_ID, 'color', head_sync=True)
        f.head_feedback.head_timeline = self.history
        wait = self.history._updated.wait

        def deliver_joint(timeout):
            self.assertEqual(.020, timeout)
            self.set_clock(260)
            # Allow scheduler slack in the test. The real wait must release
            # the condition so an independent feedback thread can update it.
            thread = threading.Thread(target=feedback, args=(self.history, 260, 260))
            thread.start()
            self.addCleanup(thread.join, 1)
            return wait(timeout=1)

        with patch.object(self.history._updated, 'wait', side_effect=deliver_joint) as waiting:
            for stream, sensor in [('color', self.rgb), ('depth', self.depth)]:
                sample = f.read(HEAD_ID, stream, head_sync=True)
                self.assertEqual([SOURCE+240*MS, SOURCE+260*MS], sample['head_sync']['bracket_ns'])
                self.assertAlmostEqual(.3245, sample['head_sync']['lift_m'])
                self.assertEqual(SOURCE+OFFSET+248*MS, sample['timing']['receipt_stamp_ns'])
                sensor._publish_frame(sample)
                stamp = self.events[-1][1].header.stamp
                self.assertEqual(SOURCE+OFFSET+245*MS, stamp.sec*10**9+stamp.nanosec)
            waiting.assert_called_once()
        self.assertEqual(['image', 'mount', 'image'], [kind for kind, _ in self.events])

    def test_head_wait_only_for_one_missing_sample_and_never_extrapolates(self):
        receipt = SOURCE + OFFSET + 249*MS
        with patch.object(self.history._updated, 'wait', return_value=False) as wait:
            self.assertIn('lift_m', self.history.pair(SOURCE+240*MS, receipt_ns=receipt))
            for ms, received in [(-120, receipt), (245, receipt-10*MS), (245, None),
                                 (261, SOURCE+OFFSET+262*MS)]:
                result = self.history.pair(SOURCE+ms*MS, receipt_ns=received)
                self.assertEqual({'error': 'capture_outside_lift_history'}, result)
            wait.assert_not_called()
            result = self.history.pair(SOURCE+245*MS, receipt_ns=receipt)
            self.assertEqual({'error': 'capture_outside_lift_history'}, result)
            wait.assert_called_once_with(.020)

    def test_head_wait_rechecks_feedback_after_notification(self):
        def disconnect(timeout):
            self.history.reset()
            return True

        with patch.object(self.history._updated, 'wait', side_effect=disconnect):
            pair = self.history.pair(SOURCE+245*MS, receipt_ns=SOURCE+OFFSET+249*MS)
        self.assertEqual({'error': 'lift_feedback_disconnected'}, pair)

    def test_late_wakeup_cannot_extend_joint_wait_budget(self):
        def late(timeout):
            self.set_clock(271)
            feedback(self.history, first=260, last=260)
            return True

        with patch.object(self.history._updated, 'wait', side_effect=late):
            pair = self.history.pair(SOURCE+245*MS, receipt_ns=SOURCE+OFFSET+249*MS)
        self.assertEqual({'error': 'capture_outside_lift_history'}, pair)

    def test_board_clock_reset_starts_a_new_calibration_session(self):
        f = FactorySensors()
        self.addCleanup(f.close)
        with patch.object(Subscription, 'start', lambda self: self):
            f.start(HEAD_ID, 'depth')
        r = f.readers[HEAD_ID, 'depth']
        r.latest, r.received, r.info = frame(), 10.23, RAW
        ws = Mock()
        r.convert = Mock(return_value=frame(-1000))
        ws.recv.return_value = json.dumps({'op': 'publish', 'topic': r.topics[0][0], 'msg': {}})
        ws.close.side_effect = r.stop_event.set
        with patch.dict(sys.modules, {'websocket': Obj(create_connection=Mock(return_value=ws))}):
            r._run()
        self.assertIsNone(r.latest)
        self.assertIsNone(r.info)
        self.assertEqual('ValueError', r.error)

    def test_camera_rpc_keeps_source_stamp_for_cache_deduplication(self):
        from native_backend import NativeBackend
        f = FactorySensors()
        self.addCleanup(f.close)
        backend = NativeBackend(Mock(), rpc=Mock(), factory=f)
        args = {'camera_id': HEAD_ID, 'stream_id': 'depth', 'head_sync': True}
        with patch.object(Subscription, 'start', lambda self: self):
            f.start(HEAD_ID, 'depth')
            reader = f.readers[HEAD_ID, 'depth']
            reader.latest, reader.received, reader.info = frame(), 10.23, RAW
            backend.call('camera.capture_frame', args)
            feedback(f.head_feedback.head_timeline)
            sample = backend.call('camera.capture_frame', args)
            self.assertEqual(SOURCE+5*MS, sample['head_sync']['source_stamp_ns'])
            args['after_stamp_ns'] = SOURCE+5*MS
            self.assertEqual({'frame_unchanged': True}, backend.call('camera.capture_frame', args))
