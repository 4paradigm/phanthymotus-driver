"""PR519-inspired source/receipt clock, stale-cache and camera honesty contracts."""
import asyncio
from types import SimpleNamespace as Obj
from unittest.mock import Mock, patch
import unittest

from telemetry import source_timing, camera_timing
from external_ros import SnapshotBackend
from cards import LocoStatePlugin
from device import ImuSensorPlugin, CameraPlugin
from test_adapters import MappingWorker


class TimingTests(unittest.TestCase):
    def test_source_time_is_not_replaced_with_poll_time(self):
        timing = source_timing({'header': {'stamp': {'sec': 100, 'nanosec': 123}, 'frame_id': 'imu'}}, 999)
        self.assertEqual(100_000_000_123, timing['stamp_ns'])
        self.assertEqual(999, timing['receipt_stamp_ns'])
        self.assertEqual('robot', timing['stamp_source'])
        self.assertFalse(timing['clock_mapping']['verified'])
        self.assertEqual(timing, source_timing({'timing': timing}, 1000))

    def test_unknown_sdk_units_are_never_guessed(self):
        timing, computation = camera_timing({'timestamp': 123456789})
        self.assertIsNone(timing['source_stamp_ns'])
        self.assertEqual('read_completion', timing['stamp_source'])
        self.assertFalse(computation['available'])
        capture, computation = camera_timing({'source_stamp_ns': 123456789})
        self.assertEqual(123456789, capture['stamp_ns'])
        self.assertTrue(computation['source_capture_available'])
        self.assertFalse(computation['available'])  # Still no measured geometry.

    def test_repeated_or_regressed_source_stamp_cannot_renew_freshness(self):
        clock = Mock(return_value=10)
        backend = SnapshotBackend(clock=clock)
        sample = {'header': {'stamp': {'sec': 100, 'nanosec': 10}}, 'twist': {}}
        backend.receive('odom', sample)
        first = backend.samples['odom']
        clock.return_value = 12
        backend.receive('odom', sample)
        backend.receive('odom', {'header': {'stamp': {'sec': 99, 'nanosec': 0}}})
        self.assertEqual(first, backend.samples['odom'])
        out = asyncio.run(backend.dispatch('chassis.odometry', {}))
        self.assertEqual('stale', out['source_state'])

    def test_pose_keeps_independent_time_and_never_replaces_navi_twist(self):
        backend = SnapshotBackend()
        backend.receive('odom', {'header': {'stamp': {'sec': 100, 'nanosec': 10}, 'frame_id': 'odom'},
                                'pose': {'pose': {}}, 'twist': {'twist': {'linear': {'x': .3}}}})
        backend.receive('pose', {'header': {'stamp': {'sec': 90, 'nanosec': 20}, 'frame_id': 'map'},
                                'pose': {'position': {'x': 4}}})
        raw = asyncio.run(backend.dispatch('chassis.odometry', {}))
        card = LocoStatePlugin({}, 'test', MappingWorker({'chassis.odometry': raw}), None)
        result = card._read()
        self.assertEqual(raw['timing']['receipt_stamp_ns'] // 1_000_000, result['stamp_ms'])
        self.assertEqual('received', result['vendor']['stamp_source'])
        self.assertEqual(100_000_000_010, result['vendor']['timing']['source_stamp_ns'])
        self.assertEqual('robot', card._display['odom_timing']['stamp_source'])
        self.assertEqual(90_000, card._display['timestamp_ms'])
        self.assertEqual(.3, result['twist'][0])
        self.assertEqual('map', card._display['frame_id'])

    def test_odom_uses_close_robot_time_and_rejects_expired_or_future_readings(self):
        receipt = 1_798_192_800_000
        with patch('cards.time') as clock:
            clock.time_ns.return_value = receipt * 1_000_000
            clock.monotonic.return_value = 10.
            for age_ms in (500, 501, -1, 20_869_892_689):
                with self.subTest(age_ms=age_ms):
                    raw = {'source_stamp_ns': (receipt-age_ms)*1_000_000}
                    raw['timing'] = source_timing(raw, receipt*1_000_000)
                    card = LocoStatePlugin({}, 'test', MappingWorker({'chassis.odometry': raw}), None)
                    if age_ms == 501 or age_ms < 0:
                        with self.assertRaisesRegex(ValueError, 'odom_stale_or_future'):
                            card._read()
                        continue
                    card._last = sample = card._read()
                    source = 'robot' if age_ms == 500 else 'received'
                    self.assertEqual(receipt-500 if source == 'robot' else receipt, sample['stamp_ms'])
                    self.assertEqual(age_ms, sample['vendor']['stamp_skew_ms'])
                    self.assertEqual(source, card._state()['odom_interface']['timing']['stamp_source'])
                    self.assertFalse(sample['vendor']['timing']['clock_mapping']['verified'])

    def test_delayed_status_cannot_renew_odom_even_if_wall_clock_stands_still(self):
        raw = {'source': 'ros-adapter', 'timestamp': 1,
               'timing': {**source_timing({}, 1_798_192_800_000_000_000), 'receipt_monotonic_s': 10.}}
        worker = Mock()
        card = LocoStatePlugin({}, 'test', worker, None)
        with patch('cards.time') as clock:
            clock.time_ns.return_value = raw['timing']['receipt_stamp_ns']
            clock.monotonic.return_value = 10.
            def call(method):
                if method == 'chassis.odometry':
                    return raw
                self.assertEqual('chassis.status', method)
                clock.monotonic.return_value += .501
                return {}
            worker.call.side_effect = call
            with self.assertRaisesRegex(ValueError, 'odom_stale_or_future'):
                card._read()
            self.assertIsNone(card._read())

    def test_cached_odom_without_original_receipt_is_not_retimestamped(self):
        for meta in ({}, {'timing': {}}, {'timing': {'receipt_stamp_ns': 0}}):
            worker = MappingWorker({'chassis.odometry': {'source': 'ros-adapter', **meta}})
            with self.subTest(meta=meta), self.assertRaisesRegex(ValueError, 'odom_reader_receipt'):
                LocoStatePlugin({}, 'test', worker, None)._read()

    def test_imu_display_is_capped_and_cached_source_is_not_republished(self):
        message = {'header': {'stamp': {'sec': 100, 'nanosec': 0}},
                   'angular_velocity': {'x': .1}, 'linear_acceleration': {'z': 9.8}}
        card = ImuSensorPlugin({'hz': 100}, 'test', MappingWorker({'imu.latest': {'measurement': message}}), None)
        self.assertEqual(30, card._hz)
        sample = card._read()
        self.assertEqual(100_000, sample['timestamp_ms'])
        self.assertFalse(sample['camera_imu_computation_available'])
        self.assertIsNone(card._read())

    def test_camera_keeps_numeric_capture_time_and_skips_cached_frame(self):
        import base64
        import sys
        class Header:
            def __init__(self): self.stamp = Obj(sec=0, nanosec=0)
        class Image:
            pass
        card = CameraPlugin({}, 'test', MappingWorker({}), None)
        card._publisher = Mock()
        frame = {'stream_id': 'rgb', 'source_stamp_ns': 123_000_000_456,
                 'width': 1, 'height': 1, 'step': 3, 'encoding': 'rgb8',
                 'frame_id': 'optical', 'data_b64': base64.b64encode(b'rgb').decode()}
        with patch.dict(sys.modules, {'std_msgs.msg': Obj(Header=Header),
                                     'sensor_msgs.msg': Obj(CompressedImage=Image)}), \
             patch.object(card, '_jpeg', return_value=b'jpeg') as encode:
            card._publish_frame(frame)
            card._publish_frame(frame)
        self.assertEqual(1, card._publisher.publish.call_count)
        encode.assert_called_once()
        message = card._publisher.publish.call_args.args[0]
        self.assertEqual((123, 456), (message.header.stamp.sec, message.header.stamp.nanosec))
        self.assertFalse(card._metadata['computation']['available'])
        self.assertEqual('robot', card._metadata['timing']['stamp_source'])
