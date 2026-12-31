"""PR519-inspired source/receipt clock, stale-cache and camera honesty contracts."""
import asyncio
from types import SimpleNamespace as Obj
from unittest.mock import Mock, patch
import unittest

from telemetry import source_timing, camera_timing, check_receipt_age
from external_ros import SnapshotBackend
from cards import LocoStatePlugin
from device import ImuSensorPlugin, CameraPlugin
from test_adapters import MappingWorker


def _ros_odom(**fields):
    return {'source': 'ros-adapter', 'header': {'frame_id': 'odom'}, 'child_frame_id': 'base_link',
            'pose': {'pose': {'orientation': {'x': 0., 'y': 0., 'z': 0., 'w': 1.}}},
            'twist': {'twist': {'linear': {'x': .3, 'y': 0.}, 'angular': {'z': 0.}}},
            **fields}


class TimingTests(unittest.TestCase):
    def test_source_skew_is_not_transport_age_and_polling_cannot_renew_it(self):
        source = 1_777_334_109_142_199_520
        receipt = 1_798_437_852_946_043_409
        t = source_timing({'source_stamp_ns': source}, receipt, receipt_monotonic_s=100.)
        self.assertEqual('source_offset_large', t['clock_status'])
        self.assertEqual(21_103_743_804, t['stamp_skew_ms'])
        self.assertEqual(source, t['stamp_ns'])
        self.assertFalse(t['clock_mapping']['verified'])
        with patch('telemetry.time.monotonic', return_value=100.5):
            check_receipt_age(t, max_age_s=.5)
        cached = source_timing({'timing': t}, receipt + 10**9, receipt_monotonic_s=101.)
        self.assertEqual(t, cached)
        for now in (99., 100.501):
            with patch('telemetry.time.monotonic', return_value=now):
                with self.assertRaisesRegex(ValueError, 'sensor_receipt_stale_or_future'):
                    check_receipt_age(cached, max_age_s=.5)

    def test_no_source_clock_or_close_stamp_does_not_prove_synchronisation(self):
        self.assertEqual('receipt_only', source_timing({}, 10)['clock_status'])
        timing = source_timing({'source_stamp_ns': 999_000_000}, 1_000_000_000)
        self.assertEqual('source_unverified', timing['clock_status'])
        with patch('telemetry.time.time_ns', return_value=1_600_000_000):
            with self.assertRaisesRegex(ValueError, 'stale_or_future'):
                check_receipt_age(timing, max_age_s=.5)
        with self.assertRaisesRegex(ValueError, 'receipt_invalid'):
            check_receipt_age({'receipt_monotonic_s': float('nan')}, max_age_s=.5)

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
        import time
        now = time.time_ns()
        backend.receive('odom', _ros_odom(header={'stamp': {'sec': now // 10**9, 'nanosec': now % 10**9},
                                                  'frame_id': 'odom'}))
        backend.receive('pose', {'header': {'stamp': {'sec': 90, 'nanosec': 20}, 'frame_id': 'map'},
                                'pose': {'position': {'x': 4}}})
        raw = asyncio.run(backend.dispatch('chassis.odometry', {}))
        card = LocoStatePlugin({}, 'test', MappingWorker({'chassis.odometry': raw}), None)
        result = card._read()
        self.assertEqual(now // 1_000_000, result['stamp_ms'])
        self.assertEqual('robot', result['vendor']['stamp_source'])
        self.assertEqual(now, result['vendor']['timing']['source_stamp_ns'])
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

    def test_unverified_ros_never_renews_stale_samples_at_skew_boundary(self):
        receipt = 1_798_192_800_000
        worker = MappingWorker({})
        card = LocoStatePlugin({}, 'test', worker, None)
        with patch('cards.time') as clock:
            for seq, offset in enumerate((-2001, -2000, -1900, -501, -500, -376, -375, -1, 0, 1, 500, 501, 2000, 2001)):
                with self.subTest(source_minus_receipt_ms=offset):
                    source_ns = (receipt + offset) * 1_000_000
                    timing = source_timing({'source_stamp_ns': source_ns},
                                           receipt * 1_000_000, receipt_monotonic_s=10.)
                    worker.replies['chassis.odometry'] = _ros_odom(timestamp=seq, timing=timing)
                    clock.time_ns.return_value = (receipt + 125) * 1_000_000
                    clock.monotonic.return_value = 10.125
                    if not -375 <= offset <= 0:
                        with self.assertRaisesRegex(ValueError, 'odom_stale_or_future|odom_clock_unavailable'):
                            card._read()
                    else:
                        card._last = sample = card._read()
                        self.assertEqual(receipt + offset, sample['stamp_ms'])
                        self.assertEqual('robot', sample['vendor']['stamp_source'])
                        self.assertEqual(-offset, sample['vendor']['stamp_skew_ms'])
                        self.assertEqual(source_ns, sample['vendor']['timing']['source_stamp_ns'])
                        self.assertFalse(sample['vendor']['timing']['clock_mapping']['verified'])
                    self.assertIsNone(card._read())

    def test_source_older_than_budget_before_rounding_to_ms_is_rejected(self):
        receipt = 1_798_192_800_000_000_001
        timing = source_timing({'source_stamp_ns': receipt - 500_000_001}, receipt, receipt_monotonic_s=10.)
        card = LocoStatePlugin({}, 'test', MappingWorker({'chassis.odometry': _ros_odom(timing=timing)}), None)
        with patch('cards.time') as clock:
            clock.time_ns.return_value = receipt
            clock.monotonic.return_value = 10.
            with self.assertRaisesRegex(ValueError, 'odom_stale_or_future'):
                card._read()

    def test_ros_odom_clock_offset_never_renews_old_receipt_at_publish(self):
        receipt = 1_798_192_800_000
        timing = source_timing({'source_stamp_ns': receipt * 1_000_000},
                               receipt * 1_000_000, receipt_monotonic_s=10.)
        worker = MappingWorker({'chassis.odometry': _ros_odom(timing=timing)})
        card = LocoStatePlugin({}, 'test', worker, None)
        card._publisher = Mock()
        with patch('cards.time') as clock, patch('device._JsonSensorPlugin._make_message'):
            clock.time_ns.return_value = (receipt + 500) * 1_000_000
            clock.monotonic.return_value = 10.5
            sample = card._read()
            card._publish_payload(sample)
            for wall_age_ms, monotonic_age_s in ((501, .5), (500, .501), (-1, .1), (100, -.01)):
                with self.subTest(wall_ms=wall_age_ms, mono_s=monotonic_age_s):
                    clock.time_ns.return_value = (receipt + wall_age_ms) * 1_000_000
                    clock.monotonic.return_value = 10. + monotonic_age_s
                    with self.assertRaisesRegex(ValueError, 'odom_stale_or_future'):
                        card._publish_payload(sample)
            card._publisher.publish.assert_called_once()

    def test_ros_odom_verified_clock_still_rejects_stale_and_future_measurements(self):
        receipt = 1_798_192_800_000
        with patch('cards.time') as clock:
            clock.time_ns.return_value = receipt * 1_000_000
            clock.monotonic.return_value = 10.
            for age in (35, 501, -1, 2001, -2001):
                with self.subTest(age_ms=age):
                    timing = source_timing({'source_stamp_ns': (receipt - age) * 1_000_000},
                                           receipt * 1_000_000, receipt_monotonic_s=10.)
                    timing['clock_mapping'] = {'verified': True}
                    worker = MappingWorker({'chassis.odometry': _ros_odom(timing=timing)})
                    card = LocoStatePlugin({}, 'test', worker, None)
                    if age == 35:
                        sample = card._read()
                        self.assertEqual('robot', sample['vendor']['stamp_source'])
                        self.assertEqual(receipt - age, sample['stamp_ms'])
                    else:
                        with self.assertRaisesRegex(ValueError, 'odom_stale_or_future'):
                            card._read()

    def test_odom_clock_fallback_keeps_policy_and_discovery_snapshots_intact(self):
        from common.odom import parse_interface
        worker = MappingWorker({})
        card = LocoStatePlugin({}, 'test', worker, None)
        initial = card.get_tool()['odom_interface']
        self.assertEqual({'preferred': 'robot', 'fallback': 'received', 'max_skew_ms': 2000,
                          'unverified_ros': 'source_or_relative_delay', 'max_age_ms': 500},
                         initial['vendor']['stamp_policy'])
        with patch('cards.time') as clock:
            clock.monotonic.return_value = 10.
            receipt = 1_798_192_800_000
            for offset, source in ((30, 'robot'), (3000, 'received'), (50, 'robot')):
                receipt += 100
                clock.time_ns.return_value = receipt * 1_000_000
                raw = {'source_stamp_ns': (receipt - offset) * 1_000_000}
                raw['timing'] = source_timing(raw, clock.time_ns())
                worker.replies['chassis.odometry'] = raw
                card._last = sample = card._read()
                info = card.dispatch('info', {})
                iface = info['odom_interface']
                self.assertEqual(source, parse_interface(iface).timing['stamp_source'])
                self.assertEqual(source, info['odom_clock']['stamp_source'])
                self.assertEqual(source, sample['vendor']['stamp_source'])
                self.assertEqual(receipt - offset if source == 'robot' else receipt, sample['stamp_ms'])
                self.assertEqual(dict(initial, timing={'stamp_source': source}), iface)
                self.assertEqual(iface, card.get_tool()['odom_interface'])
                iface['vendor']['stamp_policy'].clear()
                iface['provides'].clear()
        self.assertEqual({'stamp_source': 'received'}, initial['timing'])
        self.assertEqual(initial['vendor'], card.get_tool()['odom_interface']['vendor'])

    def test_odom_rejects_unknown_clock_in_discovery_and_info_without_mutating_contract(self):
        from common.odom import OdomError
        card = LocoStatePlugin({}, 'test', MappingWorker({}), None)
        initial = card.get_tool()['odom_interface']
        card._last = {'vendor': {'stamp_source': 'unsupported_clock'}}
        with self.assertRaisesRegex(OdomError, r'timing\.stamp_source'):
            card.get_tool()
        info = card.dispatch('info', {})
        self.assertEqual('error', info['state'])
        self.assertIn('timing.stamp_source', info['error'])
        self.assertNotIn('odom_interface', info)
        card._last = {}
        self.assertEqual(initial, card.get_tool()['odom_interface'])
        self.assertEqual(initial, card.dispatch('info', {})['odom_interface'])

    def test_feedback_uses_latest_sample_after_preview_status_rpc(self):
        worker = Mock()
        card = LocoStatePlugin({}, 'test', worker, None)
        iface = card.get_tool()['odom_interface']
        self.assertEqual(iface, card._state()['odom_interface'])
        self.assertEqual('/test/state/odom', iface['topic'])
        self.assertEqual({'stamp_source': 'received'}, iface['timing'])
        with patch('cards.time') as clock:
            clock.monotonic.return_value = 1.
            first = 1_798_192_800_000_000_000
            clock.time_ns.return_value = first
            def call(method):
                if method == 'chassis.status':
                    clock.monotonic.return_value += .55
                    clock.time_ns.return_value += 550_000_000
                    return {}
                return _ros_odom(timing=source_timing({'source_stamp_ns': clock.time_ns()}, clock.time_ns(),
                                                     receipt_monotonic_s=clock.monotonic()))
            worker.call.side_effect = call
            self.assertEqual(first // 1_000_000 + 550, card._read()['stamp_ms'])

    def test_odom_info_expires_from_reader_receipt(self):
        start = 1_798_192_800_000_000_000
        raw = _ros_odom(timing=source_timing({'source_stamp_ns': start}, start, receipt_monotonic_s=10.))
        card = LocoStatePlugin({}, 'test', MappingWorker({'chassis.odometry': raw}), None)
        with patch('cards.time') as clock, patch('device.time', clock):
            clock.monotonic.return_value = 10.4
            clock.time_ns.return_value = start + 400_000_000
            card._running = True
            card._last = card._read()
            card._received_at = 10.4
            self.assertAlmostEqual(.4, card._state()['age_s'])
            clock.monotonic.return_value = 10.501
            self.assertEqual('stale', card._state()['state'])

    def test_delayed_status_cannot_renew_odom_even_if_wall_clock_stands_still(self):
        t = 1_798_192_800_000_000_000
        raw = _ros_odom(timestamp=1, timing=source_timing({'source_stamp_ns': t}, t, receipt_monotonic_s=10.))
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
            worker = MappingWorker({'chassis.odometry': _ros_odom(**meta)})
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


class OdomClockTests(unittest.TestCase):
    """Move two independent ROS clocks through the reader and the publishing card."""
    wall = 1_798_192_800_000

    def setUp(self):
        self.ms = 0
        self.reader = SnapshotBackend(clock=lambda: 10 + self.ms/1000)
        self.worker = MappingWorker({})
        self.card = LocoStatePlugin({}, 'test', self.worker, None)

    def receive(self, ms, *, skew=30_000, delay=0, scan=0, pose=None, wall_step=0):
        self.ms = ms
        def header(lag, name):
            sec, milli = divmod(self.wall + ms - skew - lag, 1000)
            return {'frame_id': name, 'stamp': {'sec': sec, 'nanosec': milli*10**6}}
        with patch('external_ros.time.time_ns', return_value=(self.wall+ms+wall_step)*10**6):
            for name, lag in (('scan', scan), ('pose', pose)):
                if lag is not None:
                    self.reader.receive(name, {'header': header(lag, name)})
            self.reader.receive('odom', _ros_odom(header=header(delay, 'odom')))
        raw = asyncio.run(self.reader.dispatch('chassis.odometry', {}))
        self.worker.replies['chassis.odometry'] = raw
        return raw

    def read(self, age=0, wall_step=0):
        with patch('cards.time') as clock:
            clock.monotonic.return_value = 10 + (self.ms+age)/1000
            clock.time_ns.return_value = (self.wall+self.ms+age+wall_step)*10**6
            return self.card._read()

    def test_clock_needs_progress_and_independent_reference(self):
        for ms in (0, 100, 200):
            self.receive(ms, scan=None)
            with self.assertRaisesRegex(ValueError, 'reference_unavailable'):
                self.read()
        for ms in (300, 315, 325):
            self.receive(ms)
            with self.assertRaisesRegex(ValueError, 'warming_up'):
                self.read()
        self.receive(400)
        self.assertEqual(self.wall+400, self.read()['stamp_ms'])
        self.reader.reset_subscriptions('odom')
        self.receive(500)
        with self.assertRaisesRegex(ValueError, 'warming_up'):
            self.read()

    def test_queue_delay_consumes_publication_budget_and_never_becomes_the_baseline(self):
        for ms in (0, 100, 200):
            self.receive(ms)
        self.receive(600, delay=300, scan=300)
        sample = self.read(199)
        self.assertEqual(self.wall+300, sample['stamp_ms'])
        timing = sample['vendor']['timing']
        self.assertEqual(300_000_000, timing['clock_mapping']['extra_delay_ns'])
        self.assertEqual(self.wall+600, timing['receipt_stamp_ns']//10**6)
        self.assertFalse(timing['clock_mapping']['verified'])
        # Wall time has stalled since receipt. The original monotonic clock
        # and the 300 ms already spent still expire this sample.
        with patch('cards.time') as clock:
            clock.time_ns.return_value = (self.wall+600)*10**6
            clock.monotonic.return_value = 10.801
            with self.assertRaisesRegex(ValueError, 'odom_stale_or_future'):
                self.card._check_odom_age(sample)
        for ms in (1000, 1100, 1200, 1300):
            self.receive(ms, delay=600, scan=600)
            with self.assertRaisesRegex(ValueError, 'odom_stale_or_future'):
                self.read()

    def test_partial_catchup_does_not_make_backlogged_streams_fresh(self):
        for ms in (0, 100, 200):
            self.receive(ms)
        self.receive(1200, delay=800, scan=800)
        for ms in (1300, 1400):
            self.receive(ms, delay=600, scan=600)
            with self.assertRaisesRegex(ValueError, 'warming_up'):
                self.read()
        self.receive(1500, delay=600, scan=600)
        with self.assertRaisesRegex(ValueError, 'odom_stale_or_future'):
            self.read()

    def test_conflicting_reference_must_not_be_discarded_in_favour_of_delayed_scan(self):
        for ms in (0, 100, 200, 900, 1000, 1100):
            self.receive(ms, delay=600, scan=600, pose=0)
            with self.assertRaisesRegex(ValueError, 'reference_conflict'):
                self.read()

    def test_near_two_second_skew_never_falls_back_to_a_fresh_receipt(self):
        for ms in (0, 100, 200, 300):
            self.receive(ms, skew=2001)
            with self.assertRaisesRegex(ValueError, 'odom_clock_unavailable'):
                self.read()

    def test_future_outlier_does_not_poison_the_next_good_sample(self):
        for ms in (0, 100, 200):
            self.receive(ms)
        good = self.read()
        outlier = self.receive(300, delay=-3_600_000)
        self.assertEqual(good['vendor']['timestamp'], outlier['timestamp'])
        self.assertIsNone(self.read())
        self.receive(400)
        self.assertEqual(self.wall+400, self.read()['stamp_ms'])

    def test_host_clock_step_needs_new_pairs(self):
        for ms in (0, 100, 200):
            self.receive(ms)
        for ms in (300, 400):
            self.receive(ms, wall_step=200)
            with self.assertRaisesRegex(ValueError, 'warming_up'):
                self.read(wall_step=200)
        self.receive(500, wall_step=200)
        self.assertEqual(self.wall+700, self.read(wall_step=200)['stamp_ms'])

    def test_missing_or_forged_mapping_cannot_refresh_odom(self):
        for ms in (0, 100, 200):
            raw = self.receive(ms)
        raw['timing']['clock_mapping']['offset_ns'] += 1
        with self.assertRaisesRegex(ValueError, 'odom_clock_unavailable'):
            self.read()
        self.worker.replies['chassis.odometry'] = _ros_odom(
            timing=source_timing({}, self.wall*10**6, receipt_monotonic_s=10.))
        with self.assertRaisesRegex(ValueError, 'odom_source_stamp_missing'):
            self.read()
