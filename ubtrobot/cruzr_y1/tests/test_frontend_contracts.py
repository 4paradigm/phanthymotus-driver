"""Wire formats expected by Agent Core (matching kuavo5-w's preview ports)."""
import json
import math
from pathlib import Path
import struct
import sys
from types import SimpleNamespace as Obj
import unittest
from unittest.mock import Mock, patch

from cards import LocoStatePlugin
from device import ImuSensorPlugin, LidarSensorPlugin, build_plugins
from test_adapters import MappingWorker


class Message:
    def __init__(self):
        self.header = Obj(stamp=Obj(sec=0, nanosec=0), frame_id='')
        self.data = None


class FrontendContracts(unittest.TestCase):
    def laser_card(self, **config):
        messages = patch.dict(sys.modules, {
            'std_msgs.msg': Obj(Header=lambda: Obj(stamp=Obj(sec=0, nanosec=0)),
                                String=Message, UInt8MultiArray=Message),
            'sensor_msgs.msg': Obj(LaserScan=Message),
        })
        messages.start()
        self.addCleanup(messages.stop)
        card = LidarSensorPlugin(config, 'test', MappingWorker({}), None)
        card._publisher, card._json_publisher, card._points_publisher = Mock(), Mock(), Mock()
        # Approximate factory base_link <- laser transform observed on Y1.
        mount = {'parent': 'base_link', 'child': 'laser', 'source': '/tf_static',
                 'x': .24392, 'y': -.00658, 'z': 0., 'yaw': -1.55034644762}
        scan = {'frame_id': 'laser', 'angle_min': 0., 'angle_increment': math.pi/2,
                'range_min': .05, 'range_max': 50., 'ranges': [1., .1, None, math.inf, 0.],
                'mount_to_base': mount}
        return card, scan

    def test_laser_matches_kuavo_pointcloud_envelope_and_raw_json(self):
        card, scan = self.laser_card()
        outputs = card.get_tool()['topic_out']
        self.assertEqual(['sensor/pointcloud', 'data/json'], [item['format'] for item in outputs])
        self.assertEqual('/test/state/laser_scan/points', outputs[0]['topic'])
        # Core reads this at startup, before the first scan. Do not transform twice.
        interface = card.dispatch('info', {})['scan_interface']
        self.assertEqual(interface, card.get_tool()['scan_interface'])
        self.assertEqual('motus.scan/1', interface['schema'])
        self.assertEqual('base_link', interface['frame_id'])
        self.assertEqual(outputs[0]['topic'], interface['points_topic'])
        self.assertEqual(10., interface['rate_hz'])
        self.assertEqual({'x': 0., 'y': 0., 'yaw': 0., 'source': 'chassis_sdk'},
                         interface['mount_to_base'])
        self.assertNotIn('self_filter_box', interface)
        card._publish(scan)
        native = card._publisher.publish.call_args.args[0]
        self.assertEqual('laser', native.header.frame_id)
        self.assertEqual([1., .1, math.inf, math.inf, 0.], native.ranges)
        self.assertEqual(math.pi/2, native.angle_increment)
        raw = json.loads(card._json_publisher.publish.call_args.args[0].data)
        self.assertEqual([1., .1, None, None, None], raw['ranges'])
        self.assertEqual('laser', raw['frame_id'])
        self.assertEqual(math.pi/2, raw['angle_increment'])
        wire = bytes(card._points_publisher.publish.call_args.args[0].data)
        self.assertEqual((16, 2), struct.unpack_from('<II', wire))
        self.assertEqual(40, len(wire))
        # The zero-angle ray looks right. A return only 10 cm ahead of the
        # scanner along +laser_y must still reach Navi in front of the chassis.
        right, front = struct.iter_unpack('<ffff', wire[8:])
        self.assertAlmostEqual(.26436845, right[0], places=6)
        self.assertAlmostEqual(-1.00637091, right[1], places=6)
        self.assertAlmostEqual(.34389909, front[0], places=6)
        self.assertAlmostEqual(-.00453515, front[1], places=6)
        for point in (right, front):
            self.assertEqual((0., 0.), point[2:])
        info = card.dispatch('info', {})
        self.assertEqual(interface, info['scan_interface'])
        self.assertEqual('base_link', info['latest']['points_frame_id'])
        self.assertEqual(scan['mount_to_base'], info['latest']['mount_to_base'])
        self.assertEqual(outputs, card._state()['topic_out'])
        self.assertEqual(1, card._publisher.publish.call_count)

    def test_laser_startup_contract_does_not_substitute_for_factory_data(self):
        card, scan = self.laser_card(hz=8.)
        with patch.object(card, '_ensure_ros'), patch('device.threading.Thread'):
            card.start()
        self.addCleanup(card.stop)
        info = card.dispatch('info', {})
        interface = info['scan_interface']
        self.assertEqual(8., interface['rate_hz'])
        self.assertEqual('loading', info['state'])
        self.assertFalse(info['latest'])
        self.assertEqual(0, info['clouds_published'])
        del scan['mount_to_base']
        card._publish(scan)
        info = card.dispatch('info', {})
        self.assertEqual('lidar_tf_unavailable', info['message'])
        self.assertIsNone(info['latest']['mount_to_base'])
        self.assertIsNone(info['latest']['points_frame_id'])
        card._points_publisher.publish.assert_not_called()

        native = {'parent': 'base_link', 'child': 'base_link', 'source': 'identity',
                  'x': 0., 'y': 0., 'z': 0., 'yaw': 0.}
        card._publish(dict(scan, frame_id='base_link', header={'frame_id': 'base_link'},
                           mount_to_base=native))
        info = card.dispatch('info', {})
        self.assertEqual(interface, info['scan_interface'])
        self.assertEqual(native, info['latest']['mount_to_base'])
        self.assertEqual(1, info['clouds_published'])
        wire = bytes(card._points_publisher.publish.call_args.args[0].data)
        self.assertEqual((1., 0., 0., 0.), struct.unpack_from('<ffff', wire, 8))

    def test_laser_invalid_mount_preserves_raw_and_recovers_without_reusing_old_mount(self):
        card, scan = self.laser_card()
        mount = scan['mount_to_base']
        card._publish(scan)
        invalid = (None, dict(mount, child='other'), dict(mount, parent='map'),
                   dict(mount, yaw=math.nan), dict(mount, x=math.inf))
        for bad in invalid:
            with self.subTest(mount=bad):
                sample = dict(scan)
                if bad is None:
                    del sample['mount_to_base']
                else:
                    sample['mount_to_base'] = bad
                card._publish(sample)
                self.assertTrue(card.dispatch('info', {}).get('message'))
                self.assertEqual(1, card._points_publisher.publish.call_count)
        self.assertEqual(1 + len(invalid), card._publisher.publish.call_count)
        self.assertEqual(1 + len(invalid), card._json_publisher.publish.call_count)
        changed = dict(mount, x=.25, y=0., yaw=0., source='/tf')
        card._publish(dict(scan, mount_to_base=changed))
        info = card.dispatch('info', {})
        self.assertEqual(changed, info['latest']['mount_to_base'])
        self.assertEqual(0., info['scan_interface']['mount_to_base']['x'])
        self.assertEqual(2, card._points_publisher.publish.call_count)
        wire = bytes(card._points_publisher.publish.call_args.args[0].data)
        self.assertEqual((1.25, 0., 0., 0.), struct.unpack_from('<ffff', wire, 8))
        self.assertFalse(card.dispatch('info', {}).get('message'))

    def test_missing_laser_frame_is_reported_without_guessing_tf_and_recovers(self):
        card, scan = self.laser_card(self_filter_enabled=True)
        card._publish(scan)
        missing = dict(scan, mount_error='lidar_scan_frame_unknown')
        del missing['frame_id'], missing['mount_to_base']
        for count, data in enumerate((missing, dict(missing, frame_id='  '), dict(missing, frame_id=None)), 2):
            card._publish(data)
            info = card.dispatch('info', {})
            self.assertEqual('lidar_scan_frame_missing', info['native_topic']['frame_id_error'])
            self.assertEqual('lidar_scan_frame_unknown', info['message'])
            self.assertIsNone(info['latest']['points_frame_id'])
            self.assertEqual(1, info['scans_published'])
            card._publisher.publish.assert_called_once()
            card._points_publisher.publish.assert_called_once()
            self.assertEqual(count, card._json_publisher.publish.call_count)
            self.assertEqual('', json.loads(card._json_publisher.publish.call_args.args[0].data)['frame_id'])
        card._publish(scan)
        recovered = card.dispatch('info', {})
        self.assertNotIn('frame_id_error', recovered['native_topic'])
        self.assertEqual(2, recovered['scans_published'])
        self.assertEqual('laser', card._publisher.publish.call_args.args[0].header.frame_id)
        self.assertEqual('base_link', recovered['latest']['points_frame_id'])
        self.assertEqual(2, recovered['clouds_published'])

    def test_bad_scan_rejected_without_publishing_native_or_preview(self):
        card = LidarSensorPlugin({}, 'test', MappingWorker({}), None)
        for bad in ({}, {'ranges': [1], 'angle_increment': 0}):
            with self.assertRaises(ValueError):
                card.scan_payload(bad)

    def test_laser_rejects_missing_or_invalid_ranges_before_any_publish_and_recovers(self):
        card, scan = self.laser_card()
        missing = dict(scan)
        del missing['ranges']
        publishers = (card._points_publisher, card._publisher, card._json_publisher)
        for bad in (missing, dict(scan, ranges=[]), dict(scan, ranges=tuple(scan['ranges']))):
            with self.subTest(ranges=bad.get('ranges', 'missing')):
                with self.assertRaisesRegex(ValueError, '^lidar_scan_invalid$'):
                    card._publish(bad)
                for publisher in publishers:
                    publisher.publish.assert_not_called()
        card._publish(scan)
        for publisher in publishers:
            publisher.publish.assert_called_once()

    def test_laser_all_invalid_returns_do_not_publish_a_clear_cloud(self):
        card, scan = self.laser_card()
        card._publish(dict(scan, ranges=[None, 0., .049, 51., math.inf]))
        card._points_publisher.publish.assert_not_called()
        self.assertEqual('lidar_no_valid_returns', card.dispatch('info', {})['message'])
        card._publish(scan)
        self.assertEqual(1, card.dispatch('info', {})['clouds_published'])

    def y1_laser(self, returns, **config):
        # Use the ROS float32 geometry, including invalid rays before each hit.
        def f32(value):
            return struct.unpack('<f', struct.pack('<f', value))[0]

        card, scan = self.laser_card(**config)
        ranges = [None] * 2000
        for i, distance in returns.items():
            ranges[i] = f32(distance)
        scan.update(ranges=ranges, angle_min=f32(-math.pi),
                    angle_increment=f32(math.tau / 2000), range_min=f32(.2), range_max=14.)
        return card, scan

    def test_y1_config_masks_only_the_base_link_point_cloud(self):
        import yaml
        config = yaml.safe_load((Path(__file__).resolve().parents[1] / 'config.yaml').read_text())
        # Beam 184 at y=34.45 cm falls inside the square. The box and wall remain.
        returns = {184: .425, 254: .430, 744: .388, 1493: .835, 1800: 2.5}
        observe, scan = self.y1_laser(returns, self_filter_enabled=False)
        enabled, _ = self.y1_laser(returns, **config['plugins']['laser_scan'])
        for card in (observe, enabled):
            card._publish(scan)
            native = card._publisher.publish.call_args.args[0]
            raw = json.loads(card._json_publisher.publish.call_args.args[0].data)
            self.assertEqual(scan['ranges'], raw['ranges'])
            self.assertNotIn('points', raw)
            self.assertTrue(math.isinf(native.ranges[0]))
            for index in returns:
                self.assertEqual(scan['ranges'][index], native.ranges[index])
            info = card.dispatch('info', {})
            self.assertNotIn('self_filter_box', info['scan_interface'])
            self.assertNotIn('vendor', info['scan_interface'])
            self.assertEqual(card.get_tool()['scan_interface'], info['scan_interface'])
            self.assertEqual(.35, info['self_filter_half_length_m'])
            self.assertEqual(.35, info['self_filter_half_width_m'])
            self.assertNotIn('self_filter_corner_cut_m', info)
            self.assertEqual('y1-base-link-box-350mm', info['self_filter_profile'])
            self.assertEqual(5, info['latest']['valid_points'])
            self.assertEqual({'left': 2, 'right': 1}, info['latest']['self_filter']['candidates'])
            self.assertEqual(card is enabled, info['self_filter_enabled'])
            self.assertEqual(card is enabled, info['latest']['self_filter']['active'])
            self.assertEqual(3 if card is enabled else 0, info['latest']['self_filter']['removed'])
            self.assertEqual(2 if card is enabled else 5, info['latest']['published_points'])
        nearest = enabled.dispatch('info', {})['latest']['proximity']['nearest']
        self.assertEqual(1493, nearest['beam'])
        self.assertAlmostEqual(1.07892, nearest['x_m'], places=4)
        original = bytes(observe._points_publisher.publish.call_args.args[0].data)
        filtered = bytes(enabled._points_publisher.publish.call_args.args[0].data)
        self.assertEqual(struct.pack('<II', 16, 5), original[:8])
        self.assertEqual(struct.pack('<II', 16, 2) + original[8 + 3*16:], filtered)

    def test_self_filter_includes_square_boundary_and_preserves_points_beyond_either_axis(self):
        from laser_self_filter import LaserSelfFilter
        mask = LaserSelfFilter(True)
        for sx in (-1, 1):
            for sy in (-1, 1):
                for x, y in ((.35, 0.), (0., .35), (.35, .35), (.3, .345)):
                    self.assertTrue(mask.omit(x*sx, y*sy))
                for x, y in ((.35001, 0.), (0., .35001), (.35, .35001), (.35001, .35)):
                    self.assertFalse(mask.omit(x*sx, y*sy))
        self.assertEqual(16, mask.removed)

    def test_laser_side_strips_outside_bare_chassis_are_visible_only_in_raw_scans(self):
        from base_geometry import BASE_HALF_WIDTH
        self.assertEqual(.30, BASE_HALF_WIDTH)
        # Simulate two real obstacles beside the bare chassis and a distant
        # forward return. Geometry alone masks both side hits through 35 cm.
        mount = dict(parent='base_link', child='base_link', source='identity',
                     x=0., y=0., z=0., yaw=0.)
        for lateral, kept in ((.301, False), (.325, False), (.35, False), (.351, True)):
            with self.subTest(lateral=lateral):
                card, scan = self.laser_card(self_filter_enabled=True)
                ranges = [lateral, 1., lateral]
                scan.update(frame_id='base_link', mount_to_base=mount, angle_min=-math.pi/2,
                            angle_increment=math.pi/2, ranges=ranges)
                card._publish(scan)
                native = card._publisher.publish.call_args.args[0]
                raw = json.loads(card._json_publisher.publish.call_args.args[0].data)
                self.assertEqual(ranges, native.ranges)
                self.assertEqual(ranges, raw['ranges'])
                wire = bytes(card._points_publisher.publish.call_args.args[0].data)
                self.assertEqual((16, 3 if kept else 1), struct.unpack_from('<II', wire))
                points = list(struct.iter_unpack('<ffff', wire[8:]))
                self.assertIn((1., 0., 0., 0.), points)
                if kept:
                    self.assertAlmostEqual(-lateral, points[0][1])
                    self.assertAlmostEqual(lateral, points[-1][1])

    def test_wire_rounding_does_not_request_a_second_mask_on_the_35cm_edge(self):
        from laser_self_filter import LaserSelfFilter
        card, _ = self.laser_card(self_filter_enabled=True)
        interface = card.get_tool()['scan_interface']
        edge = card.dispatch('info', {})['self_filter_half_length_m']
        # A return outside the mask may round down when encoded as float32.
        outside = math.nextafter(edge, math.inf)
        payload = {'points': [{'x': edge, 'y': 0.}, {'x': outside, 'y': 0.}]}
        mount = {'x': 0., 'y': 0., 'z': 0., 'yaw': 0.}
        wire = card.pointcloud_bytes(payload, mount, LaserSelfFilter(True))
        self.assertEqual((16, 1), struct.unpack_from('<II', wire))
        self.assertLess(struct.unpack_from('<f', wire, 8)[0], edge)
        self.assertNotIn('self_filter_box', interface)

    def test_box_filter_keeps_farther_returns_on_the_same_beams(self):
        card, scan = self.y1_laser({184: .425, 732: .475}, self_filter_enabled=True)
        card._publish(scan)
        card._points_publisher.publish.assert_not_called()
        self.assertEqual('lidar_no_returns_after_self_filter', card.dispatch('info', {})['message'])
        self.assertEqual({'left': 1, 'right': 1}, card._last['self_filter']['candidates'])
        # Keep both rays once their projected lateral offsets exceed 35 cm.
        scan['ranges'][184], scan['ranges'][732] = .434, .55
        card._publish(scan)
        card._points_publisher.publish.assert_called_once()
        self.assertEqual(2, card._last['published_points'])
        self.assertEqual(0, card._last['self_filter']['removed'])
        self.assertEqual(184, card._last['proximity']['nearest']['beam'])

    def test_navigation_published_before_preview_with_scan_edge_evidence(self):
        card, scan = self.y1_laser({1999: .4, 0: 1.4, 974: .359, 1493: 1.}, self_filter_enabled=True)
        scan['intensities'] = [None] * 2000
        scan['intensities'][1999] = 12.
        scan['odom_pair'] = dict(method='previous', before_ms=30.)
        from telemetry import source_timing
        scan['timing'] = source_timing(scan, receipt_monotonic_s=1.)
        sends = Mock()
        card._points_publisher, card._json_publisher = sends.cloud, sends.preview
        with patch('device.time.monotonic', return_value=1.04):
            card._publish(scan)
            self.assertEqual(['cloud.publish', 'preview.publish'], [c[0] for c in sends.mock_calls])
            info = card._state()['latest']
        self.assertEqual(40., info['reader_to_cloud_ms'])
        self.assertEqual(4, info['published_points'])
        detail = {p['beam']: p for p in info['proximity']['isolated_returns']}
        self.assertEqual({974, 1999}, set(detail))
        self.assertEqual(1, detail[1999]['valid_neighbours'])
        self.assertAlmostEqual(1.4, detail[1999]['farthest_neighbour_m'])
        self.assertAlmostEqual(91., math.degrees(detail[1999]['ray_yaw_rad']), delta=.1)
        self.assertEqual(12., detail[1999]['intensity'])
        self.assertIsNone(detail[974]['intensity'])
        raw = json.loads(sends.preview.publish.call_args.args[0].data)
        self.assertEqual(info['proximity'], raw['proximity'])
        self.assertEqual(scan['odom_pair'], raw['odom_pair'])
        before = bytes(sends.cloud.publish.call_args.args[0].data)
        with patch('device.time.monotonic', return_value=1.05):
            card._publish(dict(scan, intensities=[1.]))
        self.assertEqual(before, bytes(sends.cloud.publish.call_args.args[0].data))
        self.assertIsNone(card._last['proximity']['isolated_returns'][-1]['intensity'])

    def test_preview_failure_does_not_republish_cached_cloud(self):
        card, scan = self.laser_card()
        card._source_started = True
        card._source_scan_key = None
        card._worker.replies['lidar.latest'] = dict(sequence=3, scan=scan)
        card._json_publisher.publish.side_effect = RuntimeError('preview unavailable')
        with patch.object(card._stop_event, 'is_set', side_effect=[False, False, False, False, True]), \
             patch.object(card._stop_event, 'wait'):
            card._poll_loop()
        card._points_publisher.publish.assert_called_once()
        self.assertEqual('preview unavailable', card._last_error)

    def test_original_reader_age_invalidates_unstamped_cloud(self):
        from telemetry import source_timing
        card, scan = self.laser_card()
        scan['timing'] = source_timing(scan, receipt_monotonic_s=1.)
        card._running = True
        with patch('device.time.monotonic', return_value=1.50):
            card._publish(scan)
            self.assertEqual('running', card._state()['state'])
        with patch('device.time.monotonic', return_value=1.61):
            self.assertEqual('stale', card._state()['state'])
            card._publish(scan)
            self.assertEqual('lidar_scan_stale', card._state()['message'])
        card._points_publisher.publish.assert_called_once()
        self.assertEqual(2, card._json_publisher.publish.call_count)

    def test_preview_only_scan_clears_previous_cloud_timing(self):
        card, scan = self.laser_card()
        card._running = True
        card._publish(scan)
        self.assertEqual('running', card.dispatch('info', {})['state'])
        publisher = card._points_publisher
        card._points_publisher = None
        card._publish(scan)
        info = card.dispatch('info', {})
        self.assertEqual('error', info['state'])
        self.assertEqual('lidar_points_publisher_unavailable', info['message'])
        self.assertIsNone(info['age_s'])
        self.assertEqual(1, info['clouds_published'])
        self.assertEqual(0, info['latest']['published_points'])
        self.assertIsNone(info['latest']['points_frame_id'])
        publisher.publish.assert_called_once()
        self.assertEqual(2, card._publisher.publish.call_count)
        self.assertEqual(2, card._json_publisher.publish.call_count)
        card._points_publisher = publisher
        card._publish(scan)
        recovered = card.dispatch('info', {})
        self.assertEqual('running', recovered['state'])
        self.assertNotIn('message', recovered)
        self.assertIsNotNone(recovered['age_s'])
        self.assertEqual(2, publisher.publish.call_count)

    def test_missing_points_publisher_preserves_scan_errors(self):
        card, scan = self.laser_card()
        card._points_publisher = None
        for bad, reason in ((dict(scan, mount_to_base=None), 'lidar_tf_unavailable'),
                            (dict(scan, ranges=[None]), 'lidar_no_valid_returns'),
                            (dict(scan, scan_deadline=-1.), 'lidar_scan_stale')):
            with self.subTest(reason=reason):
                card._publish(bad)
                self.assertEqual(reason, card.dispatch('info', {})['message'])

    def test_laser_ros_setup_retries_only_missing_publisher(self):
        card, _ = self.laser_card()
        card._ros2 = Mock()
        card._publisher = card._json_publisher = card._points_publisher = None
        node, native, preview, cloud = Mock(), Mock(), Mock(), Mock()
        node.create_publisher.side_effect = [native, preview, RuntimeError('DDS failed'), cloud]
        with patch.dict(sys.modules, {
            'rclpy.node': Obj(Node=Mock(return_value=node)),
            'rclpy.qos': Obj(QoSProfile=Mock(), ReliabilityPolicy=Obj(BEST_EFFORT=1)),
        }):
            with self.assertRaisesRegex(RuntimeError, 'DDS failed'):
                card._ensure_ros()
            card._ensure_ros()
            card._ensure_ros()
        card._ros2.executor_core.add_node.assert_called_once_with(node)
        self.assertEqual([card._topic, card._json_topic, card._points_topic, card._points_topic],
                         [call.args[1] for call in node.create_publisher.call_args_list])
        self.assertIs(cloud, card._points_publisher)

    def test_cloud_and_info_share_original_scan_deadline(self):
        from telemetry import source_timing
        for reader, effective in ((1.25, 1.25), (2., 1.6)):
            with self.subTest(reader_deadline=reader):
                card, scan = self.laser_card()
                card._running = True
                scan['timing'] = source_timing(scan, receipt_monotonic_s=1.)
                scan['scan_deadline'] = reader
                with patch('device.time.monotonic', return_value=1.2) as now:
                    card._publish(scan)
                    now.return_value = effective
                    self.assertEqual('running', card._state()['state'])
                    now.return_value += .001
                    self.assertEqual('stale', card._state()['state'])
                    card._publish(scan)
                    self.assertEqual('lidar_scan_stale', card._state()['message'])
                card._points_publisher.publish.assert_called_once()

    def test_invalid_deadline_or_future_receipt_cannot_publish(self):
        from telemetry import source_timing
        card, scan = self.laser_card()
        future = source_timing(scan, receipt_monotonic_s=2.)
        with patch('device.time.monotonic', return_value=1.):
            for data in ({'scan_deadline': math.nan}, {'timing': future}):
                with self.subTest(data=data):
                    card._publish(dict(scan, **data))
                    self.assertEqual('lidar_scan_stale', card._state()['message'])
        card._points_publisher.publish.assert_not_called()

    def test_single_return_is_reported_immediately_even_without_a_neighbour(self):
        card, scan = self.y1_laser({732: .55, 1493: .9}, self_filter_enabled=True)
        scan['diagnostic_pose'] = [0., 0., 0.]
        for _ in range(2):
            card._publish(scan)
            info = card.dispatch('info', {})['latest']
            self.assertEqual(2, info['published_points'])
            self.assertEqual([732], info['proximity']['isolated_beams'])
            self.assertEqual(732, info['proximity']['nearest']['beam'])
        self.assertEqual(0, info['proximity']['unmatched_count'])
        card._publish(dict(scan, mount_to_base=None))
        self.assertIsNone(card.dispatch('info', {})['latest']['proximity'])
        card._publish(scan)
        self.assertIsNone(card.dispatch('info', {})['latest']['proximity']['unmatched_count'])

    def test_late_scan_cannot_restart_navi_clock_after_encoding(self):
        card, scan = self.laser_card()
        scan['scan_deadline'] = 10.
        with patch('device.time.monotonic', side_effect=[9.999, 10.001, 10.002]):
            card._publish(scan)
        self.assertEqual('lidar_scan_stale', card.dispatch('info', {})['message'])
        card._points_publisher.publish.assert_not_called()
        card._json_publisher.publish.assert_called_once()

    def test_self_filter_uses_checked_mount_and_not_scan_range(self):
        card, scan = self.laser_card(self_filter_enabled=True)
        # 20 cm in front of an offset sensor is outside the square. A 50 cm
        # return behind the same sensor is inside. The last point is outside.
        scan['ranges'] = [.20, .50, .36]
        scan['angle_increment'] = math.pi
        scan['mount_to_base'].update(x=.24, y=0., yaw=0.)
        for source in ('/tf_static', '/tf'):
            scan['mount_to_base']['source'] = source
            card._publish(scan)
            wire = bytes(card._points_publisher.publish.call_args.args[0].data)
            self.assertEqual((16, 2), struct.unpack_from('<II', wire))
            self.assertAlmostEqual(.44, struct.unpack_from('<f', wire, 8)[0])
            self.assertAlmostEqual(.60, struct.unpack_from('<f', wire, 24)[0])
        identity = dict(parent='base_link', child='base_link', source='identity',
                        x=0., y=0., z=0., yaw=0.)
        card._publish(dict(scan, frame_id='base_link', mount_to_base=identity))
        wire = bytes(card._points_publisher.publish.call_args.args[0].data)
        self.assertEqual((16, 2), struct.unpack_from('<II', wire))
        self.assertAlmostEqual(-.50, struct.unpack_from('<f', wire, 8)[0])
        self.assertAlmostEqual(.36, struct.unpack_from('<f', wire, 24)[0])
        card._publish(dict(scan, tf_deadline=0.))
        self.assertEqual('lidar_tf_stale', card.dispatch('info', {})['message'])
        self.assertEqual(3, card._points_publisher.publish.call_count)

    def test_self_filter_cannot_publish_empty_cloud_or_reuse_previous_candidates(self):
        card, scan = self.y1_laser({254: .43, 744: .388}, self_filter_enabled=True)
        card._publish(scan)
        card._points_publisher.publish.assert_not_called()
        info = card.dispatch('info', {})
        self.assertEqual('lidar_no_returns_after_self_filter', info['message'])
        self.assertEqual(0, info['clouds_published'])
        self.assertEqual(2, info['latest']['self_filter']['removed'])
        self.assertIsNone(info['latest']['points_frame_id'])
        card._publish(dict(scan, mount_to_base=None))
        self.assertIsNone(card.dispatch('info', {})['latest']['self_filter']['candidates'])
        scan['ranges'][254] = scan['ranges'][744] = 1.
        card._publish(scan)
        info = card.dispatch('info', {})
        self.assertNotIn('message', info)
        self.assertEqual(1, info['clouds_published'])
        self.assertEqual(2, info['latest']['published_points'])
        self.assertEqual(0, info['latest']['self_filter']['removed'])

    def test_self_filter_preserves_sparse_and_dense_far_returns(self):
        for far_beams in ([1493], range(50, 2000, 50)):
            with self.subTest(count=len(far_beams)):
                far = {i: 7. for i in far_beams}
                card, scan = self.y1_laser({254: .43, 744: .388, **far}, self_filter_enabled=True)
                card._running = True
                card._publish(scan)
                info = card.dispatch('info', {})
                self.assertEqual('running', info['state'])
                self.assertEqual(2, info['latest']['self_filter']['removed'])
                self.assertEqual(len(far), info['latest']['published_points'])
                self.assertEqual(1, info['clouds_published'])
                wire = bytes(card._points_publisher.publish.call_args.args[0].data)
                self.assertEqual((16, len(far)), struct.unpack_from('<II', wire))
                self.assertEqual(len(far)*16 + 8, len(wire))
                points = struct.iter_unpack('<ffff', wire[8:])
                self.assertTrue(all(math.hypot(x, y) > 6. for x, y, _, _ in points))
                raw = json.loads(card._json_publisher.publish.call_args.args[0].data)
                self.assertEqual(len(far) + 2, raw['valid_points'])

    def test_self_filter_requires_explicit_boolean_opt_in(self):
        for setting in (False, 1, 'true', 'false', None):
            with self.subTest(setting=setting):
                card, scan = self.y1_laser({254: .43}, self_filter_enabled=setting)
                card._publish(scan)
                self.assertEqual(1, card.dispatch('info', {})['latest']['published_points'])

    def test_loco_display_and_navi_odom_are_distinct(self):
        odom = {'timestamp': 1, 'header': {'frame_id': 'odom'},
                'pose': {'pose': {'position': {'x': 1, 'y': 2},
                                  'orientation': {'x': 0, 'y': 0, 'z': 0, 'w': 1}}},
                'twist': {'twist': {'linear': {'x': .2, 'y': .1}, 'angular': {'z': .3}}},
                'localization': {'source_state': 'running', 'header': {'frame_id': 'map'},
                                 'pose': {'position': {'x': 8, 'y': 9},
                                          'orientation': {'x': 0, 'y': 0, 'z': 1, 'w': 0}}}}
        card = LocoStatePlugin({}, 'test', MappingWorker({'chassis.odometry': odom}), None)
        self.assertEqual(['data/json', 'state/odom'], [p['format'] for p in card.get_tool()['topic_out']])
        sends = Mock()
        card._publisher, card._display_publisher = sends.odom, sends.preview
        sample = card._read()
        with patch.dict(sys.modules, {'std_msgs.msg': Obj(String=Message)}):
            card._publish_payload(sample)
        self.assertEqual(['odom.publish', 'preview.publish'], [c[0] for c in sends.mock_calls])
        msg = card._publisher.publish.call_args.args[0]
        navi = json.loads(msg.data)
        display = json.loads(card._display_publisher.publish.call_args.args[0].data)
        self.assertEqual('motus.odom/1', navi['schema'])
        self.assertEqual([.2, .1, None, None, None, .3], navi['twist'])
        self.assertEqual(1, navi['pose']['pose']['position']['x'])
        self.assertEqual('map', display['frame_id'])
        self.assertEqual('slam', display['pose_source'])
        self.assertEqual(8, display['position_x'])
        self.assertAlmostEqual(math.pi, display['yaw_rad'])
        odom['timestamp'] = 2
        odom['localization'] = {'source_state': 'stale'}
        card._read()
        self.assertEqual('odom', card._display['frame_id'])
        self.assertEqual('odometry', card._display['pose_source'])
        self.assertEqual('stale', card._display['localization_state'])

    def test_external_mode_keeps_all_cards_visible_but_blocks_sdk_calls(self):
        import yaml
        config = yaml.safe_load((Path(__file__).resolve().parents[1] / 'config.yaml').read_text())
        manifest = yaml.safe_load((Path(__file__).resolve().parents[1] / 'driver.yaml').read_text())
        cards = build_plugins(config, 'test', None)
        self.assertEqual([c['name'] for c in manifest['cards']], [c.get_tool()['name'] for c in cards])
        imu = next(c for c in cards if isinstance(c, ImuSensorPlugin))
        self.assertEqual(30, imu._hz)

    def test_base_servo_uses_deployed_base_drive_limits_and_hardware_watchdog(self):
        import yaml
        config = yaml.safe_load((Path(__file__).resolve().parents[1] / 'config.yaml').read_text())
        drive = config['plugins']['base_drive']
        self.assertEqual(100, drive['watchdog_ms'])
        for watchdog, linear, angular in ((100, .8, 1.), (150, .22, .6)):
            # A different valid value catches falling back to the built-in default.
            drive.update(watchdog_ms=watchdog, max_linear_speed_mps=linear, max_angular_speed_rad_s=angular)
            cards = build_plugins(config, 'test', None)
            servo = next(card for card in cards if card.get_tool()['name'] == 'base_servo')
            result = servo.dispatch('config', {'speed_preset': 'fast'})
            self.assertEqual('idle', result['state'])
            info = servo.dispatch('info', {})
            self.assertEqual(watchdog, info['hardware_watchdog_ms'])
            self.assertEqual(300, info['control_interface']['rate']['watchdog_ms'])
            self.assertEqual([min(linear, .50)] * 2 + [0., 0., 0., angular],
                             info['control_interface']['limits']['upper'])

    def test_laser_acquisition_recovers_after_reader_startup_race(self):
        import threading
        from device import WorkerError
        class Worker:
            def __init__(self): self.starts = 0
            def call(self, method, **params):
                if method == 'lidar.start':
                    self.starts += 1
                    if self.starts == 1:
                        raise WorkerError('reader_not_ready')
                return {'scan': {'ranges': [1.]}} if method == 'lidar.latest' else {}
        worker = Worker()
        card = LidarSensorPlugin({'hz': 30}, 'test', worker, None)
        done = threading.Event()
        def publish(scan):
            done.set()
        with patch.object(card, '_ensure_ros'), patch.object(card, '_publish', side_effect=publish):
            try:
                card.start()
                self.assertTrue(done.wait(1))
                self.assertEqual(2, worker.starts)
            finally:
                card.stop()

    def test_flat_imu_and_joint_fields_and_chassis_merged_into_loco(self):
        from device import JointsSensorPlugin
        from cards import ModelPlugin
        imu=ImuSensorPlugin({},'test',MappingWorker({'imu.latest':{'measurement':{
            'angular_velocity':{'x':.1,'y':.2,'z':.3},'orientation_covariance':[0.]*9}}}),None)._read()
        self.assertEqual(.1,imu['angular_velocity_x'])
        self.assertEqual([0.]*9,imu['orientation_covariance'])
        self.assertFalse(any(isinstance(v,dict) for v in imu.values()))
        worker=MappingWorker({'chassis.odometry':{},'chassis.status':{'moving':False,'mode':'braked'}})
        loco=LocoStatePlugin({},'test',worker,None);loco._read()
        self.assertFalse(loco._display['chassis_moving'])
        self.assertEqual('braked',loco._display['chassis_mode'])

    def test_prismatic_display_preserves_live_joint_and_source_model(self):
        import xml.etree.ElementTree as ET
        from cards import ModelPlugin
        from device import JointsSensorPlugin
        model=ModelPlugin({});source=Path(model.path).read_text()
        worker=MappingWorker({'joints.latest':{'states':[{'joint_id':'prismatic_joint','position':.38}]}})
        JointsSensorPlugin({},'test',worker,None,model)._read()
        out=model.dispatch('model',{})
        joint=ET.fromstring(out['urdf']).find("joint[@name='prismatic_joint']")
        self.assertEqual('prismatic',joint.get('type'))
        self.assertAlmostEqual(.875,float(joint.find('origin').get('xyz').split()[2]))
        self.assertEqual('prismatic',model.joint_types['prismatic_joint'])
        self.assertEqual(source,out['urdf'])
        self.assertEqual(model.sha256,out['model_sha256'])
        self.assertEqual(source,Path(model.path).read_text())

    def test_all_canvas_parameter_fields_explain_allowed_values(self):
        import yaml
        config=yaml.safe_load((Path(__file__).resolve().parents[1] / 'config.yaml').read_text())
        for card in build_plugins(config,'test',None):
            definition=card.get_tool()
            for schema_name in ('inputSchema','configSchema'):
                for name,prop in definition.get(schema_name,{}).get('properties',{}).items():
                    if name=='action':continue
                    self.assertTrue(prop.get('description'),(definition['name'],schema_name,name))

    def test_model_reference_pose_remains_connected_before_first_sample(self):
        import xml.etree.ElementTree as ET
        from cards import ModelPlugin
        model=ModelPlugin({});out=model.dispatch('model',{})
        joint=ET.fromstring(out['urdf']).find("joint[@name='prismatic_joint']")
        self.assertEqual('prismatic',joint.get('type'))
        self.assertEqual(model.urdf,out['urdf'])
        self.assertNotIn('prismatic_positions_m',out)
        self.assertNotIn('snapshot_timestamp_ms',out)
