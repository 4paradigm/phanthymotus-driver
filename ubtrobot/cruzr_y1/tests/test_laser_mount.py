"""Offline ROS reader to point-cloud tests. No robot, ROS or network required."""
import asyncio
import math
import struct
import unittest
from types import SimpleNamespace
from unittest.mock import Mock

from device import LidarSensorPlugin
from external_ros import SnapshotBackend
from laser_mount import checked_mount
from laser_self_filter import LaserSelfFilter, NearReturns


class Transform(dict):
    # Stand-in for the single attribute inspected before converting ROS fields.
    @property
    def child_frame_id(self):
        return self['child_frame_id']


def header(frame, stamp=0):
    return {'frame_id': frame, 'stamp': {'sec': stamp, 'nanosec': 0}}


def transform(stamp=0, child='laser', parent='base_link'):
    # Rounded field sample, for regression only. Runtime reads the robot's TF.
    return Transform(header=header(parent, stamp), child_frame_id=child, transform={
        'translation': {'x': .24392, 'y': -.00658, 'z': 0.},
        'rotation': {'x': 0., 'y': 0., 'z': -.69984, 'w': .7143}})


class LaserMountTests(unittest.TestCase):
    def setUp(self):
        self.clock = Mock(return_value=10.)
        self.reader = SnapshotBackend(clock=self.clock)

    def send(self, tf, topic='/tf_static'):
        self.reader.receive_laser_tf(SimpleNamespace(transforms=[tf]), topic)

    def latest(self):
        return asyncio.run(self.reader.dispatch('lidar.latest', {}))

    def scan(self, frame='laser', stamp=0, x=1., y=0.):
        self.reader.receive('scan', {'header': header(frame, stamp),
            'angle_min': math.atan2(y, x), 'angle_increment': .01,
            'range_min': .05, 'range_max': 30., 'ranges': [math.hypot(x, y)]})
        return self.latest()['scan']

    def point(self, **args):
        scan = self.scan(**args)
        payload = LidarSensorPlugin.scan_payload(scan)
        raw = LidarSensorPlugin.pointcloud_bytes(payload, checked_mount(scan))
        return struct.unpack_from('<ffff', raw, 8)[:2]

    def test_static_mount_does_not_expire_or_relabel_cached_scan(self):
        self.assertEqual('lidar_tf_unavailable', self.scan()['mount_error'])
        first = self.latest()
        self.send(transform())
        self.assertEqual(first, self.latest())
        self.clock.return_value += 20
        self.assertEqual('stale', self.latest()['source_state'])
        self.send(transform(1, 'base_link', 'map'), '/tf')
        scan = self.scan()
        self.assertGreater(self.latest()['sequence'], first['sequence'])
        self.assertEqual('laser', scan['header']['frame_id'])
        self.assertEqual('/tf_static', checked_mount(scan)['source'])
        self.assertAlmostEqual(-1.55034645, checked_mount(scan)['yaw'])

    def test_y1_offset_rotation_and_real_front_obstacle(self):
        self.send(transform())
        # Corners of the observed cluster's bounding box in the optical frame.
        for x in (.574, .900):
            for y in (.325, .383):
                forward, left = self.point(x=x, y=y)
                self.assertTrue(.580 < forward < .646)
                self.assertTrue(-.901 < left < -.572)
        forward, left = self.point(x=0., y=.40)
        self.assertAlmostEqual(.644, forward, places=3)
        self.assertAlmostEqual(.002, left, places=3)

    def test_duplicate_tf_does_not_expire_static_mount_and_conflicts_block_points(self):
        self.send(transform())
        self.send(transform(10), '/tf')
        self.assertEqual('/tf_static', checked_mount(self.scan())['source'])
        self.clock.return_value += 5
        self.assertEqual('/tf_static', checked_mount(self.scan())['source'])
        other = transform(20)
        other['transform']['translation']['x'] = 0.
        self.send(other, '/tf')
        self.assertEqual('lidar_tf_conflict', self.scan()['mount_error'])
        self.send(transform(21), '/tf')
        self.assertEqual('/tf_static', checked_mount(self.scan())['source'])

    def test_stale_scan_or_dynamic_mount_during_rpc_cannot_be_published(self):
        self.send(transform(10), '/tf')
        scan = self.scan(stamp=10)
        with self.assertRaisesRegex(ValueError, 'lidar_scan_stale'):
            checked_mount(scan, now=10.61)
        self.clock.return_value = 10.9
        next_scan = self.scan(stamp=11)
        self.assertEqual('/tf', checked_mount(next_scan, now=10.95)['source'])
        with self.assertRaisesRegex(ValueError, 'lidar_tf_stale'):
            checked_mount(next_scan, now=11.1)

    def test_dynamic_tf_uses_both_local_freshness_and_source_time(self):
        self.send(transform(100), '/tf')
        self.assertEqual('/tf', checked_mount(self.scan(stamp=100))['source'])
        self.clock.return_value += 1.1
        self.send(transform(100), '/tf')
        self.send(transform(99), '/tf')
        self.assertEqual('lidar_tf_stale', self.scan(stamp=101)['mount_error'])
        self.send(transform(102), '/tf')
        self.assertEqual('/tf', checked_mount(self.scan(stamp=102))['source'])
        self.assertEqual('lidar_tf_stale', self.scan(stamp=105)['mount_error'])
        self.send(transform(), '/tf')
        self.assertEqual('lidar_tf_stamp_missing', self.scan(stamp=106)['mount_error'])

    def test_bad_rotation_or_wrong_parent_cannot_reuse_previous_mount(self):
        for changes in ({'z': 0., 'w': 0.}, {'x': 1., 'z': 0., 'w': 0.}, {'w': math.nan}):
            self.send(transform())
            bad = transform()
            bad['transform']['rotation'].update(changes)
            self.send(bad)
            with self.assertRaisesRegex(ValueError, 'lidar_tf_'):
                checked_mount(self.scan())
        self.send(transform(parent='map'))
        self.assertEqual('lidar_tf_frame_mismatch', self.scan()['mount_error'])

    def test_frame_ids_must_match_and_base_frame_is_not_transformed_twice(self):
        self.send(transform())
        self.assertEqual('lidar_scan_frame_unknown', self.scan(frame='other')['mount_error'])
        self.assertEqual('lidar_scan_frame_unknown', self.scan(frame='')['mount_error'])
        self.assertEqual((1., 0.), self.point(frame='base_link'))
        sample = self.scan()
        sample['header']['frame_id'] = 'base_link'
        with self.assertRaisesRegex(ValueError, 'lidar_tf_frame_mismatch'):
            checked_mount(sample)

    def test_diagnostic_wheel_pose_is_bound_to_the_scan_and_never_falls_back_to_map(self):
        odom = {'header': header('odom', 15), 'child_frame_id': 'base_link',
                'pose': {'pose': {'position': {'x': .5, 'y': 1.},
                                  'orientation': {'x': 0, 'y': 0, 'z': 0, 'w': 1}}}}
        self.reader.receive('odom', odom)
        self.assertEqual([.5, 1., 0.], self.scan(stamp=15)['diagnostic_pose'])
        self.assertIsNone(self.scan(stamp=16)['diagnostic_pose'])
        self.reader.receive('odom', dict(odom, header=header('map', 17)))
        self.assertIsNone(self.scan(stamp=17)['diagnostic_pose'])
        self.reader.receive('odom', dict(odom, header=header('odom', 18)))
        self.clock.return_value += .15
        self.assertIsNone(self.scan(stamp=18)['diagnostic_pose'])

    def test_scan_pose_uses_only_available_bracket_and_wraps_yaw(self):
        def wheel(ms, x, yaw_deg):
            h = header('odom', 15)
            h['stamp']['nanosec'] = ms * 1_000_000
            a = math.radians(yaw_deg) / 2
            self.reader.receive('odom', {'header': h, 'child_frame_id': 'base_link',
                'pose': {'pose': {'position': {'x': x, 'y': 0.},
                         'orientation': dict(x=0., y=0., z=math.sin(a), w=math.cos(a))}}})

        def scan(ms):
            h = header('laser', 15)
            h['stamp']['nanosec'] = ms * 1_000_000
            self.reader.receive('scan', {'header': h, 'ranges': [1.]})

        wheel(0, .1, 179)
        scan(40)
        wheel(80, .3, -179)
        result = self.latest()['scan']
        self.assertAlmostEqual(.2, result['diagnostic_pose'][0])
        self.assertAlmostEqual(math.pi, abs(result['diagnostic_pose'][2]))
        self.assertEqual(dict(method='interpolated', before_ms=40., after_ms=40.), result['odom_pair'])
        scan(100)
        first = self.latest()
        self.assertEqual(dict(method='previous', before_ms=20.), first['scan']['odom_pair'])
        wheel(120, .4, -178)
        self.assertEqual(first, self.latest())

    def test_newer_only_wheel_sample_is_not_a_scan_pose(self):
        h = header('odom', 10)
        h['stamp']['nanosec'] = 20_000_000
        self.reader.receive('odom', {'header': h, 'child_frame_id': 'base_link',
            'pose': {'pose': {'position': dict(x=0., y=0.),
                              'orientation': dict(x=0., y=0., z=0., w=1.)}}})
        scan = self.scan(stamp=10)
        self.assertIsNone(scan['diagnostic_pose'])
        self.assertIsNone(scan['odom_pair'])

    def test_points_just_beyond_report_radius_can_support_a_neighbour(self):
        mask = LaserSelfFilter(True)
        mask.omit(.69, 0., 1)
        mask.omit(.72, 0., 2)
        report = NearReturns().describe({}, mask, 1.)
        self.assertEqual(1, report['within_0_70_m'])
        self.assertEqual(0, report['isolated_count'])

    def test_near_return_checks_are_motion_compensated_and_do_not_delete_singletons(self):
        history = NearReturns()
        def observe(pose, now, returns):
            mask = LaserSelfFilter(True)
            for beam, x, y in returns:
                self.assertFalse(mask.omit(x, y, beam))
            self.assertEqual(0, mask.removed)
            return history.describe({'diagnostic_pose': pose}, mask, now)
        # An obstacle 50 cm ahead now lies to the right after a 90 degree turn.
        first = observe([0, 0, 0], 1., [(1999, .5, 0)])
        self.assertIsNone(first['unmatched_count'])
        next_scan = observe([.1, 0, math.pi/2], 1.1, [(732, 0, -.4), (255, 0, .4)])
        self.assertEqual([732, 255], next_scan['isolated_beams'])
        self.assertEqual([255], next_scan['unmatched_beams'])
        # Neighbours straddling the scan boundary support one another.
        seam = observe(None, 1.2, [(0, .499, 0), (1999, .502, .001)])
        self.assertEqual(0, seam['isolated_count'])
        self.assertIsNone(seam['unmatched_count'])
        self.assertIsNone(observe([0, 0, 0], 1.3, [(1, .4, 0)])['unmatched_count'])
        self.assertIsNone(observe([0, 0, 0], 2., [(1, .4, 0)])['unmatched_count'])
