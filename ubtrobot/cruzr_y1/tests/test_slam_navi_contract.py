"""Offline contract tests for Cruzr Y1 SLAM -> Navi adaptation.

Verifies the driver outputs against the exact Motus SLAM / RGB-D odometry /
Navi wire contracts without requiring hardware, ROS, or network access.
"""
from copy import deepcopy
import math
import time
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

from cards import LocoStatePlugin
from common.camera_info import parse as parse_camera_info
from device import LidarSensorPlugin, camera_declarations
from head_calibration import HEAD_FRAME
from head_camera import HEAD_ID
from telemetry import MS, source_timing


class MappingWorker:
    def __init__(self, responses):
        self.responses = responses

    def call(self, method, **params):
        value = self.responses[method]
        return deepcopy(value() if callable(value) else value)


def _ros_odom(*, x=1.2, y=-0.4, yaw=math.pi / 2, skew_ms=5, extra_delay_ms=None,
              frame_id='odom', child_frame_id='base_link', stamp_offset_ms=0):
    now_ns = time.time_ns()
    receipt_ns = now_ns - 10 * MS + stamp_offset_ms * MS
    if extra_delay_ms is None:
        source_ns = receipt_ns - skew_ms * MS
        timing = source_timing({'source_stamp_ns': source_ns}, receipt_ns,
                               receipt_monotonic_s=time.monotonic() - 0.01)
    else:
        offset_ns = 20_000_000 * MS
        source_ns = receipt_ns - extra_delay_ms * MS - offset_ns
        timing = source_timing({'source_stamp_ns': source_ns}, receipt_ns,
                               receipt_monotonic_s=time.monotonic() - 0.01)
        timing['clock_mapping'] = {
            'method': 'ros_relative_delay', 'reference': 'scan',
            'verified': False, 'offset_ns': offset_ns,
            'extra_delay_ns': extra_delay_ms * MS,
        }
    return {
        'source': 'ros-adapter',
        'timestamp': source_ns,
        'timing': timing,
        'header': {'frame_id': frame_id},
        'child_frame_id': child_frame_id,
        'pose': {
            'pose': {
                'position': {'x': x, 'y': y, 'z': 0.0},
                'orientation': {'x': 0.0, 'y': 0.0, 'z': math.sin(yaw / 2), 'w': math.cos(yaw / 2)},
            },
            'covariance': [0.01 if i % 7 == 0 else 0.0 for i in range(36)],
        },
        'twist': {'twist': {'linear': {'x': 0.0, 'y': 0.25}, 'angular': {'z': 0.15}}},
    }


class CruzrY1SlamNaviContractTests(unittest.TestCase):
    def test_head_camera_preserves_ros_distortion_model_for_perception(self):
        raw = {
            'header': {'frame_id': HEAD_FRAME},
            'width': 640, 'height': 360,
            'distortion_model': 'plumb_bob',
            'k': [346.1806335449219, 0., 322.8657531738281,
                  0., 346.13494873046875, 180.64019775390625, 0., 0., 1.],
            'd': [0.005291562061756849, -0.04446958750486374, 0.00011823677050415426,
                  0.00020730923279188573, 0.030948089435696602, 0., 0., 0.],
        }
        meta = {
            'source': 'factory_rosbridge',
            'frame_id': HEAD_FRAME,
            'width': 640, 'height': 360,
            'camera_info_raw': raw,
            'geometry_transform': {'output_width': 640, 'output_height': 480,
                                   'scale_x': 1.0, 'scale_y': 1.0, 'offset_x': 0, 'offset_y': 60},
            'head_vendor': {'clock_id': 'host_realtime', 'body_mount_required': True,
                            'body_mount': {'schema': 'motus.camera_mount/1', 'mode': 'dynamic',
                                           'parent_frame': 'base_link', 'child_frame': HEAD_FRAME,
                                           'topic': '/cruzr/camera/head/depth/body_mount'}},
        }
        decl, = camera_declarations('/cruzr/camera/head/depth', 'image/depth-zlib',
                                    HEAD_ID, 'camera_depth', meta)
        self.assertEqual('rational_polynomial', decl['distortion_model'])
        self.assertEqual(8, len(decl['D']))
        self.assertEqual('registered', decl['vendor']['registration_to_color'])
        parsed = parse_camera_info(decl)
        self.assertEqual('rational_polynomial', parsed.distortion_model)

        # 5-coeff plumb_bob stays plumb_bob
        raw5 = dict(raw, d=raw['d'][:5])
        decl5, = camera_declarations('/cruzr/camera/head/rgb', 'image/jpeg',
                                     HEAD_ID, 'camera_head', dict(meta, camera_info_raw=raw5))
        self.assertEqual('plumb_bob', decl5['distortion_model'])

        # Omitted distortion_model on verified 030 head optics resolves to rational_polynomial
        raw_no_model = {k: v for k, v in raw.items() if k != 'distortion_model'}
        decl_omitted, = camera_declarations('/cruzr/camera/head/rgb', 'image/jpeg',
                                            HEAD_ID, 'camera_head', dict(meta, camera_info_raw=raw_no_model))
        self.assertEqual('rational_polynomial', decl_omitted['distortion_model'])

    def test_loco_state_emits_motus_slam_pose_interface_and_input_metadata(self):
        raw = _ros_odom(x=1.2, y=-0.4, yaw=math.pi / 2, skew_ms=8)
        card = LocoStatePlugin({}, 'cruzr', MappingWorker({'chassis.odometry': raw}), None)
        tool = card.get_tool()
        self.assertEqual({'available': True, 'profile': 'motus_slam/1'},
                         tool['odom_interface']['slam_pose'])
        self.assertEqual('motus.slam_input/1',
                         tool['input_metadata']['/cruzr/state/odom']['schema'])
        self.assertEqual('state/odom',
                         tool['input_metadata']['/cruzr/state/odom']['format'])

        sample = card._read()
        self.assertEqual('motus.odom/1', sample['schema'])
        self.assertEqual('planar', sample['motion_model'])
        pose = sample['pose']
        self.assertEqual('odom', pose['frame_id'])
        self.assertEqual('base_link', pose['child_frame_id'])
        self.assertEqual([1.2, -0.4, 0.0], pose['position'])
        self.assertEqual(4, len(pose['quaternion']))
        self.assertAlmostEqual(1.0, math.hypot(*pose['quaternion']), places=6)
        self.assertEqual(36, len(pose['covariance']))

        quality = sample['vendor']['motus_slam']
        self.assertEqual('tracking', quality['status'])
        self.assertEqual('measurement', quality['stamp_source'])
        self.assertEqual('body', quality['pose_reference'])
        self.assertEqual('chassis_odometry', quality['pose_source'])
        self.assertEqual('measured', quality['pose_kind'])
        self.assertTrue(quality['planar'])
        self.assertEqual('host_realtime', quality['clock_id'])
        self.assertEqual(raw['timing']['source_stamp_ns'], quality['stamp_ns'])

        # Relative-delay unverified clock stays honest (receipt_estimated, never measurement)
        raw_rel = _ros_odom(x=1.3, y=-0.4, yaw=math.pi / 2, extra_delay_ms=15)
        card_rel = LocoStatePlugin({}, 'cruzr', MappingWorker({'chassis.odometry': raw_rel}), None)
        sample_rel = card_rel._read()
        self.assertEqual('receipt_estimated', sample_rel['vendor']['motus_slam']['stamp_source'])
        self.assertEqual('tracking', sample_rel['vendor']['motus_slam']['status'])

    def test_loco_state_rotates_segment_id_on_frame_change_or_time_regression(self):
        samples = [
            _ros_odom(x=0.0, y=0.0, yaw=0.0, stamp_offset_ms=-40),
            _ros_odom(x=0.1, y=0.0, yaw=0.0, stamp_offset_ms=-20),
            _ros_odom(x=0.1, y=0.0, yaw=0.0, stamp_offset_ms=-30),  # regression -> new segment
        ]
        it = iter(samples)
        card = LocoStatePlugin({}, 'cruzr', MappingWorker({'chassis.odometry': lambda: next(it)}), None)
        s1 = card._read()
        s2 = card._read()
        s3 = card._read()
        seg1 = s1['vendor']['motus_slam']['segment_id']
        seg2 = s2['vendor']['motus_slam']['segment_id']
        seg3 = s3['vendor']['motus_slam']['segment_id']
        self.assertEqual(seg1, seg2)
        self.assertNotEqual(seg2, seg3)

    def test_dds_local_xml_configures_4mb_udp_socket_buffers(self):
        xml_path = Path(__file__).resolve().parents[1] / 'dds-local.xml'
        root = ET.fromstring(xml_path.read_text(encoding='utf-8'))
        ns = {'dds': 'http://www.eprosima.com'}
        send_buf = root.find('.//dds:sendBufferSize', ns)
        recv_buf = root.find('.//dds:receiveBufferSize', ns)
        self.assertIsNotNone(send_buf)
        self.assertIsNotNone(recv_buf)
        self.assertGreaterEqual(int(send_buf.text), 4_194_304)
        self.assertGreaterEqual(int(recv_buf.text), 4_194_304)

    def test_lidar_scan_interface_declares_no_rear_coverage(self):
        lidar = LidarSensorPlugin({}, 'cruzr', MappingWorker({}), None)
        tool = lidar.get_tool()
        scan_if = tool['scan_interface']
        self.assertEqual('motus.scan/1', scan_if['schema'])
        self.assertEqual('base_link', scan_if['frame_id'])
        self.assertIs(scan_if['rear_coverage'], False)
