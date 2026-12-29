"""External reader tests without ROS, NIC changes, SDK or physical motion."""
import asyncio
from array import array
import os
from pathlib import Path
import unittest
from unittest.mock import patch, Mock
import sys
from types import SimpleNamespace
import xml.etree.ElementTree as ET

from external_ros import SnapshotBackend, dds_profile, network_settings
from reader_process import ReaderProcess


class ExternalReaderTests(unittest.TestCase):
    def test_network_and_profile_are_distinct_from_core(self):
        local, peer, domain = network_settings({}, lambda name: '192.168.1.254')
        self.assertEqual(('192.168.1.254', '192.168.1.4', 23), (local, peer, domain))
        root = ET.fromstring(dds_profile(local, peer))
        ns = {'f': 'http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles'}
        self.assertEqual(local, root.find('.//f:interfaceWhiteList/f:address', ns).text)
        self.assertEqual(peer, root.find('.//f:initialPeersList//f:address', ns).text)
        for address in ('127.0.0.1', '10.1.1.2', '192.168.1.4', '192.168.1.255'):
            with self.assertRaises(ValueError):
                network_settings({}, lambda name: address)
        with self.assertRaises(ValueError):
            network_settings({'CRUZR_Y1_ROBOT_DOMAIN': '42'}, lambda name: local)

    def test_missing_stale_and_unsupported_sources_fail_closed(self):
        clock = Mock(return_value=10)
        backend = SnapshotBackend(clock=clock)
        def call(method):
            return asyncio.run(backend.dispatch(method, {}))
        self.assertEqual('loading', backend.health()['state'])
        self.assertEqual('loading', call('chassis.odometry')['source_state'])
        backend.receive('odom', {'pose': {'pose': {'position': {'x': 1}}}, 'header': {}})
        first = call('chassis.odometry')
        backend.receive('odom', {'pose': {'pose': {'position': {'x': 2}}}, 'header': {}})
        second = call('chassis.odometry')
        self.assertNotEqual(first['timestamp'], second['timestamp'])
        self.assertEqual(2, second['pose']['pose']['position']['x'])
        clock.return_value = 12
        self.assertEqual('stale', call('chassis.odometry')['source_state'])
        from device import WorkerClient, WorkerError
        client = WorkerClient('http://127.0.0.1:18748', transport=lambda path, request:
                              {'id': request['id'], 'result': call(request['method'])})
        with self.assertRaisesRegex(WorkerError, 'robot_source_stale'):
            client.call('chassis.odometry')
        for method in ('chassis.drive', 'camera.start', 'joints.latest', 'chassis.status', 'skills.start'):
            with self.assertRaisesRegex(RuntimeError, 'unsupported_snapshot_method'):
                call(method)

    def test_message_arrays_and_health(self):
        backend = SnapshotBackend()
        backend.receive('scan', {'header': {'frame_id': 'laser'}, 'ranges': array('f', [1, float('inf')])})
        backend.receive('imu', {'angular_velocity': {'z': 0.3}})
        backend.receive('odom', {'pose': {}, 'twist': {}})
        scan = asyncio.run(backend.dispatch('lidar.latest', {}))['scan']
        self.assertEqual([1, None], scan['ranges'])
        self.assertEqual('laser', scan['frame_id'])
        self.assertEqual('ready', backend.health()['state'])
        self.assertFalse(backend.health()['control_available'])
        self.assertEqual(0.3, asyncio.run(backend.dispatch('imu.latest', {}))['measurement']['angular_velocity']['z'])

    def test_cloud_deadline_uses_first_receipt_and_respects_shorter_reader_limit(self):
        for limit, expected in ((1., 10.6), (.25, 10.25)):
            with self.subTest(max_age_s=limit):
                clock = Mock(return_value=10.)
                backend = SnapshotBackend(max_age_s=limit, clock=clock)
                backend.receive('scan', {'header': {'frame_id': 'base_link'}, 'ranges': [1.]})
                clock.return_value = 10.2
                scan = asyncio.run(backend.dispatch('lidar.latest', {}))['scan']
                self.assertEqual(expected, scan['scan_deadline'])

    def test_parent_dds_environment_is_not_changed_and_rpc_mode_has_no_child(self):
        with patch.dict(os.environ, {'ROS_DOMAIN_ID': '42', 'FASTRTPS_DEFAULT_PROFILES_FILE': '/local.xml'}):
            reader = ReaderProcess({'worker': {'backend': 'external_ros'}})
            self.assertEqual('23', reader.env['CRUZR_Y1_ROBOT_DOMAIN'])
            self.assertEqual('42', os.environ['ROS_DOMAIN_ID'])
            self.assertEqual('/local.xml', os.environ['FASTRTPS_DEFAULT_PROFILES_FILE'])
        with self.assertRaises(ValueError):
            ReaderProcess({'worker': {'url': 'http://192.168.1.4:18748'}})

    def test_reader_bootstrap_sets_transport_and_wires_standard_topics(self):
        from external_ros import main
        node, http = Mock(), Mock()
        def init():
            self.assertEqual('23', os.environ['ROS_DOMAIN_ID'])
            self.assertEqual('rmw_fastrtps_cpp', os.environ['RMW_IMPLEMENTATION'])
            profile = Path(os.environ['FASTRTPS_DEFAULT_PROFILES_FILE'])
            self.assertIn('192.168.1.254', profile.read_text())
            self.assertNotEqual('/local.xml', str(profile))
        ros = SimpleNamespace(init=init, create_node=Mock(return_value=node),
                              spin=Mock(), try_shutdown=Mock())
        modules = {
            'rclpy': ros, 'rclpy.executors': SimpleNamespace(ExternalShutdownException=type('ExternalShutdownException', (Exception,), {})),
            'rclpy.qos': SimpleNamespace(qos_profile_sensor_data=object(),QoSProfile=Mock(),
                ReliabilityPolicy=SimpleNamespace(BEST_EFFORT=1),DurabilityPolicy=SimpleNamespace(TRANSIENT_LOCAL=1)),
            'nav_msgs': SimpleNamespace(), 'nav_msgs.msg': SimpleNamespace(Odometry=object(),OccupancyGrid=object()),
            'geometry_msgs': SimpleNamespace(), 'geometry_msgs.msg': SimpleNamespace(PoseStamped=object()),
            'sensor_msgs': SimpleNamespace(),
            'sensor_msgs.msg': SimpleNamespace(Imu=object(), LaserScan=object()),
            'tf2_msgs.msg': SimpleNamespace(TFMessage=object()),
        }
        ros.spin.side_effect = modules['rclpy.executors'].ExternalShutdownException()
        with patch.dict(sys.modules, modules), patch.dict(os.environ, {'ROS_DOMAIN_ID': '42'}), \
             patch('native_backend.NativeBackend', side_effect=lambda s:s), patch('external_ros.network_settings', return_value=('192.168.1.254', '192.168.1.4', 23)), \
             patch('http.server.ThreadingHTTPServer', return_value=http) as server:
            main()
        self.assertEqual(['/odom', '/imu', '/scan', '/slam/pose', '/map', '/tf_static', '/tf'],
                         [call.args[1] for call in node.create_subscription.call_args_list])
        modules['rclpy.qos'].QoSProfile.assert_any_call(depth=1, reliability=1)
        for idx in (0, 2):
            self.assertIs(modules['rclpy.qos'].QoSProfile.return_value,
                          node.create_subscription.call_args_list[idx].args[3])
        self.assertIs(modules['rclpy.qos'].qos_profile_sensor_data,
                      node.create_subscription.call_args_list[-1].args[3])
        modules['rclpy.qos'].QoSProfile.assert_any_call(depth=8, reliability=1, durability=1)
        self.assertEqual(('127.0.0.1', 18748), server.call_args.args[0])
        http.shutdown.assert_called_once()
        http.server_close.assert_called_once()
        node.destroy_node.assert_called_once()
        ros.try_shutdown.assert_called_once()

    def test_supervisor_terminates_its_child(self):
        reader = ReaderProcess({})
        process = Mock()
        process.poll.return_value = None
        import threading
        launched = threading.Event()
        def spawn(*args, **kwargs):
            launched.set()
            return process
        with patch('reader_process.subprocess.Popen', side_effect=spawn) as launch:
            with reader:
                self.assertTrue(launched.wait(2))
                self.assertTrue(reader.thread.is_alive())
            self.assertFalse(reader.thread.is_alive())
        launch.assert_called_once()
        process.terminate.assert_called_once()
        process.wait.assert_called_once_with(timeout=3)


if __name__ == '__main__':
    unittest.main()
