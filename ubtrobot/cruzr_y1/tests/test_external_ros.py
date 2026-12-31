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

from external_ros import SnapshotBackend, _available_network, dds_profile, network_settings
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

    def _run_fake_reader(self, ticks=(), network=(), *, ros_ok=None):
        """Drive real subscription callbacks with a monotonic clock and no hardware."""
        from external_ros import main
        node, http, executor = Mock(), Mock(), Mock()
        now = Mock(return_value=0.)
        snapshots = SnapshotBackend(clock=now)
        settings = ('192.168.1.254', '192.168.1.4', 23)
        ticks = iter(ticks)
        profiles = []
        callbacks = {}

        def create(message_type, topic, callback, qos):
            callbacks[topic] = callback
            return topic

        def step(timeout_sec):
            tick = next(ticks, None)
            if tick is None:
                raise modules['rclpy.executors'].ExternalShutdownException()
            if isinstance(tick, Exception):
                raise tick
            at, sources = tick
            now.return_value = at
            for source in sources:
                callbacks['/' + source]({'header': {'stamp': {'sec': int(at) + 1, 'nanosec': 0}}})

        node.create_subscription.side_effect = create
        executor.spin_once.side_effect = step

        def init():
            self.assertEqual('23', os.environ['ROS_DOMAIN_ID'])
            self.assertEqual('rmw_fastrtps_cpp', os.environ['RMW_IMPLEMENTATION'])
            profile = Path(os.environ['FASTRTPS_DEFAULT_PROFILES_FILE'])
            profiles.append(profile.read_text())
            self.assertNotEqual('/local.xml', str(profile))
        ros = SimpleNamespace(init=init, create_node=Mock(return_value=node),
                              ok=Mock(return_value=True, side_effect=ros_ok), try_shutdown=Mock())
        modules = {
            'rclpy': ros, 'rclpy.executors': SimpleNamespace(SingleThreadedExecutor=Mock(return_value=executor),
                ExternalShutdownException=type('ExternalShutdownException', (Exception,), {})),
            'rclpy.qos': SimpleNamespace(qos_profile_sensor_data=object(),QoSProfile=Mock(),
                ReliabilityPolicy=SimpleNamespace(BEST_EFFORT=1),DurabilityPolicy=SimpleNamespace(TRANSIENT_LOCAL=1)),
            'nav_msgs': SimpleNamespace(), 'nav_msgs.msg': SimpleNamespace(Odometry=object(),OccupancyGrid=object()),
            'geometry_msgs': SimpleNamespace(), 'geometry_msgs.msg': SimpleNamespace(PoseStamped=object()),
            'sensor_msgs': SimpleNamespace(),
            'sensor_msgs.msg': SimpleNamespace(Imu=object(), LaserScan=object()),
            'tf2_msgs.msg': SimpleNamespace(TFMessage=object()),
        }
        with (patch.dict(sys.modules, modules), patch.dict(os.environ, {'ROS_DOMAIN_ID': '42'}),
              patch('native_backend.NativeBackend', side_effect=lambda s:s) as native,
              patch('external_ros.network_settings', return_value=settings),
              patch('external_ros._available_network', side_effect=network) as probe,
              patch('external_ros.SnapshotBackend', return_value=snapshots),
              patch('http.server.ThreadingHTTPServer', return_value=http) as server):
            main()
        native.assert_called_once_with(snapshots)
        server.assert_called_once()
        self.assertEqual(('127.0.0.1', 18748), server.call_args.args[0])
        http.shutdown.assert_called_once()
        http.server_close.assert_called_once()
        self.assertEqual(len(profiles), node.destroy_node.call_count)
        self.assertEqual(len(profiles), executor.shutdown.call_count)
        self.assertEqual(len(profiles), ros.try_shutdown.call_count)
        self.assertIn('192.168.1.254', profiles[0])
        return node, modules, snapshots, profiles, probe

    def test_reader_bootstrap_sets_transport_and_wires_standard_topics(self):
        node, modules, _, profiles, _ = self._run_fake_reader()
        self.assertEqual(1, len(profiles))
        self.assertEqual(['/odom', '/imu', '/scan', '/slam/pose', '/map', '/tf_static', '/tf'],
                         [call.args[1] for call in node.create_subscription.call_args_list])
        modules['rclpy.qos'].QoSProfile.assert_any_call(depth=1, reliability=1)
        for idx in (0, 2):
            self.assertIs(modules['rclpy.qos'].QoSProfile.return_value,
                          node.create_subscription.call_args_list[idx].args[3])
        self.assertIs(modules['rclpy.qos'].qos_profile_sensor_data,
                      node.create_subscription.call_args_list[-1].args[3])
        modules['rclpy.qos'].QoSProfile.assert_any_call(depth=8, reliability=1, durability=1)

    def test_ros_shutdown_while_link_down_cleans_up_without_rebinding(self):
        ticks = [(1, SnapshotBackend.REQUIRED), (7, ())]
        node, modules, _, profiles, probe = self._run_fake_reader(
            ticks, [None], ros_ok=[True, True, False])
        probe.assert_called_once_with()
        self.assertEqual(3, modules['rclpy'].ok.call_count)
        self.assertEqual(1, len(profiles))
        node.destroy_node.assert_called_once_with()
        modules['rclpy'].try_shutdown.assert_called_once_with()

    def test_stall_waits_for_wired_network_then_rebinds_even_with_same_ip(self):
        all_sources = SnapshotBackend.REQUIRED
        for address in ('192.168.1.254', '192.168.1.77'):
            with self.subTest(address=address):
                # Slow optional map/pose topics cannot mask a dynamic stream outage.
                ticks = [(1, all_sources), (5, ()), (6, ()), (20, ('slam/pose',)),
                         (21, ()), (22, all_sources), (23, all_sources)]
                network = [None, None, (address, '192.168.1.4', 23)]
                node, _, snapshots, profiles, probe = self._run_fake_reader(ticks, network)
                self.assertEqual(3, probe.call_count)
                self.assertEqual(2, len(profiles))
                self.assertIn(address, profiles[-1])
                self.assertEqual(14, node.create_subscription.call_count)
                self.assertEqual('ready', snapshots.health()['state'])
                self.assertEqual(10, snapshots.sequence)
                self.assertNotIn('pose', snapshots.samples)

    def test_temporary_loss_or_missing_optional_topics_do_not_rebind(self):
        live = SnapshotBackend.REQUIRED
        _, _, _, profiles, probe = self._run_fake_reader([(1, live), (5, ()), (6, live), (10, live)])
        probe.assert_not_called()
        self.assertEqual(1, len(profiles))

    def test_only_stalled_lidar_retries_and_new_loss_resets_cooldown(self):
        live = SnapshotBackend.REQUIRED
        rest = ('odom', 'imu')
        ticks = [(1, live), (6, rest), (7, rest), (8, live), (14, rest), (15, live)]
        node, _, snapshots, profiles, _ = self._run_fake_reader(
            ticks, [('192.168.1.254', '192.168.1.4', 23)] * 3)
        self.assertEqual(1, len(profiles))
        self.assertEqual(['/scan', '/scan'], [c.args[0] for c in node.destroy_subscription.call_args_list])
        self.assertEqual(9, node.create_subscription.call_count)
        self.assertEqual('ready', snapshots.health()['state'])

    def test_missing_lidar_retries_at_30_seconds_without_restarting_healthy_streams(self):
        rest = ('odom', 'imu')
        live = SnapshotBackend.REQUIRED
        for last, retries in ((35, 1), (36, 2)):
            with self.subTest(elapsed=last - 6):
                ticks = [(1, live), (6, rest), (7, rest), (last, rest), (last + 1, live)]
                node, _, snapshots, profiles, _ = self._run_fake_reader(
                    ticks, [('192.168.1.254', '192.168.1.4', 23)] * 3)
                self.assertEqual(1, len(profiles))
                destroyed = [c.args[0] for c in node.destroy_subscription.call_args_list]
                self.assertEqual(['/scan'] * retries, destroyed)
                self.assertEqual('ready', snapshots.health()['state'])

    def test_no_initial_frames_backs_off_between_rebuilds(self):
        ticks = [(4, ()), (5, ()), (10, ()), (15, ()), (34, ())]
        _, _, _, profiles, _ = self._run_fake_reader(ticks, [('192.168.1.254', '192.168.1.4', 23)] * 2)
        self.assertEqual(3, len(profiles))

    def test_link_flap_during_reconnect_preserves_http_worker(self):
        settings = ('192.168.1.254', '192.168.1.4', 23)
        live = SnapshotBackend.REQUIRED
        ticks = [(1, live), (7, ()), OSError('link down again'), (20, live)]
        with patch('external_ros.time.sleep') as wait:
            _, _, snapshots, profiles, _ = self._run_fake_reader(ticks, [settings, None, settings])
        self.assertEqual(2, wait.call_count)
        self.assertEqual(3, len(profiles))
        self.assertEqual('ready', snapshots.health()['state'])

    def test_link_down_and_invalid_address_do_not_trigger_rebuild(self):
        with patch('external_ros.network_settings', side_effect=[OSError(), ValueError()]):
            self.assertIsNone(_available_network())
            self.assertIsNone(_available_network())
        with (patch('external_ros.network_settings', return_value=('192.168.1.77', '192.168.1.4', 23)),
              patch.object(Path, 'exists', return_value=True),
              patch.object(Path, 'read_text', return_value='0')):
            self.assertIsNone(_available_network())

    def test_full_rebind_needs_fresh_data_and_new_tf_even_if_robot_clock_reset(self):
        clock = Mock(return_value=0.)
        reader = SnapshotBackend(clock=clock)

        def scan(at, stamp):
            clock.return_value = at
            ns = round(stamp * 1e9)
            reader.receive('scan', {'header': {'frame_id': 'laser', 'stamp': {
                'sec': ns // 10**9, 'nanosec': ns % 10**9}}, 'ranges': [1.]})
            return asyncio.run(reader.dispatch('lidar.latest', {}))

        scan(0, 100)
        old_mount = reader.laser_mount
        reader.reset_subscriptions()
        self.assertIsNot(reader.laser_mount, old_mount)
        for i, stamp in enumerate([98, 99, 100, 1, 1, 1]):
            self.assertEqual('loading', scan(6 + i, stamp)['source_state'])
        self.assertEqual('loading', scan(11.06, 1.06)['source_state'])
        recovered = scan(11.12, 1.12)
        self.assertEqual(2, recovered['sequence'])
        self.assertEqual('lidar_tf_unavailable', recovered['scan']['mount_error'])
        self.assertEqual('stale', scan(13., 1.12)['source_state'])
        self.assertEqual('stale', scan(14., 1.10)['source_state'])

    def test_single_topic_retry_and_burst_replay_cannot_rebase_a_clock(self):
        clock = Mock(return_value=0.)
        reader = SnapshotBackend(clock=clock)

        def receive(stamp):
            reader.receive('scan', {'header': {'stamp': {'sec': stamp, 'nanosec': 0}}})

        receive(1000)
        reader.reset_subscriptions('scan')
        for i in range(1, 6):
            clock.return_value = i
            receive(i)
        self.assertNotIn('scan', reader.samples)
        reader.reset_subscriptions()
        for i in range(1, 10):
            clock.return_value += .02
            receive(i)
        self.assertNotIn('scan', reader.samples)
        receive(1001)
        self.assertEqual(2, reader.sequence)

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
