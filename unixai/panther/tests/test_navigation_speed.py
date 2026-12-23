"""Deterministic offline tests for controlled_spatial navigation speed limiting."""
from contextlib import nullcontext
from pathlib import Path
import sys
import tempfile
import threading
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from controlled_spatial import ControlledSpatialPlugin


class FakeSpeedLimit:
    def __init__(self):
        self.percentage = False
        self.speed_limit = 0.0


class NavigationSpeedTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        root = Path(self.tmp.name)
        self.plugin = ControlledSpatialPlugin({
            'native_slam_pcd_dir': str(root / 'maps'),
            'native_slam_db_path': str(root / 'controlled_spatial.db'),
            'vendor_map_dir': str(root / 'native'),
        }, 'test', None)
        self.plugin.vendor_dir.mkdir()
        self.plugin.executor = Mock()
        self.plugin.node = Mock()
        self.plugin.active_map = 'room'
        self.plugin.localized_after = 0.0
        self.plugin.speed_limit_pub = Mock()
        self._msg_patch = patch.dict(sys.modules, {'nav2_msgs.msg': SimpleNamespace(SpeedLimit=FakeSpeedLimit)})
        self._msg_patch.start()

    def tearDown(self):
        self._msg_patch.stop()
        self.plugin.node = None
        self.plugin.stop()
        self.plugin.store.conn.close()
        self.tmp.cleanup()

    def _set_pose(self, x, y, received, now):
        self.plugin.pose = {'x': x, 'y': y, 'yaw': 0.0}
        self.plugin.pose_received = received
        self.plugin.scan_received = now

    def test_speed_percentages_far_near_and_low_speed_floor(self):
        p = self.plugin
        fake_now = 100.0
        target = {'x': 5.0, 'y': 0.0, 'yaw': 0.0}
        cases = (
            (p.max_speed, 0.0, 100.0),
            (0.2, 0.0, 50.0),
            (p.max_speed, 4.5, 37.5),
            (0.2, 4.5, 37.5),
            (0.1, 4.5, 25.0),
        )
        with patch('controlled_spatial.time.monotonic', lambda: fake_now):
            for speed, robot_x, expected_pct in cases:
                p.speed_limit_pub.reset_mock()
                self._set_pose(robot_x, 0.0, fake_now, fake_now)
                p.nav = {'action_id': 'a1', 'state': 'navigating', 'target': target, 'speed': speed}
                p._publish_speed_limit()
                msg = p.speed_limit_pub.publish.call_args.args[0]
                self.assertTrue(msg.percentage)
                self.assertAlmostEqual(msg.speed_limit, expected_pct)

    def test_consecutive_ticks_republish_identical_limit(self):
        p = self.plugin
        fake_now = 100.0
        self._set_pose(0.0, 0.0, fake_now, fake_now)
        p.nav = {'action_id': 'a1', 'state': 'navigating',
                 'target': {'x': 5.0, 'y': 0.0, 'yaw': 0.0}, 'speed': 0.2}
        with patch('controlled_spatial.time.monotonic', lambda: fake_now):
            p._publish_speed_limit()
            p._publish_speed_limit()
        self.assertEqual(p.speed_limit_pub.publish.call_count, 2)
        for call_args in p.speed_limit_pub.publish.call_args_list:
            self.assertAlmostEqual(call_args.args[0].speed_limit, 50.0)

    def test_publish_speed_limit_and_finish_hold_lock_during_publish(self):
        p = self.plugin
        p._notify = Mock()
        fake_now = 100.0
        self._set_pose(0.0, 0.0, fake_now, fake_now)
        acquired_results = []

        def probe_lock(_msg):
            def try_acquire():
                got = p.lock.acquire(blocking=False)
                if got:
                    p.lock.release()
                acquired_results.append(got)
            t = threading.Thread(target=try_acquire)
            t.start()
            t.join(timeout=2.0)

        p.speed_limit_pub.publish.side_effect = probe_lock
        nav = {'action_id': 'a1', 'state': 'navigating',
               'target': {'x': 5.0, 'y': 0.0, 'yaw': 0.0}, 'speed': 0.2}
        p.nav = nav
        with patch('controlled_spatial.time.monotonic', lambda: fake_now):
            p._publish_speed_limit()
        p._finish(nav, 'completed', 'done')
        self.assertEqual(acquired_results, [False, False])

    def test_stale_pose_uses_approach_speed_and_inactive_states_skip(self):
        p = self.plugin
        fake_now = 100.0
        target = {'x': 5.0, 'y': 0.0, 'yaw': 0.0}
        self._set_pose(0.0, 0.0, fake_now - 5.0, fake_now)
        p.nav = {'action_id': 'a1', 'state': 'navigating', 'target': target, 'speed': 0.4}
        with patch('controlled_spatial.time.monotonic', lambda: fake_now):
            p._publish_speed_limit()
        self.assertAlmostEqual(p.speed_limit_pub.publish.call_args.args[0].speed_limit, 37.5)

        p.speed_limit_pub.reset_mock()
        for nav in (
            None,
            {'action_id': 'a1', 'state': 'accepting', 'target': target, 'speed': 0.2},
            {'action_id': 'a1', 'state': 'canceling', 'target': target, 'speed': 0.2},
        ):
            p.nav = nav
            with patch('controlled_spatial.time.monotonic', lambda: fake_now):
                p._publish_speed_limit()
        p.speed_limit_pub.publish.assert_not_called()

    def test_invalid_speed_rejected_before_pausing_base_servo_or_sending_goal(self):
        p = self.plugin
        fake_now = 100.0
        self._set_pose(0.0, 0.0, fake_now, fake_now)
        p.store.tag('P1', 'room', {'x': 2.0, 'y': 0.0, 'yaw': 0.0}, '')
        servo = Mock()
        p.base_device = SimpleNamespace(
            _base_gate=nullcontext(),
            _base_servo=servo,
            base_check_available=Mock(),
        )
        p.client = Mock()
        with patch('controlled_spatial.time.monotonic', lambda: fake_now):
            for bad in (0.05, 0.5, float('nan'), float('inf')):
                for action, extra in (
                    ('navigate_to_tag', {'tag_name': 'P1'}),
                    ('navigate_to_pose', {'x': 2.0, 'y': 0.0, 'yaw': 0.0}),
                ):
                    res = p.dispatch(action, {**extra, 'speed': bad})
                    self.assertEqual(res['state'], 'error')
                    self.assertIsNone(p.nav)
        servo.pause_for_explicit_command.assert_not_called()
        p.client.send_goal_async.assert_not_called()

    def test_dispatch_passes_default_and_explicit_speed_to_navigate(self):
        p = self.plugin
        fake_now = 100.0
        self._set_pose(0.0, 0.0, fake_now, fake_now)
        p.store.tag('P1', 'room', {'x': 2.0, 'y': 0.0, 'yaw': 0.0}, '')
        p._navigate = Mock(return_value={'status': 'accepted'})
        with patch('controlled_spatial.time.monotonic', lambda: fake_now):
            p.dispatch('navigate_to_tag', {'tag_name': 'P1'})
            self.assertAlmostEqual(p._navigate.call_args.args[1], 0.4)
            p.dispatch('navigate_to_pose', {'x': 2.0, 'y': 0.0, 'yaw': 0.0, 'speed': 0.2})
            self.assertAlmostEqual(p._navigate.call_args.args[1], 0.2)

    def test_invalid_speed_config_raises_value_error(self):
        root = Path(self.tmp.name)
        base = {'native_slam_pcd_dir': str(root / 'm2'), 'native_slam_db_path': str(root / 'd2.db')}
        for override in (
            {'navigation_max_speed_mps': 0.05},
            {'approach_speed_mps': 0.05},
            {'navigation_max_speed_mps': 0.2, 'approach_speed_mps': 0.3},
            {'approach_distance_m': -0.1},
            {'navigation_max_speed_mps': float('nan')},
        ):
            with self.assertRaises(ValueError):
                ControlledSpatialPlugin({**base, **override}, 'test', None)

    def test_finish_resets_speed_limit_only_for_active_nav_and_logs_publish_error(self):
        p = self.plugin
        p._notify = Mock()
        nav = {'action_id': 'a1', 'state': 'navigating', 'target': {'x': 1.0, 'y': 0.0, 'yaw': 0.0}, 'speed': 0.2}
        other = {'action_id': 'a2', 'state': 'navigating', 'target': {'x': 2.0, 'y': 0.0, 'yaw': 0.0}, 'speed': 0.2}
        p.nav = nav

        p._finish(other, 'cancelled', 'stale')
        p.speed_limit_pub.publish.assert_not_called()
        self.assertIs(p.nav, nav)

        p._finish(nav, 'completed', 'done')
        p.speed_limit_pub.publish.assert_called_once()
        self.assertEqual(p.speed_limit_pub.publish.call_args.args[0].speed_limit, 0.0)
        self.assertEqual(p.last_navigation['status'], 'completed')

        nav2 = {'action_id': 'a3', 'state': 'navigating', 'target': {'x': 3.0, 'y': 0.0, 'yaw': 0.0}, 'speed': 0.2}
        p.nav = nav2
        p.speed_limit_pub.publish.side_effect = RuntimeError('pub failed')
        with patch('builtins.print') as log:
            p._finish(nav2, 'error', 'aborted')
        self.assertIsNone(p.nav)
        self.assertEqual(p.last_navigation['action_id'], 'a3')
        self.assertEqual(p.last_navigation['status'], 'error')
        self.assertIn('pub failed', log.call_args.args[0])

    def test_schema_and_action_params_expose_speed(self):
        root = Path(self.tmp.name)
        custom = ControlledSpatialPlugin({
            'native_slam_pcd_dir': str(root / 'm3'),
            'native_slam_db_path': str(root / 'd3.db'),
            'navigation_max_speed_mps': 0.3,
        }, 'test', None)
        try:
            schema = custom.get_tool()['inputSchema']
            speed_prop = schema['properties']['speed']
            self.assertEqual(speed_prop['type'], 'number')
            self.assertEqual(speed_prop['minimum'], 0.1)
            self.assertEqual(speed_prop['maximum'], 0.3)
            self.assertIn('m/s', speed_prop['description'])
            self.assertEqual(schema['x-action-params']['navigate_to_tag']['params'], ['tag_name', 'speed'])
            self.assertEqual(schema['x-action-params']['navigate_to_pose']['params'], ['x', 'y', 'yaw', 'speed'])
        finally:
            custom.store.conn.close()


if __name__ == '__main__':
    unittest.main()
