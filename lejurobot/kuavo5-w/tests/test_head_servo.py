"""ROS2 navi head_cmd stream -> guarded ROS1 Kuavo 5-W head, tested offline."""
import json
import math
import sys
import time
import types
import unittest
from unittest.mock import patch

import test_driver as fixtures
from test_driver import wait_until
from head_servo import HeadServo, build_descriptor
from common.control import parse_descriptor


class HeadServoTests(unittest.TestCase):
    def setUp(self):
        fixtures.DriverContractTests.setUp(self)
        self.node.create_subscription = lambda kind, topic, callback, depth: callback
        self.node.destroy_subscription = lambda subscription: None
        self.bundle.spatial.start_chassis = lambda: {'state': 'running'}
        self.bundle.spatial.startup_status = lambda: {'state': 'running'}
        self.servo = self.bundle.head_servo
        self.seq = 0

    tearDown = fixtures.DriverContractTests.tearDown
    call = fixtures.DriverContractTests.call

    def start(self, topic='/actucore/navi/head_cmd'):
        with patch.dict(sys.modules, {'std_msgs.msg': fixtures.std}):
            return self.call('head_servo', 'start', input_topic=topic)

    def send(self, values=(0.0, 0.0, 0.0, 0.0, 0.2, 0.4), **changes):
        self.seq += 1
        now = int(time.time() * 1000)
        message = {
            'schema': 'motus.control/1',
            'mode': 'twist',
            'dof': 6,
            'source': 'test_navi',
            'seq': self.seq,
            'stamp_ms': now,
            'obs_stamp_ms': now,
            'ttl_ms': 400,
            'priority': 50,
            'values': list(values),
        }
        message.update(changes)
        self.servo._receive(types.SimpleNamespace(data=json.dumps(message)))

    def head_cmds(self):
        return [p[2]['joint_data'] for p in self.ros.published if p[0] == '/cmd_head_vel']

    def test_descriptor_schema_and_lifecycle_without_input(self):
        descriptor = parse_descriptor(build_descriptor())
        self.assertEqual(descriptor.mode, 'twist')
        self.assertEqual(descriptor.dof, 6)
        self.assertEqual(descriptor.lower[:4], (0.0, 0.0, 0.0, 0.0))
        self.assertEqual(descriptor.upper[:4], (0.0, 0.0, 0.0, 0.0))
        tool = self.servo.tool()
        self.assertEqual(tool['topic_in'][0]['format'], 'control/head_velocity')
        self.assertEqual(self.call('head_servo', 'start')['state'], 'error')
        result = self.start()
        self.assertEqual(result['state'], 'ready')
        self.assertEqual(result['stream_state'], 'running')
        self.assertEqual(result['control_interface']['frame'], 'head_link')
        time.sleep(.08)
        self.assertFalse(self.ros.published)
        self.assertEqual(self.call('head_servo', 'stop'), {'state': 'idle'})

    def test_stream_publishes_native_head_vel_and_clamps_outward_at_soft_limits(self):
        self.start()
        # Keep measured joints fresh at 0 deg while commanding positive wz (left) and wy (down).
        self.ros.raw()
        self.send(values=(0.0, 0.0, 0.0, 0.0, 0.3, 0.4))
        self.assertTrue(wait_until(lambda: self.servo._applied == 1))
        cmds = self.head_cmds()
        self.assertTrue(cmds)
        yaw_deg_s, pitch_deg_s = cmds[-1]
        self.assertGreater(yaw_deg_s, 0.0)
        self.assertGreater(pitch_deg_s, 0.0)
        # Scaled by CMD_HEAD_VEL_SCALE (0.4) to compensate WBC dt_min=0.005s.
        self.assertAlmostEqual(yaw_deg_s, math.degrees(0.4) * 0.4, places=3)
        self.assertAlmostEqual(pitch_deg_s, math.degrees(0.3) * 0.4, places=3)
        # At +yaw soft limit (+28 deg), outward (+wz) is zeroed while inward (-wz) is allowed.
        self.ros.raw(q=[0.0] * 18 + [math.radians(28.0), 0.0])
        self.send(values=(0.0, 0.0, 0.0, 0.0, 0.25, 0.35))
        self.assertTrue(wait_until(lambda: self.servo._applied == 2))
        self.assertEqual(self.head_cmds()[-1][0], 0.0)
        self.assertGreater(self.head_cmds()[-1][1], 0.0)
        self.ros.raw(q=[0.0] * 18 + [math.radians(28.0), 0.0])
        self.send(values=(0.0, 0.0, 0.0, 0.0, 0.0, 0.0))
        self.assertTrue(wait_until(lambda: self.servo._applied == 3))
        self.ros.raw(q=[0.0] * 18 + [math.radians(28.0), 0.0])
        self.send(values=(0.0, 0.0, 0.0, 0.0, 0.0, -0.3))
        self.assertTrue(wait_until(lambda: self.servo._applied == 4))
        self.assertLess(self.head_cmds()[-1][0], 0.0)
        # Watchdog holds and releases head lease after TTL/watchdog expires.
        self.assertTrue(wait_until(lambda: self.servo._lease is None, timeout=2.0))
        self.assertEqual(self.ros.published[-1][0], '/cmd_head_vel')
        self.assertEqual(self.ros.published[-1][2], {'joint_data': [0.0, 0.0]})

    def test_missing_obs_stamp_ms_or_nonzero_linear_axes_are_rejected(self):
        self.start()
        self.ros.raw()
        # Missing obs_stamp_ms must be rejected by ControlSink(require_observation=True).
        self.seq += 1
        now = int(time.time() * 1000)
        no_obs = {
            'schema': 'motus.control/1', 'mode': 'twist', 'dof': 6,
            'source': 'test_navi', 'seq': self.seq, 'stamp_ms': now,
            'ttl_ms': 400, 'priority': 50, 'values': [0.0, 0.0, 0.0, 0.0, 0.2, 0.2],
        }
        self.servo._receive(types.SimpleNamespace(data=json.dumps(no_obs)))
        self.assertTrue(wait_until(lambda: self.servo._last is not None))
        self.assertEqual(self.servo._last['verdict'], 'rejected')
        self.assertFalse(self.head_cmds())
        # Non-zero vx on head_servo must also be rejected.
        self.send(values=(0.2, 0.0, 0.0, 0.0, 0.0, 0.2))
        self.assertTrue(wait_until(lambda: self.servo._last['reason'] != no_obs))
        self.assertFalse(self.head_cmds())

    def test_explicit_head_command_preempts_head_servo_and_concurrent_base_servo_works(self):
        self.start()
        with patch.dict(sys.modules, {'std_msgs.msg': fixtures.std}):
            base_res = self.call('base_servo', 'start', input_topic='/actucore/navi/cmd')
        self.assertEqual(base_res['state'], 'ready')
        self.ros.raw()
        self.send(values=(0.0, 0.0, 0.0, 0.0, 0.0, 0.4))
        self.assertTrue(wait_until(lambda: self.servo._applied == 1))
        # Explicit head move_pos preempts head_servo without blocking base_servo.
        move = self.call('head', 'move_pos', yaw=5.0)
        self.assertEqual(move['state'], 'executing')
        self.assertEqual(self.call('head_servo', 'info')['state'], 'paused')
        # Resume while head is active must be rejected.
        self.assertEqual(self.call('head_servo', 'resume')['state'], 'error')

    def test_valid_gesture_pauses_servo_until_explicit_resume(self):
        self.bundle.plugins.append(fixtures.driver.HeadGesturePlugin(self.bundle))
        self.bundle._enabled.add('head_gesture')
        self.start()
        self.ros.raw()
        self.send()
        self.assertTrue(wait_until(lambda: self.servo._applied == 1))
        self.assertEqual(self.call('head_gesture', 'nod', cycles=0)['state'], 'error')
        self.assertEqual(self.call('head_servo', 'info')['state'], 'running')
        gesture = self.call('head_gesture', 'nod')
        self.assertEqual(gesture['state'], 'executing', gesture)
        self.bundle.action_response_sent(gesture['action_id'])
        self.assertEqual(self.call('head_servo', 'info')['state'], 'paused')
        self.assertEqual(self.call('head_servo', 'resume')['state'], 'error')
        self.assertEqual(self.call('head_gesture', 'cancel')['state'], 'idle')
        self.assertEqual(self.call('head_servo', 'info')['state'], 'paused')
        self.assertEqual(self.call('head_servo', 'resume')['state'], 'running')

    def test_dry_run_mode_never_publishes_to_ros1(self):
        dry = HeadServo(self.bundle, self.node, {'dry_run': True})
        self.bundle.head_servo = dry
        self.servo = dry
        res = self.start()
        self.assertEqual(res['state'], 'ready')
        self.assertTrue(res['control_interface']['dry_run'])
        self.send(values=(0.0, 0.0, 0.0, 0.0, 0.2, 0.3))
        self.assertTrue(wait_until(lambda: dry._dry_run_applied == 1))
        self.assertFalse(self.ros.published)
        dry.close()

    def test_config_rejects_limits_exceeding_v63_hardware_envelope(self):
        with self.assertRaises(ValueError):
            HeadServo(self.bundle, self.node, {'yaw_max_deg': 45.0})
        with self.assertRaises(ValueError):
            HeadServo(self.bundle, self.node, {'pitch_min_deg': -30.0})
        with self.assertRaises(ValueError):
            HeadServo(self.bundle, self.node, {'dry_run': 'yes'})

    def test_legacy_plugins_config_defaults_head_servo_on_with_head(self):
        enabled_bundle = fixtures.driver.KuavoBundle({'plugins': {'head': {'enabled': True}}},
                                                     'test_robot', self.ros, self.node)
        try:
            self.assertIn('head_servo', [t['name'] for t in enabled_bundle.get_all_tools()])
        finally:
            enabled_bundle.close()

        disabled_bundle = fixtures.driver.KuavoBundle(
            {'plugins': {'head': {'enabled': True}, 'head_servo': {'enabled': False}}},
            'test_robot', self.ros, self.node)
        try:
            self.assertNotIn('head_servo', [t['name'] for t in disabled_bundle.get_all_tools()])
            self.assertIsNone(disabled_bundle.dispatch('head_servo', {'action': 'info'}))
        finally:
            disabled_bundle.close()

        no_head_bundle = fixtures.driver.KuavoBundle({'plugins': {'head': {'enabled': False}}},
                                                     'test_robot', self.ros, self.node)
        try:
            self.assertNotIn('head_servo', [t['name'] for t in no_head_bundle.get_all_tools()])
        finally:
            no_head_bundle.close()

    def test_waits_for_background_chassis_start_instead_of_pausing(self):
        self.start()
        self.ros.raw()
        in_progress = [True]
        with patch.object(self.bundle.spatial, 'chassis_start_in_progress', side_effect=lambda: in_progress[0]):
            self.send(values=(0.0, 0.0, 0.0, 0.0, 0.2, 0.3))
            time.sleep(0.15)
            self.assertEqual(self.call('head_servo', 'info')['state'], 'running')
            self.assertEqual(self.servo._applied, 0)
            in_progress[0] = False
            self.ros.raw()
            self.send(values=(0.0, 0.0, 0.0, 0.0, 0.2, 0.3))
            self.assertTrue(wait_until(lambda: self.servo._applied == 1))
            self.assertEqual(self.call('head_servo', 'info')['state'], 'running')


if __name__ == '__main__':
    unittest.main()
