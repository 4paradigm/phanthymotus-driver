"""Cross-card controller handoff and independent-resource regressions."""
import time
import unittest
from unittest.mock import patch

import test_driver as fixtures
from test_driver import driver, wait_until


class ControlOwnershipTests(unittest.TestCase):
    setUp = fixtures.DriverContractTests.setUp
    tearDown = fixtures.DriverContractTests.tearDown
    call = fixtures.DriverContractTests.call

    def reserve(self, tool, channel):
        return self.bundle.start_motion(channel, tool, (3,), lambda: None, notify=False)

    def release_all(self):
        self.bundle.spatial._task = None
        self.bundle.spatial._uncertain = False
        self.bundle.tracker.cancel_all('test_done')

    def test_every_motion_card_normalizes_all_vendor_modes_to_shared_base_arm(self):
        for tool, channel in (('base_drive', 'base'), ('base_servo', 'base'),
                              ('controlled_spatial', 'base'), ('arm', 'arms'),
                              ('leg', 'lower_body'), ('head', 'head')):
            for mode in range(5):
                with self.subTest(tool=tool, mode=mode):
                    self.ros.emit('/mobile_manipulator/lb_mpc_control_mode', mode)
                    self.ros.sent_services.clear()
                    lease = self.reserve(tool, channel)
                    self.assertEqual(lease[-1]['mode'], 3)
                    changes = [s for s in self.ros.sent_services if s[0] == '/mobile_manipulator_mpc_control']
                    self.assertEqual([s[2]['control_mode'] for s in changes], [] if mode == 3 else [3])
                    self.assertTrue(self.bundle.tracker.current(channel, lease[0]))
                    self.release_all()

    def test_latched_velocity_state_does_not_expire_and_block_a_parallel_arm(self):
        arm = self.reserve('arm', 'arms')
        self.bundle.state._seen['upper_velocity_enabled'] = time.monotonic()-60
        base = self.reserve('base_drive', 'base')
        self.assertFalse(self.ros.sent_services)
        self.assertTrue(self.bundle.tracker.current('arms', arm[0]))
        self.assertTrue(self.bundle.tracker.current('base', base[0]))

    def test_reconnect_drops_latched_velocity_authority_and_requires_new_feedback(self):
        self.ros.connection = (True, 2)
        self.assertIsNone(self.bundle.state.read('upper_velocity_enabled')[0])
        self.bundle.sensors.discover()
        self.ros.raw()
        self.ros.emit('/enable_control_state', True)
        self.ros.emit('/mobile_manipulator/lb_mpc_control_mode', 3)
        self.bundle.state.verify_enable()
        original = self.ros.call_service
        def missing_velocity_feedback(service, *args):
            if service == '/enable_vel_control':
                return {'success': True}
            return original(service, *args)
        with patch.object(self.ros, 'call_service', side_effect=missing_velocity_feedback), \
             patch.object(driver, 'CONTROL_TIMEOUT_S', .03):
            result = self.call('base_drive', 'move', vx=.1, duration=1)
        self.assertEqual(result['state'], 'error')
        self.assertIn('upper_velocity_enabled', result['error'])
        self.assertFalse(any(p[0]=='/cmd_vel' and p[2]['linear']['x'] for p in self.ros.published))

    def test_base_handoffs_preserve_all_independent_resources_in_both_directions(self):
        for tool, enabled in (('controlled_spatial', False), ('base_drive', True), ('base_servo', True)):
            with self.subTest(tool=tool):
                self.ros.emit('/enable_vel_control_state', not enabled)
                leases = {channel: self.reserve(name, channel) for name, channel in
                          (('arm', 'arms'), ('head', 'head'), ('leg', 'lower_body'))}
                original = self.ros.wait_service
                def wait(pending, timeout, cancelled=None):
                    # Independent workers must remain authorized during the service wait.
                    self.bundle.state.require_motion((3,))
                    return original(pending, timeout, cancelled)
                with patch.object(self.ros, 'wait_service', side_effect=wait):
                    base = self.reserve(tool, 'base')
                self.assertEqual(base[-1]['mode'], 3)
                self.assertIs(self.bundle.state.read('upper_velocity_enabled')[0], enabled)
                for channel, lease in leases.items():
                    self.assertTrue(self.bundle.tracker.current(channel, lease[0]))
                self.assertFalse(any(s[0] in ('/enable_control', '/mobile_manipulator_mpc_control')
                                     for s in self.ros.sent_services))
                self.release_all()
                self.ros.sent_services.clear()

    def test_confirmed_native_navigation_allows_independent_cards_without_taking_base_back(self):
        nav = self.reserve('controlled_spatial', 'base')
        spatial = self.bundle.spatial
        spatial._task = {'action_id': nav[0], 'task_id': 'native-1'}
        self.ros.sent_services.clear()
        try:
            for name, channel in (('arm', 'arms'), ('head', 'head'), ('leg', 'lower_body')):
                self.reserve(name, channel)
            self.assertFalse(self.ros.sent_services)
            self.assertIs(self.bundle.state.read('upper_velocity_enabled')[0], False)
            owners = self.bundle.control_ownership()
            self.assertEqual(owners['active_resources'], {'base': 'controlled_spatial',
                             'arms': 'arm', 'head': 'head', 'lower_body': 'leg'})
            self.assertTrue(self.bundle.tracker.current('base', nav[0]))
        finally:
            self.release_all()

    def test_real_card_workers_can_run_alongside_confirmed_native_navigation(self):
        import tempfile
        from controlled_spatial import SpatialStore
        from test_controlled_spatial import Client
        with tempfile.TemporaryDirectory() as folder:
            self.bundle.spatial.client = client = Client()
            self.bundle.spatial.store = SpatialStore(folder+'/db')
            client.check = {'success': True, 'status': 1, 'arrived': False}
            nav = self.call('controlled_spatial', 'navigate_to_pose', x=1, y=2, yaw=.3)
            self.assertEqual(nav['state'], 'executing')
            self.assertTrue(wait_until(lambda: (self.bundle.spatial._task or {}).get('task_id')))
            results = [self.call('arm', 'set', left_joint_2_rad=.2),
                       self.call('head', 'move_pos', yaw=5),
                       self.call('leg', 'set', waist_yaw_deg=5)]
            self.assertTrue(all(r['state']=='executing' for r in results), results)
            time.sleep(.15)
            self.assertFalse(self.callbacks)
            self.assertTrue(self.bundle.tracker.current('base', nav['action_id']))
            self.assertIs(self.bundle.state.read('upper_velocity_enabled')[0], False)
            self.assertFalse(any(s[0] in ('/enable_control', '/mobile_manipulator_mpc_control')
                                 for s in self.ros.sent_services))
            self.assertEqual(self.call('controlled_spatial', 'stop_nav')['state'], 'paused')

    def test_uncertain_or_orphan_native_navigation_still_blocks_new_motion_without_pausing(self):
        spatial = self.bundle.spatial
        for uncertain, active, task_id in ((True, True, 'native-1'), (False, False, 'native-1'),
                                           (False, True, None)):
            with self.subTest(uncertain=uncertain, active=active, task_id=task_id):
                nav = self.reserve('controlled_spatial', 'base')
                spatial._task = {'action_id': nav[0], 'task_id': task_id}
                spatial._uncertain = uncertain
                if not active:
                    self.bundle.tracker.cancel_all('orphan')
                before = list(self.ros.sent_services)
                try:
                    with self.assertRaisesRegex(RuntimeError, 'native navigation'):
                        self.reserve('head', 'head')
                    self.assertEqual(self.ros.sent_services, before)
                    self.assertFalse(self.bundle.state.motion_blocked)
                finally:
                    self.release_all()

    def test_base_only_startup_and_mapping_handoff_do_not_pause_independent_actions(self):
        arm = self.reserve('arm', 'arms')
        token, _, _ = self.bundle._begin_control('prepare_chassis')
        try:
            self.bundle.state.require_motion((3,))
            self.assertTrue(self.bundle.tracker.current('arms', arm[0]))
        finally:
            self.bundle._end_control(token)
        self.ros.emit('/enable_vel_control_state', False)
        self.bundle.prepare_mapping_velocity(self.bundle._stop_epoch)
        self.bundle.state.require_motion((3,))
        self.assertTrue(self.bundle.tracker.current('arms', arm[0]))
        self.assertIs(self.bundle.state.read('upper_velocity_enabled')[0], True)

    def test_mapping_route_cannot_override_uncertain_navigation(self):
        self.bundle.spatial._uncertain = True
        before = list(self.ros.sent_services)
        try:
            with self.assertRaisesRegex(RuntimeError, 'native navigation'):
                self.bundle.prepare_mapping_velocity(self.bundle._stop_epoch)
            self.assertEqual(self.ros.sent_services, before)
        finally:
            self.bundle.spatial._uncertain = False

    def test_an_external_velocity_handoff_aborts_base_drive_before_more_velocity_commands(self):
        result = self.call('base_drive', 'move', vx=.1, duration=1)
        self.assertEqual(result['state'], 'executing')
        self.ros.emit('/enable_vel_control_state', False)
        self.assertTrue(wait_until(lambda: bool(self.callbacks)))
        self.assertEqual(self.callbacks[0][2], 'error')
        self.assertIn('ownership changed', self.callbacks[0][3]['reason'])
        self.assertIs(self.bundle.state.read('control_enabled')[0], False)

    def test_ownership_info_is_read_only_for_all_motion_cards(self):
        for name in ('base_drive', 'base_servo', 'controlled_spatial', 'arm', 'leg', 'head'):
            # Spatial info reads the factory web state; the ownership itself must not perform I/O.
            if name == 'controlled_spatial':
                info = self.bundle.control_ownership()
            else:
                info = self.call(name, 'info')['control_ownership']
            self.assertEqual(info['mode_policy'], 'BaseArm')
            self.assertEqual(info['required_mode'], 3)
        self.assertFalse(self.ros.sent_services)
        self.assertFalse(self.ros.published)

    def _make_real_whole_body_servo(self):
        import json
        import sys
        import types
        from whole_body_servo import WholeBodyServo

        if 'std_msgs.msg' not in sys.modules:
            try:
                import std_msgs.msg  # noqa: F401
            except ImportError:
                std_msgs = types.ModuleType('std_msgs')
                std_msgs.__path__ = []
                std_msgs_msg = types.ModuleType('std_msgs.msg')

                class _String:
                    data = ''

                std_msgs_msg.String = _String
                std_msgs.msg = std_msgs_msg
                sys.modules['std_msgs'] = std_msgs
                sys.modules['std_msgs.msg'] = std_msgs_msg

        class _StubNode:
            def create_subscription(self, msg_type, topic, cb, qos):
                return (topic, cb)

            def destroy_subscription(self, sub):
                pass

            def create_publisher(self, msg_type, topic, qos):
                class _Pub:
                    def publish(self, msg):
                        pass
                return _Pub()

        servo = WholeBodyServo(self.bundle, node=_StubNode())
        self.bundle.whole_body_servo = servo
        # Provide runtime URDF head limits on the test harness so _get_verified_bounds succeeds
        servo._read_runtime_urdf = lambda: (
            '<robot name="kuavo">'
            '<joint name="zhead_1_joint" type="revolute"><limit lower="-0.5236" upper="0.5236"/></joint>'
            '<joint name="zhead_2_joint" type="revolute"><limit lower="-0.4363" upper="0.4363"/></joint>'
            '</robot>'
        )
        return servo, json

    def _fresh_wb_msg(self, json_mod, values, *, seq=1, stamp_offset_ms=0.0):
        now_ms = time.time() * 1000.0 + stamp_offset_ms
        payload = {
            'schema': 'motus.control/1',
            'seq': seq,
            'stamp_ms': now_ms,
            'obs_stamp_ms': now_ms,
            'ttl_ms': 300,
            'source': 'test_control_ownership',
            'priority': 50,
            'mode': 'joint_position',
            'dof': len(values),
            'values': list(values),
        }

        class _Msg:
            data = json_mod.dumps(payload)

        return _Msg()

    def test_whole_body_servo_acquires_three_channels_on_real_bundle_and_keeps_base_independent(self):
        servo, json_mod = self._make_real_whole_body_servo()
        self.ros.raw()
        try:
            res = servo.dispatch('start', {'input_topic': '/actucore/spatial/cmd'})
            self.assertEqual(res['state'], 'ready', res)
            # Refresh simulated sensor timestamp after start (first rclpy import in container can exceed 0.3s)
            self.ros.raw()
            q0, _, _ = self.bundle.sensors.joint_positions()
            target = list(q0)
            target[4] += 0.005
            servo._on_ros_msg(self._fresh_wb_msg(json_mod, target, seq=1))
            self.assertTrue(wait_until(lambda: servo.dispatch('info')['applied_count'] >= 1, timeout=1.5))
            owners = self.bundle.control_ownership()
            self.assertIn('whole_body_servo', owners['head_exclusive'])
            self.assertEqual(owners['active_resources'].get('arms'), 'whole_body_servo')
            self.assertEqual(owners['active_resources'].get('lower_body'), 'whole_body_servo')
            self.assertEqual(owners['active_resources'].get('head'), 'whole_body_servo')
            # Independent base channel remains available while whole_body_servo holds upper+lower body
            base_lease = self.reserve('base_drive', 'base')
            self.assertTrue(self.bundle.tracker.current('base', base_lease[0]))
            # Dispatching head_servo start through bundle.dispatch preempts whole_body_servo cooperatively
            self.bundle._enabled.add('head_servo')
            self.bundle.dispatch('head_servo', {'action': 'start', 'input_topic': '/navi/head_vel'})
            self.assertTrue(servo.dispatch('info')['paused'])
            owners_after = self.bundle.control_ownership()['active_resources']
            self.assertNotIn('arms', owners_after)
            self.assertNotIn('lower_body', owners_after)
            self.assertNotIn('head', owners_after)
        finally:
            servo.close()
            self.release_all()

    def test_whole_body_servo_preempt_and_stale_frame_on_real_start_motion(self):
        servo, json_mod = self._make_real_whole_body_servo()
        self.ros.raw()
        try:
            res = servo.dispatch('start', {'input_topic': '/actucore/spatial/cmd'})
            self.assertEqual(res['state'], 'ready', res)
            self.ros.raw()
            q0, _, _ = self.bundle.sensors.joint_positions()
            # 1. Preempt inside real start_motion (while real tracker.lock RLock is active) must NOT latch uncertain
            orig_wait = self.bundle.wait_mode_feedback
            self.ros.emit('/mobile_manipulator/lb_mpc_control_mode', 1)

            def _preempt_during_mode(*args, **kwargs):
                servo.preempt()
                return orig_wait(*args, **kwargs)

            with patch.object(self.bundle, 'wait_mode_feedback', side_effect=_preempt_during_mode):
                target = list(q0)
                target[4] += 0.005
                servo._on_ros_msg(self._fresh_wb_msg(json_mod, target, seq=1))
                self.assertTrue(wait_until(lambda: servo.dispatch('info')['paused'] is True, timeout=1.5))
            self.assertFalse(self.bundle.state.motion_send_uncertain)
            self.assertEqual(self.bundle.control_ownership()['active_resources'], {})

            # 2. Command that ages out during a slow start_motion holds measured pose instead of executing stale target
            servo.dispatch('stop')
            self.ros.emit('/mobile_manipulator/lb_mpc_control_mode', 3)
            self.ros.raw()
            self.assertEqual(servo.dispatch('start', {'input_topic': '/actucore/spatial/cmd'})['state'], 'ready')
            self.ros.published.clear()
            orig_start = self.bundle.start_motion

            def _age_cmd_before_publish(channel, tool, modes, publish, validate=None, request_epoch=None, notify=True):
                def _aged_publish():
                    # Simulate 1.0s delay inside start_motion before publish() runs so ControlSink's
                    # own freshness check drops the queued command after lease acquisition.
                    return publish()
                return orig_start(channel, tool, modes, _aged_publish, validate=validate, request_epoch=request_epoch, notify=notify)

            target2 = list(q0)
            target2[4] += 0.015  # distinct from q0[4]
            prev_holds = servo.dispatch('info')['hold_count']
            prev_applied = servo.dispatch('info')['applied_count']
            with patch.object(self.bundle, 'start_motion', side_effect=_age_cmd_before_publish):
                # Message already 1.0s old -> lease publishes measured-pose hold q0, then ControlSink drops stale cmd
                servo._on_ros_msg(self._fresh_wb_msg(json_mod, target2, seq=2, stamp_offset_ms=-1000.0))
                self.assertTrue(wait_until(lambda: servo.dispatch('info')['hold_count'] > prev_holds, timeout=1.5))
                self.assertTrue(wait_until(lambda: (servo.dispatch('info').get('last_outcome') or {}).get('verdict') == 'dropped', timeout=1.5))
            self.assertFalse(self.bundle.state.motion_send_uncertain)
            self.assertEqual(servo.dispatch('info')['applied_count'], prev_applied)
            arm_msgs = [p[2]['position'][0] for p in self.ros.published if p[0] == '/kuavo_arm_traj']
            self.assertTrue(arm_msgs)
            # Published frame must be measured q0[4] (deg), NOT stale target2[4],
            # and sink._last_values[4] stays at q0[4] (never advanced to stale target2[4]).
            import math
            self.assertAlmostEqual(arm_msgs[0], math.degrees(q0[4]), places=3)
            self.assertAlmostEqual(servo._sink._last_values[4], q0[4], places=5)
        finally:
            servo.close()
            self.release_all()

    def test_whole_body_servo_concurrent_bundle_pause_while_ticking_does_not_deadlock(self):
        import threading

        servo, json_mod = self._make_real_whole_body_servo()
        self.ros.raw()
        try:
            res = servo.dispatch('start', {'input_topic': '/actucore/spatial/cmd'})
            self.assertEqual(res['state'], 'ready', res)
            self.ros.raw()
            q0, _, _ = self.bundle.sensors.joint_positions()
            target = list(q0)
            target[4] += 0.005
            servo._on_ros_msg(self._fresh_wb_msg(json_mod, target, seq=1))
            self.assertTrue(wait_until(lambda: servo.dispatch('info')['applied_count'] >= 1, timeout=1.5))

            # Drive continuous ticks while repeatedly calling real bundle.pause() from another thread;
            # any lock-order inversion between tracker.lock and servo._lock/_pub_lock would deadlock here.
            stop_feed = threading.Event()

            def _feed():
                seq = 2
                while not stop_feed.is_set():
                    self.ros.raw()
                    servo._on_ros_msg(self._fresh_wb_msg(json_mod, target, seq=seq))
                    seq += 1
                    time.sleep(0.005)

            feeder = threading.Thread(target=_feed, daemon=True)
            feeder.start()
            try:
                pause_done = threading.Event()

                def _do_pause():
                    self.bundle.pause('test_concurrent_pause')
                    pause_done.set()

                pauser = threading.Thread(target=_do_pause, daemon=True)
                pauser.start()
                self.assertTrue(pause_done.wait(timeout=2.0), 'bundle.pause() deadlocked against whole_body_servo worker')
                pauser.join(timeout=1.0)
            finally:
                stop_feed.set()
                feeder.join(timeout=1.0)

            self.assertTrue(servo.dispatch('info')['paused'])
            self.assertEqual(self.bundle.control_ownership()['active_resources'], {})
        finally:
            servo.close()
            self.release_all()

    def test_whole_body_servo_stale_baseline_during_preparation_does_not_pause_bundle(self):
        """Transient baseline drop during start_motion preparation must NOT trip bundle.pause()."""
        servo, json_mod = self._make_real_whole_body_servo()
        self.ros.raw()
        orig_jp = self.bundle.sensors.joint_positions
        try:
            res = servo.dispatch('start', {'input_topic': '/actucore/spatial/cmd'})
            self.assertEqual(res['state'], 'ready', res)
            q0, _, _ = orig_jp()
            target = list(q0)
            target[4] += 0.005

            # Force start_motion down the real preparation path (mode != 3) and expire
            # sensor feedback only AFTER the pre-flight check passes (inside _publish_initial).
            self.bundle.state.mode = 2
            calls = {'n': 0}

            def _stale_after_preflight():
                calls['n'] += 1
                if calls['n'] >= 2:
                    return (q0, time.monotonic() - 10.0, None)
                return orig_jp()

            self.bundle.sensors.joint_positions = _stale_after_preflight
            servo._on_ros_msg(self._fresh_wb_msg(json_mod, target, seq=1))
            self.assertTrue(
                wait_until(lambda: (servo.dispatch('info').get('last_outcome') or {}).get('verdict') == 'dropped', timeout=2.0)
            )
            info = servo.dispatch('info')
            self.assertFalse(info['paused'])
            self.assertFalse(self.bundle.state.motion_blocked)
            self.assertEqual(self.bundle.control_ownership()['active_resources'], {})
        finally:
            self.bundle.sensors.joint_positions = orig_jp
            servo.close()
            self.release_all()


if __name__ == '__main__':
    unittest.main()
