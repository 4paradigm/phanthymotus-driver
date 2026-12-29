"""Kuavo gesture execution against the driver's simulated ROS and ACP endpoints."""
import math
import threading
import time
import unittest
from unittest.mock import patch

import test_driver as fixtures
from common.vendor_runtime import marked_strings
from test_driver import wait_until


gestures = fixtures.driver.gestures
POSITION = '/robot_head_motion_data'


class HeadGestureTests(unittest.TestCase):
    call = fixtures.DriverContractTests.call
    tearDown = fixtures.DriverContractTests.tearDown

    def setUp(self):
        fixtures.DriverContractTests.setUp(self)
        self.addCleanup(self.callback_patch.stop)

    def start_motion(self, action, **params):
        reply = self.call('head_gesture', action, **params)
        self.assertEqual(reply['state'], 'executing', reply)
        self.assertEqual(marked_strings(reply), [reply['action_id']])
        self.bundle.action_response_sent(reply['action_id'])
        return reply['action_id']

    def targets(self):
        return [msg['joint_data'] for topic, _, msg in self.ros.published if topic == POSITION]

    def measured(self, yaw, raw_pitch):
        self.ros.raw(q=[0.] * 18 + [math.radians(yaw), math.radians(raw_pitch)])

    def assert_terminal(self, aid, status):
        self.assertTrue(wait_until(lambda: self.callbacks))
        self.assertEqual([event[:3] for event in self.callbacks], [(aid, 'head_gesture', status)])
        self.assertNotIn('head', self.bundle.tracker._active)

    def follow_motion(self, action, start=(0., 0.), *, feedback=None, expected='completed', **params):
        self.measured(*start)
        aid = self.start_motion(action, **params)

        refresh = time.monotonic() + 1.

        def echo():
            nonlocal refresh
            if time.monotonic() >= refresh:
                self.bundle.sensors.discover()
                self.bundle.state.verify_enable()
                refresh = time.monotonic() + 1.
            self.ros.emit('/mobile_manipulator/lb_mpc_control_mode', 3)
            positions = self.targets()
            pose = positions[-1] if positions else start
            self.measured(*(feedback(*pose) if feedback else pose))
            return bool(self.callbacks)

        self.assertTrue(wait_until(echo, timeout=10.), self.targets())
        self.assert_terminal(aid, expected)
        positions = self.targets()
        if expected == 'completed':
            self.assertEqual(positions[-1], [0., 0.])
        return positions

    def test_scan_waits_at_each_side_and_returns_home(self):
        sent = []
        send = self.bundle.head_position

        def observe(target):
            sent.append((time.monotonic(), target[0]))
            send(target)

        with patch.object(self.bundle, 'head_position', side_effect=observe):
            self.follow_motion('scan', cycles=1, scan_amplitude_deg=20, scan_hold_s=.2,
                               instance_id='card', _trace_id='trace', _tool_name='head_gesture')
        yaws = [yaw for _, yaw in sent]
        self.assertLess(yaws.index(20.), yaws.index(-20.))
        for peak in (20., -20.):
            i = yaws.index(peak)
            self.assertGreaterEqual(sent[i+1][0] - sent[i][0], .2)

    def test_nod_uses_downward_raw_pitch_and_returns_to_center(self):
        positions = self.follow_motion('nod', cycles=1, speed='high', nod_amplitude_deg=25)
        self.assertTrue(all(yaw == 0 and 0 <= pitch <= 25 for yaw, pitch in positions))
        self.assertAlmostEqual(max(pitch for _, pitch in positions), 25.)

    def test_reset_interpolates_both_axes_from_feedback(self):
        positions = self.follow_motion('reset', start=(2., -1.))
        self.assertTrue(any(0 < yaw < 2 and -1 < pitch < 0 for yaw, pitch in positions))

    def test_low_speed_nod_with_static_yaw_residual_reaches_peak_and_returns(self):
        positions = self.follow_motion('nod', start=(1.95, 0.), feedback=lambda yaw, pitch: (1.95, pitch),
                                       cycles=1, nod_amplitude_deg=5, speed='low')
        self.assertLess(positions.index([0., 0.]), positions.index([0., 5.]))
        result = self.callbacks[0][3]
        self.assertTrue(result['approximate'])
        self.assertFalse(result['measured_convergence'])
        self.assertAlmostEqual(result['max_waypoint_error_deg'], 1.95)
        self.assertAlmostEqual(result['measured_deg']['pitch'], 0.)

    def test_reset_accepts_a_stable_small_residual_as_approximate(self):
        started = time.monotonic()
        self.follow_motion('reset', start=(0., 1.95), feedback=lambda yaw, pitch: (0., 1.95))
        self.assertGreaterEqual(time.monotonic() - started, 1.)
        result = self.callbacks[0][3]
        self.assertTrue(result['approximate'])
        self.assertFalse(result['measured_convergence'])
        self.assertAlmostEqual(result['max_waypoint_error_deg'], 1.95)

    def test_minimum_nod_with_five_degree_residual_uses_one_measured_center(self):
        for residual in (-5., 5.):
            with self.subTest(residual=residual):
                self.callbacks.clear()
                self.ros.published.clear()
                self.follow_motion('nod', start=(0., residual),
                    feedback=lambda yaw, pitch: (yaw, pitch + residual),
                    cycles=1, nod_amplitude_deg=5)
                result = self.callbacks[0][3]
                self.assertTrue(result['approximate'])
                self.assertAlmostEqual(result['max_waypoint_error_deg'], 5.)
                self.assertAlmostEqual(result['max_relative_error_deg'], 0.)
                self.assertAlmostEqual(result['center_measured_deg']['pitch'], -residual)
                self.assertAlmostEqual(result['measured_deg']['pitch'], -residual)

    def test_minimum_nod_preserves_five_degree_residual_on_held_axis(self):
        self.follow_motion('nod', start=(5., 0.), feedback=lambda yaw, pitch: (5., pitch),
                           cycles=1, nod_amplitude_deg=5)
        self.assertAlmostEqual(self.callbacks[0][3]['max_relative_error_deg'], 0.)

    def test_minimum_shake_and_scan_with_five_degree_yaw_residual(self):
        for action, params in [('shake', {'shake_amplitude_deg': 5}),
                               ('scan', {'scan_amplitude_deg': 5, 'scan_hold_s': .2})]:
            with self.subTest(action=action):
                self.callbacks.clear()
                self.ros.published.clear()
                self.follow_motion(action, start=(5., 0.), feedback=lambda yaw, pitch: (yaw + 5., pitch),
                                   cycles=1, **params)
                self.assertAlmostEqual(self.callbacks[0][3]['max_relative_error_deg'], 0.)
                self.assertAlmostEqual(self.callbacks[0][3]['max_waypoint_error_deg'], 5.)

    def test_return_cannot_accumulate_a_new_center_offset(self):
        peaked = False

        def drift(yaw, pitch):
            nonlocal peaked
            if pitch >= 5:
                peaked = True
            return yaw, pitch + (3. if peaked and pitch < 5. else 0.)

        # 0 -> 5 -> 3 leaves the final residual below the absolute 5° cap,
        # but fails to return within 2° of this action's measured origin.
        self.follow_motion('nod', feedback=drift, expected='error',
                           cycles=1, nod_amplitude_deg=5)
        self.assertIn([0., 0.], self.targets())
        self.assertIn('relative_error_deg=', self.callbacks[0][3]['reason'])

    def assert_stationary_nod_rejected(self, residual):
        # Fresh samples, but no movement. Initial centering may pass, then
        # either the peak or the return to centre must fail.
        pose = (0., residual)
        positions = self.follow_motion('nod', start=pose, feedback=lambda yaw, pitch: pose,
                                       expected='error', cycles=1, nod_amplitude_deg=5)
        self.assertIn([0., 5.], positions)
        self.assertIn('missed target', self.callbacks[0][3]['reason'])

    def test_motionless_head_near_home_cannot_complete_nod(self):
        self.assert_stationary_nod_rejected(1.95)

    def test_motionless_head_halfway_to_peak_cannot_complete_nod(self):
        self.assert_stationary_nod_rejected(2.5)

    def test_motionless_head_near_peak_cannot_complete_nod(self):
        self.assert_stationary_nod_rejected(4.)

    def test_motionless_head_at_peak_cannot_complete_nod(self):
        self.assert_stationary_nod_rejected(5.)

    def test_gesture_cannot_preempt_or_cancel_plain_head(self):
        plain = self.call('head', 'move_pos', yaw=4.)
        before = list(self.ros.published)
        self.assertEqual(self.call('head_gesture', 'shake')['state'], 'error')
        for action in ('cancel', 'stop'):
            self.assertEqual(self.call('head_gesture', action)['state'], 'idle')
        self.assertTrue(self.bundle.tracker.current('head', plain['action_id']))
        self.assertEqual(self.ros.published, before)

    def test_gesture_blocks_plain_head_and_cancel_holds_feedback_once(self):
        aid = self.start_motion('scan')
        self.assertEqual(self.call('head', 'zero')['state'], 'error')
        self.measured(2., -1.)
        self.assertEqual(self.call('head_gesture', 'cancel')['state'], 'idle')
        self.assertEqual(self.targets()[-1], [2., -1.])
        before = list(self.ros.published)
        for action in ('cancel', 'stop', 'stop'):
            self.assertEqual(self.call('head_gesture', action)['state'], 'idle')
        self.assert_terminal(aid, 'cancelled')
        self.assertEqual(self.ros.published, before)
        self.assertFalse(self.ros.sent_services)

    def test_stop_during_mcp_reply_holds_cancelled_acp_until_response_sent(self):
        aid = self.call('head_gesture', 'shake')['action_id']
        try:
            self.assertEqual(self.call('head_gesture', 'stop')['state'], 'idle')
            self.assertFalse(wait_until(lambda: self.callbacks, timeout=.06))
        finally:
            self.bundle.action_response_sent(aid)
        self.assert_terminal(aid, 'cancelled')

    def test_stale_feedback_after_admission_aborts(self):
        aid = self.start_motion('scan')
        with self.bundle.sensors._lock:
            self.bundle.sensors._seen['joints'] = 0.
        self.assert_terminal(aid, 'error')
        self.assertIn('stale', self.callbacks[0][3]['reason'])

    def test_stream_publish_failure_latches_uncertain_delivery(self):
        publish = self.ros.publish

        def fail_during_motion(topic, kind, msg):
            if topic == POSITION and self.targets():
                raise ConnectionError('interrupted send')
            publish(topic, kind, msg)

        with patch.object(self.ros, 'publish', side_effect=fail_during_motion):
            aid = self.start_motion('shake')
            self.assert_terminal(aid, 'error')
        self.assertTrue(self.bundle.state.motion_blocked)
        self.assertTrue(self.bundle.state.motion_send_uncertain)
        self.assertEqual(self.call('head', 'zero')['state'], 'error')
        self.assertEqual(len(self.targets()), 1)

    def test_action_specific_controls_and_shared_resource(self):
        tool = next(t for t in self.bundle.get_all_tools() if t['name'] == 'head_gesture')
        self.assertEqual(tool['type'], 'actuator')
        schema = tool['inputSchema']
        fields = schema['properties']
        self.assertEqual(schema['x-resource'], 'head')
        self.assertEqual(schema['x-hooks']['on_interrupt_motion']['action'], 'stop_move')
        self.assertEqual(schema['x-hooks']['on_interrupt_all']['action'], 'stop_move')
        self.assertEqual(schema['x-completion']['actions'], ['nod', 'shake', 'scan', 'reset'])
        self.assertEqual(fields['speed']['enum'], ['low', 'medium', 'high'])
        for action, maximum in [('nod', 25), ('shake', 20), ('scan', 20)]:
            field = fields[action + '_amplitude_deg']
            self.assertEqual((field['minimum'], field['default'], field['maximum']), (5, 20, maximum))
        self.assertEqual([option['const'] for option in fields['action']['oneOf']], fields['action']['enum'])
        for name, spec in schema['x-action-params'].items():
            expected = {'nod': ['cycles', 'nod_amplitude_deg', 'speed'],
                        'shake': ['cycles', 'shake_amplitude_deg', 'speed'],
                        'scan': ['cycles', 'scan_amplitude_deg', 'scan_hold_s', 'speed']}
            self.assertEqual(spec['params'], expected.get(name, []))

    def test_gesture_defaults_on_with_head_enabled_and_respects_explicit_disable(self):
        for plugins, expected in [
                ({'head': {'enabled': True}}, True),
                ({'head': {'enabled': True}, 'head_gesture': {}}, True),
                ({'head': {'enabled': True}, 'head_gesture': {'enabled': True}}, True),
                ({'head': {'enabled': False}, 'head_gesture': {'enabled': True}}, False),
                ({'head': {'enabled': True}, 'head_gesture': {'enabled': False}}, False)]:
            bundle = fixtures.driver.KuavoBundle({'plugins': plugins}, 'test', fixtures.FakeRos1(), fixtures.FakeNode())
            try:
                self.assertEqual('head_gesture' in {t['name'] for t in bundle.get_all_tools()}, expected)
                if not expected:
                    self.assertIsNone(bundle.dispatch('head_gesture', {'action': 'nod'}))
            finally:
                bundle.close()
        with self.assertRaisesRegex(ValueError, 'head_gesture.enabled'):
            fixtures.driver.KuavoBundle({'plugins': {'head_gesture': {'enabled': 'false'}}},
                                        'test', fixtures.FakeRos1(), fixtures.FakeNode())

    def test_bad_parameters_and_unsafe_start_rejected_before_resume(self):
        self.ros.emit('/enable_control_state', False)
        for action, args in [('nod', {'cycles': True}), ('nod', {'cycles': 0}), ('shake', {'cycles': 4}),
                             ('nod', {'nod_amplitude_deg': 26}), ('shake', {'shake_amplitude_deg': 4}),
                             ('shake', {'shake_amplitude_deg': 21}), ('scan', {'scan_amplitude_deg': 21}),
                             ('scan', {'scan_amplitude_deg': float('nan')}), ('nod', {'speed': 'fast'}),
                             ('scan', {'scan_hold_s': 1.1}), ('nod', {'yaw': 30})]:
            with self.subTest(action=action, args=args):
                self.assertEqual(self.call('head_gesture', action, **args)['state'], 'error')
        self.measured(31., 0.)
        self.assertEqual(self.call('head_gesture', 'reset')['state'], 'error')
        self.assertFalse(self.ros.sent_services)
        self.assertFalse(self.ros.published)

    def test_waiting_for_chassis_can_be_cancelled_before_admission(self):
        entered, release = threading.Event(), threading.Event()
        result = []

        def wait(epoch):
            entered.set()
            release.wait(2)

        with patch.object(self.bundle, '_wait_for_chassis_start', side_effect=wait):
            t = threading.Thread(target=lambda: result.append(self.call('head_gesture', 'nod')))
            t.start()
            try:
                self.assertTrue(entered.wait(1))
                self.assertEqual(self.call('head_gesture', 'cancel')['state'], 'idle')
            finally:
                release.set()
                t.join(2)
        self.assertIn('cancelled', result[0]['error'])
        self.assertFalse(self.ros.published)
        self.assertFalse(self.ros.sent_services)
        self.assertFalse(self.callbacks)

    def test_info_is_read_only_and_pitch_matches_plain_head_card(self):
        self.measured(5., 4.)
        self.assertEqual(self.call('head_gesture', 'start'), {'state': 'ready'})
        info = self.call('head_gesture', 'info')
        self.assertEqual(info['measured_deg'], {'yaw': 5., 'pitch': -4.})
        self.assertFalse(self.ros.published)
        self.assertFalse(self.ros.sent_services)

    def test_fresh_but_motionless_head_cannot_complete_a_gesture(self):
        with patch.object(gestures, 'SETTLE_TIMEOUT', .15):
            aid = self.start_motion('nod', cycles=1, nod_amplitude_deg=5)
            self.assertTrue(wait_until(lambda: self.measured(0, 0) or self.callbacks, timeout=1.5))
        self.assert_terminal(aid, 'error')
        self.assertIn('missed target', self.callbacks[0][3]['reason'])

    def test_partial_motion_is_reported_as_approximate_only_after_stabilizing(self):
        aid = self.start_motion('nod', cycles=1, nod_amplitude_deg=5)

        def follow_with_residual():
            self.ros.emit('/mobile_manipulator/lb_mpc_control_mode', 3)
            positions = self.targets()
            self.measured(0., min(3.5, positions[-1][1]) if positions else 0.)
            return bool(self.callbacks)

        self.assertTrue(wait_until(follow_with_residual, timeout=3.))
        self.assert_terminal(aid, 'completed')
        result = self.callbacks[0][3]
        self.assertTrue(result['approximate'])
        self.assertFalse(result['measured_convergence'])
        self.assertAlmostEqual(result['max_waypoint_error_deg'], 1.5)

    def test_thread_start_failure_has_no_orphan_acp_or_head_lease(self):
        with patch.object(threading.Thread, 'start', side_effect=RuntimeError('worker unavailable')):
            reply = self.call('head_gesture', 'nod')
        self.assertEqual(reply['state'], 'error')
        self.assertNotIn('head', self.bundle.tracker._active)
        self.assertFalse(self.bundle.tracker._no_completion)
        self.bundle.tracker._callbacks.join()
        self.assertFalse(self.callbacks)
        self.assertFalse(self.targets())

    def test_first_send_failure_blocks_motion_without_orphan_acp(self):
        with patch.object(self.bundle, 'zero_head', side_effect=ConnectionError('send failed')):
            reply = self.call('head_gesture', 'nod')
        self.assertEqual(reply['state'], 'error')
        self.assertTrue(self.bundle.state.motion_send_uncertain)
        self.assertTrue(self.bundle.state.motion_blocked)
        self.bundle.tracker._callbacks.join()
        self.assertFalse(self.callbacks)
        self.assertNotIn('head', self.bundle.tracker._active)
        self.assertFalse(self.targets())

    def test_stop_move_interrupts_the_gesture_via_global_pause(self):
        aid = self.start_motion('nod')
        reply = self.call('head_gesture', 'stop_move')
        self.assertEqual(reply['scope'], 'whole_body')
        self.assertEqual(reply['state'], 'paused')
        self.assert_terminal(aid, 'cancelled')

    def test_reconnect_during_gesture_never_resumes(self):
        aid = self.start_motion('shake')
        self.ros.connection = (True, 2)
        self.assert_terminal(aid, 'error')
        self.assertFalse(self.targets())


class PlannerTests(unittest.TestCase):
    def test_default_cycles_amplitudes_speed_and_scan_holds(self):
        home = ((0., 0.), 0.)
        self.assertEqual(gestures.plan('nod', {}), ('high', [((0., 20), 0.), home] * 2))
        self.assertEqual(gestures.plan('shake', {}), ('high', [((20, 0.), 0.), ((-20, 0.), 0.)] * 2 + [home]))
        self.assertEqual(gestures.plan('scan', {}), ('high', [((20, 0.), .8), ((-20, 0.), .8)] * 2 + [home]))
        self.assertEqual(gestures.plan('reset', {'speed': 'high'}), ('low', [home]))

    def test_planner_never_clamps_out_of_range_amplitudes(self):
        for action, maximum in [('nod', 25), ('shake', 20), ('scan', 20)]:
            field = action + '_amplitude_deg'
            with self.subTest(action=action):
                _, points = gestures.plan(action, {field: maximum})
                self.assertEqual(gestures.distance(points[0][0], gestures.HOME), maximum)
                for invalid in (4.99, maximum + .01):
                    with self.assertRaisesRegex(ValueError, field):
                        gestures.plan(action, {field: invalid})

    def test_extreme_poses_obey_speed_limits_and_fit_acp_budget(self):
        for tier, speed in gestures.SPEEDS.items():
            for action in gestures.MOTIONS:
                selected, path = gestures.plan(action, dict(speed=tier, cycles=3, nod_amplitude_deg=25,
                    shake_amplitude_deg=20, scan_amplitude_deg=20, scan_hold_s=1.))
                previous = (-30., 25.)
                elapsed = 0.
                for target, hold in [(gestures.HOME, 0.)] + path:
                    for frame in gestures.segment(previous, target, selected):
                        self.assertLessEqual(gestures.distance(frame, previous), speed * gestures.PERIOD + 1e-9)
                        self.assertLessEqual(abs(frame[0]), 30)
                        self.assertLessEqual(abs(frame[1]), 25)
                        elapsed += gestures.PERIOD
                        previous = frame
                    self.assertEqual(previous, target)
                    elapsed += hold + gestures.SETTLE_TIMEOUT
                self.assertLess(elapsed, gestures.RUN_TIMEOUT)
