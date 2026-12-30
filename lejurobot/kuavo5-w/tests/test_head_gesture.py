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
        reply = self.call('head_gesture', action, confirm=True, **params)
        self.assertEqual(reply['state'], 'executing', reply)
        self.assertEqual(marked_strings(reply), [reply['action_id']])
        self.assertEqual((reply['speed'], reply['peak_speed_deg_s'], reply['pitch_peak_speed_deg_s']),
                         ('fixed', 96., 40.))
        self.assertEqual(reply['cycles'], 0 if action == 'reset' else params.get('cycles', 2))
        self.bundle.action_response_sent(reply['action_id'])
        return reply['action_id']

    def test_every_motion_requires_boolean_confirmation_before_preparation(self):
        self.ros.emit('/enable_control_state', False)
        for action in gestures.MOTIONS:
            for args in ({}, {'confirm': False}, {'confirm': 'true'}, {'confirm': 1}, {'confirm': None}):
                with self.subTest(action=action, args=args):
                    reply = self.call('head_gesture', action, **args)
                    self.assertEqual(reply['error'], 'explicit_head_gesture_confirmation_required')
        self.assertFalse(self.ros.published)
        self.assertFalse(self.ros.sent_services)
        self.assertFalse(self.bundle.tracker._active)
        self.assertFalse(self.callbacks)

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

        self.assertTrue(wait_until(echo, timeout=22.), self.targets())
        self.assert_terminal(aid, expected)
        positions = self.targets()
        if expected == 'completed':
            self.assertEqual(positions[-1], [0., 0.])
            result = self.callbacks[0][3]
            self.assertEqual(result['cycles'], 0 if action == 'reset' else params.get('cycles', 2))
            self.assertEqual(result['completed_cycles'], result['cycles'])
        return positions

    def test_scan_waits_at_each_side_and_returns_home(self):
        sent = []
        send = self.bundle.head_position

        def observe(target):
            sent.append((time.monotonic(), target[0]))
            send(target)

        with patch.object(self.bundle, 'head_position', side_effect=observe):
            self.follow_motion('scan', cycles=1, scan_amplitude_deg=25, scan_hold_s=.2,
                               instance_id='card', _trace_id='trace', _tool_name='head_gesture')
        yaws = [yaw for _, yaw in sent]
        self.assertLess(yaws.index(25.), yaws.index(-25.))
        for peak in (25., -25.):
            i = yaws.index(peak)
            self.assertGreaterEqual(sent[i+1][0] - sent[i][0], .2)

    def test_shake_and_scan_complete_each_requested_cycle_with_direction_dependent_residual(self):
        plugin = next(p for p in self.bundle.plugins if p.PREFIX == 'head_gesture')
        for action in ('shake', 'scan'):
            for cycles in (1, 2, 3):
                with self.subTest(action=action, cycles=cycles):
                    aid, cancelled = self.bundle.tracker.begin('head', 'head_gesture', notify=False)
                    now, command = 0., (-3.35, 4.49)
                    sent = []

                    def wait(delay):
                        nonlocal now
                        now += delay
                        return cancelled.is_set()

                    def sample(*_):
                        yaw = command[0]
                        measured_yaw = yaw - math.copysign(3., yaw) if yaw else -3.35
                        return (measured_yaw, 4.49), now, round(now * 1e9)

                    def send(pose):
                        nonlocal now, command
                        command = tuple(pose)
                        sent.append(command)
                        now += .001

                    points = [(gestures.HOME, 0.)] + gestures.plan(action, {'cycles': cycles})
                    with patch.object(fixtures.driver, 'time') as clock, \
                            patch.object(cancelled, 'wait', wait), \
                            patch.object(self.bundle.sensors, 'wait_for_joint_update'), \
                            patch.object(plugin, '_checked_pose', sample), patch.object(plugin, '_send', send):
                        clock.monotonic.side_effect = lambda: now
                        plugin._run(aid, cancelled, self.ros.connection[1], 0., action, (-3.35, 4.49), points, cycles)
                    self.assertEqual(plugin._last_result['status'], 'completed', plugin._last_result)
                    self.assertEqual(plugin._last_result['cycles'], cycles)
                    self.assertEqual(plugin._last_result['completed_cycles'], cycles)
                    self.assertEqual([yaw for yaw, _ in sent if abs(yaw) == 25.], [25., -25.] * cycles)
                    self.assertEqual(sent[-1], gestures.HOME)

    def test_yaw_reversal_rejects_frozen_feedback_even_inside_absolute_tolerance(self):
        plugin = next(p for p in self.bundle.plugins if p.PREFIX == 'head_gesture')
        aid, cancelled = self.bundle.tracker.begin('head', 'head_gesture', notify=False)
        self.addCleanup(self.bundle.tracker.cancel, 'head', 'cleanup')
        now = 0.

        def wait(delay):
            nonlocal now
            now += delay
            return False

        # The first +5 degree command reached measured zero from centre -5.
        # A subsequent -5 degree target is also within 5 degrees of that same
        # frozen zero reading. It must still require actual reverse movement.
        def sample(*_):
            return (0., 0.), now, round(now * 1e9)

        with patch.object(fixtures.driver, 'time') as clock, patch.object(cancelled, 'wait', wait), \
                patch.object(plugin, '_checked_pose', sample):
            clock.monotonic.side_effect = lambda: now
            with self.assertRaisesRegex(TimeoutError, 'missed target'):
                plugin._settle(aid, cancelled, self.ros.connection[1], 105., -1,
                    (-5., 0.), 0., False, (-5., 0.), 2., 0, (0., 0.), (5., 0.))

    def test_nod_uses_downward_raw_pitch_and_returns_to_center(self):
        with patch.object(gestures, 'segment_duration', wraps=gestures.segment_duration) as duration:
            positions = self.follow_motion('nod', cycles=1, nod_amplitude_deg=25)
        self.assertTrue(duration.call_args_list)
        self.assertTrue(all(call.kwargs == {'fast_yaw': False} for call in duration.call_args_list))
        self.assertTrue(all(yaw == 0 and 0 <= pitch <= 25 for yaw, pitch in positions))
        self.assertAlmostEqual(max(pitch for _, pitch in positions), 25.)

    def test_yaw_peak_still_rejects_drift_on_the_held_pitch_axis(self):
        plugin = next(p for p in self.bundle.plugins if p.PREFIX == 'head_gesture')
        aid, cancelled = self.bundle.tracker.begin('head', 'head_gesture', notify=False)
        self.addCleanup(self.bundle.tracker.cancel, 'head', 'cleanup')
        now = 0.

        def wait(delay):
            nonlocal now
            now += delay
            return False

        def sample(*_):
            return (5., 3.), now, round(now * 1e9)

        with patch.object(fixtures.driver, 'time') as clock, patch.object(cancelled, 'wait', wait), \
                patch.object(plugin, '_checked_pose', sample):
            clock.monotonic.side_effect = lambda: now
            with self.assertRaisesRegex(TimeoutError, 'held_error_deg=3.00'):
                plugin._settle(aid, cancelled, self.ros.connection[1], 105., -1,
                    (5., 0.), 0., False, (0., 0.), 2., 0, (0., 0.), (0., 0.))

    def test_shake_from_downward_pitch_finishes_centering_before_yaw(self):
        # A previous nod may have stopped well below the centre position.
        with patch.object(gestures, 'segment_duration', wraps=gestures.segment_duration) as duration:
            poses = self.follow_motion('shake', start=(.62, 17.1), cycles=1, speed='high')
        self.assertEqual([call.kwargs['fast_yaw'] for call in duration.call_args_list],
                         [False, True, True, True])
        centred = poses.index([0., 0.])
        self.assertTrue(all(abs(yaw) <= .62 for yaw, _ in poses[:centred]))
        self.assertTrue(all(pitch == 0. for _, pitch in poses[centred:]))
        self.assertLess(poses.index([25., 0.]), poses.index([-25., 0.]))
        self.assertFalse(self.ros.sent_services)

    def test_saved_high_uses_fixed_speed_and_paces_lagging_feedback(self):
        sent = []
        send = self.bundle.head_position

        def observe(target):
            sent.append((time.monotonic(), tuple(target)))
            send(target)

        def delayed_pose(yaw, pitch):
            # Samples are fresh. Only the simulated actuator lags its commands.
            cutoff = time.monotonic() - .7
            return next((pose for at, pose in reversed(sent) if at <= cutoff), gestures.HOME)

        with patch.object(self.bundle, 'head_position', side_effect=observe):
            self.follow_motion('nod', cycles=1, speed='high', nod_amplitude_deg=20, feedback=delayed_pose)
        peak = (0., 20.)
        positions = [pose for _, pose in sent]
        at_peak = positions.index(peak)
        self.assertEqual(positions[-1], gestures.HOME)
        self.assertTrue(all(a[1] <= b[1] for a, b in zip(positions[:at_peak], positions[1:at_peak+1])))
        self.assertTrue(all(a[1] >= b[1] for a, b in zip(positions[at_peak:], positions[at_peak+1:])))
        for a, b in zip([gestures.HOME, *positions], positions):
            self.assertLessEqual(gestures.distance(a, b), .8 + 1e-9)
        intervals = [b[0] - a[0] for a, b in zip(sent, sent[1:])]
        self.assertGreaterEqual(min(intervals), gestures.PERIOD - .002)
        self.assertGreater(self.callbacks[0][3]['rate_limited_frames'], 0)
        self.assertFalse(self.ros.sent_services)
        self.assertFalse(self.bundle.state.motion_blocked)

    def test_fresh_but_stalled_feedback_limits_pending_target_and_times_out(self):
        with patch.object(gestures, 'SETTLE_TIMEOUT', .2):
            targets = self.follow_motion('shake', cycles=1, feedback=lambda *_: gestures.HOME,
                                         expected='error')
        self.assertLessEqual(max(abs(yaw) for yaw, _ in targets), 6.5)
        self.assertIn('feedback did not catch up', self.callbacks[0][3]['reason'])
        self.assertTrue(self.bundle.state.motion_blocked)

    def test_same_cached_sample_cannot_advance_multiple_frames_before_expiry(self):
        self.measured(0., 0.)
        aid = self.start_motion('nod', cycles=1)
        self.assert_terminal(aid, 'error')
        self.assertIn('stale', self.callbacks[0][3]['reason'])
        self.assertEqual(len(self.targets()), 1)
        self.assertTrue(self.bundle.state.motion_blocked)

    def test_tracking_error_beyond_eight_degrees_aborts_before_pacing(self):
        send = self.bundle.head_position

        def slip(target):
            send(target)
            self.measured(8.1, 0.)

        with patch.object(self.bundle, 'head_position', side_effect=slip):
            aid = self.start_motion('nod', cycles=1)
            self.assert_terminal(aid, 'error')
        self.assertIn('tracking error exceeds software limit', self.callbacks[0][3]['reason'])
        self.assertEqual(len(self.targets()), 1)
        self.assertTrue(self.bundle.state.motion_blocked)

    def test_tracking_guard_still_aborts_during_settle(self):
        def slip(yaw, pitch):
            return (yaw, -4.) if pitch == 5. else (yaw, pitch)

        self.follow_motion('nod', cycles=1, nod_amplitude_deg=5, feedback=slip, expected='error')
        self.assertEqual(self.targets()[-1], [0., 5.])
        self.assertIn('tracking error exceeds software limit', self.callbacks[0][3]['reason'])
        self.assertTrue(self.bundle.state.motion_blocked)

    def test_final_settle_cannot_overrun_total_action_deadline(self):
        with patch.object(gestures, 'RUN_TIMEOUT', .2):
            self.follow_motion('reset', expected='error')
        self.assertIn('time budget exceeded', self.callbacks[0][3]['reason'])

    def test_reset_interpolates_both_axes_from_feedback(self):
        with patch.object(gestures, 'segment_duration', wraps=gestures.segment_duration) as duration:
            positions = self.follow_motion('reset', start=(2., -1.))
        self.assertEqual([call.kwargs for call in duration.call_args_list], [{'fast_yaw': False}])
        self.assertTrue(any(0 < yaw < 2 and -1 < pitch < 0 for yaw, pitch in positions))

    def test_saved_low_uses_medium_and_preserves_static_yaw_residual(self):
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
        self.assertEqual(self.call('head_gesture', 'shake', confirm=True)['state'], 'error')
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
        aid = self.call('head_gesture', 'shake', confirm=True)['action_id']
        try:
            self.assertEqual(self.call('head_gesture', 'stop')['state'], 'idle')
            self.assertFalse(wait_until(lambda: self.callbacks, timeout=.06))
        finally:
            self.bundle.action_response_sent(aid)
        self.assert_terminal(aid, 'cancelled')

    def test_cancel_interrupts_wait_for_feedback_and_holds_once(self):
        aid = self.start_motion('nod', cycles=1, nod_amplitude_deg=20)
        observed = [0, time.monotonic()]

        def holding():
            self.measured(0., 0.)
            targets = self.targets()
            if len(targets) != observed[0]:
                observed[:] = [len(targets), time.monotonic()]
            return targets and targets[-1][1] > 5. and time.monotonic() - observed[1] > .06

        self.assertTrue(wait_until(holding, timeout=2))
        before = self.targets()
        self.assertLessEqual(before[-1][1], 6.5)
        self.assertFalse(wait_until(lambda: holding() and len(self.targets()) > len(before), timeout=.1))
        reply = self.call('head_gesture', 'cancel')
        self.assertTrue(reply['hold_sent'])
        self.assert_terminal(aid, 'cancelled')
        self.assertEqual(self.targets(), before + [[0., 0.]])
        self.assertFalse(self.ros.sent_services)

    def test_elapsed_time_profile_does_not_accumulate_send_cost_or_catch_up_after_a_stall(self):
        plugin = next(p for p in self.bundle.plugins if p.PREFIX == 'head_gesture')
        tracker = self.bundle.tracker
        aid, cancelled = tracker.begin('head', 'head_gesture', notify=False)
        self.addCleanup(tracker.cancel, 'head', 'cleanup')
        now = 0.
        sent, poses = [], [(0., -5.)]
        stalled = False

        def wait(delay):
            nonlocal now, stalled
            now += delay
            if len(sent) == 2 and not stalled:
                now += .1
                stalled = True
            return cancelled.is_set()

        def feedback(*_):
            nonlocal now
            now += .001
            return poses[-1], now, round(now * 1e9)

        def send(pose):
            nonlocal now
            now += .004
            sent.append(now)
            poses.append(pose)

        with patch.object(fixtures.driver, 'time') as clock, patch.object(cancelled, 'wait', wait), \
                patch.object(plugin, '_checked_pose', feedback), patch.object(plugin, '_send', send), \
                patch.object(plugin, '_settle', return_value=(gestures.HOME, 0., 0., 1)):
            clock.monotonic.side_effect = lambda: now
            plugin._run(aid, cancelled, self.ros.connection[1], 0., 'reset', poses[0], [(gestures.HOME, 0.)], 0)
        self.assertEqual(plugin._last_result['status'], 'completed')
        self.assertEqual(poses[-1], gestures.HOME)
        self.assertLessEqual(sent[-1], gestures.segment_duration(poses[0], gestures.HOME) + .14)
        for a, b in zip(sent, sent[1:]):
            self.assertGreaterEqual(b-a + 1e-9, gestures.PERIOD)
        for a, b in zip(poses, poses[1:]):
            self.assertLessEqual(gestures.distance(a, b), .8 + 1e-9)

    def test_failed_hold_cannot_resume_when_feedback_recovers_before_global_pause(self):
        entered, release = threading.Event(), threading.Event()
        pause = self.bundle.pause
        sample = self.bundle.sensors.joint_positions
        replies, failures = [], []
        stopper = threading.Thread(target=lambda: replies.append(self.call('head_gesture', 'cancel')))

        def fail_once():
            if threading.current_thread() is stopper and not failures:
                failures.append(len(self.targets()))
                raise RuntimeError('hold measurement missing')
            return sample()

        def pause_later(*args, **kwargs):
            entered.set()
            release.wait(2)
            return pause(*args, **kwargs)

        with patch.object(self.bundle.sensors, 'joint_positions', fail_once), \
                patch.object(self.bundle, 'pause', pause_later):
            aid = self.start_motion('nod')
            self.assertTrue(wait_until(self.targets))
            stopper.start()
            try:
                self.assertTrue(entered.wait(1))
                self.assertTrue(self.bundle.tracker.current('head', aid))
                self.assertTrue(self.bundle.tracker._active['head'][2].is_set())
                self.assertTrue(self.bundle.state.motion_blocked)
                self.measured(0., 0.)
                self.assertFalse(wait_until(lambda: len(self.targets()) != failures[0], timeout=.15))
            finally:
                release.set()
                stopper.join(2)
        self.assertEqual(replies[0]['state'], 'error')
        self.assert_terminal(aid, 'error')
        self.assertEqual(self.callbacks[0][3]['reason'], 'hold measurement missing')
        self.assertEqual(failures, [len(self.targets())])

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
            if topic == POSITION:
                self.measured(*msg['joint_data'])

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
        self.assertEqual(schema['x-hooks'], {hook: {'action': 'stop', 'params': {'whole_body': True}}
                         for hook in ('on_interrupt_motion', 'on_interrupt_all')})
        self.assertEqual(schema['x-completion']['actions'], ['nod', 'shake', 'scan', 'reset'])
        self.assertNotIn('speed', fields)
        self.assertNotIn('cancel', fields['action']['enum'])
        self.assertNotIn('stop_move', fields['action']['enum'])
        self.assertNotIn('stop', schema['x-action-params'])
        self.assertEqual([item['title'] for item in fields['action']['oneOf']],
                         ['Start', 'Info', 'Nod', 'Shake head', 'Scan', 'Reset', 'Stop'])
        info = self.call('head_gesture', 'info')
        self.assertEqual((info['peak_speed_deg_s'], info['pitch_peak_speed_deg_s']), (96., 40.))
        self.assertIs(schema['x-is-dangerous'], True)
        self.assertIs(fields['confirm']['default'], False)
        for action, default in [('nod', 22), ('shake', 25), ('scan', 25)]:
            field = fields[action + '_amplitude_deg']
            self.assertEqual((field['minimum'], field['default'], field['maximum']), (5, default, 25))
        self.assertEqual([option['const'] for option in fields['action']['oneOf']], fields['action']['enum'])
        for name, spec in schema['x-action-params'].items():
            expected = {'nod': ['cycles', 'nod_amplitude_deg'],
                        'shake': ['cycles', 'shake_amplitude_deg'],
                        'scan': ['cycles', 'scan_amplitude_deg', 'scan_hold_s']}
            self.assertEqual(spec['params'], [*expected.get(name, []), 'confirm'] if name in gestures.MOTIONS else [])
            if name in gestures.MOTIONS:
                self.assertEqual(spec['required'], ['confirm'])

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
                             ('shake', {'shake_amplitude_deg': 26}), ('scan', {'scan_amplitude_deg': 26}),
                             ('scan', {'scan_amplitude_deg': float('nan')}), ('nod', {'speed': 'fast'}),
                             ('scan', {'scan_hold_s': 1.1}), ('nod', {'yaw': 30})]:
            with self.subTest(action=action, args=args):
                self.assertEqual(self.call('head_gesture', action, confirm=True, **args)['state'], 'error')
        self.measured(31., 0.)
        self.assertEqual(self.call('head_gesture', 'reset', confirm=True)['state'], 'error')
        self.assertFalse(self.ros.sent_services)
        self.assertFalse(self.ros.published)

    def test_waiting_for_chassis_can_be_cancelled_before_admission(self):
        entered, release = threading.Event(), threading.Event()
        result = []

        def wait(epoch):
            entered.set()
            release.wait(2)

        with patch.object(self.bundle, '_wait_for_chassis_start', side_effect=wait):
            t = threading.Thread(target=lambda: result.append(self.call('head_gesture', 'nod', confirm=True)))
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
        self.assertEqual(info['gesture_validation']['command_lead_limit_deg'], 6.5)
        self.assertEqual(info['gesture_validation']['tracking_abort_deg'], 8.)
        self.assertFalse(self.ros.published)
        self.assertFalse(self.ros.sent_services)

    def test_fresh_but_motionless_head_cannot_complete_a_gesture(self):
        with patch.object(gestures, 'SETTLE_TIMEOUT', .15):
            aid = self.start_motion('nod', cycles=1, nod_amplitude_deg=5)
            self.assertTrue(wait_until(lambda: self.measured(0, 0) or self.callbacks, timeout=1.5))
        self.assert_terminal(aid, 'error')
        self.assertIn('missed target', self.callbacks[0][3]['reason'])

    def test_partial_motion_is_reported_as_approximate_only_after_stabilizing(self):
        self.follow_motion('nod', cycles=1, nod_amplitude_deg=5,
                           feedback=lambda yaw, pitch: (yaw, min(3.5, pitch)))
        result = self.callbacks[0][3]
        self.assertTrue(result['approximate'])
        self.assertFalse(result['measured_convergence'])
        self.assertAlmostEqual(result['max_waypoint_error_deg'], 1.5)

    def test_thread_start_failure_has_no_orphan_acp_or_head_lease(self):
        with patch.object(threading.Thread, 'start', side_effect=RuntimeError('worker unavailable')):
            reply = self.call('head_gesture', 'nod', confirm=True)
        self.assertEqual(reply['state'], 'error')
        self.assertNotIn('head', self.bundle.tracker._active)
        self.assertFalse(self.bundle.tracker._no_completion)
        self.bundle.tracker._callbacks.join()
        self.assertFalse(self.callbacks)
        self.assertFalse(self.targets())

    def test_first_send_failure_blocks_motion_without_orphan_acp(self):
        with patch.object(self.bundle, 'zero_head', side_effect=ConnectionError('send failed')):
            reply = self.call('head_gesture', 'nod', confirm=True)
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

    def test_hidden_interrupt_hook_still_pauses_head_and_other_motion(self):
        tracker = self.bundle.tracker
        arms, _ = tracker.begin('arms', 'arm', notify=False)
        self.addCleanup(tracker.cancel, 'arms', 'cleanup')
        aid = self.start_motion('nod')
        schema = next(t['inputSchema'] for t in self.bundle.get_all_tools()
                      if t['name'] == 'head_gesture')
        binding = schema['x-hooks']['on_interrupt_all']
        reply = self.call('head_gesture', binding['action'], **binding['params'])
        self.assertEqual(reply['scope'], 'whole_body')
        self.assertEqual(reply['state'], 'paused')
        self.assert_terminal(aid, 'cancelled')
        self.assertFalse(tracker.current('arms', arms))

    def test_interior_residual_confirmation_is_shorter_than_final_home_confirmation(self):
        sent = []
        publish = self.bundle.head_position

        def observe(target):
            sent.append((time.monotonic(), tuple(target)))
            publish(target)

        with patch.object(self.bundle, 'head_position', side_effect=observe):
            self.follow_motion('nod', cycles=1, nod_amplitude_deg=10., start=(0., 2.),
                               feedback=lambda yaw, pitch: (yaw, pitch + 2.))
        i = next(i for i, (_, target) in enumerate(sent) if target == (0., 10.))
        pause = sent[i+1][0] - sent[i][0]
        final_confirmation = time.monotonic() - sent[-1][0]
        self.assertGreaterEqual(pause, .18)
        self.assertGreaterEqual(final_confirmation, .95)
        self.assertLess(pause, final_confirmation - .35)

    def test_reconnect_during_gesture_never_resumes(self):
        aid = self.start_motion('shake')
        self.ros.connection = (True, 2)
        self.assert_terminal(aid, 'error')
        self.assertFalse(self.targets())


class PlannerTests(unittest.TestCase):
    def test_defaults_and_legacy_canvases_have_one_motion_plan(self):
        home = ((0., 0.), 0.)
        plans = {'nod': [((0., 22), 0.), home] * 2,
                 'shake': [((25, 0.), 0.), ((-25, 0.), 0.)] * 2 + [home],
                 'scan': [((25, 0.), .8), ((-25, 0.), .8)] * 2 + [home],
                 'reset': [home]}
        for action, expected in plans.items():
            for args in ({}, {'speed': 'low'}, {'speed': 'medium'}, {'speed': 'high'}):
                with self.subTest(action=action, args=args):
                    self.assertEqual(gestures.plan(action, args), expected)

    def test_planner_never_clamps_out_of_range_amplitudes(self):
        for action, maximum in [('nod', 25), ('shake', 25), ('scan', 25)]:
            field = action + '_amplitude_deg'
            with self.subTest(action=action):
                points = gestures.plan(action, {field: maximum})
                self.assertEqual(gestures.distance(points[0][0], gestures.HOME), maximum)
                for invalid in (4.99, maximum + .01):
                    with self.assertRaisesRegex(ValueError, field):
                        gestures.plan(action, {field: invalid})

    def test_extreme_poses_obey_fixed_speed_and_small_steps_and_fit_acp_budget(self):
        for action in gestures.MOTIONS:
            with self.subTest(action=action):
                path = gestures.plan(action, dict(cycles=3, nod_amplitude_deg=25,
                    shake_amplitude_deg=25, scan_amplitude_deg=25, scan_hold_s=1.))
                previous = (-30., 25.)
                elapsed = 0.
                for target, hold in [(gestures.HOME, 0.)] + path:
                    for frame in gestures.segment(previous, target):
                        self.assertLessEqual(abs(frame[0] - previous[0]), 96. * gestures.PERIOD + 1e-9)
                        self.assertLessEqual(abs(frame[1] - previous[1]), 40. * gestures.PERIOD + 1e-9)
                        self.assertLessEqual(gestures.distance(frame, previous), .96 + 1e-9)
                        self.assertLessEqual(abs(frame[0]), 30)
                        self.assertLessEqual(abs(frame[1]), 25)
                        elapsed += gestures.PERIOD
                        previous = frame
                    self.assertEqual(previous, target)
                    elapsed += hold + gestures.SETTLE_TIMEOUT
                self.assertLess(elapsed, gestures.RUN_TIMEOUT)

    def test_fixed_speed_shortens_a_full_nod_while_preserving_peak_and_return(self):
        peak = (0., 25.)
        frames = list(gestures.segment(gestures.HOME, peak))
        frames.extend(gestures.segment(peak, gestures.HOME))
        self.assertIn(peak, frames)
        self.assertEqual(frames[-1], gestures.HOME)
        self.assertLess(len(frames) * gestures.PERIOD, 2.)

    def test_faster_axis_profiles_keep_small_corrections_acceleration_bounded(self):
        for goal in ((25., 0.), (0., 22.), (5., 0.), (0., .25), (-30., 25.)):
            with self.subTest(goal=goal):
                duration = gestures.segment_duration(gestures.HOME, goal)
                for delta, limit in zip(goal, (921.6, 230.4)):
                    self.assertLessEqual(abs(delta) * math.pi**2 / (2 * duration**2), limit + 1e-9)
        self.assertAlmostEqual(gestures.segment_duration(gestures.HOME, (25., 0.)), .41)
        self.assertAlmostEqual(gestures.segment_duration(gestures.HOME, (0., 22.)), .87)

    def test_yaw_movement_time_halves_while_pitch_and_scan_holds_stay_the_same(self):
        for action in ('shake', 'scan'):
            path = [(gestures.HOME, 0.)] + gestures.plan(action, {'cycles': 2})
            for (start, _), (target, hold) in zip(path, path[1:]):
                duration = gestures.segment_duration(start, target)
                with patch.object(gestures, 'PEAK_SPEED_DEG_S', 48.), \
                        patch.object(gestures, 'YAW_ACCEL_DEG_S2', 230.4):
                    old_duration = gestures.segment_duration(start, target)
                self.assertLessEqual(abs(duration - old_duration / 2), gestures.PERIOD)
                self.assertEqual(old_duration, gestures.segment_duration(start, target, fast_yaw=False))
                self.assertEqual(hold, .8 if action == 'scan' and target != gestures.HOME else 0.)
        for peak in (5., 22., 25.):
            duration = gestures.segment_duration(gestures.HOME, (0., peak))
            with patch.object(gestures, 'PEAK_SPEED_DEG_S', 48.), \
                    patch.object(gestures, 'YAW_ACCEL_DEG_S2', 230.4):
                self.assertEqual(duration, gestures.segment_duration(gestures.HOME, (0., peak)))

    def test_mixed_yaw_pitch_steps_keep_each_axis_budget_even_after_late_feedback(self):
        for start, target in (((-30., 25.), gestures.HOME), (gestures.HOME, (25., -25.))):
            duration = gestures.segment_duration(start, target)
            step_time = gestures.max_step_time(start, target, duration)
            for advance in (.01, .02, .04):
                elapsed, previous = 0., start
                for _ in range(300):
                    elapsed = gestures.paced_elapsed(elapsed, duration, advance, 1., step_time)
                    pose = gestures.interpolate(start, target, elapsed, duration)
                    for a, b, limit in zip(previous, pose, (.96, .8)):
                        self.assertLessEqual(abs(b-a), limit + 1e-9)
                    previous = pose
                    if elapsed == duration:
                        break
                self.assertEqual(previous, target)

    def test_pacing_caps_angular_change_without_slowing_an_already_slow_tail(self):
        duration = gestures.segment_duration(gestures.HOME, (25., 0.))
        for phase in (0., .25, .5, .9, .99):
            elapsed = phase * duration
            step_time = gestures.max_step_time(gestures.HOME, (25., 0.), duration)
            t = gestures.paced_elapsed(elapsed, duration, .02, .25, step_time)
            self.assertGreater(t, elapsed)
            self.assertLessEqual(t, min(duration, elapsed + .02))
            delta = math.cos(math.pi * elapsed / duration) - math.cos(math.pi * t / duration)
            self.assertLessEqual(delta * 25 / 2, min(.96, 96 * .02) * .25 + 1e-9)
            if phase == .99:
                self.assertEqual(t, duration)

    def test_25_hz_feedback_keeps_small_steps_without_stretching_the_cosine_tails(self):
        for peak, limit in (((0., 22.), .8), ((25., 0.), .96), ((-25., 0.), .96)):
            with self.subTest(peak=peak):
                duration = gestures.segment_duration(gestures.HOME, peak)
                elapsed, previous = 0., gestures.HOME
                for _ in range(35):
                    elapsed = gestures.paced_elapsed(elapsed, duration, .04, 1.,
                                                     gestures.max_step_time(gestures.HOME, peak, duration))
                    pose = gestures.interpolate(gestures.HOME, peak, elapsed, duration)
                    self.assertLessEqual(gestures.distance(previous, pose), limit + 1e-9)
                    previous = pose
                    if elapsed == duration:
                        break
                self.assertEqual(previous, peak)
