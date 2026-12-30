"""Exercise Kuavo presets on the real bundle with simulated ROS and ACP endpoints."""
import importlib.util
import math
from pathlib import Path
import sys
import threading
import time
import unittest
from unittest.mock import patch


DRIVER = Path(__file__).resolve().parents[1] / 'lejurobot/kuavo5-w'
# Load this driver's ROS doubles without aliasing another vendor's test_driver.
spec = importlib.util.spec_from_file_location('kuavo_gesture_fixtures', DRIVER / 'tests/test_driver.py')
fixtures = importlib.util.module_from_spec(spec)
with patch.object(sys, 'path', sys.path.copy()):
    spec.loader.exec_module(fixtures)
    from common.vendor_runtime import marked_strings

ARM_TOPIC = '/kuavo_arm_traj'
MOTIONS = ['salute', 'welcome', 'raise', 'shake_hands', 'high_five', 'arms_out', 'reset']
START = [-.04, .03, 0., -.04, 0., 0., 0., -.08, -.03, 0., -.05, 0., 0., 0.]


class ArmGestureTests(unittest.TestCase):
    def setUp(self):
        paths = patch.object(sys, 'path', [str(DRIVER), str(DRIVER.parents[1]), *sys.path])
        paths.start()
        self.addCleanup(paths.stop)
        fixtures.DriverContractTests.setUp(self)
        self.addCleanup(self.callback_patch.stop)
        self.addCleanup(self.bundle.close)

        # The generic fake robot has no kinematic chain and synthetic +/-90 deg
        # limits. Use the checked-in v63 model for both simulated sources.
        model = fixtures.driver.arm_gestures.PreviewModel()
        self.ros.params.update(robot_version=63, humanoid_description=model.path.read_text())
        limits = fixtures.fixture_joint_limits(self.ros)
        for index, field in enumerate(('lower_deg', 'upper_deg')):
            limits['arm'][field] = [math.degrees(model.limits[name][index])
                                    for name in limits['arm']['joint_names']]
        self.bundle.sensors._joint_limit_config = limits
        self.bundle.sensors.discover()
        self.measured(START)

    def measured(self, arms):
        now = time.time_ns()
        stamp = {'secs': now // 1_000_000_000, 'nsecs': now % 1_000_000_000}
        self.ros.raw(q=[0.] * 4 + arms + [0., 0.], sensor_time=stamp, header={'stamp': stamp})

    def call(self, action, **kwargs):
        return self.bundle.dispatch('arm_gesture', {'action': action, **kwargs})

    def plan(self, action, **kwargs):
        plugin = next(p for p in self.bundle.plugins if p.PREFIX == 'arm_gesture')
        return plugin._plan(action, kwargs)

    def start(self, action, *, acknowledge=True, **kwargs):
        reply = self.call(action, confirm=True, **kwargs)
        self.assertEqual(reply['state'], 'executing', reply)
        aid = reply['action_id']
        self.assertEqual(marked_strings(reply), [aid])
        if acknowledge:
            self.bundle.action_response_sent(aid)
        else:
            self.addCleanup(self.bundle.action_response_sent, aid)
        return aid

    def assert_terminal(self, aid, status):
        self.assertTrue(fixtures.wait_until(lambda: self.callbacks and self.bundle._transition is None))
        self.bundle.tracker._callbacks.join()
        self.assertEqual([event[:3] for event in self.callbacks], [(aid, 'arm_gesture', status)])
        self.assertNotIn('arms', self.bundle.tracker._active)
        return self.callbacks[0][3]

    def positions(self):
        return [[math.radians(v) for v in msg['position']]
                for topic, _, msg in self.ros.published if topic == ARM_TOPIC]

    def assert_pose(self, actual, expected):
        self.assertEqual(len(actual), 14)
        for value, target in zip(actual, expected):
            self.assertAlmostEqual(value, target)

    def follow(self, action, start, *, speed=.8, timeout=12, feedback=None, **params):
        """Echo degree commands as fresh v63 joint samples through the ROS subscriber."""
        self.measured(start)
        aid = self.start(action, speed=speed, **params)
        refresh = time.monotonic() + 1.

        def echo():
            nonlocal refresh
            if self.callbacks:
                return True
            if time.monotonic() >= refresh:
                self.bundle.sensors.discover()
                self.bundle.state.verify_enable()
                refresh = time.monotonic() + 1.
            self.ros.emit('/mobile_manipulator/lb_mpc_control_mode', 3)
            target = start
            if self.ros.published:
                topic, _, command = self.ros.published[-1]
                if topic == ARM_TOPIC:
                    target = [math.radians(v) for v in command['position']]
            self.measured(feedback(target) if feedback else target)
            return False

        self.assertTrue(fixtures.wait_until(echo, timeout=timeout), self.call('info'))
        result = self.assert_terminal(aid, 'completed')
        self.assertEqual(result['completion_basis'], 'measured_arm_display_and_final_targets')
        expected = [p['label'] for p in self.plan(action, speed=speed, **params)['waypoints']
                    if p['hold_s']]
        self.assertEqual(result['verified_waypoints'], expected)
        self.assertEqual(result['holding_target'], action == 'arms_out')
        self.assertEqual({topic for topic, _, _ in self.ros.published}, {ARM_TOPIC})
        self.assertFalse(self.ros.sent_services)
        targets = self.positions()
        self.assertEqual(result['frames_sent'], len(targets))
        frames = [msg for topic, _, msg in self.ros.published if topic == ARM_TOPIC]
        for frame in frames:
            velocities = frame['velocity'] or [0.] * 14
            self.assertEqual(len(velocities), 14)
            self.assertLessEqual(max(abs(math.radians(v)) for v in velocities), speed + 1e-9)
        self.assertTrue(any(any(frame['velocity']) for frame in frames))
        self.assertEqual(frames[-1]['velocity'], [0.] * 14)
        previous = start
        for target in targets:
            step = max(abs(a-b) for a, b in zip(previous, target))
            self.assertLessEqual(step, speed * fixtures.driver.ArmGesturePlugin.MAX_ADVANCE_S + 1e-9)
            previous = target
        return targets

    def test_schema_exposes_presets_and_only_their_own_controls(self):
        tools = {tool['name']: tool for tool in self.bundle.get_all_tools()}
        self.assertNotIn('teleop_control', tools)
        self.assertNotIn('kuavo5w_teaching', tools)
        schema = tools['arm_gesture']['inputSchema']
        fields = schema['properties']
        self.assertEqual(fields['action']['enum'], ['start', 'info', *MOTIONS, 'stop'])
        self.assertNotIn('gesture', fields)
        self.assertEqual([item['const'] for item in fields['action']['oneOf']], fields['action']['enum'])
        self.assertEqual(schema['x-completion']['actions'], MOTIONS)
        self.assertEqual(schema['x-resource'], ['arm_l', 'arm_r'])
        self.assertIs(schema['x-is-dangerous'], True)
        self.assertIs(fields['confirm']['default'], False)
        self.assertEqual(fields['side']['enum'], ['right', 'left', 'both'])
        self.assertEqual(fields['salute_side']['enum'], ['right', 'left'])
        for action in MOTIONS:
            controls = schema['x-action-params'][action]
            expected = {'speed', 'confirm'}
            if action != 'reset':
                expected.add('salute_side' if action == 'salute' else 'side')
            if action in ('welcome', 'shake_hands'):
                expected.add('cycles')
            self.assertEqual(set(controls['params']), expected, action)
            self.assertEqual(controls['required'], ['confirm'])

    def test_plans_use_live_model_without_enabling_or_moving(self):
        self.ros.emit('/enable_control_state', False)
        self.assertEqual(self.call('start')['state'], 'ready')
        self.assertEqual(self.call('info')['gestures'], MOTIONS)
        for action in MOTIONS:
            with self.subTest(action=action):
                self.measured(START)
                plan = self.plan(action)
                self.assertEqual(plan['runtime_urdf_sha256'], self.bundle.sensors.teleop_snapshot()['model_sha256'])
                for point in plan['waypoints']:
                    self.assertEqual(set(point['eef_base']), {'left', 'right'})
                    if action != 'reset':
                        self.assertEqual(point['positions_rad'][:7], START[:7])
                final = plan['waypoints'][-1]['positions_rad']
                if action == 'reset':
                    self.assertEqual(final, [0.] * 14)
                elif action == 'arms_out':
                    self.assertNotEqual(final, START)
                else:
                    self.assertEqual(final, START)
        self.assertFalse(self.ros.sent_services)
        self.assertFalse(self.ros.published)
        self.assertFalse(self.bundle.tracker._active)

    def test_removed_actions_do_not_prepare_or_move(self):
        self.ros.emit('/enable_control_state', False)
        for action in ('preview', 'cancel', 'stop_move'):
            with self.subTest(action=action):
                self.assertEqual(self.call(action)['state'], 'error')
        self.assertFalse(self.ros.sent_services)
        self.assertFalse(self.ros.published)
        self.assertFalse(self.bundle.tracker._active)

    def test_every_motion_requires_boolean_true_before_preparation(self):
        self.ros.emit('/enable_control_state', False)
        for action in MOTIONS:
            for kwargs in ({}, {'confirm': False}, {'confirm': 1}, {'confirm': 'true'}):
                with self.subTest(action=action, args=kwargs):
                    self.assertIn('confirmation_required', self.call(action, **kwargs)['error'])
        self.assertFalse(self.ros.sent_services)
        self.assertFalse(self.ros.published)
        self.assertFalse(self.callbacks)

    def test_invalid_parameters_and_narrower_runtime_limits_block_before_resume(self):
        self.ros.emit('/enable_control_state', False)
        for action, args in [('salute', {'salute_side': 'both'}), ('raise', {'side': 'front'}),
                             ('welcome', {'cycles': True}), ('shake_hands', {'cycles': 6}),
                             ('reset', {'speed': .1}), ('arms_out', {'speed': float('nan')}),
                             ('high_five', {'speed': .81})]:
            with self.subTest(action=action, args=args):
                self.assertEqual(self.call(action, confirm=True, **args)['state'], 'error')
        self.bundle.sensors._joint_limit_config['arm']['lower_deg'][7] = -90.
        with self.assertRaisesRegex(ValueError, 'outside_runtime_limits'):
            self.plan('raise')
        self.assertIn('outside_runtime_limits', self.call('raise', confirm=True)['error'])
        self.assertFalse(self.ros.sent_services)
        self.assertFalse(self.ros.published)

    def test_inapplicable_controls_are_rejected_before_preparation(self):
        self.ros.emit('/enable_control_state', False)
        for action, args in [('raise', {'salute_side': 'left'}), ('reset', {'side': 'left'}),
                             ('salute', {'side': 'left', 'salute_side': 'right'}),
                             ('raise', {'gesture': 'raise'}), ('raise', {'whole_body': True})]:
            with self.subTest(action=action):
                result = self.call(action, confirm=True, **args)
                self.assertIn('parameter_not_applicable_to_arm_gesture', result['error'])
        self.assertFalse(self.ros.sent_services)
        self.assertFalse(self.ros.published)

    def test_high_five_preserves_the_other_arm_and_returns_to_measured_start(self):
        start = START[:7] + [-.04, -.13, 0., -.78, 0., 0., 0.]
        targets = self.follow('high_five', start, side='right')
        self.assertTrue(all(max(abs(a-b) for a, b in zip(q[:7], start[:7])) < 1e-9 for q in targets))
        self.assertLess(min(q[10] for q in targets), -1.5)
        self.assert_pose(targets[-1], start)

    def test_salute_moves_directly_to_the_gesture_and_back_without_a_preparation_pose(self):
        plan = self.plan('salute')
        self.assertEqual([p['label'] for p in plan['waypoints']], ['salute', 'return'])
        target = plan['waypoints'][0]['positions_rad']
        targets = self.follow('salute', START, speed=.8)
        self.assertIn(target, targets)
        for command in targets:
            ratio = (command[10] - START[10]) / (target[10] - START[10])
            self.assertTrue(-1e-9 <= ratio <= 1 + 1e-9)
            self.assert_pose(command, [a + (b - a) * ratio for a, b in zip(START, target)])

    def test_welcome_stream_moves_the_forearm_and_keeps_wrist_fixed(self):
        targets = self.follow('welcome', START, side='right', cycles=1, timeout=20)
        waving = [q for q in targets if abs(q[7]+math.pi/2) < 1e-9
                  and abs(q[8]+math.pi/2) < 1e-9]
        self.assertGreater(len(waving), 3)
        self.assertLess(min(q[10] for q in waving), math.radians(-107.9))
        self.assertGreater(max(q[10] for q in waving), math.radians(-78.1))
        for q in waving:
            self.assertTrue(all(abs(a-b) < 1e-9 for a, b in zip(q[:7], START[:7])))
            self.assertEqual(q[9], 0.)
            self.assertEqual(q[11:14], [0., 0., 0.])
        self.assert_pose(targets[-1], START)

    def test_salute_stream_reaches_level_upper_arm_pose_and_returns(self):
        targets = self.follow('salute', START, salute_side='left', timeout=20)
        self.assertTrue(any(abs(q[0]+math.pi/2) < 1e-9 and abs(q[1]-math.pi/2) < 1e-9
                            and abs(q[3]-math.radians(-138)) < 1e-9 for q in targets))
        self.assertTrue(all(max(abs(a-b) for a, b in zip(q[7:], START[7:])) < 1e-9 for q in targets))
        self.assert_pose(targets[-1], START)

    def test_arms_out_holds_selected_arm_instead_of_returning(self):
        start = [0., .14, 0., -.78, 0., 0., 0.] + START[7:]
        self.measured(start)
        target = self.plan('arms_out', side='left')['waypoints'][-1]['positions_rad']
        targets = self.follow('arms_out', start, side='left')
        self.assert_pose(targets[-1], target)
        self.assertGreater(targets[-1][1], 1.5)

    def test_reset_reaches_zero_on_both_arms(self):
        targets = self.follow('reset', START, speed=.3)
        # Even a late frame advances at most 25 ms at the requested speed.
        self.assertGreaterEqual(len(targets), math.ceil(max(map(abs, START)) * math.pi / 2 / .3 / .025))
        for a, b in zip([START, *targets], targets):
            self.assertLessEqual(max(abs(x-y) for x, y in zip(a, b)), .0075 + 1e-9)
        self.assert_pose(targets[-1], [0.] * 14)

    def test_native_wire_velocity_is_degrees_per_second_and_invalid_vectors_are_not_published(self):
        self.bundle.arm_position(START, velocity_rad_s=[.1] * 14)
        frame = self.ros.published[-1][2]
        self.assertEqual(frame['velocity'], [math.degrees(.1)] * 14)
        self.assertEqual(frame['position'], [math.degrees(v) for v in START])
        count = len(self.ros.published)
        for invalid in ([0.] * 13, [float('nan')] * 14, [True] * 14):
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                self.bundle.arm_position(START, velocity_rad_s=invalid)
        self.assertEqual(len(self.ros.published), count)

    def test_delayed_publish_does_not_burst_or_add_a_pause_at_the_next_waypoint(self):
        plugin = next(p for p in self.bundle.plugins if p.PREFIX == 'arm_gesture')
        tracker = self.bundle.tracker
        aid, cancelled = tracker.begin('arms', 'arm_gesture', notify=False)
        self.addCleanup(tracker.cancel, 'arms', 'cleanup')
        now = 0.
        times = []
        poses = [START]
        target = START[:-1] + [.01]
        plan = {'runtime_urdf_sha256': 'fixture', 'action': 'welcome', 'speed': .3,
                'start_positions_rad': START, 'waypoints': [
                    {'label': 'pass', 'positions_rad': target, 'hold_s': 0.},
                    {'label': 'display', 'positions_rad': START, 'hold_s': .2},
                    {'label': 'final', 'positions_rad': target, 'hold_s': 0.}]}

        def wait(delay):
            nonlocal now
            now += delay
            if len(times) == 1:
                now += .05  # Scheduler stall before the second publish.
            elif len(times) == 2:
                now += .003  # Ordinary scheduling jitter.
            return cancelled.is_set()

        def send(pose, velocity=None):
            nonlocal now
            if len(times) == 5:
                now += .03  # The transport itself stalls in the second segment.
            times.append(now)
            poses.append(pose)

        def feedback(*_):
            return {'q': [0.] * 4 + poses[-1] + [0., 0.], 'captured_at': now,
                    'capture_ns': round(now * 1e9)}

        with patch.object(fixtures.driver, 'time') as clock, patch.object(cancelled, 'wait', wait), \
                patch.object(plugin, '_checked', feedback), patch.object(plugin, '_send', send):
            clock.monotonic.side_effect = lambda: now
            plugin._run(aid, cancelled, self.ros.connection[1], 0., plan)

        result = self.call('info')['last_result']
        self.assertEqual(result['status'], 'completed')
        # One extra sample to ease back to speed after the scheduler stall.
        self.assertEqual(len(times), 13)
        self.assertEqual(result['max_frame_gap_ms'], 66.67)
        self.assertEqual(result['verified_waypoints'], ['display', 'final'])
        # The second frame advances by at most 25 ms. Recover by at most
        # 1/6 of nominal rate on the third. No catch-up after the slow send.
        self.assertAlmostEqual(poses[2][-1], .01 * .72479248046875)
        recovered = .025 / (1/60 + .05) + 1/6
        phase = (1/60 + .025 + (1/60 + .003) * recovered) / (4/60)
        self.assertAlmostEqual(poses[3][-1], .01 * fixtures.driver.arm_gestures.motion_ratio(phase))
        self.assertEqual(poses[5], target)
        self.assertAlmostEqual(poses[7][-1], .005)
        for i, (a, b) in enumerate(zip(times, times[1:])):
            if i == 8:
                self.assertGreaterEqual(b - a, .2)
            else:
                self.assertAlmostEqual(b - a, 1/60 + {0: .05, 1: .003, 4: .03}.get(i, 0.))
        for a, b in zip(poses, poses[1:]):
            self.assertLessEqual(abs(a[-1] - b[-1]), .0075)

    def test_slower_feedback_does_not_chop_a_60_hz_trajectory_into_stops(self):
        for hz in (25, 30, 35, 40, 45, 50, 60):
            with self.subTest(hz=hz):
                self.check_feedback_cadence(hz)

    def check_feedback_cadence(self, hz):
        plugin = next(p for p in self.bundle.plugins if p.PREFIX == 'arm_gesture')
        tracker = self.bundle.tracker
        aid, cancelled = tracker.begin('arms', 'arm_gesture', notify=False)
        self.addCleanup(tracker.cancel, 'arms', 'cleanup')
        now = 0.
        frames = []
        target = START[:-1] + [.16]
        plan = {'runtime_urdf_sha256': 'fixture', 'action': 'reset', 'speed': .3,
                'start_positions_rad': START, 'waypoints': [
                    {'label': 'reset', 'positions_rad': target, 'hold_s': .2}]}

        def wait(delay):
            nonlocal now
            now += delay
            return cancelled.is_set()

        def wait_sensor(stamp, timeout):
            budget = timeout + plugin.PERIOD
            self.assertLessEqual(budget, plugin.MAX_SAMPLE_INTERVAL_S + 1e-9)
            self.assertLessEqual(max(map(abs, frames[-1][1])) * budget, .3 * .025 + 1e-9)
            wait(max(0., min(timeout, (stamp + 1) / hz - now)))

        def feedback(*_):
            pose = frames[-1][0] if frames else START
            tick = int(now * hz + 1e-9)
            return {'q': [0.] * 4 + pose + [0., 0.], 'captured_at': tick / hz, 'capture_ns': tick}

        def send(pose, velocity=None):
            frames.append((pose, velocity, now))

        with patch.object(fixtures.driver, 'time') as clock, patch.object(cancelled, 'wait', wait), \
                patch.object(self.bundle.sensors, 'wait_for_joint_update', wait_sensor), \
                patch.object(plugin, '_checked', feedback), patch.object(plugin, '_send', send), \
                patch.object(plugin, '_settle', return_value=0.):
            clock.monotonic.side_effect = lambda: now
            plugin._run(aid, cancelled, self.ros.connection[1], 0., plan)
        result = self.call('info')['last_result']
        self.assertEqual(result['status'], 'completed')
        self.assertEqual(result['feedback_wait_frames'], 0)
        self.assertTrue(all(v and v[-1] > 0. for _, v, _ in frames[:-1]))
        self.assertEqual(frames[-1][:2], (target, [0.] * 14))
        self.assertAlmostEqual(frames[-1][2], max(1., 40 / hz), delta=1/hz)
        for (a, _, _), (b, _, _) in zip(frames, frames[1:]):
            self.assertLessEqual(b[-1]-a[-1], .3 * .025 + 1e-9)

    def test_single_duplicate_in_mid_motion_holds_and_resumes_without_a_phase_jump(self):
        plugin = next(p for p in self.bundle.plugins if p.PREFIX == 'arm_gesture')
        tracker = self.bundle.tracker
        aid, cancelled = tracker.begin('arms', 'arm_gesture', notify=False)
        self.addCleanup(tracker.cancel, 'arms', 'cleanup')
        now = 0.
        frames = []
        target = START[:-1] + [.16]
        plan = {'runtime_urdf_sha256': 'fixture', 'action': 'reset', 'speed': .3,
                'start_positions_rad': START, 'waypoints': [
                    {'label': 'reset', 'positions_rad': target, 'hold_s': .2}]}

        def wait(delay):
            nonlocal now
            now += delay
            return cancelled.is_set()

        def feedback(*_):
            # Last accepted capture is repeated just as joint speed peaks.
            stamp = len(frames) if len(frames) == 30 else len(frames) + 1
            pose = frames[-1][0] if frames else START
            return {'q': [0.] * 4 + pose + [0., 0.], 'captured_at': now, 'capture_ns': stamp}

        def send(pose, velocity=None):
            frames.append((pose, velocity))

        with patch.object(fixtures.driver, 'time') as clock, patch.object(cancelled, 'wait', wait), \
                patch.object(plugin, '_checked', feedback), patch.object(plugin, '_send', send), \
                patch.object(plugin, '_settle', return_value=0.):
            clock.monotonic.side_effect = lambda: now
            plugin._run(aid, cancelled, self.ros.connection[1], 0., plan)
        result = self.call('info')['last_result']
        self.assertEqual(result['status'], 'completed')
        self.assertEqual(result['repeated_feedback_frames'], 1)
        self.assertEqual(frames[30], (frames[29][0], None))
        # One second nominal duration, six fresh samples to recover.
        phase = .5
        for i in range(1, 7):
            phase += plugin.PERIOD * i / 6
            position, velocity = frames[30 + i]
            self.assertAlmostEqual(position[-1], .16 * fixtures.driver.arm_gestures.motion_ratio(phase))
            self.assertAlmostEqual(velocity[-1], .16 * fixtures.driver.arm_gestures.motion_rate(phase) * i / 6)
        self.assertEqual(frames[-1], (target, [0.] * 14))

    def test_normal_checking_and_sending_time_is_included_in_the_frame_period(self):
        plugin = next(p for p in self.bundle.plugins if p.PREFIX == 'arm_gesture')
        tracker = self.bundle.tracker
        aid, cancelled = tracker.begin('arms', 'arm_gesture', notify=False)
        self.addCleanup(tracker.cancel, 'arms', 'cleanup')
        now = 0.
        sent, poses = [], [START]
        target = START[:-1] + [.02]
        plan = {'runtime_urdf_sha256': 'fixture', 'action': 'reset', 'speed': .3,
                'start_positions_rad': START, 'waypoints': [
                    {'label': 'reset', 'positions_rad': target, 'hold_s': .2}]}

        def wait(delay):
            nonlocal now
            now += delay
            return cancelled.is_set()

        def feedback(*_):
            nonlocal now
            now += .001
            return {'q': [0.] * 4 + poses[-1] + [0., 0.], 'captured_at': now,
                    'capture_ns': round(now * 1e9)}

        def send(pose, velocity=None):
            nonlocal now
            now += .004
            sent.append(now)
            poses.append(pose)

        with patch.object(fixtures.driver, 'time') as clock, patch.object(cancelled, 'wait', wait), \
                patch.object(plugin, '_checked', feedback), patch.object(plugin, '_send', send), \
                patch.object(plugin, '_settle', return_value=0.):
            clock.monotonic.side_effect = lambda: now
            plugin._run(aid, cancelled, self.ros.connection[1], 0., plan)
        self.assertEqual(self.call('info')['last_result']['status'], 'completed')
        self.assertGreater(len(sent), 2)
        for a, b in zip(sent, sent[1:]):
            self.assertAlmostEqual(b - a, 1/60 + .001)
        self.assert_pose(poses[-1], target)

    def test_unconfirmed_reset_cannot_cancel_or_replace_an_active_action(self):
        aid = self.start('salute')
        with self.bundle.tracker.lock:
            before = list(self.ros.published)
            self.assertEqual(self.call('reset')['state'], 'error')
            self.assertEqual(self.call('reset', confirm=False)['state'], 'error')
            self.assertEqual(self.call('reset', confirm=True)['state'], 'error')
            self.assertTrue(self.bundle.tracker.current('arms', aid))
            self.assertEqual(self.ros.published, before)
        self.call('stop')
        self.assert_terminal(aid, 'cancelled')

    def test_stop_holds_measured_pose_without_cancelling_other_owners(self):
        tracker = self.bundle.tracker
        head, _ = tracker.begin('head', 'head', notify=False)
        self.addCleanup(tracker.cancel, 'head', 'cleanup')
        aid = self.start('high_five')
        self.assertTrue(fixtures.wait_until(self.positions))
        with tracker.lock:
            hold = START[:7] + [-.11, -.05, 0., -.12, 0., 0., 0.]
            self.measured(hold)
            result = self.call('stop')
            self.assertIs(result['hold_sent'], True)
            self.assertIs(result['physical_stop_confirmed'], False)
            count = len(self.ros.published)
        self.assert_terminal(aid, 'cancelled')
        self.assertTrue(tracker.current('head', head))
        self.assert_pose(self.positions()[-1], hold)
        self.assertEqual(self.call('stop')['state'], 'idle')
        self.assertEqual(len(self.ros.published), count)
        self.assertFalse(self.ros.sent_services)
        self.assertEqual({topic for topic, _, _ in self.ros.published}, {ARM_TOPIC})

    def assert_interrupt_pauses_whole_body(self, hook):
        tracker = self.bundle.tracker
        head, _ = tracker.begin('head', 'head', notify=False)
        self.addCleanup(tracker.cancel, 'head', 'cleanup')
        aid = self.start('high_five')
        schema = next(tool for tool in self.bundle.get_all_tools()
                      if tool['name'] == 'arm_gesture')['inputSchema']
        binding = schema['x-hooks'][hook]
        result = self.call(binding['action'], **binding['params'])
        self.assertEqual(result['state'], 'paused', result)
        self.assertEqual(result['scope'], 'whole_body')
        self.assert_terminal(aid, 'cancelled')
        self.assertFalse(tracker.current('head', head))
        self.assertTrue(self.bundle.state.motion_blocked)
        self.assertIn(('/enable_control', 'std_srvs/SetBool', {'data': False}), self.ros.sent_services)

    def test_motion_interrupt_pauses_other_motion_owners(self):
        self.assert_interrupt_pauses_whole_body('on_interrupt_motion')

    def test_all_interrupt_pauses_other_motion_owners(self):
        self.assert_interrupt_pauses_whole_body('on_interrupt_all')

    def test_stop_whole_body_requires_a_boolean(self):
        tracker = self.bundle.tracker
        head, _ = tracker.begin('head', 'head', notify=False)
        self.addCleanup(tracker.cancel, 'head', 'cleanup')
        for value in ('true', 1, None):
            with self.subTest(value=value):
                self.assertEqual(self.call('stop', whole_body=value)['state'], 'error')
                self.assertTrue(tracker.current('head', head))
        self.assertFalse(self.ros.sent_services)
        self.assertFalse(self.ros.published)

    def settle_worker(self, hold):
        """Feed the real endpoint gate independently of interpolation timing."""
        plugin = next(p for p in self.bundle.plugins if p.PREFIX == 'arm_gesture')
        tracker = self.bundle.tracker
        aid, cancelled = tracker.begin('arms', 'arm_gesture', notify=False)
        self.addCleanup(tracker.cancel, 'arms', 'cleanup')
        target = START[:-1] + [.1]
        sent = time.monotonic()
        source = {'q': [0.] * 4 + target + [0., 0.], 'captured_at': sent-.01,
                  'capture_ns': time.time_ns(), 'phase': 'stale'}
        observed = {name: threading.Event() for name in ('stale', 'target', 'off_target')}
        done = threading.Event()
        results, errors = [], []

        def checked(*_args):
            observed[source['phase']].set()
            return {key: list(value) if key == 'q' else value
                    for key, value in source.items() if key != 'phase'}

        def update(positions, phase='target'):
            with tracker.lock:
                source.update(q=[0.] * 4 + list(positions) + [0., 0.],
                              captured_at=time.monotonic(), capture_ns=time.time_ns(), phase=phase)

        def run():
            try:
                results.append(plugin._settle(aid, cancelled, self.ros.connection[1], 'fixture-model',
                                              target, sent, hold, sent))
            except Exception as exc:
                errors.append(exc)
            finally:
                done.set()

        patcher = patch.object(plugin, '_checked', side_effect=checked)
        patcher.start()
        self.addCleanup(patcher.stop)
        worker = threading.Thread(target=run)
        worker.start()

        def close():
            cancelled.set()
            worker.join(1)
            self.assertFalse(worker.is_alive())

        self.addCleanup(close)
        return target, update, observed, done, results, errors

    def test_zero_hold_still_requires_a_fresh_feedback_sample_at_the_endpoint(self):
        target, update, observed, done, results, errors = self.settle_worker(0.)
        self.assertTrue(observed['stale'].wait(1))
        self.assertFalse(done.wait(.05), 'a pre-command sample cannot confirm arrival')
        update(START, 'off_target')
        self.assertTrue(observed['off_target'].wait(1))
        self.assertFalse(done.wait(.05), 'fresh feedback outside the target tolerance cannot pass')
        update(target)
        self.assertTrue(done.wait(1), 'zero hold should pass on the first fresh converged sample')
        self.assertEqual(errors, [])
        self.assertEqual(results, [0.])

    def test_settle_rejects_tracking_error_above_the_gesture_budget(self):
        target, update, observed, done, results, errors = self.settle_worker(0.)
        self.assertTrue(observed['stale'].wait(1))
        update([target[0] + .21, *target[1:]], 'off_target')
        self.assertTrue(done.wait(1))
        self.assertFalse(results)
        self.assertEqual(len(errors), 1)
        self.assertIn('tracking error', str(errors[0]))

    def test_final_endpoint_requires_continuous_stability_and_resets_after_a_deviation(self):
        target, update, observed, done, results, errors = self.settle_worker(.2)
        self.assertTrue(observed['stale'].wait(1))
        update(target)
        self.assertTrue(observed['target'].wait(1))
        self.assertFalse(done.wait(.05), 'one fresh endpoint sample is insufficient for completion')
        update(START, 'off_target')
        self.assertTrue(observed['off_target'].wait(1))
        self.assertFalse(done.wait(.04))
        resumed = time.monotonic()
        deadline = resumed+1.
        while not done.is_set() and time.monotonic() < deadline:
            update(target)
            done.wait(.02)
        self.assertTrue(done.is_set())
        self.assertGreaterEqual(time.monotonic()-resumed, .18)
        self.assertEqual(errors, [])
        self.assertEqual(results, [0.])

    def test_stop_callback_waits_for_the_matching_mcp_response(self):
        aid = self.start('welcome', acknowledge=False)
        self.assertEqual(self.call('stop')['state'], 'idle')
        self.bundle.action_response_sent('other_action')
        self.assertFalse(fixtures.wait_until(lambda: self.callbacks, timeout=.1))
        self.bundle.action_response_sent(aid)
        self.assert_terminal(aid, 'cancelled')

    def test_failed_stop_hold_latches_before_pause_and_feedback_recovery(self):
        plugin = next(p for p in self.bundle.plugins if p.PREFIX == 'arm_gesture')
        run, pause = plugin._run, self.bundle.pause
        sample = self.bundle.sensors.teleop_snapshot
        worker_exited = threading.Event()
        pausing, release = threading.Event(), threading.Event()
        failures, replies = [], []

        def observe_run(*args):
            try:
                run(*args)
            finally:
                worker_exited.set()

        def fail_hold_once():
            if threading.current_thread() is cancelling and not failures:
                failures.append(len(self.positions()))
                raise RuntimeError('hold sample unavailable')
            return sample()

        def block_pause(*args, **kwargs):
            pausing.set()
            release.wait(2)
            return pause(*args, **kwargs)

        cancelling = threading.Thread(target=lambda: replies.append(self.call('stop')))
        with patch.object(plugin, '_run', observe_run), \
                patch.object(self.bundle.sensors, 'teleop_snapshot', fail_hold_once), \
                patch.object(self.bundle, 'pause', block_pause):
            aid = self.start('high_five')
            self.assertTrue(fixtures.wait_until(self.positions))
            cancelling.start()
            try:
                self.assertTrue(pausing.wait(1))
                self.measured(START)
                self.assertTrue(self.bundle.state.motion_blocked)
                self.assertTrue(self.bundle.tracker.current('arms', aid))
                self.assertTrue(worker_exited.wait(1))
                self.assertEqual(self.call('info')['last_result']['status'], 'error')
                self.assertEqual(failures, [len(self.positions())])
            finally:
                release.set()
                cancelling.join(2)
        self.assertFalse(cancelling.is_alive())
        self.assertEqual(replies[0]['state'], 'error')
        self.assertEqual(self.assert_terminal(aid, 'error')['reason'], 'hold sample unavailable')
        self.assertEqual(failures, [len(self.positions())])

    def test_unselected_arm_changed_after_admission_aborts_before_worker_starts(self):
        with self.bundle.tracker.lock:
            aid = self.start('raise', side='right')
            self.measured([START[0] - .1] + START[1:])
        result = self.assert_terminal(aid, 'error')
        self.assertIn('starting posture changed', result['reason'])
        self.assertFalse(self.positions())

    def test_unselected_arm_changed_after_worker_sample_aborts_before_first_publish(self):
        plugin = next(p for p in self.bundle.plugins if p.PREFIX == 'arm_gesture')
        checked = plugin._checked

        def change_after_sample(*args):
            sample = checked(*args)
            self.measured([START[0] - .1] + START[1:])
            return sample

        with patch.object(plugin, '_checked', change_after_sample):
            aid = self.start('raise', side='right')
            result = self.assert_terminal(aid, 'error')
        self.assertIn('starting posture changed', result['reason'])
        self.assertFalse(self.positions())

    def test_idle_stop_cannot_take_over_an_unrelated_arm_command(self):
        tracker = self.bundle.tracker
        aid, _ = tracker.begin('arms', 'arm', notify=False)
        self.addCleanup(tracker.cancel, 'arms', 'cleanup')
        self.assertEqual(self.call('raise', confirm=True)['state'], 'error')
        self.assertEqual(self.call('stop')['state'], 'idle')
        self.assertTrue(tracker.current('arms', aid))
        self.assertFalse(self.ros.published)
        self.assertFalse(self.ros.sent_services)

    def test_worker_start_failure_releases_private_lease_without_sending_acp(self):
        with patch.object(threading.Thread, 'start', side_effect=RuntimeError('worker unavailable')):
            reply = self.call('raise', confirm=True)
        self.assertIn('worker unavailable', reply['error'])
        self.assertNotIn('action_id', reply)
        self.assertFalse(self.bundle.tracker._active)
        self.assertFalse(self.bundle.tracker._no_completion)
        self.bundle.tracker._callbacks.join()
        self.assertFalse(self.callbacks)
        self.assertFalse(self.ros.published)

    def test_stop_during_enable_preparation_prevents_admission_and_late_motion(self):
        self.ros.emit('/enable_control_state', False)
        entered, release = threading.Event(), threading.Event()
        confirm = self.bundle.confirm_control
        replies = []

        def paused_before_send(token, service, kind, args, *rest):
            if service == '/enable_control' and args['data']:
                entered.set()
                release.wait(2)
            return confirm(token, service, kind, args, *rest)

        with patch.object(self.bundle, 'confirm_control', side_effect=paused_before_send):
            worker = threading.Thread(target=lambda: replies.append(self.call('raise', confirm=True)))
            worker.start()
            try:
                self.assertTrue(entered.wait(1))
                self.assertEqual(self.call('stop')['state'], 'idle')
            finally:
                release.set()
                worker.join(2)
        self.assertFalse(worker.is_alive())
        self.assertEqual(replies[0]['state'], 'error', replies)
        self.assertFalse(self.positions())
        self.assertNotIn(('/enable_control', 'std_srvs/SetBool', {'data': True}), self.ros.sent_services)
        self.assertFalse(self.bundle.tracker._active)
        self.bundle.tracker._callbacks.join()
        self.assertFalse(self.callbacks)

    def test_stale_measurements_abort_and_block_motion(self):
        plugin = next(p for p in self.bundle.plugins if p.PREFIX == 'arm_gesture')
        checked = plugin._checked

        def fresh_until_first_publish(*args):
            if not self.positions():
                self.measured(START)
            return checked(*args)

        self.measured(START)
        with patch.object(plugin, '_checked', side_effect=fresh_until_first_publish):
            aid = self.start('salute')
            result = self.assert_terminal(aid, 'error')
        self.assertTrue(self.positions())
        self.assertIn('stale', result['reason'])
        self.assertTrue(all(q == self.positions()[0] for q in self.positions()),
                        'a cached feedback sample cannot advance arm positions')
        frames = [msg for topic, _, msg in self.ros.published if topic == ARM_TOPIC]
        self.assertFalse(any(frames[-1]['velocity']), 'feedback loss must clear velocity feedforward')
        self.assertTrue(self.bundle.state.motion_blocked)
        self.assertFalse(self.bundle.state.motion_send_uncertain)

    def test_stalled_fresh_feedback_cannot_accumulate_large_joint_error(self):
        plugin = next(p for p in self.bundle.plugins if p.PREFIX == 'arm_gesture')
        with patch.object(plugin, 'LEAD_WAIT_TIMEOUT_S', .12):
            aid = self.start('salute', speed=.8)

            def echo_stalled():
                self.measured(START)
                return bool(self.callbacks)

            self.assertTrue(fixtures.wait_until(echo_stalled, timeout=3.))
        result = self.assert_terminal(aid, 'error')
        self.assertIn('feedback did not catch up', result['reason'])
        targets = self.positions()
        self.assertTrue(targets)
        for command in targets:
            self.assertLessEqual(max(abs(a-b) for a, b in zip(START, command)), .12 + 1e-9)
        count = len(targets)
        self.measured(targets[-1])
        self.assertFalse(fixtures.wait_until(lambda: len(self.positions()) != count, timeout=.1))
        self.assertTrue(self.bundle.state.motion_blocked)

    def test_large_tracking_error_aborts_before_another_frame(self):
        publish = self.bundle.arm_position

        def diverge(target, velocity_rad_s=None):
            publish(target, velocity_rad_s=velocity_rad_s)
            self.measured([target[0] + .21, *target[1:]])

        with patch.object(self.bundle, 'arm_position', side_effect=diverge):
            aid = self.start('raise')
            result = self.assert_terminal(aid, 'error')
        self.assertIn('tracking error', result['reason'])
        self.assertEqual(len(self.positions()), 1)
        self.assertTrue(self.bundle.state.motion_blocked)

    def test_feedback_lag_resumes_with_bounded_steps_after_catching_up(self):
        began = time.monotonic()

        def lag(target):
            return START if time.monotonic() - began < .8 else target

        self.follow('high_five', START, speed=.8, feedback=lag)
        self.assertFalse(self.bundle.state.motion_blocked)

    def test_changed_runtime_model_aborts_before_another_arm_publish(self):
        aid = self.start('welcome')
        self.assertTrue(fixtures.wait_until(self.positions))
        with self.bundle.tracker.lock:
            count = len(self.positions())
            self.ros.params['humanoid_description'] += '\n'
            self.bundle.sensors.discover()
            self.measured(START)
        result = self.assert_terminal(aid, 'error')
        self.assertIn('model changed', result['reason'])
        self.assertEqual(len(self.positions()), count)
        self.assertTrue(self.bundle.state.motion_blocked)

    def test_failed_publish_latches_delivery_uncertainty_and_blocks_restart(self):
        publish = self.ros.publish

        def fail_arm(topic, kind, msg):
            if topic == ARM_TOPIC:
                raise ConnectionError('unknown write outcome')
            publish(topic, kind, msg)

        with patch.object(self.ros, 'publish', side_effect=fail_arm):
            aid = self.start('raise')
            result = self.assert_terminal(aid, 'error')
        self.assertIn('unknown write outcome', result['reason'])
        self.assertTrue(self.bundle.state.motion_blocked)
        self.assertTrue(self.bundle.state.motion_send_uncertain)
        self.assertIn('uncertain', self.call('reset', confirm=True)['error'])
        self.assertFalse(self.positions())
