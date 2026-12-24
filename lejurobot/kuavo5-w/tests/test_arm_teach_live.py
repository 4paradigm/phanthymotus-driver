"""Exercise real playback through the bundle with a simulated ROS transport."""
import math
import os
import queue
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import patch

from test_driver import FakeNode, FakeRos1, driver, fixture_joint_limits
from common.vendor_runtime import marked_strings
from arm_teach_store import TeachStore


class TimedRos(FakeRos1):
    def publish(self, *args):
        self.last_send = time.monotonic()
        super().publish(*args)


class LiveArmCase(unittest.TestCase):
    CARD = 'point2point_teach'

    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.events = queue.Queue()
        for mock in (patch.dict(os.environ, KUAVO_DATA_DIR=temp.name),
                     patch('arm_teach.acp_notify', side_effect=lambda *args, **kw: self.events.put(args))):
            mock.start()
            self.addCleanup(mock.stop)
        callback = patch.object(driver, '_acp_complete')
        self.tracker_callback = callback.start()
        self.addCleanup(callback.stop)
        self.ros = TimedRos()
        self.bundle = self.make_bundle(self.ros)

    def make_bundle(self, ros, *, arm=True, motion=True):
        config = {'plugins': {'joints': {}, 'arm': {'enabled': arm}}, 'motion_enabled': motion,
                  'sensors': {'joint_limits': fixture_joint_limits(ros)}}
        bundle = driver.KuavoBundle(config, 'test', ros, FakeNode())
        self.addCleanup(bundle.close)
        bundle.sensors.discover()
        ros.raw()
        ros.emit('/enable_control_state', True)
        ros.emit('/mobile_manipulator/lb_mpc_control_mode', 3)
        bundle.state.verify_enable()
        return bundle

    def call(self, action, **kwargs):
        return self.bundle.dispatch(self.CARD, dict(action=action, **kwargs))

    def follow(self, initial, until, timeout=2):
        # Keep the measured stream advancing even when an endpoint is held.
        deadline = time.monotonic() + timeout
        while not until():
            if time.monotonic() >= deadline:
                self.fail(f'Playback timed out: {self.call("status")}')
            q = initial
            if self.ros.published:
                q = list(map(math.radians, self.ros.published[-1][2]['position']))
            self.ros.raw([0.] * 4 + q + [0.] * 2)
            time.sleep(.01)


class PointPlaybackTests(LiveArmCase):
    START = [.1] * 7 + [-.2] * 7
    GOAL = [.1 + .01 * i for i in range(1, 8)] + [-.2 - .01 * i for i in range(1, 8)]

    def record(self, side='arms'):
        self.ros.raw([0.] * 4 + self.GOAL + [0.] * 2)
        self.assertEqual(self.call('record_point', side=side, name='A')['state'], 'ready')
        self.ros.raw([0.] * 4 + self.START + [0.] * 2)

    def play(self, side='arms', **kwargs):
        return self.call('play', side=side, name='A', speed_pct=100, **kwargs)

    def admit(self, side='arms'):
        self.record(side)
        result = self.play(side, confirm=True)
        self.assertEqual(result['state'], 'running', result)
        aid = result['action_id']
        self.assertEqual(marked_strings(result), [aid])
        self.assertEqual(set(self.bundle.tracker._active), {'arms', 'lower_body', 'base'})
        return aid

    def terminal(self, aid, status):
        event = self.events.get(timeout=1)
        self.assertEqual(event[:2], (aid, status), event)
        self.assertEqual(event[3], self.CARD)
        self.assertFalse(self.bundle.tracker._active)
        self.bundle.tracker._callbacks.join()
        self.tracker_callback.assert_not_called()
        self.assertTrue(self.events.empty())
        return event[2]

    def test_point_playback_holds_other_arm_and_waits_for_measured_convergence(self):
        self.assertEqual(self.call('start')['state'], 'ready')
        self.assertEqual(self.call('config', dry_run=False, confirm=True)['state'], 'ready')
        for side, section in (('left', slice(0, 7)), ('right', slice(7, 14)), ('arms', slice(14))):
            with self.subTest(side=side):
                self.ros.emit('/mobile_manipulator/lb_mpc_control_mode', 3)
                self.bundle.state.verify_enable()
                self.ros.published.clear()
                aid = self.admit(side)
                self.bundle.action_response_sent('unrelated')
                self.ros.raw([0.] * 4 + self.START + [0.] * 2)
                time.sleep(.05)
                self.assertFalse(self.ros.published)
                self.bundle.action_response_sent(aid)
                self.follow(self.START, lambda: not self.events.empty())
                result = self.terminal(aid, 'completed')
                self.assertTrue(result['measured_convergence'])
                self.assertGreaterEqual(time.monotonic() - self.ros.last_send, .2)
                expected = self.START.copy()
                expected[section] = self.GOAL[section]
                previous = self.START
                for topic, kind, msg in self.ros.published:
                    self.assertEqual((topic, kind), ('/kuavo_arm_traj', 'sensor_msgs/JointState'))
                    self.assertEqual(msg['name'], [f'joint{i}' for i in range(1, 15)])
                    q = list(map(math.radians, msg['position']))
                    self.assertEqual(len(q), 14)
                    for old, new, goal in zip(previous, q, expected):
                        self.assertLessEqual(abs(new - old), .005000001)
                        self.assertLessEqual(abs(goal - new), abs(goal - old) + 1e-9)
                    previous = q
                for actual, goal in zip(previous, expected):
                    self.assertAlmostEqual(actual, goal)
        self.assertFalse(self.ros.sent_services)
        self.assertFalse(self.ros.services)

    def test_live_mode_requires_arm_motion_and_ready_basearm_without_auto_enable(self):
        for settings in ({'arm': False}, {'motion': False}):
            ros = FakeRos1()
            bundle = self.make_bundle(ros, **settings)
            result = bundle.dispatch(self.CARD, dict(action='start', dry_run=False, confirm=True))
            self.assertEqual(result['state'], 'error')
            self.assertFalse(ros.sent_services or ros.published)
        self.ros.emit('/mobile_manipulator/lb_mpc_control_mode', 1)
        self.assertEqual(self.call('start', dry_run=False, confirm=True)['state'], 'error')
        self.ros.emit('/mobile_manipulator/lb_mpc_control_mode', 3)
        self.assertEqual(self.call('start', dry_run=False, confirm=True)['state'], 'ready')
        self.record()
        self.ros.emit('/mobile_manipulator/lb_mpc_control_mode', 1)
        self.assertEqual(self.play(confirm=True)['state'], 'error')
        self.assertFalse(self.ros.sent_services or self.ros.published)

    def test_confirmation_is_strict_on_mode_change_and_each_play(self):
        self.call('start')
        self.record()
        self.assertEqual(self.play(dry_run=False, confirm=True)['state'], 'error')
        for value in (1, 'true', None, False):
            self.assertEqual(self.call('config', dry_run=False, confirm=value)['state'], 'error')
        self.assertEqual(self.call('config', dry_run=False, confirm=True)['state'], 'ready')
        for value in (1, 'true', None, False):
            self.assertEqual(self.play(confirm=value)['state'], 'error')
        self.assertEqual(self.play()['state'], 'error')
        self.assertFalse(self.bundle.tracker._active or self.ros.published)

    def test_busy_channel_rolls_back_only_our_own_leases(self):
        self.call('start', dry_run=False, confirm=True)
        self.record()
        tracker = self.bundle.tracker
        for channel in ('arms', 'lower_body', 'base'):
            aid, cancelled = tracker.begin(channel, 'other', notify=False)
            try:
                self.assertEqual(self.play(confirm=True)['state'], 'error')
                self.assertEqual(list(tracker._active), [channel])
                self.assertTrue(tracker.current(channel, aid))
                self.assertFalse(cancelled.is_set())
            finally:
                tracker.finish(channel, aid, 'other', 'completed', {})
        self.assertFalse(self.ros.published)
        self.assertTrue(self.events.empty())

    def test_cancel_prevents_first_send_and_stops_an_active_stream(self):
        self.call('start', dry_run=False, confirm=True)
        aid = self.admit('left')
        self.call('stop_motion')
        self.assertFalse(self.bundle.tracker._active)
        self.bundle.action_response_sent(aid)
        self.terminal(aid, 'cancelled')
        self.assertFalse(self.ros.published)
        aid = self.admit('right')
        self.bundle.action_response_sent(aid)
        self.follow(self.START, lambda: self.ros.published)
        stopped = self.call('stop_motion')
        self.assertIs(stopped['physical_stop_confirmed'], False)
        sent = len(self.ros.published)
        self.terminal(aid, 'cancelled')
        self.assertEqual(len(self.ros.published), sent)
        self.assertFalse(self.ros.sent_services)

    def test_disconnect_aborts_without_another_command(self):
        self.call('start', dry_run=False, confirm=True)
        aid = self.admit()
        self.bundle.action_response_sent(aid)
        self.follow(self.START, lambda: self.ros.published)
        self.ros.connection = (False, 1)
        sent = len(self.ros.published)
        self.terminal(aid, 'error')
        self.assertEqual(len(self.ros.published), sent)

    def test_publish_failure_blocks_subsequent_playback(self):
        self.call('start', dry_run=False, confirm=True)
        aid = self.admit()
        with patch.object(self.ros, 'publish', side_effect=OSError('unknown delivery')) as publish:
            self.bundle.action_response_sent(aid)
            self.follow(self.START, lambda: not self.events.empty())
            self.terminal(aid, 'error')
            self.assertTrue(self.bundle.state.motion_blocked)
            self.assertTrue(self.bundle.state.motion_send_uncertain)
            self.assertEqual(self.play(confirm=True)['state'], 'error')
            publish.assert_called_once()


class TrajectoryPlaybackTests(LiveArmCase):
    CARD = 'trajectory_teach'

    def setUp(self):
        super().setUp()
        self.assertEqual(self.call('start', dry_run=False, confirm=True)['state'], 'ready')
        self.store = TeachStore(Path(os.environ['KUAVO_DATA_DIR']) / 'kuavo5w' / 'arm_teach.db')
        self.model = self.bundle.sensors.teleop_snapshot()['model_sha256']
        self.clip = dict(side='arms', name='A')
        self.store.save_trajectory('arms', 'A', self.model,
                                   [(0., [0.] * 14), (.5, [.1] * 14), (1., [0.] * 14)])

    def admit(self, **kwargs):
        result = self.call('play', confirm=True, **self.clip, **kwargs)
        self.assertEqual(result['state'], 'running', result)
        aid = result['action_id']
        self.bundle.action_response_sent(aid)
        return aid

    def test_speed_preflight_pause_rate_resume_and_completion(self):
        preview = self.call('preview', **self.clip)
        self.assertIn('1x', preview['allowed_rates'])
        self.assertNotIn('2x', preview['allowed_rates'])
        self.assertEqual(self.call('play', confirm=True, rate='2x', **self.clip)['state'], 'error')
        self.assertFalse(self.ros.published or self.bundle.tracker._active)
        aid = self.admit(rate='0.5x')
        self.follow([0.] * 14, lambda: len(self.ros.published) >= 3)
        paused = self.call('pause')
        self.assertEqual(paused['state'], 'paused')
        self.assertFalse(paused['physical_stop_confirmed'])
        count = len(self.ros.published)
        self.assertEqual(self.events.get(timeout=1)[:2], (aid, 'cancelled'))
        self.assertFalse(self.bundle.tracker._active)
        self.assertEqual(self.call('set_rate', rate='2x', confirm=True)['state'], 'error')
        self.assertEqual(self.call('set_rate', rate='1x', confirm=True)['rate'], '1x')
        self.assertEqual(self.call('resume', confirm=1)['state'], 'error')
        self.ros.raw([0.] * 4 + [.08] * 14 + [0.] * 2)
        self.assertEqual(self.call('resume', confirm=True)['state'], 'error')
        self.assertEqual(len(self.ros.published), count)
        self.ros.raw([0.] * 4 + list(map(math.radians, self.ros.published[-1][2]['position'])) + [0.] * 2)
        resumed = self.call('resume', confirm=True)
        self.assertNotEqual(aid, resumed['action_id'])
        self.bundle.action_response_sent(resumed['action_id'])
        self.follow([0.] * 14, lambda: not self.events.empty())
        event = self.events.get(timeout=1)
        self.assertEqual(event[:2], (resumed['action_id'], 'completed'), event)
        self.assertTrue(event[2]['executed'])
        self.assertTrue(event[2]['measured_convergence'])
        self.assertAlmostEqual(max(cmd[2]['position'][0] for cmd in self.ros.published), math.degrees(.1))
        self.assertFalse(self.bundle.tracker._active)

    def test_path_approach_settles_before_playing(self):
        self.ros.raw([0.] * 4 + [.009] * 14 + [0.] * 2)
        aid = self.admit(timing='path', speed_pct=100)
        self.follow([.009] * 14, lambda: self.call('status').get('phase') == 'settling_start')
        self.assertAlmostEqual(self.ros.published[-1][2]['position'][0], 0.)
        self.assertEqual(self.call('pause')['state'], 'error')
        self.assertEqual(self.call('set_rate', rate='2x', confirm=True)['state'], 'error')
        self.follow([.009] * 14, lambda: not self.events.empty())
        self.assertEqual(self.events.get(timeout=1)[:2], (aid, 'completed'))

    def test_ack_timeout_and_pose_drift_before_delivery_never_publish(self):
        with patch('arm_teach.CompletionGate.wait', return_value=False):
            result = self.call('play', confirm=True, **self.clip)
            self.assertEqual(self.events.get(timeout=1)[:2], (result['action_id'], 'error'))
        self.bundle.action_response_sent(result['action_id'])
        result = self.call('play', confirm=True, **self.clip)
        self.ros.raw([0.] * 4 + [.08] * 14 + [0.] * 2)
        self.bundle.action_response_sent(result['action_id'])
        self.assertEqual(self.events.get(timeout=1)[:2], (result['action_id'], 'error'))
        self.assertFalse(self.ros.published or self.bundle.tracker._active)

    def test_stale_sample_aborts_and_healthy_feedback_cannot_restart(self):
        aid = self.admit()
        self.follow([0.] * 14, lambda: self.ros.published)
        self.assertEqual(self.events.get(timeout=1)[:2], (aid, 'error'))
        count = len(self.ros.published)
        self.ros.raw()
        time.sleep(.06)
        self.assertEqual(len(self.ros.published), count)
        self.assertEqual(self.call('resume', confirm=True)['state'], 'error')
        self.assertFalse(self.bundle.tracker._active)

    def test_revoked_lease_stops_output_and_preserves_the_new_owner(self):
        aid = self.admit()
        self.follow([0.] * 14, lambda: self.ros.published)
        tracker = self.bundle.tracker
        with tracker.lock:
            tracker.cancel('arms', 'external stop')
            replacement, _ = tracker.begin('arms', 'other', notify=False)
            count = len(self.ros.published)
        try:
            self.ros.raw()
            self.assertEqual(self.events.get(timeout=1)[:2], (aid, 'cancelled'))
            self.assertEqual(len(self.ros.published), count)
            self.assertTrue(tracker.current('arms', replacement))
            self.assertEqual(list(tracker._active), ['arms'])
        finally:
            tracker.finish('arms', replacement, 'other', 'completed', {})

    def test_small_drift_before_delivery_uses_a_bounded_first_command(self):
        result = self.call('play', confirm=True, **self.clip)
        self.ros.raw([0.] * 4 + [.009] * 14 + [0.] * 2)
        self.bundle.action_response_sent(result['action_id'])
        self.follow([.009] * 14, lambda: self.ros.published)
        self.call('stop_motion')
        self.assertEqual(self.events.get(timeout=1)[:2], (result['action_id'], 'cancelled'))
        for angle in self.ros.published[0][2]['position']:
            self.assertLess(math.radians(angle), .009)
            self.assertGreaterEqual(math.radians(angle), .009 - .045 / 60 - 1e-9)

    def test_switch_to_dry_run_stops_sending_and_stop_clears_authorization(self):
        aid = self.admit()
        self.follow([0.] * 14, lambda: self.ros.published)
        self.assertTrue(self.call('config', dry_run=True)['dry_run'])
        self.assertEqual(self.events.get(timeout=1)[:2], (aid, 'cancelled'))
        self.assertFalse(self.bundle.tracker._active)
        self.call('config', dry_run=False, confirm=True)
        self.call('stop')
        self.call('start')
        self.assertTrue(self.call('status')['dry_run'])
        self.assertFalse(self.call('status')['actuation_enabled'])
