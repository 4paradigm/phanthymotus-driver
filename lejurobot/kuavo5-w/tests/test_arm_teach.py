"""Exercise the two Canvas cards through KuavoBundle without a ROS runtime."""
import math
import os
import queue
import tempfile
import unittest
from unittest.mock import patch

from test_driver import FakeNode, FakeRos1, driver, fixture_joint_limits, wait_until
from common.vendor_runtime import marked_strings


POINTS = 'point2point_teach'
TRAJECTORY = 'trajectory_teach'


class ArmTeachTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        env = patch.dict(os.environ, KUAVO_DATA_DIR=temp.name)
        env.start()
        self.addCleanup(env.stop)
        self.ros = FakeRos1()
        config = {'plugins': {'joints': {'enabled': True}}, 'motion_enabled': False,
                  'sensors': {'joint_limits': fixture_joint_limits(self.ros)}}
        self.bundle = driver.KuavoBundle(config, 'test', self.ros, FakeNode())
        self.addCleanup(self.bundle.close)
        self.bundle.sensors.discover()
        self.ros.raw()
        self.events = queue.Queue()
        notify = patch('arm_teach.acp_notify', side_effect=lambda *a, **kw: self.events.put(a))
        notify.start()
        self.addCleanup(notify.stop)
        for card in POINTS, TRAJECTORY:
            self.assertEqual(self.call(card, 'start'), {'state': 'ready'})

    def tearDown(self):
        self.bundle.close()
        self.assertFalse(self.ros.published)
        self.assertFalse(self.ros.sent_services)
        self.assertFalse(self.ros.services)
        self.assertFalse(self.bundle.tracker._active)

    def call(self, card, action, **kwargs):
        return self.bundle.dispatch(card, dict(action=action, **kwargs))

    def test_validate_card_settings_before_startup_and_honor_explicit_overrides(self):
        for card in POINTS, TRAJECTORY:
            for invalid in (None, False, {'enabled': 'false'}):
                with self.subTest(card=card, invalid=invalid):
                    with self.assertRaisesRegex(ValueError, card):
                        driver.KuavoBundle({'plugins': {card: invalid}}, 'test', None, None)
        plugins = {'joints': {}, POINTS: {'enabled': False}, TRAJECTORY: {'dry_run': False}}
        bundle = driver.KuavoBundle({'plugins': plugins}, 'test', FakeRos1(), FakeNode())
        self.addCleanup(bundle.close)
        self.assertEqual({tool['name'] for tool in bundle.get_all_tools()}, {'joints', TRAJECTORY})
        self.assertEqual(bundle.dispatch(TRAJECTORY, {'action': 'start'})['state'], 'error')

    def test_dry_run_never_enables_hardware_or_requires_pico(self):
        self.assertEqual({tool['name'] for tool in self.bundle.get_all_tools()},
                         {POINTS, TRAJECTORY, 'joints'})
        for card in POINTS, TRAJECTORY:
            for action in ('start', 'config', 'play'):
                self.assertEqual(self.call(card, action, dry_run=False, confirm=True)['state'], 'error')
            self.assertFalse(self.call(card, 'info')['actuation_enabled'])
        result = self.call(POINTS, 'begin_drag', side='arms', confirm=True)
        self.assertEqual(result['state'], 'error')
        self.assertFalse(result['executed'])
        for side in ('head', 'upper_body', 'base', None):
            self.assertEqual(self.call(POINTS, 'record_point', side=side, name='A')['state'], 'error')
        for confirm in (1, 'true', False, None):
            result = self.call(TRAJECTORY, 'start_recording', name='bad', side='arms', confirm=confirm)
            self.assertEqual(result['state'], 'error')
        self.assertFalse(self.call(TRAJECTORY, 'status')['recording'])

    def test_hand_guiding_stays_off_even_when_the_model_can_estimate_gravity(self):
        for card in (POINTS, TRAJECTORY):
            info = self.call(card, 'info')
            self.assertTrue(info['feedback_ready'])
            self.assertIn('gravity_model_error', info)
            self.assertNotIn('static_hold_estimate_nm', info)
            with patch('arm_teach.holding_torques', return_value=[.3] * 14):
                info = self.call(card, 'info')
            self.assertEqual(info['static_hold_estimate_nm'], [.3] * 14)
            self.assertFalse(info['drag_available'])
            self.assertFalse(info['gravity_compensation'])
            self.assertFalse(self.call(card, 'status')['drag_enabled'])
            self.assertNotIn('PICO', info['drag_error'])
        self.assertEqual(self.call(POINTS, 'begin_drag', side='arms', confirm=True)['error'],
                         info['drag_error'])
        self.assertFalse(self.call(TRAJECTORY, 'start_recording', name='A', side='arms',
                                   confirm=True)['drag_enabled'])
        self.call(TRAJECTORY, 'stop_motion')

    def test_capture_slices_and_sequence_keep_measured_joint_order(self):
        left, right = [.1 * i for i in range(1, 8)], [-.1 * i for i in range(1, 8)]
        self.ros.raw([4.] * 4 + left + right + [8., 9.])
        for side, q in (('arms', left + right), ('left', left), ('right', right)):
            result = self.call(POINTS, 'record_point', side=side, name='A')
            self.assertEqual(result['joints_deg'], [round(math.degrees(x), 5) for x in q])
        self.ros.raw()
        self.call(POINTS, 'record_point', side='arms', name='B')
        self.call(POINTS, 'save_sequence', name='pick', side='arms', point_names='["A","B","A"]')
        view = self.call(POINTS, 'preview', kind='sequence', name='pick', side='arms')
        self.assertEqual(view['points_deg'], [view['start_deg'], [0.] * 14, view['start_deg']])
        self.assertTrue(view['within_limits'])
        self.assertEqual(self.call(POINTS, 'delete', side='arms', name='A')['state'], 'error')
        self.ros.connection = (False, 1)
        self.assertFalse(self.call(POINTS, 'info')['feedback_ready'])
        self.assertEqual(self.call(POINTS, 'record_point', side='arms', name='C')['state'], 'error')
        self.assertEqual(self.call(POINTS, 'list', side='arms')['points'], ['A', 'B'])

    def test_fast_rehearsal_waits_for_admission_and_finishes_once(self):
        self.call(POINTS, 'record_point', side='arms', name='A')
        result = self.call(POINTS, 'play', side='arms', name='A', confirm=True)
        aid = result['action_id']
        self.assertEqual(marked_strings(result), [aid])
        self.assertTrue(wait_until(lambda: self.call(POINTS, 'status')['last_result']))
        self.assertTrue(self.events.empty())
        self.assertEqual(marked_strings(self.call(POINTS, 'status')), [])
        self.bundle.action_response_sent(aid)
        event = self.events.get(timeout=1)
        self.assertEqual(event[:2], (aid, 'completed'))
        self.assertTrue(event[2]['simulated'])
        self.assertFalse(event[2]['executed'])
        self.assertEqual(event[3], POINTS)
        self.bundle.action_response_sent(aid)
        self.assertTrue(self.events.empty())

    def test_trajectory_deduplicates_pauses_changes_rate_and_resumes(self):
        call = lambda action, **kw: self.call(TRAJECTORY, action, **kw)
        args = dict(side='arms', name='test')
        base = self.bundle.sensors.teleop_snapshot()['capture_ns']
        def measured(offset_ms, value):
            seconds, ns = divmod(base + offset_ms * 1_000_000, 1_000_000_000)
            self.ros.raw([0.] * 4 + [value] * 14 + [0.] * 2,
                         sensor_time={'secs': seconds, 'nsecs': ns})
        # Keep the same fresh sensor frame over several sample intervals.
        with patch.object(self.bundle.sensors, 'teleop_snapshot', wraps=self.bundle.sensors.teleop_snapshot) as read:
            self.assertTrue(call('start_recording', confirm=True, **args)['recording'])
            self.assertTrue(wait_until(lambda: read.call_count >= 3))
            self.assertEqual(call('status')['frames'], 1)
            measured(40, .01)
            self.assertTrue(wait_until(lambda: call('status').get('frames') == 2))
            measured(80, 0.)
            self.assertEqual(call('stop_recording')['frames'], 3)
        self.assertEqual(call('preview', **args)['duration_s'], .08)
        first = call('play', confirm=True, rate='0.25x', **args)['action_id']
        self.bundle.action_response_sent(first)
        self.assertEqual(call('pause')['state'], 'paused')
        self.assertEqual(self.events.get(timeout=1)[:2], (first, 'cancelled'))
        self.assertEqual(call('set_rate', rate='2x', confirm=True)['rate'], '2x')
        second = call('resume', confirm=True)['action_id']
        self.assertNotEqual(first, second)
        self.bundle.action_response_sent(second)
        self.assertEqual(self.events.get(timeout=1)[:2], (second, 'completed'))
        self.assertEqual(call('status')['last_result']['simulated_joints_deg'], [0.] * 14)

    def test_cancel_or_lost_feedback_never_publishes_a_partial_take(self):
        for i, action in enumerate(('stop_motion', 'stop', 'disconnect')):
            self.call(TRAJECTORY, 'start')
            self.call(TRAJECTORY, 'start_recording', side='right', name=str(i), confirm=True)
            self.ros.raw([.01] * 20)
            self.assertTrue(wait_until(lambda: self.call(TRAJECTORY, 'status').get('frames') == 2))
            if action == 'disconnect':
                self.ros.connection = (False, 1)
            else:
                self.call(TRAJECTORY, action)
            self.assertTrue(wait_until(lambda: not self.call(TRAJECTORY, 'status')['recording']))
            self.assertFalse(self.call(TRAJECTORY, 'status')['last_result']['saved'])
            self.call(TRAJECTORY, 'start')
            self.assertEqual(self.call(TRAJECTORY, 'list', side='right')['trajectories'], [])
