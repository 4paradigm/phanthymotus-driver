import json
import math
import sys
import time
import types
import unittest
from unittest.mock import patch

import test_driver as fixtures
from test_driver import wait_until


class HeadServoTests(unittest.TestCase):
    tearDown = fixtures.DriverContractTests.tearDown
    call = fixtures.DriverContractTests.call

    def setUp(self):
        fixtures.DriverContractTests.setUp(self)
        self.node.create_subscription = lambda kind, topic, callback, depth: callback
        self.node.destroy_subscription = lambda sub: None
        self.card = self.bundle.head_servo
        # Give the next capture a distinct timestamp on Windows too.
        time.sleep(.03)
        self.ros.raw([0.] * 18 + [math.radians(4), math.radians(-3)])

    def start(self, **opts):
        with patch.dict(sys.modules, {'std_msgs.msg': fixtures.std}):
            return self.call('head_servo', 'start', input_topic='/test/head', **opts)

    def send(self, seq=1, **kwargs):
        time.sleep(.003)
        now = int(time.time()*1000)
        frame = dict(schema='motus.control/1', mode='twist', dof=6, source='test', seq=seq,
                     stamp_ms=now, obs_stamp_ms=now, priority=50, ttl_ms=100, values=[0,0,0,0,.1,.1])
        frame.update(kwargs)
        self.card.subscription(types.SimpleNamespace(data=json.dumps(frame)))

    def test_dry_run_and_wiring(self):
        self.assertEqual(self.call('head_servo', 'start')['state'], 'error')
        desc = self.card.info()['control_interface']
        self.assertEqual(desc['frame'], 'zhead_1_link')
        self.assertEqual(desc['rate']['expected_hz'], 15)
        self.assertEqual(desc['limits']['upper'], [0., 0., 0., 0., .15, .2])
        self.assertTrue(self.start()['dry_run'])
        self.send()
        self.assertTrue(wait_until(lambda: self.card.applied == 1), self.card.info())
        yaw, pitch = self.card.target
        self.assertTrue(4 < yaw < 4.2 and -3 < pitch < -2.8)
        self.assertEqual([round(v, 6) for v in self.card.info()['actual_deg']], [4., -3.])
        self.assertGreaterEqual(self.card.info()['counts']['accepted'], 1)
        self.assertFalse(self.ros.published)
        self.assertFalse(self.ros.sent_services)

    def test_ttl_holds_feedback_once(self):
        self.assertEqual(self.start(dry_run=False)['state'], 'ready')
        self.send(ttl_ms=60)
        self.assertTrue(wait_until(lambda: len(self.ros.published) >= 4), self.card.info())
        self.assertEqual([p[0] for p in self.ros.published], ['/cmd_head_vel', '/robot_head_motion_data']*2)
        self.assertAlmostEqual(self.ros.published[-1][2]['joint_data'][0], 4.)
        self.assertAlmostEqual(self.ros.published[-1][2]['joint_data'][1], -3.)
        info = self.card.info()
        self.assertEqual(info['last']['verdict'], 'HOLD')
        self.assertEqual(info['counts']['holds'], 1)
        self.assertEqual(info['counts']['published'], 2)
        self.call('head_servo', 'stop')
        self.assertEqual(len(self.ros.published), 4)

    def test_ownership(self):
        self.start()
        self.assertEqual(self.call('head', 'zero')['state'], 'error')
        self.call('head_servo', 'pause')
        self.assertEqual(self.call('head', 'zero')['state'], 'executing')
        self.assertEqual(self.call('head_servo', 'resume')['state'], 'error')

    def test_live_to_dry_and_old_frame(self):
        self.assertEqual(self.start(dry_run=False)['state'], 'ready')
        self.send()
        self.assertTrue(wait_until(lambda: self.card.moving))
        self.assertTrue(self.call('head_servo', 'config', dry_run=True)['dry_run'])
        self.assertEqual(len(self.ros.published), 4)
        self.send(stamp_ms=int(time.time()*1000)-50)
        self.assertTrue(wait_until(lambda: self.card.last_error is not None))
        self.assertEqual(self.card.applied, 1)

    def test_hold_failure_latches(self):
        self.assertEqual(self.start(dry_run=False)['state'], 'ready')
        self.send()
        self.assertTrue(wait_until(lambda: self.card.moving))
        with patch.object(self.ros, 'publish', side_effect=OSError('offline')):
            self.assertEqual(self.call('head_servo', 'pause')['state'], 'error')
            self.assertTrue(self.card.info()['hold_unconfirmed'])
            self.assertEqual(self.call('head_servo', 'resume')['state'], 'error')
            self.assertEqual(self.call('head', 'zero')['state'], 'error')
        self.assertEqual(self.call('head_servo', 'stop')['state'], 'idle')

    def test_dry_run_works_in_normal_paused_state_without_enabling(self):
        self.call('base_drive', 'stop_move')
        self.assertFalse(self.bundle.state.confirmed_enable())
        before_services, before_pub = len(self.ros.services), len(self.ros.published)
        result = self.start()
        self.assertEqual(result['state'], 'ready')
        self.assertEqual(result['stream_state'], 'running')
        self.send()
        self.assertTrue(wait_until(lambda: self.card.applied == 1), self.card.info())
        self.assertEqual(self.card.info()['state'], 'running')
        self.assertEqual(self.card.info()['owner'], 'head_servo')
        self.assertEqual(len(self.ros.services), before_services)
        self.assertEqual(len(self.ros.published), before_pub)
        # Still exclusive while running: pause releases the reservation.
        self.assertEqual(self.call('head', 'zero')['state'], 'error')
        self.assertEqual(self.call('head_servo', 'pause')['state'], 'paused')
        self.assertIsNone(self.card.info()['owner'])

    def test_live_start_in_paused_state_has_actionable_refusal(self):
        self.call('base_drive', 'stop_move')
        before_services, before_pub = len(self.ros.services), len(self.ros.published)
        result = self.start(dry_run=False)
        self.assertEqual(result['state'], 'error')
        self.assertIn('dry_run=true', result['error'])
        self.assertIn('confirmed enabled BaseArm', result['error'])
        self.assertEqual(len(self.ros.services), before_services)
        self.assertEqual(len(self.ros.published), before_pub)
        self.assertEqual(self.card.info()['state'], 'idle')

    def test_explicit_zero_holds_measured_and_records_hold(self):
        self.assertEqual(self.start(dry_run=False)['state'], 'ready')
        self.send(seq=1)
        self.assertTrue(wait_until(lambda: self.card.moving))
        self.send(seq=2, values=[0, 0, 0, 0, 0, 0])
        self.assertTrue(wait_until(lambda: not self.card.moving), self.card.info())
        info = self.card.info()
        self.assertEqual(info['last'], {'verdict': 'HOLD', 'reason': 'zero'})
        self.assertEqual(info['target_deg'], None)
        self.assertEqual(self.ros.published[-2][0], '/cmd_head_vel')
        self.assertEqual([round(v, 6) for v in self.ros.published[-1][2]['joint_data']], [4., -3.])
        self.assertGreaterEqual(info['counts']['holds'], 1)
        self.call('head_servo', 'stop')

    def test_rejection_is_visible_until_a_valid_frame_is_applied(self):
        self.assertTrue(self.start()['dry_run'])
        self.send(seq=1, values=[.1, 0, 0, 0, 0, 0])
        self.assertTrue(wait_until(lambda: self.card.last is not None))
        info = self.card.info()
        self.assertEqual(info['last']['verdict'], 'rejected')
        self.assertIn('rejected', info['last_error'])
        self.assertEqual(info['applied'], 0)
        self.assertGreaterEqual(info['counts']['rejected'], 1)
        self.send(seq=2)
        self.assertTrue(wait_until(lambda: self.card.applied == 1), self.card.info())
        self.assertIsNone(self.card.info()['last_error'])

    def test_feedback_non_finite_or_out_of_v63_bounds_blocks(self):
        self.assertTrue(self.start()['dry_run'])
        time.sleep(.03)
        self.ros.raw(q=[0.] * 18 + [math.radians(31), 0.])
        self.send(seq=1)
        self.assertTrue(wait_until(lambda: self.card.last_error is not None), self.card.info())
        self.assertIn('invalid head feedback', self.card.last_error)
        self.assertEqual(self.card.applied, 0)
        time.sleep(.03)
        self.ros.raw(q=[0.] * 18 + [float('nan'), 0.])
        self.send(seq=2)
        self.assertTrue(wait_until(lambda: self.card.last_error is not None and
                                  'invalid head feedback' in self.card.last_error))
        self.assertEqual(self.card.applied, 0)
