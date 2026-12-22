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
        self.assertTrue(self.start()['dry_run'])
        self.send()
        self.assertTrue(wait_until(lambda: self.card.applied == 1), self.card.info())
        yaw, pitch = self.card.target
        self.assertTrue(4 < yaw < 4.2 and -3 < pitch < -2.8)
        self.assertFalse(self.ros.published)
        self.assertFalse(self.ros.sent_services)

    def test_ttl_holds_feedback_once(self):
        self.assertEqual(self.start(dry_run=False)['state'], 'ready')
        self.send(ttl_ms=60)
        self.assertTrue(wait_until(lambda: len(self.ros.published) >= 4), self.card.info())
        self.assertEqual([p[0] for p in self.ros.published], ['/cmd_head_vel', '/robot_head_motion_data']*2)
        self.assertAlmostEqual(self.ros.published[-1][2]['joint_data'][0], 4.)
        self.assertAlmostEqual(self.ros.published[-1][2]['joint_data'][1], -3.)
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
        self.assertTrue(wait_until(lambda: self.card.last is not None))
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
