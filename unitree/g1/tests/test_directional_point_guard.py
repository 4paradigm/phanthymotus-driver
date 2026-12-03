"""Stationary admission and execution evidence from the existing G1 publishers."""
import json
import math
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import _point_test_helpers
import directional_stationary as MODULE


class StationaryGuardTests(unittest.TestCase):
    def setUp(self):
        self.now = 1000.
        self.wall = 1700001000.
        self.guard = MODULE.DirectionalStationaryGuard(
            None, clock=lambda: self.now, wall_clock=lambda: self.wall)

    def advance(self, delta=.125):
        self.now += delta
        self.wall += delta

    def fsm(self, mode=0, fsm_id=500):
        self.guard.update_fsm(dict(fsm_id=fsm_id, fsm_mode=mode, ts=self.wall))

    @staticmethod
    def odom(**changes):
        return dict({'velocity': [0., 0., 0.], 'position': [1., 2., 3.],
                     'imu': {'rpy': [0., 0., 0.]}, 'yaw_speed': 0.}, **changes)

    def frame(self, **changes):
        self.fsm()
        self.guard.update_odom(self.odom(**changes))
        return self.guard.check()

    def settle(self, **changes):
        self.frame(**changes)
        for _ in range(4):
            self.advance()
            state = self.frame(**changes)
        self.assertTrue(state['stationary'], state)
        return state

    def test_requires_fresh_fsm_and_independently_advancing_odometry(self):
        self.assertEqual(self.guard.check()['reason'], 'fsm_missing')
        self.fsm()
        self.assertEqual(self.guard.check()['reason'], 'odometry_missing')
        self.guard.update_odom(self.odom())
        self.assertEqual(self.guard.check()['reason'], 'settling')
        self.advance(.25)
        self.fsm()
        self.assertEqual(self.guard.check()['dwell_s'], 0.)
        self.advance(.001)
        self.assertEqual(self.guard.check()['reason'], 'odometry_stale')

    def test_admits_static_normal_mode_after_observed_dwell(self):
        self.assertEqual(self.settle()['reason'], 'stationary_observed')
        self.assertEqual(self.guard.check()['dwell_s'], .5)

    def test_old_zero_dwell_profiles_still_require_stationarity_evidence(self):
        self.guard = MODULE.DirectionalStationaryGuard(
            None, {'hold_s': 0}, clock=lambda: self.now, wall_clock=lambda: self.wall)
        self.assertEqual(self.frame()['reason'], 'settling')
        self.assertEqual(self.guard.check()['required_dwell_s'], .5)

    def test_dwell_is_interrupted_by_each_motion_or_pose_limit(self):
        cases = [
            ({'velocity': [0., -.05, 0.]}, 'base_moving'),
            ({'velocity': [.015, .015, 0.]}, 'base_moving'),
            ({'velocity': [0., 0., .04]}, 'base_moving'),
            ({'yaw_speed': -.05}, 'base_turning'),
            ({'imu': {'rpy': [0., math.radians(15), 0.]}}, 'odometry_tilt'),
            ({'position': [1., 2.03, 3.]}, 'base_drift'),
            ({'imu': {'rpy': [0., 0., -.04]}}, 'base_yaw_drift'),
        ]
        for changes, reason in cases:
            with self.subTest(reason=reason, changes=changes):
                self.setUp()
                self.settle()
                self.advance()
                self.assertEqual(self.frame(**changes)['reason'], reason)
                self.advance()
                self.assertEqual(self.frame()['reason'], 'settling')

    def test_small_heading_difference_across_wrap_stays_eligible(self):
        self.settle(imu={'rpy': [0., 0., math.pi-.001]})
        self.advance()
        self.assertTrue(self.frame(imu={'rpy': [0., 0., -math.pi+.001]})['stationary'])

    def test_dynamic_and_foreign_modes_revoke_immediately_and_reset_the_dwell(self):
        for fsm_id, mode in [(500, 1), (500, 2), (0, 0), (501, 0)]:
            with self.subTest(fsm=(fsm_id, mode)):
                self.setUp()
                self.settle()
                self.advance()
                self.fsm(fsm_id=fsm_id, mode=mode)
                self.assertEqual(self.guard.check()['reason'], 'fsm_not_operational')
                self.advance()
                self.assertEqual(self.frame()['reason'], 'settling')

    def test_invalid_odometry_revokes_previous_observation(self):
        for frame in [None, {}, self.odom(velocity=[True, 0., 0.]),
                      self.odom(position=[0., 1.]), self.odom(velocity=[float('inf'), 0., 0.]),
                      self.odom(imu={'rpy': [0., None, 0.]}), self.odom(yaw_speed='0')]:
            with self.subTest(frame=frame):
                self.setUp()
                self.settle()
                self.guard.update_odom(frame)
                self.assertEqual(self.guard.check()['reason'], 'odometry_invalid')

    def test_receipt_and_source_clocks_each_expire_mode(self):
        for local_delta, source_delta in ((.251, .1), (.1, .251), (-.01, 0.), (0., -.01)):
            self.setUp()
            self.settle()
            self.now += local_delta
            self.wall += source_delta
            self.assertEqual(self.guard.check()['reason'], 'fsm_stale')

    def test_discontinuity_in_either_input_requires_new_dwell_even_without_polling(self):
        for update in ('odom', 'fsm'):
            self.setUp()
            self.settle()
            for _ in range(3):
                self.advance()
                if update == 'odom':
                    self.guard.update_odom(self.odom())
                else:
                    self.fsm()
            self.advance()
            self.assertEqual(self.frame()['reason'], 'settling')

    def test_tighter_gap_applies_immediately_during_feedback_silence(self):
        self.guard = MODULE.DirectionalStationaryGuard(
            None, {'max_sample_gap_s': .125}, clock=lambda: self.now, wall_clock=lambda: self.wall)
        self.settle()
        self.advance(.126)
        self.assertEqual(self.guard.check()['reason'], 'fsm_stale')
        self.fsm()
        self.assertEqual(self.guard.check()['reason'], 'odometry_stale')

    def test_expired_source_data_cannot_bridge_dwell_between_fresh_receipts(self):
        self.settle()
        for _ in range(3):
            self.advance(.125)
            self.guard.update_fsm(dict(fsm_id=500, fsm_mode=0, ts=self.wall-.05*(_+1)))
            self.guard.update_odom(self.odom())
        self.assertTrue(self.guard.check()['stationary'])
        self.advance(.125)
        self.guard.update_fsm(dict(fsm_id=500, fsm_mode=0, ts=self.wall-.15))
        self.guard.update_odom(self.odom())
        self.assertEqual(self.guard.check()['reason'], 'settling')

    def test_bad_fsm_frames_revoke_dwell(self):
        for diff, reason in ((0., 'fsm_time_not_advancing'), (-.01, 'fsm_time_not_advancing'),
                             (.25, 'fsm_stale'), (float('nan'), 'fsm_invalid')):
            self.setUp()
            self.settle()
            self.guard.update_fsm(dict(fsm_id=500, fsm_mode=0, ts=self.wall+diff))
            self.assertEqual(self.guard.check()['reason'], reason)
            self.advance()
            self.assertEqual(self.frame()['reason'], 'settling')
        self.guard.update_fsm({'fsm_id': True})
        self.assertEqual(self.guard.check()['reason'], 'fsm_invalid')

    def test_close_is_final(self):
        self.settle()
        self.guard.close()
        self.advance()
        self.assertEqual(self.frame()['reason'], 'closed')

    def test_node_wires_both_inputs_and_invalidates_malformed_frames(self):
        subscriptions = {}
        node = SimpleNamespace(create_subscription=lambda typ, topic, callback, qos:
                               subscriptions.update({topic: callback}))
        modules = {
            'rclpy.node': SimpleNamespace(Node=lambda name: node),
            'rclpy.qos': SimpleNamespace(QoSProfile=lambda **kwargs: kwargs,
                ReliabilityPolicy=SimpleNamespace(BEST_EFFORT=1),
                HistoryPolicy=SimpleNamespace(KEEP_LAST=1),
                DurabilityPolicy=SimpleNamespace(VOLATILE=1)),
            'std_msgs.msg': SimpleNamespace(String=object),
        }
        with patch.dict('sys.modules', modules):
            self.assertIs(MODULE.create_stationary_node('ubuntu', self.guard), node)
        self.assertEqual(set(subscriptions), {'/ubuntu/loco/motion_state', '/ubuntu/loco/state'})
        send_mode = subscriptions['/ubuntu/loco/motion_state']
        send_odom = subscriptions['/ubuntu/loco/state']
        for _ in range(5):
            self.advance()
            send_mode(SimpleNamespace(data=json.dumps(dict(fsm_id=500, fsm_mode=0, ts=self.wall))))
            send_odom(SimpleNamespace(data=json.dumps(self.odom())))
        self.assertTrue(self.guard.check()['stationary'])
        send_odom(SimpleNamespace(data='not JSON'))
        self.assertEqual(self.guard.check()['reason'], 'odometry_invalid')
        send_mode(SimpleNamespace(data='[]'))
        self.assertEqual(self.guard.check()['reason'], 'fsm_invalid')


if __name__ == '__main__':
    unittest.main()
