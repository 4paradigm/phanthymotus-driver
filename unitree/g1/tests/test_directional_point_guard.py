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

    def install_lower_feedback(self):
        self.motors = [SimpleNamespace(q=0., dq=0., mode=1) for _ in range(13)]
        self.sample = SimpleNamespace(message=SimpleNamespace(motor_state=self.motors))
        self.source = SimpleNamespace(snapshot=lambda: self.sample, gaps=0)
        self.guard = MODULE.DirectionalStationaryGuard(
            self.source, clock=lambda: self.now, wall_clock=lambda: self.wall)
        self.refresh_lower()

    def refresh_lower(self):
        self.sample.sampled_ns = self.sample.received_ns = round(self.now * 1e9)

    def qualify_lower(self):
        self.install_lower_feedback()
        self.frame()
        for _ in range(4):
            self.advance()
            self.refresh_lower()
            self.frame()
        self.assertTrue(self.guard.check()['stationary'])

    def execution_frame(self, submode, **changes):
        self.fsm(mode=submode)
        self.guard.update_odom(self.odom(**changes))
        return self.guard.check_execution()

    def test_stationary_submode_transition_preserves_active_path_and_separates_admission(self):
        self.qualify_lower()
        for _ in range(16):
            self.advance()
            self.refresh_lower()
            state = self.execution_frame(1)
            self.assertTrue(state['stationary'], state)
            self.assertEqual(self.guard.check()['reason'], 'fsm_not_operational')
            self.assertTrue(self.guard.check_execution()['stationary'])
        self.assertEqual(state['dwell_s'], 2.5)
        self.assertEqual(state['max_leg_speed_rad_s'], 0.)
        self.assertEqual(state['lowstate_age_s'], 0.)
        self.advance()
        self.refresh_lower()
        self.assertTrue(self.execution_frame(0)['stationary'])
        self.assertEqual(self.guard.check()['reason'], 'settling')
        for _ in range(4):
            self.advance()
            self.refresh_lower()
            state = self.frame()
        self.assertTrue(state['stationary'])

    def test_submode_one_cannot_prime_a_new_execution(self):
        self.install_lower_feedback()
        for _ in range(10):
            self.advance()
            self.refresh_lower()
            self.assertFalse(self.execution_frame(1)['stationary'])
            self.assertFalse(self.guard.check()['stationary'])

    def test_rejected_plan_cannot_reanchor_execution_base_drift(self):
        self.qualify_lower()
        self.advance(.05)
        self.refresh_lower()
        self.assertTrue(self.execution_frame(1, position=[1.015, 2., 3.])['stationary'])
        self.assertFalse(self.guard.check()['stationary'])
        self.advance(.05)
        self.refresh_lower()
        self.assertEqual(self.execution_frame(1, position=[1.022, 2., 3.])['reason'], 'base_drift')
        self.advance(.05)
        self.refresh_lower()
        self.assertFalse(self.execution_frame(1)['stationary'])

    def test_reserved_execution_rejects_gait_in_place_and_slow_joint_drift(self):
        for motor, field, value, reason in [
                (1, 'dq', .101, 'legs_moving'), (12, 'dq', -.031, 'waist_turning'),
                (3, 'q', .7, 'knees_not_upright'), (6, 'q', -.7, 'hips_not_upright'),
                (5, 'q', -.031, 'leg_drift'), (12, 'q', .031, 'waist_drift'),
                (4, 'q', float('nan'), 'lowstate_invalid'),
                (12, 'dq', float('inf'), 'lowstate_invalid'), (0, 'mode', 0, 'lower_body_motor_inactive')]:
            with self.subTest(motor=motor, field=field):
                self.setUp()
                self.qualify_lower()
                self.advance(.05)
                self.refresh_lower()
                self.assertTrue(self.execution_frame(1)['stationary'])
                setattr(self.motors[motor], field, value)
                self.advance(.01)
                self.refresh_lower()
                self.assertEqual(self.guard.check_execution()['reason'], reason)

    def test_lower_evidence_missing_stale_regressing_or_discontinuous_fails_closed(self):
        for case, reason in [('missing', 'lowstate_missing'), ('old', 'lowstate_stale'),
                             ('future', 'lowstate_stale'), ('regression', 'lowstate_discontinuity'),
                             ('gap', 'lowstate_discontinuity')]:
            with self.subTest(case=case):
                self.setUp()
                self.qualify_lower()
                self.advance(.05)
                self.refresh_lower()
                self.assertTrue(self.execution_frame(1)['stationary'])
                if case == 'missing':
                    self.source.snapshot = lambda: None
                elif case == 'old':
                    self.advance(.101)
                elif case == 'future':
                    self.sample.received_ns += 10_000_000
                elif case == 'regression':
                    self.sample.sampled_ns -= 1_000_000
                else:
                    self.source.gaps += 1
                self.assertEqual(self.guard.check_execution()['reason'], reason)

    def test_missing_static_lower_reference_blocks_transition_even_after_feedback_resumes(self):
        self.install_lower_feedback()
        self.settle()  # No fresh LowState at the end of the qualifying odometry window.
        self.assertTrue(self.guard.check()['stationary'])
        self.advance(.05)
        self.refresh_lower()
        self.assertEqual(self.execution_frame(1)['reason'], 'lower_body_reference_missing')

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
