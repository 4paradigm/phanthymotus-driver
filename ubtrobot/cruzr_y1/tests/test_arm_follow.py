"""Hand guiding without a robot: a simulated arm that lags its targets, and a hand on a spring."""
import math
import random
import unittest
from collections import deque

from arm_follow import ArmFollower, BiasTable, Settings, apply_settings_overrides

LIMITS = [(-165., 165.), (-167., 4.), (-142., 172.), (-113., 71.), (-160., 160.), (-57., 57.), (-84., 84.)]
START = [-75.6, -7.5, 0., 0., 0., 0., 0.]
BIAS = [.14, 1.87, -1.86, .98, .80, 1.54, -.01]


class BiasTableTests(unittest.TestCase):
    def test_interpolates_and_clamps_by_shoulder_pitch(self):
        table = BiasTable([
            {'pitch_deg': 20., 'bias_nm': [2.] * 7},
            {'pitch_deg': -80., 'bias_nm': [-4.] * 7},
        ])
        self.assertEqual([-4.] * 7, table.at(-90.))
        self.assertEqual([2.] * 7, table.at(30.))
        self.assertAlmostEqual(-2.2, table.at(-50.)[0])


class SettingsOverrideTests(unittest.TestCase):
    def test_a_valid_override_replaces_only_the_named_tuning_fields(self):
        settings = apply_settings_overrides(Settings(), {
            'calm_factor': 0.75,
            'push_nm': [1.0] * 7,
            'rest_samples': 12,
        })
        self.assertEqual(0.75, settings.calm_factor)
        self.assertEqual((1.0,) * 7, settings.push_nm)
        self.assertEqual(12, settings.rest_samples)
        self.assertEqual(Settings().hold_push_nm, settings.hold_push_nm)

    def test_the_measured_safety_stops_cannot_be_tuned_from_the_file(self):
        with self.assertRaisesRegex(ValueError, 'follow_setting_not_tunable:hold_push_nm'):
            apply_settings_overrides(Settings(), {'hold_push_nm': 1.0})
        with self.assertRaisesRegex(ValueError, 'follow_setting_not_tunable:max_prediction_age_s'):
            apply_settings_overrides(Settings(), {'max_prediction_age_s': 2.0})

    def test_bad_values_are_rejected(self):
        with self.assertRaisesRegex(ValueError, 'follow_setting_needs_7_values:push_nm'):
            apply_settings_overrides(Settings(), {'push_nm': [1.0]})
        with self.assertRaisesRegex(ValueError, 'follow_setting_must_be_between_0_and_1:calm_factor'):
            apply_settings_overrides(Settings(), {'calm_factor': 1.5})
        with self.assertRaisesRegex(ValueError, 'follow_setting_must_be_a_positive_integer:rest_samples'):
            apply_settings_overrides(Settings(), {'rest_samples': 0})


class Arm:
    """Joints that approach their target with a lag; feedback that arrives late; friction in the motor load."""

    def __init__(self, follower, lag_s=.08, delay=3, friction=1.0, seed=1):
        self.f, self.lag, self.friction = follower, lag_s, friction
        self.q, self.v = list(START), [0.] * 7
        self.late, self.t, self.rng = deque(maxlen=delay + 1), 0., random.Random(seed)
        self.sent = None

    def step(self, push=(0.,) * 7, dt=.02, **override):
        self.t += dt
        if self.sent:
            before = list(self.q)
            self.q = [q + (g - q) * (1 - math.exp(-dt / self.lag)) for q, g in zip(self.q, self.sent)]
            self.v = [(a - b) / dt for a, b in zip(self.q, before)]
        predicted = [7.56, -4.58, -.54, 1.24, .41, .37, -.35]
        drag = [self.friction * max(-1., min(1., v)) for v in self.v]
        effort = [p + b - h + d + self.rng.gauss(0, .01) for p, b, h, d in zip(predicted, BIAS, push, drag)]
        self.late.append((list(self.q), effort))
        q, e = self.late[0]
        now = dict(stamp=self.t, angles=q, effort=e, predicted=predicted, predicted_stamp=self.t - .1)
        now.update(override)
        out = self.f.step(**now)
        self.sent = out or self.sent
        return out

    def rest(self, n=40):
        for _ in range(n):
            self.step()


def hand(joint, value):
    return tuple(value if i == joint else 0. for i in range(7))


class FollowTests(unittest.TestCase):
    def arm(self, settings=Settings(), allowed=lambda a, b: True, **kw):
        arm = Arm(ArmFollower(LIMITS, allowed, settings), **kw)
        arm.rest()
        self.assertIsNone(arm.f.fault)
        return arm

    def test_arm_left_alone_stays_where_it_is(self):
        arm = self.arm()
        arm.rest(3000)
        self.assertEqual(arm.f.target, [round(v, 9) for v in START])

    def test_follows_the_push_either_way_and_stops_when_let_go(self):
        for joint in range(5):
            for sign in (1, -1):
                with self.subTest(joint=joint, sign=sign):
                    arm = self.arm()
                    for _ in range(100):
                        arm.step(hand(joint, 5. * sign))
                    moved = arm.q[joint] - START[joint]
                    self.assertGreater(moved * sign, 2.)
                    at_release = arm.q[joint]
                    for _ in range(15):
                        arm.step()
                    stopped = arm.q[joint]
                    arm.rest(500)
                    self.assertLess(abs(stopped - at_release), 2.)  # at 10 deg/s, 60 ms late and 80 ms of lag
                    self.assertLess(abs(arm.q[joint] - stopped), .1)
                    others = [abs(a - b) for i, (a, b) in enumerate(zip(arm.q, START)) if i != joint]
                    self.assertLess(max(others), .01)

    def test_speed_and_step_stay_bounded_under_a_hard_push(self):
        arm = self.arm()
        last = arm.f.target
        for _ in range(200):
            now = arm.step(hand(0, 15.))
            self.assertLessEqual(abs(now[0] - last[0]), Settings().max_speed[0] * .02 + 1e-9)
            self.assertLessEqual(abs(now[0] - arm.late[0][0][0]), Settings().leash + 1e-9)
            last = now

    def test_a_hand_holding_the_arm_does_not_set_it_swinging(self):
        # The hand is a spring to a fixed place, the worst case for a delayed loop.
        for joint in range(5):
            for stiffness in (1., 3., 6.):
                for delay, lag in ((0, .08), (1, .08), (3, .08), (1, .12), (3, .12)):
                    with self.subTest(joint=joint, stiffness=stiffness, delay=delay, lag=lag):
                        arm = self.arm(delay=delay, lag_s=lag)
                        place, track = START[joint] - 4, []
                        for _ in range(500):
                            arm.step(hand(joint, max(-15., min(15., stiffness * (place - arm.q[joint])))))
                            track.append(arm.q[joint])
                        self.assertLess(max(track[-150:]) - min(track[-150:]), .1)
                        self.assertGreater(min(track), place - 1.4)

    def test_wrist_joints_follow_a_push_both_ways_and_hold_when_let_go(self):
        for joint in (5, 6):
            with self.subTest(joint=joint):
                arm = self.arm()
                before = arm.f.target[joint]
                for _ in range(100):
                    arm.step(hand(joint, 5.))
                moved = arm.f.target[joint]
                self.assertGreater(moved, before)
                for _ in range(100):
                    arm.step(hand(joint, -5.))
                self.assertLess(arm.f.target[joint], moved)
                held = arm.f.target[joint]
                arm.rest(50)
                self.assertAlmostEqual(held, arm.f.target[joint], delta=.5)

    def test_a_static_residual_is_slowly_relearned_while_the_arm_is_still(self):
        follower = ArmFollower(LIMITS, settings=Settings(retare_s=.5))
        for n in range(25):
            follower.step(n * .02, START, [0.] * 7, [0.] * 7, n * .02)
        self.assertIsNotNone(follower.bias)
        before = list(follower.bias)
        effort = [-.3] + [0.] * 6          # a 0.3 Nm offset, below the push threshold
        for n in range(25, 225):
            follower.step(n * .02, START, effort, [0.] * 7, n * .02)
        self.assertLess(abs(follower.push[0]), .05)
        self.assertGreater(follower.bias[0], before[0])

    def test_the_rest_load_is_not_relearned_while_the_arm_is_moving(self):
        follower = ArmFollower(LIMITS, settings=Settings(retare_s=.5))
        for n in range(25):
            follower.step(n * .02, START, [0.] * 7, [0.] * 7, n * .02)
        before = list(follower.bias)
        for n in range(25, 33):
            follower.step(n * .02, START, [-5.] + [0.] * 6, [0.] * 7, n * .02)
        self.assertTrue(any(follower.speed))
        self.assertEqual(before, follower.bias)

    def test_a_small_residual_is_retared_after_a_large_pose_change(self):
        arm = self.arm(Settings(retare_s=.5))
        before = list(arm.f.bias)
        for _ in range(300):
            arm.step(hand(0, 3.))
        self.assertGreater(arm.f.target[0] - START[0], 10.)
        self.assertNotEqual(before, arm.f.bias)

    def test_stops_short_of_a_joint_limit_and_comes_back(self):
        arm = self.arm(Settings(limit_margin=3.))
        for _ in range(1000):
            arm.step(hand(1, 8.))
        self.assertLessEqual(arm.f.target[1], LIMITS[1][1] - 3.)
        for _ in range(100):
            arm.step(hand(1, -8.))
        self.assertLess(arm.f.target[1], LIMITS[1][1] - 4.)

    def test_a_start_inside_the_margin_does_not_jump(self):
        limits = [(START[0] - 1, 165.)] + LIMITS[1:]
        arm = Arm(ArmFollower(limits)); arm.rest()
        for _ in range(100):
            arm.step(hand(0, -5.))
        self.assertAlmostEqual(START[0], arm.f.target[0])
        for _ in range(100):
            arm.step(hand(0, 5.))
        self.assertGreater(arm.f.target[0], START[0] + 1)

    def test_refused_step_holds_and_the_way_back_is_open(self):
        arm = self.arm(allowed=lambda now, then: then[0] <= START[0] + 1 or then[0] < now[0])
        for _ in range(200):
            arm.step(hand(0, 5.))
        self.assertTrue(arm.f.blocked)
        self.assertLessEqual(arm.f.target[0], START[0] + 1)
        for _ in range(100):
            arm.step(hand(0, -5.))
        self.assertLess(arm.f.target[0], START[0])

    def test_bad_feedback_stops_for_good(self):
        nan = [math.nan] * 7
        for reason, bad in (('invalid_feedback', {'effort': nan}), ('invalid_feedback', {'angles': [0.] * 6}),
                            ('joint_feedback_gap', {'stamp': 99., 'predicted_stamp': 99.}), ('joint_feedback_gap', {'stamp': 0.}),
                            ('torque_prediction_stale', {'predicted_stamp': -5.}),
                            ('arm_does_not_follow', {'angles': [v + 4 for v in START]})):
            with self.subTest(reason=reason, bad=bad):
                arm = self.arm()
                self.assertIsNone(arm.step(**bad))
                self.assertEqual(reason, arm.f.fault)
                self.assertIsNone(arm.step(hand(0, 5.)))

    def test_a_late_prediction_serves_until_the_arm_has_moved_on(self):
        arm = self.arm(Settings(max_prediction_age_s=2.0))
        for _ in range(20):
            arm.step(hand(0, 5.))
        since, then = arm.t, arm.f.target[0]
        for _ in range(75):
            arm.step(hand(0, 5.), predicted_stamp=since)
        self.assertTrue(arm.f.waiting)
        self.assertGreater(arm.f.target[0], then + 2.)
        self.assertLess(arm.f.target[0], then + 5.5)
        held = arm.f.target[0]
        for _ in range(50):
            arm.step(hand(0, 5.))
        self.assertIsNone(arm.f.fault)
        self.assertGreater(arm.f.target[0], held + 1)

    def test_the_default_prediction_age_stops_after_one_and_a_half_seconds(self):
        arm = self.arm()
        for _ in range(20):
            arm.step(hand(0, 5.))
        since = arm.t
        for _ in range(76):
            arm.step(hand(0, 5.), predicted_stamp=since)
        self.assertEqual('torque_prediction_stale', arm.f.fault)

    def test_a_heavy_hand_is_followed_no_faster(self):
        arm = self.arm()
        for _ in range(20):
            arm.step(hand(3, 35.))
        before = arm.f.target[3]
        for _ in range(40):
            arm.step(hand(3, 35.))
        self.assertFalse(arm.f.overpushed)
        self.assertAlmostEqual(Settings().max_speed[3] * .8, arm.f.target[3] - before, delta=.1)

    def test_an_unlikely_push_holds_and_following_goes_on_without_letting_go(self):
        arm = self.arm()
        for _ in range(5):
            arm.step(hand(0, 80.))
        held = list(arm.f.target)
        for push in (80., 200., 30.):
            for _ in range(20):
                self.assertEqual(held, arm.step(hand(0, push)))
        self.assertTrue(arm.f.overpushed)
        for _ in range(50):
            arm.step(hand(0, 10.))
        self.assertIsNone(arm.f.fault)
        self.assertFalse(arm.f.overpushed)
        self.assertGreater(arm.f.target[0], held[0] + 1)

    def grip(self, settings, stiffness, lag):
        """Swing over the last 4 s of a joint in a firm grip that hardly moves; the arm is stepped at 500 Hz."""
        f, rng = ArmFollower([(-160., 160.)] * 7, settings=settings), random.Random(2)
        q = v = sent = 0.
        seen, track = (0., 0.), []
        for n in range(430):
            t = (n + 1) * .02
            for _ in range(10):
                v += (4 / lag ** 2 * (sent - q) - 4 / lag * v) * .002
                q += v * .002
            place = 0. if n < 30 else .1 + .05 * math.sin(6 * t) + (.3 if n < 40 else 0.)
            push = 0. if n < 30 else max(-18., min(18., stiffness * (place - q)))
            (angle, load), seen = seen, (q, push + rng.gauss(0, .02))
            out = f.step(t, hand(1, angle), hand(1, -load), [0.] * 7, t - .05)
            self.assertIsNone(f.fault)
            sent = out[1] if out else sent
            track.append(q)
        return max(track[-200:]) - min(track[-200:])

    def test_a_firm_grip_does_not_shake_the_arm(self):
        # On the robot the shoulder shook at 4 Hz by about 0.7 deg. Without calming the simulated
        # arm shakes too, though slower: this shows the remedy, it is not a model of that arm.
        self.assertGreater(self.grip(Settings(calm_factor=1.), 35., .08), .5)
        for lag in (.02, .03, .05, .08, .12):
            for stiffness in (10., 20., 35., 60.):
                with self.subTest(lag=lag, stiffness=stiffness):
                    self.assertLess(self.grip(Settings(), stiffness, lag), .3)

    def test_a_calmed_joint_recovers(self):
        arm = self.arm()
        for i in range(60):
            arm.step(hand(1, 5. if i // 6 % 2 else -5.))
        self.assertLess(arm.f.calm[1], .2)
        self.assertEqual(1., arm.f.calm[0])
        arm.rest(700)
        self.assertEqual(1., arm.f.calm[1])

    def test_a_frame_delivered_twice_changes_nothing(self):
        arm = self.arm()
        for _ in range(50):
            arm.step(hand(0, 5.))
        held = list(arm.f.target)
        self.assertEqual(held, arm.step(hand(0, 5.), stamp=arm.f.stamp))
        self.assertIsNone(arm.f.fault)

    def test_does_not_begin_while_the_arm_is_being_pushed(self):
        arm = Arm(ArmFollower(LIMITS))
        for i in range(40):
            arm.step(hand(0, i * .1))
        self.assertEqual('arm_not_at_rest', arm.f.fault)
