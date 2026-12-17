"""Guarded place descent: controlled stop, shadow mode and reflex handling."""
import threading
import unittest
from unittest.mock import Mock

import numpy as np

from franka.fr3.pick_place.contact import PlacementDetector
from franka.fr3.pick_place.remote_execution import RemoteExecution, SafetyStop

JOINTS = [f'fr3_joint{i}' for i in range(1, 8)]


def trajectory():
    return dict(joint_names=JOINTS,
                points=[dict(positions=[0.] * 7), dict(positions=[.01] * 7)],
                segments=[(1., [0.] * 7)],
                descent_planes=[(np.zeros(3), np.array([0., 0., 1.]))],
                descent_min_gap_m=.001)


def state(fz=0., mode=1):
    return dict(q=[0.] * 7, q_d=[0.] * 7, dq=[0.] * 7, robot_mode=mode,
                O_T_EE=np.eye(4).flatten(order='F').tolist(),
                O_F_ext_hat_K=[0., 0., fz, 0., 0., 0.])


class FakeArm:
    def __init__(self):
        self.local = Mock()
        self.local.move_timed.return_value = 'cmd'
        self.stops = []
        self.stopped = False

    def stop_motion(self, **kwargs):
        self.stops.append(kwargs)
        self.stopped = True

    def motion(self, command):
        return dict(status='cancelled' if self.stopped else 'running')


class FakeExecutor:
    def __init__(self, *, shadow, mode=1):
        self.active = dict(owner='owner', action_id='action', cancel=threading.Event(), stage='')
        self.arm = FakeArm()
        self.hand = Mock()
        self.options = dict(speed_deg_s=5., place_speed_deg_s=2.)
        self.goals = {}
        self.hand_points = np.array([[0., 0., .01]])
        self.arm_commands = 0
        self.shadow = shadow
        self.mode = mode
        self.after_wait = False

    def check(self):
        pass

    def idle(self):
        return dict(q=[0.] * 7)

    def fresh(self, device):
        if self.after_wait:
            return dict(state(), q=[.01] * 7, dq=[0.] * 7)
        return state(0., self.mode)

    def wait(self, device, command, timeout, key, arm_feedback=None):
        self.active[key] = command
        if arm_feedback:
            for _ in range(4):
                arm_feedback(state(4.5, self.mode))
        self.after_wait = True
        if self.shadow:
            return
        raise RuntimeError('motion cancelled by STOP')


class GuardedPlaceTests(unittest.TestCase):
    def detector(self):
        detector = PlacementDetector(5., [0., 0., 1.], alpha=.9,
                                     contact_min_n=2., debounce=4)
        return detector

    def test_support_stop_is_reported_as_contact(self):
        fake = FakeExecutor(shadow=False)
        result = RemoteExecution.move_remote(fake, ('place_descend', trajectory()),
                                             detector=self.detector(), shadow=False)
        self.assertTrue(result['contact'])
        self.assertAlmostEqual(result['support_ratio'], .9)
        self.assertEqual(len(fake.arm.stops), 1)
        self.assertTrue(fake.active['contact_stop'])

    def test_shadow_logs_but_does_not_stop(self):
        fake = FakeExecutor(shadow=True)
        result = RemoteExecution.move_remote(fake, ('place_descend', trajectory()),
                                             detector=self.detector(), shadow=True)
        self.assertFalse(result['contact'])
        self.assertTrue(result['shadow_hit'])
        self.assertEqual(fake.arm.stops, [])
        self.assertFalse(fake.active['contact_stop'])

    def test_reflex_is_not_contact(self):
        fake = FakeExecutor(shadow=False, mode=4)
        with self.assertRaises(SafetyStop):
            RemoteExecution.move_remote(fake, ('place_descend', trajectory()),
                                        detector=self.detector(), shadow=False)
        self.assertEqual(fake.arm.stops, [])
        self.assertFalse(fake.active['contact_stop'])


if __name__ == '__main__':
    unittest.main()
