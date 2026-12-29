"""What estop.latest says of the safety sources, as the backend works it out; the board is pretended."""
import unittest

from native_backend import CHASSIS, NEVER_REPORTS, NativeBackend

LIFT = 'rosa.hardware.grpc.JointControlService'


class PretendBoard:
    """Answers the calls the backend makes to read the safety sources; any of them can be made to answer something else."""

    def __init__(self, spoiled=None):
        self.spoiled = spoiled or {}

    def call(self, scope, service, method, payload=None):
        if (service, method) in self.spoiled:
            return self.spoiled[service, method]
        return {
            ('rosanext.system.grpc.EStopControl', 'GetStatus'): {'value': {'is_active': False}},
            (CHASSIS, 'ObserveStatus'): {'current': {'estop': False, 'fault': False}},
            (LIFT, 'GetJointIds'): {'ok': {'value': ['joint-torso-lift']}},
            (LIFT, 'ObserveStatuses'): {'current': {'statuses': [{'joint_id': 'joint-torso-lift', 'estop': False, 'fault': False}]}},
        }[service, method]


def status(spoiled=None):
    backend = NativeBackend.__new__(NativeBackend)
    backend.rpc = PretendBoard(spoiled)
    return backend._estop_status()


class WhatTheSourcesSay(unittest.TestCase):
    def test_on_this_robot_the_arms_are_the_sources_that_can_never_be_read(self):
        found = status()
        self.assertIs(found['screen_clear'], True)
        self.assertEqual(['left_arm', 'right_arm'], found['never_reports'])
        for name in found['never_reports']:
            self.assertEqual(NEVER_REPORTS, found['sources'][name]['reason'])

    def test_a_source_that_cannot_be_read_just_now_is_not_one_that_can_never_be_read(self):
        # The chassis does not answer: its state is unknown for now, and no card may take it as never there.
        found = status({(CHASSIS, 'ObserveStatus'): {}})
        self.assertIs(found['screen_clear'], False)
        self.assertIn('chassis', found['unknown_sources'])
        self.assertEqual(['left_arm', 'right_arm'], found['never_reports'])
        self.assertIsNone(found['estop'])

    def test_the_system_source_tells_of_e_stops_only(self):
        system = status()['sources']['system']
        self.assertEqual((True, False, None), tuple(system[key] for key in ('available', 'estop', 'fault')))

    def test_backend_verdict_controls_the_actual_card(self):
        from face import FacePlugin
        from unittest.mock import Mock, call
        for overrides, error in [
            ({}, None),
            ({(CHASSIS, 'ObserveStatus'): {'current': {'estop': False}}}, 'face_safety_status_unknown'),
            ({(LIFT, 'ObserveStatuses'): {'current': {'statuses': [{'joint_id': 'joint-torso-lift', 'estop': False}]}}},
             'face_safety_status_unknown'),
            ({(CHASSIS, 'ObserveStatus'): {'current': {'estop': False, 'fault': True}}}, 'face_safety_expression_active'),
            ({('rosanext.system.grpc.EStopControl', 'GetStatus'): {'value': {'is_active': True}}},
             'face_safety_expression_active')]:
            with self.subTest(overrides=overrides):
                worker = Mock()
                worker.call.side_effect = [status(overrides), {}]
                result = FacePlugin({}, worker).dispatch('show', {'expression': 'default'})
                self.assertEqual(error, result.get('error'))
                expected = [call('estop.latest')]
                if not error:
                    expected.append(call('face.express', expression='default'))
                self.assertEqual(expected, worker.call.call_args_list)


if __name__ == '__main__':
    unittest.main()
