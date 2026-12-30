import json
from threading import Event
import unittest
from unittest.mock import Mock

import numpy as np

from q1_ik import PLAN_SPEED_RAD_S, Q1IKCard, RATE_HZ, plan_circle
from teleop_kinematics import DUAL_ARM_INDICES, JOINT_NAMES, Q1ArmKinematics


class Q1IKTest(unittest.TestCase):
    def test_circle_closes_at_the_measured_start_under_the_speed_limit(self):
        model = Q1ArmKinematics(None)
        start = [0.005, -0.203, 0.02, 1.047]
        frames = plan_circle(model, start, (0.0, 0.0), Event())
        self.assertEqual(frames[0], start)
        self.assertEqual(frames[-1], start)
        self.assertGreater(len(frames), 2 * RATE_HZ)
        self.assertLessEqual(np.max(np.abs(np.diff(frames, axis=0))) * RATE_HZ,
                             PLAN_SPEED_RAD_S)

    def test_bad_posture_and_cancelled_planning_are_refused(self):
        model = Q1ArmKinematics(None)
        with self.assertRaises(ValueError):
            plan_circle(model, [0.0] * 4, (0.0, 0.0), Event())
        cancel = Event()
        cancel.set()
        with self.assertRaisesRegex(ValueError, "已取消"):
            plan_circle(model, [0.005, -0.203, 0.02, 1.047], (0.0, 0.0), cancel)

    def test_draw_cannot_start_without_an_output_subscription(self):
        card = Q1IKCard("test", None, Mock(), "/missing/q1.urdf", Mock(return_value=None))
        self.assertFalse(card.dispatch("draw_circle", {"text": "右臂画园"})["ok"])
        card._publisher = Mock()
        card._publisher.get_subscription_count.return_value = 0
        card._running = True
        self.assertFalse(card.dispatch("draw_circle", {"text": "右臂画园"})["ok"])
        card._publisher.get_subscription_count.return_value = 1
        self.assertFalse(card.dispatch("draw_circle", {"text": "右臂画园"})["ok"])
        card._publisher.publish.assert_not_called()

    def test_trace_detects_a_completed_circle_and_rejects_a_stationary_wrist(self):
        for follows in (True, False):
            with self.subTest(follows=follows):
                q = [0.0] * len(JOINT_NAMES)
                for index, angle in zip(DUAL_ARM_INDICES[4:], [0.005, -0.203, 0.02, 1.047]):
                    q[index] = angle
                session = object()
                card = Q1IKCard("test", None, lambda: (q, None, 0.001), "/missing/q1.urdf",
                                lambda topic: session)
                card._cancel.wait = Mock()
                card._message_type = lambda *, data: json.loads(data)

                def publish(message):
                    if follows:
                        for index, angle in zip(DUAL_ARM_INDICES, message["values"]):
                            q[index] = angle

                card._publisher = Mock()
                card._publisher.publish.side_effect = publish
                card._draw(session)
                result = card.dispatch("trajectory", {})
                self.assertEqual(bool(result["closure"] and result["closure"]["ok"]), follows)
                self.assertGreater(len(result["samples"]), RATE_HZ)
                self.assertLessEqual(result["samples"][0]["observation_ms"],
                                     result["samples"][0]["target_ms"])
