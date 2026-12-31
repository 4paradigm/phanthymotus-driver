import json
import math
from collections import deque
from threading import Event
import unittest
from unittest.mock import Mock

import numpy as np

from q1_ik import (COMMAND_SPEED_RAD_S, PLAN_SPEED_RAD_S, Q1IKCard, RATE_HZ,
                   plan_circle, plan_command_circle, standalone_circle_frames)
from teleop_kinematics import DUAL_ARM_INDICES, JOINT_NAMES, Q1ArmKinematics


class Q1IKTest(unittest.TestCase):
    def test_50mm_lag_on_the_circle_is_not_a_contour_violation(self):
        from q1_ik import PATH_TOLERANCE_M, _circle_error

        # Last Q1 sample at waypoint 501. The wrist was trailing along
        # the arc. After a long hold all 15 old targets were identical.
        center = [.04195727, -.21842863, .11674349]
        target = [.08695459, -.19668690, .11678372]
        actual = [.08607796, -.19466823, .11530676]
        self.assertGreater(math.dist(actual, target), PATH_TOLERANCE_M)
        self.assertLess(math.dist(actual, target), .004)
        self.assertAlmostEqual(_circle_error(actual, center, .05), .001441, delta=.000002)
        for offset in ([.053, 0, 0], [.05, 0, .003], [.048, 0, -.002]):
            self.assertGreater(_circle_error(np.add(center, offset), center, .05), PATH_TOLERANCE_M)

    def test_50mm_circle_with_asymmetric_friction_and_a_frozen_wrist(self):
        model = Q1ArmKinematics(None)
        held = np.array([-.007737, .005682, .0172, .2251, -.0035, 1.0187,
                         .050239, -.239090, -.016233, .953957])
        path = plan_command_circle(model, held[6:], held[:2], Event(), .05)
        # Approximate shoulder drag and the sustained roll offset from
        # the 50 mm trace. New measurements arrive every other tick.
        friction = np.array([.012, .012, .009, .009])
        bias = np.array([.004, .014, .002, .001])
        q = held.copy()
        history = deque([q.copy(), q.copy()], maxlen=2)
        previous = q[6:].copy()
        frames = standalone_circle_frames(model, lambda: (history[0], .067), Event(), (held, path))
        for i, (_, arms, _, closure, point) in enumerate(frames):
            command = np.array(arms[4:])
            self.assertLessEqual(max(abs(command - previous)) * 100 / (3 + (i % 3 == 2)), .25)
            self.assertLessEqual(point.get("trim_m", 0), .006)
            if point["phase"] == "drawing" and not point["waiting"]:
                self.assertLessEqual(point["path_error_m"], .0025)
                self.assertLessEqual(point["error_m"], .004)
            delta = command + bias - q[6:]
            q[6:] += (delta - np.clip(delta, -friction, friction)) * (1 - math.exp(-1 / 6))
            history.append(q.copy() if i % 2 else history[-1])
            previous = command
        self.assertTrue(closure["ok"])
        self.assertAlmostEqual(closure["sweep_deg"], 360, delta=2.5)
        self.assertLessEqual(closure["arc_end_error_m"], .002)
        self.assertLess(i, 3 * len(path.frames))

        # Stay on the geometric circle but stop progressing along it.
        q = held.copy()
        frozen = False
        with self.assertRaisesRegex(ValueError, "未跟上目标，画圆"):
            for _, arms, _, _, point in standalone_circle_frames(
                    model, lambda: (q.copy(), .01), Event(), (held, path)):
                if point.get("sweep_deg", 0) > 80:
                    frozen = True
                if not frozen:
                    q[6:] = arms[4:]
        self.assertTrue(frozen)
        self.assertLess(point["sweep_deg"], 100)

    def test_command_plans_true_diameters_with_reversible_approach(self):
        model = Q1ArmKinematics(None)
        start = [.00934, -.2104, .01856, 1.0281]
        for radius in (.020, .050, .100):
            with self.subTest(radius=radius):
                path = plan_command_circle(model, start, (0, 0), Event(), radius)
                arc = path.frames[path.approach_steps:path.last_arc_index + 1]
                np.testing.assert_array_equal(path.frames[0], start)
                np.testing.assert_array_equal(path.frames[-1], start)
                np.testing.assert_array_equal(arc[0], arc[-1])
                self.assertGreater(path.approach_steps, 0)
                self.assertLessEqual(np.max(abs(np.diff(path.frames, axis=0))) * RATE_HZ,
                                     COMMAND_SPEED_RAD_S + 1e-9)
                xyz = np.array([model.fk_arm("right", q)["position"] for q in arc])
                np.testing.assert_allclose(np.ptp(xyz, axis=0), [2 * radius, 2 * radius, 0], atol=.001)
                np.testing.assert_allclose(np.linalg.norm(xyz[:, :2] - path.center[:2], axis=1),
                                           radius, atol=.001)

    def test_100mm_tracks_delayed_samples_and_only_counts_the_loop(self):
        model = Q1ArmKinematics(None)
        held = np.array([-.01659, .00538, .01026, .21071, -.00238, 1.02934,
                         .02246678, -.21925384, .01245403, 1.04734302])
        path = plan_command_circle(model, held[6:], held[:2], Event(), .1)
        q = held.copy()
        history = deque([q.copy() for _ in range(4)], maxlen=4)
        phases = []
        previous = held[6:]
        frames = standalone_circle_frames(model, lambda: (history[0], .1), Event(), (held, path))
        for i, (waist, arms, _, closure, point) in enumerate(frames):
            if not phases or phases[-1] != point["phase"]:
                phases.append(point["phase"])
            if point["phase"] == "approaching":
                self.assertEqual(point["sweep_deg"], 0)
            np.testing.assert_array_equal(list(waist) + list(arms[:4]), held[:6])
            target = np.asarray(arms[4:])
            self.assertLessEqual(max(abs(target - previous)) * 100 / (3 + (i % 3 == 2)), .25)
            previous = target
            q[6:] += (target + [.000916, .008545, .000305, .001] - q[6:]) * (1 - math.exp(-1 / 9))
            history.append(q.copy() if i % 2 else history[-1])
        self.assertEqual(phases, ["settling", "approaching", "drawing", "returning", "closing"])
        self.assertTrue(closure["ok"])
        self.assertAlmostEqual(closure["sweep_deg"], 360, delta=2)
        self.assertLessEqual(closure["arc_end_error_m"], .002)
        self.assertLessEqual(closure["pelvis_error_m"], .002)
        self.assertLess(i, 2 * len(path.frames))

        frozen = standalone_circle_frames(model, lambda: (held, .01), Event(), (held, path))
        with self.assertRaisesRegex(ValueError, "未跟上"):
            for _, _, _, _, point in frozen:
                self.assertIn(point["phase"], ("settling", "approaching"))

    def test_sticky_shoulder_limits_correction_and_completes_large_circle(self):
        # Approximate delayed, intermittent feedback and the breakaway
        # interval observed on Q1. This used to abort during the approach.
        model = Q1ArmKinematics(None)
        held = np.array([-.008348, .005682, .0172, .2251, -.0035, 1.0187,
                         .050544, -.247025, -.016844, .953957])
        path = plan_command_circle(model, held[6:], held[:2], Event(), .100)
        q = held.copy()
        history = deque([q.copy() for _ in range(4)], maxlen=4)
        limited = 0
        previous = held[6:]
        for i, (_, arms, _, closure, point) in enumerate(standalone_circle_frames(
                model, lambda: (history[0], .1), Event(), (held, path))):
            command = np.array(arms[4:])
            self.assertLessEqual(max(abs(command - previous)) * 100 / (3 + (i % 3 == 2)), .25)
            previous = command
            limited += int(point.get("trim_limited", False))
            self.assertLessEqual(math.dist(point["command_m"], point["target_m"]), .006)
            if point["phase"] != "settling":
                nominal = path.frames[min(point["frame_index"], len(path.frames) - 1)]
                planned = model.fk_arm("right", nominal, waist=held[:2])["position"]
                self.assertLessEqual(math.dist(point["command_m"], planned), .006)
            delta = command + [.00061, .007625, 0, -.000305] - q[6:]
            q[6:] += (delta - np.clip(delta, -.01, .01)) * (1 - math.exp(-1 / 13))
            history.append(q.copy() if i % 2 else history[-1])
        self.assertGreater(limited, 0)
        self.assertTrue(closure["ok"])
        self.assertAlmostEqual(closure["sweep_deg"], 360, delta=2)
        self.assertLess(i, RATE_HZ * 195)

    def test_rejected_trim_is_not_applied_even_if_feedback_repeats(self):
        from q1_ik import _bounded_trim

        model = Q1ArmKinematics(None)
        waist = [-.008348, .005682]
        nominal = np.array([.03854, -.28226, -.03376, .94291])
        correction = np.array([-.0090, -.0090, -.0090, -.0090])
        planned = model.fk_arm("right", nominal, waist=waist)["position"]
        target = [.059118, -.193702, .064539]
        for _ in range(10):
            correction, command, limited = _bounded_trim(model, waist, nominal, correction - .0006, planned, target)
            self.assertTrue(limited)
            self.assertLessEqual(math.dist(command["position"], planned), .006)
            self.assertLessEqual(math.dist(command["position"], target), .006)
        with self.assertRaisesRegex(ValueError, "预检轨迹偏差"):
            _bounded_trim(model, waist, nominal, correction, planned, [0, 0, 0])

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
