"""Regression coverage for IK registration and shared Q1 control arbitration."""
import json
import math
from collections import deque
from threading import Event
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

from common.control.descriptor import parse_descriptor
from imu_source import FULL_IMU
from joint_servo import JOINT_STREAM_SOURCE, JointServoCard, JointServoVendorBackend, joint_descriptor
from teleop_kinematics import DUAL_ARM_INDICES, Q1_JOINT_LIMITS, WAIST_INDICES
from teleop_robot import UpperBodyTeleopBackend
from teleop_vendor_link import TeleopLinkSession


class JointServoContract(unittest.TestCase):
    def test_single_card_circle_without_topic(self):
        link = Mock()
        q = [0.0] * 22
        for i, value in zip(DUAL_ARM_INDICES[4:], [0.005, -0.203, 0.02, 1.047]):
            q[i] = value
        card = JointServoCard("test", None, link, lambda: (q, None, 0.001), "/missing/q1.urdf")
        card._node = Mock()
        card._model.from_urdf = True
        self.assertEqual(card.dispatch("start", {})["input_topics"], [])
        preview = card.dispatch("preview_right_circle", {})
        self.assertTrue(preview["ok"])
        self.assertGreater(preview["steps"], 0)
        link.acquire.assert_not_called()
        link.send_command.assert_not_called()
        self.assertEqual(card.dispatch("draw_right_circle", {})["state"], "error")
        link.acquire.assert_not_called()
        link.acquire.return_value = link.release.return_value = {"ok": True}
        now = [0.0]

        def send(payload, guard):
            with guard() as refused:
                self.assertIsNone(refused)
            for i, v in zip(DUAL_ARM_INDICES, payload["arm_position"]):
                q[i] = v
            return {"ok": True}

        link.send_command.side_effect = send
        cancel = Event()
        cancel.wait = lambda dt: now.__setitem__(0, now[0] + dt)
        with patch("joint_servo.time.monotonic", side_effect=lambda: now[0]), \
                patch("joint_servo.Event", return_value=cancel):
            card.dispatch("draw_right_circle", {"confirm": True})
            card._worker.join(timeout=5)
        status = card.dispatch("info", {})
        self.assertTrue(status["last_run"]["closure"]["ok"])
        self.assertEqual(status["last_run"]["reason"], "circle_complete")
        self.assertFalse(status["has_authority"])
        self.assertEqual(status["ik_frames_accepted"], 0)
        link.acquire.assert_called_once_with(cancel, circle=True)
        link.release.assert_called_once()
        trace = card.dispatch("circle_trace", {})["samples"]
        self.assertGreater(len(trace), 30)
        self.assertEqual(len(trace[0]["actual_rad"]), 4)
        self.assertEqual(len(trace[0]["target_rad"]), 4)
        self.assertEqual(trace[0]["phase"], "settling")
        self.assertEqual(status["last_run"]["sent_count"], link.send_command.call_count)
        self.assertAlmostEqual(link.send_command.call_count / now[0], 100, delta=1)
        link.send_command.side_effect = None
        link.send_command.return_value = {"ok": True}
        with patch("joint_servo.time.monotonic", side_effect=lambda: now[0]), \
                patch("joint_servo.Event", return_value=cancel):
            card.dispatch("draw_right_circle", {"confirm": True})
            card._worker.join(timeout=5)
        status = card.dispatch("info", {})
        self.assertIn("未跟上目标", status["last_error"])
        self.assertFalse(status["has_authority"])
        self.assertEqual(link.release.call_count, 2)
        self.assertTrue(card.dispatch("circle_trace", {})["samples"][-1]["waiting"])

    def test_settling_bias_and_delayed_feedback_do_not_drive_waist_or_left_arm(self):
        # Right-arm start and approximate entry drift from the failed run.
        upper = [-.01659, .00538, .01026, .21071, -.00238, 1.02934,
                 .02246678, -.21925384, .01245403, 1.04734302]
        bias = np.array([.000916, .008545, .000305, .001])
        q = np.zeros(22)
        q[list(WAIST_INDICES + DUAL_ARM_INDICES)] = upper
        history = deque([q.copy() for _ in range(4)], maxlen=4)
        card = JointServoCard("test", None, Mock(), lambda: (history[0], None, .1), "/missing/q1.urdf")
        card._model.from_urdf = True
        prepared = card._prepare_circle()
        right = list(DUAL_ARM_INDICES[4:])
        drawing = []
        with patch("q1_ik.plan_circle", side_effect=AssertionError("replanned after takeover")):
            for i, (waist, arms, _, closure, point) in enumerate(card._circle_frames(Event(), prepared)):
                self.assertEqual(list(waist) + list(arms[:4]), upper[:6])
                if point["phase"] == "settling":
                    self.assertEqual(list(arms[4:]), upper[6:])
                if point["phase"] == "drawing":
                    drawing.append(point)
                # First-order lag, sensor updates at half the planner rate and 100 ms delay.
                q[right] += (np.asarray(arms[4:]) + bias - q[right]) * (1 - math.exp(-1 / 9))
                history.append(q.copy() if i % 2 else history[-1])
        self.assertGreater(drawing[0]["actual_rad"][1] - upper[7], .006)
        self.assertAlmostEqual(drawing[0]["error_m"], 0)
        self.assertTrue(closure["ok"])
        self.assertAlmostEqual(closure["sweep_deg"], 360, delta=3)
        self.assertLess(closure["error_m"], .001)

    def test_drift_in_non_target_joints_stops_before_drawing(self):
        q = [0.0] * 22
        q[-4:] = [0.005, -0.203, 0.02, 1.047]
        card = JointServoCard("test", None, Mock(), lambda: (q, None, .01), "/missing/q1.urdf")
        card._model.from_urdf = True
        prepared = card._prepare_circle()
        for index, message in ((WAIST_INDICES[0], "腰部"), (DUAL_ARM_INDICES[1], "左臂")):
            q[index] = .025
            with self.assertRaisesRegex(RuntimeError, message):
                next(card._circle_frames(Event(), prepared))
            q[index] = 0.0

    def test_vendor_rejects_stale_imu_and_stops_before_publishing_on_backward_tilt(self):
        def imu(pitch):
            return SimpleNamespace(orientation_covariance=[0], orientation=SimpleNamespace(
                x=0, y=math.sin(pitch / 2), z=0, w=math.cos(pitch / 2)))

        motion = Mock()
        samples = {FULL_IMU: (time.monotonic() - 1, imu(0))}
        with patch.dict("sys.modules", {"aimdk_msgs.msg": Mock(), "rclpy.qos": Mock()}):
            backend = JointServoVendorBackend(motion, Mock(), samples)
        with patch.object(UpperBodyTeleopBackend, "acquire", return_value={"ok": True}) as acquire:
            self.assertFalse(backend.acquire(circle=True)["ok"])
            samples[FULL_IMU] = (time.monotonic(), imu(.12))
            self.assertFalse(backend.acquire(circle=True)["ok"])
            acquire.assert_not_called()
            samples[FULL_IMU] = (time.monotonic(), imu(.008))
            self.assertTrue(backend.acquire(circle=True)["ok"])
        backend._authority = True
        samples[FULL_IMU] = (time.monotonic(), imu(-.04))
        motion.switch_mode.side_effect = lambda *a, **kwargs: kwargs["keep"]()
        with self.assertRaisesRegex(RuntimeError, "倾斜"):
            backend._switch_mode("BIPED_CUSTOM_UPPER", 1014)
        refusal = backend.command({"owner": "joint_servo"})
        self.assertIn("倾斜", refusal["error"])
        self.assertGreater(refusal["peak_tilt_deg"], 2)
        motion.publish_upper.assert_not_called()

    def test_tilt_failure_during_settling_releases_and_keeps_diagnostics(self):
        q = [0.0] * 22
        q[-4:] = [0.005, -0.203, 0.02, 1.047]
        link = Mock()
        card = JointServoCard("test", None, link, lambda: (q, None, .01), "/missing/q1.urdf")
        card._model.from_urdf = True
        link.acquire.return_value = link.release.return_value = {"ok": True}
        link.send_command.return_value = {"ok": False, "error": "倾斜超限", "entry_rp_rad": (0, 0),
                                          "body_rp_rad": (0, -.05), "tilt_change_deg": 2.86, "peak_tilt_deg": 2.86}
        card._node = Mock()
        card.dispatch("draw_right_circle", {"confirm": True})
        card._worker.join(timeout=5)
        link.release.assert_called_once()
        status = card.dispatch("info", {})
        self.assertFalse(status["has_authority"])
        self.assertEqual(status["applied"], 0)
        self.assertEqual(status["last_run"]["peak_tilt_deg"], 2.86)
        self.assertEqual(status["last_run"]["reason"], "failed")
        self.assertEqual(card.dispatch("circle_trace", {})["samples"][-1]["phase"], "settling")

    def test_descriptor_matches_ik_solver_groups(self):
        descriptor = parse_descriptor(joint_descriptor("/q1/robot_description", Q1_JOINT_LIMITS))
        self.assertEqual(descriptor.frame, "pelvis")
        self.assertEqual(descriptor.dof, 8)
        self.assertEqual([(group.name, group.resource, group.count) for group in descriptor.groups],
                         [("arm_l", "arm_l", 4), ("arm_r", "arm_r", 4)])
        self.assertEqual(descriptor.joint_names[3], "left_elbow_joint")
        self.assertEqual(descriptor.joint_names[7], "right_elbow_joint")

    def test_information_and_unconfirmed_enable_never_acquire(self):
        link = Mock()
        card = JointServoCard("test", None, link, Mock(), "/missing/q1.urdf")
        self.assertFalse(card.dispatch("info", {})["control_enabled"])
        self.assertEqual(card.dispatch("enable", {"confirm": "true"})["state"], "error")
        self.assertEqual(card.dispatch("enable", {"confirm": True})["state"], "error")
        self.assertEqual(link.mock_calls, [])

    def test_valid_stream_slews_elbow_and_holds_other_axes(self):
        link = Mock()
        card = JointServoCard("test", None, link, lambda: ([0.0] * 22, None, 0.0), "/missing/q1.urdf")
        card._enabled = True
        cancel = Event()
        sent = []

        def publish(payload, guard):
            with guard() as refused:
                self.assertIsNone(refused)
            sent.append(payload["arm_position"])
            if len(sent) == 1:
                stamp = time.time_ns() // 1_000_000
                card._receive(Mock(data=json.dumps({
                    "schema": "motus.control/1", "mode": "joint_position", "dof": 8,
                    "source": JOINT_STREAM_SOURCE, "seq": 1, "stamp_ms": stamp,
                    "obs_stamp_ms": stamp, "ttl_ms": 150,
                    "values": [0.0, 0.0, 0.0, 0.02, 0.0, 0.0, 0.0, 0.0],
                })))
            if len(sent) == 3:
                cancel.set()
            return {"ok": True}

        link.send_command.side_effect = publish
        card._stream(cancel)
        self.assertEqual(card.dispatch("info", {})["applied"], 2)
        self.assertEqual(sent[0], (0.0,) * 8)
        self.assertGreater(sent[1][3], 0.0)
        self.assertLessEqual(sent[1][3], 0.0125)
        self.assertGreaterEqual(sent[2][3], sent[1][3])
        self.assertLessEqual(sent[2][3], 0.02)
        self.assertTrue(all(v == 0.0 for v in sent[2][:3] + sent[2][4:]))

    def test_shared_vendor_rejects_other_owner_commands_and_cleanup(self):
        backend = Mock(active=False, cleanup_pending=False)
        backend.acquire.return_value = {"ok": True}
        send = Mock()
        session = TeleopLinkSession(Mock(), send, teleop=backend)
        deadline = time.monotonic() + 1
        session.handle("teleop", 1, ("acquire", {"owner": "joint_servo", "circle": True}), deadline)
        backend.acquire.assert_called_once_with(timeout_ms=500, deadline=deadline, circle=True)
        self.assertTrue(send.call_args.args[0][2]["ok"])
        backend.active = True
        session.handle("teleop", 2, ("command", {}), deadline)
        self.assertFalse(send.call_args.args[0][2]["ok"])
        session.handle("teleop", 3, ("release", {}), deadline)
        self.assertFalse(send.call_args.args[0][2]["ok"])
        backend.command.assert_not_called()
        backend.release.assert_not_called()
        session.handle("teleop", 4, ("release", {"owner": "joint_servo"}), deadline)
        backend.release.assert_called_once_with(restore_walk=True)
