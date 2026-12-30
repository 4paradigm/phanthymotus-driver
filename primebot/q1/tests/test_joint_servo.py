"""Regression coverage for IK registration and shared Q1 control arbitration."""
import json
from threading import Event
import time
import unittest
from unittest.mock import Mock, patch

from common.control.descriptor import parse_descriptor
from joint_servo import JOINT_STREAM_SOURCE, JointServoCard, joint_descriptor
from teleop_kinematics import DUAL_ARM_INDICES, Q1_JOINT_LIMITS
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
        link.release.assert_called_once()
        trace = card.dispatch("circle_trace", {})["samples"]
        self.assertGreater(len(trace), 30)
        self.assertEqual(len(trace[0]["actual_rad"]), 4)
        self.assertEqual(len(trace[0]["target_rad"]), 4)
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
        session.handle("teleop", 1, ("acquire", {"owner": "joint_servo"}), deadline)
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
