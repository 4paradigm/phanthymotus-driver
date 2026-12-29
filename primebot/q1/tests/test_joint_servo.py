"""Regression coverage for IK registration and shared Q1 control arbitration."""
import json
from threading import Event
import time
import unittest
from unittest.mock import Mock

from common.control.descriptor import parse_descriptor
from joint_servo import JOINT_STREAM_SOURCE, JointServoCard, joint_descriptor
from teleop_kinematics import Q1_JOINT_LIMITS
from teleop_vendor_link import TeleopLinkSession


class JointServoContract(unittest.TestCase):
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
