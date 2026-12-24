"""Offline unit tests for Kuavo 5-W 18-DoF ``whole_body_servo``."""

from __future__ import annotations

import math
from pathlib import Path
import sys
import time

DRIVER_ROOT = Path(__file__).resolve().parents[3]
KUAVO_DIR = Path(__file__).resolve().parents[1]
for p in (str(DRIVER_ROOT), str(KUAVO_DIR)):
    if p not in sys.path:
        sys.path.insert(0, p)

from common.control import parse_descriptor
from whole_body_servo import (
    ARM_DOF,
    DOF,
    HEAD_DOF,
    TORSO_DOF,
    WHOLE_BODY_JOINT_NAMES,
    WholeBodyServo,
    build_descriptor,
)


class _FakeRos1:
    def __init__(self):
        self.published = []

    def publish(self, topic, msg_type, payload):
        self.published.append((topic, msg_type, payload))


class _FakeSensors:
    def __init__(self, verified=True):
        self.verified = verified
        self._q = [0.0] * DOF

    def joint_bounds(self, group):
        if not self.verified:
            raise RuntimeError("bounds not verified")
        if group == "leg":
            return [(-0.5, 0.8), (-0.5, 0.8), (-0.5, 0.8), (-1.0, 1.0)]
        if group == "arm":
            return [(-2.0, 2.0)] * ARM_DOF
        raise KeyError(group)

    def measured_joints(self):
        return list(self._q)

    def urdf_xml(self):
        return "<robot name='kuavo5w'><link name='base_link'/></robot>"


class _FakeBundle:
    def __init__(self, verified=True):
        self.namespace = "kuavo_test"
        self.ros1 = _FakeRos1()
        self.sensors = _FakeSensors(verified=verified)


def test_descriptor_parses_strictly_with_groups_and_base_axes():
    leg_b = [(-0.5, 0.8)] * TORSO_DOF
    arm_b = [(-2.0, 2.0)] * ARM_DOF
    raw = build_descriptor(leg_b, arm_b, urdf_topic="/kuavo_test/robot_description")
    desc = parse_descriptor(raw)
    assert desc.dof == 20
    assert desc.mode == "joint_position"
    assert len(desc.groups) == 4
    assert [g.name for g in desc.groups] == ["torso", "left_arm", "right_arm", "head"]
    assert raw["urdf_topic"] == "/kuavo_test/robot_description"
    assert raw["base_axes"] == {"forward": "+x", "left": "+y", "up": "+z"}


def test_info_omits_fabricated_limits_when_unverified():
    bundle = _FakeBundle(verified=False)
    servo = WholeBodyServo(bundle, node=None)
    info = servo.dispatch("info")
    assert info["limits_verified"] is False
    assert "control_interface" not in info
    # start also fails closed
    res = servo.dispatch("start", {"input_topic": "/actucore/spatial_action_sequence/cmd"})
    assert res["state"] == "error"


def test_start_rejects_flying_wires():
    bundle = _FakeBundle(verified=True)
    servo = WholeBodyServo(bundle, node=None)
    assert servo.dispatch("start", {})["state"] == "error"
    assert servo.dispatch("start", {"input_topic": "relative/topic"})["state"] == "error"


def test_atomic_dispatch_splits_leg_and_arm_in_degrees():
    bundle = _FakeBundle(verified=True)
    servo = WholeBodyServo(bundle, node=None)
    try:
        st = servo.dispatch("start", {"input_topic": "/actucore/spatial_action_sequence/cmd"})
        assert st["state"] == "running"
        now_ms = int(time.time() * 1000)
        vals = [0.005] * TORSO_DOF + [0.01] * ARM_DOF + [0.004] * HEAD_DOF
        outcome = servo.submit_command({
            "schema": "motus.control/1",
            "seq": 1,
            "stamp_ms": now_ms,
            "obs_stamp_ms": now_ms,
            "ttl_ms": 200,
            "source": "mcp__actucore__spatial_action_sequence",
            "priority": 50,
            "mode": "joint_position",
            "dof": DOF,
            "values": vals,
        })
        assert outcome is not None and outcome.verdict.name == "APPLIED"
        assert len(bundle.ros1.published) == 3
        t0, _, p0 = bundle.ros1.published[0]
        t1, _, p1 = bundle.ros1.published[1]
        t2, _, p2 = bundle.ros1.published[2]
        assert t0 == "/lb_leg_traj" and len(p0["position"]) == TORSO_DOF
        assert t1 == "/kuavo_arm_traj" and len(p1["position"]) == ARM_DOF
        assert t2 == "/robot_head_motion_data" and len(p2["joint_data"]) == HEAD_DOF
        assert abs(p0["position"][0] - math.degrees(0.005)) < 1e-4
        assert abs(p1["position"][0] - math.degrees(0.01)) < 1e-4
        assert abs(p2["joint_data"][0] - math.degrees(0.004)) < 1e-4
    finally:
        servo.close()


def test_preempt_pauses_and_holds_measured_pose():
    bundle = _FakeBundle(verified=True)
    servo = WholeBodyServo(bundle, node=None)
    try:
        servo.dispatch("start", {"input_topic": "/actucore/spatial_action_sequence/cmd"})
        servo.preempt()
        assert servo.dispatch("info")["paused"] is True
        # Hold published all three topics at measured pose
        assert len(bundle.ros1.published) == 3
    finally:
        servo.close()
