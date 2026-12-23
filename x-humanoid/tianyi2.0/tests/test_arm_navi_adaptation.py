"""Unit & contract tests for Tianyi 2.0 `armnavi` adaptation.

Covers:
1. Dynamic `torso_link <- camera_optical` mount in `head_body_mount.py` coexisting
   with base `navi`'s ground-projected `base_link` mount.
2. Optional fail-closed eye-in-hand extrinsics on `wrist_cameras.py`.
3. Inspire 6-DoF hand `motus.eef_profile/1`, pre-shape/alignment planning,
   staged thumb-opposition grasp/hold, wire-polarity feedback evaluation, and release.
"""

from __future__ import annotations

import importlib.util
import json
import math
import sys
import types
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

REPO_ROOT = Path(__file__).resolve().parents[3]
TIANYI_DIR = Path(__file__).resolve().parents[1]
URDF_PATH = TIANYI_DIR / "resource" / "tianyi2_model.urdf"

if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))


# ── Isolated module loader (never leaves Tianyi stubs on sys.modules/sys.path) ─


def _load_tianyi_module(name: str, filename: str, *, extra_stubs: dict | None = None):
    saved_modules = {}
    saved_path = list(sys.path)
    try:
        sys.path.insert(0, str(TIANYI_DIR))
        if extra_stubs:
            for k, v in extra_stubs.items():
                saved_modules[k] = sys.modules.get(k)
                sys.modules[k] = v
        spec = importlib.util.spec_from_file_location(name, TIANYI_DIR / filename)
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        return mod
    finally:
        sys.path[:] = saved_path
        for k, prev in saved_modules.items():
            if prev is None:
                sys.modules.pop(k, None)
            else:
                sys.modules[k] = prev


hbm_mod = _load_tianyi_module("tianyi_hbm_armnavi_test", "head_body_mount.py")
eef_grasp_mod = _load_tianyi_module("tianyi_eef_grasp_test", "eef_grasp.py")


def _make_ros_stubs():
    class _QoS:
        def __init__(self, **kw):
            self.__dict__.update(kw)

    class _Pol:
        BEST_EFFORT = "best_effort"
        RELIABLE = "reliable"
        KEEP_LAST = "keep_last"
        VOLATILE = "volatile"
        TRANSIENT_LOCAL = "transient_local"

    class _JointState:
        def __init__(self):
            self.header = SimpleNamespace(stamp=SimpleNamespace(sec=0, nanosec=0), frame_id="")
            self.name = []
            self.position = []
            self.velocity = []
            self.effort = []

    class _Pub:
        def __init__(self, topic):
            self.topic = topic
            self.messages = []

        def publish(self, msg):
            self.messages.append(msg)

    class _Node:
        def __init__(self, name, context=None):
            self.name = name
            self.context = context
            self.pubs = {}
            self.subs = {}

        def create_publisher(self, msg_type, topic, qos):
            p = _Pub(topic)
            self.pubs[topic] = p
            return p

        def create_subscription(self, msg_type, topic, cb, qos):
            self.subs[topic] = cb
            return SimpleNamespace(topic=topic)

        def create_timer(self, period, cb):
            return SimpleNamespace(period=period, cb=cb)

        def create_client(self, srv_type, topic):
            return SimpleNamespace(srv_type=srv_type, topic=topic)

        def destroy_node(self):
            pass

    rclpy = types.ModuleType("rclpy")
    rclpy_node = types.ModuleType("rclpy.node")
    rclpy_node.Node = _Node
    rclpy_qos = types.ModuleType("rclpy.qos")
    rclpy_qos.QoSProfile = _QoS
    rclpy_qos.ReliabilityPolicy = _Pol
    rclpy_qos.HistoryPolicy = _Pol
    rclpy_qos.DurabilityPolicy = _Pol
    rclpy_qos.qos_profile_sensor_data = _QoS(reliability=_Pol.BEST_EFFORT, depth=1)

    std_msgs = types.ModuleType("std_msgs")
    std_msgs_msg = types.ModuleType("std_msgs.msg")
    std_msgs_msg.String = type("String", (), {"__init__": lambda self: setattr(self, "data", "")})
    std_msgs_msg.Bool = type("Bool", (), {})
    std_msgs_msg.UInt32MultiArray = type("UInt32MultiArray", (), {})

    sensor_msgs = types.ModuleType("sensor_msgs")
    sensor_msgs_msg = types.ModuleType("sensor_msgs.msg")
    sensor_msgs_msg.JointState = _JointState
    sensor_msgs_msg.Imu = type("Imu", (), {})

    bodyctrl_msgs = types.ModuleType("bodyctrl_msgs")
    bodyctrl_msgs_msg = types.ModuleType("bodyctrl_msgs.msg")
    bodyctrl_msgs_msg.MotorStatusMsg = type("MotorStatusMsg", (), {})
    bodyctrl_msgs_msg.PowerBoardKeyStatus = type("PowerBoardKeyStatus", (), {})
    bodyctrl_msgs_msg.CmdSetMotorPosition = type("CmdSetMotorPosition", (), {"__init__": lambda self: setattr(self, "cmds", [])})
    bodyctrl_msgs_msg.SetMotorPosition = type("SetMotorPosition", (), {})
    bodyctrl_msgs_srv = types.ModuleType("bodyctrl_msgs.srv")
    bodyctrl_msgs_srv.SetClearError = type("SetClearError", (), {})
    bodyctrl_msgs_srv.SetGestureForceCalibration = type("SetGestureForceCalibration", (), {})

    return {
        "rclpy": rclpy,
        "rclpy.node": rclpy_node,
        "rclpy.qos": rclpy_qos,
        "std_msgs": std_msgs,
        "std_msgs.msg": std_msgs_msg,
        "sensor_msgs": sensor_msgs,
        "sensor_msgs.msg": sensor_msgs_msg,
        "bodyctrl_msgs": bodyctrl_msgs,
        "bodyctrl_msgs.msg": bodyctrl_msgs_msg,
        "bodyctrl_msgs.srv": bodyctrl_msgs_srv,
    }


def _motor_msg(stamp_ns: int, pairs: dict[int, float]):
    return SimpleNamespace(
        header=SimpleNamespace(
            stamp=SimpleNamespace(sec=stamp_ns // 1_000_000_000, nanosec=stamp_ns % 1_000_000_000)
        ),
        status=[SimpleNamespace(name=k, pos=v) for k, v in pairs.items()],
    )


# ── 1. Head-to-torso dynamic mount tests ─────────────────────────────────────


def test_torso_camera_fk_matches_urdf_and_calibrated_head_pitch():
    import xml.etree.ElementTree as ET

    # Verify resource/tianyi2_model.urdf head chain origins/tilt match head_body_mount.py constants
    urdf_root = ET.parse(TIANYI_DIR / "resource" / "tianyi2_model.urdf").getroot()
    joints = {j.attrib["name"]: j for j in urdf_root.findall("joint")}
    yaw_origin = joints["head_yaw_joint"].find("origin")
    pitch_origin = joints["head_pitch_joint"].find("origin")
    yaw_xyz = tuple(float(v) for v in yaw_origin.attrib["xyz"].split())
    pitch_xyz = tuple(float(v) for v in pitch_origin.attrib["xyz"].split())
    pitch_rpy = tuple(float(v) for v in pitch_origin.attrib["rpy"].split())
    assert yaw_xyz == pytest.approx(hbm_mod._TORSO_TO_HEAD_YAW_XYZ_M, abs=1e-5)
    assert pitch_xyz == pytest.approx(hbm_mod._HEAD_YAW_TO_PITCH_XYZ_M, abs=1e-5)
    assert pitch_rpy[1] == pytest.approx(hbm_mod._HEAD_PITCH_STATIC_RAD, abs=1e-4)

    mat = hbm_mod.compute_torso_from_camera(head_roll=0.0, head_pitch=0.0, head_yaw=0.0)
    M = np.asarray(mat, dtype=np.float64)
    assert M.shape == (4, 4)
    assert np.allclose(M[:3, :3].T @ M[:3, :3], np.eye(3), atol=1e-6)
    assert math.isclose(float(np.linalg.det(M[:3, :3])), 1.0, abs_tol=1e-6)

    # At head=0: matches official Tianyi 2.0 CAD head-to-camera kinematic chain relative to torso_link
    assert math.isclose(M[0, 3], 0.1045, abs_tol=1e-3)
    assert math.isclose(M[1, 3], 0.0109, abs_tol=1e-3)
    assert math.isclose(M[2, 3], 0.2507, abs_tol=1e-3)
    # Optical +Z axis pitches down by 29.35 deg in torso_link
    assert abs(math.degrees(math.asin(-M[2, 2])) - 29.35) < 0.05

    # Pitching head down by +0.2 rad increases camera downward pitch by +0.2 rad
    mat_p = hbm_mod.compute_torso_from_camera(head_roll=0.0, head_pitch=0.2, head_yaw=0.0)
    assert abs(math.degrees(math.asin(-mat_p[2][2])) - (29.35 + math.degrees(0.2))) < 0.05

    # Yawing head left by +30 deg rotates camera optical +Z toward +Y_torso
    mat_y = hbm_mod.compute_torso_from_camera(head_roll=0.0, head_pitch=0.0, head_yaw=math.radians(30.0))
    assert mat_y[1][2] > 0.35


def test_head_body_mount_publishes_torso_mount_alongside_base_link(monkeypatch):
    stubs = _make_ros_stubs()
    for k, v in stubs.items():
        monkeypatch.setitem(sys.modules, k, v)

    pub_node = stubs["rclpy.node"].Node("pub")
    src = hbm_mod.HeadBodyMountSource(
        None,
        pub_node,
        "/tianyi/camera/head/depth/body_mount",
        body_frame="base_link",
        torso_topic="/tianyi/camera/head/depth/torso_mount",
    )

    body_decl = src.declaration("ob_camera_head_color_optical_frame")
    torso_decl = src.torso_declaration("ob_camera_head_color_optical_frame")
    assert body_decl["parent_frame"] == "base_link"
    assert body_decl["origin"] == "ground_projected"
    assert torso_decl["parent_frame"] == "torso_link"
    assert torso_decl["topic"] == "/tianyi/camera/head/depth/torso_mount"
    assert "origin" not in torso_decl

    # Feed ONLY head motors (no leg/waist yet): base_link mount is unavailable,
    # while torso_link mount is ALREADY available because head mounts on torso_link!
    t = 10_000_000_000
    src._on_motors(src._head, _motor_msg(t, {1: 0.0, 2: 0.1, 3: 0.0}), stamp_ns=t)
    body_pkt = src.publish(t + 5_000_000, "ob_camera_head_color_optical_frame")
    assert body_pkt["status"] == "unavailable"

    torso_msgs = pub_node.pubs["/tianyi/camera/head/depth/torso_mount"].messages
    assert len(torso_msgs) == 1
    torso_pkt = json.loads(torso_msgs[0].data)
    assert torso_pkt["status"] == "available"
    assert torso_pkt["parent_frame"] == "torso_link"
    assert abs(math.degrees(math.asin(-torso_pkt["matrix"][2][2])) - (29.35 + math.degrees(0.1))) < 0.1

    # Cross-check against camera IMU gravity when leg + waist are also available (PR #780 guard)
    src._on_motors(src._leg, _motor_msg(t, {51: -0.6457, 52: 0.2949}), stamp_ns=t)
    src._on_motors(src._waist, _motor_msg(t, {31: 0.0, 32: 0.6457}), stamp_ns=t)
    # Agreeing IMU pitch (~35.1 deg) -> stays available
    rad_ok = math.radians(35.1)
    src._on_accel(
        SimpleNamespace(
            header=SimpleNamespace(stamp=SimpleNamespace(sec=10, nanosec=0)),
            linear_acceleration=SimpleNamespace(x=0.0, y=-9.81 * math.cos(rad_ok), z=-9.81 * math.sin(rad_ok)),
        ),
        stamp_ns=t,
    )
    assert src.compute_torso_packet(t + 5_000_000, "ob_camera_head_color_optical_frame")["status"] == "available"

    # Disagreeing IMU pitch (> 10 deg off) -> fails closed to unavailable
    src._imu_pitch_down = math.radians(5.0)
    bad_torso = src.compute_torso_packet(t + 5_000_000, "ob_camera_head_color_optical_frame")
    assert bad_torso["status"] == "unavailable"
    assert "IMU" in bad_torso["reason"]


# ── 2. Wrist camera optional fail-closed extrinsics tests ────────────────────


def test_wrist_camera_extrinsics_optional_and_fail_closed():
    wc_mod = _load_tianyi_module("tianyi_wc_armnavi_test", "wrist_cameras.py")

    # Absent extrinsics -> None (never guesses)
    assert wc_mod._validated_wrist_extrinsics(None, "left") is None
    assert wc_mod._validated_wrist_extrinsics({}, "right") is None

    # Valid calibrated eye-in-hand extrinsics
    good = wc_mod._validated_wrist_extrinsics(
        {
            "translation": [0.02, 0.0, -0.04],
            "quaternion": [0.0, 0.0, 0.0, 1.0],
            "source": "measured",
        },
        "left",
    )
    assert good["schema"] == "motus.camera_extrinsics/1"
    assert good["mount"] == "eye_in_hand"
    assert good["parent_frame"] == "left_palm_link"

    # Default source is 'manual' when omitted (never claims unmeasured numbers as 'measured')
    manual = wc_mod._validated_wrist_extrinsics(
        {"translation": [0.02, 0.0, -0.04], "quaternion": [0.0, 0.0, 0.0, 1.0]},
        "right",
    )
    assert manual["source"] == "manual"

    # Malformed non-unit quaternion -> fail closed in helper, and never crashes WristCameraPlugin.__init__
    with pytest.raises(ValueError):
        wc_mod._validated_wrist_extrinsics(
            {"translation": [0.0, 0.0, 0.0], "quaternion": [1.0, 1.0, 1.0, 1.0]},
            "right",
        )
    plugin_bad = wc_mod.WristCameraPlugin(
        {"extrinsics": {"left": {"translation": [0.0, 0.0], "quaternion": [1.0, 1.0, 1.0, 1.0]}}},
        "tianyi",
    )
    assert "left" in plugin_bad._extrinsics_errors
    assert "extrinsics_errors" in plugin_bad.dispatch("info", {})


# ── 3. Inspire eef_grasp planner & standalone TianyiEefGraspPlugin tests ────


def test_inspire_eef_profile_and_alignment_planner():
    prof = eef_grasp_mod.build_inspire_eef_profile()
    assert prof["schema"] == "motus.eef_profile/1"
    assert prof["name"] == "tianyi_inspire_rh56"
    assert prof["approach_mode"] == "lateral"
    assert prof["arms"]["arm_l"]["approach_mode"] == "lateral"
    assert prof["arms"]["arm_r"]["approach_mode"] == "lateral"
    assert prof["arms"]["arm_l"]["roll_rad"] == pytest.approx(-0.17, abs=1e-4)
    assert prof["arms"]["arm_r"]["roll_rad"] == pytest.approx(0.17, abs=1e-4)
    assert prof["arms"]["arm_l"]["tcp_offset"][3:] == pytest.approx(
        [0.0, math.sqrt(0.5), 0.0, math.sqrt(0.5)], abs=1e-5
    )
    assert prof["arms"]["arm_r"]["tcp_offset"][3:] == pytest.approx(
        [math.sqrt(0.5), 0.0, math.sqrt(0.5), 0.0], abs=1e-5
    )

    # Small object -> auto selects pinch with shorter insert & downward Y bias
    pinch_plan = eef_grasp_mod.plan_grasp_alignment(
        None,
        handoff={"arm": "arm_r", "standoff_m": 0.10, "target_extent_m": [0.025, 0.09]},
    )
    assert pinch_plan["side"] == "right"
    assert pinch_plan["grasp_type"] == "pinch"
    assert pinch_plan["preshape_angles"][5] == 90  # thumb pre-opposed
    assert pinch_plan["align_and_insert"]["insert_depth_m"] == pytest.approx(0.085, abs=1e-4)
    assert pinch_plan["align_and_insert"]["offset_tcp"][1] < 0.0

    # Cup (6.5 cm) -> power grasp; lateral palm-normal insert backs off gently for palm pad
    # while mirrored dx_tcp shifts the palm pocket forward along +X_torso to object center.
    plan_r = eef_grasp_mod.plan_grasp_alignment(
        "right", handoff={"standoff_m": 0.10, "target_extent_m": [0.065, 0.11]}
    )
    plan_l = eef_grasp_mod.plan_grasp_alignment(
        "left", handoff={"standoff_m": 0.10, "target_extent_m": [0.065, 0.11]}
    )
    assert plan_r["grasp_type"] == "power"
    assert plan_r["align_and_insert"]["insert_depth_m"] == pytest.approx(0.0975, abs=1e-4)
    assert plan_r["align_and_insert"]["offset_tcp"][0] == -plan_l["align_and_insert"]["offset_tcp"][0]
    assert plan_l["align_and_insert"]["offset_tcp"][0] == pytest.approx(0.0228, abs=1e-4)
    assert prof["arms"]["arm_l"]["tcp_offset"][:3] == pytest.approx([0.036, 0.0, -0.125], abs=1e-4)
    # Lateral palm-normal insert depth decreases cleanly as object width grows (palm seats on side wall)
    slim_plan = eef_grasp_mod.plan_grasp_alignment("left", object_width_m=0.045)
    std_plan = eef_grasp_mod.plan_grasp_alignment("left", object_width_m=0.075)
    mug_plan = eef_grasp_mod.plan_grasp_alignment("left", object_width_m=0.095)
    assert slim_plan["align_and_insert"]["insert_depth_m"] > std_plan["align_and_insert"]["insert_depth_m"]
    assert std_plan["align_and_insert"]["insert_depth_m"] > mug_plan["align_and_insert"]["insert_depth_m"]

    # Oversized object -> wide grasp + explicit warning
    wide_plan = eef_grasp_mod.plan_grasp_alignment("right", object_width_m=0.14)
    assert wide_plan["grasp_type"] == "wide"
    assert wide_plan["warnings"]


def test_eef_grasp_plugin_exposes_eef_profile_and_keeps_hand_plugin_clean(monkeypatch):
    stubs = _make_ros_stubs()
    for k, v in stubs.items():
        monkeypatch.setitem(sys.modules, k, v)
    monkeypatch.syspath_prepend(str(TIANYI_DIR))

    device_mod = _load_tianyi_module("tianyi_device_hand_test", "device.py", extra_stubs=stubs)
    ros2 = SimpleNamespace(
        ctx_tianyi=object(),
        executor_tianyi=SimpleNamespace(add_node=lambda n: None, remove_node=lambda n: None),
    )
    eef = eef_grasp_mod.TianyiEefGraspPlugin(
        {"stage_delay_s": 0.0, "feedback_wait_s": 0.0},
        "tianyi",
        ros2,
    )
    tool = eef.get_tool()
    assert tool["name"] == "eef_grasp"
    assert tool["type"] == "actuator"
    assert tool["inputSchema"]["x-resource"] == ["hand_l", "hand_r"]
    eef.start()

    # 1. info() declares motus.eef_profile/1 with default `lateral` approach mode (enabling armnavi auto selection)
    info = eef.dispatch("info", {})
    assert info["state"] == "ready"
    assert info["eef_profile"]["schema"] == "motus.eef_profile/1"
    assert info["eef_profile"]["approach_mode"] == "lateral"
    assert info["eef_profile"]["arms"]["arm_l"]["approach_mode"] == "lateral"
    assert info["eef_profile"]["arms"]["arm_r"]["approach_mode"] == "lateral"

    # 2. prepare_grasp sends pre-shape with inverted wire polarity (1.0 - angle/100)
    handoff = {"arm": "arm_r", "standoff_m": 0.12, "target_extent_m": [0.065, 0.10]}
    prep = eef.dispatch("prepare_grasp", {"handoff": handoff})
    assert prep["mode"] == "prepare_grasp"
    assert prep["grasp_type"] == "power"
    assert prep["side"] == "right"
    assert "align_and_insert" in prep
    assert len(eef._right_pub.messages) == 1
    wire_pos = eef._right_pub.messages[0].position
    assert math.isclose(wire_pos[5], 1.0 - prep["preshape_angles"][5] / 100.0, abs_tol=1e-4)

    # 3. grasp stages thumb opposition, then closes fingers; live feedback confirms held object!
    fb_msg = stubs["sensor_msgs.msg"].JointState()
    fb_msg.position = [0.48, 0.45, 0.44, 0.46, 0.50, 0.20]  # 52..56% closed, thumb opposed 80%
    fb_msg.effort = [0.3, 0.4, 0.4, 0.3, 0.3, 0.0]
    eef._on_hand_feedback("right", fb_msg)

    res_grasp = eef.dispatch("grasp", {"handoff": handoff, "wait_s": 0.0})
    assert res_grasp["mode"] == "grasp"
    assert res_grasp["held"] is True
    assert res_grasp["object_detected"] is True
    assert res_grasp["grasp_status"] == "held"

    # Empty fist feedback -> detects closed_empty!
    empty_msg = stubs["sensor_msgs.msg"].JointState()
    empty_msg.position = [0.22, 0.20, 0.20, 0.22, 0.34, 0.20]
    empty_msg.effort = [0.0] * 6
    eef._on_hand_feedback("right", empty_msg)
    res_empty = eef.dispatch("hold", {"side": "right", "grasp_type": "power", "wait_s": 0.0})
    assert res_empty["held"] is False
    assert res_empty["grasp_status"] == "closed_empty"

    # 4. release opens four fingers first, then returns thumb rotation to 0
    prev_n = len(eef._right_pub.messages)
    rel = eef.dispatch("release", {"side": "right"})
    assert rel["released"] is True
    assert len(eef._right_pub.messages) == prev_n + 2
    assert eef._right_pub.messages[-2].position[:5] == [1.0, 1.0, 1.0, 1.0, 1.0]
    assert eef._right_pub.messages[-1].position == [1.0] * 6

    # 5. Original HandPlugin stays purely for gestures/raw fingers without duplicate eef_profile
    hand = device_mod.HandPlugin({}, "tianyi", ros2)
    hand.start()
    hand_info = hand.dispatch("info", {})
    assert "eef_profile" not in hand_info
    gest = hand.dispatch("thumbs_up", {"side": "left"})
    assert gest["gesture"] == "thumbs_up"
    assert len(hand._left_pub.messages) == 1
    eef.stop()


