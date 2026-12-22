"""Unit & cross-repo closed-loop integration tests for Tianyi 2.0 `armnavi` adaptation.

Covers:
1. Dynamic `torso_link <- camera_optical` mount in `head_body_mount.py` coexisting
   with base `navi`'s ground-projected `base_link` mount.
2. Optional fail-closed eye-in-hand extrinsics on `wrist_cameras.py`.
3. Inspire 6-DoF hand `motus.eef_profile/1`, pre-shape/alignment planning,
   staged thumb-opposition grasp/hold, wire-polarity feedback evaluation, and release.
4. Cross-repo closed-loop integration (when sibling `phanthymotus` checkout is present):
   Tianyi URDF + `arm_servo` + standalone `eef_grasp` (`TianyiEefGraspPlugin`) +
   `HeadBodyMountSource` (`torso_link`) running closed-loop through ActuCore
   `IKPlugin` + `ArmNaviPlugin` for BOTH `arm_r` and `arm_l`
   (`approach` -> `prepare_grasp` -> `align_and_insert` -> `grasp` -> `retreat`).
"""

from __future__ import annotations

import importlib.util
import json
import math
import sys
import time
import types
import zlib
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

REPO_ROOT = Path(__file__).resolve().parents[3]
TIANYI_DIR = Path(__file__).resolve().parents[1]
URDF_PATH = TIANYI_DIR / "resource" / "tianyi2_model.urdf"
PHANTHYMOTUS_ROOT = REPO_ROOT.parent / "phanthymotus"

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
    mat = hbm_mod.compute_torso_from_camera(head_roll=0.0, head_pitch=0.0, head_yaw=0.0)
    M = np.asarray(mat, dtype=np.float64)
    assert M.shape == (4, 4)
    assert np.allclose(M[:3, :3].T @ M[:3, :3], np.eye(3), atol=1e-6)
    assert math.isclose(float(np.linalg.det(M[:3, :3])), 1.0, abs_tol=1e-6)

    # At head=0: x=0.070, y=0.007, z=0.15 (head_yaw_joint) + 0.12 (head_to_tip) = 0.270 m
    assert math.isclose(M[0, 3], 0.070, abs_tol=1e-6)
    assert math.isclose(M[1, 3], 0.007, abs_tol=1e-6)
    assert math.isclose(M[2, 3], 0.270, abs_tol=1e-6)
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
    assert prof["approach_mode"] == "side"
    assert prof["arms"]["arm_l"]["tcp_offset"][3:] == [0.0, 1.0, 0.0, 0.0]
    assert prof["arms"]["arm_r"]["tcp_offset"][3:] == [1.0, 0.0, 0.0, 0.0]

    # Small object -> auto selects pinch with shorter insert & downward Y bias
    pinch_plan = eef_grasp_mod.plan_grasp_alignment(
        None,
        handoff={"arm": "arm_r", "standoff_m": 0.12, "target_extent_m": [0.025, 0.05]},
    )
    assert pinch_plan["side"] == "right"
    assert pinch_plan["grasp_type"] == "pinch"
    assert pinch_plan["preshape_angles"][5] == 90  # thumb pre-opposed
    assert pinch_plan["align_and_insert"]["insert_depth_m"] == pytest.approx(0.095, abs=1e-4)
    assert pinch_plan["align_and_insert"]["offset_tcp"][1] < 0.0

    # Cup (6.5 cm) -> power grasp; mirrored lateral offset between left and right hand
    plan_r = eef_grasp_mod.plan_grasp_alignment(
        "right", handoff={"standoff_m": 0.12, "target_extent_m": [0.065, 0.11]}
    )
    plan_l = eef_grasp_mod.plan_grasp_alignment(
        "left", handoff={"standoff_m": 0.12, "target_extent_m": [0.065, 0.11]}
    )
    assert plan_r["grasp_type"] == "power"
    assert plan_r["align_and_insert"]["offset_tcp"][0] == -plan_l["align_and_insert"]["offset_tcp"][0]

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

    # 1. info() declares motus.eef_profile/1
    info = eef.dispatch("info", {})
    assert info["state"] == "ready"
    assert info["eef_profile"]["schema"] == "motus.eef_profile/1"
    assert "arm_l" in info["eef_profile"]["arms"]
    assert "arm_r" in info["eef_profile"]["arms"]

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


# ── 4. Cross-repo closed-loop integration (Tianyi + ActuCore ik + armnavi) ───


@pytest.mark.skipif(
    not (PHANTHYMOTUS_ROOT / "actucore" / "plugins" / "armnavi" / "plugin.py").is_file(),
    reason="Sibling phanthymotus checkout not present",
)
@pytest.mark.parametrize("arm_name,side,target_torso", [
    ("arm_r", "right", [0.42, -0.18, -0.15]),
    ("arm_l", "left", [0.42, +0.18, -0.15]),
])
def test_closed_loop_tianyi_urdf_armnavi_ik_arm_servo_and_eef_grasp(
    monkeypatch, arm_name, side, target_torso
):
    """Full end-to-end closed loop with real Tianyi URDF, real arm_servo ControlSink,
    real HeadBodyMountSource (torso_link), standalone TianyiEefGraspPlugin (`eef_grasp`),
    and real ActuCore IKPlugin + ArmNaviPlugin.
    """
    stubs = _make_ros_stubs()
    for k, v in stubs.items():
        monkeypatch.setitem(sys.modules, k, v)
    monkeypatch.syspath_prepend(str(TIANYI_DIR))
    monkeypatch.syspath_prepend(str(PHANTHYMOTUS_ROOT / "actucore"))

    arm_servo_mod = _load_tianyi_module("tianyi_e2e_arm_servo", "arm_servo.py", extra_stubs=stubs)

    from plugins.armnavi import ArmNaviPlugin  # noqa: E402
    from plugins.armnavi.geometry import invert_transform, quat_to_matrix  # noqa: E402
    from plugins.ik import IKPlugin  # noqa: E402

    urdf_xml = URDF_PATH.read_text(encoding="utf-8")

    # 1. Instantiate Tianyi standalone `eef_grasp` card -> authoritative motus.eef_profile/1
    ros2 = SimpleNamespace(
        ctx_core=object(),
        ctx_tianyi=object(),
        executor_core=SimpleNamespace(add_node=lambda n: None, remove_node=lambda n: None),
        executor_tianyi=SimpleNamespace(add_node=lambda n: None, remove_node=lambda n: None),
    )
    eef_grasp = eef_grasp_mod.TianyiEefGraspPlugin({"stage_delay_s": 0.0, "feedback_wait_s": 0.0}, "tianyi", ros2)
    eef_grasp.start()
    eef_profile = eef_grasp.dispatch("info", {})["eef_profile"]

    # 2. Instantiate Tianyi arm_servo -> descriptor + real ControlSink
    arm_servo = arm_servo_mod.TianyiArmServoPlugin({"arm_speed": 1.2, "expected_hz": 30.0, "dry_run": False}, "tianyi", ros2)
    servo_desc = arm_servo.dispatch("info", {})["control_interface"]
    arm_servo.dispatch("start", {"input_topic": "/actucore/ik/cmd"})
    arm_pub = arm_servo._arm_pub
    # Feed fresh healthy domain-0 safety telemetry (fail-closed safety gate requires live status)
    arm_servo._on_arm_status(SimpleNamespace(status=[
        SimpleNamespace(name=mid, pos=0.0, error=0)
        for mid in list(range(11, 18)) + list(range(21, 28))
    ]))
    arm_servo._on_power_status(SimpleNamespace(
        is_estop=SimpleNamespace(data=False),
        is_remote_estop=SimpleNamespace(data=False),
        is_power_on=SimpleNamespace(data=True),
    ))
    # Deterministic simulated monotonic clock for fast closed-loop stepping (67 ms per 15 Hz tick)
    sim_mono_ms = [100_000]
    arm_servo._sink._clock = lambda: sim_mono_ms[0]

    # 3. Start ActuCore IKPlugin wired to Tianyi's real URDF + arm_servo descriptor + HandPlugin eef_profile
    ik = IKPlugin({"rate_hz": 30.0, "max_pos_step_m": 0.025, "max_rot_step_rad": 0.12}, executor=None)
    ik_start = ik.dispatch("ik", {
        "action": "start",
        "control_interface": servo_desc,
        "urdf_xml": urdf_xml,
        "eef_profile": eef_profile,
        "input_topics": ["/tianyi/state/joints", "/actucore/armnavi/cmd"],
    })
    assert ik_start["state"] == "running"
    assert ik_start["base_link"] == "torso_link"
    assert set(ik_start["arms"]) == {"arm_l", "arm_r"}
    ik_desc = ik.dispatch("ik", {"action": "info"})["control_interface"]
    assert ik_desc["frame"] == "torso_link"

    # 4. Build Tianyi camera_depth declaration containing BOTH base_link body_mount AND torso_link mount
    hbm_src = hbm_mod.HeadBodyMountSource(
        None, None, "/tianyi/camera/head/depth/body_mount",
        body_frame="base_link",
        torso_topic="/tianyi/camera/head/depth/torso_mount",
    )
    t_ns = int(time.time() * 1_000_000_000)
    hbm_src._on_motors(hbm_src._head, _motor_msg(t_ns, {1: 0.0, 2: 0.15, 3: 0.0}), stamp_ns=t_ns)
    torso_pkt = hbm_src.compute_torso_packet(t_ns, "ob_camera_head_color_optical_frame")
    assert torso_pkt["status"] == "available"
    T_torso_cam = np.asarray(torso_pkt["matrix"], dtype=np.float64)

    fx = fy = 520.0
    cx, cy = 320.0, 240.0
    depth_decl = {
        "schema": "motus.camera/1",
        "topic": "/tianyi/camera/head/depth/visual_depth",
        "id": "x-humanoid/tianyi2.0/head/color",
        "format": "image/depth-zlib",
        "width": 640,
        "height": 480,
        "distortion_model": "pinhole",
        "K": [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0],
        "source": "derived-from-K",
        "vendor": {
            "body_mount": hbm_src.declaration("ob_camera_head_color_optical_frame"),
            "mounts": [
                hbm_src.declaration("ob_camera_head_color_optical_frame"),
                hbm_src.torso_declaration("ob_camera_head_color_optical_frame"),
            ],
        },
    }
    vop_decl = {
        "schema": "motus.camera/1",
        "topic": "/perception/vop/objects",
        "id": "x-humanoid/tianyi2.0/head/color",
        "width": 640,
        "height": 480,
        "source": "inherited",
    }

    # 5. Start ActuCore ArmNaviPlugin wired to IK + Tianyi camera_depth + HandPlugin eef_profile
    armnavi = ArmNaviPlugin({"rate_hz": 15.0, "max_linear_speed_m_s": 0.25, "max_angular_speed_rad_s": 1.2}, executor=None)
    armnavi._acp_notify_async = lambda *a, **k: None
    nav_start = armnavi.dispatch("armnavi", {
        "action": "start",
        "control_interface": ik_desc,
        "eef_profile": eef_profile,
        "input_topics": [
            "/perception/vop/objects",
            "/tianyi/camera/head/depth/visual_depth",
            "/actucore/ik/eef_pose",
        ],
        "camera_info": {
            "/perception/vop/objects": vop_decl,
            "/tianyi/camera/head/depth/visual_depth": depth_decl,
        },
    })
    assert nav_start["state"] == "running"
    assert nav_start["frame"] == "torso_link"
    assert armnavi._dynamic_mount_topic == "/tianyi/camera/head/depth/torso_mount"
    # Feed dynamic torso mount sample
    armnavi._on_mount_msg(SimpleNamespace(data=json.dumps(torso_pkt)))

    # Project synthetic target cup into camera image + metric depth map
    p_target = np.array(target_torso, dtype=np.float64)
    T_cam_torso = invert_transform(T_torso_cam)
    p_cam = T_cam_torso[:3, :3] @ p_target + T_cam_torso[:3, 3]
    assert p_cam[2] > 0.25, f"target not in front of head camera: p_cam={p_cam}"
    u_px = fx * (p_cam[0] / p_cam[2]) + cx
    v_px = fy * (p_cam[1] / p_cam[2]) + cy
    assert 40 < u_px < 600 and 40 < v_px < 440

    depth_mm = np.full((480, 640), int(round(p_cam[2] * 1000.0)), dtype="<u2")
    depth_msg = SimpleNamespace(
        format="16UC1; compressedDepth zlib",
        data=zlib.compress(depth_mm.tobytes(), 1),
    )
    box_w_norm = (0.065 * fx / p_cam[2]) / 640.0
    box_h_norm = (0.10 * fy / p_cam[2]) / 480.0
    vop_payload = {
        "objects": [{
            "name": "cup",
            "color": "white",
            "confidence": 0.92,
            "bbox": [
                (u_px / 640.0) - box_w_norm / 2,
                (v_px / 480.0) - box_h_norm / 2,
                (u_px / 640.0) + box_w_norm / 2,
                (v_px / 480.0) + box_h_norm / 2,
            ],
        }]
    }

    # Simulated Tianyi arm joint state (ready bent-elbow start posture)
    sim_q = [0.0, 0.25, 0.0, -0.95, 0.0, 0.0, 0.0, 0.0, -0.25, 0.0, -0.95, 0.0, 0.0, 0.0]

    def _push_observations():
        now_ms = int(time.time() * 1000)
        # Keep domain-0 safety telemetry fresh on every loop tick (mirrors 100 Hz hardware)
        arm_servo._on_arm_status(SimpleNamespace(status=[
            SimpleNamespace(name=mid, pos=qv, error=0)
            for mid, qv in zip(list(range(11, 18)) + list(range(21, 28)), sim_q)
        ]))
        arm_servo._on_power_status(SimpleNamespace(
            is_estop=SimpleNamespace(data=False),
            is_remote_estop=SimpleNamespace(data=False),
            is_power_on=SimpleNamespace(data=True),
        ))
        # Feed Tianyi StatePlugin sensor/skeleton format (exact URDF joint names + timestamp_ms)
        skel_payload = {
            "joints": [
                {"name": jname, "q": qval}
                for jname, qval in zip(arm_servo_mod.ARM_JOINT_NAMES, sim_q)
            ],
            "timestamp_ms": now_ms,
        }
        ik._on_json_input(SimpleNamespace(data=json.dumps(skel_payload)))

        # Publish IK's live multi-arm FK payload to armnavi
        arms_fk = {}
        for aname, solver in ik._solvers.items():
            sl = ik._arm_slices[aname]
            off, cnt = sl["offset"], sl["count"]
            arms_fk[aname] = {
                "frame": solver.base_link,
                "tip_link": solver.tip_link,
                "pose": list(solver.forward(sim_q[off:off + cnt])),
                "stamp_ms": now_ms,
            }
        fk_msg = {
            "arm": ik._default_arm,
            "frame": "torso_link",
            "pose": arms_fk[ik._default_arm]["pose"],
            "arms": arms_fk,
            "stamp_ms": now_ms,
        }
        armnavi._on_json_msg(SimpleNamespace(data=json.dumps(fk_msg)))
        armnavi._on_depth_msg(depth_msg)
        armnavi._on_json_msg(SimpleNamespace(data=json.dumps(vop_payload)))

    def _run_closed_loop(max_steps: int = 180):
        dt = 1.0 / 15.0
        for _ in range(max_steps):
            _push_observations()
            sim_mono_ms[0] += int(round(dt * 1000))
            eef_cmd, dec = armnavi.next_command(dt=dt)
            if eef_cmd is not None:
                ik._on_json_input(SimpleNamespace(data=json.dumps(eef_cmd)))
                joint_cmd = ik.next_command()
                assert joint_cmd is not None, f"IK rejected: {ik._last_reject_reason}"
                prev_len = len(arm_pub.messages)
                arm_servo._on_message(SimpleNamespace(data=json.dumps(joint_cmd)))
                assert len(arm_pub.messages) == prev_len + 1, f"arm_servo rejected: {arm_servo._last_outcome}"
                # Simulated Tianyi arm tracks commanded joint positions
                sim_q[:] = [c.pos for c in arm_pub.messages[-1].cmds]
            if dec.status == "arrived":
                return True
        return False

    # 6. Phase A: armnavi.approach -> drives Tianyi arm to standoff pose
    app = armnavi.dispatch("armnavi", {"action": "approach", "target": "cup", "arm": arm_name})
    assert app["state"] == "running"
    assert _run_closed_loop(180), f"approach did not converge: status={armnavi._state.status} reason={armnavi._state.reason}"
    handoff = armnavi._state.last_handoff.to_dict()
    assert handoff["arm"] == arm_name
    assert handoff["frame"] == "torso_link"

    # Verify physical Inspire hand orientation at standoff: thumb UP (+Z_torso), palm inward!
    R_palm = quat_to_matrix(handoff["flange_pose_base"][3:7])
    thumb_vec = R_palm[:, 1] if arm_name == "arm_l" else -R_palm[:, 1]
    assert thumb_vec[2] > 0.95, f"thumb not upright for {arm_name}: {thumb_vec}"
    palm_inner = R_palm[:, 0]
    if arm_name == "arm_l":
        assert palm_inner[1] < -0.7, f"left palm not facing inward: {palm_inner}"
    else:
        assert palm_inner[1] > 0.7, f"right palm not facing inward: {palm_inner}"

    # 7. Phase B: eef_grasp.prepare_grasp -> Inspire pre-shape + align_and_insert plan
    prep = eef_grasp.dispatch("prepare_grasp", {"handoff": handoff})
    assert prep["grasp_type"] == "power"
    align_args = prep["align_and_insert"]

    # 8. Phase C: armnavi.align_and_insert -> smoothly advances into Inspire grasp pocket
    ins = armnavi.dispatch("armnavi", {"action": "align_and_insert", **align_args, "refine_visual": False})
    assert ins["state"] == "running"
    assert _run_closed_loop(120), f"align_and_insert failed: status={armnavi._state.status} reason={armnavi._state.reason}"

    # 9. Phase D: eef_grasp.grasp -> closes Inspire hand & confirms held cup
    fb = stubs["sensor_msgs.msg"].JointState()
    fb.position = [0.46, 0.45, 0.44, 0.47, 0.49, 0.20]
    fb.effort = [0.35] * 5 + [0.0]
    eef_grasp._on_hand_feedback(side, fb)
    grasp_res = eef_grasp.dispatch("grasp", {"handoff": handoff, "wait_s": 0.0})
    assert grasp_res["held"] is True

    # 10. Phase E: armnavi.retreat -> safely lifts grasped cup upward
    z_before = armnavi._state.last_handoff.flange_pose_base[2]
    ret = armnavi.dispatch("armnavi", {"action": "retreat", "arm": arm_name, "direction": "up", "distance_m": 0.10})
    assert ret["state"] == "running"
    assert _run_closed_loop(120), f"retreat failed: status={armnavi._state.status} reason={armnavi._state.reason}"
    sl = ik._arm_slices[arm_name]
    z_after = ik._solvers[arm_name].forward(sim_q[sl["offset"]:sl["offset"] + sl["count"]])[2]
    assert z_after > z_before + 0.07

    eef_grasp.stop()
    arm_servo.stop()


@pytest.mark.skipif(
    not (PHANTHYMOTUS_ROOT / "actucore" / "plugins" / "armnavi" / "plugin.py").is_file(),
    reason="Sibling phanthymotus checkout not present",
)
@pytest.mark.parametrize("expected_arm,expected_side,target_torso", [
    ("arm_r", "right", [0.42, -0.18, -0.05]),
    ("arm_l", "left", [0.42, +0.18, -0.05]),
])
def test_live_resting_posture_auto_arm_pixel_bbox_and_jitter_headroom(
    monkeypatch, expected_arm, expected_side, target_torso
):
    """Hardware-fidelity regression test starting from Tianyi 2.0's actual straight-down
    resting joint posture (`reach_ratio = 0.999`), with:
    - pixel-only VOP `bbox` (no `bbox_norm`)
    - canvas defaults `arm='auto'` and `approach_mode='auto'`
    - 30/36 ms OS timer jitter against `arm_servo`'s 0.5 rad/s `ControlSink`
    - `eef_grasp` `side='auto'` auto-deriving the hand from `handoff.arm`
    """
    stubs = _make_ros_stubs()
    for k, v in stubs.items():
        monkeypatch.setitem(sys.modules, k, v)
    monkeypatch.syspath_prepend(str(TIANYI_DIR))
    monkeypatch.syspath_prepend(str(PHANTHYMOTUS_ROOT / "actucore"))

    arm_servo_mod = _load_tianyi_module("tianyi_live_rest_arm_servo", "arm_servo.py", extra_stubs=stubs)
    from plugins.armnavi import ArmNaviPlugin  # noqa: E402
    from plugins.armnavi.geometry import invert_transform, quat_to_matrix  # noqa: E402
    from plugins.ik import IKPlugin  # noqa: E402

    # Measured live Tianyi 2.0 resting joint state (arm_r reach_ratio=0.999)
    sim_q = [0.2422, 0.0, 0.0, -0.2553, 0.0, 0.3277, -0.0035, 0.0, 0.0821, 0.0, -0.0771, 0.0, 0.1154, 0.0058]
    urdf_xml = URDF_PATH.read_text(encoding="utf-8")

    sim_ms = [1_700_000_000_000]
    monkeypatch.setattr(time, "time", lambda: sim_ms[0] / 1000.0)

    ros2 = SimpleNamespace(
        ctx_core=object(),
        ctx_tianyi=object(),
        executor_core=SimpleNamespace(add_node=lambda n: None, remove_node=lambda n: None),
        executor_tianyi=SimpleNamespace(add_node=lambda n: None, remove_node=lambda n: None),
    )
    eef_grasp = eef_grasp_mod.TianyiEefGraspPlugin({"stage_delay_s": 0.0, "feedback_wait_s": 0.0}, "tianyi", ros2)
    eef_grasp.start()
    eef_profile = eef_grasp.dispatch("info", {})["eef_profile"]
    assert eef_profile["envelope_radius_m"] == pytest.approx(0.045)

    arm_servo = arm_servo_mod.TianyiArmServoPlugin({"arm_speed": 0.5, "expected_hz": 30.0, "dry_run": False}, "tianyi", ros2)
    servo_desc = arm_servo.dispatch("info", {})["control_interface"]
    arm_servo.dispatch("start", {"input_topic": "/actucore/ik/cmd"})
    arm_pub = arm_servo._arm_pub
    # Feed fresh healthy domain-0 safety telemetry (fail-closed safety gate requires live status)
    arm_servo._on_arm_status(SimpleNamespace(status=[
        SimpleNamespace(name=mid, pos=0.0, error=0)
        for mid in list(range(11, 18)) + list(range(21, 28))
    ]))
    arm_servo._on_power_status(SimpleNamespace(
        is_estop=SimpleNamespace(data=False),
        is_remote_estop=SimpleNamespace(data=False),
        is_power_on=SimpleNamespace(data=True),
    ))
    arm_servo._sink._clock = lambda: sim_ms[0]

    ik = IKPlugin({"rate_hz": 30.0}, executor=None)
    assert ik.dispatch("ik", {
        "action": "start",
        "control_interface": servo_desc,
        "urdf_xml": urdf_xml,
        "eef_profile": eef_profile,
        "input_topics": ["/nvidia_desktop/joints", "/actucore/armnavi/cmd"],
    })["state"] == "running"
    ik_desc = ik.dispatch("ik", {"action": "info"})["control_interface"]

    hbm_src = hbm_mod.HeadBodyMountSource(
        None, None, "/tianyi/camera/head/depth/body_mount",
        body_frame="base_link", torso_topic="/tianyi/camera/head/depth/torso_mount",
    )
    t_ns = sim_ms[0] * 1_000_000
    hbm_src._on_motors(hbm_src._head, _motor_msg(t_ns, {1: 0.0, 2: 0.2, 3: 0.0}), stamp_ns=t_ns)
    torso_pkt = hbm_src.compute_torso_packet(t_ns, "ob_camera_head_color_optical_frame")
    T_torso_cam = np.asarray(torso_pkt["matrix"], dtype=np.float64)
    fx = fy = 605.0
    cx, cy = 320.0, 240.0

    armnavi = ArmNaviPlugin({"rate_hz": 15.0}, executor=None)
    armnavi._acp_notify_async = lambda *a, **k: None
    assert armnavi.dispatch("armnavi", {
        "action": "start",
        "control_interface": ik_desc,
        "eef_profile": eef_profile,
        "input_topics": ["/perception/vop/objects", "/tianyi/camera/head/depth/visual_depth", "/actucore/ik/eef_pose"],
        "camera_info": {
            "/perception/vop/objects": {"schema": "motus.camera/1", "topic": "/perception/vop/objects", "id": "tianyi/head", "width": 640, "height": 480, "source": "inherited"},
            "/tianyi/camera/head/depth/visual_depth": {
                "schema": "motus.camera/1", "topic": "/tianyi/camera/head/depth/visual_depth", "id": "tianyi/head",
                "format": "image/depth-zlib", "width": 640, "height": 480, "distortion_model": "pinhole",
                "K": [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0], "source": "derived-from-K",
                "vendor": {"body_mount": hbm_src.declaration("ob_camera_head_color_optical_frame"), "mounts": [hbm_src.declaration("ob_camera_head_color_optical_frame"), hbm_src.torso_declaration("ob_camera_head_color_optical_frame")]},
            },
        },
    })["state"] == "running"
    armnavi._on_mount_msg(SimpleNamespace(data=json.dumps(torso_pkt)))

    p_target = np.array(target_torso, dtype=np.float64)
    T_cam_torso = invert_transform(T_torso_cam)
    p_cam = T_cam_torso[:3, :3] @ p_target + T_cam_torso[:3, 3]
    u_px = fx * (p_cam[0] / p_cam[2]) + cx
    v_px = fy * (p_cam[1] / p_cam[2]) + cy
    depth_mm = np.full((480, 640), int(round(p_cam[2] * 1000.0)), dtype="<u2")
    depth_msg = SimpleNamespace(format="16UC1; compressedDepth zlib", data=zlib.compress(depth_mm.tobytes(), 1))
    vop_payload = {"objects": [{"name": "cup", "confidence": 0.92, "bbox": [u_px - 22.0, v_px - 32.0, u_px + 22.0, v_px + 32.0]}]}

    def _push_fk():
        now_ms = sim_ms[0]
        arm_servo._on_arm_status(SimpleNamespace(status=[
            SimpleNamespace(name=mid, pos=qv, error=0)
            for mid, qv in zip(list(range(11, 18)) + list(range(21, 28)), sim_q)
        ]))
        arm_servo._on_power_status(SimpleNamespace(
            is_estop=SimpleNamespace(data=False),
            is_remote_estop=SimpleNamespace(data=False),
            is_power_on=SimpleNamespace(data=True),
        ))
        ik._on_json_input(SimpleNamespace(data=json.dumps({
            "joints": [{"name": jn, "q": qv} for jn, qv in zip(arm_servo_mod.ARM_JOINT_NAMES, sim_q)],
            "timestamp_ms": now_ms,
        })))
        arms_fk = {
            an: {
                "frame": s.base_link, "tip_link": s.tip_link,
                "pose": list(s.forward(sim_q[ik._arm_slices[an]["offset"]:ik._arm_slices[an]["offset"] + 7])),
                "stamp_ms": now_ms,
            }
            for an, s in ik._solvers.items()
        }
        armnavi._on_json_msg(SimpleNamespace(data=json.dumps({
            "arm": ik._default_arm, "frame": "torso_link",
            "pose": arms_fk[ik._default_arm]["pose"], "arms": arms_fk, "stamp_ms": now_ms,
        })))

    _push_fk()
    assert armnavi.dispatch("armnavi", {
        "action": "approach", "target": "cup", "arm": "auto", "approach_mode": "auto",
    })["state"] == "running"

    assert ik._ttl_ms >= 150 and ik._ttl_ms < 200
    dec = None
    saw_pre_lift = False
    table_edge_x = target_torso[0] - 0.14
    table_top_z = target_torso[2] - 0.05
    for step in range(240):
        if step % 3 == 0:
            # Refresh dynamic torso_mount packet at camera rate (15 Hz on live robot)
            t_cur_ns = sim_ms[0] * 1_000_000
            fresh_pkt = dict(torso_pkt, stamp_ns=t_cur_ns)
            armnavi._on_mount_msg(SimpleNamespace(data=json.dumps(fresh_pkt)))
            armnavi._on_depth_msg(depth_msg)
            armnavi._on_json_msg(SimpleNamespace(data=json.dumps(vop_payload)))
        _push_fk()
        eef_cmd, dec = armnavi.next_command(dt=1.0 / 15.0)
        if dec.status == "transit" and "抬臂" in dec.reason:
            saw_pre_lift = True
        if eef_cmd is not None:
            ik._on_json_input(SimpleNamespace(data=json.dumps(eef_cmd)))
        # Simulate real cross-container socket-bridge burst jitter (16 ms + 50 ms)
        for sub_dt in (16, 50):
            sim_ms[0] += sub_dt
            _push_fk()
            joint_cmd = ik.next_command()
            if joint_cmd is None:
                continue
            # Also simulate 75 ms cross-container DDS + bridge transport delay
            joint_cmd["stamp_ms"] = sim_ms[0] - 75
            prev_n = len(arm_pub.messages)
            arm_servo._on_message(SimpleNamespace(data=json.dumps(joint_cmd)))
            assert len(arm_pub.messages) == prev_n + 1, f"ControlSink rejected: {arm_servo._last_outcome}"
            sim_q[:] = [c.pos for c in arm_pub.messages[-1].cmds]
            sl = ik._arm_slices[expected_arm]
            flange_now = ik._solvers[expected_arm].forward(sim_q[sl["offset"]:sl["offset"] + 7])
            if flange_now[2] < table_top_z:
                assert flange_now[0] < table_edge_x, (
                    f"arm penetrated under table edge at step={step}: flange={flange_now[:3]}"
                )
        if dec.status in ("arrived", "failed"):
            break

    assert saw_pre_lift is True, "humanoid arm starting below tabletop must enter lateral pre-lift stage"
    assert dec is not None and dec.status == "arrived", f"failed: {dec.reason if dec else 'none'}"
    handoff = armnavi._state.last_handoff.to_dict()
    assert handoff["arm"] == expected_arm
    R_palm = quat_to_matrix(handoff["flange_pose_base"][3:7])
    thumb_vec = R_palm[:, 1] if expected_arm == "arm_l" else -R_palm[:, 1]
    assert thumb_vec[2] > 0.98

    # Canvas default side='auto' auto-derives the correct hand from handoff
    prep = eef_grasp.dispatch("prepare_grasp", {"side": "auto", "handoff": handoff})
    assert prep["side"] == expected_side

    eef_grasp.stop()
    arm_servo.stop()

