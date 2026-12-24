"""Offline tests for Tianyi 2.0 `arm_servo` (14-DoF arms-only IK servo card).

Follows the same strict `sys.modules` / `sys.path` isolation pattern as
`test_servo.py` so ROS stubs never leak into sibling driver test modules.
"""

from __future__ import annotations

import importlib.util
import json
import math
import sys
import time
import types
import xml.etree.ElementTree as ET
from pathlib import Path
from types import SimpleNamespace

import pytest

REPO_ROOT = Path(__file__).resolve().parents[3]
TIANYI_DIR = Path(__file__).resolve().parents[1]
URDF_PATH = TIANYI_DIR / "resource" / "tianyi2_model.urdf"

if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from common.control import ControlSink, Verdict, parse_descriptor  # noqa: E402


# ── Isolated ROS stubs (cleaned up immediately after loading) ────────────────


class _FakeQoS:
    def __init__(self, **kwargs):
        self.__dict__.update(kwargs)


class _FakePolicy:
    BEST_EFFORT = "best_effort"
    RELIABLE = "reliable"
    KEEP_LAST = "keep_last"
    VOLATILE = "volatile"
    TRANSIENT_LOCAL = "transient_local"


class _FakeString:
    def __init__(self):
        self.data = ""


class _FakeCmdSetMotorPosition:
    def __init__(self):
        self.cmds = []


class _FakeSetMotorPosition:
    def __init__(self):
        self.name = 0
        self.pos = 0.0
        self.spd = 0.0
        self.cur = 0.0


class _FakePublisher:
    def __init__(self, msg_type, topic: str, qos):
        self.msg_type = msg_type
        self.topic = topic
        self.qos = qos
        self.sent = []

    def publish(self, message):
        self.sent.append(message)


class _FakeNode:
    instances: list["_FakeNode"] = []

    def __init__(self, name: str, context=None):
        self.name = name
        self.context = context
        self.publishers: list[_FakePublisher] = []
        self.subscriptions: list[tuple] = []
        self.timers: list[tuple] = []
        self.destroyed = False
        _FakeNode.instances.append(self)

    def create_publisher(self, msg_type, topic: str, qos):
        pub = _FakePublisher(msg_type, topic, qos)
        self.publishers.append(pub)
        return pub

    def create_subscription(self, msg_type, topic: str, callback, qos):
        self.subscriptions.append((msg_type, topic, callback, qos))
        return SimpleNamespace(topic=topic)

    def create_timer(self, period: float, callback):
        self.timers.append((period, callback))
        return SimpleNamespace(period=period)

    def destroy_node(self):
        self.destroyed = True


class _FakeExecutor:
    def __init__(self):
        self.nodes: list[_FakeNode] = []

    def add_node(self, node):
        self.nodes.append(node)

    def remove_node(self, node):
        if node in self.nodes:
            self.nodes.remove(node)


def _ros_stub_modules() -> dict[str, types.ModuleType]:
    rclpy = types.ModuleType("rclpy")
    rclpy_node = types.ModuleType("rclpy.node")
    rclpy_node.Node = _FakeNode
    rclpy_qos = types.ModuleType("rclpy.qos")
    rclpy_qos.QoSProfile = _FakeQoS
    rclpy_qos.ReliabilityPolicy = _FakePolicy
    rclpy_qos.HistoryPolicy = _FakePolicy
    rclpy_qos.DurabilityPolicy = _FakePolicy
    rclpy_pub = types.ModuleType("rclpy.publisher")
    rclpy_pub.Publisher = _FakePublisher
    rclpy_ser = types.ModuleType("rclpy.serialization")
    rclpy_ser.serialize_message = lambda m: b""
    rclpy_ser.deserialize_message = lambda b, t: t()

    std_msgs = types.ModuleType("std_msgs")
    std_msgs_msg = types.ModuleType("std_msgs.msg")
    std_msgs_msg.String = _FakeString
    std_msgs_msg.Bool = type("Bool", (), {})
    std_msgs_msg.UInt32MultiArray = type("UInt32MultiArray", (), {})

    sensor_msgs = types.ModuleType("sensor_msgs")
    sensor_msgs_msg = types.ModuleType("sensor_msgs.msg")
    sensor_msgs_msg.JointState = type("JointState", (), {})

    bodyctrl_msgs = types.ModuleType("bodyctrl_msgs")
    bodyctrl_msgs_msg = types.ModuleType("bodyctrl_msgs.msg")
    bodyctrl_msgs_msg.CmdSetMotorPosition = _FakeCmdSetMotorPosition
    bodyctrl_msgs_msg.SetMotorPosition = _FakeSetMotorPosition
    bodyctrl_msgs_msg.MotorStatusMsg = type("MotorStatusMsg", (), {})
    bodyctrl_msgs_msg.PowerBoardKeyStatus = type("PowerBoardKeyStatus", (), {})

    return {
        "rclpy": rclpy,
        "rclpy.node": rclpy_node,
        "rclpy.qos": rclpy_qos,
        "rclpy.publisher": rclpy_pub,
        "rclpy.serialization": rclpy_ser,
        "std_msgs": std_msgs,
        "std_msgs.msg": std_msgs_msg,
        "sensor_msgs": sensor_msgs,
        "sensor_msgs.msg": sensor_msgs_msg,
        "bodyctrl_msgs": bodyctrl_msgs,
        "bodyctrl_msgs.msg": bodyctrl_msgs_msg,
    }


def _load_arm_servo_module():
    stubs = _ros_stub_modules()
    saved_modules = {k: sys.modules.get(k) for k in (*stubs, "device")}
    saved_path = list(sys.path)
    try:
        sys.modules.update(stubs)
        sys.path.insert(0, str(TIANYI_DIR))

        dev_spec = importlib.util.spec_from_file_location("device", TIANYI_DIR / "device.py")
        device_mod = importlib.util.module_from_spec(dev_spec)
        sys.modules["device"] = device_mod
        dev_spec.loader.exec_module(device_mod)

        spec = importlib.util.spec_from_file_location(
            "tianyi_arm_servo_under_test", TIANYI_DIR / "arm_servo.py"
        )
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        return mod, device_mod
    finally:
        sys.path[:] = saved_path
        for k, prev in saved_modules.items():
            if prev is None:
                sys.modules.pop(k, None)
            else:
                sys.modules[k] = prev


arm_servo_mod, device_mod = _load_arm_servo_module()


@pytest.fixture
def ros_stubs(monkeypatch):
    _FakeNode.instances.clear()
    for name, mod in _ros_stub_modules().items():
        monkeypatch.setitem(sys.modules, name, mod)
    yield
    _FakeNode.instances.clear()


def _fake_ros2():
    return SimpleNamespace(
        ctx_core=object(),
        ctx_tianyi=object(),
        executor_core=_FakeExecutor(),
        executor_tianyi=_FakeExecutor(),
    )


def _control_msg(values, *, seq=1, stamp_ms=None, ttl_ms=100, priority=50):
    now = int(time.time() * 1000) if stamp_ms is None else int(stamp_ms)
    return {
        "schema": "motus.control/1",
        "seq": seq,
        "stamp_ms": now,
        "obs_stamp_ms": now,
        "ttl_ms": ttl_ms,
        "source": "actucore:ik",
        "priority": priority,
        "mode": "joint_position",
        "dof": 14,
        "values": [float(v) for v in values],
    }


# ── Descriptor & URDF contract tests ─────────────────────────────────────────


def test_descriptor_matches_tianyi_urdf_links_joints_and_limits():
    raw = arm_servo_mod.build_descriptor(urdf_topic="/tianyi/arm_servo/urdf")
    desc = parse_descriptor(raw)

    assert desc.mode == "joint_position"
    assert desc.dof == 14
    assert desc.frame == "torso_link"
    assert desc.force_torque is None
    assert raw["urdf_topic"] == "/tianyi/arm_servo/urdf"
    assert "urdf_ref" not in raw
    assert [g.name for g in desc.groups] == ["arm_l", "arm_r"]
    assert desc.resources == ("arm_l", "arm_r")
    assert "tip_link" not in raw["groups"][0]
    assert "tip_link" not in raw["groups"][1]
    # Wrist pitch restores the full URDF/device.py -45 deg lower bound (live encoder on
    # 10.100.129.72 verified motor 16 reaches -45.7 deg cleanly with err=0).
    assert math.degrees(desc.lower[5]) == pytest.approx(-45.0, abs=0.05)
    assert math.degrees(desc.lower[12]) == pytest.approx(-45.0, abs=0.05)
    # 20% timer-jitter headroom below arm_speed (0.5 * 0.033 * 0.80 = 0.0132 rad/step)
    assert desc.max_delta_per_step[0] == pytest.approx(0.0132, abs=1e-6)
    assert desc.max_delta_per_step[0] / 0.027 < desc.max_velocity[0]

    # Cross-check against the real Tianyi 2.0 URDF file on disk
    root = ET.parse(URDF_PATH).getroot()
    urdf_links = {el.attrib["name"] for el in root.findall("link")}
    urdf_joints = {el.attrib["name"]: el for el in root.findall("joint")}

    assert desc.frame in urdf_links
    assert arm_servo_mod.LEFT_TIP_LINK in urdf_links
    assert arm_servo_mod.RIGHT_TIP_LINK in urdf_links

    for idx, jname in enumerate(desc.joint_names):
        assert jname in urdf_joints, f"{jname} missing from tianyi2_model.urdf"
        lim = urdf_joints[jname].find("limit")
        assert lim is not None
        urdf_lo = float(lim.attrib["lower"])
        urdf_hi = float(lim.attrib["upper"])
        # Single source of truth: arm_servo limits match device.py and tianyi2_model.urdf 1:1
        assert math.isclose(desc.lower[idx], urdf_lo, abs_tol=2e-3)
        assert math.isclose(desc.upper[idx], urdf_hi, abs_tol=2e-3)


def test_tool_schema_claims_arms_only_and_never_locks_hands():
    plugin = arm_servo_mod.TianyiArmServoPlugin({}, "tianyi", _fake_ros2())
    assert plugin._dry_run is True
    tool = plugin.get_tool()

    assert tool["name"] == "arm_servo"
    assert tool["type"] == "actuator"
    assert tool["inputSchema"]["x-resource"] == ["arm_l", "arm_r"]
    assert "hand_l" not in tool["inputSchema"]["x-resource"]
    assert "hand_r" not in tool["inputSchema"]["x-resource"]
    assert tool["inputSchema"]["x-is-dangerous"] is True
    assert tool["inputSchema"]["x-hooks"]["on_interrupt_all"] == {"action": "pause"}
    assert tool["inputSchema"]["x-hooks"]["on_interrupt_motion"] == {"action": "pause"}
    # Matches PR #790 head_servo: omit start/stop/config from LLM x-action-params so
    # an agent cannot remotely disable dry_run.
    action_params = tool["inputSchema"]["x-action-params"]
    assert "start" not in action_params
    assert "stop" not in action_params
    assert "config" not in action_params
    assert [t["format"] for t in tool["topic_in"]] == ["control/joint"]
    # Reuses joints sensor card (no redundant state/joint topic_out cycle)
    assert "topic_out" not in tool


def test_info_publishes_latched_urdf_once_on_domain_42(ros_stubs):
    ros2 = _fake_ros2()
    plugin = arm_servo_mod.TianyiArmServoPlugin({}, "tianyi", ros2)

    info1 = plugin.dispatch("info", {})
    assert info1["state"] == "idle"
    assert info1["urdf_topic"] == "/tianyi/arm_servo/urdf"
    assert info1["urdf_published"] is True
    assert info1["control_interface"]["urdf_topic"] == "/tianyi/arm_servo/urdf"

    urdf_nodes = [n for n in _FakeNode.instances if n.name == "tianyi2_arm_servo_urdf"]
    assert len(urdf_nodes) == 1
    assert urdf_nodes[0].context is ros2.ctx_core
    assert len(urdf_nodes[0].publishers) == 1
    pub = urdf_nodes[0].publishers[0]
    assert pub.topic == "/tianyi/arm_servo/urdf"
    assert pub.qos.reliability == _FakePolicy.RELIABLE
    assert pub.qos.durability == _FakePolicy.TRANSIENT_LOCAL
    assert len(pub.sent) == 1
    assert "<robot" in pub.sent[0].data
    assert "torso_link" in pub.sent[0].data

    # Idempotent: second info() does not republish
    plugin.dispatch("info", {})
    assert len(pub.sent) == 1
    plugin.stop()
    assert urdf_nodes[0].destroyed is True
    assert plugin._urdf_pub.published is False


def test_dual_domain_stream_publishes_arms_only_and_enforces_limits(ros_stubs):
    ros2 = _fake_ros2()
    plugin = arm_servo_mod.TianyiArmServoPlugin({"arm_speed": 0.6, "dry_run": False}, "tianyi", ros2)

    # Start validation
    assert plugin.dispatch("start", {})["state"] == "error"
    assert plugin.dispatch("start", {"input_topic": "relative/topic"})["state"] == "error"

    started = plugin.dispatch("start", {"input_topic": "/actucore/ik/cmd"})
    assert started["state"] == "running"
    assert started["input"] == "/actucore/ik/cmd"

    sub_node = next(n for n in _FakeNode.instances if n.name == "tianyi2_arm_servo_sub")
    pub_node = next(n for n in _FakeNode.instances if n.name == "tianyi2_arm_servo_pub")
    assert sub_node.context is ros2.ctx_core
    assert pub_node.context is ros2.ctx_tianyi
    assert [t for _, t, _, _ in sub_node.subscriptions] == ["/actucore/ik/cmd"]
    assert [p.topic for p in pub_node.publishers] == ["/arm/cmd_pos"]

    _, _, on_msg, _ = sub_node.subscriptions[0]
    arm_pub = pub_node.publishers[0]
    sim_mono_ms = [50_000]
    plugin._sink._clock = lambda: sim_mono_ms[0]
    # Feed fresh healthy domain-0 safety telemetry (fail-closed gate blocks until received)
    plugin._on_arm_status(SimpleNamespace(status=[
        SimpleNamespace(name=mid, pos=0.0, error=0)
        for mid in list(range(11, 18)) + list(range(21, 28))
    ]))
    plugin._on_power_status(SimpleNamespace(
        is_estop=SimpleNamespace(data=False),
        is_remote_estop=SimpleNamespace(data=False),
        is_power_on=SimpleNamespace(data=True),
    ))

    # Cold-start first frame is rebased onto measured 0.0 rad -> sudden +25 deg request is
    # step-clamped safely to <= max_delta_per_step rather than jumping unclamped!
    # Also test hard-limit rejection when the arm is already near +15 deg (within 1 step of limit).
    near_limit_vals = [0.0] * 14
    near_limit_vals[8] = math.radians(14.9)
    plugin._sink.rebase(near_limit_vals)
    bad_vals = [0.0] * 14
    bad_vals[8] = math.radians(15.5)  # +15.5 deg > +15 deg asymmetric right shoulder roll limit
    bad_msg = _FakeString()
    bad_msg.data = json.dumps(_control_msg(bad_vals, seq=1))
    on_msg(bad_msg)
    assert len(arm_pub.sent) == 0
    assert plugin.dispatch("info", {})["last_outcome"]["verdict"] == Verdict.REJECTED.value

    # Rebase back to 0.0 rad for valid command & step-clamp checks
    plugin._sink.rebase([0.0] * 14)

    # Valid command -> reaches /arm/cmd_pos with exact motor IDs 11..17 & 21..27
    sim_mono_ms[0] += 33  # exact 30 Hz integer-ms tick (33 ms)
    cmd_vals = [0.0] * 14
    cmd_vals[0] = 0.01
    cmd_vals[7] = -0.01
    msg = _FakeString()
    msg.data = json.dumps(_control_msg(cmd_vals, seq=2))
    on_msg(msg)

    assert len(arm_pub.sent) == 1
    sent_cmds = arm_pub.sent[0].cmds
    assert [c.name for c in sent_cmds] == list(range(11, 18)) + list(range(21, 28))
    assert math.isclose(sent_cmds[0].pos, 0.01, abs_tol=1e-6)
    assert math.isclose(sent_cmds[7].pos, -0.01, abs_tol=1e-6)
    assert all(math.isclose(c.spd, 0.6) for c in sent_cmds)
    assert sent_cmds[0].cur == device_mod._RATED_MOTOR_CURRENT_A[11]
    assert plugin.dispatch("info", {})["applied"] == 1

    # Sudden jump beyond max_delta_per_step at 33 ms (30 Hz) -> CLAMPED safely (NOT falsely REJECTED!)
    sim_mono_ms[0] += 33
    jump_vals = [0.0] * 14
    jump_vals[0] = 0.5
    jump_msg = _FakeString()
    jump_msg.data = json.dumps(_control_msg(jump_vals, seq=3))
    on_msg(jump_msg)
    assert len(arm_pub.sent) == 2
    assert plugin.dispatch("info", {})["last_outcome"]["verdict"] == Verdict.CLAMPED.value
    assert arm_pub.sent[-1].cmds[0].pos < 0.05

    # Pause sends a feedback-anchored hold command and drops incoming frames; resume restores delivery
    assert plugin.dispatch("pause", {})["state"] == "paused"
    after_pause = len(arm_pub.sent)
    assert after_pause == 3
    sim_mono_ms[0] += 35
    paused_msg = _FakeString()
    paused_msg.data = json.dumps(_control_msg([0.0] * 14, seq=4))
    on_msg(paused_msg)
    assert len(arm_pub.sent) == after_pause

    assert plugin.dispatch("resume", {})["state"] == "running"
    sim_mono_ms[0] += 35
    # A sudden 1.0 rad jump immediately after resume MUST remain step-clamped (never bypass ControlSink)!
    post_resume_jump = [0.0] * 14
    post_resume_jump[0] = 1.0
    resumed_msg = _FakeString()
    resumed_msg.data = json.dumps(_control_msg(post_resume_jump, seq=5))
    on_msg(resumed_msg)
    assert len(arm_pub.sent) == after_pause + 1
    assert plugin.dispatch("info", {})["last_outcome"]["verdict"] == Verdict.CLAMPED.value
    assert arm_pub.sent[-1].cmds[0].pos < 0.08

    # Stop tears down both streaming nodes cleanly
    assert plugin.dispatch("stop", {})["state"] == "idle"
    assert sub_node.destroyed is True
    assert pub_node.destroyed is True


def test_dry_run_and_config_actions(ros_stubs):
    ros2 = _fake_ros2()
    plugin = arm_servo_mod.TianyiArmServoPlugin({"dry_run": True}, "tianyi", ros2)
    plugin.dispatch("start", {"input_topic": "/actucore/ik/cmd"})

    sub_node = next(n for n in _FakeNode.instances if n.name == "tianyi2_arm_servo_sub")
    pub_node = next(n for n in _FakeNode.instances if n.name == "tianyi2_arm_servo_pub")
    _, _, on_msg, _ = sub_node.subscriptions[0]
    arm_pub = pub_node.publishers[0]

    msg = _FakeString()
    msg.data = json.dumps(_control_msg([0.0] * 14, seq=1))
    on_msg(msg)

    assert len(arm_pub.sent) == 0
    info = plugin.dispatch("info", {})
    assert info["dry_run"] is True
    assert info["applied"] == 0
    assert info["dry_run_applied"] == 1
    assert info["last_values"] == [0.0] * 14

    # Config rejects out-of-range arm_speed, blocks dry_run->False without fresh telemetry,
    # and accepts valid updates once healthy domain-0 status is present.
    assert plugin.dispatch("config", {"arm_speed": 3.0})["state"] == "error"
    assert plugin.dispatch("config", {"dry_run": False, "arm_speed": 0.8})["state"] == "error"
    plugin._on_arm_status(SimpleNamespace(status=[
        SimpleNamespace(name=mid, pos=0.0, error=0)
        for mid in list(range(11, 18)) + list(range(21, 28))
    ]))
    plugin._on_power_status(SimpleNamespace(
        is_estop=SimpleNamespace(data=False),
        is_remote_estop=SimpleNamespace(data=False),
        is_power_on=SimpleNamespace(data=True),
    ))
    cfg = plugin.dispatch("config", {"dry_run": False, "arm_speed": 0.8})
    assert cfg["status"] == "ok"
    assert cfg["dry_run"] is False
    assert cfg["arm_speed"] == 0.8
    assert cfg["control_interface"]["limits"]["max_velocity"][0] == 0.8

    plugin.stop()


def test_socket_bridge_routes_and_preserves_latched_urdf_qos(monkeypatch):
    stubs = _ros_stub_modules()
    stubs["rosidl_runtime_py"] = types.ModuleType("rosidl_runtime_py")
    utilities = types.ModuleType("rosidl_runtime_py.utilities")
    utilities.get_message = lambda name: _FakeString
    stubs["rosidl_runtime_py.utilities"] = utilities
    stubs["rclpy.context"] = types.ModuleType("rclpy.context")
    stubs["rclpy.context"].Context = object
    for name, mod in stubs.items():
        monkeypatch.setitem(sys.modules, name, mod)

    bp_spec = importlib.util.spec_from_file_location(
        "tianyi_bridged_pub_under_test", TIANYI_DIR / "bridged_publisher.py"
    )
    bp_mod = importlib.util.module_from_spec(bp_spec)
    bp_spec.loader.exec_module(bp_mod)

    sb_spec = importlib.util.spec_from_file_location(
        "tianyi_socket_bridge_under_test", TIANYI_DIR / "socket_bridge.py"
    )
    sb_mod = importlib.util.module_from_spec(sb_spec)
    sb_spec.loader.exec_module(sb_mod)

    assert bp_mod.should_use_bridge("/tianyi/arm_servo/urdf") is True
    assert bp_mod.should_use_bridge("/tianyi/camera/head/depth/torso_mount") is True

    latched = _FakeQoS(
        reliability=_FakePolicy.RELIABLE,
        history=_FakePolicy.KEEP_LAST,
        depth=1,
        durability=_FakePolicy.TRANSIENT_LOCAL,
    )
    meta = bp_mod._qos_metadata(latched)
    assert meta["reliability"] == "reliable"
    assert meta["durability"] == "transient_local"
    assert meta["depth"] == 1

    out_qos = sb_mod._outbound_qos("/tianyi/arm_servo/urdf", meta)
    assert out_qos.reliability == _FakePolicy.RELIABLE
    assert out_qos.durability == _FakePolicy.TRANSIENT_LOCAL
    assert out_qos.depth == 1

    # Ordinary volatile topics still get BEST_EFFORT_QOS
    volatile_qos = sb_mod._outbound_qos("/tianyi/state/joints", {"durability": "volatile"})
    assert volatile_qos.reliability == _FakePolicy.BEST_EFFORT
    assert volatile_qos.durability == _FakePolicy.VOLATILE


def test_safety_preflight_blocks_estop_poweroff_faults_and_hold_anchors_feedback(ros_stubs):
    ros2 = _fake_ros2()
    plugin = arm_servo_mod.TianyiArmServoPlugin({"arm_speed": 0.6, "dry_run": False}, "tianyi", ros2)
    assert plugin.dispatch("start", {"input_topic": "/actucore/ik/cmd"})["state"] == "running"
    assert plugin.reserves_arms() is True

    sub_node = next(n for n in _FakeNode.instances if n.name == "tianyi2_arm_servo_sub")
    pub_node = next(n for n in _FakeNode.instances if n.name == "tianyi2_arm_servo_pub")
    _, _, on_msg, _ = sub_node.subscriptions[0]
    arm_pub = pub_node.publishers[0]
    sim_mono_ms = [10_000]
    plugin._sink._clock = lambda: sim_mono_ms[0]

    # Healthy feedback for all 14 motors
    def _arm_status(pos_val=0.05, fault_id=None):
        items = []
        for mid in list(range(11, 18)) + list(range(21, 28)):
            items.append(SimpleNamespace(name=mid, pos=pos_val, error=(1 if mid == fault_id else 0)))
        return SimpleNamespace(status=items)

    def _power(estop=False, remote=False, power_on=True):
        return SimpleNamespace(
            is_estop=SimpleNamespace(data=estop),
            is_remote_estop=SimpleNamespace(data=remote),
            is_power_on=SimpleNamespace(data=power_on),
        )

    plugin._on_arm_status(_arm_status(0.05))
    plugin._on_power_status(_power(estop=True))

    # Active e-stop also blocks pre-start when dry_run=False
    estop_plugin = arm_servo_mod.TianyiArmServoPlugin({"arm_speed": 0.6, "dry_run": False}, "tianyi", ros2)
    estop_plugin._on_power_status(_power(estop=True))
    pre_res = estop_plugin.dispatch("start", {"input_topic": "/actucore/ik/cmd"})
    assert pre_res["state"] == "error" and "急停" in pre_res["error"]

    # Missing/stale telemetry fails closed before first status arrives
    cold_plugin = arm_servo_mod.TianyiArmServoPlugin({"arm_speed": 0.6, "dry_run": False}, "tianyi", ros2)
    assert cold_plugin.dispatch("start", {"input_topic": "/actucore/ik/cmd"})["state"] == "running"
    cold_sub = next(n for n in reversed(_FakeNode.instances) if n.name == "tianyi2_arm_servo_sub")
    cold_pub = next(n for n in reversed(_FakeNode.instances) if n.name == "tianyi2_arm_servo_pub")
    cold_msg = _FakeString()
    cold_msg.data = json.dumps(_control_msg([0.0] * 14, seq=1))
    cold_sub.subscriptions[0][2](cold_msg)
    assert len(cold_pub.publishers[0].sent) == 0
    assert cold_plugin.dispatch("info", {})["safety_blocked"] == 1
    cold_plugin.stop()

    # E-stop active -> blocked, never publishes to /arm/cmd_pos
    m1 = _FakeString()
    m1.data = json.dumps(_control_msg([0.0] * 14, seq=1))
    on_msg(m1)
    assert len(arm_pub.sent) == 0
    assert plugin.dispatch("info", {})["safety_blocked"] == 1

    # Motor fault active -> blocked
    plugin._on_power_status(_power(estop=False, power_on=True))
    plugin._on_arm_status(_arm_status(0.05, fault_id=14))
    sim_mono_ms[0] += 35
    m2 = _FakeString()
    m2.data = json.dumps(_control_msg([0.0] * 14, seq=2))
    on_msg(m2)
    assert len(arm_pub.sent) == 0
    assert plugin.dispatch("info", {})["safety_blocked"] == 2

    # Clear fault -> normal command goes through; then pause sends feedback-anchored hold!
    plugin._on_arm_status(_arm_status(0.04))
    sim_mono_ms[0] += 35
    m3 = _FakeString()
    m3.data = json.dumps(_control_msg([0.01] * 14, seq=3))
    on_msg(m3)
    assert len(arm_pub.sent) == 1

    plugin.dispatch("pause", {})
    assert plugin.reserves_arms() is False
    # Pause publishes a single hold command anchored at measured 0.04 rad!
    assert len(arm_pub.sent) == 2
    assert all(math.isclose(c.pos, 0.04, abs_tol=1e-6) for c in arm_pub.sent[-1].cmds)
    assert plugin.dispatch("info", {})["hold_commands"] == 1

    # Idempotent same-topic start applies dry_run update in place
    upd = plugin.dispatch("start", {"input_topic": "/actucore/ik/cmd", "dry_run": True})
    assert upd["dry_run"] is True
    plugin.stop()


def test_bundle_arm_and_hand_arbitration_with_real_plugins(ros_stubs, monkeypatch):
    """Verify Tianyi20Bundle._arm_motion_problem works against real ArmPlugin/ArmGesturePlugin
    and that hand <-> eef_grasp arbitration blocks conflicting hand commands while holding."""
    import threading

    if "cv2" not in sys.modules:
        monkeypatch.setitem(sys.modules, "cv2", types.ModuleType("cv2"))
    ext_stub = types.ModuleType("ext_devices")
    ext_stub.DEFAULT_SENDER_PATH = ""
    ext_stub.DEFAULT_SENDER_PORT = 0
    ext_stub.probe_remote_host = lambda *a, **kw: None
    monkeypatch.setitem(sys.modules, "ext_devices", ext_stub)
    if "mcp" not in sys.modules:
        mcp_mod = types.ModuleType("mcp")
        mcp_server = types.ModuleType("mcp.server")
        mcp_fast = types.ModuleType("mcp.server.fastmcp")
        mcp_fast.FastMCP = object
        monkeypatch.setitem(sys.modules, "mcp", mcp_mod)
        monkeypatch.setitem(sys.modules, "mcp.server", mcp_server)
        monkeypatch.setitem(sys.modules, "mcp.server.fastmcp", mcp_fast)
    rclpy_ctx_mod = types.ModuleType("rclpy.context")
    rclpy_ctx_mod.Context = object
    monkeypatch.setitem(sys.modules, "rclpy.context", rclpy_ctx_mod)
    sys.modules["rclpy"].Context = object
    exec_mod = types.ModuleType("rclpy.executors")
    exec_mod.MultiThreadedExecutor = object
    monkeypatch.setitem(sys.modules, "rclpy.executors", exec_mod)
    bridge_stub = types.ModuleType("bridge_integration")
    bridge_stub.enable = lambda *a, **kw: None
    monkeypatch.setitem(sys.modules, "bridge_integration", bridge_stub)
    slam_stub = types.ModuleType("slamtec_client")
    slam_stub.SlamtecClient = object
    monkeypatch.setitem(sys.modules, "slamtec_client", slam_stub)
    for mod_name in ("fastapi", "uvicorn", "starlette", "starlette.applications", "starlette.routing", "starlette.responses"):
        if mod_name not in sys.modules:
            m = types.ModuleType(mod_name)
            m.FastAPI = object
            m.Starlette = object
            m.Route = object
            m.JSONResponse = object
            monkeypatch.setitem(sys.modules, mod_name, m)

    main_spec = importlib.util.spec_from_file_location(
        "tianyi_main_under_test", TIANYI_DIR / "main.py"
    )
    main_mod = importlib.util.module_from_spec(main_spec)
    main_spec.loader.exec_module(main_mod)

    eef_spec = importlib.util.spec_from_file_location(
        "tianyi_eef_for_bundle_test", TIANYI_DIR / "eef_grasp.py"
    )
    eef_mod = importlib.util.module_from_spec(eef_spec)
    eef_spec.loader.exec_module(eef_mod)

    # Construct real ArmPlugin & ArmGesturePlugin instances (no ROS required beyond stubs)
    ros2 = _fake_ros2()
    bundle = object.__new__(main_mod.TianyiDeviceBundle)
    bundle._arm = device_mod.ArmPlugin({}, "tianyi", ros2)
    bundle._arm_gesture = device_mod.ArmGesturePlugin({}, "tianyi", ros2)
    bundle._arm_owner = ""
    bundle._arm_command_lock = threading.RLock()
    bundle._arm_servo = arm_servo_mod.TianyiArmServoPlugin(
        {"dry_run": True}, "tianyi", ros2, conflict=bundle._arm_motion_problem
    )
    bundle._eef_grasp = eef_mod.TianyiEefGraspPlugin(
        {"stage_delay_s": 0.0, "feedback_wait_s": 0.0}, "tianyi", ros2
    )
    bundle._hand = device_mod.HandPlugin({}, "tianyi", ros2)
    bundle._hand_command_lock = threading.RLock()
    bundle._loco_servo = None
    bundle._plugins = [bundle._arm, bundle._arm_gesture, bundle._arm_servo, bundle._hand, bundle._eef_grasp]
    bundle._started_plugins = set(bundle._plugins)

    # 1. Idle bundle: _arm_motion_problem() succeeds without AttributeError on real ArmPlugin
    assert bundle._arm_motion_problem() == ""
    assert hasattr(bundle._arm, "is_active") and bundle._arm.is_active() is False
    assert not hasattr(device_mod.HeadPlugin, "is_active")

    # 2. Active ArmPlugin._sequence blocks arm_servo.start
    release_seq = threading.Event()
    entered_seq = threading.Event()

    def _hold_seq(cancel):
        entered_seq.set()
        while not cancel.is_set() and not release_seq.is_set():
            release_seq.wait(0.01)

    bundle._arm._sequence.start(_hold_seq)
    assert entered_seq.wait(1.0)
    try:
        problem = bundle._arm_motion_problem()
        assert "arm.move_traj" in problem
        blocked = bundle._arm_servo.dispatch("start", {"input_topic": "/actucore/ik/cmd"})
        assert blocked["state"] == "error" and "arm.move_traj" in blocked["error"]
    finally:
        release_seq.set()
        bundle._arm._sequence.cancel()

    # 3. arm.move_ctrl owner latch blocks arm_servo until cleared
    bundle._arm_owner = "arm.move_ctrl"
    assert "arm.move_ctrl" in bundle._arm_motion_problem()
    bundle._arm_owner = ""
    assert bundle._arm_motion_problem() == ""

    # 4. hand <-> eef_grasp arbitration: holding on right blocks hand & arm_gesture on right/both,
    # allows left and allows hand.stop!
    bundle._eef_grasp._holding_sides.add("right")
    blocked_right = bundle.dispatch("hand", {"action": "open_palm", "side": "right"})
    assert blocked_right["state"] == "error" and blocked_right["owner"] == "eef_grasp"
    blocked_both = bundle.dispatch("hand", {"action": "open_palm", "side": "both"})
    assert blocked_both["state"] == "error" and blocked_both["owner"] == "eef_grasp"
    blocked_gest = bundle.dispatch("arm_gesture", {"action": "reset", "side": "right"})
    assert blocked_gest["state"] == "error" and blocked_gest["owner"] == "eef_grasp"
    assert bundle._hand_motion_problem("left") == ""
    # hand.stop must NOT be blocked while eef_grasp holds
    stop_hand = bundle.dispatch("hand", {"action": "stop"})
    assert not (isinstance(stop_hand, dict) and stop_hand.get("state") == "error")

    bundle._eef_grasp._holding_sides.clear()
    assert bundle._hand_motion_problem("right") == ""
    bundle._arm_servo.stop()


def test_safety_blocked_commands_do_not_advance_sink_baseline(ros_stubs):
    """When e-stop blocks commands, ControlSink._last_values must NOT advance so clearing
    e-stop cannot jump unclamped straight to a distant phantom target."""
    ros2 = _fake_ros2()
    plugin = arm_servo_mod.TianyiArmServoPlugin({"arm_speed": 0.6, "dry_run": False}, "tianyi", ros2)
    assert plugin.dispatch("start", {"input_topic": "/actucore/ik/cmd"})["state"] == "running"
    sub_node = next(n for n in reversed(_FakeNode.instances) if n.name == "tianyi2_arm_servo_sub")
    pub_node = next(n for n in reversed(_FakeNode.instances) if n.name == "tianyi2_arm_servo_pub")
    _, _, on_msg, _ = sub_node.subscriptions[0]
    arm_pub = pub_node.publishers[0]
    sim_mono_ms = [10_000]
    plugin._sink._clock = lambda: sim_mono_ms[0]

    def _arm_st(val):
        return SimpleNamespace(status=[
            SimpleNamespace(name=mid, pos=val, error=0)
            for mid in list(range(11, 18)) + list(range(21, 28))
        ])

    def _pwr(estop=False):
        return SimpleNamespace(
            is_estop=SimpleNamespace(data=estop),
            is_remote_estop=SimpleNamespace(data=False),
            is_power_on=SimpleNamespace(data=True),
        )

    plugin._on_arm_status(_arm_st(0.0))
    plugin._on_power_status(_pwr(estop=True))

    # Send 5 commands walking toward 0.5 rad while e-stop is active -> ALL aborted, baseline stays None
    for i in range(1, 6):
        sim_mono_ms[0] += 33
        m = _FakeString()
        m.data = json.dumps(_control_msg([0.1 * i] + [0.0] * 13, seq=i))
        on_msg(m)
    assert len(arm_pub.sent) == 0
    assert plugin.dispatch("info", {})["last_outcome"]["verdict"] == Verdict.ABORTED.value
    assert plugin._sink._last_values is None

    # Clear e-stop -> next command to 0.5 rad MUST be clamped against physical 0.0 rad (<= 0.02 rad)!
    plugin._on_power_status(_pwr(estop=False))
    sim_mono_ms[0] += 33
    m_live = _FakeString()
    m_live.data = json.dumps(_control_msg([0.5] + [0.0] * 13, seq=6))
    on_msg(m_live)
    assert len(arm_pub.sent) == 1
    assert arm_pub.sent[0].cmds[0].pos <= 0.0201
    assert plugin.dispatch("info", {})["last_outcome"]["verdict"] == Verdict.CLAMPED.value
    plugin.stop()


def test_hold_brakes_on_stale_power_status_but_blocks_on_estop_and_unpub_apply(ros_stubs):
    """Watchdog `_hold()` still publishes a feedback-anchored hold when `/power/board/key_status`
    briefly stalls (while `/arm/status` is fresh and last power state was healthy), refuses to
    publish when e-stop is latched, and `_apply()` does not increment `_applied` if `_arm_pub` is None."""
    ros2 = _fake_ros2()
    plugin = arm_servo_mod.TianyiArmServoPlugin({"arm_speed": 0.5, "dry_run": False}, "tianyi", ros2)
    assert plugin.dispatch("start", {"input_topic": "/actucore/ik/cmd"})["state"] == "running"
    pub_node = next(n for n in reversed(_FakeNode.instances) if n.name == "tianyi2_arm_servo_pub")
    arm_pub = pub_node.publishers[0]

    arm_st = SimpleNamespace(status=[
        SimpleNamespace(name=mid, pos=0.05, error=0)
        for mid in list(range(11, 18)) + list(range(21, 28))
    ])
    plugin._on_arm_status(arm_st)
    plugin._on_power_status(SimpleNamespace(
        is_estop=SimpleNamespace(data=False),
        is_remote_estop=SimpleNamespace(data=False),
        is_power_on=SimpleNamespace(data=True),
    ))
    # Simulate `/power/board/key_status` going stale (> STATUS_MAX_AGE_S) while `/arm/status` stays fresh
    plugin._power_status_mono -= arm_servo_mod.STATUS_MAX_AGE_S + 2.0
    plugin._hold()
    assert len(arm_pub.sent) == 1
    assert all(math.isclose(c.pos, 0.05, abs_tol=1e-6) for c in arm_pub.sent[-1].cmds)
    assert plugin.dispatch("info", {})["hold_commands"] == 1

    # Latched e-stop blocks `_hold()` even if power topic subsequently goes stale
    plugin._on_power_status(SimpleNamespace(
        is_estop=SimpleNamespace(data=True),
        is_remote_estop=SimpleNamespace(data=False),
        is_power_on=SimpleNamespace(data=True),
    ))
    plugin._power_status_mono -= arm_servo_mod.STATUS_MAX_AGE_S + 2.0
    plugin._hold()
    assert len(arm_pub.sent) == 1
    assert plugin.dispatch("info", {})["hold_commands"] == 1

    # `_apply()` must not increment `_applied` when `_arm_pub` is None
    plugin._on_power_status(SimpleNamespace(
        is_estop=SimpleNamespace(data=False),
        is_remote_estop=SimpleNamespace(data=False),
        is_power_on=SimpleNamespace(data=True),
    ))
    saved_pub = plugin._arm_pub
    plugin._arm_pub = None
    plugin._apply([0.05] * 14, None)
    assert plugin.dispatch("info", {})["applied"] == 0
    plugin._arm_pub = saved_pub
    plugin.stop()


def test_eef_grasp_protects_servo_and_arm_gesture_even_when_arm_servo_disabled(monkeypatch, ros_stubs):
    """Rollback (`arm_servo.enabled: false`) must NOT disable eef_grasp -> servo/arm_gesture arbitration."""
    import threading

    if "cv2" not in sys.modules:
        monkeypatch.setitem(sys.modules, "cv2", types.ModuleType("cv2"))
    ext_stub = types.ModuleType("ext_devices")
    ext_stub.DEFAULT_SENDER_PATH = ""
    ext_stub.DEFAULT_SENDER_PORT = 0
    ext_stub.probe_remote_host = lambda *a, **kw: None
    monkeypatch.setitem(sys.modules, "ext_devices", ext_stub)
    if "mcp" not in sys.modules:
        mcp_mod = types.ModuleType("mcp")
        mcp_server = types.ModuleType("mcp.server")
        mcp_fast = types.ModuleType("mcp.server.fastmcp")
        mcp_fast.FastMCP = object
        monkeypatch.setitem(sys.modules, "mcp", mcp_mod)
        monkeypatch.setitem(sys.modules, "mcp.server", mcp_server)
        monkeypatch.setitem(sys.modules, "mcp.server.fastmcp", mcp_fast)
    rclpy_ctx_mod = types.ModuleType("rclpy.context")
    rclpy_ctx_mod.Context = object
    monkeypatch.setitem(sys.modules, "rclpy.context", rclpy_ctx_mod)
    sys.modules["rclpy"].Context = object
    exec_mod = types.ModuleType("rclpy.executors")
    exec_mod.MultiThreadedExecutor = object
    monkeypatch.setitem(sys.modules, "rclpy.executors", exec_mod)
    bridge_stub = types.ModuleType("bridge_integration")
    bridge_stub.enable = lambda *a, **kw: None
    monkeypatch.setitem(sys.modules, "bridge_integration", bridge_stub)
    slam_stub = types.ModuleType("slamtec_client")
    slam_stub.SlamtecClient = object
    monkeypatch.setitem(sys.modules, "slamtec_client", slam_stub)
    for mod_name in ("fastapi", "uvicorn", "starlette", "starlette.applications", "starlette.routing", "starlette.responses"):
        if mod_name not in sys.modules:
            m = types.ModuleType(mod_name)
            m.FastAPI = object
            m.Starlette = object
            m.Route = object
            m.JSONResponse = object
            monkeypatch.setitem(sys.modules, mod_name, m)

    main_spec = importlib.util.spec_from_file_location(
        "tianyi_main_disabled_arm_servo", TIANYI_DIR / "main.py"
    )
    main_mod = importlib.util.module_from_spec(main_spec)
    main_spec.loader.exec_module(main_mod)

    eef_spec = importlib.util.spec_from_file_location(
        "tianyi_eef_disabled_arm_servo", TIANYI_DIR / "eef_grasp.py"
    )
    eef_mod = importlib.util.module_from_spec(eef_spec)
    eef_spec.loader.exec_module(eef_mod)

    ros2 = _fake_ros2()
    bundle = object.__new__(main_mod.TianyiDeviceBundle)
    bundle._arm = device_mod.ArmPlugin({}, "tianyi", ros2)
    bundle._arm_gesture = device_mod.ArmGesturePlugin({}, "tianyi", ros2)
    bundle._arm_owner = ""
    bundle._arm_command_lock = threading.RLock()
    bundle._arm_servo = None  # rollback: arm_servo disabled!
    bundle._servo = SimpleNamespace(dispatch=lambda a, kw: {"state": "running"})
    bundle._eef_grasp = eef_mod.TianyiEefGraspPlugin(
        {"stage_delay_s": 0.0, "feedback_wait_s": 0.0, "standoff_m": "bad_value"}, "tianyi", ros2
    )
    bundle._hand = device_mod.HandPlugin({}, "tianyi", ros2)
    bundle._hand_command_lock = threading.RLock()
    bundle._loco_servo = None
    bundle._plugins = [bundle._arm, bundle._arm_gesture, bundle._hand, bundle._eef_grasp]
    bundle._started_plugins = set(bundle._plugins)

    # Malformed standoff_m config must NOT raise from info()
    info = bundle._eef_grasp.dispatch("info", {})
    assert info["state"] == "idle"
    assert info["eef_profile"]["source"] == "cad"
    assert info["eef_profile"]["standoff_m"] == pytest.approx(eef_mod.INSPIRE_DEFAULT_STANDOFF_M)

    # Hold on left only: servo.start/resume and arm_gesture.reset must be blocked even with arm_servo=None;
    # per-side is_holding must allow right-only hand actions while blocking left/both/auto/unknown!
    bundle._eef_grasp._holding_sides.add("left")
    assert bundle._eef_grasp.is_holding("left") is True
    assert bundle._eef_grasp.is_holding("right") is False
    assert bundle._eef_grasp.is_holding("auto") is True
    assert bundle._eef_grasp.is_holding("both") is True
    assert bundle._eef_grasp.is_holding("arm_l") is True
    assert bundle._eef_grasp.is_holding("arm_r") is False
    assert bundle._eef_grasp.is_holding("weird_side") is True
    assert bundle._hand_motion_problem("right") == ""
    assert bundle._hand_motion_problem("auto") != ""

    blk_servo = bundle.dispatch("servo", {"action": "start", "input_topic": "/actucore/vla/cmd"})
    assert blk_servo["state"] == "error" and blk_servo["owner"] == "eef_grasp"
    blk_resume = bundle.dispatch("servo", {"action": "resume"})
    assert blk_resume["state"] == "error" and blk_resume["owner"] == "eef_grasp"
    blk_gest = bundle.dispatch("arm_gesture", {"action": "reset", "side": "left"})
    assert blk_gest["state"] == "error" and blk_gest["owner"] == "eef_grasp"

    # While servo (26-DoF) is active, it overwrites `/inspire_hand/ctrl/*` at 30 Hz, so
    # BOTH `eef_grasp.grasp` and `eef_grasp.release` must be blocked until servo pauses/stops.
    bundle._servo = SimpleNamespace(reserves_arms_and_hands=lambda: True)
    bundle._eef_grasp.start()
    blk_grasp = bundle.dispatch("eef_grasp", {"action": "grasp", "side": "left"})
    assert blk_grasp["state"] == "error" and blk_grasp["owner"] == "servo"
    blk_rel = bundle.dispatch("eef_grasp", {"action": "release", "side": "auto"})
    assert blk_rel["state"] == "error" and blk_rel["owner"] == "servo"
    # Once servo yields, `eef_grasp.release(side="auto")` succeeds cleanly.
    bundle._servo = SimpleNamespace(reserves_arms_and_hands=lambda: False)
    rel = bundle.dispatch("eef_grasp", {"action": "release", "side": "auto"})
    assert rel["released"] is True and rel["side"] == "left"
    assert bundle._eef_grasp.held_sides() == []
    # Schema exposes start/stop actions and declarative eef_profile flag
    tool_def = bundle._eef_grasp.get_tool()
    assert tool_def.get("x-declares-eef-profile") is True
    action_enum = tool_def["inputSchema"]["properties"]["action"]["enum"]
    assert "start" in action_enum and "stop" in action_enum
    bundle._eef_grasp.stop()


def test_latched_urdf_publisher_republishes_when_stale(ros_stubs, tmp_path):
    """LatchedUrdfPublisher.republish_if_stale refreshes the latch after interval_s."""
    from common.control.urdf_topic import LatchedUrdfPublisher

    urdf_file = tmp_path / "t.urdf"
    urdf_file.write_text("<robot name='t'/>", encoding="utf-8")
    node = _FakeNode("urdf_refresh_test")
    pub = LatchedUrdfPublisher("/tianyi/arm_servo/urdf", urdf_path=urdf_file)
    assert pub.republish_if_stale(node, interval_s=5.0) is True
    assert len(node.publishers[0].sent) == 1
    # Within interval -> no redundant publish
    assert pub.republish_if_stale(node, interval_s=5.0) is True
    assert len(node.publishers[0].sent) == 1
    # After interval -> republishes on existing publisher
    pub._last_publish_mono -= 6.0
    assert pub.republish_if_stale(node, interval_s=5.0) is True
    assert len(node.publishers[0].sent) == 2


def test_arm_servo_descriptor_matches_enforced_sink_max_velocity(ros_stubs):
    """ControlSink enforces the exact max_velocity declared in build_descriptor(), including
    when `start` passes a new `arm_speed` while idle."""
    ros2 = _fake_ros2()
    plugin = arm_servo_mod.TianyiArmServoPlugin({"arm_speed": 0.5, "dry_run": True}, "tianyi", ros2)
    declared = plugin.dispatch("info", {})["control_interface"]["limits"]["max_velocity"]
    assert declared == [0.5] * 14
    assert list(plugin._descriptor.max_velocity) == declared

    # Start while idle with an explicit arm_speed override (regression for removed helper NameError)
    started = plugin.dispatch("start", {"input_topic": "/actucore/ik/cmd", "arm_speed": 0.4, "dry_run": True})
    assert started["state"] == "running"
    assert started["arm_speed"] == pytest.approx(0.4)
    assert list(plugin._descriptor.max_velocity) == [0.4] * 14
    assert plugin._sink._burst_velocity_window is True
    plugin.stop()


def test_live_resume_and_config_dry_run_false_require_fresh_safety_telemetry(ros_stubs):
    """Switching dry_run->False while running and resuming live mode must fail closed
    when `/arm/status` or `/power/board/key_status` is missing or stale."""
    ros2 = _fake_ros2()
    plugin = arm_servo_mod.TianyiArmServoPlugin({"arm_speed": 0.5, "dry_run": True}, "tianyi", ros2)
    assert plugin.dispatch("start", {"input_topic": "/actucore/ik/cmd"})["state"] == "running"

    # Without fresh domain-0 safety telemetry, toggling dry_run -> False MUST fail closed
    bad_live = plugin.dispatch("config", {"dry_run": False})
    assert bad_live["state"] == "error"
    assert plugin.dispatch("info", {})["dry_run"] is True

    # Feed fresh healthy status -> dry_run -> False succeeds
    arm_st = SimpleNamespace(status=[
        SimpleNamespace(name=mid, pos=0.0, error=0)
        for mid in list(range(11, 18)) + list(range(21, 28))
    ])
    pwr_ok = SimpleNamespace(
        is_estop=SimpleNamespace(data=False),
        is_remote_estop=SimpleNamespace(data=False),
        is_power_on=SimpleNamespace(data=True),
    )
    plugin._on_arm_status(arm_st)
    plugin._on_power_status(pwr_ok)
    ok_live = plugin.dispatch("config", {"dry_run": False})
    assert ok_live["status"] == "ok" and ok_live["dry_run"] is False

    # Pause, let power status expire -> resume MUST fail closed
    assert plugin.dispatch("pause", {})["state"] == "paused"
    plugin._power_status_mono -= arm_servo_mod.STATUS_MAX_AGE_S + 2.0
    bad_resume = plugin.dispatch("resume", {})
    assert bad_resume["state"] == "error"
    assert plugin.dispatch("info", {})["state"] == "paused"

    # Refresh power status -> resume succeeds
    plugin._on_power_status(pwr_ok)
    assert plugin.dispatch("resume", {})["state"] == "running"
    plugin.stop()


def test_arm_move_ctrl_owner_latched_and_released_by_arm_move_pos(monkeypatch, ros_stubs):
    """Bundle arbitration sets `_arm_owner` on `arm.move_ctrl`, keeps it across `arm.stop`,
    and clears it only on `arm.move_pos`."""
    import threading

    if "cv2" not in sys.modules:
        monkeypatch.setitem(sys.modules, "cv2", types.ModuleType("cv2"))
    ext_stub = types.ModuleType("ext_devices")
    ext_stub.DEFAULT_SENDER_PATH = ""
    ext_stub.DEFAULT_SENDER_PORT = 0
    ext_stub.probe_remote_host = lambda *a, **kw: None
    monkeypatch.setitem(sys.modules, "ext_devices", ext_stub)
    if "mcp" not in sys.modules:
        mcp_mod = types.ModuleType("mcp")
        mcp_server = types.ModuleType("mcp.server")
        mcp_fast = types.ModuleType("mcp.server.fastmcp")
        mcp_fast.FastMCP = object
        monkeypatch.setitem(sys.modules, "mcp", mcp_mod)
        monkeypatch.setitem(sys.modules, "mcp.server", mcp_server)
        monkeypatch.setitem(sys.modules, "mcp.server.fastmcp", mcp_fast)
    rclpy_ctx_mod = types.ModuleType("rclpy.context")
    rclpy_ctx_mod.Context = object
    monkeypatch.setitem(sys.modules, "rclpy.context", rclpy_ctx_mod)
    sys.modules["rclpy"].Context = object
    exec_mod = types.ModuleType("rclpy.executors")
    exec_mod.MultiThreadedExecutor = object
    monkeypatch.setitem(sys.modules, "rclpy.executors", exec_mod)
    bridge_stub = types.ModuleType("bridge_integration")
    bridge_stub.enable = lambda *a, **kw: None
    monkeypatch.setitem(sys.modules, "bridge_integration", bridge_stub)
    slam_stub = types.ModuleType("slamtec_client")
    slam_stub.SlamtecClient = object
    monkeypatch.setitem(sys.modules, "slamtec_client", slam_stub)
    for mod_name in ("fastapi", "uvicorn", "starlette", "starlette.applications", "starlette.routing", "starlette.responses"):
        if mod_name not in sys.modules:
            m = types.ModuleType(mod_name)
            m.FastAPI = object
            m.Starlette = object
            m.Route = object
            m.JSONResponse = object
            monkeypatch.setitem(sys.modules, mod_name, m)

    main_spec = importlib.util.spec_from_file_location("tianyi_main_arm_stop_release", TIANYI_DIR / "main.py")
    main_mod = importlib.util.module_from_spec(main_spec)
    main_spec.loader.exec_module(main_mod)

    class _FakeArm:
        PREFIX = "arm"
        def get_tool(self):
            return {"name": "arm", "type": "actuator"}
        def is_active(self):
            return False
        def dispatch(self, action, args):
            return {"state": "ok", "action": action}

    class _FakeArmGesture:
        PREFIX = "arm_gesture"
        def get_tool(self):
            return {"name": "arm_gesture", "type": "actuator"}
        def is_active(self):
            return False

    ros2 = _fake_ros2()
    bundle = object.__new__(main_mod.TianyiDeviceBundle)
    bundle._arm = _FakeArm()
    bundle._arm_gesture = _FakeArmGesture()
    bundle._arm_owner = ""
    bundle._arm_command_lock = threading.RLock()
    bundle._arm_servo = arm_servo_mod.TianyiArmServoPlugin(
        {"dry_run": True}, "tianyi", ros2, conflict=bundle._arm_motion_problem
    )
    bundle._servo = None
    bundle._eef_grasp = None
    bundle._hand = None
    bundle._hand_command_lock = threading.RLock()
    bundle._loco_servo = None
    bundle._plugins = [bundle._arm, bundle._arm_gesture, bundle._arm_servo]
    bundle._started_plugins = set(bundle._plugins)

    # arm.move_ctrl latches _arm_owner and blocks arm_servo.start
    assert bundle.dispatch("arm", {"action": "move_ctrl"})["state"] == "ok"
    assert bundle._arm_owner == "arm.move_ctrl"
    blocked = bundle.dispatch("arm_servo", {"action": "start", "input_topic": "/actucore/ik/cmd"})
    assert blocked["state"] == "error" and "arm.move_ctrl" in blocked["error"]

    # arm.stop does NOT switch motors out of force_position mode, so _arm_owner stays latched;
    # arm.move_pos returns motors to position control and allows arm_servo.start to succeed.
    assert bundle.dispatch("arm", {"action": "stop"})["state"] == "ok"
    assert bundle._arm_owner == "arm.move_ctrl"
    still_blocked = bundle.dispatch("arm_servo", {"action": "start", "input_topic": "/actucore/ik/cmd"})
    assert still_blocked["state"] == "error" and "arm.move_ctrl" in still_blocked["error"]

    assert bundle.dispatch("arm", {"action": "move_pos"})["state"] == "ok"
    assert bundle._arm_owner == ""
    started = bundle.dispatch("arm_servo", {"action": "start", "input_topic": "/actucore/ik/cmd"})
    assert started["state"] == "running"
    bundle._arm_servo.stop()


def test_eef_grasp_palm_pocket_calibration_and_height_aware_selection():
    """Verify official CAD C-mouth forward TCP `(0.058, 0, -0.125)`, `side` approach with
    10 deg tilt, 3D-extent width inference, and height/angled-aware grasp selection."""
    eef_spec = importlib.util.spec_from_file_location("tianyi_eef_geom_test", TIANYI_DIR / "eef_grasp.py")
    eef_mod = importlib.util.module_from_spec(eef_spec)
    eef_spec.loader.exec_module(eef_mod)

    prof = eef_mod.build_inspire_eef_profile()
    assert prof["tcp_offset"][:3] == pytest.approx([0.058, 0.0, -0.125])
    assert prof["finger_length_m"] == pytest.approx(0.075)
    assert prof["standoff_m"] == pytest.approx(0.12)
    assert prof["approach_mode"] == "side"
    assert prof["approach_tilt_rad"] == pytest.approx(0.17)
    assert prof["arms"]["arm_l"]["approach_mode"] == "side"
    assert prof["arms"]["arm_r"]["approach_mode"] == "side"
    assert prof["arms"]["arm_l"]["tcp_offset"][3:] == pytest.approx([0.0, 1.0, 0.0, 0.0])
    assert prof["arms"]["arm_r"]["tcp_offset"][3:] == pytest.approx([1.0, 0.0, 0.0, 0.0])

    # 1. Upright 6.2 cm object (3D PCA overrides noisy 11.15 cm 2D bbox) -> power grasp
    #    with open C-mouth preshape (`thumb_rot=75`) and axial insertion into C-mouth center
    upright_handoff = {
        "arm": "arm_l",
        "standoff_m": 0.12,
        "target_extent_m": [0.1115, 0.167],
        "approach_mode": "side",
        "approach_tilt_rad": 0.17,
        "object_geometry": {
            "extents_3d": [0.0649, 0.0591, 0.1874],
            "height_above_table_m": 0.2065,
            "lying_flat": False,
        },
    }
    plan_bottle = eef_mod.plan_grasp_alignment("auto", grasp_type="auto", handoff=upright_handoff)
    assert plan_bottle["side"] == "left"
    assert plan_bottle["object_width_m"] == pytest.approx(0.062, abs=0.001)
    assert plan_bottle["grasp_type"] == "power"
    assert plan_bottle["preshape_angles"] == [0, 0, 0, 0, 0, 75]
    assert plan_bottle["align_and_insert"]["insert_depth_m"] == pytest.approx(0.1417, abs=0.002)
    assert plan_bottle["align_and_insert"]["offset_tcp"] == [0.0, 0.0, 0.0]

    # 2. Wider 9.2 cm mug/box -> wide grasp with wider C-mouth (`thumb_rot=60`) and web backoff
    wide_plan = eef_mod.plan_grasp_alignment("left", grasp_type="auto", object_width_m=0.092)
    assert wide_plan["grasp_type"] == "wide"
    assert wide_plan["preshape_angles"] == [0, 0, 0, 0, 0, 60]
    assert wide_plan["align_and_insert"]["insert_depth_m"] < plan_bottle["align_and_insert"]["insert_depth_m"]

    # 3. Low/flat tabletop object (remote/mouse/pen, height 3.5 cm, angled approach) -> auto pinch!
    flat_handoff = {
        "arm": "arm_r",
        "standoff_m": 0.12,
        "target_extent_m": [0.055, 0.035],
        "approach_mode": "side",
        "approach_tilt_rad": 0.55,
        "object_geometry": {"height_above_table_m": 0.035, "lying_flat": True},
    }
    plan_flat = eef_mod.plan_grasp_alignment("auto", grasp_type="auto", handoff=flat_handoff)
    assert plan_flat["side"] == "right"
    assert plan_flat["grasp_type"] == "pinch"
    assert plan_flat["align_and_insert"]["insert_depth_m"] == pytest.approx(0.075, abs=0.001)
    assert plan_flat["align_and_insert"]["offset_tcp"][1] == pytest.approx(0.0)

    # 4. Wide flat object (8.5 cm wide, 3.5 cm tall) -> wide instead of pinch
    wide_flat_handoff = {
        "arm": "arm_r",
        "standoff_m": 0.16,
        "target_extent_m": [0.085, 0.035],
        "approach_mode": "side",
        "approach_tilt_rad": 0.55,
    }
    plan_wide_flat = eef_mod.plan_grasp_alignment("auto", grasp_type="auto", handoff=wide_flat_handoff)
    assert plan_wide_flat["grasp_type"] == "wide"


def test_eef_grasp_transient_error_not_cached_for_same_req_id():
    """Transient error acks must NOT wedge idempotent retries carrying the same req_id."""
    eef_spec = importlib.util.spec_from_file_location("tianyi_eef_retry_test", TIANYI_DIR / "eef_grasp.py")
    eef_mod = importlib.util.module_from_spec(eef_spec)
    eef_spec.loader.exec_module(eef_mod)
    attempts = {"n": 0}

    def _flaky_exec(op, args):
        attempts["n"] += 1
        if attempts["n"] == 1:
            return {"state": "error", "error": "servo (26-DoF) reserves arms and hands"}
        return {"state": "moving", "side": "left", "held": True, "hand_locked": True, "held_sides": ["left"]}

    card = eef_mod.TianyiEefGraspPlugin({}, "robot", ros2=None, command_executor=_flaky_exec)
    published = []
    card._publish_grasp_state = lambda ack: published.append(ack)

    # First attempt fails transiently -> error published, NOT cached under _completed_acks
    ack1 = card._handle_grasp_cmd("req-retry-1", "grasp", {"side": "left"})
    assert ack1["status"] == "error"
    assert "req-retry-1" not in card._completed_acks
    assert "req-retry-1" not in card._in_flight_req_ids

    # Retrying with the exact same req_id re-executes and succeeds, then caches terminal done ack
    ack2 = card._handle_grasp_cmd("req-retry-1", "grasp", {"side": "left"})
    assert ack2["status"] == "done"
    assert attempts["n"] == 2
    assert "req-retry-1" in card._completed_acks

    # Even if a retry arrives > 5 s later carrying the original stamp_ms, the cached done ack
    # must replay (instead of falsely emitting a stale error and aborting armnavi.pick)!
    import json as _json
    import time as _time

    published.clear()
    old_stamp_ms = int(_time.time() * 1000) - 8000
    card._on_grasp_cmd_msg(
        types.SimpleNamespace(
            data=_json.dumps({
                "schema": "motus.grasp/1",
                "req_id": "req-retry-1",
                "op": "grasp",
                "side": "left",
                "stamp_ms": old_stamp_ms,
            })
        )
    )
    assert len(published) == 1 and published[0]["status"] == "done"
    assert attempts["n"] == 2


def test_bundle_and_bridged_grasp_cmd_no_abba_deadlock():
    """Concurrent bundle MCP `eef_grasp` call and bridged `_handle_grasp_cmd` (whose
    `_command_executor` re-enters `bundle.dispatch`) must NEVER ABBA-deadlock."""
    import threading

    eef_spec = importlib.util.spec_from_file_location("tianyi_eef_lock_test", TIANYI_DIR / "eef_grasp.py")
    eef_mod = importlib.util.module_from_spec(eef_spec)
    eef_spec.loader.exec_module(eef_mod)

    bundle_hand_lock = threading.RLock()
    entered_first = threading.Event()
    release_first = threading.Event()
    order = []

    def _bundle_dispatch(op, args):
        with bundle_hand_lock:
            return card.dispatch(op, args)

    card = eef_mod.TianyiEefGraspPlugin(
        {"stage_delay_s": 0.0, "feedback_wait_s": 0.0},
        "robot",
        ros2=None,
        command_executor=_bundle_dispatch,
    )
    card._started = True
    card._publish_grasp_state = lambda ack: None

    def _slow_send(side, angles):
        if not entered_first.is_set():
            entered_first.set()
            release_first.wait(1.0)
        order.append((side, list(angles)))
        return {"state": "moving", "side": side, "angles": list(angles)}

    card._send_angles = _slow_send

    results = {}

    def _t_bridged():
        results["bridged"] = card._handle_grasp_cmd("req-lock-1", "prepare_grasp", {"side": "left"})

    def _t_mcp():
        assert entered_first.wait(1.0)
        # Re-enter bundle lock while bridged op is in flight — previously ABBA-deadlocked!
        release_first.set()
        results["mcp"] = _bundle_dispatch("release", {"side": "left"})

    t1 = threading.Thread(target=_t_bridged, daemon=True)
    t2 = threading.Thread(target=_t_mcp, daemon=True)
    t1.start()
    t2.start()
    t1.join(timeout=2.0)
    t2.join(timeout=2.0)
    assert not t1.is_alive() and not t2.is_alive(), "ABBA deadlock detected!"
    assert results["bridged"]["status"] == "done"
    assert results["mcp"]["released"] is True


def test_arm_servo_failed_start_restores_dry_run_and_speed(monkeypatch, ros_stubs):
    """If `_open()` fails during `start`, `dry_run` and `arm_speed` must roll back cleanly."""
    ros2 = _fake_ros2()
    card = arm_servo_mod.TianyiArmServoPlugin({"dry_run": True, "arm_speed": 0.5}, "tianyi", ros2)

    def _boom(topic):
        raise RuntimeError("simulated DDS failure")

    monkeypatch.setattr(card, "_open", _boom)
    res = card.dispatch("start", {"input_topic": "/actucore/ik/cmd", "dry_run": False, "arm_speed": 1.0})
    assert res["state"] == "error"
    assert card._dry_run is True
    assert card._arm_speed == pytest.approx(0.5)
    assert card._descriptor.max_velocity[0] == pytest.approx(0.5)


def test_bundle_blocks_arm_gesture_salute_on_salute_side_when_holding(monkeypatch, ros_stubs):
    """`arm_gesture.salute(salute_side='left', side='right')` moves the left arm/hand and
    must be blocked when `eef_grasp` is holding an object in the left hand."""
    import threading

    if "cv2" not in sys.modules:
        monkeypatch.setitem(sys.modules, "cv2", types.ModuleType("cv2"))
    # Stub heavy optional imports just like `test_arm_move_ctrl_owner_latched_and_released_by_arm_stop`
    for mod_name in ("ext_devices", "bridge_integration", "slamtec_client", "fastapi", "uvicorn",
                     "starlette", "starlette.applications", "starlette.routing", "starlette.responses"):
        if mod_name not in sys.modules:
            m = types.ModuleType(mod_name)
            m.DEFAULT_SENDER_PATH = ""
            m.DEFAULT_SENDER_PORT = 0
            m.probe_remote_host = lambda *a, **kw: None
            m.enable = lambda *a, **kw: None
            m.SlamtecClient = object
            m.FastAPI = object
            m.Starlette = object
            m.Route = object
            m.JSONResponse = object
            monkeypatch.setitem(sys.modules, mod_name, m)
    if "mcp" not in sys.modules:
        mcp_mod = types.ModuleType("mcp")
        mcp_server = types.ModuleType("mcp.server")
        mcp_fast = types.ModuleType("mcp.server.fastmcp")
        mcp_fast.FastMCP = object
        monkeypatch.setitem(sys.modules, "mcp", mcp_mod)
        monkeypatch.setitem(sys.modules, "mcp.server", mcp_server)
        monkeypatch.setitem(sys.modules, "mcp.server.fastmcp", mcp_fast)
    rclpy_ctx_mod = types.ModuleType("rclpy.context")
    rclpy_ctx_mod.Context = object
    monkeypatch.setitem(sys.modules, "rclpy.context", rclpy_ctx_mod)
    sys.modules["rclpy"].Context = object
    exec_mod = types.ModuleType("rclpy.executors")
    exec_mod.MultiThreadedExecutor = object
    monkeypatch.setitem(sys.modules, "rclpy.executors", exec_mod)

    main_spec = importlib.util.spec_from_file_location("tianyi_main_salute_guard", TIANYI_DIR / "main.py")
    main_mod = importlib.util.module_from_spec(main_spec)
    main_spec.loader.exec_module(main_mod)
    eef_spec = importlib.util.spec_from_file_location("tianyi_eef_salute_guard", TIANYI_DIR / "eef_grasp.py")
    eef_mod = importlib.util.module_from_spec(eef_spec)
    eef_spec.loader.exec_module(eef_mod)

    class _FakeArmGesture:
        PREFIX = "arm_gesture"
        def get_tool(self):
            return {"name": "arm_gesture", "type": "actuator"}
        def is_active(self):
            return False
        def dispatch(self, action, args):
            return {"state": "ok", "action": action}

    bundle = object.__new__(main_mod.TianyiDeviceBundle)
    bundle._arm = None
    bundle._arm_gesture = _FakeArmGesture()
    bundle._arm_owner = ""
    bundle._arm_command_lock = threading.RLock()
    bundle._arm_servo = None
    bundle._servo = None
    bundle._eef_grasp = eef_mod.TianyiEefGraspPlugin({}, "tianyi", ros2=None)
    bundle._eef_grasp._holding_sides.add("left")
    bundle._hand = None
    bundle._hand_command_lock = threading.RLock()
    bundle._loco_servo = None
    bundle._plugins = [bundle._arm_gesture, bundle._eef_grasp]
    bundle._started_plugins = set(bundle._plugins)

    blocked = bundle.dispatch("arm_gesture", {"action": "salute", "salute_side": "left", "side": "right"})
    assert blocked["state"] == "error" and blocked.get("owner") == "eef_grasp"
    allowed = bundle.dispatch("arm_gesture", {"action": "salute", "salute_side": "right"})
    assert allowed["state"] == "ok"


def test_arm_servo_accepts_single_arm_motion_while_idle_arm_rests_at_natural_roll(ros_stubs):
    """Tianyi 2.0's natural resting pose has left_shoulder_roll ≈ -5.5 deg and
    right_shoulder_roll ≈ +5.5 deg. Commanding one arm while the idle arm holds its
    resting angle (plus encoder jitter) must apply cleanly with zero rejects."""
    ros2 = _fake_ros2()
    plugin = arm_servo_mod.TianyiArmServoPlugin({"arm_speed": 0.5, "dry_run": True}, "tianyi", ros2)
    # Seed measured resting pose on BOTH arms (motor 12 = -5.49 deg, motor 22 = +5.45 deg)
    measured = [0.0] * 14
    measured[1] = math.radians(-5.49)
    measured[8] = math.radians(5.45)
    with plugin._fb_lock:
        for idx, val in enumerate(measured[:7]):
            plugin._arm_pos[11 + idx] = val
        for idx, val in enumerate(measured[7:]):
            plugin._arm_pos[21 + idx] = val
        plugin._arm_status_mono = time.monotonic()

    start_res = plugin.dispatch("start", {"input_topic": "/actucore/ik/cmd", "dry_run": True})
    assert start_res["state"] == "running"
    assert plugin._urdf_timer is not None

    # Move left arm while idle right arm holds +5.45 deg with tiny encoder jitter
    now_ms = int(time.time() * 1000)
    for seq in range(1, 15):
        target = list(measured)
        target[1] = math.radians(5.0)
        target[8] = math.radians(5.45) + (0.00003 if seq % 2 else -0.00002)
        msg_obj = SimpleNamespace(data=json.dumps({
            "schema": "motus.control/1",
            "seq": seq,
            "mode": "joint_position",
            "dof": 14,
            "values": target,
            "source": "actucore:ik",
            "stamp_ms": now_ms + seq * 34,
            "obs_stamp_ms": now_ms + seq * 34,
            "ttl_ms": 200,
            "priority": 50,
        }))
        plugin._on_message(msg_obj)
        time.sleep(0.036)
    assert plugin._last_values is not None
    assert plugin._last_values[1] > math.radians(-2.0)
    assert len(plugin._rejects) == 0
    plugin.stop()
    assert plugin._urdf_timer is None


def test_publish_arms_failure_is_throttled_and_not_printed_per_frame(ros_stubs, capsys):
    """A persistent `/arm/cmd_pos` publish failure must NOT spam container stdout at 30-50 Hz."""
    ros2 = _fake_ros2()
    plugin = arm_servo_mod.TianyiArmServoPlugin({"arm_speed": 0.5, "dry_run": False}, "tianyi", ros2)

    class _BrokenPub:
        def publish(self, msg):
            raise RuntimeError("dds handle closed")

    plugin._arm_pub = _BrokenPub()
    capsys.readouterr()
    for _ in range(50):
        assert plugin._publish_arms([0.0] * 7, [0.0] * 7, arm_speed=0.5) is False
    out = capsys.readouterr().out
    assert out.count("/arm/cmd_pos publish failed") == 1


def test_eef_grasp_stop_does_not_strand_req_id_across_restart(ros_stubs):
    """Stopping `eef_grasp` while a bridged `control/grasp` command is queued/active must
    clear `_in_flight_req_ids` so retrying the same `req_id` after restart succeeds."""
    import importlib.util

    spec = importlib.util.spec_from_file_location("tianyi_eef_stop_race", TIANYI_DIR / "eef_grasp.py")
    eef_mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(eef_mod)

    ros2 = _fake_ros2()
    plugin = eef_mod.TianyiEefGraspPlugin({"stage_delay_s": 0.0, "feedback_wait_s": 0.0}, "tianyi", ros2)
    acks = []
    plugin._publish_grasp_state = lambda ack: acks.append(ack)
    plugin.start()
    plugin.stop()

    # Message arriving while stopped must NOT strand req_id in `_in_flight_req_ids`
    now_ms = int(time.time() * 1000)
    msg = SimpleNamespace(data=json.dumps({
        "schema": "motus.grasp/1",
        "req_id": "req-restart-1",
        "op": "release",
        "side": "left",
        "stamp_ms": now_ms,
    }))
    plugin._on_grasp_cmd_msg(msg)
    assert "req-restart-1" not in plugin._in_flight_req_ids

    # Restart and retry the exact same req_id -> MUST execute and emit terminal ack!
    plugin.start()
    plugin._on_grasp_cmd_msg(msg)
    deadline = time.monotonic() + 2.0
    while not acks and time.monotonic() < deadline:
        time.sleep(0.02)
    assert len(acks) == 1 and acks[0]["req_id"] == "req-restart-1"
    plugin.stop()


def test_eef_grasp_release_and_stop_preempt_blocking_grasp_wait(ros_stubs, monkeypatch):
    """`release` and `stop` (direct and through `TianyiDeviceBundle.dispatch`) must preempt
    a blocking `grasp(wait_s=2.0)` in < 0.35 s rather than queueing behind the full sleep."""
    import importlib.util
    import threading

    for mod_name in ("cv2", "ext_devices", "bridge_integration", "slamtec_client", "fastapi", "uvicorn", "starlette", "starlette.applications", "starlette.routing", "starlette.responses"):
        if mod_name not in sys.modules:
            m = types.ModuleType(mod_name)
            m.DEFAULT_SENDER_PATH = ""
            m.DEFAULT_SENDER_PORT = 0
            m.probe_remote_host = lambda *a, **kw: None
            m.enable = lambda *a, **kw: None
            m.SlamtecClient = object
            m.FastAPI = m.Starlette = m.Route = m.JSONResponse = object
            monkeypatch.setitem(sys.modules, mod_name, m)
    if "mcp" not in sys.modules:
        mcp_mod = types.ModuleType("mcp")
        mcp_server = types.ModuleType("mcp.server")
        mcp_fast = types.ModuleType("mcp.server.fastmcp")
        mcp_fast.FastMCP = object
        monkeypatch.setitem(sys.modules, "mcp", mcp_mod)
        monkeypatch.setitem(sys.modules, "mcp.server", mcp_server)
        monkeypatch.setitem(sys.modules, "mcp.server.fastmcp", mcp_fast)
    rclpy_ctx_mod = types.ModuleType("rclpy.context")
    rclpy_ctx_mod.Context = object
    monkeypatch.setitem(sys.modules, "rclpy.context", rclpy_ctx_mod)
    sys.modules["rclpy"].Context = object
    exec_mod = types.ModuleType("rclpy.executors")
    exec_mod.MultiThreadedExecutor = object
    monkeypatch.setitem(sys.modules, "rclpy.executors", exec_mod)

    spec = importlib.util.spec_from_file_location("tianyi_eef_preempt", TIANYI_DIR / "eef_grasp.py")
    eef_mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(eef_mod)
    main_spec = importlib.util.spec_from_file_location("tianyi_main_preempt", TIANYI_DIR / "main.py")
    main_mod = importlib.util.module_from_spec(main_spec)
    main_spec.loader.exec_module(main_mod)

    ros2 = _fake_ros2()
    plugin = eef_mod.TianyiEefGraspPlugin(
        {"stage_delay_s": 0.0, "feedback_wait_s": 2.0}, "tianyi", ros2
    )
    plugin.start()
    assert plugin.dispatch("info", {})["state"] == "ready"

    bundle = main_mod.TianyiDeviceBundle.__new__(main_mod.TianyiDeviceBundle)
    bundle._hand_command_lock = threading.RLock()
    bundle._arm_command_lock = threading.RLock()
    bundle._base_command_lock = threading.RLock()
    bundle._head_command_lock = threading.RLock()
    bundle._eef_grasp = plugin
    bundle._hand = None
    bundle._servo = None
    bundle._arm_servo = None
    bundle._arm = None
    bundle._arm_gesture = None
    bundle._loco_servo = None
    bundle._head_servo = None
    bundle._plugins = [plugin]
    bundle._dispatch = lambda name, args: plugin.dispatch(args.get("action"), args)

    grasp_res: dict = {}
    t_grasp = threading.Thread(
        target=lambda: grasp_res.update(
            bundle.dispatch("eef_grasp", {"action": "grasp", "side": "left", "wait_s": 2.0})
        )
    )
    t_grasp.start()
    time.sleep(0.06)

    t0 = time.monotonic()
    rel_res = bundle.dispatch("eef_grasp", {"action": "release", "side": "left"})
    elapsed = time.monotonic() - t0
    t_grasp.join(timeout=1.0)
    assert not t_grasp.is_alive()
    assert elapsed < 0.35, f"release blocked for {elapsed:.2f}s behind grasp sleep"
    assert grasp_res.get("interrupted") is True
    assert rel_res.get("mode") == "release"

    # Also verify an interrupted `control/grasp` command is mapped to `status: "error"`
    # and NOT cached in `_completed_acks` (so `armnavi` never retreats on an empty hand).
    plugin._command_executor = lambda op, a: {"state": "interrupted", "interrupted": True, "side": "left", "held": None}
    ack_int = plugin._handle_grasp_cmd("req-int-1", "grasp", {"side": "left"})
    assert ack_int["status"] == "error"
    assert ack_int["error"]
    assert "req-int-1" not in plugin._completed_acks

    # Also verify `arm_servo.info()` exposes `effective_max_arm_speed` reflecting burst headroom
    arm_plugin = arm_servo_mod.TianyiArmServoPlugin({"arm_speed": 0.5, "burst_jitter_slack_ticks": 0.6}, "tianyi", ros2)
    info = arm_plugin.dispatch("info", {})
    assert info["arm_speed"] == pytest.approx(0.5)
    assert info["effective_max_arm_speed"] == pytest.approx(0.65)
    plugin.stop()





