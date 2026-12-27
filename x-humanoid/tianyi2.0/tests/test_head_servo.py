"""Unit tests for Tianyi 2.0 `head_servo` continuous angular-velocity card."""

from __future__ import annotations

import json
import math
import sys
import types
from pathlib import Path

import pytest

DRIVER = Path(__file__).resolve().parents[1]
REPO = DRIVER.parents[1]
for p in (str(REPO), str(DRIVER)):
    if p not in sys.path:
        sys.path.insert(0, p)

import test_camera_lifecycle  # noqa: E402
sys.modules.setdefault("device", test_camera_lifecycle.device)
import head_servo as HS  # noqa: E402
from common.control import ControlSink, Verdict  # noqa: E402


def _install_fake_bodyctrl(monkeypatch):
    published = []

    class SetMotorPosition:
        def __init__(self):
            self.name = 0
            self.pos = 0.0
            self.spd = 0.0
            self.cur = 0.0

    class CmdSetMotorPosition:
        def __init__(self):
            self.cmds = []

    class FakePub:
        def publish(self, msg):
            published.append(msg)

    pkg = types.ModuleType("bodyctrl_msgs")
    msg_mod = types.ModuleType("bodyctrl_msgs.msg")
    msg_mod.SetMotorPosition = SetMotorPosition
    msg_mod.CmdSetMotorPosition = CmdSetMotorPosition
    pkg.msg = msg_mod
    monkeypatch.setitem(sys.modules, "bodyctrl_msgs", pkg)
    monkeypatch.setitem(sys.modules, "bodyctrl_msgs.msg", msg_mod)
    return FakePub(), published


def _motor(mid, pos=0.0, speed=0.0, current=0.0, error=0):
    return types.SimpleNamespace(
        name=mid, pos=pos, speed=speed, current=current, error=error)


def _status_msg(roll=0.0, pitch=0.0, yaw=0.0, error=0):
    return types.SimpleNamespace(status=[
        _motor(1, pos=roll, error=error),
        _motor(2, pos=pitch, error=error),
        _motor(3, pos=yaw, error=error),
    ])


def _power_msg(estop=False, remote_estop=False, power_on=True):
    return types.SimpleNamespace(
        is_estop=types.SimpleNamespace(data=estop),
        is_remote_estop=types.SimpleNamespace(data=remote_estop),
        is_power_on=types.SimpleNamespace(data=power_on),
    )


def _twist_msg(wy, wz, seq=1, now_ms=None, vx=0.0):
    import time as _time
    ts = int(_time.time() * 1000) if now_ms is None else now_ms
    return {
        "schema": "motus.control/1",
        "seq": seq,
        "stamp_ms": ts,
        "obs_stamp_ms": ts,
        "ttl_ms": 200,
        "priority": 50,
        # Navi._step_head (port 2). Remapped port 0 is tested separately.
        "source": "mcp__actucore__navi_head",
        "mode": "twist",
        "dof": 6,
        "values": [vx, 0.0, 0.0, 0.0, wy, wz],
    }


TEST_INPUT_TOPIC = "/actucore/navi/head_cmd"


def _make_plugin(**cfg):
    return HS.HeadServoPlugin(cfg, "nvidia_desktop", ros2=types.SimpleNamespace())


def _advance_wall(monkeypatch):
    """Generate the next command strictly after a session transition."""
    now = HS.time.time() + .01
    monkeypatch.setattr(HS.time, "time", lambda: now)


def test_descriptor_and_tool_contract():
    plugin = _make_plugin()
    assert plugin.PREFIX == "head_servo"
    assert not hasattr(HS, "INPUT_TOPIC")
    tool = plugin.get_tool()
    assert tool["name"] == "head_servo"
    assert tool["inputSchema"]["x-resource"] == ["head"]
    assert "default" not in tool["inputSchema"]["properties"]["input_topic"]
    # LLM-callable x-action-params must not expose start/stop/config (which could
    # remotely flip dry_run=False or detach canvas-wired input_topic).
    assert set(tool["inputSchema"]["x-action-params"]) == {"pause", "resume", "info"}
    assert {"start", "stop", "pause", "resume", "info", "config"} == set(
        tool["inputSchema"]["properties"]["action"]["enum"]
    )
    assert tool["topic_in"][0]["format"] == "control/head_velocity"
    idle_info = plugin._info()
    assert idle_info["topic_in"] == [{"format": "control/head_velocity"}]

    desc = plugin._info()["control_interface"]
    assert desc["control_interface"] == "motus.control/1"
    assert desc["mode"] == "twist"
    assert desc["dof"] == 6
    assert desc["limits"]["lower"][:4] == [0.0, 0.0, 0.0, 0.0]
    assert desc["limits"]["upper"][:4] == [0.0, 0.0, 0.0, 0.0]
    assert desc["limits"]["upper"][4] == pytest.approx(HS.DEFAULT_MAX_WY)
    assert desc["limits"]["upper"][5] == pytest.approx(HS.DEFAULT_MAX_WZ)
    limits_deg = plugin._info()["limits_deg"]
    assert limits_deg["pitch"] == [HS.DEFAULT_PITCH_MIN_DEG, HS.DEFAULT_PITCH_MAX_DEG]
    assert limits_deg["yaw"] == [HS.DEFAULT_YAW_MIN_DEG, HS.DEFAULT_YAW_MAX_DEG]


def test_start_requires_input_topic_and_accepts_input_topics(monkeypatch):
    plugin = _make_plugin(dry_run=True)
    opened = []
    monkeypatch.setattr(plugin, "_open_ros", lambda topic: opened.append(topic))
    monkeypatch.setattr(plugin, "_start_watchdog", lambda: None)

    for bad_args in (
        {},
        {"input_topic": ""},
        {"input_topic": "   "},
        {"input_topic": "relative/topic"},
        {"input_topics": []},
    ):
        res = plugin.dispatch("start", bad_args)
        assert res["state"] == "error"
        assert "input_topic" in res["error"]
    assert opened == []
    assert not plugin.reserves_head()

    started = plugin.dispatch("start", {"input_topics": [TEST_INPUT_TOPIC]})
    assert started["state"] == "running"
    assert opened == [TEST_INPUT_TOPIC]
    assert started["input_topic"] == TEST_INPUT_TOPIC
    assert started["topic_in"] == [{"topic": TEST_INPUT_TOPIC, "format": "control/head_velocity"}]
    assert plugin.dispatch("stop", {})["state"] == "idle"
    assert plugin._info()["topic_in"] == [{"format": "control/head_velocity"}]


@pytest.mark.parametrize("args", [
    {"input_topic": "/actucore/navi/cmd"},
    {"input_topics": ["/robot/navi/cmd"]},
    {"input_topics": ["/actucore/navi/cmd", TEST_INPUT_TOPIC]},
    {"input_topics": [TEST_INPUT_TOPIC, "/actucore/navi/cmd"]},
    {"input_topic": TEST_INPUT_TOPIC, "input_topics": ["/actucore/navi/cmd"]},
    {"input_topic": "/actucore/navi/cmd", "input_topics": [TEST_INPUT_TOPIC]},
    {"input_topic": TEST_INPUT_TOPIC, "input_topics": []},
    {"input_topic": None, "input_topics": [TEST_INPUT_TOPIC]},
    {"input_topic": TEST_INPUT_TOPIC, "input_topics": TEST_INPUT_TOPIC},
])
def test_head_rejects_miswiring_before_subscription_or_worker_spawn(monkeypatch, args):
    plugin = _make_plugin()
    _, facade, spawned = _make_fake_process_facade(monkeypatch)
    opened = []
    monkeypatch.setattr(plugin, "_open_ros", opened.append)
    monkeypatch.setattr(plugin, "_start_watchdog", lambda: None)
    for card in (plugin, facade):
        result = card.dispatch("start", dict(args, dry_run=False))
        assert result["state"] == "error" and "input_topic" in result["error"]
        assert card.dispatch("info", {})["dry_run"] and not card.reserves_head()
    assert opened == spawned == []


@pytest.mark.parametrize("extra", [
    {"source": "mcp__actucore__navi"},
    {"source": "mcp__actucore__navi", "format": "control/head_velocity"},
    {"source": "mcp__actucore__navi", "resource": "head"},
    {"source": "mcp__actucore__navi", "control_interface": {
        "format": "control/head_velocity", "resource": "head"}},
    {"source": "mcp__actucore__navi", "format": "control/head_velocity", "resource": "head",
     "control_interface": {"groups": [{"resource": "head"}, {"resource": "base"}]}},
    {"format": "control/velocity"},
    {"format": "control/head_velocity", "control_interface": {"format": "control/velocity"}},
    {"control_interface": {"groups": [{"format": "control/velocity"}]}},
    {"control_interface": {"dof": 2}},
    {"control_interface": {"mode": "joint_position"}},
    {"control_interface": {"joint_names": ["wz", "wy"]}},
    {"units": {"angular": "deg/s"}},
    {"control_interface": {"units": {"time": "ms"}}},
    {"groups": [{"frame": "base_link"}]},
    {"groups": [{"frame": "head_link", "frame_id": "base_link"}]},
    {"source": "mcp__actucore__navi", "control_interface": {"frame": "base_link"}},
    {"source": "custom", "control_interface": {"groups": [{"resource": "base"}]}},
    {"control_interface": {"groups": [{"resource": "head"}, {"resource": "base"}]}},
    {"control_interface": {"frame": "base_link"}},
    {"control_interface": {"frame": "head_link", "frame_id": "base_link"}},
    {"frame": "head_link", "frame_id": "base_link"},
    {"frame": "base_link", "control_interface": {"frame": "head_link"}},
    {"resource": "base"},
    {"control_interface": None},
    {"control_interface": {"groups": [None]}},
])
def test_head_blocks_chassis_yaw_before_arbitration_or_motor_publish(monkeypatch, extra):
    plugin = _make_plugin(dry_run=False)
    plugin._cmd_pub, writes = _install_fake_bodyctrl(monkeypatch)
    monkeypatch.setattr(plugin, "_open_ros", lambda _topic: None)
    monkeypatch.setattr(plugin, "_start_watchdog", lambda: None)
    topic = "/custom/velocity"
    assert plugin.dispatch("start", {"input_topic": topic, "input_topics": [topic]})["state"] == "running"
    _advance_wall(monkeypatch)
    plugin._on_head_status(_status_msg())
    plugin._on_power_status(_power_msg())
    msg = _twist_msg(0.0, 0.2)
    plugin._on_message(types.SimpleNamespace(data=json.dumps(dict(msg, **extra))))
    assert plugin._last["verdict"] == "REJECTED" and plugin._last["reason"]
    assert plugin._counts["rejected"] == 1 and plugin._counts["accepted"] == 0
    assert not writes and plugin._sink.stats()["holder"] is None

    for seq, source in enumerate(("mcp__actucore__navi_head", "custom"), 1):
        good = dict(msg, seq=seq, source=source)
        if seq == 1:
            good["control_interface"] = HS.build_descriptor()
        plugin._on_message(types.SimpleNamespace(data=json.dumps(good)))
        assert len(writes) == seq and writes[-1].cmds[2].pos > 0
    plugin.stop()


def test_control_sink_rejects_linear_vx_and_accepts_wy_wz():
    plugin = _make_plugin(dry_run=True)
    plugin._on_head_status(_status_msg())
    plugin._on_power_status(_power_msg())
    sink = ControlSink(plugin._parsed_descriptor, plugin._apply,
                       on_watchdog=plugin._hold, on_abort=plugin._hold)

    bad = sink.submit(_twist_msg(0.0, 0.0, seq=1, vx=0.2))
    assert bad.verdict is Verdict.REJECTED

    ok = sink.submit(_twist_msg(0.2, -0.3, seq=2))
    assert ok.applied
    assert plugin._counts["dry_run_commands"] == 1


def test_velocity_integration_publishes_clamped_head_positions(monkeypatch):
    pub, published = _install_fake_bodyctrl(monkeypatch)
    now = [100.0]
    monkeypatch.setattr(HS.time, "monotonic", lambda: now[0])

    plugin = _make_plugin(dry_run=False, expected_hz=10.0, max_lead_deg=8.0)
    plugin._cmd_pub = pub
    plugin._on_head_status(_status_msg(roll=0.0, pitch=0.0, yaw=0.0))
    plugin._on_power_status(_power_msg())

    # Apply wy=+0.5 rad/s (pitch down), wz=-0.8 rad/s (yaw right) for dt=0.1s.
    plugin._apply([0.0, 0.0, 0.0, 0.0, 0.5, -0.8])
    assert len(published) == 1
    by_id = {c.name: c for c in published[-1].cmds}
    assert by_id[2].pos == pytest.approx(0.05, abs=1e-4)
    assert by_id[3].pos == pytest.approx(-0.08, abs=1e-4)
    assert by_id[2].cur == pytest.approx(5.0)

    # Keep commanding while actual head stays at 0 -> lead clamp caps at 8 deg.
    for _ in range(10):
        now[0] += 0.1
        plugin._on_head_status(_status_msg(roll=0.0, pitch=0.0, yaw=0.0))
        plugin._on_power_status(_power_msg())
        plugin._apply([0.0, 0.0, 0.0, 0.0, 0.5, -0.8])
    by_id = {c.name: c for c in published[-1].cmds}
    max_lead = math.radians(8.0)
    assert by_id[2].pos == pytest.approx(max_lead, abs=1e-4)
    assert by_id[3].pos == pytest.approx(-max_lead, abs=1e-4)

    # First explicit zero after motion publishes one feedback-anchored brake
    # hold at actual (0, 0) so firmware stops chasing the 8-deg lead target;
    # subsequent zero keepalives stay silent.
    count_before = len(published)
    now[0] += 0.1
    plugin._apply([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    assert len(published) == count_before + 1
    by_id = {c.name: c for c in published[-1].cmds}
    assert by_id[2].pos == pytest.approx(0.0)
    assert by_id[3].pos == pytest.approx(0.0)
    assert plugin._target_rad[2] == pytest.approx(0.0)
    assert plugin._target_rad[3] == pytest.approx(0.0)

    now[0] += 0.1
    plugin._apply([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    assert len(published) == count_before + 1


def test_soft_limits_clamp_pitch_and_yaw(monkeypatch):
    pub, published = _install_fake_bodyctrl(monkeypatch)
    now = [100.0]
    monkeypatch.setattr(HS.time, "monotonic", lambda: now[0])

    plugin = _make_plugin(
        dry_run=False, expected_hz=10.0,
        pitch_min_deg=-10.0, pitch_max_deg=10.0,
        yaw_min_deg=-30.0, yaw_max_deg=30.0,
        max_lead_deg=20.0,
    )
    plugin._cmd_pub = pub
    plugin._on_head_status(_status_msg(pitch=math.radians(9.5), yaw=math.radians(29.5)))
    plugin._on_power_status(_power_msg())

    plugin._apply([0.0, 0.0, 0.0, 0.0, 0.6, 1.0])
    by_id = {c.name: c for c in published[-1].cmds}
    assert by_id[2].pos == pytest.approx(math.radians(10.0), abs=1e-4)
    assert by_id[3].pos == pytest.approx(math.radians(30.0), abs=1e-4)


def test_safety_blocks_on_estop_motor_fault_or_stale_status(monkeypatch):
    pub, published = _install_fake_bodyctrl(monkeypatch)
    now = [100.0]
    monkeypatch.setattr(HS.time, "monotonic", lambda: now[0])

    plugin = _make_plugin(dry_run=False)
    plugin._cmd_pub = pub

    # No power status yet -> blocked.
    plugin._apply([0.0, 0.0, 0.0, 0.0, 0.2, 0.2])
    assert len(published) == 0
    assert HS.POWER_STATUS_TOPIC in plugin._last_error

    # Power status ok, but no /head/status yet -> blocked.
    plugin._on_power_status(_power_msg())
    plugin._apply([0.0, 0.0, 0.0, 0.0, 0.2, 0.2])
    assert len(published) == 0
    assert "fresh /head/status" in plugin._last_error

    # Motor fault -> blocked.
    plugin._on_head_status(_status_msg(error=7))
    plugin._apply([0.0, 0.0, 0.0, 0.0, 0.2, 0.2])
    assert len(published) == 0
    assert "fault" in plugin._last_error

    # Estop active -> blocked even with clean motor status.
    plugin._on_head_status(_status_msg(error=0))
    plugin._on_power_status(_power_msg(estop=True))
    plugin._apply([0.0, 0.0, 0.0, 0.0, 0.2, 0.2])
    assert len(published) == 0
    assert "emergency stop" in plugin._last_error

    # Healthy power + head status -> motion permitted.
    plugin._on_power_status(_power_msg(estop=False, power_on=True))
    plugin._apply([0.0, 0.0, 0.0, 0.0, 0.2, 0.2])
    assert len(published) == 1

    # Power status goes stale while /head/status stays fresh -> must block again.
    now[0] += HS.STATUS_MAX_AGE_S + 0.5
    plugin._on_head_status(_status_msg(error=0, yaw=0.03))
    plugin._apply([0.0, 0.0, 0.0, 0.0, 0.2, 0.2])
    assert len(published) == 1
    assert plugin._last["verdict"] == "BLOCKED"
    assert HS.POWER_STATUS_TOPIC in plugin._last["reason"]


def test_config_validation_rejects_invalid_limits():
    plugin = _make_plugin()
    res = plugin.dispatch("config", {"pitch_max_deg": 40.0})
    assert res["state"] == "error"
    res2 = plugin.dispatch("config", {"dry_run": "yes"})
    assert res2["state"] == "error"
    res3 = plugin.dispatch("config", {"dry_run": False, "max_wy": 0.8})
    assert res3["state"] == "idle"
    assert res3["dry_run"] is False
    assert res3["control_interface"]["limits"]["upper"][4] == pytest.approx(0.8)


def test_info_never_sets_top_level_error_and_clears_last_error_on_recovery(monkeypatch):
    pub, published = _install_fake_bodyctrl(monkeypatch)
    now = [100.0]
    monkeypatch.setattr(HS.time, "monotonic", lambda: now[0])

    assert HS.POWER_STATUS_TOPIC == "/power/board/key_status"
    plugin = _make_plugin(dry_run=False)
    plugin._cmd_pub = pub

    # Trigger a transient safety block before /head/status arrives.
    plugin._on_power_status(_power_msg())
    plugin._apply([0.0, 0.0, 0.0, 0.0, 0.2, 0.2])
    info = plugin._info()
    assert "error" not in info
    assert "fresh /head/status" in info["last_error"]
    assert info["last"]["verdict"] == "BLOCKED"

    # Once fresh /head/status arrives, publishing succeeds and clears last_error.
    plugin._on_head_status(_status_msg())
    plugin._on_power_status(_power_msg())
    plugin._apply([0.0, 0.0, 0.0, 0.0, 0.2, -0.2])
    assert len(published) == 1
    info2 = plugin._info()
    assert "error" not in info2
    assert info2["last_error"] == ""
    assert info2["last"]["verdict"] == "APPLIED"


def test_stop_destroys_only_subscription_and_keeps_persistent_nodes():
    destroyed = []

    class FakeSub:
        def destroy(self):
            destroyed.append("sub")

    class FakeNode:
        def destroy_node(self):
            destroyed.append("node")

    plugin = _make_plugin()
    plugin._running = True
    plugin._pub_node = FakeNode()
    plugin._sub_node = FakeNode()
    plugin._cmd_sub = FakeSub()

    res = plugin.stop()
    assert res["state"] == "idle"
    assert destroyed == ["sub"]
    assert plugin._pub_node is not None
    assert plugin._sub_node is not None


def test_open_ros_registers_persistent_nodes_on_both_executors(monkeypatch):
    _install_fake_bodyctrl(monkeypatch)
    monkeypatch.setattr(sys.modules["bodyctrl_msgs.msg"], "MotorStatusMsg", object, raising=False)
    monkeypatch.setattr(sys.modules["bodyctrl_msgs.msg"], "PowerBoardKeyStatus", object, raising=False)
    created_nodes = []
    added_core = []
    added_tianyi = []

    class FakeSub:
        def __init__(self, topic):
            self.topic = topic
            self.destroyed = False

        def destroy(self):
            self.destroyed = True

    class FakeNode:
        def __init__(self, name, context=None):
            self.name = name
            self.context = context
            self.subs = []
            self.pubs = []
            created_nodes.append(self)

        def create_publisher(self, msg_type, topic, qos):
            self.pubs.append(topic)
            return types.SimpleNamespace(topic=topic)

        def create_subscription(self, msg_type, topic, cb, qos):
            sub = FakeSub(topic)
            self.subs.append(sub)
            return sub

    class FakeExec:
        def __init__(self, bucket):
            self._bucket = bucket

        def add_node(self, node):
            self._bucket.append(node)

    # Install fake rclpy / std_msgs / bodyctrl_msgs symbols needed by _open_ros.
    rclpy_mod = types.ModuleType("rclpy")
    node_mod = types.ModuleType("rclpy.node")
    node_mod.Node = FakeNode
    qos_mod = types.ModuleType("rclpy.qos")
    qos_mod.DurabilityPolicy = types.SimpleNamespace(VOLATILE=0)
    qos_mod.HistoryPolicy = types.SimpleNamespace(KEEP_LAST=0)
    qos_mod.ReliabilityPolicy = types.SimpleNamespace(BEST_EFFORT=0, RELIABLE=1)
    qos_mod.QoSProfile = lambda **kw: types.SimpleNamespace(**kw)
    std_pkg = types.ModuleType("std_msgs")
    std_msg = types.ModuleType("std_msgs.msg")
    std_msg.String = object
    std_pkg.msg = std_msg

    sys.modules["bodyctrl_msgs.msg"].MotorStatusMsg = object
    sys.modules["bodyctrl_msgs.msg"].PowerBoardKeyStatus = object
    monkeypatch.setitem(sys.modules, "rclpy", rclpy_mod)
    monkeypatch.setitem(sys.modules, "rclpy.node", node_mod)
    monkeypatch.setitem(sys.modules, "rclpy.qos", qos_mod)
    monkeypatch.setitem(sys.modules, "std_msgs", std_pkg)
    monkeypatch.setitem(sys.modules, "std_msgs.msg", std_msg)

    ros2 = types.SimpleNamespace(
        ctx_core="ctx42",
        ctx_tianyi="ctx0",
        executor_core=FakeExec(added_core),
        executor_tianyi=FakeExec(added_tianyi),
    )
    plugin = HS.HeadServoPlugin({}, "nvidia_desktop", ros2=ros2)

    plugin._open_ros("/actucore/navi/cmd")
    assert len(added_tianyi) == 1 and added_tianyi[0].name == "tianyi2_head_servo_pub"
    assert len(added_core) == 1 and added_core[0].name == "tianyi2_head_servo_sub"
    first_sub = plugin._cmd_sub

    # Re-opening on a second start reuses the persistent nodes without re-adding them.
    plugin._open_ros("/actucore/navi/head_cmd")
    assert len(added_tianyi) == 1
    assert len(added_core) == 1
    assert first_sub.destroyed is True
    assert plugin._cmd_sub.topic == "/actucore/navi/head_cmd"


def _load_bundle_module(monkeypatch):
    import importlib

    # Stub rclpy and logsafe so main.py can be imported without a ROS 2 runtime.
    rclpy_mod = types.ModuleType("rclpy")
    exec_mod = types.ModuleType("rclpy.executors")
    ctx_mod = types.ModuleType("rclpy.context")
    ctx_mod.Context = object
    rclpy_mod.executors = exec_mod
    rclpy_mod.context = ctx_mod
    monkeypatch.setitem(sys.modules, "rclpy", rclpy_mod)
    monkeypatch.setitem(sys.modules, "rclpy.executors", exec_mod)
    monkeypatch.setitem(sys.modules, "rclpy.context", ctx_mod)
    fake_logsafe = types.ModuleType("common.logsafe")
    fake_logsafe.install = lambda: None
    monkeypatch.setitem(sys.modules, "common.logsafe", fake_logsafe)
    fake_ext = types.ModuleType("ext_devices")
    fake_ext.DEFAULT_SENDER_PATH = ""
    fake_ext.DEFAULT_SENDER_PORT = 0
    fake_ext.probe_remote_host = lambda *_a, **_kw: {}
    monkeypatch.setitem(sys.modules, "ext_devices", fake_ext)
    monkeypatch.delitem(sys.modules, "main", raising=False)
    return importlib.import_module("main")


@pytest.mark.parametrize("section,registered,warn", [
    (None, False, True), ([], False, True),
    ({"enabled": "false"}, False, True),
    ({"enabled": 1}, False, True),
    ({"enabled": True, "dry_run": "false"}, False, True),
    ({"enabled": True, "max_wz": 0}, False, True),
    ({"enabled": False}, False, False),
    ({}, False, False),
    ({"enabled": True}, True, False),
])
def test_bundle_isolates_bad_head_mount(monkeypatch, capsys, section, registered, warn):
    main = _load_bundle_module(monkeypatch)
    cfg = {"plugins": {"head_servo": section, "loco_servo": {"enabled": False}}}
    bundle = main.TianyiDeviceBundle(cfg, "lab", types.SimpleNamespace(), None)
    try:
        assert (bundle._head_servo is not None) is registered
        assert ("plugins.head_servo" in capsys.readouterr().out) is warn
    finally:
        bundle.stop_all()


@pytest.mark.parametrize("section,warn", [({"enabled": True}, True), ({"enabled": False}, False), ({}, False)])
def test_bundle_missing_ros_skips_head_and_respects_explicit_disable(monkeypatch, capsys, section, warn):
    main = _load_bundle_module(monkeypatch)
    cfg = {"plugins": {"head_servo": section, "loco_servo": {"enabled": False}}}
    bundle = main.TianyiDeviceBundle(cfg, "lab", None, None)
    try:
        assert bundle._head_servo is None
        assert all(t["name"] != "head_servo" for t in bundle.get_all_tools())
        log = capsys.readouterr().out
        assert ("plugins.head_servo" in log) is warn
        if warn:
            assert "ROS" in log and "跳过" in log
    finally:
        bundle.stop_all()


def test_bidirectional_head_arbitration_blocks_start_resume_and_gestures(monkeypatch):
    import threading
    MAIN = _load_bundle_module(monkeypatch)

    # 1) Conflict callback blocks head_servo start and resume.
    conflict_reason = ["head_gesture sequence is active"]
    plugin = HS.HeadServoPlugin(
        {"dry_run": True}, "nvidia_desktop", ros2=types.SimpleNamespace(),
        conflict=lambda: conflict_reason[0],
    )
    monkeypatch.setattr(plugin, "_open_ros", lambda _topic: None)
    monkeypatch.setattr(plugin, "_start_watchdog", lambda: None)

    denied_start = plugin.dispatch("start", {"input_topic": TEST_INPUT_TOPIC})
    assert denied_start["state"] == "error"
    assert "head_gesture" in denied_start["error"]
    assert not plugin.reserves_head()

    # Clear conflict -> start succeeds, then pause -> conflict returns -> resume blocked.
    conflict_reason[0] = ""
    started = plugin.dispatch("start", {"input_topic": TEST_INPUT_TOPIC})
    assert started["state"] == "running"
    assert plugin.reserves_head()

    plugin.dispatch("pause", {})
    assert not plugin.reserves_head()
    conflict_reason[0] = "head_gesture sequence is active"
    denied_resume = plugin.dispatch("resume", {})
    assert denied_resume["state"] == "error"
    assert "head_gesture" in denied_resume["error"]

    conflict_reason[0] = ""
    resumed = plugin.dispatch("resume", {})
    assert resumed["state"] == "running"
    assert plugin.reserves_head()
    plugin.stop()

    # 2) TianyiDeviceBundle bidirectional arbitration with _head_gesture & _head_servo.
    bundle = object.__new__(MAIN.TianyiDeviceBundle)
    bundle._loco_servo = None
    bundle._head_command_lock = threading.RLock()
    gesture_active = [True]
    owner_cb = [None]
    head_plugin = types.SimpleNamespace(
        get_tool=lambda: {"name": "head", "type": "actuator"},
        HEAD_MOTION_ACTIONS=frozenset({"move_pos", "look_at"}),
    )
    gesture_plugin = types.SimpleNamespace(
        get_tool=lambda: {"name": "head_gesture", "type": "actuator"},
        HEAD_MOTION_ACTIONS=frozenset({"nod", "shake", "scan", "tilt", "reset"}),
        is_active=lambda: gesture_active[0],
        set_head_owner=lambda cb: owner_cb.__setitem__(0, cb),
    )
    bundle._head_gesture = gesture_plugin
    servo = HS.HeadServoPlugin(
        {"dry_run": True}, "nvidia_desktop", ros2=types.SimpleNamespace(),
        conflict=bundle._head_motion_problem,
    )
    monkeypatch.setattr(servo, "_open_ros", lambda _topic: None)
    monkeypatch.setattr(servo, "_start_watchdog", lambda: None)
    bundle._head_servo = servo
    gesture_plugin.set_head_owner(servo.reserves_head)
    bundle._plugins = [head_plugin, gesture_plugin, servo]

    dispatched = []

    def _fake_dispatch(tool_name, args):
        if tool_name == "head_servo":
            return servo.dispatch(args.get("action", ""), args)
        if tool_name == "head_gesture" and args.get("action") == "cancel":
            gesture_active[0] = False
        if any(p.get_tool()["name"] == tool_name for p in bundle._plugins):
            dispatched.append((tool_name, args.get("action")))
            return {"state": "ok"}
        return None

    bundle._dispatch = _fake_dispatch

    # While gesture is active, head_servo start is rejected and head owner is not claimed.
    res_block = bundle.dispatch("head_servo", {"action": "start", "input_topic": TEST_INPUT_TOPIC})
    assert res_block["state"] == "error"
    assert "head_gesture" in res_block["error"]
    assert not owner_cb[0]()

    # Cancelling gesture clears conflict -> head_servo starts and claims ownership.
    res_cancel_pre = bundle.dispatch("head_gesture", {"action": "cancel"})
    assert res_cancel_pre["state"] == "ok"
    res_ok = bundle.dispatch("head_servo", {"action": "start", "input_topic": TEST_INPUT_TOPIC})
    assert res_ok["state"] == "running"
    assert owner_cb[0]() is True

    res_head = bundle.dispatch("head", {"action": "move_pos", "yaw": 10.0})
    assert res_head["state"] == "error" and res_head["owner"] == "head_servo"

    res_scan = bundle.dispatch("head_gesture", {"action": "scan"})
    assert res_scan["state"] == "error" and res_scan["owner"] == "head_servo"

    # Non-motion actions (e.g. head_gesture.cancel) remain allowed without lock contention.
    res_cancel = bundle.dispatch("head_gesture", {"action": "cancel"})
    assert res_cancel["state"] == "ok"
    assert dispatched == [("head_gesture", "cancel"), ("head_gesture", "cancel")]

    # Disabled/unregistered head tool must fall through as None (Unknown tool), not owner error.
    bundle._plugins = [gesture_plugin, servo]
    assert bundle.dispatch("head", {"action": "move_pos", "yaw": 10.0}) is None
    servo.stop()


def test_unthrottled_resume_and_watchdog_transition_announcements(monkeypatch, capsys):
    pub, published = _install_fake_bodyctrl(monkeypatch)
    now = [100.0]
    monkeypatch.setattr(HS.time, "monotonic", lambda: now[0])

    plugin = HS.HeadServoPlugin(
        {"dry_run": False, "expected_hz": 10.0},
        "nvidia_desktop",
        ros2=types.SimpleNamespace(),
    )
    monkeypatch.setattr(plugin, "_open_ros", lambda _topic: None)
    monkeypatch.setattr(plugin, "_start_watchdog", lambda: None)
    plugin._cmd_pub = pub

    plugin.dispatch("start", {"input_topic": TEST_INPUT_TOPIC})
    capsys.readouterr()  # clear start log

    # 1) Explicit pause -> resume emits paused and resumed_from_pause once each.
    plugin.dispatch("pause", {})
    plugin.dispatch("pause", {})  # idempotent, should not duplicate
    plugin.dispatch("resume", {})
    plugin.dispatch("resume", {})  # idempotent, should not duplicate
    assert [e["event"] for e in plugin._info()["events"]] == ["paused", "resumed_from_pause"]

    out = capsys.readouterr().out
    assert "[head_servo] paused:" in out
    assert "[head_servo] resumed_from_pause:" in out

    # 2) Watchdog hold -> blocked apply does NOT falsely announce resume -> fresh valid
    #    apply announces resumed_from_watchdog ONCE (not per command).
    plugin._hold()
    plugin._hold()  # repeated watchdog tick should not duplicate
    assert [e["event"] for e in plugin._info()["events"]] == [
        "paused", "resumed_from_pause", "watchdog_hold",
    ]
    assert plugin._info()["holding_state"] == "watchdog_hold"

    # No /head/status yet -> safety check blocks -> still in watchdog_hold.
    plugin._apply([0.0, 0.0, 0.0, 0.0, 0.2, 0.2])
    assert len(published) == 0
    assert plugin._info()["holding_state"] == "watchdog_hold"
    assert [e["event"] for e in plugin._info()["events"]] == [
        "paused", "resumed_from_pause", "watchdog_hold",
    ]

    # Provide fresh status and send 3 commands -> resumed_from_watchdog emitted once.
    plugin._on_head_status(_status_msg())
    plugin._on_power_status(_power_msg())
    for _ in range(3):
        now[0] += 0.1
        plugin._apply([0.0, 0.0, 0.0, 0.0, 0.2, -0.2])

    assert len(published) == 3
    info = plugin._info()
    assert info["holding_state"] == ""
    assert [e["event"] for e in info["events"]] == [
        "paused",
        "resumed_from_pause",
        "watchdog_hold",
        "resumed_from_watchdog",
    ]
    assert "error" not in info
    plugin.stop()


def test_live_config_reconfigures_sink_preserving_seq_and_step_clamp(monkeypatch):
    # expected_hz=15, angular_accel=3.0 => max_delta_per_step = 0.2 rad/s.
    plugin = _make_plugin(dry_run=True, expected_hz=15.0, max_wy=0.6, max_wz=1.0)
    plugin._on_head_status(_status_msg())
    plugin._on_power_status(_power_msg())
    monkeypatch.setattr(plugin, "_open_ros", lambda _topic: None)
    monkeypatch.setattr(plugin, "_start_watchdog", lambda: None)

    started = plugin.dispatch("start", {"input_topic": TEST_INPUT_TOPIC})
    assert started["state"] == "running"
    sink_before = plugin._sink

    # 1) Submit seq=5 with wz=0.15 (within single step 0.2 from 0).
    _advance_wall(monkeypatch)
    res1 = plugin._sink.submit(_twist_msg(0.0, 0.15, seq=5))
    assert res1.applied
    assert plugin._last_command[5] == pytest.approx(0.15)

    # 2) Live-reconfigure max_wz from 1.0 -> 1.5 while running.
    cfg_res = plugin.dispatch("config", {"max_wz": 1.5})
    assert cfg_res["state"] == "running"
    assert cfg_res["control_interface"]["limits"]["upper"][5] == pytest.approx(1.5)
    # Same ControlSink instance preserved (reconfigured in place, not replaced).
    assert plugin._sink is sink_before

    # 3) Sequence arbitration must survive: replaying seq=5 (or lower) is dropped.
    stale_seq = plugin._sink.submit(_twist_msg(0.0, 0.2, seq=5))
    assert not stale_seq.applied
    assert stale_seq.verdict is Verdict.DROPPED

    # 4) Step-clamp baseline (0.15) must survive: jumping to wz=1.2 on seq=6 is
    #    clamped to 0.15 + 0.20 = 0.35, not jumped straight to 1.2 or 0.20.
    res2 = plugin._sink.submit(_twist_msg(0.0, 1.2, seq=6))
    assert res2.applied
    assert plugin._last_command[5] == pytest.approx(0.35, abs=1e-4)
    plugin.stop()


def test_watchdog_pause_and_stop_publish_feedback_anchored_hold(monkeypatch):
    pub, published = _install_fake_bodyctrl(monkeypatch)
    now = [100.0]
    monkeypatch.setattr(HS.time, "monotonic", lambda: now[0])

    plugin = _make_plugin(dry_run=False, expected_hz=10.0, max_lead_deg=8.0)
    monkeypatch.setattr(plugin, "_open_ros", lambda _topic: None)
    monkeypatch.setattr(plugin, "_start_watchdog", lambda: None)
    plugin._cmd_pub = pub

    assert plugin.dispatch("start", {"input_topic": TEST_INPUT_TOPIC})["state"] == "running"
    plugin._on_head_status(_status_msg(roll=0.01, pitch=0.0, yaw=0.0))
    plugin._on_power_status(_power_msg())

    # 1) Nonzero velocity pushes target ahead of actual feedback, then head moves partway.
    plugin._apply([0.0, 0.0, 0.0, 0.0, 0.5, -0.8])
    assert len(published) == 1
    moved_pitch, moved_yaw = 0.02, -0.03
    now[0] += 0.1
    plugin._on_head_status(_status_msg(roll=0.01, pitch=moved_pitch, yaw=moved_yaw))

    # Watchdog fires -> must publish a feedback-anchored hold at (0.01, 0.02, -0.03).
    plugin._hold()
    assert len(published) == 2
    by_id = {c.name: c for c in published[-1].cmds}
    assert by_id[1].pos == pytest.approx(0.01)
    assert by_id[2].pos == pytest.approx(moved_pitch)
    assert by_id[3].pos == pytest.approx(moved_yaw)
    assert plugin._info()["last"] == {"verdict": "HOLD", "reason": "watchdog hold"}

    # Repeated watchdog tick while already held must not spam /head/cmd_pos.
    plugin._hold()
    assert len(published) == 2

    # 2) Resume with fresh motion, then explicit pause -> publishes feedback-anchored hold.
    now[0] += 0.1
    plugin._on_head_status(_status_msg(roll=0.0, pitch=0.04, yaw=-0.05))
    plugin._apply([0.0, 0.0, 0.0, 0.0, 0.4, -0.6])
    assert len(published) == 3

    now[0] += 0.05
    plugin._on_head_status(_status_msg(roll=0.0, pitch=0.05, yaw=-0.07))
    pause_info = plugin.dispatch("pause", {})
    assert pause_info["state"] == "paused"
    assert len(published) == 4
    by_id = {c.name: c for c in published[-1].cmds}
    assert by_id[2].pos == pytest.approx(0.05)
    assert by_id[3].pos == pytest.approx(-0.07)
    assert pause_info["last"] == {"verdict": "HOLD", "reason": "pause hold"}

    # 3) Resume, move, then explicit stop -> publishes feedback-anchored hold.
    assert plugin.dispatch("resume", {})["state"] == "running"
    now[0] += 0.1
    plugin._apply([0.0, 0.0, 0.0, 0.0, -0.4, 0.6])
    assert len(published) == 5

    now[0] += 0.05
    plugin._on_head_status(_status_msg(roll=0.0, pitch=0.03, yaw=-0.04))
    assert plugin.stop()["state"] == "idle"
    assert len(published) == 6
    by_id = {c.name: c for c in published[-1].cmds}
    assert by_id[2].pos == pytest.approx(0.03)
    assert by_id[3].pos == pytest.approx(-0.04)

    # 4) Publish failure during hold is visible in publish_errors & last_error.
    class FailingPub:
        def publish(self, _msg):
            raise RuntimeError("dds disconnected")

    assert plugin.dispatch("start", {"input_topic": TEST_INPUT_TOPIC})["state"] == "running"
    plugin._cmd_pub = FailingPub()
    now[0] += 0.1
    plugin._on_head_status(_status_msg(roll=0.0, pitch=0.01, yaw=0.01))
    plugin._on_power_status(_power_msg())
    plugin._hold()
    info = plugin._info()
    assert info["counts"]["publish_errors"] == 1
    assert "dds disconnected" in info["last_error"]
    assert info["last"]["verdict"] == "ERROR"
    plugin.stop()


def test_dry_run_enforces_safety_gate_without_publishing(monkeypatch):
    pub, published = _install_fake_bodyctrl(monkeypatch)
    now = [300.0]
    monkeypatch.setattr(HS.time, "monotonic", lambda: now[0])
    plugin = _make_plugin(dry_run=True)
    plugin._cmd_pub = pub

    # Missing power/head status -> dry_run still reports BLOCKED instead of DRY_RUN.
    plugin._apply([0.0, 0.0, 0.0, 0.0, 0.2, 0.2])
    assert plugin._last["verdict"] == "BLOCKED"
    assert plugin._counts["dry_run_commands"] == 0
    assert len(published) == 0

    # Estop active -> still BLOCKED in dry_run.
    plugin._on_head_status(_status_msg())
    plugin._on_power_status(_power_msg(estop=True))
    plugin._apply([0.0, 0.0, 0.0, 0.0, 0.2, 0.2])
    assert plugin._last["verdict"] == "BLOCKED"
    assert "emergency stop" in plugin._last["reason"]
    assert plugin._counts["dry_run_commands"] == 0

    # Healthy power + head status -> dry_run accepts without publishing hardware command.
    plugin._on_power_status(_power_msg(estop=False, power_on=True))
    plugin._apply([0.0, 0.0, 0.0, 0.0, 0.2, 0.2])
    assert plugin._last["verdict"] == "DRY_RUN"
    assert plugin._counts["dry_run_commands"] == 1
    assert len(published) == 0
    plugin.stop()


def test_failed_open_ros_does_not_commit_start_config(monkeypatch):
    plugin = _make_plugin(dry_run=True, max_wy=0.6)

    def _boom(_topic):
        raise RuntimeError("dds init failed")

    monkeypatch.setattr(plugin, "_open_ros", _boom)
    res = plugin.dispatch("start", {
        "input_topic": TEST_INPUT_TOPIC,
        "dry_run": False,
        "max_wy": 1.2,
    })
    assert res["state"] == "error"
    assert "ROS init failed" in res["error"]
    assert plugin._dry_run is True
    assert plugin._max_wy == pytest.approx(0.6)
    assert not plugin.reserves_head()


def test_start_seeds_zero_velocity_baseline_and_dry_run_toggle_reanchors(monkeypatch):
    pub, published = _install_fake_bodyctrl(monkeypatch)
    now = [400.0]
    monkeypatch.setattr(HS.time, "monotonic", lambda: now[0])
    # 15 Hz, angular_accel=3.0 => max_delta_per_step = 0.2 rad/s.
    plugin = _make_plugin(dry_run=True, expected_hz=15.0, max_wy=0.6, max_wz=1.0)
    plugin._cmd_pub = pub
    plugin._on_head_status(_status_msg(roll=0.0, pitch=0.0, yaw=0.0))
    plugin._on_power_status(_power_msg())
    monkeypatch.setattr(plugin, "_open_ros", lambda _topic: None)
    monkeypatch.setattr(plugin, "_start_watchdog", lambda: None)

    assert plugin.dispatch("start", {"input_topic": TEST_INPUT_TOPIC})["state"] == "running"

    # First command after start jumping to wz=1.0 must be clamped from 0.0 to 0.2 rad/s.
    _advance_wall(monkeypatch)
    res1 = plugin._sink.submit(_twist_msg(0.0, 1.0, seq=1))
    assert res1.applied
    assert plugin._last_command[5] == pytest.approx(0.2, abs=1e-4)
    assert plugin._target_rad is not None

    # Live switch dry_run True -> False must re-anchor _target_rad/_last_apply_at and rebase velocity to 0.
    cfg_res = plugin.dispatch("config", {"dry_run": False})
    assert cfg_res["state"] == "running"
    assert plugin._target_rad is None
    assert plugin._last_apply_at is None

    # Next command starts cleanly from current feedback (yaw=0.10) with velocity clamped from 0 to 0.2.
    _advance_wall(monkeypatch)
    now[0] += 0.1
    plugin._on_head_status(_status_msg(roll=0.0, pitch=0.0, yaw=0.10))
    plugin._on_power_status(_power_msg())
    res2 = plugin._sink.submit(_twist_msg(0.0, 1.0, seq=2))
    assert res2.applied
    assert plugin._last_command[5] == pytest.approx(0.2, abs=1e-4)
    assert len(published) == 1
    by_id = {c.name: c for c in published[-1].cmds}
    # Feedback yaw=0.10 + 0.2 rad/s * (1/15 s) ≈ 0.1133 rad.
    assert by_id[3].pos == pytest.approx(0.10 + 0.2 / 15.0, abs=1e-3)
    plugin.stop()


def test_command_ttl_expiry_triggers_feedback_anchored_hold_before_watchdog(monkeypatch):
    pub, published = _install_fake_bodyctrl(monkeypatch)
    now_s = [500.0]
    wall_ms = [1_700_000_000_000]
    monkeypatch.setattr(HS.time, "monotonic", lambda: now_s[0])

    plugin = _make_plugin(dry_run=False, expected_hz=15.0, max_wy=0.6, max_wz=1.0)
    plugin._cmd_pub = pub
    plugin._running = True
    plugin._paused = False
    plugin._sink = ControlSink(
        plugin._parsed_descriptor, plugin._apply,
        on_watchdog=plugin._hold, on_abort=plugin._hold,
        hold_on_command_expiry=True,
        require_observation=True,
        clock=lambda: int(now_s[0] * 1000),
        wall_clock=lambda: wall_ms[0],
    )
    plugin._sink.rebase([0.0] * 6)

    plugin._on_head_status(_status_msg(roll=0.0, pitch=0.0, yaw=0.10))
    plugin._on_power_status(_power_msg())

    msg = _twist_msg(0.0, 0.2, seq=1)
    msg["stamp_ms"] = wall_ms[0]
    msg["obs_stamp_ms"] = wall_ms[0]
    msg["ttl_ms"] = 100
    plugin._on_message(types.SimpleNamespace(data=json.dumps(msg)))
    assert len(published) == 1

    # Advance 150 ms (past ttl_ms=100, well before watchdog_ms=500): head moved to yaw=0.11.
    now_s[0] += 0.15
    wall_ms[0] += 150
    plugin._on_head_status(_status_msg(roll=0.0, pitch=0.0, yaw=0.11))
    plugin._on_power_status(_power_msg())
    plugin._tick()

    # Feedback-anchored hold published at actual yaw=0.11 via ControlSink hold_on_command_expiry.
    assert len(published) == 2
    by_id = {c.name: c for c in published[-1].cmds}
    assert by_id[3].pos == pytest.approx(0.11, abs=1e-4)
    assert plugin._last["verdict"] == "HOLD"
    assert plugin._info()["holding_state"] == "watchdog_hold"

    # Another tick before watchdog must NOT spam duplicate holds.
    now_s[0] += 0.05
    plugin._tick()
    assert len(published) == 2
    plugin.stop()


def test_head_servo_rejects_command_missing_obs_stamp_ms(monkeypatch):
    pub, published = _install_fake_bodyctrl(monkeypatch)
    now = [600.0]
    monkeypatch.setattr(HS.time, "monotonic", lambda: now[0])
    plugin = _make_plugin(dry_run=False)
    plugin._cmd_pub = pub
    monkeypatch.setattr(plugin, "_open_ros", lambda _topic: None)
    monkeypatch.setattr(plugin, "_start_watchdog", lambda: None)

    assert plugin.dispatch("start", {"input_topic": TEST_INPUT_TOPIC})["state"] == "running"
    plugin._on_head_status(_status_msg(roll=0.0, pitch=0.0, yaw=0.0))
    plugin._on_power_status(_power_msg())

    _advance_wall(monkeypatch)
    msg = _twist_msg(0.0, 0.2, seq=1)
    msg.pop("obs_stamp_ms", None)
    plugin._on_message(types.SimpleNamespace(data=json.dumps(msg)))
    assert len(published) == 0
    assert plugin._counts["accepted"] == 0
    assert plugin._counts["rejected"] == 1
    plugin.stop()


def test_head_servo_rejects_non_finite_head_status_position(monkeypatch):
    pub, published = _install_fake_bodyctrl(monkeypatch)
    now = [700.0]
    monkeypatch.setattr(HS.time, "monotonic", lambda: now[0])
    plugin = _make_plugin(dry_run=False)
    plugin._cmd_pub = pub

    plugin._on_head_status(_status_msg(roll=0.0, pitch=0.0, yaw=0.0))
    plugin._on_power_status(_power_msg())
    plugin._on_head_status(_status_msg(roll=0.0, pitch=float("nan"), yaw=0.0))

    plugin._apply([0.0, 0.0, 0.0, 0.0, 0.2, 0.2])
    assert len(published) == 0
    assert plugin._last["verdict"] == "BLOCKED"
    assert "missing motor 2" in plugin._last["reason"]


def test_idempotent_start_updates_config_on_same_topic_and_rejects_topic_change(monkeypatch):
    plugin = _make_plugin(dry_run=True)
    opened = []
    monkeypatch.setattr(plugin, "_open_ros", lambda topic: opened.append(topic))
    monkeypatch.setattr(plugin, "_start_watchdog", lambda: None)

    started = plugin.dispatch("start", {"input_topic": TEST_INPUT_TOPIC})
    assert started["state"] == "running" and started["dry_run"] is True
    sink_before = plugin._sink

    # Same input_topic with dry_run=False arms without reopening ROS and
    # advances the session barrier without losing arbitration or sequence history.
    armed = plugin.dispatch("start", {"input_topic": TEST_INPUT_TOPIC, "dry_run": False})
    assert armed["state"] == "running" and armed["dry_run"] is False
    assert plugin._sink is sink_before
    assert opened == [TEST_INPUT_TOPIC]

    # Different input_topic while running is rejected.
    changed = plugin.dispatch("start", {"input_topic": "/other/head_cmd", "dry_run": True})
    assert changed["state"] == "error"
    assert "stop before changing input_topic" in changed["error"]
    assert plugin._dry_run is False
    plugin.stop()


def test_switching_live_to_dry_run_publishes_feedback_anchored_hold_first(monkeypatch):
    pub, published = _install_fake_bodyctrl(monkeypatch)
    now = [800.0]
    monkeypatch.setattr(HS.time, "monotonic", lambda: now[0])

    plugin = _make_plugin(dry_run=False, expected_hz=10.0)
    monkeypatch.setattr(plugin, "_open_ros", lambda _topic: None)
    monkeypatch.setattr(plugin, "_start_watchdog", lambda: None)
    plugin._cmd_pub = pub

    assert plugin.dispatch("start", {"input_topic": TEST_INPUT_TOPIC})["state"] == "running"
    plugin._on_head_status(_status_msg(roll=0.0, pitch=0.0, yaw=0.10))
    plugin._on_power_status(_power_msg())
    plugin._apply([0.0, 0.0, 0.0, 0.0, 0.0, 0.5])
    assert len(published) == 1

    # Head has moved to yaw=0.12; operator flips dry_run=True -> must publish a hold at 0.12
    # before silencing /head/cmd_pos.
    now[0] += 0.1
    plugin._on_head_status(_status_msg(roll=0.0, pitch=0.0, yaw=0.12))
    plugin._on_power_status(_power_msg())
    info = plugin.dispatch("config", {"dry_run": True})
    assert info["dry_run"] is True
    assert len(published) == 2
    by_id = {c.name: c for c in published[-1].cmds}
    assert by_id[3].pos == pytest.approx(0.12, abs=1e-4)

    # Subsequent commands in dry_run must not publish.
    now[0] += 0.1
    plugin._apply([0.0, 0.0, 0.0, 0.0, 0.0, 0.5])
    assert len(published) == 2
    plugin.stop()


def test_head_servo_tracks_live_roll_feedback_and_caps_ttl(monkeypatch):
    pub, published = _install_fake_bodyctrl(monkeypatch)
    now = [900.0]
    monkeypatch.setattr(HS.time, "monotonic", lambda: now[0])

    plugin = _make_plugin(dry_run=False, expected_hz=10.0)
    monkeypatch.setattr(plugin, "_open_ros", lambda _topic: None)
    monkeypatch.setattr(plugin, "_start_watchdog", lambda: None)
    plugin._cmd_pub = pub

    assert plugin.dispatch("start", {"input_topic": TEST_INPUT_TOPIC})["state"] == "running"
    plugin._on_head_status(_status_msg(roll=0.01, pitch=0.0, yaw=0.0))
    plugin._on_power_status(_power_msg())

    # Oversized TTL (30 s) on a 10 s-old stamp must be rejected by max_ttl_ms=500.
    stale_long_ttl = _twist_msg(0.0, 0.2, seq=1)
    stale_long_ttl["stamp_ms"] = int(HS.time.time() * 1000) - 10_000
    stale_long_ttl["ttl_ms"] = 30_000
    plugin._on_message(types.SimpleNamespace(data=json.dumps(stale_long_ttl)))
    assert len(published) == 0
    assert plugin._counts["rejected"] == 1

    # Valid command with updated roll=0.05 must track live roll feedback, not stale 0.01.
    plugin._apply([0.0, 0.0, 0.0, 0.0, 0.0, 0.2])
    now[0] += 0.1
    plugin._on_head_status(_status_msg(roll=0.05, pitch=0.0, yaw=0.02))
    plugin._on_power_status(_power_msg())
    plugin._apply([0.0, 0.0, 0.0, 0.0, 0.0, 0.2])
    by_id = {c.name: c for c in published[-1].cmds}
    assert by_id[1].pos == pytest.approx(0.05, abs=1e-5)
    plugin.stop()


def test_paused_stop_and_dry_run_config_do_not_publish_head_cmd(monkeypatch):
    pub, published = _install_fake_bodyctrl(monkeypatch)
    now = [1000.0]
    monkeypatch.setattr(HS.time, "monotonic", lambda: now[0])

    plugin = _make_plugin(dry_run=False, expected_hz=10.0)
    monkeypatch.setattr(plugin, "_open_ros", lambda _topic: None)
    monkeypatch.setattr(plugin, "_start_watchdog", lambda: None)
    plugin._cmd_pub = pub

    assert plugin.dispatch("start", {"input_topic": TEST_INPUT_TOPIC})["state"] == "running"
    plugin._on_head_status(_status_msg(roll=0.0, pitch=0.0, yaw=0.05))
    plugin._on_power_status(_power_msg())
    plugin._apply([0.0, 0.0, 0.0, 0.0, 0.0, 0.4])
    assert len(published) == 1

    # Pause publishes one hold and yields head ownership; repeated pause is a no-op.
    assert plugin.dispatch("pause", {})["state"] == "paused"
    assert not plugin.reserves_head()
    assert len(published) == 2
    assert plugin.dispatch("pause", {})["state"] == "paused"
    assert len(published) == 2

    # Switching dry_run while paused must NOT stomp /head/cmd_pos.
    assert plugin.dispatch("config", {"dry_run": True})["dry_run"] is True
    assert len(published) == 2
    assert plugin.dispatch("config", {"dry_run": False})["dry_run"] is False
    assert len(published) == 2

    # Stopping while already paused must NOT publish another /head/cmd_pos.
    assert plugin.stop()["state"] == "idle"
    assert len(published) == 2


def test_actual_outside_soft_limits_does_not_snap_or_violate_max_lead(monkeypatch):
    pub, published = _install_fake_bodyctrl(monkeypatch)
    now = [1100.0]
    monkeypatch.setattr(HS.time, "monotonic", lambda: now[0])

    plugin = _make_plugin(
        dry_run=False, expected_hz=10.0,
        pitch_min_deg=-18.0, pitch_max_deg=22.0,
        yaw_min_deg=-30.0, yaw_max_deg=30.0,
        max_lead_deg=8.0,
    )
    plugin._cmd_pub = pub
    # Actual head parked outside soft limits (e.g. head.look_at("up")=-20 deg, yaw=-45 deg).
    actual_pitch = math.radians(-20.0)
    actual_yaw = math.radians(-45.0)
    plugin._on_head_status(_status_msg(roll=0.0, pitch=actual_pitch, yaw=actual_yaw))
    plugin._on_power_status(_power_msg())

    # 1) Pure yaw recovery (wy=0, wz=+0.5): pitch must NOT snap to -18 deg; yaw moves smoothly inward.
    plugin._apply([0.0, 0.0, 0.0, 0.0, 0.0, 0.5])
    by_id = {c.name: c for c in published[-1].cmds}
    assert by_id[2].pos == pytest.approx(actual_pitch, abs=1e-5)
    assert by_id[3].pos == pytest.approx(actual_yaw + 0.05, abs=1e-4)

    # 2) Commanding further outward (wy=-0.5, wz=-0.5) must never push deeper past actual.
    now[0] += 0.1
    plugin._on_head_status(_status_msg(roll=0.0, pitch=actual_pitch, yaw=actual_yaw))
    plugin._on_power_status(_power_msg())
    plugin._apply([0.0, 0.0, 0.0, 0.0, -0.5, -0.5])
    by_id = {c.name: c for c in published[-1].cmds}
    assert by_id[2].pos >= actual_pitch - 1e-6
    assert by_id[3].pos >= actual_yaw - 1e-6

    # 3) Repeated inward yaw while actual stays at -45 deg must cap at -45 + 8 = -37 deg (respect max_lead).
    for _ in range(10):
        now[0] += 0.1
        plugin._on_head_status(_status_msg(roll=0.0, pitch=actual_pitch, yaw=actual_yaw))
        plugin._on_power_status(_power_msg())
        plugin._apply([0.0, 0.0, 0.0, 0.0, 0.0, 1.0])
    by_id = {c.name: c for c in published[-1].cmds}
    assert by_id[2].pos == pytest.approx(actual_pitch, abs=1e-5)
    assert by_id[3].pos == pytest.approx(math.radians(-37.0), abs=1e-4)


def test_failed_zero_and_watchdog_holds_are_retried_until_published(monkeypatch):
    pub, published = _install_fake_bodyctrl(monkeypatch)
    now = [1200.0]
    monkeypatch.setattr(HS.time, "monotonic", lambda: now[0])

    class FailingPub:
        def publish(self, _msg):
            raise RuntimeError("transient dds error")

    plugin = _make_plugin(dry_run=False, expected_hz=10.0)
    monkeypatch.setattr(plugin, "_open_ros", lambda _topic: None)
    monkeypatch.setattr(plugin, "_start_watchdog", lambda: None)
    plugin._cmd_pub = pub

    assert plugin.dispatch("start", {"input_topic": TEST_INPUT_TOPIC})["state"] == "running"
    plugin._on_head_status(_status_msg(roll=0.0, pitch=0.0, yaw=0.10))
    plugin._on_power_status(_power_msg())

    # 1) Active motion -> zero brake publish fails -> next zero retries and succeeds.
    plugin._apply([0.0, 0.0, 0.0, 0.0, 0.0, 0.5])
    assert len(published) == 1
    assert plugin._moving_cmd is True

    plugin._cmd_pub = FailingPub()
    now[0] += 0.1
    plugin._on_head_status(_status_msg(roll=0.0, pitch=0.0, yaw=0.12))
    plugin._on_power_status(_power_msg())
    plugin._apply([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    assert len(published) == 1
    assert plugin._moving_cmd is True
    assert plugin._counts["publish_errors"] == 1

    plugin._cmd_pub = pub
    now[0] += 0.1
    plugin._on_head_status(_status_msg(roll=0.0, pitch=0.0, yaw=0.13))
    plugin._on_power_status(_power_msg())
    plugin._apply([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    assert len(published) == 2
    assert plugin._moving_cmd is False
    by_id = {c.name: c for c in published[-1].cmds}
    assert by_id[3].pos == pytest.approx(0.13, abs=1e-4)

    # 2) Active motion -> first watchdog hold fails -> next watchdog tick retries, then deduplicates.
    now[0] += 0.1
    plugin._apply([0.0, 0.0, 0.0, 0.0, 0.0, 0.5])
    assert len(published) == 3

    plugin._cmd_pub = FailingPub()
    now[0] += 0.1
    plugin._on_head_status(_status_msg(roll=0.0, pitch=0.0, yaw=0.15))
    plugin._on_power_status(_power_msg())
    plugin._hold(source="watchdog")
    assert len(published) == 3
    assert plugin._holding_state == "watchdog_hold"
    assert plugin._watchdog_hold_published is False

    plugin._cmd_pub = pub
    plugin._hold(source="watchdog")
    assert len(published) == 4
    assert plugin._watchdog_hold_published is True
    by_id = {c.name: c for c in published[-1].cmds}
    assert by_id[3].pos == pytest.approx(0.15, abs=1e-4)

    # Once published, subsequent watchdog ticks do not spam.
    plugin._hold(source="watchdog")
    assert len(published) == 4
    plugin.stop()


def test_safety_block_preflights_before_sink_and_preserves_zero_ramp_baseline(monkeypatch):
    pub, published = _install_fake_bodyctrl(monkeypatch)
    now = [1300.0]
    monkeypatch.setattr(HS.time, "monotonic", lambda: now[0])

    # expected_hz=15, angular_accel=3.0 => max_delta_per_step = 0.2 rad/s.
    plugin = _make_plugin(dry_run=False, expected_hz=15.0, max_wy=0.6, max_wz=1.0)
    monkeypatch.setattr(plugin, "_open_ros", lambda _topic: None)
    monkeypatch.setattr(plugin, "_start_watchdog", lambda: None)
    plugin._cmd_pub = pub

    assert plugin.dispatch("start", {"input_topic": TEST_INPUT_TOPIC})["state"] == "running"

    # 1) Command arriving before /head/status must block before ControlSink:
    #    must not increment accepted, activate sink, or report non-zero last_command.
    _advance_wall(monkeypatch)
    plugin._on_message(types.SimpleNamespace(data=json.dumps(_twist_msg(0.0, 0.6, seq=1))))
    assert len(published) == 0
    assert plugin._counts["accepted"] == 0
    assert plugin._last["verdict"] == "BLOCKED"
    assert plugin._last_command == [0.0] * 6
    assert plugin._sink.stats()["active"] is False

    # 2) Healthy status arrives -> ramp up to wz=0.4 over two steps.
    plugin._on_head_status(_status_msg(roll=0.0, pitch=0.0, yaw=0.0))
    plugin._on_power_status(_power_msg())
    plugin._on_message(types.SimpleNamespace(data=json.dumps(_twist_msg(0.0, 0.6, seq=2))))
    assert plugin._last_command[5] == pytest.approx(0.2, abs=1e-4)
    now[0] += 0.07
    plugin._on_head_status(_status_msg(roll=0.0, pitch=0.0, yaw=0.02))
    plugin._on_power_status(_power_msg())
    plugin._on_message(types.SimpleNamespace(data=json.dumps(_twist_msg(0.0, 0.6, seq=3))))
    assert plugin._last_command[5] == pytest.approx(0.4, abs=1e-4)
    assert len(published) == 2

    # 3) E-stop trips while commands keep arriving -> blocked, rebased to 0, target/dt cleared.
    now[0] += 0.1
    plugin._on_power_status(_power_msg(estop=True))
    plugin._on_message(types.SimpleNamespace(data=json.dumps(_twist_msg(0.0, 0.6, seq=4))))
    assert len(published) == 2
    assert plugin._last["verdict"] == "BLOCKED"
    assert plugin._last_command == [0.0] * 6
    assert plugin._target_rad is None
    assert plugin._last_apply_at is None
    assert plugin._counts["accepted"] == 2

    # 4) E-stop clears 2s later at yaw=0.20 -> must ramp smoothly from 0 (0.2 rad/s)
    #    and integrate from actual 0.20 with nominal dt=1/15, not jump at 0.6 with dt=0.25.
    now[0] += 2.0
    plugin._on_head_status(_status_msg(roll=0.0, pitch=0.0, yaw=0.20))
    plugin._on_power_status(_power_msg(estop=False, power_on=True))
    plugin._on_message(types.SimpleNamespace(data=json.dumps(_twist_msg(0.0, 0.6, seq=5))))
    assert len(published) == 3
    assert plugin._last_command[5] == pytest.approx(0.2, abs=1e-4)
    by_id = {c.name: c for c in published[-1].cmds}
    assert by_id[3].pos == pytest.approx(0.20 + 0.2 / 15.0, abs=1e-3)
    plugin.stop()


def test_destroy_subscription_prefers_node_api_and_cleans_bridged_registry():
    calls = []

    class FakeRclpySub:
        def destroy(self):
            calls.append("sub.destroy")

    class FakeRclpyNode:
        def __init__(self, owns_sub: bool):
            self._owns_sub = owns_sub
            self._bridged_subscriptions = []

        def destroy_subscription(self, sub):
            calls.append(("node.destroy_subscription", sub))
            return self._owns_sub

    # 1) Native rclpy subscription: node.destroy_subscription returns True, no direct sub.destroy().
    plugin = _make_plugin()
    native_sub = FakeRclpySub()
    plugin._sub_node = FakeRclpyNode(owns_sub=True)
    plugin._destroy_subscription(native_sub)
    assert calls == [("node.destroy_subscription", native_sub)]

    # 2) BridgedSubscription: node.destroy_subscription returns False -> calls sub.destroy()
    #    and prunes _bridged_subscriptions on the persistent node.
    calls.clear()
    bridged_sub = FakeRclpySub()
    node = FakeRclpyNode(owns_sub=False)
    node._bridged_subscriptions.append(bridged_sub)
    plugin._sub_node = node
    plugin._destroy_subscription(bridged_sub)
    assert calls == [("node.destroy_subscription", bridged_sub), "sub.destroy"]
    assert node._bridged_subscriptions == []


def test_session_stamp_barrier_rejects_commands_predating_start_resume_and_arm(monkeypatch):
    pub, published = _install_fake_bodyctrl(monkeypatch)
    now_mono = [1400.0]
    now_wall = [1_700_000_000.0]
    monkeypatch.setattr(HS.time, "monotonic", lambda: now_mono[0])
    monkeypatch.setattr(HS.time, "time", lambda: now_wall[0])

    plugin = _make_plugin(dry_run=True, expected_hz=15.0)
    monkeypatch.setattr(plugin, "_open_ros", lambda _topic: None)
    monkeypatch.setattr(plugin, "_start_watchdog", lambda: None)
    plugin._cmd_pub = pub

    assert plugin.dispatch("start", {"input_topic": TEST_INPUT_TOPIC})["state"] == "running"
    plugin._on_head_status(_status_msg(roll=0.0, pitch=0.0, yaw=0.0))
    plugin._on_power_status(_power_msg())

    # 1) Command stamped 50 ms before start (still within 500 ms TTL) is rejected by min_stamp_ms.
    pre_start = _twist_msg(0.0, 0.2, seq=1, now_ms=int(now_wall[0] * 1000) - 50)
    plugin._on_message(types.SimpleNamespace(data=json.dumps(pre_start)))
    assert plugin._counts["accepted"] == 0
    assert plugin._counts["rejected"] == 1
    assert "predates" in plugin._last["reason"]

    # Fresh command after start is accepted in dry_run.
    now_wall[0] += 0.02
    post_start = _twist_msg(0.0, 0.2, seq=2, now_ms=int(now_wall[0] * 1000))
    plugin._on_message(types.SimpleNamespace(data=json.dumps(post_start)))
    assert plugin._counts["accepted"] == 1

    # 2) Arm dry_run True -> False advances session barrier; command stamped before arming is rejected.
    now_wall[0] += 0.05
    pre_arm_ms = int(now_wall[0] * 1000) - 20
    assert plugin.dispatch("config", {"dry_run": False})["dry_run"] is False
    pre_arm = _twist_msg(0.0, 0.2, seq=3, now_ms=pre_arm_ms)
    plugin._on_message(types.SimpleNamespace(data=json.dumps(pre_arm)))
    assert len(published) == 0
    assert plugin._counts["rejected"] == 2
    assert "predates" in plugin._last["reason"]

    # 3) Pause -> advance clock -> resume advances session barrier; command stamped during pause is rejected.
    assert plugin.dispatch("pause", {})["state"] == "paused"
    now_wall[0] += 0.05
    during_pause_ms = int(now_wall[0] * 1000)
    now_wall[0] += 0.05
    assert plugin.dispatch("resume", {})["state"] == "running"

    pre_resume = _twist_msg(0.0, 0.2, seq=4, now_ms=during_pause_ms)
    plugin._on_message(types.SimpleNamespace(data=json.dumps(pre_resume)))
    assert len(published) == 1  # only the pause hold
    assert plugin._counts["rejected"] == 3
    assert plugin._sink.counters["rejected"] == 3
    assert plugin._counts["dropped"] == 0
    assert plugin._last["verdict"] == "REJECTED"
    assert "predates" in plugin._last["reason"]

    # Fresh command after resume is accepted and published.
    now_wall[0] += 0.02
    post_resume = _twist_msg(0.0, 0.2, seq=5, now_ms=int(now_wall[0] * 1000))
    plugin._on_message(types.SimpleNamespace(data=json.dumps(post_resume)))
    assert len(published) == 2
    plugin.stop()


def test_resume_rearms_sink_without_spurious_watchdog_hold(monkeypatch):
    pub, published = _install_fake_bodyctrl(monkeypatch)
    now_mono = [1450.0]
    now_wall = [1_700_000_000.0]
    monkeypatch.setattr(HS.time, "monotonic", lambda: now_mono[0])
    monkeypatch.setattr(HS.time, "time", lambda: now_wall[0])

    plugin = _make_plugin(dry_run=False, expected_hz=15.0)
    monkeypatch.setattr(plugin, "_open_ros", lambda _topic: None)
    monkeypatch.setattr(plugin, "_start_watchdog", lambda: None)
    plugin._cmd_pub = pub

    assert plugin.dispatch("start", {"input_topic": TEST_INPUT_TOPIC})["state"] == "running"
    plugin._on_head_status(_status_msg(roll=0.0, pitch=0.0, yaw=0.0))
    plugin._on_power_status(_power_msg())

    # Apply one live motion command so the sink holds an active lease/deadline.
    now_wall[0] += .01
    msg = _twist_msg(0.0, 0.3, seq=1, now_ms=int(now_wall[0] * 1000))
    plugin._on_message(types.SimpleNamespace(data=json.dumps(msg)))
    assert len(published) == 1

    # Pause -> sleep longer than WATCHDOG_MS -> resume -> tick immediately.
    assert plugin.dispatch("pause", {})["state"] == "paused"
    assert len(published) == 2  # pause brake hold
    now_mono[0] += (HS.WATCHDOG_MS / 1000.0) + 1.0
    now_wall[0] += (HS.WATCHDOG_MS / 1000.0) + 1.0
    plugin._on_head_status(_status_msg(roll=0.0, pitch=0.0, yaw=0.05))
    plugin._on_power_status(_power_msg())

    assert plugin.dispatch("resume", {})["state"] == "running"
    holds_before_tick = plugin._counts["holds"]
    plugin._tick()
    assert plugin._counts["holds"] == holds_before_tick
    assert plugin._holding_state == ""
    assert len(published) == 2
    plugin.stop()


@pytest.mark.parametrize("boundary", ["resume", "config", "start"])
def test_head_transition_keeps_sequence_arbitration_and_clock_floor(monkeypatch, boundary):
    wall_ms = [1_700_000_000_000]
    mono = [100.0]
    monkeypatch.setattr(HS.time, "time", lambda: wall_ms[0] / 1000)
    monkeypatch.setattr(HS.time, "monotonic", lambda: mono[0])
    plugin = _make_plugin(dry_run=boundary != "resume")
    plugin._cmd_pub, writes = _install_fake_bodyctrl(monkeypatch)
    monkeypatch.setattr(plugin, "_open_ros", lambda _topic: None)
    monkeypatch.setattr(plugin, "_start_watchdog", lambda: None)
    args = {"input_topic": TEST_INPUT_TOPIC}
    assert plugin.dispatch("start", args)["state"] == "running"
    sink = plugin._sink
    plugin._on_head_status(_status_msg())
    plugin._on_power_status(_power_msg())

    def send(seq, **fields):
        msg = dict(_twist_msg(0.0, 0.6, seq=seq), **fields)
        plugin._on_message(types.SimpleNamespace(data=json.dumps(msg)))
        return plugin._last

    assert "predates" in send(7)["reason"] and not writes
    assert plugin._last["verdict"] == "REJECTED" and plugin._counts["dropped"] == 0
    assert sink.stats()["holder"] is None
    wall_ms[0] += 10
    send(7)
    assert plugin._counts["accepted"] == 1
    wall_ms[0] += 90
    if boundary == "resume":
        assert plugin.dispatch("pause", {})["state"] == "paused"
        assert len(writes) == 2  # initial command and pause brake
        wall_ms[0] -= 60
        assert plugin.dispatch("resume", {})["state"] == "running"
    else:
        assert plugin.dispatch(boundary, dict(args, dry_run=False))["dry_run"] is False
        assert not writes
    assert plugin._sink is sink
    before = len(writes)
    assert "predates" in send(8)["reason"]
    wall_ms[0] += 10
    if boundary == "resume":
        assert "predates" in send(8)["reason"]  # still behind the pause barrier
        wall_ms[0] += 60
    assert "seq 7" in send(7)["reason"]
    assert "outranked" in send(8, source="other", priority=1)["reason"]
    assert plugin._counts["accepted"] == 1 and len(writes) == before
    assert send(8)["verdict"] == "APPLIED"
    assert len(writes) == before + 1 and plugin._last_command[5] == pytest.approx(.2)
    # A redundant resume must not disable the current command's brake.
    assert plugin.dispatch("resume", {})["state"] == "running"
    mono[0] += .21
    wall_ms[0] += 210
    plugin._tick()
    plugin._tick()
    assert len(writes) == before + 2 and plugin._last["verdict"] == "HOLD"
    plugin.stop()


def test_remapped_navi_port_zero_needs_consistent_head_tags_every_frame(monkeypatch):
    plugin = _make_plugin(dry_run=False)
    plugin._cmd_pub, writes = _install_fake_bodyctrl(monkeypatch)
    monkeypatch.setattr(plugin, "_open_ros", lambda _topic: None)
    monkeypatch.setattr(plugin, "_start_watchdog", lambda: None)
    assert plugin.dispatch("start", {"input_topic": "/lab/port_zero"})["state"] == "running"
    _advance_wall(monkeypatch)
    plugin._on_head_status(_status_msg())
    plugin._on_power_status(_power_msg())
    for seq in (1, 2):
        msg = dict(_twist_msg(0, .2, seq=seq), source="mcp__actucore__navi",
                   format="control/head_velocity", resource="head")
        if seq == 1:
            msg["control_interface"] = HS.build_descriptor()
        else:
            for key in ("format", "resource"):
                missing = msg.copy()
                del missing[key]
                plugin._on_message(types.SimpleNamespace(data=json.dumps(missing)))
                assert plugin._last["verdict"] == "REJECTED" and len(writes) == 1
        plugin._on_message(types.SimpleNamespace(data=json.dumps(msg)))
        assert plugin._last["verdict"] == "APPLIED" and len(writes) == seq
    plugin.stop()


def test_hold_still_brakes_on_stale_head_status_but_respects_estop(monkeypatch):
    pub, published = _install_fake_bodyctrl(monkeypatch)
    now = [1500.0]
    monkeypatch.setattr(HS.time, "monotonic", lambda: now[0])

    plugin = _make_plugin(dry_run=False, expected_hz=10.0)
    monkeypatch.setattr(plugin, "_open_ros", lambda _topic: None)
    monkeypatch.setattr(plugin, "_start_watchdog", lambda: None)
    plugin._cmd_pub = pub
    assert plugin.dispatch("start", {"input_topic": TEST_INPUT_TOPIC})["state"] == "running"

    plugin._on_head_status(_status_msg(roll=0.0, pitch=0.02, yaw=-0.03))
    plugin._on_power_status(_power_msg())
    plugin._apply([0.0, 0.0, 0.0, 0.0, 0.4, -0.4])
    assert len(published) == 1

    # /head/status goes stale while a command left a lead target ahead of the
    # actual angle -> the watchdog hold must still brake at the last known feedback.
    now[0] += HS.STATUS_MAX_AGE_S + 0.5
    plugin._hold()
    assert len(published) == 2
    by_id = {c.name: c for c in published[-1].cmds}
    assert by_id[2].pos == pytest.approx(0.02)
    assert by_id[3].pos == pytest.approx(-0.03)
    assert plugin._info()["last"]["verdict"] == "HOLD"
    assert plugin._counts["blocked"] == 0
    assert plugin._counts["publish_errors"] == 0

    # An explicit e-stop still suppresses the hold.
    plugin._on_power_status(_power_msg(estop=True))
    plugin._moving_cmd = True
    plugin._hold(source="pause")
    assert len(published) == 2
    assert plugin._last["verdict"] == "BLOCKED"
    assert plugin._counts["blocked"] == 1
    assert plugin._counts["publish_errors"] == 0
    plugin.stop()


def test_safety_block_uses_blocked_counter_not_publish_errors(monkeypatch):
    pub, published = _install_fake_bodyctrl(monkeypatch)
    now = [1600.0]
    monkeypatch.setattr(HS.time, "monotonic", lambda: now[0])

    plugin = _make_plugin(dry_run=False)
    plugin._cmd_pub = pub
    # No power status yet -> blocked; this is not a publish failure.
    plugin._apply([0.0, 0.0, 0.0, 0.0, 0.2, 0.2])
    assert len(published) == 0
    assert plugin._last["verdict"] == "BLOCKED"
    assert plugin._counts["blocked"] == 1
    assert plugin._counts["publish_errors"] == 0


def test_angular_acceleration_is_configurable_and_in_action_schema():
    plugin = _make_plugin(dry_run=True)
    tool = plugin.get_tool()
    # configSchema fields are copied into the action schema (without form defaults)
    assert "angular_acceleration" in tool["inputSchema"]["properties"]
    assert "default" not in tool["inputSchema"]["properties"]["angular_acceleration"]
    assert tool["configSchema"]["properties"]["angular_acceleration"]["default"] == pytest.approx(
        HS.DEFAULT_ANGULAR_ACCEL)

    res = plugin.dispatch("config", {"angular_acceleration": 6.0})
    assert res["state"] == "idle"
    step = res["control_interface"]["limits"]["max_delta_per_step"][0]
    assert step == pytest.approx(6.0 / HS.DEFAULT_HZ)
    assert plugin.dispatch("config", {"angular_acceleration": 0})["state"] == "error"
    assert plugin.dispatch("config", {"angular_acceleration": "fast"})["state"] == "error"


# ── Process-isolated worker facade (`head_servo_process.py`) ─────────────────


def _load_process_module():
    import head_servo_process as HSP
    return HSP


def _make_fake_process_facade(monkeypatch, *, config=None, conflict=None):
    """Build a `head_servo_process.HeadServoPlugin` backed by an in-thread `_child`."""
    import socket
    import threading
    HSP = _load_process_module()
    _install_fake_bodyctrl(monkeypatch)
    monkeypatch.setattr(sys.modules["bodyctrl_msgs.msg"], "MotorStatusMsg", object, raising=False)
    monkeypatch.setattr(sys.modules["bodyctrl_msgs.msg"], "PowerBoardKeyStatus", object, raising=False)

    class _FakeExec:
        def __init__(self):
            self.nodes = []
            self.shut_down = False

        def add_node(self, node):
            self.nodes.append(node)

        def shutdown(self):
            self.shut_down = True

    class _FakeChildROS2:
        def __init__(self):
            self.ctx_tianyi = object()
            self.ctx_core = object()
            self.executor_tianyi = _FakeExec()
            self.executor_core = _FakeExec()
            self.shut_down = False

        def shutdown(self):
            self.shut_down = True
            self.executor_tianyi.shutdown()
            self.executor_core.shutdown()

    class _FakeSub:
        def __init__(self):
            self.destroyed = False

        def destroy(self):
            self.destroyed = True

    class _FakeNode:
        def __init__(self, name, context=None):
            self.name = name
            self.context = context
            self.destroyed = False

        def create_publisher(self, *_a, **_kw):
            return types.SimpleNamespace(publish=lambda _m: None)

        def create_subscription(self, *_a, **_kw):
            return _FakeSub()

        def destroy_subscription(self, sub):
            sub.destroy()
            return True

        def destroy_node(self):
            self.destroyed = True

    class _FakeQoS:
        def __init__(self, **_kw):
            pass

    fake_rclpy = types.ModuleType("rclpy")
    fake_rclpy_node = types.ModuleType("rclpy.node")
    fake_rclpy_node.Node = _FakeNode
    fake_rclpy_qos = types.ModuleType("rclpy.qos")
    fake_rclpy_qos.QoSProfile = _FakeQoS
    fake_rclpy_qos.DurabilityPolicy = types.SimpleNamespace(VOLATILE=0)
    fake_rclpy_qos.HistoryPolicy = types.SimpleNamespace(KEEP_LAST=0)
    fake_rclpy_qos.ReliabilityPolicy = types.SimpleNamespace(BEST_EFFORT=0, RELIABLE=1)
    fake_std_msgs = types.ModuleType("std_msgs")
    fake_std_msgs_msg = types.ModuleType("std_msgs.msg")
    fake_std_msgs_msg.String = object
    monkeypatch.setitem(sys.modules, "rclpy", fake_rclpy)
    monkeypatch.setitem(sys.modules, "rclpy.node", fake_rclpy_node)
    monkeypatch.setitem(sys.modules, "rclpy.qos", fake_rclpy_qos)
    monkeypatch.setitem(sys.modules, "std_msgs", fake_std_msgs)
    monkeypatch.setitem(sys.modules, "std_msgs.msg", fake_std_msgs_msg)

    spawned = []

    class _ThreadProcess:
        def __init__(self, thread):
            self._thread = thread
            self.pid = 424242

        def poll(self):
            return None if self._thread.is_alive() else 0

        def wait(self, timeout=None):
            self._thread.join(timeout=timeout)
            if self._thread.is_alive():
                raise TimeoutError("child thread still alive")
            return 0

        def kill(self):
            pass

    facade = HSP.HeadServoPlugin(
        config or {"dry_run": True},
        "nvidia_desktop",
        ros2=None,
        conflict=conflict,
    )

    def _fake_spawn():
        parent_sock, child_sock = socket.socketpair()
        parent_sock.settimeout(3.0)
        child_fd = child_sock.detach()
        ros_holder = []

        def _factory():
            r = _FakeChildROS2()
            ros_holder.append(r)
            return r

        t = threading.Thread(
            target=HSP._child,
            args=(child_fd,),
            kwargs={"ros2_factory": _factory},
            daemon=True,
        )
        t.start()
        proc = _ThreadProcess(t)
        spawned.append((proc, ros_holder))
        facade._session = "test-session"
        facade._process = proc
        facade._control_socket = parent_sock
        facade._rpc("init", config=facade._config, namespace=facade._namespace)

    monkeypatch.setattr(facade, "_spawn", _fake_spawn)
    return HSP, facade, spawned


def test_process_facade_idle_validation_and_conflict_avoid_spawning(monkeypatch):
    _, facade, spawned = _make_fake_process_facade(
        monkeypatch,
        conflict=lambda: "head_gesture active",
    )
    assert facade.PREFIX == "head_servo"
    assert facade.get_tool()["name"] == "head_servo"
    assert facade.dispatch("unknown_verb", {}) is None
    assert facade.reserves_head() is False

    # Bad topic / config rejected locally without spawning a worker.
    assert facade.dispatch("start", {})["state"] == "error"
    assert facade.dispatch("start", {"input_topic": "relative/topic"})["state"] == "error"
    assert facade.dispatch("config", {"max_wy": -1})["state"] == "error"
    # Conflict also blocks start before spawning.
    res = facade.dispatch("start", {"input_topic": TEST_INPUT_TOPIC})
    assert res["state"] == "error"
    assert "head_gesture" in res["error"]
    assert spawned == []

    # Valid idle config persists locally without spawning.
    cfg_res = facade.dispatch("config", {"max_wz": 0.8, "dry_run": False})
    assert cfg_res["state"] == "idle"
    assert cfg_res["dry_run"] is False
    assert facade._config["max_wz"] == pytest.approx(0.8)
    assert spawned == []


def test_process_worker_full_lifecycle_reservation_and_clean_shutdown(monkeypatch):
    conflict_msg = [""]
    _, facade, spawned = _make_fake_process_facade(
        monkeypatch,
        conflict=lambda: conflict_msg[0],
    )

    started = facade.dispatch("start", {"input_topic": TEST_INPUT_TOPIC, "max_wz": 0.9})
    assert started["state"] == "running"
    assert started["worker"]["mode"] == "process_worker"
    assert started["worker"]["alive"] is True
    assert facade.reserves_head() is True
    assert len(spawned) == 1

    # Rejected topic change while running must NOT drop head reservation.
    bad_start = facade.dispatch("start", {"input_topic": "/other/topic"})
    assert bad_start["state"] == "error"
    assert facade.reserves_head() is True

    # Live config updates worker and syncs local config for future restarts.
    cfg = facade.dispatch("config", {"max_lead_deg": 5.0})
    assert cfg["state"] == "running"
    assert cfg["limits_deg"]["max_lead"] == pytest.approx(5.0)
    assert facade._config["max_lead_deg"] == pytest.approx(5.0)

    # Pause releases reservation; conflict blocks resume; clearing conflict allows resume.
    paused = facade.dispatch("pause", {})
    assert paused["state"] == "paused"
    assert facade.reserves_head() is False

    conflict_msg[0] = "head_gesture active"
    blocked_resume = facade.dispatch("resume", {})
    assert blocked_resume["state"] == "error"
    assert facade.reserves_head() is False

    conflict_msg[0] = ""
    resumed = facade.dispatch("resume", {})
    assert resumed["state"] == "running"
    assert facade.reserves_head() is True

    # Stop shuts down worker cleanly and destroys child ROS runtime.
    stopped = facade.stop()
    assert stopped == {"state": "idle"}
    assert facade.reserves_head() is False
    assert spawned[0][1][0].shut_down is True


def test_process_worker_crash_faults_and_recovers_on_stop(monkeypatch):
    _, facade, spawned = _make_fake_process_facade(monkeypatch)
    assert facade.dispatch("start", {"input_topic": TEST_INPUT_TOPIC})["state"] == "running"
    assert facade.reserves_head() is True

    # Simulate unexpected worker exit by closing control socket and marking process exited.
    facade._control_socket.close()
    monkeypatch.setattr(facade._process, "poll", lambda: 1)
    monkeypatch.setattr(facade, "_terminate_group", lambda: None)
    # Head reservation must release immediately before any follow-up RPC runs.
    assert facade.reserves_head() is False

    info = facade.dispatch("info", {})
    assert info["state"] == "error"
    assert "error" not in info  # info() never sets top-level "error"
    assert info["last_error"]
    assert info["worker"]["alive"] is False
    assert facade.reserves_head() is False

    # Non-info action surfaces top-level error while faulted.
    paused = facade.dispatch("pause", {})
    assert paused["state"] == "error"
    assert paused["error"]

    # stop() clears fault and allows a fresh start.
    assert facade.stop() == {"state": "idle"}
    restarted = facade.dispatch("start", {"input_topic": TEST_INPUT_TOPIC})
    assert restarted["state"] == "running"
    assert len(spawned) == 2
    assert facade.stop() == {"state": "idle"}


def test_process_facade_wired_in_main_and_dockerfile():
    driver_dir = Path(__file__).resolve().parents[1]
    main_text = (driver_dir / "main.py").read_text(encoding="utf-8")
    dockerfile_text = (driver_dir / "Dockerfile").read_text(encoding="utf-8")
    assert "from head_servo_process import HeadServoPlugin" in main_text
    assert "head_servo_process.py" in dockerfile_text
    assert "servo_ipc.py" in dockerfile_text


def test_safety_blocks_when_single_motor_goes_stale_while_others_update(monkeypatch):
    pub, published = _install_fake_bodyctrl(monkeypatch)
    now = [1700.0]
    monkeypatch.setattr(HS.time, "monotonic", lambda: now[0])

    plugin = _make_plugin(dry_run=False)
    plugin._cmd_pub = pub
    plugin._on_power_status(_power_msg())
    plugin._on_head_status(_status_msg(roll=0.0, pitch=0.0, yaw=0.0))

    # Advance past STATUS_MAX_AGE_S while only roll (1) and yaw (3) keep updating;
    # motor 2 (pitch) stops appearing in MotorStatusMsg.
    now[0] += HS.STATUS_MAX_AGE_S + 0.2
    plugin._on_power_status(_power_msg())
    partial = types.SimpleNamespace(
        status=[
            types.SimpleNamespace(name=1, pos=0.0, speed=0.0, current=0.0, error=0),
            types.SimpleNamespace(name=3, pos=0.1, speed=0.0, current=0.0, error=0),
        ]
    )
    plugin._on_head_status(partial)

    plugin._apply([0.0, 0.0, 0.0, 0.0, 0.2, 0.2])
    assert len(published) == 0
    assert plugin._last["verdict"] == "BLOCKED"
    assert "motor 2" in plugin._last["reason"]
