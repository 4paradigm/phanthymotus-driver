"""Unit tests for EngineAI T800 `head_servo` continuous angular-velocity card."""

from __future__ import annotations

import importlib
import math
import sys
import threading
import time
import types
from pathlib import Path

import pytest

DRIVER = Path(__file__).resolve().parents[1]
REPO = DRIVER.parents[1]
for path in (str(REPO), str(DRIVER)):
    if path not in sys.path:
        sys.path.insert(0, path)

import head_servo as HS

from common.control import ControlSink, Verdict


class FakeState:
    """Minimal stand-in for StatePlugin exposing joints, motion_state, battery and faults."""

    def __init__(
        self,
        *,
        pitch: float = 0.0,
        yaw: float = 0.0,
        joints_age: float = 0.02,
        joints_stale: bool = False,
        motion: str = "lower_body_balance",
        motion_stale: bool = False,
        battery_enabled: bool = True,
        battery_stale: bool = False,
        power_error_code: int = 0,
        faults_stale: bool = False,
        offline_joints: list[int] | None = None,
        disabled_joints: list[int] | None = None,
        motor_errors: list[dict] | None = None,
        hot_motors: list[dict] | None = None,
    ):
        self.positions = [0.0] * 25
        self.positions[HS.HEAD_PITCH_INDEX] = pitch
        self.positions[HS.HEAD_YAW_INDEX] = yaw
        self.joints_age = joints_age
        self.joints_stale = joints_stale
        self.motion = motion
        self.motion_stale = motion_stale
        self.battery_enabled = battery_enabled
        self.battery_stale = battery_stale
        self.power_error_code = power_error_code
        self.faults_stale = faults_stale
        self.offline_joints = list(offline_joints or [])
        self.disabled_joints = list(disabled_joints or [])
        self.motor_errors = list(motor_errors or [])
        self.hot_motors = list(hot_motors or [])

    def current_motion(self) -> tuple[str, list[str]]:
        return self.motion, ["passive", "lower_body_balance", "rl_basic"]

    def dispatch(self, name: str, _args: dict) -> dict:
        if name == "motion_state":
            return {
                "current_motion_task": self.motion,
                "stale": self.motion_stale,
            }
        if name == "joints":
            return {
                "joints": [
                    {
                        "idx": idx,
                        "name": (
                            "J23_HEAD_PITCH"
                            if idx == HS.HEAD_PITCH_INDEX
                            else "J24_HEAD_YAW"
                            if idx == HS.HEAD_YAW_INDEX
                            else f"J{idx:02d}"
                        ),
                        "q": q,
                        "dq": 0.0,
                        "tau": 0.0,
                    }
                    for idx, q in enumerate(self.positions)
                ],
                "age_sec": self.joints_age,
                "stale": self.joints_stale,
            }
        if name == "battery":
            return {
                "enabled": self.battery_enabled,
                "error_code": self.power_error_code,
                "stale": self.battery_stale,
            }
        if name == "fault_summary":
            return {
                "state": "ok",
                "offline_joints": list(self.offline_joints),
                "disabled_joints": list(self.disabled_joints),
                "motor_errors": list(self.motor_errors),
                "hot_motors": list(self.hot_motors),
                "power_error_code": self.power_error_code,
                "source_stale": self.faults_stale,
            }
        return {}


def _install_fake_interface_protocol(monkeypatch, *, fail_on_publish: list[bool] | None = None):
    published = []
    should_fail = fail_on_publish if fail_on_publish is not None else [False]

    class Header:
        def __init__(self):
            self.stamp = None

    class JointOverrideCommand:
        def __init__(self):
            self.header = Header()
            self.weight = 0.0
            self.joint_indices = []
            self.position = []
            self.velocity = []
            self.feed_forward_torque = []
            self.torque = []
            self.stiffness = []
            self.damping = []

    class FakePub:
        def publish(self, msg):
            if should_fail[0]:
                raise RuntimeError("dds publish failure")
            published.append(msg)

    pkg = types.ModuleType("interface_protocol")
    msg_mod = types.ModuleType("interface_protocol.msg")
    msg_mod.JointOverrideCommand = JointOverrideCommand
    pkg.msg = msg_mod
    monkeypatch.setitem(sys.modules, "interface_protocol", pkg)
    monkeypatch.setitem(sys.modules, "interface_protocol.msg", msg_mod)
    return FakePub(), published


def _twist_msg(wy: float, wz: float, seq: int = 1, now_ms: int | None = None, vx: float = 0.0):
    ts = int(time.time() * 1000) if now_ms is None else now_ms
    return {
        "schema": "motus.control/1",
        "seq": seq,
        "stamp_ms": ts,
        "obs_stamp_ms": ts,
        "ttl_ms": 200,
        "priority": 50,
        "source": "mcp__actucore__navi",
        "mode": "twist",
        "dof": 6,
        "values": [vx, 0.0, 0.0, 0.0, wy, wz],
    }


def _make_plugin(*, state=None, conflict=None, **cfg):
    return HS.HeadServoPlugin(
        cfg,
        "ubuntu",
        ros2=types.SimpleNamespace(),
        state=state,
        conflict=conflict,
    )


def test_descriptor_and_tool_contract():
    plugin = _make_plugin(state=FakeState())
    assert plugin.PREFIX == "head_servo"
    tool = plugin.get_tool()
    assert tool["name"] == "head_servo"
    assert tool["type"] == "actuator"
    assert tool["inputSchema"]["x-resource"] == ["head"]
    assert tool["inputSchema"]["x-hooks"]["on_interrupt_motion"] == {"action": "pause"}
    assert tool["topic_in"][0]["format"] == "control/head_velocity"
    assert "topic_out" not in tool

    info = plugin.dispatch("info", {})
    assert info["state"] == "idle"
    assert info["topic_in"] == [{"topic": HS.INPUT_TOPIC, "format": "control/head_velocity"}]
    assert info["max_ttl_ms"] == HS.MAX_TTL_MS
    assert "activity_topic" not in info
    assert "topic_out" not in info
    desc = info["control_interface"]
    assert desc["control_interface"] == "motus.control/1"
    assert desc["mode"] == "twist"
    assert desc["dof"] == 6
    assert desc["limits"]["lower"][:4] == [0.0, 0.0, 0.0, 0.0]
    assert desc["limits"]["upper"][:4] == [0.0, 0.0, 0.0, 0.0]
    assert desc["limits"]["upper"][4] == pytest.approx(HS.DEFAULT_MAX_WY)
    assert desc["limits"]["upper"][5] == pytest.approx(HS.DEFAULT_MAX_WZ)


def test_control_sink_rejects_linear_vx_and_accepts_wy_wz():
    plugin = _make_plugin(dry_run=True, state=FakeState())
    sink = ControlSink(
        plugin._parsed_descriptor,
        plugin._apply,
        on_watchdog=plugin._hold,
        on_abort=plugin._hold,
    )

    bad = sink.submit(_twist_msg(0.0, 0.0, seq=1, vx=0.2))
    assert bad.verdict is Verdict.REJECTED

    ok = sink.submit(_twist_msg(0.2, -0.3, seq=2))
    assert ok.applied
    assert plugin._counts["dry_run_commands"] == 1


def test_control_sink_requires_fresh_observation_and_bounded_ttl(monkeypatch):
    import json as _json

    plugin = _make_plugin(dry_run=True, state=FakeState())
    monkeypatch.setattr(plugin, "_open_ros", lambda _topic: None)
    monkeypatch.setattr(plugin, "_start_watchdog", lambda: None)

    started = plugin.dispatch("start", {})
    assert started["state"] == "running"
    assert plugin._sink is not None

    try:
        now_ms = int(time.time() * 1000)

        # 1) Missing obs_stamp_ms must be rejected.
        missing_obs = _twist_msg(0.2, -0.2, seq=1, now_ms=now_ms)
        missing_obs.pop("obs_stamp_ms")
        plugin._on_message(types.SimpleNamespace(data=_json.dumps(missing_obs)))
        assert plugin._counts["rejected"] == 1
        assert plugin._counts["accepted"] == 0
        assert "obs_stamp_ms" in plugin._last_error

        # 2) Explicit null obs_stamp_ms must be rejected.
        null_obs = _twist_msg(0.2, -0.2, seq=2, now_ms=now_ms)
        null_obs["obs_stamp_ms"] = None
        plugin._on_message(types.SimpleNamespace(data=_json.dumps(null_obs)))
        assert plugin._counts["rejected"] == 2
        assert plugin._counts["accepted"] == 0

        # 3) Stale observation older than MAX_OBS_AGE_MS must be dropped.
        stale_obs = _twist_msg(0.2, -0.2, seq=3, now_ms=now_ms)
        stale_obs["obs_stamp_ms"] = now_ms - (HS.MAX_OBS_AGE_MS + 100)
        plugin._on_message(types.SimpleNamespace(data=_json.dumps(stale_obs)))
        assert plugin._counts["dropped"] == 1
        assert plugin._counts["accepted"] == 0
        assert "observation" in plugin._last["reason"]

        # 4) Excessive ttl_ms (> MAX_TTL_MS) must be rejected.
        huge_ttl = _twist_msg(0.2, -0.2, seq=4, now_ms=now_ms)
        huge_ttl["ttl_ms"] = HS.MAX_TTL_MS + 500
        plugin._on_message(types.SimpleNamespace(data=_json.dumps(huge_ttl)))
        assert plugin._counts["rejected"] == 3
        assert plugin._counts["accepted"] == 0
        assert "ttl_ms" in plugin._last_error

        # 5) Future command stamp beyond tolerance must be rejected.
        future_cmd = _twist_msg(
            0.2, -0.2, seq=5, now_ms=now_ms + HS.FUTURE_TOLERANCE_MS + 200
        )
        plugin._on_message(types.SimpleNamespace(data=_json.dumps(future_cmd)))
        assert plugin._counts["rejected"] == 4
        assert plugin._counts["accepted"] == 0

        # 6) Fresh observation and bounded ttl_ms pass cleanly.
        fresh_msg = _twist_msg(0.2, -0.2, seq=6)
        plugin._on_message(types.SimpleNamespace(data=_json.dumps(fresh_msg)))
        assert plugin._counts["accepted"] == 1
        plugin._tick()
        assert plugin._counts["dry_run_commands"] == 1
    finally:
        plugin.stop()


def test_watchdog_resume_activity_wired_to_motion_events(monkeypatch):
    import json as _json

    pub, published = _install_fake_interface_protocol(monkeypatch)
    now_mono = [100.0]
    monkeypatch.setattr(HS.time, "monotonic", lambda: now_mono[0])
    import common.control.sink as _sink_mod

    monkeypatch.setattr(_sink_mod, "_monotonic_ms", lambda: int(now_mono[0] * 1000))

    rclpy_mod = types.ModuleType("rclpy")
    rclpy_mod.__path__ = []
    exec_mod = types.ModuleType("rclpy.executors")
    ctx_mod = types.ModuleType("rclpy.context")
    ctx_mod.Context = object
    node_mod = types.ModuleType("rclpy.node")
    node_mod.Node = object
    qos_mod = types.ModuleType("rclpy.qos")
    qos_mod.QoSProfile = lambda **kwargs: types.SimpleNamespace(**kwargs)
    qos_mod.ReliabilityPolicy = types.SimpleNamespace(BEST_EFFORT=1, RELIABLE=2)
    qos_mod.HistoryPolicy = types.SimpleNamespace(KEEP_LAST=1)
    qos_mod.DurabilityPolicy = types.SimpleNamespace(VOLATILE=1)
    rclpy_mod.executors = exec_mod
    rclpy_mod.context = ctx_mod
    rclpy_mod.node = node_mod
    rclpy_mod.qos = qos_mod
    monkeypatch.setitem(sys.modules, "rclpy", rclpy_mod)
    monkeypatch.setitem(sys.modules, "rclpy.executors", exec_mod)
    monkeypatch.setitem(sys.modules, "rclpy.context", ctx_mod)
    monkeypatch.setitem(sys.modules, "rclpy.node", node_mod)
    monkeypatch.setitem(sys.modules, "rclpy.qos", qos_mod)

    class FakeString:
        def __init__(self):
            self.data = ""

    std_pkg = types.ModuleType("std_msgs")
    std_pkg.__path__ = []
    std_msg = types.ModuleType("std_msgs.msg")
    std_msg.String = FakeString
    std_msg.UInt8MultiArray = object
    std_pkg.msg = std_msg
    monkeypatch.setitem(sys.modules, "std_msgs", std_pkg)
    monkeypatch.setitem(sys.modules, "std_msgs.msg", std_msg)

    sys.modules.pop("main", None)
    MAIN = importlib.import_module("main")
    sys.modules.pop("device", None)
    DEVICE = importlib.import_module("device")

    assert "head_servo" in DEVICE.MotionEventsPlugin._MOTION_TOOLS
    assert "head" in DEVICE.MotionEventsPlugin._MOTION_TOOLS

    recorded_motion_events = []

    class RecordingMotionEvents:
        def record_event(self, **kwargs):
            recorded_motion_events.append(kwargs)
            return kwargs

    bundle = object.__new__(MAIN.T800DeviceBundle)
    bundle._motion_events = RecordingMotionEvents()
    bundle._motion_interrupt_group = None
    bundle._head_command_lock = threading.RLock()

    state = FakeState(motion="lower_body_balance")
    servo = HS.HeadServoPlugin(
        {"dry_run": False, "expected_hz": 10.0},
        "ubuntu",
        ros2=types.SimpleNamespace(),
        state=state,
        on_activity=bundle._report_head_servo_activity,
    )
    monkeypatch.setattr(servo, "_open_ros", lambda _topic: None)
    monkeypatch.setattr(servo, "_start_watchdog", lambda: None)
    servo._cmd_pub = pub

    try:
        started = servo.dispatch("start", {"confirm": True})
        assert started["state"] == "running"

        # 1) Activate control sink with an initial valid command.
        servo._on_message(types.SimpleNamespace(data=_json.dumps(_twist_msg(0.2, -0.2, seq=1))))
        servo._tick()
        assert len(published) == 1
        assert recorded_motion_events == []

        # 2) Silence beyond WATCHDOG_MS triggers watchdog_hold once on MotionEvents.
        now_mono[0] += (HS.WATCHDOG_MS + 100) / 1000.0
        servo._tick()
        now_mono[0] += (HS.WATCHDOG_MS + 100) / 1000.0
        servo._tick()

        assert servo._info()["holding_state"] == "watchdog_hold"
        assert [e["event_type"] for e in recorded_motion_events] == ["watchdog_hold"]
        assert recorded_motion_events[0]["source_tool"] == "head_servo"
        assert recorded_motion_events[0]["severity"] == "warning"
        assert recorded_motion_events[0]["phase"] == "holding"

        # 3) Safety-blocked command while holding must NOT announce resume.
        state.motion = "pd_stand"
        servo._on_message(types.SimpleNamespace(data=_json.dumps(_twist_msg(0.2, -0.2, seq=2))))
        assert servo._info()["holding_state"] == "watchdog_hold"
        assert [e["event_type"] for e in recorded_motion_events] == ["watchdog_hold"]

        # 4) Return to lower_body_balance and send two fresh valid commands ->
        #    resumed_from_watchdog emitted exactly ONCE to MotionEvents.
        state.motion = "lower_body_balance"
        now_mono[0] += 0.1
        servo._on_message(types.SimpleNamespace(data=_json.dumps(_twist_msg(0.2, -0.2, seq=3))))
        servo._tick()
        now_mono[0] += 0.1
        servo._on_message(types.SimpleNamespace(data=_json.dumps(_twist_msg(0.2, -0.2, seq=4))))
        servo._tick()

        assert servo._info()["holding_state"] == ""
        assert [e["event_type"] for e in recorded_motion_events] == [
            "watchdog_hold",
            "resumed_from_watchdog",
        ]
        resume_ev = recorded_motion_events[-1]
        assert resume_ev["source_tool"] == "head_servo"
        assert resume_ev["severity"] == "warning"
        assert resume_ev["phase"] == "resumed"
    finally:
        servo.stop()


def test_velocity_integration_publishes_clamped_head_override(monkeypatch):
    pub, published = _install_fake_interface_protocol(monkeypatch)
    now = [100.0]
    monkeypatch.setattr(HS.time, "monotonic", lambda: now[0])

    state = FakeState(pitch=0.0, yaw=0.0)
    plugin = _make_plugin(
        dry_run=False, expected_hz=10.0, control_rate_hz=50.0, max_lead_deg=8.0, state=state
    )
    plugin._cmd_pub = pub

    # 执行首周期使用 50Hz 的 0.02s，与输入期望 10Hz 分离。
    plugin._apply([0.0, 0.0, 0.0, 0.0, 0.5, -0.8])
    assert len(published) == 1
    msg = published[-1]
    assert msg.weight == pytest.approx(1.0)
    assert list(msg.joint_indices) == [23, 24]
    assert msg.position[0] == pytest.approx(0.01, abs=1e-4)
    assert msg.position[1] == pytest.approx(-0.016, abs=1e-4)
    assert msg.stiffness == [100.0, 100.0]
    assert msg.damping == [3.0, 3.0]
    assert plugin._override_active is True

    # Keep commanding while actual head stays at 0 -> lead clamp caps at 8 deg.
    for _ in range(10):
        now[0] += 0.1
        plugin._apply([0.0, 0.0, 0.0, 0.0, 0.5, -0.8])
    max_lead = math.radians(8.0)
    assert published[-1].position[0] == pytest.approx(max_lead, abs=1e-4)
    assert published[-1].position[1] == pytest.approx(-max_lead, abs=1e-4)

    # 显式零速必须真实下发保持，不能只改软件 target。
    count_before = len(published)
    now[0] += 0.1
    plugin._apply([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    assert len(published) == count_before + 1
    assert published[-1].velocity == [0.0, 0.0]
    assert published[-1].position == [0.0, 0.0]
    assert plugin._target_rad[HS.HEAD_PITCH_INDEX] == pytest.approx(0.0)
    assert plugin._target_rad[HS.HEAD_YAW_INDEX] == pytest.approx(0.0)


def test_soft_limits_clamp_pitch_and_yaw(monkeypatch):
    pub, published = _install_fake_interface_protocol(monkeypatch)
    now = [100.0]
    monkeypatch.setattr(HS.time, "monotonic", lambda: now[0])

    state = FakeState(pitch=math.radians(9.5), yaw=math.radians(29.5))
    plugin = _make_plugin(
        dry_run=False,
        expected_hz=10.0,
        control_rate_hz=50.0,
        pitch_min_deg=-10.0,
        pitch_max_deg=10.0,
        yaw_min_deg=-30.0,
        yaw_max_deg=30.0,
        max_lead_deg=20.0,
        state=state,
    )
    plugin._cmd_pub = pub

    plugin._apply([0.0, 0.0, 0.0, 0.0, 0.6, 1.0])
    assert published[-1].position[0] == pytest.approx(math.radians(10.0), abs=1e-4)
    assert published[-1].position[1] == pytest.approx(math.radians(30.0), abs=1e-4)


def test_safety_blocks_wrong_mode_stale_joints_power_and_head_faults(monkeypatch):
    pub, published = _install_fake_interface_protocol(monkeypatch)
    state = FakeState(motion="pd_stand")
    plugin = _make_plugin(dry_run=False, state=state)
    plugin._cmd_pub = pub

    # Wrong motion state -> blocked.
    plugin._apply([0.0, 0.0, 0.0, 0.0, 0.2, 0.2])
    assert len(published) == 0
    assert "lower_body_balance" in plugin._last_error

    # Stale joint state -> blocked.
    state.motion = "lower_body_balance"
    state.joints_stale = True
    plugin._apply([0.0, 0.0, 0.0, 0.0, 0.2, 0.2])
    assert len(published) == 0
    assert "joint_state" in plugin._last_error

    # Head motor offline -> blocked (non-head motor fault should not block head_servo).
    state.joints_stale = False
    state.offline_joints = [23]
    plugin._apply([0.0, 0.0, 0.0, 0.0, 0.2, 0.2])
    assert len(published) == 0
    assert "offline" in plugin._last_error

    # Power disabled -> blocked.
    state.offline_joints = []
    state.battery_enabled = False
    plugin._apply([0.0, 0.0, 0.0, 0.0, 0.2, 0.2])
    assert len(published) == 0
    assert "power" in plugin._last_error

    # Healthy -> publishes, then switching out of lower_body_balance releases override.
    state.battery_enabled = True
    plugin._apply([0.0, 0.0, 0.0, 0.0, 0.2, -0.2])
    assert len(published) == 1
    assert published[-1].weight == pytest.approx(1.0)

    state.motion = "passive"
    plugin._apply([0.0, 0.0, 0.0, 0.0, 0.2, -0.2])
    assert len(published) == 2
    assert published[-1].weight == pytest.approx(0.0)
    assert plugin._override_active is False


def test_safety_fails_closed_on_stale_battery_fault_summary_and_motion_state(monkeypatch):
    pub, published = _install_fake_interface_protocol(monkeypatch)
    state = FakeState()
    plugin = _make_plugin(dry_run=False, state=state)
    plugin._cmd_pub = pub

    # 1) Stale battery blocks before any publish.
    state.battery_stale = True
    plugin._apply([0.0, 0.0, 0.0, 0.0, 0.2, -0.2])
    assert len(published) == 0
    assert "power_info" in plugin._last_error
    assert plugin._last["verdict"] == "BLOCKED"
    state.battery_stale = False

    # 2) Stale fault_summary blocks before any publish.
    state.faults_stale = True
    plugin._apply([0.0, 0.0, 0.0, 0.0, 0.2, -0.2])
    assert len(published) == 0
    assert "fault_summary" in plugin._last_error
    assert plugin._last["verdict"] == "BLOCKED"
    state.faults_stale = False

    # 3) Stale motion_state blocks before any publish.
    state.motion_stale = True
    plugin._apply([0.0, 0.0, 0.0, 0.0, 0.2, -0.2])
    assert len(published) == 0
    assert "motion_state" in plugin._last_error
    assert plugin._last["verdict"] == "BLOCKED"
    state.motion_stale = False

    # 4) Once active override is established, stale battery releases override (weight=0.0).
    plugin._apply([0.0, 0.0, 0.0, 0.0, 0.2, -0.2])
    assert len(published) == 1
    assert published[-1].weight == pytest.approx(1.0)
    assert plugin._override_active is True

    state.battery_stale = True
    plugin._apply([0.0, 0.0, 0.0, 0.0, 0.2, -0.2])
    assert len(published) == 2
    assert published[-1].weight == pytest.approx(0.0)
    assert plugin._override_active is False
    state.battery_stale = False

    # 5) Re-activate override, then stale fault_summary releases override (weight=0.0).
    plugin._apply([0.0, 0.0, 0.0, 0.0, 0.2, -0.2])
    assert len(published) == 3
    assert published[-1].weight == pytest.approx(1.0)
    assert plugin._override_active is True

    state.faults_stale = True
    plugin._apply([0.0, 0.0, 0.0, 0.0, 0.2, -0.2])
    assert len(published) == 4
    assert published[-1].weight == pytest.approx(0.0)
    assert plugin._override_active is False


def test_pause_stop_halt_dry_run_switch_and_fail_closed_release(monkeypatch):
    fail_flag = [False]
    pub, published = _install_fake_interface_protocol(monkeypatch, fail_on_publish=fail_flag)
    state = FakeState()
    plugin = _make_plugin(dry_run=False, state=state)
    plugin._cmd_pub = pub
    plugin._running = True

    # Activate hardware override.
    plugin._apply([0.0, 0.0, 0.0, 0.0, 0.3, 0.3])
    assert plugin._override_active is True
    assert published[-1].weight == pytest.approx(1.0)

    # Switching back to dry_run=True releases active hardware override first.
    res_cfg = plugin.dispatch("config", {"dry_run": True})
    assert res_cfg["dry_run"] is True
    assert plugin._override_active is False
    assert published[-1].weight == pytest.approx(0.0)

    # Re-enable live output, activate override, then simulate failed release on pause.
    res_live = plugin.dispatch("config", {"dry_run": False, "confirm": True})
    assert res_live["dry_run"] is False
    plugin._apply([0.0, 0.0, 0.0, 0.0, 0.2, -0.2])
    assert plugin._override_active is True

    fail_flag[0] = True
    plugin.halt()
    assert plugin._release_failed is True
    assert plugin.motion_active() is True
    assert plugin.reserves_head() is True
    # Resume is refused while previous release failed.
    denied = plugin.dispatch("resume", {"confirm": True})
    assert denied["state"] == "error"

    # Once DDS recovers, stop succeeds and clears fail-closed gate.
    fail_flag[0] = False
    stopped = plugin.stop()
    assert stopped["state"] == "idle"
    assert plugin._release_failed is False
    assert plugin.motion_active() is False
    assert published[-1].weight == pytest.approx(0.0)


def test_config_validation_rejects_invalid_limits():
    plugin = _make_plugin(state=FakeState())
    res = plugin.dispatch("config", {"pitch_max_deg": 40.0})
    assert res["state"] == "error"
    res2 = plugin.dispatch("config", {"yaw_max_deg": 80.0})
    assert res2["state"] == "error"
    res3 = plugin.dispatch("config", {"dry_run": "yes"})
    assert res3["state"] == "error"
    # Enabling live output without confirm=true must be rejected.
    res_no_confirm = plugin.dispatch("config", {"dry_run": False, "max_wy": 0.8})
    assert res_no_confirm["state"] == "error"
    assert "confirm=true" in res_no_confirm["error"]
    assert plugin._dry_run is True
    res4 = plugin.dispatch("config", {"dry_run": False, "max_wy": 0.8, "confirm": True})
    assert res4["state"] == "idle"
    assert res4["dry_run"] is False
    assert res4["control_interface"]["limits"]["upper"][4] == pytest.approx(0.8)


def test_live_output_requires_explicit_confirm_true(monkeypatch):
    state = FakeState()
    plugin = _make_plugin(dry_run=True, state=state)
    monkeypatch.setattr(plugin, "_open_ros", lambda _topic: None)
    monkeypatch.setattr(plugin, "_start_watchdog", lambda: None)

    tool = plugin.get_tool()
    assert "confirm" in tool["inputSchema"]["properties"]
    assert "confirm" in tool["inputSchema"]["x-action-params"]["start"]["params"]
    assert "confirm" in tool["inputSchema"]["x-action-params"]["config"]["params"]
    assert "confirm" in tool["inputSchema"]["x-action-params"]["resume"]["params"]

    # Refusal on config/start without confirm=true (missing, False, or non-bool string).
    for bad_args in (
        {"dry_run": False},
        {"dry_run": False, "confirm": False},
        {"dry_run": False, "confirm": "true"},
    ):
        r_cfg = plugin.dispatch("config", bad_args)
        assert r_cfg["state"] == "error"
        assert plugin._dry_run is True
        r_start = plugin.dispatch("start", bad_args)
        assert r_start["state"] == "error"
        assert plugin._running is False

    # Pre-configured dry_run=False still requires confirm=true on start and resume.
    live_plugin = _make_plugin(dry_run=False, state=state)
    monkeypatch.setattr(live_plugin, "_open_ros", lambda _topic: None)
    monkeypatch.setattr(live_plugin, "_start_watchdog", lambda: None)

    assert live_plugin.dispatch("start", {})["state"] == "error"
    assert live_plugin._running is False

    started = live_plugin.dispatch("start", {"confirm": True})
    assert started["state"] == "running"
    assert live_plugin.dispatch("pause", {})["state"] == "paused"
    assert live_plugin.dispatch("resume", {})["state"] == "error"
    assert live_plugin.dispatch("resume", {"confirm": True})["state"] == "running"
    live_plugin.stop()


def test_safety_blocked_messages_do_not_advance_sink_ramp_or_watchdog(monkeypatch):
    import json as _json

    pub, published = _install_fake_interface_protocol(monkeypatch)
    now_mono = [100.0]
    monkeypatch.setattr(HS.time, "monotonic", lambda: now_mono[0])

    state = FakeState(motion="pd_stand")
    plugin = _make_plugin(
        dry_run=False,
        expected_hz=15.0,
        angular_acceleration=3.0,
        max_wy=0.6,
        max_wz=1.0,
        state=state,
    )
    monkeypatch.setattr(plugin, "_open_ros", lambda _topic: None)
    monkeypatch.setattr(plugin, "_start_watchdog", lambda: None)
    plugin._cmd_pub = pub

    started = plugin.dispatch("start", {"confirm": True})
    assert started["state"] == "running"
    assert plugin._sink is not None

    # Feed multiple valid high-speed commands while safety gate is closed (pd_stand).
    # None may be submitted to ControlSink, advance its ramp baseline, or publish.
    for seq in range(1, 6):
        raw = types.SimpleNamespace(data=_json.dumps(_twist_msg(0.6, 1.0, seq=seq)))
        plugin._on_message(raw)
        now_mono[0] += 0.07

    assert len(published) == 0
    assert plugin._counts["accepted"] == 0
    assert plugin._counts["publish_errors"] == 5
    assert plugin._last["verdict"] == "BLOCKED"
    assert plugin._sink._active is False
    assert plugin._sink._last_values == (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)

    # 开门后由共享 ControlSink 按公开描述符 max_delta_per_step = 3.0 / 15.0 = 0.2 rad/s 钳位起坡。
    state.motion = "lower_body_balance"
    raw_open = types.SimpleNamespace(data=_json.dumps(_twist_msg(0.6, 1.0, seq=6)))
    plugin._on_message(raw_open)
    assert len(published) == 0
    assert plugin._sink.counters.get("clamped") == 1
    assert plugin._sink._last_values == pytest.approx((0.0, 0.0, 0.0, 0.0, 0.2, 0.2))
    plugin._tick()

    assert len(published) == 1
    assert plugin._counts["accepted"] == 1
    assert published[-1].velocity[0] == pytest.approx(0.2, abs=1e-4)
    assert published[-1].velocity[1] == pytest.approx(0.2, abs=1e-4)

    # 第二条同类高速度指令继续由 ControlSink 从 0.2 钳位至 0.4，不绕过共享描述符。
    now_mono[0] += 0.07
    plugin._on_message(types.SimpleNamespace(data=_json.dumps(_twist_msg(0.6, 1.0, seq=7))))
    assert plugin._sink.counters.get("clamped") == 2
    assert plugin._sink._last_values == pytest.approx((0.0, 0.0, 0.0, 0.0, 0.4, 0.4))
    plugin._tick()
    assert published[-1].velocity[0] == pytest.approx(0.4, abs=1e-4)
    assert published[-1].velocity[1] == pytest.approx(0.4, abs=1e-4)
    plugin.stop()


def test_control_sink_uses_published_max_delta_per_step_on_start_and_reconfigure(monkeypatch):
    import json as _json

    pub, published = _install_fake_interface_protocol(monkeypatch)
    state = FakeState(motion="lower_body_balance")
    plugin = _make_plugin(
        dry_run=False,
        expected_hz=15.0,
        angular_acceleration=3.0,
        max_wy=0.6,
        max_wz=1.0,
        state=state,
    )
    monkeypatch.setattr(plugin, "_open_ros", lambda _topic: None)
    monkeypatch.setattr(plugin, "_start_watchdog", lambda: None)
    plugin._cmd_pub = pub

    try:
        started = plugin.dispatch("start", {"confirm": True})
        assert started["state"] == "running"
        expected_step = tuple(started["control_interface"]["limits"]["max_delta_per_step"])
        assert expected_step == pytest.approx((0.2,) * 6)
        assert plugin._sink.descriptor.max_delta_per_step == expected_step

        # Step clamp is performed by ControlSink itself using the published descriptor.
        plugin._on_message(types.SimpleNamespace(data=_json.dumps(_twist_msg(0.6, 0.9, seq=1))))
        assert plugin._sink.counters.get("clamped") == 1
        assert plugin._desired_command[4:6] == pytest.approx([0.2, 0.2])
        plugin._tick()
        assert published[-1].velocity == pytest.approx([0.2, 0.2])

        # Reconfiguring limits keeps max_delta_per_step intact inside ControlSink.
        reconfigured = plugin.dispatch("config", {"max_wz": 0.8})
        assert reconfigured["state"] == "running"
        assert plugin._sink.descriptor.max_delta_per_step == expected_step
    finally:
        plugin.stop()


def test_info_never_sets_top_level_error_and_clears_last_error_on_recovery(monkeypatch):
    pub, published = _install_fake_interface_protocol(monkeypatch)
    state = FakeState(joints_stale=True)
    plugin = _make_plugin(dry_run=False, state=state)
    plugin._cmd_pub = pub

    plugin._apply([0.0, 0.0, 0.0, 0.0, 0.2, 0.2])
    info = plugin._info()
    assert "error" not in info
    assert "joint_state" in info["last_error"]
    assert info["last"]["verdict"] == "BLOCKED"

    state.joints_stale = False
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

    plugin = _make_plugin(state=FakeState())
    plugin._running = True
    plugin._pub_node = FakeNode()
    plugin._sub_node = FakeNode()
    plugin._cmd_sub = FakeSub()

    res = plugin.stop()
    assert res["state"] == "idle"
    assert destroyed == ["sub"]
    assert plugin._pub_node is not None
    assert plugin._sub_node is not None


def _make_plugin_with_fake_ros(monkeypatch):
    _install_fake_interface_protocol(monkeypatch)
    added_core = []
    added_robot = []

    class FakeSub:
        def __init__(self, topic, callback):
            self.topic = topic
            self.callback = callback
            self.destroyed = False

        def destroy(self):
            self.destroyed = True

    class FakeNode:
        def __init__(self, name, context=None):
            self.name = name
            self.context = context
            self.subs = []
            self.pubs = []

        def create_publisher(self, msg_type, topic, qos):
            self.pubs.append(topic)
            return types.SimpleNamespace(topic=topic)

        def create_subscription(self, msg_type, topic, cb, qos):
            sub = FakeSub(topic, cb)
            self.subs.append(sub)
            return sub

    class FakeExec:
        def __init__(self, bucket):
            self._bucket = bucket

        def add_node(self, node):
            self._bucket.append(node)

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

    monkeypatch.setitem(sys.modules, "rclpy", rclpy_mod)
    monkeypatch.setitem(sys.modules, "rclpy.node", node_mod)
    monkeypatch.setitem(sys.modules, "rclpy.qos", qos_mod)
    monkeypatch.setitem(sys.modules, "std_msgs", std_pkg)
    monkeypatch.setitem(sys.modules, "std_msgs.msg", std_msg)

    ros2 = types.SimpleNamespace(
        ctx_core="ctx42",
        ctx_robot="ctx69",
        executor_core=FakeExec(added_core),
        executor_robot=FakeExec(added_robot),
    )
    plugin = HS.HeadServoPlugin({}, "ubuntu", ros2=ros2, state=FakeState())
    return plugin, added_core, added_robot


@pytest.mark.parametrize(
    ("args", "topic"),
    [
        ({}, "/actucore/navi/cmd"),
        ({"input_topic": "/actucore/navi/head_cmd"}, "/actucore/navi/head_cmd"),
    ],
)
def test_start_subscribes_to_reported_head_velocity_topic(monkeypatch, args, topic):
    import json

    plugin, _, _ = _make_plugin_with_fake_ros(monkeypatch)
    monkeypatch.setattr(plugin, "_start_watchdog", lambda: None)
    try:
        assert plugin.dispatch("start", args)["state"] == "running"
        assert plugin._cmd_sub.topic == topic
        twist = _twist_msg(0.1, -0.1)
        plugin._cmd_sub.callback(types.SimpleNamespace(data=json.dumps(twist)))

        info = plugin.dispatch("info", {})
        assert info["topic_in"] == [{"topic": topic, "format": "control/head_velocity"}]
        assert "topic_out" not in plugin.get_tool()
        assert "topic_out" not in info
        assert info["counts"]["accepted"] == 1
        assert info["desired_command"] == pytest.approx(twist["values"])
    finally:
        plugin.stop()


def test_open_ros_registers_persistent_nodes_on_both_executors(monkeypatch):
    plugin, added_core, added_robot = _make_plugin_with_fake_ros(monkeypatch)
    plugin._open_ros("/actucore/navi/cmd")
    assert len(added_robot) == 1 and added_robot[0].name == "t800_head_servo_pub"
    assert len(added_core) == 1 and added_core[0].name == "t800_head_servo_sub"
    assert added_core[0].pubs == []
    first_sub = plugin._cmd_sub

    # Second start reuses persistent nodes without re-adding them.
    plugin._open_ros("/actucore/navi/head_cmd")
    assert len(added_robot) == 1
    assert len(added_core) == 1
    assert added_core[0].pubs == []
    assert first_sub.destroyed is True
    assert plugin._cmd_sub.topic == "/actucore/navi/head_cmd"


def test_bidirectional_head_arbitration_in_bundle(monkeypatch):
    rclpy_mod = types.ModuleType("rclpy")
    rclpy_mod.__path__ = []
    exec_mod = types.ModuleType("rclpy.executors")
    ctx_mod = types.ModuleType("rclpy.context")
    ctx_mod.Context = object
    node_mod = types.ModuleType("rclpy.node")
    node_mod.Node = object
    qos_mod = types.ModuleType("rclpy.qos")
    qos_mod.QoSProfile = lambda **kwargs: types.SimpleNamespace(**kwargs)
    qos_mod.ReliabilityPolicy = types.SimpleNamespace(BEST_EFFORT=1, RELIABLE=2)
    qos_mod.HistoryPolicy = types.SimpleNamespace(KEEP_LAST=1)
    qos_mod.DurabilityPolicy = types.SimpleNamespace(VOLATILE=1)
    rclpy_mod.executors = exec_mod
    rclpy_mod.context = ctx_mod
    rclpy_mod.node = node_mod
    rclpy_mod.qos = qos_mod
    monkeypatch.setitem(sys.modules, "rclpy", rclpy_mod)
    monkeypatch.setitem(sys.modules, "rclpy.executors", exec_mod)
    monkeypatch.setitem(sys.modules, "rclpy.context", ctx_mod)
    monkeypatch.setitem(sys.modules, "rclpy.node", node_mod)
    monkeypatch.setitem(sys.modules, "rclpy.qos", qos_mod)

    sys.modules.pop("main", None)
    MAIN = importlib.import_module("main")

    bundle = object.__new__(MAIN.T800DeviceBundle)
    bundle._motion_events = None
    bundle._motion_interrupt_group = None
    bundle._head_command_lock = threading.RLock()

    head_active = [True]
    dispatched = []

    class DummyPlugin:
        def __init__(self, name, active_box=None):
            self._name = name
            self._active_box = active_box

        def get_tool(self):
            return {"name": self._name, "type": "actuator", "inputSchema": {"properties": {}}}

        def motion_active(self):
            return bool(self._active_box[0]) if self._active_box is not None else False

        def dispatch(self, action, args):
            dispatched.append((self._name, action))
            return {"state": "ok"}

    head_plugin = DummyPlugin("head", head_active)
    loco_plugin = DummyPlugin("loco")
    override_plugin = DummyPlugin("joint_override")

    servo = HS.HeadServoPlugin(
        {"dry_run": True},
        "ubuntu",
        ros2=types.SimpleNamespace(),
        state=FakeState(),
        conflict=bundle._head_motion_problem,
    )
    monkeypatch.setattr(servo, "_open_ros", lambda _topic: None)
    monkeypatch.setattr(servo, "_start_watchdog", lambda: None)

    bundle._head_servo = servo
    bundle._head_instances = {"head": head_plugin}
    bundle._active_plugins = [head_plugin, loco_plugin, override_plugin, servo]

    # 1) While head action is active, head_servo start is rejected.
    blocked = bundle.dispatch("head_servo", {"action": "start"})
    assert blocked["state"] == "error"
    assert "head" in blocked["error"]
    assert not servo.reserves_head()

    # 2) Once head is idle, head_servo starts and blocks head-touching actions only.
    head_active[0] = False
    started = bundle.dispatch("head_servo", {"action": "start"})
    assert started["state"] == "running"
    assert servo.reserves_head()

    denied_head = bundle.dispatch("head", {"action": "nod"})
    assert denied_head["state"] == "error"
    assert denied_head["owner"] == "head_servo"

    denied_override_head = bundle.dispatch(
        "joint_override", {"action": "command", "joint_indices": [23, 24]}
    )
    assert denied_override_head["state"] == "error"

    # Non-head actions (loco, arm-only joint_override, head.status) remain allowed.
    ok_loco = bundle.dispatch("loco", {"action": "move", "vx": 0.1})
    assert ok_loco == {"state": "ok"}
    ok_arm = bundle.dispatch(
        "joint_override", {"action": "command", "joint_indices": [13, 14]}
    )
    assert ok_arm == {"state": "ok"}
    ok_status = bundle.dispatch("head", {"action": "status"})
    assert ok_status == {"state": "ok"}

    # 3) Pausing head_servo releases reservation so head actions succeed again.
    paused = bundle.dispatch("head_servo", {"action": "pause"})
    assert paused["state"] == "paused"
    assert not servo.reserves_head()
    ok_nod = bundle.dispatch("head", {"action": "nod"})
    assert ok_nod == {"state": "ok"}

    servo.stop()


def test_head_servo_start_blocked_while_motion_interrupt_settling(monkeypatch):
    rclpy_mod = types.ModuleType("rclpy")
    rclpy_mod.__path__ = []
    exec_mod = types.ModuleType("rclpy.executors")
    ctx_mod = types.ModuleType("rclpy.context")
    ctx_mod.Context = object
    node_mod = types.ModuleType("rclpy.node")
    node_mod.Node = object
    qos_mod = types.ModuleType("rclpy.qos")
    qos_mod.QoSProfile = lambda **kwargs: types.SimpleNamespace(**kwargs)
    qos_mod.ReliabilityPolicy = types.SimpleNamespace(BEST_EFFORT=1, RELIABLE=2)
    qos_mod.HistoryPolicy = types.SimpleNamespace(KEEP_LAST=1)
    qos_mod.DurabilityPolicy = types.SimpleNamespace(VOLATILE=1)
    rclpy_mod.executors = exec_mod
    rclpy_mod.context = ctx_mod
    rclpy_mod.node = node_mod
    rclpy_mod.qos = qos_mod
    monkeypatch.setitem(sys.modules, "rclpy", rclpy_mod)
    monkeypatch.setitem(sys.modules, "rclpy.executors", exec_mod)
    monkeypatch.setitem(sys.modules, "rclpy.context", ctx_mod)
    monkeypatch.setitem(sys.modules, "rclpy.node", node_mod)
    monkeypatch.setitem(sys.modules, "rclpy.qos", qos_mod)

    sys.modules.pop("main", None)
    MAIN = importlib.import_module("main")

    class SettlingGroup:
        def __init__(self, outputs):
            self.outputs = list(outputs)

        def blocking_outputs(self):
            return list(self.outputs)

    servo = HS.HeadServoPlugin(
        {"dry_run": True},
        "ubuntu",
        ros2=types.SimpleNamespace(),
        state=FakeState(),
    )
    monkeypatch.setattr(servo, "_open_ros", lambda _topic: None)
    monkeypatch.setattr(servo, "_start_watchdog", lambda: None)

    group = SettlingGroup(["motion_recorder"])
    bundle = object.__new__(MAIN.T800DeviceBundle)
    bundle._motion_events = None
    bundle._motion_interrupt_group = group
    bundle._head_command_lock = threading.RLock()
    bundle._head_servo = servo
    bundle._head_instances = {}
    bundle._active_plugins = [servo]

    # Live start or resume is blocked while a physical motion output is settling.
    blocked_live_start = bundle.dispatch(
        "head_servo", {"action": "start", "dry_run": False, "confirm": True}
    )
    assert "error" in blocked_live_start
    assert blocked_live_start["blocking_outputs"] == ["motion_recorder"]

    blocked_resume = bundle.dispatch("head_servo", {"action": "resume"})
    assert "error" in blocked_resume
    assert blocked_resume["blocking_outputs"] == ["motion_recorder"]

    # Safe stop/pause/info actions remain allowed while settling.
    info = bundle.dispatch("head_servo", {"action": "info"})
    assert info["state"] == "idle"
    paused = bundle.dispatch("head_servo", {"action": "pause"})
    assert paused["state"] == "idle"
    stopped = bundle.dispatch("head_servo", {"action": "stop"})
    assert stopped["state"] == "idle"

    # Regression: speaker's async startup chime during canvas start-project must NOT
    # block head_servo start (dry_run or live) or resume.
    group.outputs = ["speaker"]
    dry_started = bundle.dispatch("head_servo", {"action": "start"})
    assert dry_started["state"] == "running"
    assert dry_started["dry_run"] is True
    assert bundle.dispatch("head_servo", {"action": "pause"})["state"] == "paused"
    assert bundle.dispatch("head_servo", {"action": "resume"})["state"] == "running"
    assert bundle.dispatch("head_servo", {"action": "stop"})["state"] == "idle"

    live_started = bundle.dispatch(
        "head_servo", {"action": "start", "dry_run": False, "confirm": True}
    )
    assert live_started["state"] == "running"
    assert live_started["dry_run"] is False
    servo.stop()


def test_head_servo_arbitration_blocks_on_real_joint_override_and_bridge_streams(monkeypatch):
    """Regression: _JointStreamBase._status() always reports state='ready'; detect active stream."""
    from dataclasses import asdict

    from control import RepeatingCommand

    rclpy_mod = types.ModuleType("rclpy")
    rclpy_mod.__path__ = []
    exec_mod = types.ModuleType("rclpy.executors")
    ctx_mod = types.ModuleType("rclpy.context")
    ctx_mod.Context = object
    node_mod = types.ModuleType("rclpy.node")
    node_mod.Node = object
    qos_mod = types.ModuleType("rclpy.qos")
    qos_mod.QoSProfile = lambda **kwargs: types.SimpleNamespace(**kwargs)
    qos_mod.ReliabilityPolicy = types.SimpleNamespace(BEST_EFFORT=1, RELIABLE=2)
    qos_mod.HistoryPolicy = types.SimpleNamespace(KEEP_LAST=1)
    qos_mod.DurabilityPolicy = types.SimpleNamespace(VOLATILE=1)
    rclpy_mod.executors = exec_mod
    rclpy_mod.context = ctx_mod
    rclpy_mod.node = node_mod
    rclpy_mod.qos = qos_mod
    monkeypatch.setitem(sys.modules, "rclpy", rclpy_mod)
    monkeypatch.setitem(sys.modules, "rclpy.executors", exec_mod)
    monkeypatch.setitem(sys.modules, "rclpy.context", ctx_mod)
    monkeypatch.setitem(sys.modules, "rclpy.node", node_mod)
    monkeypatch.setitem(sys.modules, "rclpy.qos", qos_mod)

    std_pkg = types.ModuleType("std_msgs")
    std_pkg.__path__ = []
    std_msg = types.ModuleType("std_msgs.msg")
    std_msg.String = object
    std_msg.UInt8MultiArray = object
    std_pkg.msg = std_msg
    monkeypatch.setitem(sys.modules, "std_msgs", std_pkg)
    monkeypatch.setitem(sys.modules, "std_msgs.msg", std_msg)

    sys.modules.pop("main", None)
    MAIN = importlib.import_module("main")
    sys.modules.pop("device", None)
    DEVICE = importlib.import_module("device")

    class RealStreamPlugin(DEVICE._JointStreamBase):
        def __init__(self):
            self._stream = RepeatingCommand(
                lambda _payload: None,
                lambda: None,
                rate_hz=20.0,
            )

    class StatusOnlyStreamPlugin:
        """Uses the exact real _JointStreamBase._status() shape without motion_active()."""

        def __init__(self):
            self._stream = RepeatingCommand(
                lambda _payload: None,
                lambda: None,
                rate_hz=20.0,
            )

        def _status(self):
            return {"state": "ready", "stream": asdict(self._stream.snapshot())}

        def stop(self):
            self._stream.stop()

    override_plugin = RealStreamPlugin()
    bridge_plugin = StatusOnlyStreamPlugin()

    bundle = object.__new__(MAIN.T800DeviceBundle)
    bundle._motion_events = None
    bundle._motion_interrupt_group = None
    bundle._head_command_lock = threading.RLock()

    servo = HS.HeadServoPlugin(
        {"dry_run": True},
        "ubuntu",
        ros2=types.SimpleNamespace(),
        state=FakeState(),
        conflict=bundle._head_motion_problem,
    )
    monkeypatch.setattr(servo, "_open_ros", lambda _topic: None)
    monkeypatch.setattr(servo, "_start_watchdog", lambda: None)

    bundle._head_servo = servo
    bundle._head_instances = {
        "joint_override": override_plugin,
        "joint_bridge": bridge_plugin,
    }
    bundle._active_plugins = [servo]

    try:
        # 1) Continuous joint_override stream (joints 23/24): _status() has state="ready"
        #    and stream.active=True; head_servo start must be blocked.
        override_plugin._stream.start({"indices": [23, 24], "position": [0.1, 0.2]}, duration=-1.0)
        status_override = override_plugin._status()
        assert status_override["state"] == "ready"
        assert status_override["stream"]["active"] is True
        assert override_plugin.motion_active() is True

        blocked_override = bundle.dispatch("head_servo", {"action": "start"})
        assert blocked_override["state"] == "error"
        assert "joint_override" in blocked_override["error"]
        assert not servo.reserves_head()

        # Releasing joint_override lets head_servo start.
        override_plugin.stop()
        assert override_plugin._status()["stream"]["active"] is False
        started = bundle.dispatch("head_servo", {"action": "start"})
        assert started["state"] == "running"

        # 2) Pause head_servo, start continuous joint_bridge stream (real status shape only)
        #    -> resume must be blocked until bridge stream stops.
        bundle.dispatch("head_servo", {"action": "pause"})
        bridge_plugin._stream.start({"position": [0.0] * 25}, duration=-1.0)
        status_bridge = bridge_plugin._status()
        assert status_bridge["state"] == "ready"
        assert status_bridge["stream"]["active"] is True

        blocked_resume = bundle.dispatch("head_servo", {"action": "resume"})
        assert blocked_resume["state"] == "error"
        assert "joint_bridge" in blocked_resume["error"]

        bridge_plugin.stop()
        assert bridge_plugin._status()["stream"]["active"] is False
        resumed = bundle.dispatch("head_servo", {"action": "resume"})
        assert resumed["state"] == "running"
    finally:
        override_plugin.stop()
        bridge_plugin.stop()
        servo.stop()


def test_head_servo_arbitration_blocks_dance_in_both_directions(monkeypatch):
    """Regression: whole-body dance and head_servo must arbitrate head ownership both ways."""
    rclpy_mod = types.ModuleType("rclpy")
    rclpy_mod.__path__ = []
    exec_mod = types.ModuleType("rclpy.executors")
    ctx_mod = types.ModuleType("rclpy.context")
    ctx_mod.Context = object
    node_mod = types.ModuleType("rclpy.node")
    node_mod.Node = object
    qos_mod = types.ModuleType("rclpy.qos")
    qos_mod.QoSProfile = lambda **kwargs: types.SimpleNamespace(**kwargs)
    qos_mod.ReliabilityPolicy = types.SimpleNamespace(BEST_EFFORT=1, RELIABLE=2)
    qos_mod.HistoryPolicy = types.SimpleNamespace(KEEP_LAST=1)
    qos_mod.DurabilityPolicy = types.SimpleNamespace(VOLATILE=1)
    rclpy_mod.executors = exec_mod
    rclpy_mod.context = ctx_mod
    rclpy_mod.node = node_mod
    rclpy_mod.qos = qos_mod
    monkeypatch.setitem(sys.modules, "rclpy", rclpy_mod)
    monkeypatch.setitem(sys.modules, "rclpy.executors", exec_mod)
    monkeypatch.setitem(sys.modules, "rclpy.context", ctx_mod)
    monkeypatch.setitem(sys.modules, "rclpy.node", node_mod)
    monkeypatch.setitem(sys.modules, "rclpy.qos", qos_mod)

    std_pkg = types.ModuleType("std_msgs")
    std_pkg.__path__ = []
    std_msg = types.ModuleType("std_msgs.msg")
    std_msg.String = object
    std_msg.UInt8MultiArray = object
    std_pkg.msg = std_msg
    monkeypatch.setitem(sys.modules, "std_msgs", std_pkg)
    monkeypatch.setitem(sys.modules, "std_msgs.msg", std_msg)

    sys.modules.pop("main", None)
    MAIN = importlib.import_module("main")
    sys.modules.pop("device", None)
    DEVICE = importlib.import_module("device")

    class FakeMotionState:
        def __init__(self, current="dance", available=None):
            self.current = current
            self.available = list(available or ["pd_stand", "dance", "lower_body_balance"])

        def current_motion(self):
            return self.current, list(self.available)

    class FakeMotionMode:
        def __init__(self, state):
            self._state = state
            self._last_confirmed_mode = None
            self._config = {"control": {"mode_transition_timeout_sec": 5.0}}
            self.requests = []
            self.dispatches = []
            self.reject_next = False

        def dispatch(self, action, args):
            self.dispatches.append((action, dict(args)))
            if action == "stand":
                self._state.current = "pd_stand"
                self._last_confirmed_mode = "stand"
                return {"state": "completed", "action": "stand", "current": "pd_stand"}
            return {"state": "rejected", "error": f"unsupported {action}"}

        def request_target(self, target, args, *, expected_actions=None):
            self.requests.append((target, dict(args), expected_actions))
            if self.reject_next:
                self.reject_next = False
                return {"state": "rejected", "error": "no available transition", "current": self._state.current}
            if not args.get("wait", True):
                return {"state": "requested", "target": target, "current": self._state.current}
            self._state.current = target
            return {"state": "completed", "target": target, "current": target}

    motion_state = FakeMotionState(current="dance")
    motion_mode = FakeMotionMode(motion_state)
    dance_plugin = DEVICE.DancePlugin(motion_mode, motion_state)

    bundle = object.__new__(MAIN.T800DeviceBundle)
    bundle._motion_events = None
    bundle._motion_interrupt_group = None
    bundle._head_command_lock = threading.RLock()

    servo = HS.HeadServoPlugin(
        {"dry_run": True},
        "ubuntu",
        ros2=types.SimpleNamespace(),
        state=FakeState(),
        conflict=bundle._head_motion_problem,
    )
    monkeypatch.setattr(servo, "_open_ros", lambda _topic: None)
    monkeypatch.setattr(servo, "_start_watchdog", lambda: None)

    bundle._head_servo = servo
    bundle._head_instances = {"dance": dance_plugin}
    bundle._active_plugins = [dance_plugin, servo]

    try:
        # 1) Active firmware dance state blocks head_servo.start.
        assert dance_plugin.motion_active() is True
        blocked_start = bundle.dispatch("head_servo", {"action": "start"})
        assert blocked_start["state"] == "error"
        assert "dance" in blocked_start["error"]
        assert not servo.reserves_head()

        # 2) Once dance finishes, head_servo starts and blocks dance.play.
        motion_state.current = "lower_body_balance"
        assert dance_plugin.motion_active() is False
        started = bundle.dispatch("head_servo", {"action": "start"})
        assert started["state"] == "running"
        assert servo.reserves_head()

        denied_play = bundle.dispatch("dance", {"action": "play", "name": "dance"})
        assert denied_play["state"] == "error"
        assert denied_play["owner"] == "head_servo"
        assert motion_mode.requests == []

        # Read-only and stop_dance actions remain allowed while head_servo runs.
        assert bundle.dispatch("dance", {"action": "status"})["state"] == "idle"
        assert bundle.dispatch("dance", {"action": "list"})["state"] == "ready"
        assert bundle.dispatch("dance", {"action": "stop_dance"})["state"] == "completed"

        # 3) Pause head_servo, launch async dance.play(wait=False): even before firmware
        #    reports current="dance", dance.motion_active() must remain True and block resume.
        assert bundle.dispatch("head_servo", {"action": "pause"})["state"] == "paused"
        assert not servo.reserves_head()
        motion_state.current = "pd_stand"
        req = bundle.dispatch("dance", {"action": "play", "name": "dance", "wait": False})
        assert req["state"] == "requested"
        assert dance_plugin.motion_active() is True

        blocked_resume = bundle.dispatch("head_servo", {"action": "resume"})
        assert blocked_resume["state"] == "error"
        assert "dance" in blocked_resume["error"]

        # Firmware enters dance then exits back to lower_body_balance -> settling clears.
        motion_state.current = "dance"
        assert dance_plugin.motion_active() is True
        motion_state.current = "lower_body_balance"
        assert dance_plugin.motion_active() is False

        # Rejected dance.play must not falsely latch motion_active().
        motion_state.current = "pd_stand"
        motion_mode.reject_next = True
        rejected_play = bundle.dispatch("dance", {"action": "play", "name": "dance", "wait": False})
        assert rejected_play["state"] == "rejected"
        assert dance_plugin.motion_active() is False

        # Async dance cleared explicitly by stop_dance also allows head_servo.resume.
        assert bundle.dispatch("dance", {"action": "play", "name": "dance", "wait": False})["state"] == "requested"
        assert dance_plugin.motion_active() is True
        assert bundle.dispatch("dance", {"action": "stop_dance"})["state"] == "completed"
        assert dance_plugin.motion_active() is False

        resumed = bundle.dispatch("head_servo", {"action": "resume"})
        assert resumed["state"] == "running"
    finally:
        servo.stop()


def test_driver_metadata_config_and_dockerfile_include_head_servo():
    assert "name: head_servo" in (DRIVER / "driver.yaml").read_text(encoding="utf-8")
    assert "head_servo:" in (DRIVER / "config.yaml").read_text(encoding="utf-8")
    assert "head_servo.py" in (DRIVER / "Dockerfile").read_text(encoding="utf-8")
