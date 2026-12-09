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
        "source": "mcp__actucore__navi",
        "mode": "twist",
        "dof": 6,
        "values": [vx, 0.0, 0.0, 0.0, wy, wz],
    }


def _make_plugin(**cfg):
    return HS.HeadServoPlugin(cfg, "nvidia_desktop", ros2=types.SimpleNamespace())


def test_descriptor_and_tool_contract():
    plugin = _make_plugin()
    assert plugin.PREFIX == "head_servo"
    tool = plugin.get_tool()
    assert tool["name"] == "head_servo"
    assert tool["inputSchema"]["x-resource"] == ["head"]
    assert tool["topic_in"][0]["format"] == "control/velocity"

    desc = plugin._info()["control_interface"]
    assert desc["control_interface"] == "motus.control/1"
    assert desc["mode"] == "twist"
    assert desc["dof"] == 6
    assert desc["limits"]["lower"][:4] == [0.0, 0.0, 0.0, 0.0]
    assert desc["limits"]["upper"][:4] == [0.0, 0.0, 0.0, 0.0]
    assert desc["limits"]["upper"][4] == pytest.approx(HS.DEFAULT_MAX_WY)
    assert desc["limits"]["upper"][5] == pytest.approx(HS.DEFAULT_MAX_WZ)


def test_control_sink_rejects_linear_vx_and_accepts_wy_wz():
    plugin = _make_plugin(dry_run=True)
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
        plugin._apply([0.0, 0.0, 0.0, 0.0, 0.5, -0.8])
    by_id = {c.name: c for c in published[-1].cmds}
    max_lead = math.radians(8.0)
    assert by_id[2].pos == pytest.approx(max_lead, abs=1e-4)
    assert by_id[3].pos == pytest.approx(-max_lead, abs=1e-4)

    # Explicit zero anchors target back to actual (0, 0) without publishing.
    count_before = len(published)
    now[0] += 0.1
    plugin._apply([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    assert len(published) == count_before
    assert plugin._target_rad[2] == pytest.approx(0.0)
    assert plugin._target_rad[3] == pytest.approx(0.0)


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

    # No status yet -> blocked.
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
