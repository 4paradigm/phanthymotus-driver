#!/usr/bin/env python3
"""Q5 遥操硬件无关测试（无需机器人、GPU、模型下载或 ROS）。

覆盖：
- TeleopForwarder：契约/代次/序列号/新鲜度准入、live 显式确认顺序、模式同步；
- Plugin：无新鲜反馈拒绝校准、shadow 只算不发、未校准拦截、stop 生命周期；
- ControlSink 集成：rebase 后首帧步长钳制、看门狗 hold 与升级。
直接运行：python3 test_teleop_control.py
"""
from __future__ import annotations

import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, HERE)
sys.path.insert(0, ROOT)

from common.control import ControlSink  # noqa: E402
from common.teleop_contract import COMMAND_SCHEMA, TRACKING_FRAME  # noqa: E402
from q5_teleop_bridge import TeleopForwarder  # noqa: E402
from teleop_control import Plugin  # noqa: E402

CLOCK = [1_000_000_000]


def fake_clock():
    return CLOCK[0]


class MockMcp:
    def __init__(self, card_mode=None):
        self.calls = []
        self._card_mode = card_mode

    def call_tool(self, name, arguments):
        self.calls.append((name, arguments.get("action")))
        if arguments.get("action") == "info":
            return {"ok": True, "mode": self._card_mode}
        return {"ok": True, "echo": arguments.get("action")}


def pose(tracked=True, controller=False):
    p = {"tracked": tracked}
    if tracked:
        p["position"] = [0.1, 0.2, 0.3]
        p["orientation_xyzw"] = [0.0, 0.0, 0.0, 1.0]
        if controller:
            p["grip"] = 0.0
            p["trigger"] = 0.0
    return p


def make_frame(seq, now, *, clock_id="boot-1"):
    return {
        "schema": COMMAND_SCHEMA, "kind": "input",
        "instance_id": "vr_1", "device_id": "pico-device",
        "clock_id": clock_id, "sequence": seq,
        "connection_epoch": 10, "space_epoch": 20,
        "received_monotonic_ns": now,
        "source_monotonic_ns": now,
        "tracking_frame": TRACKING_FRAME,
        "head_reference": pose(),
        "left": pose(controller=True),
        "right": pose(controller=True),
    }


def make_operation(action, now):
    return {
        "schema": COMMAND_SCHEMA, "kind": "operation",
        "instance_id": "vr_1", "device_id": "pico-device",
        "clock_id": "boot-1", "sequence": 100,
        "connection_epoch": 10, "space_epoch": 20,
        "received_monotonic_ns": now,
        "request_id": "req-1", "action": action,
        "expires_monotonic_ns": now + 1_000_000_000,
    }


class MockClient:
    def __init__(self, fresh, joints=None):
        self._fresh = fresh
        self._joints = joints or {}

    def snapshot(self):
        return {"fresh": self._fresh, "joints": self._joints}


RESULTS = []


def check(name, fn):
    try:
        fn()
        RESULTS.append((name, True, ""))
    except Exception as exc:  # noqa: BLE001
        RESULTS.append((name, False, f"{type(exc).__name__}: {exc}"))


# ---- Forwarder：shadow 首帧自动 start+calibrate ----
def t_shadow_first():
    CLOCK[0] = 1_000_000_000
    mcp = MockMcp()
    fwd = TeleopForwarder(mcp, clock_id="boot-1", clock=fake_clock)
    fwd.handle_message(make_frame(1, CLOCK[0]))
    actions = [a for _, a in mcp.calls]
    assert "start" in actions and "calibrate" in actions


# ---- Forwarder：第二帧 submit ----
def t_shadow_submit():
    CLOCK[0] = 1_000_000_000
    mcp = MockMcp()
    fwd = TeleopForwarder(mcp, clock_id="boot-1", clock=fake_clock)
    fwd.handle_message(make_frame(1, CLOCK[0]))
    CLOCK[0] += 33_000_000
    fwd.handle_message(make_frame(2, CLOCK[0]))
    assert ("teleop_control", "submit_frame") in mcp.calls


# ---- Forwarder：重复序列忽略 ----
def t_duplicate():
    CLOCK[0] = 1_000_000_000
    mcp = MockMcp()
    fwd = TeleopForwarder(mcp, clock_id="boot-1", clock=fake_clock)
    fwd.handle_message(make_frame(1, CLOCK[0]))
    before = len(mcp.calls)
    CLOCK[0] += 500
    r = fwd.handle_message(make_frame(1, 1_000_000_000))
    assert "ignored" in r and len(mcp.calls) == before


# ---- Forwarder：clock 不匹配拒绝 ----
def t_clock_mismatch():
    CLOCK[0] = 1_000_000_000
    mcp = MockMcp()
    fwd = TeleopForwarder(mcp, clock_id="boot-1", clock=fake_clock)
    try:
        fwd.handle_message(make_frame(1, CLOCK[0], clock_id="other"))
        raise AssertionError("should reject")
    except ValueError:
        pass


# ---- Forwarder：过期帧拒绝 ----
def t_stale():
    CLOCK[0] = 2_000_000_000
    mcp = MockMcp()
    fwd = TeleopForwarder(mcp, clock_id="boot-1", clock=fake_clock)
    try:
        fwd.handle_message(make_frame(1, CLOCK[0] - 1_000_000_000))
        raise AssertionError("should reject stale")
    except ValueError:
        pass


# ---- Forwarder：live 输入不自动 ----
def t_live_waiting():
    CLOCK[0] = 1_000_000_000
    mcp = MockMcp()
    fwd = TeleopForwarder(mcp, explicit_mode="live",
                          clock_id="boot-1", clock=fake_clock)
    r = fwd.handle_message(make_frame(1, CLOCK[0]))
    assert "waiting_begin" in r and mcp.calls == []


# ---- Forwarder：live 显式 begin/calibrate ----
def t_live_explicit():
    CLOCK[0] = 1_000_000_000
    mcp = MockMcp()
    fwd = TeleopForwarder(mcp, explicit_mode="live",
                          clock_id="boot-1", clock=fake_clock)
    fwd.handle_message(make_operation("begin", CLOCK[0]))
    assert ("teleop_control", "start") in mcp.calls
    CLOCK[0] += 33_000_000
    fwd.handle_message(make_frame(1, CLOCK[0]))
    assert not fwd.calibrated
    CLOCK[0] += 33_000_000
    fwd.handle_message(make_operation("calibrate", CLOCK[0]))
    assert fwd.calibrated
    assert ("teleop_control", "calibrate") in mcp.calls


# ---- Forwarder：模式同步以卡片为准 ----
def t_sync_ok():
    mcp = MockMcp(card_mode="live")
    fwd = TeleopForwarder(mcp, clock_id="boot-1", clock=fake_clock)
    assert fwd.sync_mode() == "live" and fwd._auto_calibrate is False


# ---- Forwarder：模式不一致拒绝 ----
def t_sync_reject():
    mcp = MockMcp(card_mode="live")
    fwd = TeleopForwarder(mcp, explicit_mode="shadow",
                          clock_id="boot-1", clock=fake_clock)
    try:
        fwd.sync_mode()
        raise AssertionError("should reject mismatch")
    except ValueError:
        pass


# ---- Plugin：无新鲜反馈拒绝校准 ----
def t_no_feedback():
    plugin = Plugin({"mode": "shadow"}, "", None, MockClient(False))
    plugin.start()
    r = plugin.calibrate(make_frame(1, 1_000_000_000))
    assert r.get("code") == "JOINT_STATE_UNAVAILABLE"


# ---- Plugin：shadow 完整流程只算不发 ----
def t_shadow_flow():
    plugin = Plugin({"mode": "shadow", "position_scale": 0.5}, "", None,
                    MockClient(False))
    joints = {n: 0.0 for n in plugin._joint_order}
    plugin._client = MockClient(True, joints)
    plugin.start()
    assert plugin.calibrate(make_frame(1, 1_000_000_000)).get("ok")
    r = plugin.submit_frame(make_frame(2, 1_033_000_000))
    assert r.get("published") is False
    assert set(r["arms"].keys()) == {"left", "right"}


# ---- Plugin：未校准拦截 ----
def t_not_calibrated():
    plugin = Plugin({"mode": "shadow"}, "", None, MockClient(True))
    plugin.start()
    assert plugin.submit_frame(make_frame(1, 1_000_000_000)).get(
        "code") == "NOT_CALIBRATED"


# ---- Plugin：stop 返回 idle ----
def t_stop_idle():
    plugin = Plugin({"mode": "shadow"}, "", None, MockClient(False))
    assert plugin.stop()["state"] == "idle"


# ---- ControlSink：rebase 后首帧大跳变被钳制 ----
def t_step_clamp():
    wall = [1000]
    applied = []
    plugin = Plugin({"mode": "shadow"}, "", None, MockClient(False))
    sink = ControlSink(plugin._descriptor,
                       lambda values, gripper: applied.append(list(values)),
                       clock=lambda: wall[0],
                       wall_clock=lambda: wall[0])
    sink.rebase([0.0] * 14)
    message = {
        "schema": "motus.control/1", "mode": "joint_position",
        "dof": 14, "source": "teleop_control", "seq": 1,
        "stamp_ms": wall[0], "ttl_ms": 300, "values": [0.5] * 14,
    }
    sink.submit(message)
    assert applied and all(abs(v - 0.05) < 1e-9 for v in applied[-1])


# ---- ControlSink：看门狗 hold 与升级 ----
def t_watchdog():
    wall = [1000]
    events = []
    plugin = Plugin({"mode": "shadow"}, "", None, MockClient(False))
    sink = ControlSink(
        plugin._descriptor, lambda v, g: None,
        on_watchdog=lambda: events.append("hold"),
        on_abort=lambda: events.append("abort"),
        clock=lambda: wall[0],
        wall_clock=lambda: wall[0])
    sink.rebase([0.0] * 14)
    sink.submit({
        "schema": "motus.control/1", "mode": "joint_position",
        "dof": 14, "source": "teleop_control", "seq": 1,
        "stamp_ms": 1000, "ttl_ms": 300, "values": [0.01] * 14,
    })
    wall[0] = 1400
    assert sink.tick() is not None
    assert "hold" in events
    for _ in range(4):  # 逐周期推进，第 5 次 strike 触发升级
        wall[0] += 300
        sink.tick()
    assert "abort" in events


CASES = [
    ("shadow 首帧自动 start+calibrate", t_shadow_first),
    ("第二帧 submit", t_shadow_submit),
    ("重复序列忽略", t_duplicate),
    ("clock 不匹配拒绝", t_clock_mismatch),
    ("过期帧拒绝", t_stale),
    ("live 输入不自动", t_live_waiting),
    ("live 显式确认", t_live_explicit),
    ("模式同步以卡片为准", t_sync_ok),
    ("模式不一致拒绝", t_sync_reject),
    ("无新鲜反馈拒绝校准", t_no_feedback),
    ("shadow 只算不发", t_shadow_flow),
    ("未校准拦截", t_not_calibrated),
    ("stop 返回 idle", t_stop_idle),
    ("rebase 后首帧钳制", t_step_clamp),
    ("看门狗 hold 与升级", t_watchdog),
]

for name, fn in CASES:
    check(name, fn)

for name, ok, detail in RESULTS:
    print(f"[{'PASS' if ok else 'FAIL'}] {name} {detail}")
passed = sum(1 for _, ok, _ in RESULTS if ok)
print(f"\n{passed}/{len(RESULTS)} passed")
sys.exit(0 if passed == len(RESULTS) else 1)
